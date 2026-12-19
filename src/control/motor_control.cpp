/* ==================== motor_control.cpp ==================== */
#include "control/motor_control.h"

/* =============== INCLUDES =============== */

/* ============ CONFIG ============ */
#include "config/Config_Select.h"

/* ============ PROJECT ============ */

/* ========= COMMS ========= */
#include "comms/comms.h"
#include "log/log.h"

/* ========= CONTROL ========= */
#include "control/motor_ramp.h"
#include "control/motor_pid.h"

/* ========= SAFETY ========= */
#include "safety/safety_manager.h"
#include "safety/system_fault.h"
#include "safety/motion_policy.h"

/* ========= SENSORS ========= */
#include "sensors/directional_scan.h"
#include "sensors/encoder.h"

/* ============ CORE ============ */
#include <Arduino.h>

/* =============== INTERNAL STATE =============== */
/* ========= MOTOR HANDLES ========= */
static Adafruit_DCMotor* motor_fl = nullptr;
static Adafruit_DCMotor* motor_fr = nullptr;
static Adafruit_DCMotor* motor_rl = nullptr;
static Adafruit_DCMotor* motor_rr = nullptr;

/* ========= STOP STATE ========= */
static bool motors_stopped = true;

static uint32_t last_speed_print = 0;

/* =============== INTERNAL HELPERS =============== */
static inline uint16_t float_to_pwm(float v) {
    v = constrain(v, -1.0f, 1.0f);

    /* +0.5f = round-to-nearest instead of truncation */
    return (uint16_t)(fabsf(v) * PWM_MAX + 0.5f);
}

static void drive_one_motor(Adafruit_DCMotor* m, float value, bool brake) {
    if (!m) {
        return;
    }

    if (value > 0.0f) {
        m->run(FORWARD);
    } else if (value < 0.0f) {
        m->run(BACKWARD);
    } else if (brake) {
        m->run(BRAKE);
        m->setSpeed(255);
        return;
    } else {
        m->run(RELEASE);
        m->setSpeed(0);
        return;
    }

    m->setSpeedFine(float_to_pwm(value));
}

static inline int8_t sign_i8(float v) {
    if (v > MOTOR_SIGN_DEADBAND)  return 1;
    if (v < -MOTOR_SIGN_DEADBAND) return -1;
    return 0;
}

/* =============== PUBLIC API =============== */
namespace MotorControl {

void init(MotorHardware& hw, uint32_t now) {
    if (!hw.ready()) {
        SystemFault::trigger(SystemFaultReason::INTERNAL_ERROR, now);
        return;
    }

    motor_fl = hw.get(MotorId::FL);
    motor_fr = hw.get(MotorId::FR);
    motor_rl = hw.get(MotorId::RL);
    motor_rr = hw.get(MotorId::RR);

    hw.release_all();
    MotorRamp::reset(now);

    Comms::system.println(F("MotorControl INIT"));
}

void immediate_coast(uint32_t now) {
    MotorRamp::reset(now);
    MotorPID::reset();
    drive_one_motor(motor_fl, 0.0f, false);
    drive_one_motor(motor_fr, 0.0f, false);
    drive_one_motor(motor_rl, 0.0f, false);
    drive_one_motor(motor_rr, 0.0f, false);

    motors_stopped = true;
}

void immediate_brake(uint32_t now) {
    MotorRamp::reset(now);
    MotorPID::reset();
    drive_one_motor(motor_fl, 0.0f, true);
    drive_one_motor(motor_fr, 0.0f, true);
    drive_one_motor(motor_rl, 0.0f, true);
    drive_one_motor(motor_rr, 0.0f, true);

    motors_stopped = true;
}

/* ------ INPUT ------ */
void apply_command(const MotionCommand& cmd, uint32_t now) {
    motors_stopped = false;

    /* --- STOP MODES --- */
    switch (cmd.stopMode) {
        case StopMode::SHORT_BRAKE:
        immediate_brake(now);
        return;

        case StopMode::RAMP_DOWN:
        MotorRamp::set_target({0.0f, 0.0f, 0.0f, 0.0f});
        return;

        case StopMode::NONE:
        /* Passthrough */
        break;
    }

    DirectionalScan::update(cmd, now);

    /* --- SAFETY POLICY --- */
    /* All safety checks, obstacle avoidance, and authority scaling in one place */
    MotionCommand safe_cmd = MotionPolicy::apply_safety(cmd);

    /* --- MECANUM MIX --- */
    float fl = safe_cmd.forward + safe_cmd.strafe + safe_cmd.rotate;
    float fr = safe_cmd.forward - safe_cmd.strafe - safe_cmd.rotate;
    float rl = safe_cmd.forward - safe_cmd.strafe + safe_cmd.rotate;
    float rr = safe_cmd.forward + safe_cmd.strafe - safe_cmd.rotate;

    float max_mag = max(max(fabsf(fl), fabsf(fr)), max(fabsf(rl), fabsf(rr)));
    if (max_mag > 1.0f) {
        fl /= max_mag;
        fr /= max_mag;
        rl /= max_mag;
        rr /= max_mag;
    }

    MotorRamp::set_target({fl, fr, rl, rr});
}

void apply_command_instant(const MotionCommand& cmd, uint32_t now) {
    motors_stopped = false;

    /* --- STOP MODES --- */
    switch (cmd.stopMode) {
        case StopMode::SHORT_BRAKE:
        immediate_brake(now);
        return;

        case StopMode::RAMP_DOWN:
        MotorRamp::set_target({0.0f, 0.0f, 0.0f, 0.0f});
        return;

        case StopMode::NONE:
        /* Passthrough */
        break;
    }

    DirectionalScan::update(cmd, now);

    /* --- SAFETY POLICY --- */
    MotionCommand safe_cmd = MotionPolicy::apply_safety(cmd);

    /* --- MECANUM MIX --- */
    float fl = safe_cmd.forward + safe_cmd.strafe + safe_cmd.rotate;
    float fr = safe_cmd.forward - safe_cmd.strafe - safe_cmd.rotate;
    float rl = safe_cmd.forward - safe_cmd.strafe + safe_cmd.rotate;
    float rr = safe_cmd.forward + safe_cmd.strafe - safe_cmd.rotate;

    float max_mag = max(max(fabsf(fl), fabsf(fr)), max(fabsf(rl), fabsf(rr)));
    if (max_mag > 1.0f) {
        fl /= max_mag; fr /= max_mag; rl /= max_mag; rr /= max_mag;
    }

    MotorRamp::set_target({fl, fr, rl, rr});
    MotorRamp::snap_to_target(now);

    #if ENABLE_ENCODERS
        /* Set directions immediately so PID knows which way the wheels are turning */
        Encoder::set_direction(0, sign_i8(fl));
        Encoder::set_direction(1, sign_i8(fr));
        Encoder::set_direction(2, sign_i8(rl));
        Encoder::set_direction(3, sign_i8(rr));

        MotorSet out = MotorPID::apply({fl, fr, rl, rr}, now);
        drive_one_motor(motor_fl, out.fl, false);
        drive_one_motor(motor_fr, out.fr, false);
        drive_one_motor(motor_rl, out.rl, false);
        drive_one_motor(motor_rr, out.rr, false);
    #else
        drive_one_motor(motor_fl, fl, false);
        drive_one_motor(motor_fr, fr, false);
        drive_one_motor(motor_rl, rl, false);
        drive_one_motor(motor_rr, rr, false);
    #endif
}

/* ------ UPDATE LOOP ------ */
void update(uint32_t now) {
    if (motors_stopped) {
        return;
    }

    MotorSet cur = MotorRamp::current();
    MotorSet tgt = MotorRamp::target();

    /* HARD STOP on emergency or input loss */
    SafetyState safety = SafetyManager::get_state();
    if (safety == SAFETY_EMERGENCY_STOP ||
        safety == SAFETY_INPUT_LOSS ||
        safety == SAFETY_CONNECTION_LOSS) {
        immediate_brake(now);
        return;
    }

    if (tgt.fl == 0.0f && fabs(cur.fl) < MOTOR_STOP_THRESHOLD &&
        tgt.fr == 0.0f && fabs(cur.fr) < MOTOR_STOP_THRESHOLD &&
        tgt.rl == 0.0f && fabs(cur.rl) < MOTOR_STOP_THRESHOLD &&
        tgt.rr == 0.0f && fabs(cur.rr) < MOTOR_STOP_THRESHOLD) {
        immediate_coast(now);
        return;
    }

    #if ENABLE_ENCODERS
        Encoder::set_direction(0, sign_i8(cur.fl));
        Encoder::set_direction(1, sign_i8(cur.fr));
        Encoder::set_direction(2, sign_i8(cur.rl));
        Encoder::set_direction(3, sign_i8(cur.rr));

        MotorSet out = MotorPID::apply(cur, now);

        drive_one_motor(motor_fl, out.fl, false);
        drive_one_motor(motor_fr, out.fr, false);
        drive_one_motor(motor_rl, out.rl, false);
        drive_one_motor(motor_rr, out.rr, false);
    #else
        drive_one_motor(motor_fl, cur.fl, false);
        drive_one_motor(motor_fr, cur.fr, false);
        drive_one_motor(motor_rl, cur.rl, false);
        drive_one_motor(motor_rr, cur.rr, false);
    #endif

    #if ENABLE_ENCODERS
        if (now - last_speed_print >= 200) {
            last_speed_print = now;
            LOG_D(Log::Ch::CH_PID, "FL=%d FR=%d RL=%d RR=%d",
                      (int)Encoder::get_rpm(0),
                      (int)Encoder::get_rpm(1),
                      (int)Encoder::get_rpm(2),
                      (int)Encoder::get_rpm(3));
        }
    #endif
}

/* ------ STATUS ------ */
bool is_moving() {
    return !motors_stopped;
}

} // namespace MotorControl
