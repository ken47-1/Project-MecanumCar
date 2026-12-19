/* ==================== motion_policy.cpp ==================== */
#include "safety/motion_policy.h"

/* =============== INCLUDES =============== */

/* ============ CONFIG ============ */
#include "config/Config_Select.h"

/* ============ PROJECT ============ */

/* ========= COMMS ========= */
#include "log/log.h"

/* ========= CONTROL ========= */
#include "control/motion_command.h"
#include "control/mode_manager.h"

/* ========= SAFETY ========= */
#include "safety/safety_manager.h"
#include "safety/obstacle_detection.h"

/* ========= INPUT ========= */
#include "input/bluetooth_speed_authority.h"

/* ========= SENSORS ========= */
#include "sensors/directional_scan.h"

/* ============ CORE ============ */
#include <Arduino.h>

/* =============== INTERNAL HELPERS =============== */
/* ============ AUTHORITY SCALING ============ */
static float compute_authority_scale(const MotionCommand& cmd) {
    SafetyState safety = SafetyManager::get_state();

    if (safety == SAFETY_EMERGENCY_STOP ||
        safety == SAFETY_INPUT_LOSS ||
        safety == SAFETY_CONNECTION_LOSS) {
        return 0.0f;
    }

    /* --- Autonomous: user slider does not apply --- */
    float speed_scale = ModeManager::is_autonomous()
        ? 1.0f
        : BluetoothSpeedAuthority::get_speed_scale();

    constexpr float SPEED_AUTHORITY_THRESHOLD =
        SPEED_AUTHORITY_THRESHOLD_USER / 1000.0f;

    if (!ModeManager::is_autonomous() &&
        speed_scale <= SPEED_AUTHORITY_THRESHOLD) {
        return speed_scale;
    }

    Proximity front = ObstacleDetection::get_front();
    Proximity rear  = ObstacleDetection::get_rear();

    bool front_slow = front.in_slow_zone;
    bool rear_slow  = rear.in_slow_zone;

    /* --- Directional front slow zone --- */
    if (front_slow) {
        ScanDir dir = DirectionalScan::current_scan_dir();

        if (DirectionalScan::is_sweeping()) {
            front_slow = cmd.forward > 0.0f;
        } else {
            switch (dir) {
                case ScanDir::FRONT:
                    front_slow = cmd.forward > 0.0f;
                    break;

                case ScanDir::FRONT_LEFT:
                    front_slow = cmd.forward > 0.0f ||
                                 cmd.strafe < 0.0f;
                    break;

                case ScanDir::FRONT_RIGHT:
                    front_slow = cmd.forward > 0.0f ||
                                 cmd.strafe > 0.0f;
                    break;

                case ScanDir::LEFT:
                    front_slow = cmd.strafe < 0.0f;
                    break;

                case ScanDir::RIGHT:
                    front_slow = cmd.strafe > 0.0f;
                    break;

                case ScanDir::NONE:
                default:
                    front_slow = cmd.forward > 0.0f;
                    break;
            }
        }
    }

    if (front_slow || rear_slow) {
        speed_scale *= OA_SOFT_AUTHORITY;
    }

    return constrain(speed_scale, 0.0f, 1.0f);
}

/* =============== PUBLIC API =============== */
namespace MotionPolicy {

MotionCommand apply_safety(MotionCommand cmd) {
    
    /* --- HARD STOPS --- */
    SafetyState safety = SafetyManager::get_state();
    if (safety == SAFETY_EMERGENCY_STOP ||
        safety == SAFETY_INPUT_LOSS ||
        safety == SAFETY_CONNECTION_LOSS) {
        LOG_D(Log::Ch::CH_SAF, "HALT REASON=FAULT");
        return {0.0f, 0.0f, 0.0f, StopMode::SHORT_BRAKE};
    }

    /* --- OBSTACLE STOP ZONES (STATELESS) --- */
    #if ENABLE_OBSTACLE_AVOIDANCE
        Proximity front = ObstacleDetection::get_front();
        Proximity rear  = ObstacleDetection::get_rear();

        /* Both sensors in stop zone → stop */
        if (front.in_stop_zone && rear.in_stop_zone) {
            return {0.0f, 0.0f, 0.0f, StopMode::SHORT_BRAKE};
        }

        /* --- Front stop zone: directional veto --- */
        if (front.in_stop_zone) {
            ScanDir dir = DirectionalScan::current_scan_dir();

            if (DirectionalScan::is_sweeping()) {
                if (cmd.forward > 0.0f) {
                    cmd.forward = 0.0f;
                }
            } else {
                switch (dir) {
                    case ScanDir::FRONT:
                        if (cmd.forward > 0.0f) {
                            cmd.forward = 0.0f;
                        }
                        break;

                    case ScanDir::FRONT_LEFT:
                        if (cmd.forward > 0.0f) {
                            cmd.forward = 0.0f;
                        }
                        if (cmd.strafe < 0.0f) {
                            cmd.strafe = 0.0f;
                        }
                        break;

                    case ScanDir::FRONT_RIGHT:
                        if (cmd.forward > 0.0f) {
                            cmd.forward = 0.0f;
                        }
                        if (cmd.strafe > 0.0f) {
                            cmd.strafe = 0.0f;
                        }
                        break;

                    case ScanDir::LEFT:
                        if (cmd.strafe < 0.0f) {
                            cmd.strafe = 0.0f;
                        }
                        break;

                    case ScanDir::RIGHT:
                        if (cmd.strafe > 0.0f) {
                            cmd.strafe = 0.0f;
                        }
                        break;

                    case ScanDir::NONE:
                    default:
                        if (cmd.forward > 0.0f) {
                            cmd.forward = 0.0f;
                        }
                        break;
                }
            }
        }

        /* Rear stop zone: block reverse, allow strafe/rotate */
        #if ENABLE_ULTRASONIC_REAR
            if (rear.in_stop_zone) {
                if (cmd.forward < 0.0f) {
                    cmd.forward = 0.0f;
                }
            }
        #endif // ENABLE_ULTRASONIC_REAR
    #endif // ENABLE_OBSTACLE_AVOIDANCE

    /* --- AUTHORITY SCALING --- */
    float scale = compute_authority_scale(cmd);
    cmd.forward *= scale;
    cmd.strafe  *= scale;
    cmd.rotate  *= scale;

    LOG_D(Log::Ch::CH_SAF, "SCALE=%.2f F=%.2f S=%.2f R=%.2f",
        (double)scale, (double)cmd.forward,
        (double)cmd.strafe, (double)cmd.rotate);

    return cmd;
}

} // namespace MotionPolicy
