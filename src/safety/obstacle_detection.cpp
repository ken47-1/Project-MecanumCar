/* ==================== obstacle_detection.cpp ==================== */
#include "safety/obstacle_detection.h"

#if ENABLE_OBSTACLE_AVOIDANCE

/* =============== INCLUDES =============== */

/* ============ CONFIG ============ */
#include "config/Config_Select.h"

/* ============ PROJECT ============ */

/* ========= COMMS ========= */
#include "comms/comms.h"
#include "log/log.h"

/* ========= SENSORS ========= */
#include "sensors/ultrasonic.h"
#include "sensors/directional_scan.h"

/* ============ CORE ============ */
#include <Arduino.h>

namespace ObstacleDetection {

/* =============== INTERNAL STATE =============== */
/* ============ FRONT SENSOR ============ */
static Proximity front_cache = { DISTANCE_FALLBACK_CM, false, false };
static bool     front_in_slow = false;
static bool     front_in_stop = false;
static uint32_t front_last_clear_slow_ms = 0;
static uint32_t front_last_clear_stop_ms = 0;

/* ============ REAR SENSOR ============ */
static Proximity rear_cache  = { DISTANCE_FALLBACK_CM, false, false };
static bool     rear_in_slow = false;
static bool     rear_in_stop = false;
static uint32_t rear_last_clear_slow_ms = 0;
static uint32_t rear_last_clear_stop_ms = 0;

/* =============== INTERNAL HELPERS =============== */
/* ============ HYSTERESIS ============ */
static void update_zone(
    uint16_t distance,
    uint16_t enter_threshold,
    uint16_t exit_threshold,
    bool& in_zone,
    uint32_t& last_clear_ms,
    uint32_t now
) {
    bool triggered = (distance <= enter_threshold);
    bool should_exit = (distance > exit_threshold);

    if (triggered) {
        in_zone = true;
        last_clear_ms = 0;  // reset clear timer
    } else if (should_exit && in_zone) {
        // Start/update clear timer
        if (last_clear_ms == 0) {
            last_clear_ms = now;
        }
        
        // Hold for OA_CLEAR_HOLD_MS before clearing
        if (now - last_clear_ms >= OA_CLEAR_HOLD_MS) {
            in_zone = false;
        }
    }
}

/* =============== PUBLIC API =============== */
void init() {
    front_in_slow = false;
    front_in_stop = false;
    front_last_clear_slow_ms = 0;
    front_last_clear_stop_ms = 0;

    rear_in_slow = false;
    rear_in_stop = false;
    rear_last_clear_slow_ms = 0;
    rear_last_clear_stop_ms = 0;

    Comms::system.println(F("ObstacleDetection INIT"));
}

void update(uint32_t now) {
    /* --- Sweep In Progress: Hold Front Cache --- */
    #if ENABLE_DIRECTIONAL_SCAN
    bool sweep_active = DirectionalScan::is_sweeping();
    #else
    bool sweep_active = false;
    #endif

    /* --- Rear Sensor: Always Polled --- */
    #if ENABLE_ULTRASONIC_REAR
    uint16_t rear_raw = Ultrasonic::get_rear_distance_raw_cm();
    #else
    uint16_t rear_raw = DISTANCE_FALLBACK_CM;
    #endif

    LOG_D(Log::Ch::CH_SNR, "FRONT_DIR=%d SWEEP=%d",
          (int)Ultrasonic::scan_get_direction(), sweep_active);

    /* --- Rear Zones --- */
    update_zone(rear_raw, REAR_SLOW_ENTER_CM, REAR_SLOW_EXIT_CM,
                rear_in_slow, rear_last_clear_slow_ms, now);
    update_zone(rear_raw, REAR_STOP_ENTER_CM, REAR_STOP_EXIT_CM,
                rear_in_stop, rear_last_clear_stop_ms, now);

    rear_cache.distance_cm = Ultrasonic::apply_rear_ema(rear_raw);
    rear_cache.in_slow_zone = rear_in_slow;
    rear_cache.in_stop_zone = rear_in_stop;

    /* --- Front Sensor: Only When Servo Is At FRONT And Not Sweeping --- */
    bool front_poll_ok = !sweep_active
                      && (Ultrasonic::scan_get_direction() == ScanDir::FRONT);

    if (front_poll_ok) {
        uint16_t front_raw = Ultrasonic::get_front_distance_raw_cm();

        LOG_D(Log::Ch::CH_SNR, "FRONT=%u REAR=%u", front_raw, rear_raw);

        update_zone(front_raw, FRONT_SLOW_ENTER_CM, FRONT_SLOW_EXIT_CM,
                    front_in_slow, front_last_clear_slow_ms, now);
        update_zone(front_raw, FRONT_STOP_ENTER_CM, FRONT_STOP_EXIT_CM,
                    front_in_stop, front_last_clear_stop_ms, now);

        front_cache.distance_cm = Ultrasonic::apply_front_ema(front_raw);
        front_cache.in_slow_zone = front_in_slow;
        front_cache.in_stop_zone = front_in_stop;
    } else {
        /* Servo off-axis. Front zone flags are stale. */
        front_in_slow = false;
        front_in_stop = false;
        front_cache.in_slow_zone = false;
        front_cache.in_stop_zone = false;
    }

    LOG_D(Log::Ch::CH_SAF, "F_SLOW=%d F_STOP=%d R_SLOW=%d R_STOP=%d",
              front_in_slow, front_in_stop, rear_in_slow, rear_in_stop);
}

Proximity get_front() {
    return front_cache;
}

Proximity get_rear() {
    return rear_cache;
}

} // namespace ObstacleDetection

#endif // ENABLE_OBSTACLE_AVOIDANCE
