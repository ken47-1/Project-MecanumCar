/* ==================== obstacle_detection.h ==================== */
#pragma once

/* =============== INCLUDES =============== */

/* ============ CONFIG ============ */
#include "config/Config_Select.h"

/* ============ CORE ============ */
#include <stdint.h>

/* =============== TYPES =============== */
/* ============ STRUCTS ============ */
struct Proximity {
    uint16_t distance_cm;   // EMA-filtered reading (telemetry)
    bool in_slow_zone;      // Derived from RAW reading (stable via hysteresis)
    bool in_stop_zone;      // Derived from RAW reading (stable via hysteresis)
};

#if ENABLE_OBSTACLE_AVOIDANCE

/* =============== API =============== */
namespace ObstacleDetection {
    void init();
    void update(uint32_t now);
    Proximity get_front();
    Proximity get_rear();
}

#else

/* =============== API =============== */
namespace ObstacleDetection {
    inline void init() {}
    inline void update(uint32_t) {}
    inline Proximity get_front() { return { DISTANCE_FALLBACK_CM, false, false }; }
    inline Proximity get_rear()  { return { DISTANCE_FALLBACK_CM, false, false }; }
}

#endif // ENABLE_OBSTACLE_AVOIDANCE
