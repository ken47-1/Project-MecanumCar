/* ==================== battery_voltage.h ==================== */
#pragma once

/* =============== INCLUDES =============== */

/* ============ CONFIG ============ */
#include "config/Config_Select.h"

#if ENABLE_BATTERY_MONITOR

/* =============== API =============== */
namespace BatteryVoltage {
    float get_voltage();
    bool is_low();
    void report(uint32_t now);
    void clear_sample();
}

#else

/* =============== API =============== */
namespace BatteryVoltage {
    inline float get_voltage() { return BATTERY_VOLTAGE_MAX; }
    inline bool is_low() { return false; }
    inline void report(uint32_t) {}
    inline void clear_sample() {}
}

#endif // ENABLE_BATTERY_MONITOR
