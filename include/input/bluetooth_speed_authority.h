/* ==================== bluetooth_speed_authority.h ==================== */
#pragma once

/* =============== INCLUDES =============== */

/* ============ CONFIG ============ */
#include "config/Config_Select.h"

/* ============ CORE ============ */
#include <stdint.h>

#if ENABLE_INPUT_SPEED_AUTHORITY

/* =============== API =============== */
namespace BluetoothSpeedAuthority {
    bool  handle_char(char c, uint32_t now);
    float get_speed_scale();
    void  feedback_tick(uint32_t now);
}

#else

/* =============== API =============== */
namespace BluetoothSpeedAuthority {
    inline bool  handle_char(char, uint32_t) { return false; }
    inline float get_speed_scale() { return 1.0f; }
    inline void  feedback_tick(uint32_t) {}
}

#endif // ENABLE_INPUT_SPEED_AUTHORITY
