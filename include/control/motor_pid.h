/* ==================== motor_pid.h ==================== */
#pragma once

/* =============== INCLUDES =============== */

/* ============ CONFIG ============ */
#include "config/Config_Select.h"

/* ============ PROJECT ============ */

/* ========= CONTROL ========= */
#include "control/motor_ramp.h"

/* ============ CORE ============ */
#include <stdint.h>

#if ENABLE_ENCODERS

/* =============== API =============== */
namespace MotorPID {
    /* --------- Lifecycle --------- */
    void reset();

    /* --------- Control --------- */
    MotorSet apply(const MotorSet& intent, uint32_t now);

    /* --------- Mode --------- */
    void set_closed_loop(bool enabled);
    bool is_closed_loop();
}

#else

/* =============== STUBS =============== */
namespace MotorPID {
    inline void reset() {}
    inline MotorSet apply(const MotorSet& intent, uint32_t) { return intent; }
    inline void set_closed_loop(bool) {}
    inline bool is_closed_loop() { return false; }
}

#endif // ENABLE_ENCODERS
