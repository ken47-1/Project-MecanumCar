/* ==================== autonomous_controller.h ==================== */
#pragma once

/* =============== INCLUDES =============== */

/* ============ CONFIG ============ */
#include "config/Config_Select.h"

/* =============== TYPES =============== */
/* ============ FORWARD DECLS ============ */
class InputWatchdog;

#if ENABLE_AUTONOMOUS_MODE

/* =============== API =============== */
namespace AutonomousController {
    /* ============ Lifecycle ============ */
    void reset();

    /* ============ Logic ============ */
    void update(InputWatchdog& watchdog, uint32_t now);
}

#else

/* =============== API =============== */
namespace AutonomousController {
    inline void reset() {}
    inline void update(InputWatchdog&, uint32_t) {}
}

#endif // ENABLE_AUTONOMOUS_MODE
