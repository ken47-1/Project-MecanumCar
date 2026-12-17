/* ==================== input_watchdog.h ==================== */
#pragma once

/* =============== INCLUDES =============== */

/* ============ CONFIG ============ */
#include "config/Config_Select.h"

/* ============ CORE ============ */
#include <stdint.h>

#if ENABLE_INPUT_WATCHDOG

/* =============== API =============== */
/* ============ CLASSES ============ */
class InputWatchdog {
public:
    explicit InputWatchdog(uint32_t timeout_ms);

    /* ============ Control ============ */
    void feed(uint32_t now);
    void reset(uint32_t now);
    void enable(bool state, uint32_t now);
    void update(uint32_t now);

    /* ============ Status ============ */
    bool is_expired(uint32_t now) const;

private:
    uint32_t _timeout_ms;
    uint32_t _last_seen;
    bool     _armed;
    bool     _enabled;
};

#else

/* ============ STUBS ============ */
class InputWatchdog {
public:
    explicit InputWatchdog(uint32_t) {}
    void feed(uint32_t) {}
    void reset(uint32_t) {}
    void enable(bool, uint32_t) {}
    void update(uint32_t) {}
    bool is_expired(uint32_t) const { return false; }
};

#endif // ENABLE_INPUT_WATCHDOG
