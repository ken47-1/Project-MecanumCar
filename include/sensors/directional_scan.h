/* ==================== directional_scan.h ==================== */
#pragma once

/* =============== INCLUDES =============== */

/* ============ CONFIG ============ */
#include "config/Config_Select.h"

/* ============ PROJECT ============ */

/* ========= CONTROL ========= */
#include "control/motion_command.h"

/* ========= SENSORS ========= */
#include "sensors/ultrasonic.h"

/* =============== TYPES =============== */
/* ============ STRUCTS ============ */
struct SweepResult {
    uint16_t front_left;
    uint16_t front;
    uint16_t front_right;
    uint16_t left;
    uint16_t right;
};

#if ENABLE_DIRECTIONAL_SCAN

/* =============== API =============== */
namespace DirectionalScan {
    void init();
    void reset();
    void set_hold(bool state);
    void update(const MotionCommand& cmd, uint32_t now);
    ScanDir current_scan_dir();
    void start_sweep(uint32_t now);
    bool sweep_ready();
    SweepResult consume_sweep_result();
    void update_sweep(uint32_t now);
    bool is_settled(uint32_t now);
    bool is_sweeping();
}

#else

/* =============== API =============== */
namespace DirectionalScan {
    inline void init() {}
    inline void reset() {}
    inline void set_hold(bool) {}
    inline void update(const MotionCommand&, uint32_t) {}
    inline ScanDir current_scan_dir() { return ScanDir::NONE; }
    inline void start_sweep(uint32_t) {}
    inline bool sweep_ready() { return false; }
    inline SweepResult consume_sweep_result() { return {}; }
    inline void update_sweep(uint32_t) {}
    inline bool is_settled(uint32_t) { return true; }
    inline bool is_sweeping() { return false; }
}

#endif // ENABLE_DIRECTIONAL_SCAN
