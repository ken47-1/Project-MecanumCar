/* ==================== motor_ramp.h ==================== */
#pragma once

/* =============== INCLUDES =============== */

/* ============ CORE ============ */
#include <stdint.h>

/* =============== TYPES =============== */
/* ============ STRUCTS ============ */
struct MotorSet {
    float fl, fr, rl, rr;
};

/* =============== API =============== */
namespace MotorRamp {
    void reset(uint32_t now);
    void set_target(const MotorSet& target);
    void snap_to_target(uint32_t now);
    void update(uint32_t now);
    MotorSet current();
    MotorSet target();
}
