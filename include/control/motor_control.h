/* ==================== motor_control.h ==================== */
#pragma once

/* =============== INCLUDES =============== */

/* ============ PROJECT ============ */

/* ========= CONTROL ========= */
#include "control/motor_hardware.h"
#include "control/motion_command.h"

/* ========= CORE ========= */
#include <stdint.h>

/* =============== API =============== */
namespace MotorControl {
    void init(MotorHardware& hw, uint32_t now);
    void immediate_coast(uint32_t now);
    void immediate_brake(uint32_t now);
    void apply_command(const MotionCommand& cmd, uint32_t now);
    void apply_command_instant(const MotionCommand& cmd, uint32_t now);
    void update(uint32_t now);

    bool is_moving();
}
