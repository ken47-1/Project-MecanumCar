/* ==================== motor_control.h ==================== */
#pragma once

/* =============== INCLUDES =============== */

/* ============ PROJECT ============ */

/* ========= CONTROL ========= */
#include "control/motor_hardware.h"
#include "control/motion_command.h"

/* =============== API =============== */
namespace MotorControl {
    void init(MotorHardware& hw);
    void immediate_coast();
    void immediate_brake();
    void apply_command(const MotionCommand& cmd);
    void apply_command_instant(const MotionCommand& cmd);
    void update();

    bool is_moving();
}
