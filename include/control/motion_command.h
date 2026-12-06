/* ==================== motion_command.h ==================== */
#pragma once

/* =============== INCLUDES =============== */
/* ============ CORE ============ */
#include <stdint.h>

/* =============== TYPES =============== */
/* ============ ENUMS ============ */
enum class StopMode {
    NONE,
    RAMP_DOWN,
    SHORT_BRAKE
};

/* ============ STRUCTS ============ */
struct MotionCommand {
    float forward;   // -1 Backward, +1 Forward
    float strafe;    // -1 Left, +1 Right
    float rotate;    // -1 CCW, +1 CW
    StopMode stopMode = StopMode::NONE;
    
    MotionCommand(
        float f,
        float s,
        float r,
        StopMode mode
    ) : forward(f), strafe(s), rotate(r), stopMode(mode) {}
};
