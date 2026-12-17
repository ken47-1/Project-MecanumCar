/* ==================== mode_manager.cpp ==================== */
#include "control/mode_manager.h"

/* =============== INCLUDES =============== */

/* ============ CONFIG ============ */
#include "config/Config_Select.h"

/* ============ PROJECT ============ */

/* ========= COMMS ========= */
#include "comms/comms.h"

/* ========= CONTROL ========= */
#include "control/motor_control.h"
#include "control/autonomous_controller.h"

/* ========= SENSORS ========= */
#include "sensors/directional_scan.h"

/* ============ CORE ============ */
#include <Arduino.h>

namespace ModeManager {

/* =============== INTERNAL STATE =============== */
/* ============ STATIC VARS ============ */
static DriveMode current_mode = DriveMode::MANUAL;

/* =============== PUBLIC API =============== */
/* ============ LIFECYCLE ============ */
void init() {
    current_mode = DriveMode::MANUAL;
    Comms::system.println(F("ModeManager INIT"));
}

/* ============ STATE ============ */
void set(DriveMode mode, uint32_t now) {
    if (mode == current_mode) {
        return;
    }

    current_mode = mode;

    MotorControl::immediate_brake(now);

    if (mode == DriveMode::AUTONOMOUS) {
        AutonomousController::reset();
        Comms::system.println(F("Mode: AUTONOMOUS"));
    } else {
        DirectionalScan::reset();
        Comms::system.println(F("Mode: MANUAL"));
    }
}

DriveMode get() {
    return current_mode;
}

bool is_autonomous() {
    return current_mode == DriveMode::AUTONOMOUS;
}

} // namespace ModeManager
