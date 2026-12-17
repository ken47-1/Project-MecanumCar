/* ==================== bluetooth_command_parser.cpp ==================== */
#include "input/bluetooth_command_parser.h"

/* =============== INCLUDES =============== */

/* ============ CONFIG ============ */
#include "config/Config_Select.h"

/* ============ PROJECT ============ */

/* ========= COMMS ========= */
#include "comms/comms.h"

/* ========= CONTROL ========= */
#include "control/mode_manager.h"
#include "control/motion_command.h"
#include "control/motor_control.h"

/* ========= INPUT ========= */
#include "input/input_watchdog.h"
#include "input/bluetooth_system_commands.h"
#include "input/bluetooth_button_input.h"
#include "input/bluetooth_speed_authority.h"

/* ========= SENSORS ========= */
#include "sensors/directional_scan.h"

namespace BluetoothCommandParser {

/* =============== PUBLIC API =============== */
void handle(InputWatchdog& watchdog, uint32_t now) {
    MotionCommand cmd = {0.0f, 0.0f, 0.0f, StopMode::NONE};
    bool valid_input    = false;
    bool motion_applied = false;

    /* --- Parsing Loop --- */
    uint8_t drained = 0;
    while (Comms::available() && drained < RX_DRAIN_MAX) {
        char c = (char)Comms::read();
        drained++;
        if (c == '\n' || c == '\r' || c == ' ') continue;

        /* --- System Commands --- */
        if (BluetoothSystemCommands::handle_char(c, watchdog, now)) {
            if (c == '!') {
                return;
            }

            valid_input = true;
            continue;
        }

        /* --- Speed Control --- */
        if (BluetoothSpeedAuthority::handle_char(c, now)) {
            valid_input = true;
            continue;
        }

        /* --- Button Input --- */
        if (BluetoothButtonInput::handle_char(c, cmd)) {
            motion_applied = true;
            valid_input    = true;
            continue;
        }
    }

    /* --- ARC TURNING --- */
    if (BluetoothSystemCommands::arc_turn_speed_dependent()) {
        float speed_factor = fabs(cmd.forward);
        float rotate_scale = SD_MAX_SCALE - (SD_MAX_SCALE - SD_MIN_SCALE) * speed_factor;
        cmd.rotate *= rotate_scale;
    } else {
        cmd.rotate *= FIXED_ROTATE_SCALE;
    }

    /* --- Autonomous Exit on Manual Input --- */
    if (ModeManager::is_autonomous() && motion_applied) {
        ModeManager::set(DriveMode::MANUAL, now);
    }

    /* --- Execution --- */
    if (!ModeManager::is_autonomous()) {

        /* --- Priority 1: Direct Manual Control --- */
        if (motion_applied) {
            DirectionalScan::update(cmd, now);
            MotorControl::apply_command(cmd, now);
        }
    }

    /* --- Watchdog (Standard Feed) --- */
    if (valid_input) {
        watchdog.feed(now);
    }
}

} // namespace BluetoothCommandParser
