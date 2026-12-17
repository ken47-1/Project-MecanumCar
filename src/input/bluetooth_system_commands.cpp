/* ==================== bluetooth_system_commands.cpp ==================== */
#include "input/bluetooth_system_commands.h"

/* =============== INCLUDES =============== */

/* ============ CONFIG ============ */
#include "config/Config_Select.h"

/* ============ PROJECT ============ */

/* ========= COMMS ========= */
#include "comms/comms.h"
#include "log/log.h"

/* ========= CONTROL ========= */
#include "control/mode_manager.h"
#if ENABLE_ENCODERS
    #include "control/motor_pid.h"
#endif

/* ========= SAFETY ========= */
#include "safety/system_fault.h"
#include "safety/safety_manager.h"

/* ========= INPUT ========= */
#include "input/input_watchdog.h"

/* ============ CORE ============ */
#include <Arduino.h>
#include <stdint.h>

namespace BluetoothSystemCommands {

/* =============== INTERNAL STATE =============== */
/* ============ STATIC VARS ============ */
static bool awaiting_log_cmd              = false;
static bool awaiting_level_cmd            = false;
static bool arc_turn_speed_dependent_flag = ARC_TURN_DEFAULT_MODE;

/* =============== INTERNAL HELPERS =============== */
/* ============ LOGIC ============ */
static void toggle_ch(Log::Ch c) {
    Log::setChannel(c, !Log::isChannelEnabled(c));
}

/* =============== PUBLIC API =============== */
/* ============ STATE ============ */
bool arc_turn_speed_dependent() {
    return arc_turn_speed_dependent_flag;
}

void set_arc_turn_speed_dependent(bool value) {
    arc_turn_speed_dependent_flag = value;
}

bool handle_char(char c, InputWatchdog& watchdog, uint32_t now) {
    /* ============ LOG TOGGLE ============ */
    /* Intercept first. 'GP' must not fall through to the 'P' PID toggle. */
    if (awaiting_log_cmd) {
        awaiting_log_cmd = false;
        bool verbose = false;

        if (c == 'L') {
            awaiting_level_cmd = true;
            return true;
        }

        switch (c) {
            case 'C': toggle_ch(Log::Ch::CH_COM);  break;
            case 'I': toggle_ch(Log::Ch::CH_INP);  break;
            case 'M': toggle_ch(Log::Ch::CH_MOT);  break;
            case 'R': toggle_ch(Log::Ch::CH_RMP);  break;
            case 'P': toggle_ch(Log::Ch::CH_PID);  break;
            case 'S': toggle_ch(Log::Ch::CH_SNR);  break;
            case 'F': toggle_ch(Log::Ch::CH_SAF);  break;
            case 'W': toggle_ch(Log::Ch::CH_WDG);  break;
            case 'G': verbose = true;              break;
            case '+': Log::setAllChannels(true);   break;
            case '-': Log::setAllChannels(false);  break;
            default: break;
        }
        if (verbose) {
            Log::dump();
        } else {
            Log::dumpShort();
        }
        watchdog.feed(now);
        return true;
    }

    /* ============ LEVEL TOGGLE ============ */
    if (awaiting_level_cmd) {
        awaiting_level_cmd = false;
        switch (c) {
            case 'D': Log::setLevel(Log::Lvl::D, !Log::isLevelEnabled(Log::Lvl::D)); break;
            case 'I': Log::setLevel(Log::Lvl::I, !Log::isLevelEnabled(Log::Lvl::I)); break;
            case 'W': Log::setLevel(Log::Lvl::W, !Log::isLevelEnabled(Log::Lvl::W)); break;
            case 'E': Log::setLevel(Log::Lvl::E, !Log::isLevelEnabled(Log::Lvl::E)); break;
            default: break;
        }
        Log::dumpShort();    
        watchdog.feed(now);
        return true;
    }

    switch (c) {
        /* ============ LOG ============ */
        case 'G':
            awaiting_log_cmd = true;
            awaiting_level_cmd = false;
            return true;

        /* ============ SAFETY & WATCHDOG ============ */
        case '!':
            SystemFault::trigger(SystemFaultReason::ESTOP, now);
            watchdog.feed(now);
            return true;

        case '?':
            SafetyManager::clear_emergency_stop();
            watchdog.feed(now);
            return true;

        /* ============ ARC TURN TOGGLE ============ */
        case 'T':
            arc_turn_speed_dependent_flag = !arc_turn_speed_dependent_flag;
            Comms::system.print(F("Arc turn: "));
            Comms::system.println(
                arc_turn_speed_dependent()
                    ? F("Speed-Dependent")
                    : F("Fixed"));
            watchdog.feed(now);
            return true;

        /* ============ PID TOGGLE ============ */
        case 'P':
            #if ENABLE_ENCODERS
                MotorPID::set_closed_loop(!MotorPID::is_closed_loop());
                Comms::system.print(F("PID: "));
                Comms::system.println(
                    MotorPID::is_closed_loop() ? F("closed") : F("open"));
                watchdog.feed(now);
                return true;
            #else
                Comms::system.println(F("ERROR: Encoders not compiled"));
                watchdog.feed(now);
                return false;
            #endif

        /* ============ DRIVE MODES ============ */
        case '1':
            #if ENABLE_AUTONOMOUS_MODE
                ModeManager::set(DriveMode::AUTONOMOUS, now);
                watchdog.feed(now);
                return true;
            #else
                Comms::system.println(F("ERROR: Autonomous mode not compiled"));
                watchdog.feed(now);
                return false;
            #endif

        case '0':
            ModeManager::set(DriveMode::MANUAL, now);
            watchdog.feed(now);
            return true;

        default:
            return false;
    }
}

} // namespace BluetoothSystemCommands
