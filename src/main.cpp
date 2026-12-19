/* ==================== main.cpp ==================== */

/* =============== INCLUDES =============== */

/* ============ CONFIG ============ */
#include "config/Config_Select.h"
#include "config/HardwareConfig_Select.h"

/* ============ PROJECT ============ */

/* ========= COMMS ========= */
#include "comms/comms.h"
#include "log/log.h"

/* ========= INPUT ========= */
#include "input/input_watchdog.h"
#include "input/bluetooth_command_parser.h"
#include "input/bluetooth_speed_authority.h"

/* ========= CONTROL ========= */
#include "control/mode_manager.h"
#include "control/motor_control.h"
#include "control/motor_ramp.h"
#include "control/motor_hardware.h"
#include "control/autonomous_controller.h"

/* ========= SENSORS ========= */
#include "sensors/ultrasonic.h"
#include "sensors/battery_voltage.h"
#include "sensors/directional_scan.h"
#include "sensors/encoder.h"
#include "sensors/odometry.h"

/* ========= SAFETY ========= */
#include "safety/safety_manager.h"
#include "safety/system_fault.h"
#include "safety/obstacle_detection.h"

/* ============ CORE ============ */
#include <Wire.h>

/* =============== INTERNAL STATE =============== */
/* ============ STATIC VARS ============ */
static MotorHardware motor_hw;
static InputWatchdog input_watchdog(INPUT_WATCHDOG_TIMEOUT_MS);

/* =============== PUBLIC API =============== */
/* ============ LIFECYCLE ============ */
void setup() {
    /* --- Time --- */
    const uint32_t now = millis();

    /* --- Comms & Bus --- */
    Comms::begin();
    Wire.begin();

    /* --- Logging --- */
    Log::init();

    /* --- Control System --- */
    SystemFault::init();
    motor_hw.init(now);
    MotorControl::init(motor_hw, now);
    ModeManager::init();

    /* --- Navigation & Safety --- */
    Ultrasonic::init();
    Encoder::init(now);
    Odometry::init();
    DirectionalScan::init();
    ObstacleDetection::init();
    SafetyManager::init(now);

    /* --- Watchdog Activation --- */
    input_watchdog.enable(true, now);
    input_watchdog.feed(now);   // Prevent false INPUT_LOSS at startup
}

/* ============ begin / update ============ */
void loop() {
    /* --- Time --- */
    const uint32_t now = millis();

    /* --- Input Processing --- */
    BluetoothCommandParser::handle(input_watchdog, now);

    /* --- Safety & Watchdog Ticks --- */
    input_watchdog.update(now);

    /* --- Speed feedback keepalive --- */
    BluetoothSpeedAuthority::feedback_tick(now);

    /* --- HC-05 Connection Status (if enabled) --- */
    #if ENABLE_HC05_STATE_PIN
        if (!Comms::is_connected()) {
            SafetyManager::set_connection_loss(true);
        } else {
            SafetyManager::set_connection_loss(false);
        }
    #endif

    /* --- Obstacle Detection & Safety --- */
    /* Read ultrasonic sensors, apply hysteresis, update proximity flags */
    ObstacleDetection::update(now);

    /* Aggregate all fault states (E-STOP, INPUT_LOSS, CONNECTION_LOSS) */
    SafetyManager::update(now);

    /* --- Battery Monitoring --- */
    #if ENABLE_BATTERY_MONITOR
        BatteryVoltage::report(now);
        BatteryVoltage::clear_sample();
    #endif

    /* --- Mode-Specific Logic --- */
    AutonomousController::update(input_watchdog, now);

    /* --- Hardware Execution --- */
    MotorRamp::update(now);
    MotorControl::update(now);

    /* --- Odometry Update --- */
    Odometry::update();
}