/* ==================== bluetooth_command_parser.h ==================== */
#pragma once

/* =============== INCLUDES =============== */

/* ============ CORE ============ */
#include <stdint.h>

/* =============== TYPES =============== */
/* ============ FORWARD DECLS ============ */
class InputWatchdog;

/* =============== API =============== */
namespace BluetoothCommandParser {
    void handle(InputWatchdog& watchdog, uint32_t now);
}
