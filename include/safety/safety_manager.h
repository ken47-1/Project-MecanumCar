/* ==================== safety_manager.h ==================== */
#pragma once

/* =============== INCLUDES =============== */

/* ============ CORE ============ */
#include <stdint.h>

/* =============== TYPES =============== */
/* ============ ENUMS ============ */
enum SafetyState {
    SAFETY_CLEAR,
    SAFETY_INPUT_LOSS,
    SAFETY_CONNECTION_LOSS,
    SAFETY_EMERGENCY_STOP
};

/* =============== API =============== */
namespace SafetyManager {
    /* ============ Lifecycle ============ */
    void init(uint32_t now);
    
    /* ============ Logic / Polling ============ */
    void update(uint32_t now);
    
    /* ============ State Access ============ */
    SafetyState get_state();
    float get_min_voltage();

    /* ============ State Modification ============ */
    void refresh();
    void set_input_loss(bool active);
    void set_connection_loss(bool active);
    void clear_emergency_stop();
}
