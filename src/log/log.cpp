/* ==================== log.cpp ==================== */
#include "log/log.h"

/* =============== INCLUDES =============== */

/* ============ CONFIG ============ */
#include "config/LogConfig_Select.h"

/* ============ PROJECT ============ */

/* ========= COMMS ========= */
#include "comms/comms.h"

/* ============ CORE ============ */
#include <Arduino.h>

#if LOG_ENABLED
#include <stdarg.h>
#include <stdio.h>
#endif

/* =============== INTERNAL STATE =============== */
/* ============ STATIC VARS ============ */
static uint8_t levelMask_   = 0;
static uint8_t channelMask_ = 0;

/* ============ RATE LIMIT ============ */
static uint32_t last_emit_ms_[4] = {0, 0, 0, 0};
static const uint32_t rate_ms_[4] = {
    LOG_RATE_LIMIT_D,
    LOG_RATE_LIMIT_I,
    LOG_RATE_LIMIT_W,
    LOG_RATE_LIMIT_E
};

/* =============== INTERNAL HELPERS =============== */
/* ============ LOGIC ============ */
#if LOG_ENABLED

static const char lvl_char(Log::Lvl l) {
    switch (l) {
        case Log::Lvl::D: return 'D';
        case Log::Lvl::I: return 'I';
        case Log::Lvl::W: return 'W';
        case Log::Lvl::E: return 'E';
        default:          return '?';
    }
}

/* 4 chars, space-padded */
static const char* tag_of(Log::Ch c) {
    switch (c) {
        case Log::Ch::CH_COM: return "COM ";
        case Log::Ch::CH_INP: return "INP ";
        case Log::Ch::CH_MOT: return "MOT ";
        case Log::Ch::CH_RMP: return "RMP ";
        case Log::Ch::CH_PID: return "PID ";
        case Log::Ch::CH_SNR: return "SNR ";
        case Log::Ch::CH_SAF: return "SAF ";
        case Log::Ch::CH_WDG: return "WDG ";
        default:              return "??? ";
    }
}

#endif

/* =============== PUBLIC API =============== */
namespace Log {

void init() {
    /* I, W, E on. D off. All channels on. */
    levelMask_   = (1u << (uint8_t)Lvl::I)
                 | (1u << (uint8_t)Lvl::W)
                 | (1u << (uint8_t)Lvl::E);
    channelMask_ = 0xFF;
}

void reset() {
    levelMask_   = 0;
    channelMask_ = 0;
    for (uint8_t i = 0; i < 4; i++) {
        last_emit_ms_[i] = 0;
    }
}

bool enabled(Lvl l, Ch c) {
    if ((uint8_t)l >= (uint8_t)Lvl::COUNT) return false;
    if ((uint8_t)c >= (uint8_t)Ch::COUNT)  return false;
    return ((levelMask_   & (1u << (uint8_t)l)) != 0)
        && ((channelMask_ & (1u << (uint8_t)c)) != 0);
}

bool isLevelEnabled(Lvl l) {
    if ((uint8_t)l >= (uint8_t)Lvl::COUNT) {
        return false;
    }
    return (levelMask_ & (1u << (uint8_t)l)) != 0;
}

bool isChannelEnabled(Ch c) {
    if ((uint8_t)c >= (uint8_t)Ch::COUNT) {
        return false;
    }
    return (channelMask_ & (1u << (uint8_t)c)) != 0;
}

void setLevel(Lvl l, bool on) {
    if ((uint8_t)l >= (uint8_t)Lvl::COUNT) return;
    uint8_t bit = 1u << (uint8_t)l;
    if (on) levelMask_ |= bit; else levelMask_ &= ~bit;
}

void setChannel(Ch c, bool on) {
    if ((uint8_t)c >= (uint8_t)Ch::COUNT) return;
    uint8_t bit = 1u << (uint8_t)c;
    if (on) channelMask_ |= bit; else channelMask_ &= ~bit;
}

void setAllLevels(bool on)   { levelMask_   = on ? 0xFF : 0x00; }
void setAllChannels(bool on) { channelMask_ = on ? 0xFF : 0x00; }

void dump() {
    static const char* lvls[] = {"D", "I", "W", "E"};
    static const char* chs[] = {
        "COM", "INP", "MOT", "RMP", "PID", "SNR", "SAF", "WDG"
    };

    Comms::system.print(F("level mask:   0x"));
    Comms::system.println(levelMask_, HEX);
    Comms::system.print(F("channel mask: 0x"));
    Comms::system.println(channelMask_, HEX);

    for (uint8_t i = 0; i < (uint8_t)Lvl::COUNT; i++) {
        Comms::system.print(F("  "));
        Comms::system.print(lvls[i]);
        Comms::system.print(F(": "));
        Comms::system.println((levelMask_ & (1u << i)) ? F("ON") : F("OFF"));
    }
    for (uint8_t i = 0; i < (uint8_t)Ch::COUNT; i++) {
        Comms::system.print(F("  "));
        Comms::system.print(chs[i]);
        Comms::system.print(F(": "));
        Comms::system.println((channelMask_ & (1u << i)) ? F("ON") : F("OFF"));
    }
}

void dumpShort() {
    static const char* lvls[] = {"D", "I", "W", "E"};
    static const char* chs[]  = {
        "COM", "INP", "MOT", "RMP", "PID", "SNR", "SAF", "WDG"
    };

    Comms::system.print(F("Lvl:"));
    for (uint8_t i = 0; i < (uint8_t)Lvl::COUNT; i++) {
        if (levelMask_ & (1u << i)) {
            Comms::system.print(' ');
            Comms::system.print(lvls[i]);
        }
    }
    Comms::system.println();

    Comms::system.print(F("Ch: "));
    for (uint8_t i = 0; i < (uint8_t)Ch::COUNT; i++) {
        if (channelMask_ & (1u << i)) {
            Comms::system.print(chs[i]);
            Comms::system.print(' ');
        }
    }
    Comms::system.println();
}

#if LOG_ENABLED

void write(Lvl l, Ch c, const char* fmt, ...) {
    /* --- Rate Limit --- */
    uint8_t idx = (uint8_t)l;
    if (idx < 4 && rate_ms_[idx] > 0) {
        uint32_t now = millis();
        if (now - last_emit_ms_[idx] < rate_ms_[idx]) {
            return;
        }
        last_emit_ms_[idx] = now;
    }

    Comms::system.print('[');
    Comms::system.print(lvl_char(l));
    Comms::system.print(F("]["));
    Comms::system.print(tag_of(c));
    Comms::system.print(F("] "));

    char buf[LOG_BUFFER_SIZE];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    Comms::system.println(buf);
}

#endif

} // namespace Log
