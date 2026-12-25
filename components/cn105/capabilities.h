#pragma once
// Decodes the 0xC9 payload of a 0x7B reply. Bit meanings are community
// reverse-engineering, not Mitsubishi documentation.
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string>

namespace esphome::cn105 {

// emit(const char*) is called once per line, so this can be unit tested without ESPHome.
template<typename Emit>
bool log_capabilities(const uint8_t* p, size_t len, Emit emit) {
    if (p == nullptr || len < 16 || p[0] != 0xC9) return false;
    char line[96];
    auto flag = [&](const char* name, bool on) {
        std::snprintf(line, sizeof(line), "  %s: %s", name, on ? "yes" : "no");
        emit(line);
    };

    std::string raw = "Capabilities reported by unit, raw:";
    for (size_t i = 0; i < 16; i++) {
        char hex[4];
        std::snprintf(hex, sizeof(hex), " %02X", p[i]);
        raw += hex;
    }
    emit(raw.c_str());

    flag("Heat", !(p[7] & 0x02));
    flag("Dry", !(p[8] & 0x01));
    flag("Fan-only", !(p[8] & 0x02));
    flag("Auto fan speed", !(p[8] & 0x10));
    flag("Vertical vane", p[7] & 0x20);
    flag("Vane swing", p[7] & 0x40);
    flag("Installer settings", p[8] & 0x20);
    flag("Test mode", p[8] & 0x40);
    flag("Dry temperature", p[8] & 0x80);
    flag("Status display", p[9] & 0x01);

    const int bits = ((p[7] & 0x10) >> 2) | ((p[8] & 0x08) >> 2) | ((p[9] & 0x02) >> 1);
    static const int speeds[8] = {3, 1, 2, 0, 4, 0, 5, 0};  // 0 = unknown combination
    if (speeds[bits]) std::snprintf(line, sizeof(line), "  Fan speeds: %d", speeds[bits]);
    else std::snprintf(line, sizeof(line), "  Fan speeds: unknown (bits %d)", bits);
    emit(line);

    if (p[8] & 0x04) {
        auto range = [&](const char* name, uint8_t lo, uint8_t hi) {
            // 0x00 is padding, not a temperature.
            if (lo == 0 || hi == 0) std::snprintf(line, sizeof(line), "  %s setpoint: not reported", name);
            else std::snprintf(line, sizeof(line), "  %s setpoint: %.1f to %.1f C", name, (lo - 128) / 2.0, (hi - 128) / 2.0);
            emit(line);
        };
        range("Cool/dry", p[10], p[11]);
        range("Heat", p[12], p[13]);
        range("Auto", p[14], p[15]);
    } else {
        emit("  Setpoint limits: not reported");
    }
    return true;
}

}  // namespace esphome::cn105
