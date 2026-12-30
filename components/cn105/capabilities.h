#pragma once
// Decodes the 0xC9 payload of a 0x7B reply. Bit meanings are community
// reverse-engineering, not Mitsubishi documentation.
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>

namespace esphome::cn105 {

struct SetpointRange {
    float min;  // °C
    float max;  // °C
};

// What the unit reports. A unit may not accept everything it reports.
struct Capabilities {
    std::array<uint8_t, 16> raw{};

    bool heat{false};
    bool dry{false};
    bool fan_only{false};
    bool auto_fan_speed{false};
    bool vertical_vane{false};
    bool vane_swing{false};
    bool installer_settings{false};
    bool test_mode{false};
    bool dry_temperature{false};
    bool status_display{false};

    uint8_t fan_speeds{0};  // 0: unknown bit combination

    // Empty: not reported by the unit.
    std::optional<SetpointRange> cool_dry_setpoint;
    std::optional<SetpointRange> heat_setpoint;
    std::optional<SetpointRange> auto_setpoint;
};

inline std::optional<Capabilities> decode_capabilities(const uint8_t* p, size_t len) {
    if (p == nullptr || len < 16 || p[0] != 0xC9) return std::nullopt;

    Capabilities c;
    for (size_t i = 0; i < c.raw.size(); i++) c.raw[i] = p[i];

    c.heat = !(p[7] & 0x02);
    c.dry = !(p[8] & 0x01);
    c.fan_only = !(p[8] & 0x02);
    c.auto_fan_speed = !(p[8] & 0x10);
    c.vertical_vane = p[7] & 0x20;
    c.vane_swing = p[7] & 0x40;
    c.installer_settings = p[8] & 0x20;
    c.test_mode = p[8] & 0x40;
    c.dry_temperature = p[8] & 0x80;
    c.status_display = p[9] & 0x01;

    const int bits = ((p[7] & 0x10) >> 2) | ((p[8] & 0x08) >> 2) | ((p[9] & 0x02) >> 1);
    static constexpr uint8_t SPEEDS[8] = {3, 1, 2, 0, 4, 0, 5, 0};  // 0 = unknown combination
    c.fan_speeds = SPEEDS[bits];

    if (p[8] & 0x04) {
        auto range = [](uint8_t lo, uint8_t hi) -> std::optional<SetpointRange> {
            if (lo == 0 || hi == 0) return std::nullopt;  // padding, not a temperature
            return SetpointRange{(lo - 128) / 2.0f, (hi - 128) / 2.0f};
        };
        c.cool_dry_setpoint = range(p[10], p[11]);
        c.heat_setpoint = range(p[12], p[13]);
        c.auto_setpoint = range(p[14], p[15]);
    }
    return c;
}

// emit(const char*) is called once per line, so this can be unit tested without ESPHome.
template<typename Emit>
void log_capabilities(const Capabilities& c, Emit emit) {
    char line[96];
    auto flag = [&](const char* name, bool on) {
        std::snprintf(line, sizeof(line), "  %s: %s", name, on ? "yes" : "no");
        emit(line);
    };

    std::string raw = "Capabilities reported by unit, raw:";
    for (uint8_t byte : c.raw) {
        char hex[4];
        std::snprintf(hex, sizeof(hex), " %02X", byte);
        raw += hex;
    }
    emit(raw.c_str());

    flag("Heat", c.heat);
    flag("Dry", c.dry);
    flag("Fan-only", c.fan_only);
    flag("Auto fan speed", c.auto_fan_speed);
    flag("Vertical vane", c.vertical_vane);
    flag("Vane swing", c.vane_swing);
    flag("Installer settings", c.installer_settings);
    flag("Test mode", c.test_mode);
    flag("Dry temperature", c.dry_temperature);
    flag("Status display", c.status_display);

    if (c.fan_speeds != 0) {
        std::snprintf(line, sizeof(line), "  Fan speeds: %d", c.fan_speeds);
    } else {
        const int bits = ((c.raw[7] & 0x10) >> 2) | ((c.raw[8] & 0x08) >> 2) | ((c.raw[9] & 0x02) >> 1);
        std::snprintf(line, sizeof(line), "  Fan speeds: unknown (bits %d)", bits);
    }
    emit(line);

    if (!(c.raw[8] & 0x04)) {
        emit("  Setpoint limits: not reported");
        return;
    }
    auto range = [&](const char* name, const std::optional<SetpointRange>& r) {
        if (r) std::snprintf(line, sizeof(line), "  %s setpoint: %.1f to %.1f C", name, r->min, r->max);
        else std::snprintf(line, sizeof(line), "  %s setpoint: not reported", name);
        emit(line);
    };
    range("Cool/dry", c.cool_dry_setpoint);
    range("Heat", c.heat_setpoint);
    range("Auto", c.auto_setpoint);
}

}  // namespace esphome::cn105
