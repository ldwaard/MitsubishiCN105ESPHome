// Tests for the 0xC9 capability decoder (capabilities.h).
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <string>
#include <vector>

#include "capabilities.h"

namespace {

using Payload = std::array<uint8_t, 16>;

// Captured replies.
const Payload PAA_A36BA1 = {0xC9, 0x03, 0x00, 0x20, 0x00, 0x0A, 0x07, 0x01, 0xEC, 0x25, 0xA6, 0xBC, 0x94, 0xB8, 0xA6, 0xB8};
const Payload SEZ_KD25VAQ = {0xC9, 0x03, 0x00, 0x03, 0x00, 0x14, 0x07, 0x05, 0, 0, 0, 0, 0, 0, 0, 0};
const Payload MSZ_LN25VG2V = {0xC9, 0x03, 0x00, 0x20, 0x00, 0x14, 0x17, 0xF5, 0x8C, 0x35, 0xA0, 0xBE, 0x94, 0xBE, 0xA0, 0xBE};
const Payload MSZ_GE35VA = {0xC9, 0x03, 0x00, 0x09, 0x04, 0x14, 0x07, 0x75, 0, 0, 0, 0, 0, 0, 0, 0};

std::vector<std::string> decode(const Payload& p) {
    std::vector<std::string> lines;
    const auto caps = esphome::cn105::decode_capabilities(p.data(), p.size());
    EXPECT_TRUE(caps.has_value());
    if (caps) esphome::cn105::log_capabilities(*caps, [&](const char* l) { lines.emplace_back(l); });
    return lines;
}

bool has(const std::vector<std::string>& lines, const std::string& line) {
    return std::find(lines.begin(), lines.end(), line) != lines.end();
}

TEST(Capabilities, FanSpeedCountsFromCaptures) {
    EXPECT_TRUE(has(decode(PAA_A36BA1), "  Fan speeds: 2"));
    EXPECT_TRUE(has(decode(SEZ_KD25VAQ), "  Fan speeds: 3"));
    EXPECT_TRUE(has(decode(MSZ_GE35VA), "  Fan speeds: 4"));
    EXPECT_TRUE(has(decode(MSZ_LN25VG2V), "  Fan speeds: 5"));
}

TEST(Capabilities, VaneAndInstallerFlags) {
    const auto paa = decode(PAA_A36BA1);
    EXPECT_TRUE(has(paa, "  Vertical vane: no"));
    EXPECT_TRUE(has(paa, "  Installer settings: yes"));
    EXPECT_TRUE(has(decode(MSZ_LN25VG2V), "  Vertical vane: yes"));
}

TEST(Capabilities, DisableBitsAreInverted) {
    Payload p = PAA_A36BA1;
    p[7] |= 0x02;
    p[8] |= 0x13;
    const auto lines = decode(p);
    EXPECT_TRUE(has(lines, "  Heat: no"));
    EXPECT_TRUE(has(lines, "  Dry: no"));
    EXPECT_TRUE(has(lines, "  Fan-only: no"));
    EXPECT_TRUE(has(lines, "  Auto fan speed: no"));
}

TEST(Capabilities, SetpointRanges) {
    const auto lines = decode(PAA_A36BA1);
    EXPECT_TRUE(has(lines, "  Cool/dry setpoint: 19.0 to 30.0 C"));
    EXPECT_TRUE(has(lines, "  Heat setpoint: 10.0 to 28.0 C"));
    EXPECT_TRUE(has(lines, "  Auto setpoint: 19.0 to 28.0 C"));
}

TEST(Capabilities, SetpointsNotReported) {
    EXPECT_TRUE(has(decode(SEZ_KD25VAQ), "  Setpoint limits: not reported"));
    Payload p = PAA_A36BA1;
    p[14] = p[15] = 0;
    EXPECT_TRUE(has(decode(p), "  Auto setpoint: not reported"));
}

TEST(Capabilities, UnknownFanBits) {
    Payload p = SEZ_KD25VAQ;
    p[7] |= 0x10;
    p[9] |= 0x02;  // bits A and C: not in the known table
    EXPECT_TRUE(has(decode(p), "  Fan speeds: unknown (bits 5)"));
    const auto c = esphome::cn105::decode_capabilities(p.data(), p.size());
    ASSERT_TRUE(c);
    EXPECT_EQ(c->fan_speeds, 0);
}

TEST(Capabilities, RejectsOtherPayloads) {
    Payload other = PAA_A36BA1;
    other[0] = 0xCD;
    EXPECT_FALSE(esphome::cn105::decode_capabilities(other.data(), other.size()));
    EXPECT_FALSE(esphome::cn105::decode_capabilities(PAA_A36BA1.data(), 15));
    EXPECT_FALSE(esphome::cn105::decode_capabilities(nullptr, 16));
}

TEST(Capabilities, FieldsAreAccessible) {
    const auto c = esphome::cn105::decode_capabilities(PAA_A36BA1.data(), PAA_A36BA1.size());
    ASSERT_TRUE(c);
    EXPECT_TRUE(c->heat);
    EXPECT_FALSE(c->vertical_vane);
    EXPECT_EQ(c->fan_speeds, 2);
    ASSERT_TRUE(c->heat_setpoint);
    EXPECT_FLOAT_EQ(c->heat_setpoint->min, 10.0f);
    EXPECT_FLOAT_EQ(c->heat_setpoint->max, 28.0f);
    EXPECT_EQ(c->raw, PAA_A36BA1);
}

}  // namespace
