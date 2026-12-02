#include "scan135/config/device_config.hpp"
#include "scan135/error.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <string>

namespace scan135::config {
namespace {

using genesys::RegisterWrite;
using ::testing::ElementsAre;

constexpr std::uint16_t kVid = 0x07b3;
constexpr std::uint16_t kPid = 0x1436;

// Miniature version of the vendor model file layout.
constexpr const char* kModel = R"(REGEDIT4
[HKEY_LOCAL_MACHINE\SOFTWARE\Film Scanner\A81\VxD\VID_07b3&PID_1436]
"0"=hex:01,22,02,78
"3b"=hex:00,00
"HwDpi"="7200"
"LineGain"="0x10000,0x10000,0x10000"
"HomeCarriageStep"="1,-10"

[HKEY_LOCAL_MACHINE\SOFTWARE\Film Scanner\A81\VxD\VID_07b3&PID_1436\Positive]
"LINEGAIN"="0xd600,0xd600,0xd600"
"32.20"=hex:20

[HKEY_LOCAL_MACHINE\SOFTWARE\Film Scanner\A81\VxD\VID_07b3&PID_1436\Positive\Color\1200]
"#INCLUDE"="..\\..\\..\\Speed2"
"3b"=hex:00,01

[HKEY_LOCAL_MACHINE\SOFTWARE\Film Scanner\A81\VxD\VID_07b3&PID_1436\Speed2]
"3b"=hex:02,00
"52"=hex:0f,02
"@"=hex:00,f8,01,80
"SYSTEMCLOCK"="60"

[HKEY_LOCAL_MACHINE\SOFTWARE\Film Scanner\A81\VxD\VID_07b3&PID_1436\Add-On]
"MinDPI"="300,300,300,100"
)";

auto make_config(const char* text = kModel) -> DeviceConfig
{
    return {RegistryIni::parse(text), kVid, kPid};
}

TEST(DeviceConfig, FindsDeviceRootSection)
{
    EXPECT_EQ(make_config().root_section(), "HKEY_LOCAL_MACHINE\\SOFTWARE\\Film Scanner\\A81\\VxD\\VID_07b3&PID_1436");
}

TEST(DeviceConfig, MissingDeviceThrows)
{
    EXPECT_THROW(DeviceConfig(RegistryIni::parse(kModel), kVid, 0x9999), ConfigError);
}

TEST(DeviceConfig, AmbiguousDeviceThrows)
{
    EXPECT_THROW(make_config("[a\\VID_07b3&PID_1436]\n[b\\VID_07b3&PID_1436]\n"), ConfigError);
}

TEST(DeviceConfig, ResolveMergesChainWithIncludeAndOverrides)
{
    const Settings s = make_config().resolve("Positive/Color/1200");

    // Root value survives.
    EXPECT_EQ(get_string(s, "HwDpi"), "7200");
    // Positive overrides root (case-insensitive keys).
    EXPECT_EQ(get_string(s, "LineGain"), "0xd600,0xd600,0xd600");
    // Included Speed2 values are present...
    EXPECT_EQ(get_string(s, "SystemClock"), "60");
    // ...but the including section's own value wins over the include.
    EXPECT_THAT(std::get<std::vector<std::uint8_t>>(s.at("3b")), ElementsAre(0x00, 0x01));
    // The include directive itself is not exposed.
    EXPECT_EQ(s.count("#include"), 0U);
}

TEST(DeviceConfig, MissingIntermediateLevelIsSkipped)
{
    // "Positive\Color" has no section of its own.
    EXPECT_NO_THROW(static_cast<void>(make_config().resolve("Positive\\Color\\1200")));
}

TEST(DeviceConfig, UnknownModeThrows)
{
    EXPECT_THROW(static_cast<void>(make_config().resolve("Positive/Color/9600")), ConfigError);
}

TEST(DeviceConfig, RelativeModePathRejected)
{
    EXPECT_THROW(static_cast<void>(make_config().resolve("Positive/../Add-On")), ConfigError);
}

TEST(DeviceConfig, IncludeEscapingRootRejected)
{
    const char* text = "[x\\VID_07b3&PID_1436]\n[x\\VID_07b3&PID_1436\\m]\n\"#INCLUDE\"=\"..\\\\..\\\\other\"\n[x\\other]\n";
    EXPECT_THROW(static_cast<void>(make_config(text).resolve("m")), ConfigError);
}

TEST(DeviceConfig, IncludeCycleRejected)
{
    const char* text = "[x\\VID_07b3&PID_1436]\n"
                       "[x\\VID_07b3&PID_1436\\a]\n\"#INCLUDE\"=\"..\\\\b\"\n"
                       "[x\\VID_07b3&PID_1436\\b]\n\"#INCLUDE\"=\"..\\\\a\"\n";
    EXPECT_THROW(static_cast<void>(make_config(text).resolve("a")), ConfigError);
}

TEST(DeviceConfig, IncludeOfMissingSectionRejected)
{
    const char* text = "[x\\VID_07b3&PID_1436]\n[x\\VID_07b3&PID_1436\\a]\n\"#INCLUDE\"=\"..\\\\zz\"\n";
    EXPECT_THROW(static_cast<void>(make_config(text).resolve("a")), ConfigError);
}

TEST(DeviceConfig, SectionReturnsSingleSection)
{
    const Settings s = make_config().section("Add-On");
    EXPECT_EQ(get_int_list(s, "MinDpi"), (std::vector<std::int64_t>{300, 300, 300, 100}));
    EXPECT_EQ(get_string(s, "HwDpi"), std::nullopt);
}

// --- conversion to registers ----------------------------------------------------

TEST(AsicRegisters, AppliesTableThenRegistersThenMasks)
{
    const Settings s = make_config().resolve("Positive/Color/1200");
    const auto regs = asic_registers(s);

    EXPECT_THAT(regs.to_writes(), ElementsAre(RegisterWrite{0x01, 0x22}, RegisterWrite{0x02, 0x78},
                                              RegisterWrite{0x32, 0x20}, RegisterWrite{0x3B, 0x00},
                                              RegisterWrite{0x3C, 0x01}, RegisterWrite{0x52, 0x0F},
                                              RegisterWrite{0x53, 0x02}));
}

TEST(AsicRegisters, MaskIsAppliedOnTopOfTable)
{
    Settings s;
    s["0"] = std::vector<std::uint8_t>{0x32, 0x0F};
    s["32.20"] = std::vector<std::uint8_t>{0xFF};
    EXPECT_EQ(asic_registers(s).get(0x32), 0x2F);
}

TEST(AsicRegisters, IgnoresNonRegisterKeys)
{
    Settings s;
    s["hwdpi"] = std::string("7200");
    s["add"] = std::string("x");  // hex-looking key but not a byte value
    EXPECT_TRUE(asic_registers(s).empty());
}

TEST(AsicRegisters, OddTableRejected)
{
    Settings s;
    s["0"] = std::vector<std::uint8_t>{0x01};
    EXPECT_THROW(static_cast<void>(asic_registers(s)), ConfigError);
}

TEST(AsicRegisters, MaskedEntryNeedsOneByte)
{
    Settings s;
    s["32.20"] = std::vector<std::uint8_t>{0x01, 0x02};
    EXPECT_THROW(static_cast<void>(asic_registers(s)), ConfigError);
}

TEST(AsicRegisters, OutOfRangeBecomesConfigError)
{
    Settings s;
    s["1ff"] = std::vector<std::uint8_t>{0x01, 0x02};
    EXPECT_THROW(static_cast<void>(asic_registers(s)), ConfigError);
}

TEST(AfeWrites, ParsesPairs)
{
    const Settings s = make_config().resolve("Positive/Color/1200");
    EXPECT_THAT(afe_writes(s), ElementsAre(AfeWrite{0x00, 0xF8}, AfeWrite{0x01, 0x80}));
}

TEST(AfeWrites, AbsentIsEmptyAndOddIsError)
{
    Settings s;
    EXPECT_TRUE(afe_writes(s).empty());
    s["@"] = std::vector<std::uint8_t>{1, 2, 3};
    EXPECT_THROW(static_cast<void>(afe_writes(s)), ConfigError);
}

// --- typed accessors -------------------------------------------------------------

TEST(GetIntList, ParsesDecimalHexAndNegative)
{
    Settings s;
    s["x"] = std::string("1, -10,0x1F , -0x10");
    EXPECT_EQ(get_int_list(s, "X"), (std::vector<std::int64_t>{1, -10, 31, -16}));
}

TEST(GetIntList, AbsentOrNonStringIsNullopt)
{
    Settings s;
    s["bytes"] = std::vector<std::uint8_t>{1};
    EXPECT_EQ(get_int_list(s, "missing"), std::nullopt);
    EXPECT_EQ(get_int_list(s, "bytes"), std::nullopt);
}

TEST(GetIntList, MalformedNumbersRejected)
{
    for (const char* bad : {"", "1,", "abc", "1.5", "--1", "0x", "99999999999999999999"}) {
        Settings s;
        s["x"] = std::string(bad);
        EXPECT_THROW(static_cast<void>(get_int_list(s, "x")), ConfigError) << "input: '" << bad << "'";
    }
}

}  // namespace
}  // namespace scan135::config
