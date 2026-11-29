#include "scan135/config/registry_ini.hpp"
#include "scan135/error.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <cstdint>
#include <ostream>
#include <string>
#include <vector>

namespace scan135::config {
namespace {

using ::testing::ElementsAre;
using Bytes = std::vector<std::uint8_t>;

constexpr const char* kSample = R"(REGEDIT4

[system]
module=A81
scannerid=1971,5174

; a comment
[HKEY_LOCAL_MACHINE\SOFTWARE\Film Scanner\A81\VxD\VID_07b3&PID_1436]
"0"=hex:01,22,02,78,\
  03,20
"114"=hex:80
"AHBClock"="60"
"Flag"=dword:0000002a
"Path"="..\\..\\Speed2"
"Quote"="say \"hi\""
)";

TEST(RegistryIni, ParsesSectionsInOrder)
{
    const auto ini = RegistryIni::parse(kSample);
    ASSERT_EQ(ini.sections().size(), 2U);
    EXPECT_EQ(ini.sections()[0].name(), "system");
    EXPECT_EQ(ini.sections()[1].name(), "HKEY_LOCAL_MACHINE\\SOFTWARE\\Film Scanner\\A81\\VxD\\VID_07b3&PID_1436");
}

TEST(RegistryIni, ParsesUnquotedSystemValues)
{
    const auto ini = RegistryIni::parse(kSample);
    const IniSection* system = ini.find_section("SYSTEM");
    ASSERT_NE(system, nullptr);
    EXPECT_EQ(std::get<std::string>(*system->find("module")), "A81");
    EXPECT_EQ(std::get<std::string>(*system->find("ScannerID")), "1971,5174");
}

TEST(RegistryIni, ParsesHexWithContinuation)
{
    const auto ini = RegistryIni::parse(kSample);
    const IniSection* dev = ini.find_section(R"(hkey_local_machine\software\film scanner\a81\vxd\vid_07B3&pid_1436)");
    ASSERT_NE(dev, nullptr);
    EXPECT_THAT(std::get<Bytes>(*dev->find("0")), ElementsAre(0x01, 0x22, 0x02, 0x78, 0x03, 0x20));
    EXPECT_THAT(std::get<Bytes>(*dev->find("114")), ElementsAre(0x80));
}

TEST(RegistryIni, ParsesStringsWithEscapesAndDwords)
{
    const auto ini = RegistryIni::parse(kSample);
    const IniSection& dev = ini.sections()[1];
    EXPECT_EQ(std::get<std::string>(*dev.find("ahbclock")), "60");
    EXPECT_EQ(std::get<std::string>(*dev.find("Path")), "..\\..\\Speed2");
    EXPECT_EQ(std::get<std::string>(*dev.find("Quote")), "say \"hi\"");
    EXPECT_EQ(std::get<std::uint32_t>(*dev.find("Flag")), 42U);
}

TEST(RegistryIni, MissingLookupsReturnNull)
{
    const auto ini = RegistryIni::parse(kSample);
    EXPECT_EQ(ini.find_section("nope"), nullptr);
    EXPECT_EQ(ini.sections()[0].find("nope"), nullptr);
}

TEST(RegistryIni, DuplicateValueOverridesAndDuplicateSectionMerges)
{
    const auto ini = RegistryIni::parse("[a]\nx=1\n[b]\n[A]\nx=2\ny=3\n");
    ASSERT_EQ(ini.sections().size(), 2U);
    const IniSection* a = ini.find_section("a");
    ASSERT_NE(a, nullptr);
    EXPECT_EQ(a->entries().size(), 2U);
    EXPECT_EQ(std::get<std::string>(*a->find("x")), "2");
}

TEST(RegistryIni, AcceptsCrlfAndUtf8Bom)
{
    const auto ini = RegistryIni::parse("\xEF\xBB\xBF[s]\r\n\"k\"=hex:01,\\\r\n 02\r\n");
    EXPECT_THAT(std::get<Bytes>(*ini.find_section("s")->find("k")), ElementsAre(1, 2));
}

TEST(RegistryIni, EmptyHexIsEmptyByteList)
{
    const auto ini = RegistryIni::parse("[s]\n\"k\"=hex:\n");
    EXPECT_TRUE(std::get<Bytes>(*ini.find_section("s")->find("k")).empty());
}

// --- malformed input ---------------------------------------------------------

struct BadInput {
    const char* name;
    const char* text;
    std::size_t line;
};

// Readable output in failure messages and test listings.
// Name required by GoogleTest.
void PrintTo(const BadInput& input, std::ostream* os)  // NOLINT(readability-identifier-naming)
{
    *os << input.name;
}

class RegistryIniRejects : public ::testing::TestWithParam<BadInput> {};

TEST_P(RegistryIniRejects, WithLineNumber)
{
    try {
        static_cast<void>(RegistryIni::parse(GetParam().text));
        FAIL() << "expected ConfigError";
    }
    catch (const ConfigError& e) {
        EXPECT_EQ(e.line(), GetParam().line) << e.what();
    }
}

INSTANTIATE_TEST_SUITE_P(
    Malformed, RegistryIniRejects,
    ::testing::Values(BadInput{"ValueOutsideSection", "x=1\n", 1},
                      BadInput{"UnclosedSection", "[abc\n", 1},
                      BadInput{"EmptySection", "[ ]\n", 1},
                      BadInput{"DeleteSection", "[-abc]\n", 1},
                      BadInput{"BadHexDigit", "[s]\n\"k\"=hex:0g\n", 2},
                      BadInput{"HexByteTooLong", "[s]\n\"k\"=hex:123\n", 2},
                      BadInput{"TrailingComma", "[s]\n\"k\"=hex:01,\n", 2},
                      BadInput{"ContinuationAtEof", "[s]\n\"k\"=hex:01,\\", 2},
                      BadInput{"UnterminatedString", "[s]\n\"k\"=\"abc\n", 2},
                      BadInput{"BadEscape", "[s]\n\"k\"=\"a\\nb\"\n", 2},
                      BadInput{"GarbageAfterString", "[s]\n\"k\"=\"a\" b\n", 2},
                      BadInput{"MissingEquals", "[s]\njunk\n", 2},
                      BadInput{"EmptyName", "[s]\n=1\n", 2},
                      BadInput{"DwordTooLong", "[s]\n\"k\"=dword:123456789\n", 2}),
    [](const ::testing::TestParamInfo<BadInput>& param_info) { return std::string(param_info.param.name); });

TEST(RegistryIni, RejectsUtf16)
{
    EXPECT_THROW(static_cast<void>(RegistryIni::parse(std::string("\xFF\xFE[\0s\0]\0", 8))), ConfigError);
}

TEST(RegistryIni, RejectsNulCharacters)
{
    EXPECT_THROW(static_cast<void>(RegistryIni::parse(std::string("[s]\0", 4))), ConfigError);
}

TEST(RegistryIni, RejectsOversizedInput)
{
    const std::string huge(RegistryIni::kMaxInputSize + 1, ';');
    EXPECT_THROW(static_cast<void>(RegistryIni::parse(huge)), ConfigError);
}

TEST(RegistryIni, RejectsOverlongContinuation)
{
    std::string text = "[s]\n\"k\"=hex:01,\\\n";
    const std::string chunk = "01,01,01,01,01,01,01,01,01,01,01,01,01,01,01,01,\\\n";
    // Joining drops the "\\\n" of every line, so build well beyond the limit.
    while (text.size() <= 2 * RegistryIni::kMaxLogicalLineLength) {
        text += chunk;
    }
    text += "01\n";
    EXPECT_THROW(static_cast<void>(RegistryIni::parse(text)), ConfigError);
}

TEST(RegistryIni, LoadMissingFileThrows)
{
    EXPECT_THROW(static_cast<void>(RegistryIni::load("/nonexistent/scan135.ini")), ConfigError);
}

TEST(ToLowerAscii, LowersOnlyAscii)
{
    EXPECT_EQ(to_lower_ascii("VID_07B3&Pid"), "vid_07b3&pid");
    EXPECT_EQ(to_lower_ascii("\xC3\x84"), "\xC3\x84");
}

}  // namespace
}  // namespace scan135::config
