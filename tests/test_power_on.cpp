#include "fake_scanner.hpp"
#include "scan135/device/power_on.hpp"
#include "scan135/device_ids.hpp"
#include "scan135/error.hpp"
#include "scan135/util/text.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <deque>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace scan135::device {
namespace {

using test::FakeScanner;
using ::testing::ElementsAre;
using ::testing::ElementsAreArray;

class PowerOnTest : public ::testing::Test {
protected:
    FakeScanner scanner;
    genesys::Protocol protocol{scanner};
    PowerOnPlan plan{{{0x0B, 0x6C}, {0x31, 0x80}}, {{0x00, 0xF8}, {0x01, 0x80}}};

    /** @brief Register values the scanner returned in every recording. */
    void answer_like_recording()
    {
        scanner.reads[kRegStatus] = {0x40, 0xD0, 0xD8, 0xD0};
        scanner.reads[0x37] = {0x15};
        scanner.reads[kRegGpioInputs] = {0xFE, 0x7E, 0xFF};
        scanner.reads[0x32] = {0x03, 0x05, 0x03};
    }
};

TEST_F(PowerOnTest, FollowsRecordedSequence)
{
    answer_like_recording();
    const PowerOnReport report = power_on(protocol, plan);

    // recording01/Buttons, power-on at 0.594 s; flash reads and the two
    // unknown reads are left out, the final 0x31 read is ours.
    const std::vector<std::string> expected{
        "RREG 101",
        "RREG 037",
        "WREG 00b=6c 031=80",
        "8C 10=0d",
        "8C 13=0d",
        "WREG 00b=64",
        "WREG 013=0f",
        "WREG 00b=6c",
        "RREG 101",
        "WREG 003=10",
        "WREG 003=00",
        "WREG 051=00 05d=00 05e=f8",
        "WREG 051=01 05d=00 05e=80",
        "RREG 031",
        "WREG 031=7e",
        "RREG 031",
        "WREG 031=fe",
        "RREG 032",
        "WREG 032=01",
        "RREG 101",
        "WREG 036=fc",
        "WREG 033=8e",
        "RREG 032",
        "WREG 032=07",
        "RREG 101",
        "RREG 032",
        "WREG 032=03",
        "RREG 031",
    };
    EXPECT_THAT(scanner.log, ElementsAreArray(expected));
    EXPECT_EQ(report.status_at_attach, 0x40);
    EXPECT_EQ(report.status, 0xD0);
    EXPECT_EQ(report.gpio_inputs, 0xFF);
}

TEST_F(PowerOnTest, HolderInsideLeavesTheGpiosAsAfterAFeed)
{
    // 2026-12-03: power cycle with the holder inside; the "no holder" GPIO state
    // (0x33 = 8E, 0x32 bit 1 set) made the next scan's return stop early.
    answer_like_recording();
    scanner.reads[kRegGpioInputs] = {0xFE, 0x7E, 0xF7};
    scanner.reads[0x32] = {0x03, 0x05, 0x03, 0x07};
    const PowerOnReport report = power_on(protocol, plan);
    EXPECT_EQ(report.gpio_inputs, 0xF7);
    EXPECT_THAT(std::vector<std::string>(scanner.log.end() - 6, scanner.log.end()),
                ElementsAre("RREG 032", "WREG 032=05", "WREG 036=fc", "WREG 03a=00", "WREG 036=fc", "WREG 033=0e"));
}

TEST_F(PowerOnTest, NoHolderKeepsTheIdleGpioState)
{
    answer_like_recording(); // 0x31 = FF at the end: no holder
    static_cast<void>(power_on(protocol, plan));
    EXPECT_EQ(scanner.log.back(), "RREG 031");
    EXPECT_THAT(scanner.log, ::testing::Not(::testing::Contains("WREG 033=0e")));
}

TEST_F(PowerOnTest, ReinitialiseRunsTheSequenceOnAnInitialisedScanner)
{
    answer_like_recording();
    scanner.reads[kRegStatus] = {0xF8, 0xF8, 0xD8}; // after a scan's return, FEEDFSH still set
    EXPECT_TRUE(reinitialise(protocol, plan));
    EXPECT_THAT(scanner.log, ::testing::Contains("WREG 00b=6c 031=80"));
}

TEST_F(PowerOnTest, ReinitialiseLeavesAnUninitialisedScannerAlone)
{
    scanner.reads[kRegStatus] = {0x40};
    EXPECT_FALSE(reinitialise(protocol, plan));
    EXPECT_THAT(scanner.log, ElementsAre("RREG 101"));
}

TEST_F(PowerOnTest, GpioWritesPreserveInputBits)
{
    answer_like_recording();
    // recording02 3600 dpi: 0x31 read back 0x7F after the first write.
    scanner.reads[kRegGpioInputs] = {0xFE, 0x7F, 0xFF};
    static_cast<void>(power_on(protocol, plan));
    EXPECT_THAT(scanner.log, ::testing::Contains("WREG 031=ff"));
}

TEST_F(PowerOnTest, WaitsForPowerBit)
{
    answer_like_recording();
    scanner.reads[kRegStatus] = {0x40, 0x40, 0x40, 0xD0};
    const PowerOnReport report = power_on(protocol, plan);
    EXPECT_EQ(report.status, 0xD0);
    EXPECT_EQ(std::count(scanner.log.begin(), scanner.log.end(), "RREG 101"), 6);
}

TEST_F(PowerOnTest, FailsIfPowerBitNeverComes)
{
    answer_like_recording();
    scanner.reads[kRegStatus] = {0x40};
    EXPECT_THROW(static_cast<void>(power_on(protocol, plan)), ProtocolError);
    // Stopped before the lamp and AFE writes.
    EXPECT_THAT(scanner.log, ::testing::Not(::testing::Contains("WREG 003=10")));
}

TEST_F(PowerOnTest, NeverUsesBulkFlashOrMotor)
{
    answer_like_recording();
    static_cast<void>(power_on(protocol, plan));
    for (const auto& line : scanner.log) {
        EXPECT_TRUE(line.rfind("RREG", 0) == 0 || line.rfind("WREG", 0) == 0 || line.rfind("8C", 0) == 0) << line;
        EXPECT_EQ(line.find("00f="), std::string::npos) << "motor start: " << line; // 0x0F = start
    }
}

// --- plan -------------------------------------------------------------------

TEST(PowerOnPlan, KeepsLowBankDefaultsAndAfe)
{
    config::Settings root;
    root["0"] = std::vector<std::uint8_t>{0x01, 0x22, 0x4F, 0x03};
    root["4f.f0"] = std::vector<std::uint8_t>{0x60};
    root["114"] = std::vector<std::uint8_t>{0x80};
    root["@"] = std::vector<std::uint8_t>{0x00, 0xF8, 0x01, 0x80};

    const PowerOnPlan plan = make_power_on_plan(root, PowerOnOptions{false});
    EXPECT_THAT(plan.defaults, ElementsAreArray(std::vector<genesys::RegisterWrite>{{0x01, 0x22}, {0x4F, 0x63}}));
    EXPECT_THAT(plan.afe, ElementsAreArray(std::vector<config::AfeWrite>{{0x00, 0xF8}, {0x01, 0x80}}));
}

TEST(PowerOnPlan, NewerDriverRegistersByDefault)
{
    config::Settings root;
    root["0"] = std::vector<std::uint8_t>{0x01, 0x22, 0x91, 0x2A};
    root["114"] = std::vector<std::uint8_t>{0x80};
    root["115"] = std::vector<std::uint8_t>{0x80};
    root["@"] = std::vector<std::uint8_t>{0x00, 0xF8};

    const PowerOnPlan plan = make_power_on_plan(root);
    std::vector<genesys::RegisterWrite> expected{{0x01, 0x22}};
    for (std::uint16_t reg = 0x8A; reg <= 0x92; ++reg) {
        expected.push_back({reg, 0x00}); // zero wins over the table, as recorded (091=00)
    }
    expected.push_back({0x114, 0x80});
    expected.push_back({0x115, 0x80});
    EXPECT_THAT(plan.defaults, ElementsAreArray(expected));
}

TEST_F(PowerOnTest, NewerDriverRegistersGoInTheirOwnTransfer)
{
    answer_like_recording();
    plan.defaults = {{0x0B, 0x6C}, {0x8A, 0x00}, {0x114, 0x80}, {0x115, 0x80}};
    static_cast<void>(power_on(protocol, plan));
    // recording04 at 0.660 s: "WREG 114=80 115=80" right after the table.
    EXPECT_EQ(scanner.log[2], "WREG 00b=6c 08a=00");
    EXPECT_EQ(scanner.log[3], "WREG 114=80 115=80");
}

TEST(PowerOnPlan, RequiresRegisterTableAndAfe)
{
    config::Settings no_table;
    no_table["@"] = std::vector<std::uint8_t>{0x00, 0xF8};
    EXPECT_THROW(static_cast<void>(make_power_on_plan(no_table)), ConfigError);

    config::Settings no_afe;
    no_afe["0"] = std::vector<std::uint8_t>{0x01, 0x22};
    EXPECT_THROW(static_cast<void>(make_power_on_plan(no_afe)), ConfigError);
}

// --- vendor model file (optional) ------------------------------------------

#ifdef SCAN135_VENDOR_INI_PATH
TEST(PowerOnPlan, VendorPlanMatchesNewerDriver)
{
    const config::DeviceConfig config(config::RegistryIni::load(SCAN135_VENDOR_INI_PATH), kPlustekVendorId,
                                      kOpticFilm135iProductId);
    const PowerOnPlan plan = make_power_on_plan(config.resolve(""));

    // recording04 (newer driver) at 0.652..0.660 s: every register it wrote,
    // sorted. Its transfers are split differently, the values are the same.
    const std::string recorded =
        "001=22 002=78 003=20 004=02 005=48 006=18 007=00 008=00 009=00 00a=48 00b=6c 00c=00 00d=00 011=00 012=04 "
        "013=08 014=01 015=80 016=01 017=0c 018=14 019=00 01a=00 01b=00 01c=00 01d=00 01e=10 01f=00 020=0c 021=00 "
        "022=1a 023=00 024=1a 025=00 026=00 027=00 02b=20 02c=12 02d=c0 030=ee 031=80 032=1f 033=8e 034=80 035=fb "
        "036=fc 037=21 038=60 039=02 03a=00 03b=00 03c=00 03d=00 03e=00 03f=01 04f=63 052=07 053=09 054=0b 055=01 "
        "056=03 057=05 05a=12 05b=00 05c=00 05e=1f 05f=07 060=00 061=00 063=20 067=7f 068=7f 069=01 070=06 071=09 "
        "072=08 073=09 074=00 075=00 076=00 077=00 078=00 079=00 07a=00 07b=00 07c=00 07d=00 07e=75 07f=30 080=00 "
        "081=22 082=00 083=01 084=18 085=00 086=00 087=00 08a=00 08b=00 08c=00 08d=00 08e=00 08f=00 090=00 091=00 "
        "092=00 093=00 094=00 095=00 09d=08 0a0=09 0a4=00 0a5=20 0a6=00 0a7=00 0a8=00 0a9=00 0aa=00 0ab=30 0b8=00 "
        "0b9=38 0ba=00 0bd=00 0be=00 0bf=00 114=80 115=80";
    std::string ours;
    for (const auto& w : plan.defaults) {
        ours += (ours.empty() ? "" : " ") + util::to_hex(w.address, 3) + "=" + util::to_hex(w.value, 2);
    }
    EXPECT_EQ(ours, recorded);
}

TEST_F(PowerOnTest, VendorPlanWritesRecordedDefaultTable)
{
    const config::DeviceConfig config(config::RegistryIni::load(SCAN135_VENDOR_INI_PATH), kPlustekVendorId,
                                      kOpticFilm135iProductId);
    plan = make_power_on_plan(config.resolve(""), PowerOnOptions{false});
    answer_like_recording();
    static_cast<void>(power_on(protocol, plan));

    // recording01/Buttons at 0.715 s: the four register transfers and the AFE.
    const std::vector<std::string> recorded{
        "WREG 001=22 002=78 003=20 004=02 005=48 006=18 007=00 008=00 009=00 00a=48 00b=6c 00c=00 00d=00 011=00 012=04 "
        "013=08 014=01 015=80 016=01 017=0c 018=14 019=00 01a=00 01b=00 01c=00 01d=00 01e=10 01f=00 020=0c 021=00 "
        "022=1a 023=00",
        "WREG 024=1a 025=00 026=00 027=00 02b=20 02c=12 02d=c0 030=ee 031=80 032=1f 033=8e 034=80 035=fb 036=fc 037=21 "
        "038=60 039=02 03a=00 03b=00 03c=00 03d=00 03e=00 03f=01 04f=63 052=07 053=09 054=0b 055=01 056=03 057=05 "
        "05a=12 05b=00",
        "WREG 05c=00 05e=1f 05f=07 060=00 061=00 063=20 067=7f 068=7f 069=01 070=06 071=09 072=08 073=09 074=00 075=00 "
        "076=00 077=00 078=00 079=00 07a=00 07b=00 07c=00 07d=00 07e=75 07f=30 080=00 081=22 082=00 083=01 084=18 "
        "085=00 086=00",
        "WREG 087=00 093=00 094=00 095=00 09d=08 0a0=09 0a4=00 0a5=20 0a6=00 0a7=00 0a8=00 0a9=00 0aa=00 0ab=30 0b8=00 "
        "0b9=38 0ba=00 0bd=00 0be=00 0bf=00",
    };
    ASSERT_GE(scanner.log.size(), 2 + recorded.size());
    EXPECT_THAT(std::vector<std::string>(scanner.log.begin() + 2, scanner.log.begin() + 2 + 4),
                ElementsAreArray(recorded));
    EXPECT_THAT(scanner.log, ::testing::Contains("WREG 051=00 05d=00 05e=f8"));
    EXPECT_THAT(scanner.log, ::testing::Contains("WREG 051=07 05d=00 05e=00"));
}
#endif

} // namespace
} // namespace scan135::device
