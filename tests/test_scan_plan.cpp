#include "scan135/genesys/scan_plan.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <map>
#include <stdexcept>

namespace scan135::genesys {
namespace {

using ::testing::ElementsAre;

/** @brief Values the Windows driver programmed for the final scan (recording00..03, 05). */
struct CapturedScan {
    const char* name;
    unsigned dpi;
    FilmMode film;
    bool infrared;
    std::uint32_t line_length;  // 0x28..0x2A
    std::uint8_t reg_0x2b;
    std::uint16_t plateau;  // slope table 0 after the ramp
    std::size_t acceleration;  // 0xA5 / 0xAB
};

class CapturedPlan : public ::testing::TestWithParam<CapturedScan> {};

TEST_P(CapturedPlan, MatchesWindowsDriver)
{
    const CapturedScan& want = GetParam();
    const ScanPlan plan = plan_scan({want.dpi, want.film, want.infrared, 1000});
    EXPECT_EQ(plan.line_length, want.line_length);
    EXPECT_EQ(plan.reg_0x2b, want.reg_0x2b);
    EXPECT_EQ(plan.slope.back(), want.plateau);
    EXPECT_EQ(plan.acceleration, want.acceleration);
    EXPECT_EQ(scan_step_period(want.dpi, want.infrared ? 2 : 1), want.plateau);
}

INSTANTIATE_TEST_SUITE_P(
    Recordings, CapturedPlan,
    ::testing::Values(CapturedScan{"600_noir", 600, FilmMode::Positive, false, 0x2B3B, 0x10, 1166, 117},
                      CapturedScan{"600_negative", 600, FilmMode::Negative, false, 0x2B3E, 0x10, 1166, 117},
                      CapturedScan{"600_ir", 600, FilmMode::Positive, true, 0x2B0F, 0x0A, 2333, 35},
                      CapturedScan{"1200_ir", 1200, FilmMode::Positive, true, 0x2BE7, 0x0D, 4666, 11},
                      CapturedScan{"1200_noir", 1200, FilmMode::Positive, false, 0x2C13, 0x13, 2333, 35},
                      CapturedScan{"1800_noir", 1800, FilmMode::Positive, false, 0x2CEB, 0x17, 3500, 18},
                      CapturedScan{"2400_noir", 2400, FilmMode::Positive, false, 0x3483, 0x26, 4666, 11},
                      CapturedScan{"1800_ir", 1800, FilmMode::Positive, true, 0x2CBF, 0x10, 7000, 6},
                      CapturedScan{"2400_ir", 2400, FilmMode::Positive, true, 0x3457, 0x1B, 9333, 4},
                      CapturedScan{"3600_ir", 3600, FilmMode::Positive, true, 0x3457, 0x1B, 14000, 3},
                      CapturedScan{"7200_ir", 7200, FilmMode::Positive, true, 0x3E77, 0x26, 56000, 1},
                      CapturedScan{"7200_noir", 7200, FilmMode::Positive, false, 0x3EA3, 0x2E, 28000, 2}),
    [](const ::testing::TestParamInfo<CapturedScan>& param_info) { return std::string(param_info.param.name); });

TEST(SlopeTable, MatchesCapturedHeads)
{
    const SlopeTable ir3600 = scan_slope_table(14000);
    EXPECT_EQ(ir3600[0], 54484);
    EXPECT_EQ(ir3600[1], 16345);
    EXPECT_EQ(ir3600[2], 14000);  // 3600 dpi IR
    const SlopeTable plain7200 = scan_slope_table(28000);
    EXPECT_EQ(plain7200[0], 54484);
    EXPECT_EQ(plain7200[1], 28000);  // 7200 dpi without IR
    const SlopeTable fastest = scan_slope_table(1166);
    EXPECT_EQ(fastest[115], 1170);
    EXPECT_EQ(fastest[116], 1166);
    EXPECT_EQ(fastest[255], 1166);
}

TEST(SlopeTable, RejectsPlateauBelowCapturedRamp)
{
    EXPECT_THROW(static_cast<void>(scan_slope_table(1165)), std::invalid_argument);
}

TEST(SlopeTable, FastMoveTableEndsAt751)
{
    const SlopeTable& t = fast_move_slope_table();
    EXPECT_EQ(t.front(), 55285);
    EXPECT_EQ(t.back(), 751);
    EXPECT_TRUE(std::is_sorted(t.crbegin(), t.crend()));
}

TEST(SlopeTable, HolderMoveTableEndsAt800)
{
    const SlopeTable& t = holder_move_slope_table();
    EXPECT_EQ(t.front(), 58823);
    EXPECT_EQ(t.back(), 800);
    EXPECT_TRUE(std::is_sorted(t.crbegin(), t.crend()));
    EXPECT_NE(t, fast_move_slope_table());
}

TEST(SlopeTable, BytesAreLittleEndian)
{
    const usb::Bytes bytes = slope_table_bytes(scan_slope_table(14000));
    ASSERT_EQ(bytes.size(), 512U);
    EXPECT_THAT(usb::Bytes(bytes.cbegin(), bytes.cbegin() + 4), ElementsAre(0xD4, 0xD4, 0xD9, 0x3F));  // 54484, 16345
    EXPECT_EQ(slope_table_address(3), 0x1000C000U);
}

TEST(ScanPlan, PublishesTheResolutionsAndTheLineLimit)
{
    EXPECT_THAT(kSupportedDpi, ElementsAre(600U, 1200U, 1800U, 2400U, 3600U, 7200U));
    for (const unsigned dpi : kSupportedDpi) {
        SCOPED_TRACE(dpi);
        EXPECT_TRUE(is_supported_dpi(dpi));
        EXPECT_EQ(max_scan_lines(dpi), kHolderAreaInches * dpi);
        EXPECT_NO_THROW(static_cast<void>(plan_scan({dpi, FilmMode::Positive, false, max_scan_lines(dpi)})));
        EXPECT_THROW(static_cast<void>(plan_scan({dpi, FilmMode::Positive, false, max_scan_lines(dpi) + 1})),
                     std::invalid_argument);
    }
    EXPECT_FALSE(is_supported_dpi(300));
    EXPECT_THROW(static_cast<void>(max_scan_lines(300)), std::invalid_argument);
}

TEST(ScanRequest, ComparesAllFields)
{
    const ScanRequest r{1200, FilmMode::Negative, true, 100};
    EXPECT_EQ(r, (ScanRequest{1200, FilmMode::Negative, true, 100}));
    EXPECT_NE(r, (ScanRequest{1200, FilmMode::Negative, true, 101}));
    EXPECT_NE(r, (ScanRequest{1200, FilmMode::Negative, false, 100}));
    EXPECT_NE(r, (ScanRequest{1200, FilmMode::Positive, true, 100}));
    EXPECT_NE(r, (ScanRequest{600, FilmMode::Negative, true, 100}));
}

TEST(ScanPlan, LineCountCoversColourDelays)
{
    const ScanPlan plain = plan_scan({600, FilmMode::Positive, false, 6000});
    EXPECT_EQ(plain.lincnt, 6004U);  // + 4 lines red delay
    EXPECT_EQ(plain.stream_bytes(), 6004U * 5184U);

    const ScanPlan ir = plan_scan({7200, FilmMode::Positive, true, 1000});
    EXPECT_EQ(ir.exposures, 2U);
    EXPECT_EQ(ir.delays.odd_pixels, 4U); // staggered CCD rows
    EXPECT_EQ(ir.lincnt, 2U * (1000U + 48U + 4U));
    EXPECT_EQ(plan_scan({3600, FilmMode::Positive, true, 10}).delays.odd_pixels, 0U);
}

TEST(ScanPlan, RegistersMatchCapturedFinalScan)
{
    // recording02 600 dpi IR: every computed register except LINCNT (our own policy).
    const ScanPlan plan = plan_scan({600, FilmMode::Positive, true, 6000});
    std::map<std::uint16_t, std::uint8_t> regs;
    for (const RegisterWrite& w : plan.registers()) {
        regs[w.address] = w.value;
    }
    const std::map<std::uint16_t, std::uint8_t> captured{
        {0x1D, 0x00}, {0x2C, 0x00}, {0x2D, 0xC8}, {0x82, 0x00}, {0x83, 0x00}, {0x84, 0x23}, {0x85, 0x00},
        {0x86, 0x14}, {0x87, 0x63}, {0x28, 0x00}, {0x29, 0x2B}, {0x2A, 0x0F}, {0x2B, 0x0A}, {0x3D, 0x00},
        {0x3E, 0x00}, {0x3F, 0x01}, {0xA4, 0x00}, {0xA5, 0x23}, {0xAA, 0x00}, {0xAB, 0x23}, {0xD0, 0x0A},
        {0xD1, 0x1A}, {0xE0, 0x00}, {0xE1, 0xA8}, {0xE2, 0x0B}, {0xE3, 0x35}, {0xF6, 0x3F}, {0xF7, 0xFB},
        {0xF8, 0x05}};
    for (const auto& [address, value] : captured) {
        ASSERT_EQ(regs.count(address), 1U) << std::hex << address;
        EXPECT_EQ(regs[address], value) << "register 0x" << std::hex << address;
    }
    EXPECT_EQ(regs.count(0xD2), 0U);  // only written without IR
}

TEST(ScanPlan, VisibleSegmentTable)
{
    const ScanPlan plan = plan_scan({600, FilmMode::Positive, false, 100});
    std::map<std::uint16_t, std::uint8_t> regs;
    for (const RegisterWrite& w : plan.registers()) {
        regs[w.address] = w.value;
    }
    EXPECT_EQ(regs[0xD1], 0x0A);
    EXPECT_EQ(regs[0xD2], 0x0A);
    EXPECT_EQ(regs[0xE1], 0x68);   // 104
    EXPECT_EQ(regs[0xF6], 0x3F);   // 16381
    EXPECT_EQ(regs[0xF7], 0xFD);
}

TEST(ScanPlan, RejectsInvalidRequests)
{
    EXPECT_THROW(static_cast<void>(plan_scan({600, FilmMode::Positive, false, 0})), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(plan_scan({600, FilmMode::Positive, false, 6001})), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(plan_scan({300, FilmMode::Positive, false, 100})), std::invalid_argument);
}

TEST(ScanPlan, Register0x2bAt3600DpiWithoutIrIsThe2400DpiValue)
{
    // Not captured: with IR 2400 and 3600 dpi share 0x2B, so 0x26 is assumed.
    const ScanPlan plan = plan_scan({3600, FilmMode::Positive, false, 100});
    EXPECT_EQ(plan.reg_0x2b, 0x26);
    EXPECT_EQ(plan.reg_0x2b, plan_scan({2400, FilmMode::Positive, false, 100}).reg_0x2b);
}

}  // namespace
}  // namespace scan135::genesys
