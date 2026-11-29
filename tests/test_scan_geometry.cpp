#include "scan135/genesys/scan_geometry.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <stdexcept>

namespace scan135::genesys {
namespace {

using ::testing::ElementsAre;

struct Captured {
    unsigned dpi;
    std::uint16_t dpiset;
    std::uint32_t end_pixel;
    std::size_t transfer_pixels;
    std::size_t output_pixels;
};

class CapturedGeometry : public ::testing::TestWithParam<Captured> {};

// Values programmed by the Windows driver in the recording02 sweep (positive film).
TEST_P(CapturedGeometry, MatchesWindowsDriver)
{
    const Captured& want = GetParam();
    const ScanGeometry g = scan_geometry(want.dpi, FilmMode::Positive);
    EXPECT_EQ(g.dpiset, want.dpiset);
    EXPECT_EQ(g.start_pixel, 0x23U);
    EXPECT_EQ(g.end_pixel, want.end_pixel);
    EXPECT_EQ(g.transfer_pixels, want.transfer_pixels);
    EXPECT_EQ(g.output_pixels, want.output_pixels);
    EXPECT_EQ(g.transfer_line_bytes(), want.transfer_pixels * 6);
}

INSTANTIATE_TEST_SUITE_P(Sweep, CapturedGeometry,
                         ::testing::Values(Captured{600, 200, 0x1463, 864, 864},
                                           Captured{1200, 400, 0x1463, 1728, 1728},
                                           Captured{1800, 600, 0x1463, 2592, 2592},
                                           Captured{2400, 1200, 0x1463, 5184, 3456},
                                           Captured{3600, 1200, 0x1463, 5184, 5184},
                                           Captured{7200, 1200, 0x28A3, 10368, 10368}));

TEST(ScanGeometry, NegativeWindowIsWider)
{
    // recording03: 600 dpi negative, ENDPIXEL 0x14AB, 5256 bytes per line.
    const ScanGeometry g = scan_geometry(600, FilmMode::Negative);
    EXPECT_EQ(g.end_pixel, 0x14ABU);
    EXPECT_EQ(g.transfer_pixels, 876U);
    EXPECT_EQ(g.transfer_line_bytes(), 5256U);
}

TEST(ScanGeometry, OnlyTwentyFourHundredNeedsScaling)
{
    for (const unsigned dpi : {600U, 1200U, 1800U, 3600U, 7200U}) {
        EXPECT_FALSE(scan_geometry(dpi, FilmMode::Positive).needs_horizontal_scaling()) << dpi;
    }
    EXPECT_TRUE(scan_geometry(2400, FilmMode::Positive).needs_horizontal_scaling());
}

TEST(ScanGeometry, StaggeredOnlyAt7200)
{
    EXPECT_TRUE(scan_geometry(7200, FilmMode::Positive).staggered);
    EXPECT_FALSE(scan_geometry(3600, FilmMode::Positive).staggered);
}

TEST(ScanGeometry, RegistersAreBigEndian)
{
    const ScanGeometry g = scan_geometry(7200, FilmMode::Positive);
    EXPECT_THAT(g.registers(),
                ElementsAre(RegisterWrite{0x1D, 0x01}, RegisterWrite{0x2C, 0x04}, RegisterWrite{0x2D, 0xB0},
                            RegisterWrite{0x82, 0x00}, RegisterWrite{0x83, 0x00}, RegisterWrite{0x84, 0x23},
                            RegisterWrite{0x85, 0x00}, RegisterWrite{0x86, 0x28}, RegisterWrite{0x87, 0xA3}));
}

TEST(ScanGeometry, RejectsUnsupportedResolution)
{
    EXPECT_FALSE(is_supported_dpi(300));  // INI section exists, application never uses it
    EXPECT_FALSE(is_supported_dpi(4800));
    EXPECT_THROW(static_cast<void>(scan_geometry(4800, FilmMode::Positive)), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(scan_geometry(0, FilmMode::Negative)), std::invalid_argument);
}

}  // namespace
}  // namespace scan135::genesys
