#include "scan135/device/calibration_math.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace scan135::device::calib {
namespace {

using ::testing::ElementsAre;

// Recorded probe reads (mean of optical black pixels 5..17) and the offsets
// the Windows driver programmed: recording01, 600 dpi without / with IR.
struct OffsetCase {
    std::array<double, 3> low;
    std::array<double, 3> high;
    std::array<int, 3> recorded;
};

constexpr std::array<OffsetCase, 4> kOffsetCases{{
    {{2940.692, 2908.231, 2982.385}, {5286.154, 5291.077, 5333.538}, {-31, -26, -32}},
    {{6110.923, 4298.0, 5062.385}, {11348.385, 7985.154, 9317.923}, {-20, -19, -22}},
    {{2836.077, 2807.692, 2887.231}, {5261.308, 5278.0, 5322.692}, {-20, -16, -22}},
    {{6393.923, 4466.308, 5274.0}, {11972.308, 8431.308, 9937.077}, {-17, -13, -15}},
}};

TEST(AfeOffset, SignMagnitudeEncoding)
{
    EXPECT_EQ(encode_offset(-31), 0x11F); // recorded 05d=01 05e=1f
    EXPECT_EQ(encode_offset(10), 0x00A);
    EXPECT_EQ(encode_offset(0), 0x000);
    EXPECT_EQ(encode_offset(-300), 0x1FF);
    EXPECT_EQ(encode_offset(300), 0x0FF);
    EXPECT_EQ(decode_offset(0x114), -20);
    EXPECT_EQ(decode_offset(0x018), 24);
    for (int v = -255; v <= 255; ++v) {
        EXPECT_EQ(decode_offset(encode_offset(v)), v);
    }
}

TEST(AfeOffset, BlackOffsetReproducesRecordings)
{
    int matches = 0;
    for (const auto& rec : kOffsetCases) {
        for (std::size_t c = 0; c < 3; ++c) {
            const int got = black_offset(rec.low[c], rec.high[c]);
            EXPECT_NEAR(got, rec.recorded[c], 2);
            matches += got == rec.recorded[c] ? 1 : 0;
        }
    }
    EXPECT_GE(matches, 11);
}

TEST(AfeOffset, PedestalsReproduceRecordings)
{
    // Second-pass probes give the slope; zero offset = recorded second pass.
    const std::array<std::array<int, 3>, 2> dark{{{-2, 7, 0}, {0, 11, 5}}};
    const std::array<std::array<int, 3>, 2> scan{{{10, 24, 15}, {11, 27, 18}}};
    const std::array<const OffsetCase*, 2> second{&kOffsetCases[1], &kOffsetCases[3]};
    int scan_matches = 0;
    for (std::size_t r = 0; r < 2; ++r) {
        for (std::size_t c = 0; c < 3; ++c) {
            const double slope = offset_slope(second[r]->low[c], second[r]->high[c]);
            const int zero = second[r]->recorded[c];
            EXPECT_EQ(pedestal_offset(zero, slope, 0x300), dark[r][c]) << r << c;
            const int got = pedestal_offset(zero, slope, kScanBlackLevel);
            EXPECT_NEAR(got, scan[r][c], 1) << r << c;
            scan_matches += got == scan[r][c] ? 1 : 0;
        }
    }
    EXPECT_GE(scan_matches, 5);
}

TEST(AfeOffset, RejectsFlatProbes)
{
    EXPECT_THROW(static_cast<void>(offset_slope(5000, 5000)), std::runtime_error);
    EXPECT_THROW(static_cast<void>(black_offset(5000, 4000)), std::runtime_error);
}

TEST(AfeOffset, OpticalBlackIsMeanOfRange)
{
    std::vector<std::uint16_t> line(30, 60000);
    for (std::size_t i = 5; i <= 17; ++i) {
        line[i] = static_cast<std::uint16_t>(1000 + i);
    }
    EXPECT_DOUBLE_EQ(optical_black(line, 5, 17), 1011.0);
    EXPECT_THROW(static_cast<void>(optical_black(line, 5, 30)), std::out_of_range);
}

TEST(AfeGain, ReproducesRecordings)
{
    // 95th percentile of the lit pixels of the gain read, and recorded codes.
    const std::array<std::array<double, 3>, 2> p95{{{24787, 35390, 30333}, {23282, 33074, 28348}}};
    const std::array<std::array<int, 3>, 2> codes{{{41, 26, 33}, {43, 29, 36}}};
    for (std::size_t r = 0; r < 2; ++r) {
        for (std::size_t c = 0; c < 3; ++c) {
            EXPECT_EQ(gain_code(p95[r][c], 0xD600), codes[r][c]) << r << c;
        }
    }
}

TEST(AfeGain, Clamps)
{
    EXPECT_EQ(gain_code(0, 0xD600), kMaxGainCode); // no light at all
    EXPECT_EQ(gain_code(60000, 0xD600), 0);        // already brighter than the target
    EXPECT_THROW(static_cast<void>(gain_code(1000, 0)), std::invalid_argument);
}

TEST(AfeGain, Percentile95IgnoresUnlitPixels)
{
    std::vector<std::uint16_t> line(200, 500); // border
    for (std::uint16_t v = 0; v < 100; ++v) {
        line.push_back(static_cast<std::uint16_t>(20000 + v));
    }
    EXPECT_DOUBLE_EQ(lit_percentile95(line, kLitThreshold), 20095);
    EXPECT_DOUBLE_EQ(lit_percentile95(std::vector<std::uint16_t>(10, 5), kLitThreshold), 0.0);
}

TEST(Shading, TrimmedMeanDropsSixteenEachSide)
{
    std::vector<std::uint16_t> samples(128, 500);
    for (std::size_t i = 0; i < 16; ++i) {
        samples[i] = 0;          // dropped
        samples[127 - i] = 9999; // dropped
    }
    samples[50] = 597; // inside: 95*500 + 597 = 48097 / 96 = 501.01
    EXPECT_EQ(trimmed_mean(samples), 501);
    EXPECT_THROW(static_cast<void>(trimmed_mean(std::vector<std::uint16_t>(32, 1))), std::invalid_argument);
}

TEST(Shading, GainFormula)
{
    // Recorded R pixel 300: white (dark corrected, trimmed) 54388 -> 24678 = 0x14000 * 0x4000 / 54388.
    EXPECT_EQ(shading_gain(0x14000, 54388), 81920ULL * 16384 / 54388);
    EXPECT_EQ(shading_gain(0x14000, 100), 0xFFFF); // unlit border
    EXPECT_EQ(shading_gain(0x14000, 0), 0xFFFF);
}

TEST(Shading, TrimmedMeansPerPixel)
{
    // 2 pixels x 3 channels, 40 lines; value = line + 10 * entry.
    std::vector<std::uint16_t> samples;
    for (std::uint16_t line = 0; line < 40; ++line) {
        for (std::uint16_t entry = 0; entry < 6; ++entry) {
            samples.push_back(static_cast<std::uint16_t>(line + (10 * entry)));
        }
    }
    // Lines 16..23 survive the trimming: mean 19.5 -> floor 19.
    EXPECT_THAT(trimmed_means(samples, 2), ElementsAre(19, 29, 39, 49, 59, 69));
    EXPECT_THROW(static_cast<void>(trimmed_means(samples, 4)), std::invalid_argument);
}

TEST(Shading, TableLayoutHas126EntriesPer512Bytes)
{
    // 600 dpi: 864 pixels x 3 = 2592 entries -> 10528 bytes, as recorded.
    std::vector<ShadingEntry> entries(2592);
    for (std::size_t i = 0; i < entries.size(); ++i) {
        entries[i] = {static_cast<std::uint16_t>(i), static_cast<std::uint16_t>(0x4000 + i)};
    }
    const usb::Bytes bytes = shading_table_bytes(entries);
    ASSERT_EQ(bytes.size(), 10528U);
    const auto u16 = [&bytes](std::size_t at) { return bytes[at] | (bytes[at + 1] << 8); };
    EXPECT_EQ(u16(0), 0);
    EXPECT_EQ(u16(2), 0x4000);
    EXPECT_EQ(u16(std::size_t{125} * 4), 125); // last entry of block 0
    EXPECT_EQ(u16(504), 0);                    // unused bytes 504..511
    EXPECT_EQ(u16(510), 0);
    EXPECT_EQ(u16(512), 126);                                              // block 1 starts with entry 126
    EXPECT_EQ(u16((std::size_t{20} * 512) + (std::size_t{71} * 4)), 2591); // last entry
}

TEST(Samples, DecodeAndSplitChannels)
{
    const usb::Bytes bytes{0x01, 0x00, 0x02, 0x00, 0x03, 0x00, 0x34, 0x12, 0x05, 0x00, 0x06, 0x00};
    const auto samples = decode_samples(bytes);
    EXPECT_THAT(samples, ElementsAre(1, 2, 3, 0x1234, 5, 6));
    EXPECT_THAT(channel_of_line(samples, 2, 0, 0), ElementsAre(1, 0x1234));
    EXPECT_THAT(channel_of_line(samples, 2, 0, 2), ElementsAre(3, 6));
    EXPECT_THROW(static_cast<void>(channel_of_line(samples, 2, 1, 0)), std::out_of_range);
}

} // namespace
} // namespace scan135::device::calib
