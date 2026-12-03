#include "scan135/image/holder_code.hpp"
#include "scan135/image/mirror.hpp"
#include "scan135/image/resample.hpp"
#include "scan135/image/toggle_assembler.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <cmath>
#include <optional>
#include <stdexcept>
#include <vector>

namespace scan135::image {
namespace {

using ::testing::ElementsAre;

// --- mirror_line -----------------------------------------------------------------

TEST(MirrorLine, ReversesPixelsButNotChannels)
{
    Line line{1, 2, 3, 4, 5, 6, 7, 8, 9};
    mirror_line(line, 3);
    EXPECT_THAT(line, ElementsAre(7, 8, 9, 4, 5, 6, 1, 2, 3));
}

TEST(MirrorLine, EvenPixelCount)
{
    Line line{1, 2, 3, 4};
    mirror_line(line, 1);
    EXPECT_THAT(line, ElementsAre(4, 3, 2, 1));
}

TEST(MirrorLine, EmptyAndSinglePixelStayUnchanged)
{
    Line empty;
    mirror_line(empty, 3);
    EXPECT_TRUE(empty.empty());
    Line one{1, 2, 3};
    mirror_line(one, 3);
    EXPECT_THAT(one, ElementsAre(1, 2, 3));
}

TEST(MirrorLine, RejectsBadSizes)
{
    Line line{1, 2, 3, 4};
    EXPECT_THROW(mirror_line(line, 3), std::invalid_argument);
    EXPECT_THROW(mirror_line(line, 0), std::invalid_argument);
}

// --- downscale_line ------------------------------------------------------------

TEST(DownscaleLine, ThreeToTwoAveragesPartialPixels)
{
    // 3600 -> 2400 dpi is 3 -> 2: out0 = in0 + in1/2, out1 = in1/2 + in2 (weights / 1.5).
    const Line in{300, 600, 900};
    EXPECT_THAT(downscale_line(in, 3, 2, 1), ElementsAre(400, 800));
}

TEST(DownscaleLine, KeepsChannelsSeparate)
{
    const Line in{10, 100, 30, 300};  // 2 pixels, 2 channels
    EXPECT_THAT(downscale_line(in, 2, 1, 2), ElementsAre(20, 200));
}

TEST(DownscaleLine, SameSizeIsIdentity)
{
    const Line in{1, 2, 3, 4, 5, 6};
    EXPECT_EQ(downscale_line(in, 2, 2, 3), in);
}

TEST(DownscaleLine, ConstantLineStaysConstantAt2400Dpi)
{
    const Line in(std::size_t{5184} * 3, 0xFFFF);
    const Line out = downscale_line(in, 5184, 3456, 3);
    ASSERT_EQ(out.size(), std::size_t{3456} * 3);
    for (const Sample s : out) {
        ASSERT_EQ(s, 0xFFFF);
    }
}

TEST(DownscaleLine, RejectsInvalidArguments)
{
    EXPECT_THROW(static_cast<void>(downscale_line({1, 2}, 2, 3, 1)), std::invalid_argument);  // upscale
    EXPECT_THROW(static_cast<void>(downscale_line({1, 2}, 2, 0, 1)), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(downscale_line({1, 2, 3}, 2, 1, 1)), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(downscale_line({}, 0, 0, 0)), std::invalid_argument);
}

// --- ToggleAssembler -------------------------------------------------------------

TEST(ToggleAssembler, CombinesIrAndRgbExposures)
{
    ToggleAssembler assembler(1, ChannelDelays{});
    EXPECT_FALSE(assembler.push({90, 91, 92}).has_value());  // IR exposure first
    const auto out = assembler.push({1, 2, 3});              // RGB exposure
    ASSERT_TRUE(out.has_value());
    EXPECT_THAT(out.value_or(Line{}), ElementsAre(1, 2, 3, 91));
}

TEST(ToggleAssembler, AlignsEachExposureSeparately)
{
    // Scene line y: R lags 2 pairs, G 1 pair. Encode scene * 10 + channel, IR exposure + 100.
    const ChannelDelays delays{2, 1, 0};
    ToggleAssembler assembler(1, delays);
    auto sample = [](int scene, int channel) { return static_cast<Sample>(scene < 0 ? 0 : (scene * 10) + channel); };
    std::vector<Line> out;
    for (int pair = 0; pair < 6; ++pair) {
        const Line ir{static_cast<Sample>(sample(pair - 2, 1) + 100), static_cast<Sample>(sample(pair - 1, 2) + 100),
                      static_cast<Sample>(sample(pair, 3) + 100)};
        const Line rgb{sample(pair - 2, 1), sample(pair - 1, 2), sample(pair, 3)};
        EXPECT_FALSE(assembler.push(ir).has_value());
        if (auto line = assembler.push(rgb)) {
            out.push_back(*line);
        }
    }
    ASSERT_EQ(out.size(), 4U);
    for (std::size_t y = 0; y < out.size(); ++y) {
        const int s = static_cast<int>(y) * 10;
        // IR = mean of the aligned IR channels = s + 2 + 100.
        EXPECT_THAT(out[y], ElementsAre(s + 1, s + 2, s + 3, s + 102)) << "line " << y;
    }
}

TEST(ToggleAssembler, ResetStartsWithIrAgain)
{
    ToggleAssembler assembler(1, ChannelDelays{});
    EXPECT_FALSE(assembler.push({9, 9, 9}).has_value());
    assembler.reset();
    EXPECT_FALSE(assembler.push({6, 6, 6}).has_value());
    const auto out = assembler.push({1, 1, 1});
    ASSERT_TRUE(out.has_value());
    EXPECT_THAT(out.value_or(Line{}), ElementsAre(1, 1, 1, 6));
}

// --- holder code ------------------------------------------------------------------

constexpr unsigned kDpi = 600;
constexpr std::size_t kPixels = 864;
constexpr Sample kWhite = 0xFFFF;
constexpr Sample kDark = 0x0300;

auto px(double mm) -> std::size_t
{
    return static_cast<std::size_t>(std::lround(mm * kDpi / 25.4));
}

/**
 * @brief A synthetic 600 dpi scan of a holder head with the measured geometry,
 * mirrored like scan output: bright above line `top`, dark holder below, open
 * holes as given (hole 0 rightmost), and the bright cut-out corner on the left.
 */
auto holder_scan(std::size_t top, std::array<bool, kHolderCodeHoles> holes, std::size_t channels = 3)
    -> std::vector<Line>
{
    std::vector<Line> lines(400, Line(kPixels * channels, kDark));
    for (std::size_t y = 0; y < top; ++y) {
        lines[y].assign(kPixels * channels, kWhite);
    }
    const auto open = [&](std::size_t y0, std::size_t y1, double raw_mm0, double raw_mm1) {
        for (std::size_t y = y0; y < std::min(y1, lines.size()); ++y) {
            for (std::size_t raw = px(raw_mm0); raw < std::min(px(raw_mm1), kPixels); ++raw) {
                const std::size_t x = kPixels - 1 - raw;
                for (std::size_t c = 0; c < channels; ++c) {
                    lines[y][(x * channels) + c] = kWhite;
                }
            }
        }
    };
    open(top, top + px(14.0), 31.0, 40.0); // the cut-out corner
    for (std::size_t i = 0; i < kHolderCodeHoles; ++i) {
        if (holes.at(i)) {
            const double centre = 4.6 + (7.0 * static_cast<double>(i));
            open(top + px(3.0), top + px(9.1), centre - 1.75, centre + 1.75);
        }
    }
    return lines;
}

TEST(HolderCode, FilmStripHasFourHoles)
{
    const HolderCode code = read_holder_code(holder_scan(101, {true, true, true, true}), kPixels, 3, kDpi);
    EXPECT_TRUE(code.holder_found);
    EXPECT_EQ(code.top_line, 101U);
    EXPECT_THAT(code.holes, ElementsAre(true, true, true, true));
    EXPECT_EQ(classify_holder(code), HolderType::FilmStrip);
}

TEST(HolderCode, MountedSlideHolderHasOneHole)
{
    const HolderCode code = read_holder_code(holder_scan(99, {true, false, false, false}), kPixels, 3, kDpi);
    EXPECT_THAT(code.holes, ElementsAre(true, false, false, false));
    EXPECT_EQ(classify_holder(code), HolderType::MountedSlide);
}

TEST(HolderCode, WorksOnRgbiLines)
{
    const HolderCode code = read_holder_code(holder_scan(100, {true, false, false, false}, 4), kPixels, 4, kDpi);
    EXPECT_EQ(classify_holder(code), HolderType::MountedSlide);
}

TEST(HolderCode, UnknownPatternIsUnknown)
{
    const HolderCode code = read_holder_code(holder_scan(100, {true, true, false, false}), kPixels, 3, kDpi);
    EXPECT_TRUE(code.holder_found);
    EXPECT_THAT(code.holes, ElementsAre(true, true, false, false)); // hole 0 is the rightmost
    EXPECT_EQ(classify_holder(code), HolderType::Unknown);
}

TEST(HolderCode, TheCutOutCornerIsNoHole)
{
    // The corner next to the holes is as bright as a hole; it must not count as one.
    const HolderCode code = read_holder_code(holder_scan(100, {false, false, false, false}), kPixels, 3, kDpi);
    EXPECT_TRUE(code.holder_found);
    EXPECT_THAT(code.holes, ElementsAre(false, false, false, false));
    EXPECT_EQ(classify_holder(code), HolderType::Unknown);
}

TEST(HolderCode, NoHolderInScan)
{
    const std::vector<Line> lines(400, Line(kPixels * 3, kWhite));
    const HolderCode code = read_holder_code(lines, kPixels, 3, kDpi);
    EXPECT_FALSE(code.holder_found);
    EXPECT_EQ(classify_holder(code), HolderType::Unknown);
}

TEST(HolderCode, ScanStartingOnTheHolderIsNotClassified)
{
    // No bright reference above the holder.
    const HolderCode code = read_holder_code(holder_scan(0, {true, true, true, true}), kPixels, 3, kDpi);
    EXPECT_FALSE(code.holder_found);
}

TEST(HolderCode, TooFewLinesAfterTopEdge)
{
    std::vector<Line> lines = holder_scan(101, {true, true, true, true});
    lines.resize(150);
    EXPECT_FALSE(read_holder_code(lines, kPixels, 3, kDpi).holder_found);
}

TEST(HolderCode, RejectsMalformedInput)
{
    EXPECT_THROW(static_cast<void>(read_holder_code({Line(5)}, kPixels, 3, kDpi)), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(read_holder_code({}, kPixels, 2, kDpi)), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(read_holder_code({}, kPixels, 3, 0)), std::invalid_argument);
}

}  // namespace
}  // namespace scan135::image
