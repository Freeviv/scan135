#include "scan135/image/line_aligner.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <optional>
#include <stdexcept>
#include <vector>

namespace scan135::image {
namespace {

using ::testing::ElementsAre;

// --- channel_delays --------------------------------------------------------------

TEST(ChannelDelays, MatchesMeasurementAt600Dpi)
{
    // Captures: R lags B by 4 lines, G lags B by 2 (INI LineSpace=-24 @ 7200).
    EXPECT_EQ(channel_delays(-24, 7200, 600), (ChannelDelays{4, 2, 0}));
}

TEST(ChannelDelays, ScalesWithResolution)
{
    // All but 300 dpi measured on the recording02 resolution sweep.
    EXPECT_EQ(channel_delays(-24, 7200, 300), (ChannelDelays{2, 1, 0}));
    EXPECT_EQ(channel_delays(-24, 7200, 1200), (ChannelDelays{8, 4, 0}));
    EXPECT_EQ(channel_delays(-24, 7200, 1800), (ChannelDelays{12, 6, 0}));
    EXPECT_EQ(channel_delays(-24, 7200, 2400), (ChannelDelays{16, 8, 0}));
    EXPECT_EQ(channel_delays(-24, 7200, 3600), (ChannelDelays{24, 12, 0}));
    EXPECT_EQ(channel_delays(-24, 7200, 7200), (ChannelDelays{48, 24, 0}));
}

TEST(ChannelDelays, PositiveLineSpaceDelaysBlue)
{
    EXPECT_EQ(channel_delays(24, 7200, 600), (ChannelDelays{0, 2, 4}));
}

TEST(ChannelDelays, ZeroLineSpaceMeansNoDelay)
{
    EXPECT_EQ(channel_delays(0, 7200, 600).max(), 0U);
}

TEST(ChannelDelays, RejectsFractionalDelay)
{
    EXPECT_THROW(static_cast<void>(channel_delays(-24, 7200, 100)), std::invalid_argument);
}

TEST(ChannelDelays, RejectsZeroResolution)
{
    EXPECT_THROW(static_cast<void>(channel_delays(-24, 0, 600)), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(channel_delays(-24, 7200, 0)), std::invalid_argument);
}

// --- decode_le16 ------------------------------------------------------------------

TEST(DecodeLe16, DecodesLittleEndian)
{
    EXPECT_THAT(decode_le16({0x23, 0x09, 0xFF, 0xFF, 0x00, 0x01}), ElementsAre(0x0923, 0xFFFF, 0x0100));
}

TEST(DecodeLe16, RejectsOddLength)
{
    EXPECT_THROW(static_cast<void>(decode_le16({0x01, 0x02, 0x03})), std::invalid_argument);
}

// --- LineAligner -------------------------------------------------------------------

/**
 * @brief Stream line s of a 1-pixel scan: each channel encodes the scene line it
 * belongs to (R lags 4, G lags 2, B none) plus a channel marker.
 */
auto stream_line(int s) -> Line
{
    auto sample = [](int scene, int channel) {
        return static_cast<Sample>(scene >= 0 ? (scene * 10) + channel : 0xFFFF);
    };
    return {sample(s - 4, 1), sample(s - 2, 2), sample(s, 3)};
}

TEST(LineAligner, ReassemblesSceneLines)
{
    LineAligner aligner(1, ChannelDelays{4, 2, 0});
    std::vector<Line> out;
    for (int s = 0; s < 10; ++s) {
        if (auto line = aligner.push(stream_line(s))) {
            out.push_back(*line);
        }
    }
    // 10 input lines, delay 4 -> 6 output lines.
    ASSERT_EQ(out.size(), 6U);
    // Output y takes R from stream y+4 (scene y), G from y+2 (scene y), B from y (scene y).
    for (std::size_t y = 0; y < out.size(); ++y) {
        const int scene = static_cast<int>(y);
        EXPECT_THAT(out[y], ElementsAre((scene * 10) + 1, (scene * 10) + 2, (scene * 10) + 3)) << "line " << y;
    }
}

TEST(LineAligner, ZeroDelayPassesLinesThrough)
{
    LineAligner aligner(2, ChannelDelays{});
    const auto out = aligner.push({1, 2, 3, 4, 5, 6});
    ASSERT_TRUE(out.has_value());
    EXPECT_THAT(out.value_or(Line{}), ElementsAre(1, 2, 3, 4, 5, 6));
}

TEST(LineAligner, KeepsPixelsSeparate)
{
    LineAligner aligner(2, ChannelDelays{1, 0, 0});
    EXPECT_FALSE(aligner.push({10, 11, 12, 20, 21, 22}).has_value());
    const auto out = aligner.push({30, 31, 32, 40, 41, 42});
    ASSERT_TRUE(out.has_value());
    // R from the 2nd stream line, G and B from the 1st.
    EXPECT_THAT(out.value_or(Line{}), ElementsAre(30, 11, 12, 40, 21, 22));
}

TEST(LineAligner, OddPixelsLagByTheStagger)
{
    // 7200 dpi: odd pixels see a scene line `odd_pixels` lines after the even ones.
    ChannelDelays delays{2, 1, 0};
    delays.odd_pixels = 3;
    EXPECT_EQ(delays.max(), 5U);
    LineAligner aligner(4, delays);
    std::vector<Line> out;
    for (std::uint16_t s = 0; s < 8; ++s) {
        if (auto line = aligner.push(Line(12, s))) { // every sample = stream line
            out.push_back(*line);
        }
    }
    ASSERT_EQ(out.size(), 3U); // 8 lines - 5
    // Pixels 0 and 2: R/G/B from lines 2/1/0; pixels 1 and 3 three lines later.
    EXPECT_THAT(out[0], ElementsAre(2, 1, 0, 5, 4, 3, 2, 1, 0, 5, 4, 3));
    EXPECT_THAT(out[2], ElementsAre(4, 3, 2, 7, 6, 5, 4, 3, 2, 7, 6, 5));
}

TEST(LineAligner, ResetDropsBufferedLines)
{
    LineAligner aligner(1, ChannelDelays{1, 0, 0});
    EXPECT_FALSE(aligner.push({1, 1, 1}).has_value());
    aligner.reset();
    EXPECT_FALSE(aligner.push({2, 2, 2}).has_value());
    const auto out = aligner.push({3, 3, 3});
    ASSERT_TRUE(out.has_value());
    EXPECT_THAT(out.value_or(Line{}), ElementsAre(3, 2, 2));
}

TEST(LineAligner, RejectsWrongLineLength)
{
    LineAligner aligner(2, ChannelDelays{});
    EXPECT_THROW(static_cast<void>(aligner.push({1, 2, 3})), std::invalid_argument);
}

TEST(LineAligner, RejectsZeroWidth)
{
    EXPECT_THROW(LineAligner(0, ChannelDelays{}), std::invalid_argument);
}

}  // namespace
}  // namespace scan135::image
