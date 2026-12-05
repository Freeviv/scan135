#include "scan135/image/frames.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <stdexcept>
#include <vector>

namespace scan135::image {
namespace {

constexpr Sample kBareLight = 65535;
constexpr Sample kHolder = 930;      // as measured: the holder passes ~1.4 % of the light
constexpr double kTopMm = 4.0;       // holder top edge below the scan start
constexpr double kWidthMm = 36.6;    // scan line width
constexpr double kHeightMm = 254.0;  // whole holder

/** @brief A synthetic transmitted-light scan of a holder, RGB, mirrored like scan output. */
class Holder {
public:
    explicit Holder(unsigned dpi = 200)
        : dpi_(dpi), width_(px(kWidthMm)), height_(px(kHeightMm)), pixels_(width_ * height_ * 3, kHolder)
    {
        fill(0, width_, 0, px(kTopMm), kBareLight);
        // the cut-out corner of the holder head, left of the code holes
        fill(0, width_ - px(31.0), px(kTopMm), px(kTopMm + 14.0), kBareLight);
    }

    [[nodiscard]] auto px(double mm) const -> std::size_t
    {
        return static_cast<std::size_t>(std::lround(mm * dpi_ / 25.4));
    }

    /** @brief Opens code hole i (0 = rightmost in the output). */
    void hole(std::size_t i)
    {
        const double centre = 4.6 + (7.0 * static_cast<double>(i));
        fill(width_ - px(centre + 1.75), width_ - px(centre - 1.75), px(kTopMm + 3.0), px(kTopMm + 9.1), kBareLight);
    }

    /** @brief Fills columns [x0, x1), lines [y0, y1) with one grey level. */
    void fill(std::size_t x0, std::size_t x1, std::size_t y0, std::size_t y1, Sample value)
    {
        for (std::size_t y = y0; y < y1; ++y) {
            for (std::size_t x = x0; x < x1; ++x) {
                set(x, y, value, value, value);
            }
        }
    }

    /** @brief A picture: a colour gradient, darker on the left, with a dense band as dark as the holder. */
    void picture(std::size_t x0, std::size_t x1, std::size_t y0, std::size_t y1)
    {
        for (std::size_t y = y0; y < y1; ++y) {
            for (std::size_t x = x0; x < x1; ++x) {
                const auto g = static_cast<Sample>(3000 + (25000 * (x - x0) / (x1 - x0)) + (7 * ((x * 13 + y * 7) % 400)));
                set(x, y, static_cast<Sample>(g / 2), g, static_cast<Sample>(g / 3));
            }
        }
        // a dense area (black sky of a negative) across the whole width, as dark as the holder
        fill(x0, x1, y0 + ((y1 - y0) / 3), y0 + ((y1 - y0) / 3) + px(3.0), 1000);
    }

    void set(std::size_t x, std::size_t y, Sample r, Sample g, Sample b)
    {
        const std::size_t i = ((y * width_) + x) * 3;
        pixels_[i] = r;
        pixels_[i + 1] = g;
        pixels_[i + 2] = b;
    }

    [[nodiscard]] auto layout(const FrameOptions& options = {}) const -> FrameLayout
    {
        FrameFinder finder(width_, 3, dpi_, options);
        for (std::size_t y = 0; y < height_; ++y) {
            const auto begin = pixels_.begin() + static_cast<std::ptrdiff_t>(y * width_ * 3);
            finder.push(Line(begin, begin + static_cast<std::ptrdiff_t>(width_ * 3)));
        }
        return finder.finish();
    }

    /** @brief As layout(), with the lines pushed straight from the pixel buffer. */
    [[nodiscard]] auto layout_from_buffer(const FrameOptions& options = {}) const -> FrameLayout
    {
        FrameFinder finder(width_, 3, dpi_, options);
        for (std::size_t y = 0; y < height_; ++y) {
            finder.push(&pixels_[y * width_ * 3], width_ * 3);
        }
        return finder.finish();
    }

    [[nodiscard]] auto width() const noexcept -> std::size_t { return width_; }

private:
    unsigned dpi_;
    std::size_t width_;
    std::size_t height_;
    std::vector<Sample> pixels_;
};

/** @brief A window as drawn, in pixels: columns [x0, x1), lines [y0, y1). */
struct Window {
    std::size_t x0;
    std::size_t x1;
    std::size_t y0;
    std::size_t y1;
};

/** @brief Strip holder with 6 frames of film; the strip shows clear film below each picture. */
auto strip_holder(Holder& h, std::size_t empty_from = 6) -> std::vector<Window>
{
    for (std::size_t i = 0; i < 4; ++i) {
        h.hole(i);
    }
    std::vector<Window> windows;
    for (std::size_t i = 0; i < 6; ++i) {
        const double top = kTopMm + 21.6 + (37.92 * static_cast<double>(i));
        const Window w{h.px(6.0), h.px(30.1), h.px(top), h.px(top + 36.02)};
        if (i >= empty_from) {
            h.fill(w.x0, w.x1, w.y0, w.y1, kBareLight);
        }
        else {
            // picture, then the clear film between two frames: a strong falling edge 2 mm
            // above the window's bottom edge, the trap for a free edge search
            h.picture(w.x0, w.x1, w.y0, w.y1 - h.px(3.0));
            h.fill(w.x0, w.x1, w.y1 - h.px(3.0), w.y1 - h.px(2.0), 36000);
            h.fill(w.x0, w.x1, w.y1 - h.px(2.0), w.y1, 1600);
        }
        windows.push_back(w);
    }
    return windows;
}

/**
 * @brief Slide holder with 4 slides; each mount opening shows a 0.4 mm black film
 * border around the picture (the inner, stronger edge without IR).
 */
auto slide_holder(Holder& h, std::size_t empty_slot = 4) -> std::vector<Window>
{
    h.hole(0);
    std::vector<Window> windows;
    const std::array<double, 4> play{0.0, 0.6, -0.4, 0.3}; // mounts sit in their slots with some play
    for (std::size_t i = 0; i < 4; ++i) {
        const double top = kTopMm + 22.4 + (62.9 * static_cast<double>(i)) + play.at(i);
        if (i == empty_slot) {
            const Window w{h.px(5.3), h.px(31.3), h.px(top - 1.6), h.px(top + 36.4)}; // the bare slot, 26 x 38 mm
            h.fill(w.x0, w.x1, w.y0, w.y1, kBareLight);
            windows.push_back(w);
            continue;
        }
        const Window w{h.px(6.1), h.px(28.8), h.px(top), h.px(top + 34.8)};
        h.fill(w.x0, w.x1, w.y0, w.y1, 1800);
        h.picture(w.x0 + h.px(0.4), w.x1 - h.px(0.4), w.y0 + h.px(0.4), w.y1 - h.px(0.4));
        windows.push_back(w);
    }
    return windows;
}

/** @brief Expects @p frame to be @p window shrunk by @p inset, each edge within @p tolerance pixels. */
void expect_frame(const Frame& frame, const Window& window, std::size_t inset, std::size_t tolerance)
{
    const auto near = [tolerance](std::size_t actual, std::size_t expected) {
        return static_cast<std::size_t>(std::llabs(static_cast<long long>(actual) - static_cast<long long>(expected))) <=
               tolerance;
    };
    EXPECT_PRED2(near, frame.x, window.x0 + inset);
    EXPECT_PRED2(near, frame.x + frame.width, window.x1 - inset);
    EXPECT_PRED2(near, frame.y, window.y0 + inset);
    EXPECT_PRED2(near, frame.y + frame.height, window.y1 - inset);
}

TEST(FrameFinder, FindsTheSixWindowsOfTheStripHolder)
{
    Holder h;
    const auto windows = strip_holder(h);
    FrameOptions exact;
    exact.inset_mm = 0.0;
    const FrameLayout layout = h.layout(exact);
    EXPECT_EQ(layout.holder, HolderType::FilmStrip);
    ASSERT_EQ(layout.frames.size(), 6U);
    for (std::size_t i = 0; i < 6; ++i) {
        SCOPED_TRACE(i);
        expect_frame(layout.frames[i], windows[i], 0, 1);
        EXPECT_FALSE(layout.frames[i].empty);
    }
}

TEST(FrameFinder, BufferAndVectorLinesGiveTheSameFrames)
{
    Holder h;
    static_cast<void>(strip_holder(h));
    const FrameLayout from_vectors = h.layout();
    const FrameLayout from_buffer = h.layout_from_buffer();
    EXPECT_EQ(from_buffer.holder, from_vectors.holder);
    EXPECT_EQ(from_buffer.frames, from_vectors.frames);
    ASSERT_FALSE(from_vectors.frames.empty());
}

TEST(Frame, ComparesAllFields)
{
    const Frame f{1, 2, 3, 4, false};
    EXPECT_EQ(f, (Frame{1, 2, 3, 4, false}));
    EXPECT_NE(f, (Frame{1, 2, 3, 4, true}));
    EXPECT_NE(f, (Frame{1, 2, 3, 5, false}));
    EXPECT_NE(f, (Frame{0, 2, 3, 4, false}));
}

TEST(FrameFinder, InsetShrinksEveryFrame)
{
    Holder h;
    const auto windows = strip_holder(h);
    const FrameLayout layout = h.layout(); // default inset 0.2 mm
    ASSERT_EQ(layout.frames.size(), 6U);
    expect_frame(layout.frames[2], windows[2], h.px(0.2), 1);
}

TEST(FrameFinder, MarksEmptyStripWindows)
{
    Holder h;
    strip_holder(h, 4); // a strip of 4 frames
    const FrameLayout layout = h.layout();
    ASSERT_EQ(layout.frames.size(), 6U);
    EXPECT_FALSE(layout.frames[3].empty);
    EXPECT_TRUE(layout.frames[4].empty);
    EXPECT_TRUE(layout.frames[5].empty);
}

TEST(FrameFinder, FindsEachSlideAtItsMountOpening)
{
    Holder h;
    const auto windows = slide_holder(h);
    FrameOptions exact;
    exact.inset_mm = 0.0;
    const FrameLayout layout = h.layout(exact);
    EXPECT_EQ(layout.holder, HolderType::MountedSlide);
    ASSERT_EQ(layout.frames.size(), 4U);
    for (std::size_t i = 0; i < 4; ++i) {
        SCOPED_TRACE(i);
        expect_frame(layout.frames[i], windows[i], 0, 1); // the mount edge, not the picture's
        EXPECT_FALSE(layout.frames[i].empty);
    }
}

TEST(FrameFinder, MarksAnEmptySlideSlot)
{
    Holder h;
    slide_holder(h, 2);
    const FrameLayout layout = h.layout();
    ASSERT_EQ(layout.frames.size(), 4U);
    EXPECT_FALSE(layout.frames[1].empty);
    EXPECT_TRUE(layout.frames[2].empty);
    EXPECT_FALSE(layout.frames[3].empty);
}

TEST(FrameFinder, WithoutCodeHolesPairsEdgesAndCannotTellEmpty)
{
    Holder h;
    const auto windows = slide_holder(h);
    h.fill(0, h.width(), 0, h.px(kTopMm + 14.0), kHolder); // no holder head in the scan
    FrameOptions exact;
    exact.inset_mm = 0.0;
    const FrameLayout layout = h.layout(exact);
    EXPECT_EQ(layout.holder, HolderType::Unknown);
    ASSERT_EQ(layout.frames.size(), 4U);
    expect_frame(layout.frames[3], windows[3], 0, 1);
}

TEST(FrameFinder, ScalesToTheScanResolution)
{
    Holder h(400); // map cells of 2 pixels
    const auto windows = strip_holder(h);
    FrameOptions exact;
    exact.inset_mm = 0.0;
    const FrameLayout layout = h.layout(exact);
    ASSERT_EQ(layout.frames.size(), 6U);
    expect_frame(layout.frames[5], windows[5], 0, 2);
}

TEST(FrameFinder, FindsNothingWithoutWindows)
{
    Holder h;
    h.hole(0);
    EXPECT_TRUE(h.layout().frames.empty());
    FrameFinder empty(100, 3, 600);
    EXPECT_TRUE(empty.finish().frames.empty());
}

TEST(FrameFinder, RefusesBadUse)
{
    EXPECT_THROW(FrameFinder(0, 3, 600), std::invalid_argument);
    EXPECT_THROW(FrameFinder(10, 0, 600), std::invalid_argument);
    EXPECT_THROW(FrameFinder(10, 5, 600), std::invalid_argument);
    EXPECT_THROW(FrameFinder(10, 3, 0), std::invalid_argument);
    FrameOptions bad;
    bad.inset_mm = -1.0;
    EXPECT_THROW(FrameFinder(10, 3, 600, bad), std::invalid_argument);
    FrameFinder finder(10, 3, 600);
    EXPECT_THROW(finder.push(Line(29)), std::invalid_argument);
    static_cast<void>(finder.finish());
    EXPECT_THROW(finder.push(Line(30)), std::logic_error);
    EXPECT_THROW(static_cast<void>(finder.finish()), std::logic_error);
}

// --- FrameSplitter ---------------------------------------------------------------

/** @brief Line y of a 2-channel test image: sample = 1000 * y + 10 * x + channel. */
auto numbered_line(std::size_t y, std::size_t width) -> Line
{
    Line line(width * 2);
    for (std::size_t x = 0; x < width; ++x) {
        for (std::size_t c = 0; c < 2; ++c) {
            line[(x * 2) + c] = static_cast<Sample>((1000 * y) + (10 * x) + c);
        }
    }
    return line;
}

TEST(FrameSplitter, CutsEachFrameInTheCallersOrder)
{
    // given bottom frame first: indices refer to this list
    const std::vector<Frame> frames{{3, 6, 2, 2, false}, {1, 1, 3, 2, false}};
    std::vector<std::vector<Line>> out(2);
    FrameSplitter splitter(6, 2, frames, [&out](std::size_t frame, const Line& line) { out.at(frame).push_back(line); });
    for (std::size_t y = 0; y < 10; ++y) {
        splitter.push(numbered_line(y, 6));
    }
    EXPECT_EQ(splitter.lines(), 10U);
    ASSERT_EQ(out[1].size(), 2U);
    EXPECT_THAT(out[1][0], ::testing::ElementsAre(1010, 1011, 1020, 1021, 1030, 1031));
    EXPECT_THAT(out[1][1], ::testing::ElementsAre(2010, 2011, 2020, 2021, 2030, 2031));
    ASSERT_EQ(out[0].size(), 2U);
    EXPECT_THAT(out[0][0], ::testing::ElementsAre(6030, 6031, 6040, 6041));
    EXPECT_THAT(out[0][1], ::testing::ElementsAre(7030, 7031, 7040, 7041));
}

TEST(FrameSplitter, TakesLinesFromAnyBuffer)
{
    std::vector<Line> out;
    FrameSplitter splitter(6, 2, {{1, 1, 3, 2, false}}, [&out](std::size_t, const Line& line) { out.push_back(line); });
    for (std::size_t y = 0; y < 4; ++y) {
        const Line line = numbered_line(y, 6);
        splitter.push(line.data(), line.size());
    }
    ASSERT_EQ(out.size(), 2U);
    EXPECT_THAT(out[0], ::testing::ElementsAre(1010, 1011, 1020, 1021, 1030, 1031));
    EXPECT_THROW(splitter.push(nullptr, 12), std::invalid_argument);
    const Line short_line(11);
    EXPECT_THROW(splitter.push(short_line.data(), short_line.size()), std::invalid_argument);
}

TEST(FrameSplitter, AFrameRunningPastTheScanEndsShort)
{
    std::size_t lines = 0;
    FrameSplitter splitter(4, 2, {{0, 2, 4, 100, false}}, [&lines](std::size_t, const Line&) { ++lines; });
    for (std::size_t y = 0; y < 5; ++y) {
        splitter.push(numbered_line(y, 4));
    }
    EXPECT_EQ(lines, 3U);
}

TEST(FrameSplitter, RefusesBadFrames)
{
    const auto noop = [](std::size_t, const Line&) {};
    EXPECT_THROW(FrameSplitter(4, 2, {{2, 0, 3, 1, false}}, noop), std::invalid_argument); // past the line end
    EXPECT_THROW(FrameSplitter(4, 2, {{0, 0, 0, 1, false}}, noop), std::invalid_argument); // no width
    EXPECT_THROW(FrameSplitter(4, 2, {{0, 0, 2, 3, false}, {2, 2, 2, 3, false}}, noop),
                 std::invalid_argument); // overlapping lines
    EXPECT_THROW(FrameSplitter(0, 2, {}, noop), std::invalid_argument);
    EXPECT_THROW(FrameSplitter(4, 2, {}, nullptr), std::invalid_argument);
    FrameSplitter splitter(4, 2, {}, noop);
    EXPECT_THROW(splitter.push(Line(7)), std::invalid_argument);
}

} // namespace
} // namespace scan135::image
