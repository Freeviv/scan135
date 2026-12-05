#include "scan135/image/dust.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <random>
#include <stdexcept>
#include <vector>

namespace scan135::image {
namespace {

constexpr Sample kFilmIr = 40000;

/** @brief An RGBI test image, row-major. */
struct Image {
    std::size_t width{};
    std::size_t height{};
    std::vector<Line> lines; ///< R,G,B,IR per pixel

    Image(std::size_t w, std::size_t h) : width(w), height(h), lines(h, Line(w * 4)) {}

    [[nodiscard]] auto at(std::size_t x, std::size_t y, std::size_t c) -> Sample& { return lines[y][(x * 4) + c]; }
    [[nodiscard]] auto at(std::size_t x, std::size_t y, std::size_t c) const -> Sample { return lines[y][(x * 4) + c]; }
};

/** @brief Smooth colour gradient on clean film (IR at kFilmIr everywhere). */
auto gradient(std::size_t width, std::size_t height) -> Image
{
    Image image(width, height);
    for (std::size_t y = 0; y < height; ++y) {
        for (std::size_t x = 0; x < width; ++x) {
            image.at(x, y, 0) = static_cast<Sample>(10000 + (200 * x));
            image.at(x, y, 1) = static_cast<Sample>(20000 + (150 * y));
            image.at(x, y, 2) = static_cast<Sample>(5000 + (100 * (x + y)));
            image.at(x, y, 3) = kFilmIr;
        }
    }
    return image;
}

/** @brief Darkens a disc in all channels: transmission @p t (0 = opaque). */
void speck(Image& image, double cx, double cy, double radius, double t)
{
    for (std::size_t y = 0; y < image.height; ++y) {
        for (std::size_t x = 0; x < image.width; ++x) {
            if (std::hypot(static_cast<double>(x) - cx, static_cast<double>(y) - cy) <= radius) {
                for (std::size_t c = 0; c < 4; ++c) {
                    image.at(x, y, c) = static_cast<Sample>(std::lround(image.at(x, y, c) * t));
                }
            }
        }
    }
}

struct Result {
    std::vector<Line> lines; ///< R,G,B per pixel
    DustStats stats;

    [[nodiscard]] auto at(std::size_t x, std::size_t y, std::size_t c) const -> Sample { return lines[y][(x * 3) + c]; }
};

auto run(const Image& image, const DustOptions& options) -> Result
{
    Result result;
    DustRemover remover(image.width, options, [&result](const Line& line) { result.lines.push_back(line); });
    for (const auto& line : image.lines) {
        remover.push(line);
    }
    remover.finish();
    result.stats = remover.stats();
    return result;
}

auto small_options() -> DustOptions
{
    DustOptions options;
    options.radius = 6;
    options.search = 12;
    options.grow = 1;
    return options;
}

/** @brief Largest deviation of the result's R,G,B from @p expected over a rectangle. */
auto max_error(const Result& result, const Image& expected, std::size_t x0, std::size_t y0, std::size_t x1,
               std::size_t y1) -> int
{
    int worst = 0;
    for (std::size_t y = y0; y <= y1; ++y) {
        for (std::size_t x = x0; x <= x1; ++x) {
            for (std::size_t c = 0; c < 3; ++c) {
                worst = std::max(worst, std::abs(int{result.at(x, y, c)} - int{expected.at(x, y, c)}));
            }
        }
    }
    return worst;
}

TEST(DustOptions, ScaleWithTheResolution)
{
    EXPECT_EQ(dust_options_for(600).radius, 7U);
    EXPECT_EQ(dust_options_for(3600).radius, 43U);
    EXPECT_EQ(dust_options_for(7200).radius, 85U);
    EXPECT_EQ(dust_options_for(7200).search, 170U);
    EXPECT_EQ(dust_options_for(600).grow, 1U);
    EXPECT_EQ(dust_options_for(3600).grow, 3U);
    EXPECT_EQ(dust_options_for(100).radius, 3U); // lower bound
    EXPECT_THROW(static_cast<void>(dust_options_for(0)), std::invalid_argument);
}

TEST(DustOptions, ComparesAllFields)
{
    const DustOptions a = dust_options_for(2400);
    EXPECT_EQ(a, dust_options_for(2400));
    EXPECT_NE(a, dust_options_for(7200));
    DustOptions b = a;
    b.threshold = 0.9;
    EXPECT_NE(a, b);
    b = a;
    b.min_film_level = 1;
    EXPECT_NE(a, b);
}

TEST(DustRemover, BufferAndVectorLinesGiveTheSameResult)
{
    Image image = gradient(40, 30);
    speck(image, 20, 15, 2.5, 0.0);
    const Result expected = run(image, small_options());

    std::vector<Line> lines;
    DustRemover remover(image.width, small_options(), [&lines](const Line& line) { lines.push_back(line); });
    for (const auto& line : image.lines) {
        remover.push(line.data(), line.size());
    }
    remover.finish();
    EXPECT_EQ(lines, expected.lines);
    EXPECT_EQ(remover.stats().filled, expected.stats.filled);
}

TEST(DustRemover, CleanFilmPassesUnchanged)
{
    const Image image = gradient(60, 50);
    const Result result = run(image, small_options());
    ASSERT_EQ(result.lines.size(), 50U);
    EXPECT_EQ(max_error(result, image, 0, 0, 59, 49), 0);
    EXPECT_EQ(result.stats.pixels, 3000U);
    EXPECT_EQ(result.stats.film, 3000U);
    EXPECT_EQ(result.stats.defects, 0U);
}

TEST(DustRemover, FillsAnOpaqueSpotFromItsSurroundings)
{
    const Image clean = gradient(60, 50);
    Image dirty = clean;
    speck(dirty, 30, 25, 3, 0.0);
    const Result result = run(dirty, small_options());
    // The gradient is linear: the 1/distance mean of opposite neighbours is close.
    EXPECT_LE(max_error(result, clean, 26, 21, 34, 29), 450); // < 1 % of full scale
    EXPECT_EQ(max_error(result, clean, 0, 0, 59, 15), 0);     // away from the spot: untouched
    EXPECT_GT(result.stats.filled, 20U);
    EXPECT_EQ(result.stats.unresolved, 0U);
}

TEST(DustRemover, DividesOutAWideShallowSmudge)
{
    // A disc of radius 4 covers about half of the 13 x 13 density window: dense.
    const Image clean = gradient(60, 50);
    Image dirty = clean;
    speck(dirty, 20, 20, 4, 0.7);
    const Result result = run(dirty, small_options());
    EXPECT_LE(max_error(result, clean, 15, 15, 25, 25), 3); // rounding only
    EXPECT_GT(result.stats.attenuated, 40U);
    EXPECT_EQ(result.stats.filled, 0U);
}

TEST(DustRemover, FillsAnIsolatedFaintSpeckInsteadOfDividing)
{
    // Small and only 30 % dark: on the 135i its blurred IR footprint is wider
    // and shallower than in the visible channels, so division would leave a ring.
    const Image clean = gradient(60, 50);
    Image dirty = clean;
    speck(dirty, 30, 25, 1, 0.7);
    const Result result = run(dirty, small_options());
    EXPECT_GT(result.stats.filled, 4U);
    EXPECT_EQ(result.stats.attenuated, 0U);
    EXPECT_LE(max_error(result, clean, 27, 22, 33, 28), 450);
}

TEST(DustRemover, IgnoresDipsSmallerThanTheMinimumDrop)
{
    // Dense film (IR 6000): a 20 % dip is only 1200 counts, IR noise territory.
    Image image = gradient(60, 50);
    for (auto& line : image.lines) {
        for (std::size_t x = 0; x < 60; ++x) {
            line[(x * 4) + 3] = 6000;
        }
    }
    image.at(30, 25, 3) = 4800;
    Result result = run(image, small_options());
    EXPECT_EQ(result.stats.defects, 0U);
    EXPECT_EQ(max_error(result, image, 0, 0, 59, 49), 0);
    DustOptions sensitive = small_options();
    sensitive.min_drop = 1000;
    result = run(image, sensitive);
    EXPECT_GT(result.stats.defects, 0U);
}

TEST(DustRemover, FindsAScratchAlongTheWholeImage)
{
    const Image clean = gradient(60, 80);
    Image dirty = clean;
    for (std::size_t y = 0; y < 80; ++y) {
        for (std::size_t x = 40; x < 42; ++x) {
            for (std::size_t c = 0; c < 4; ++c) {
                dirty.at(x, y, c) = 0;
            }
        }
    }
    const Result result = run(dirty, small_options());
    EXPECT_LE(max_error(result, clean, 38, 0, 43, 79), 250);
    EXPECT_EQ(result.stats.unresolved, 0U);
}

TEST(DustRemover, LeavesTheHolderAndLargeDarkAreasAlone)
{
    Image image = gradient(80, 60);
    for (std::size_t y = 0; y < 60; ++y) {
        for (std::size_t x = 0; x < 80; ++x) {
            if (x < 20) { // holder: opaque in every channel
                for (std::size_t c = 0; c < 4; ++c) {
                    image.at(x, y, c) = 300;
                }
            }
            else if (x >= 50 && y >= 20 && y < 50) { // a dense image area wider than the closing
                image.at(x, y, 3) = kFilmIr / 2;
            }
        }
    }
    const Result result = run(image, small_options());
    EXPECT_EQ(max_error(result, image, 0, 0, 79, 59), 0);
    EXPECT_EQ(result.stats.defects, 0U);
    EXPECT_EQ(result.stats.film, 60U * 60U);
}

TEST(DustRemover, SilverImageInTheIrChannelShowsAsAHighDefectFraction)
{
    // Silver black-and-white film: the picture itself blocks IR, fine detail everywhere.
    Image image = gradient(64, 64);
    for (std::size_t y = 0; y < 64; ++y) {
        for (std::size_t x = 0; x < 64; ++x) {
            if (((x / 3) + (y / 3)) % 2 == 0) {
                image.at(x, y, 3) = kFilmIr / 3;
            }
        }
    }
    const Result result = run(image, small_options());
    EXPECT_GT(result.stats.defect_fraction(), 0.3);
}

TEST(DustRemover, EmitsAfterItsDelayAndTheRestAtFinish)
{
    const Image image = gradient(10, 100);
    std::size_t emitted = 0;
    DustRemover remover(10, small_options(), [&emitted](const Line& line) {
        EXPECT_EQ(line.size(), 30U);
        ++emitted;
    });
    EXPECT_EQ(remover.delay(), (2U * 6U) + 1U + 12U);
    for (std::size_t y = 0; y < 100; ++y) {
        remover.push(image.lines[y]);
        EXPECT_EQ(emitted, y + 1 > remover.delay() ? y + 1 - remover.delay() : 0U) << "after line " << y;
    }
    remover.finish();
    EXPECT_EQ(emitted, 100U);
}

TEST(DustRemover, HandlesImagesShorterThanItsWindow)
{
    for (const std::size_t height : {std::size_t{1}, std::size_t{2}, std::size_t{7}}) {
        const Image clean = gradient(30, height);
        Image dirty = clean;
        dirty.at(15, 0, 3) = 0; // one opaque pixel
        for (std::size_t c = 0; c < 3; ++c) {
            dirty.at(15, 0, c) = 0;
        }
        const Result result = run(dirty, small_options());
        ASSERT_EQ(result.lines.size(), height);
        EXPECT_LE(max_error(result, clean, 14, 0, 16, 0), 250) << "height " << height;
    }
}

/** @brief Brute-force reference of the whole method, straight from the definitions in dust.hpp. */
auto reference(const Image& image, const DustOptions& o) -> std::vector<Line>
{
    const auto w = static_cast<long>(image.width);
    const auto h = static_cast<long>(image.height);
    const auto r = static_cast<long>(o.radius);
    const auto idx = [w](long x, long y) { return static_cast<std::size_t>((y * w) + x); };
    const auto window = [&](const std::function<double(long, long)>& f, long x, long y, long rad, int mode) {
        // mode: 1 maximum, -1 minimum, 0 mean
        double best = mode > 0 ? -1e300 : 1e300;
        double sum = 0;
        double n = 0;
        for (long yy = std::max(0L, y - rad); yy <= std::min(h - 1, y + rad); ++yy) {
            for (long xx = std::max(0L, x - rad); xx <= std::min(w - 1, x + rad); ++xx) {
                const double v = f(xx, yy);
                best = mode > 0 ? std::max(best, v) : std::min(best, v);
                sum += v;
                n += 1;
            }
        }
        return mode == 0 ? sum / n : best;
    };
    const auto px = [&](long x, long y, std::size_t c) {
        return static_cast<double>(image.at(static_cast<std::size_t>(x), static_cast<std::size_t>(y), c));
    };
    const auto ir = [&](long x, long y) { return px(x, y, 3); };
    std::vector<double> dilated(static_cast<std::size_t>(w * h));
    std::vector<double> clean(dilated.size());
    std::vector<double> raw(dilated.size());
    std::vector<double> mask(dilated.size());
    std::vector<double> density(dilated.size());
    for (long y = 0; y < h; ++y) {
        for (long x = 0; x < w; ++x) {
            dilated[idx(x, y)] = window(ir, x, y, r, 1);
        }
    }
    for (long y = 0; y < h; ++y) {
        for (long x = 0; x < w; ++x) {
            clean[idx(x, y)] = window([&](long xx, long yy) { return dilated[idx(xx, yy)]; }, x, y, r, -1);
            const double c = clean[idx(x, y)];
            raw[idx(x, y)] =
                c >= o.min_film_level && ir(x, y) < o.threshold * c && c - ir(x, y) >= o.min_drop ? 1.0 : 0.0;
        }
    }
    for (long y = 0; y < h; ++y) {
        for (long x = 0; x < w; ++x) {
            mask[idx(x, y)] = window([&](long xx, long yy) { return raw[idx(xx, yy)]; }, x, y,
                                     static_cast<long>(o.grow), 1);
        }
    }
    for (long y = 0; y < h; ++y) {
        for (long x = 0; x < w; ++x) {
            density[idx(x, y)] = window([&](long xx, long yy) { return mask[idx(xx, yy)]; }, x, y, r, 0);
        }
    }
    const auto defect = [&](long x, long y) { return mask[idx(x, y)] > 0 && clean[idx(x, y)] >= o.min_film_level; };
    const auto search = static_cast<long>(o.search);
    std::vector<Line> out(image.height, Line(image.width * 3));
    for (long y = 0; y < h; ++y) {
        for (long x = 0; x < w; ++x) {
            std::array<double, 3> value{px(x, y, 0), px(x, y, 1), px(x, y, 2)};
            if (defect(x, y)) {
                const double t = std::min(1.0, ir(x, y) / clean[idx(x, y)]);
                if (density[idx(x, y)] > o.dense_fraction && t >= o.opaque && t > 0) {
                    for (auto& v : value) {
                        v = std::min(65535.0, v / t);
                    }
                }
                else {
                    std::array<double, 3> sum{};
                    double weights = 0;
                    const std::array<std::array<long, 2>, 4> directions{{{-1, 0}, {1, 0}, {0, -1}, {0, 1}}};
                    for (const auto& d : directions) {
                        for (long k = 1; k <= search; ++k) {
                            const long xx = x + (d[0] * k);
                            const long yy = y + (d[1] * k);
                            if (xx < 0 || yy < 0 || xx >= w || yy >= h) {
                                break;
                            }
                            if (!defect(xx, yy)) {
                                for (std::size_t c = 0; c < 3; ++c) {
                                    sum[c] += px(xx, yy, c) / static_cast<double>(k);
                                }
                                weights += 1.0 / static_cast<double>(k);
                                break;
                            }
                        }
                    }
                    if (weights > 0) {
                        for (std::size_t c = 0; c < 3; ++c) {
                            value[c] = sum[c] / weights;
                        }
                    }
                }
            }
            for (std::size_t c = 0; c < 3; ++c) {
                out[static_cast<std::size_t>(y)][(static_cast<std::size_t>(x) * 3) + c] =
                    static_cast<Sample>(std::lround(value[c]));
            }
        }
    }
    return out;
}

TEST(DustRemover, StreamingFiltersMatchABruteForceReference)
{
    std::mt19937 random(12345); // NOLINT(cert-msc32-c,cert-msc51-cpp): reproducible on purpose
    std::uniform_int_distribution<int> film(30000, 42000);
    std::uniform_int_distribution<int> colour(0, 50000);
    std::uniform_int_distribution<int> dark(0, 25000);
    std::uniform_int_distribution<int> chance(0, 99);
    struct Case {
        std::size_t radius;
        std::size_t grow;
        double dense_fraction;
    };
    for (const Case& k : {Case{1, 0, 0.25}, Case{2, 0, 0.25}, Case{3, 2, 0.25}, Case{5, 1, 0.1}, Case{3, 1, 0.0}, Case{4, 1, 1.0}}) {
        Image image(23, 41);
        for (std::size_t y = 0; y < image.height; ++y) {
            for (std::size_t x = 0; x < image.width; ++x) {
                for (std::size_t c = 0; c < 3; ++c) {
                    image.at(x, y, c) = static_cast<Sample>(colour(random));
                }
                const int roll = chance(random);
                int ir = film(random);
                if (roll < 8) {
                    ir = dark(random); // dust, some of it opaque
                }
                else if (roll < 12) {
                    ir = 500; // no film (below min_film_level)
                }
                image.at(x, y, 3) = static_cast<Sample>(ir);
            }
        }
        DustOptions options;
        options.radius = k.radius;
        options.grow = k.grow;
        options.search = 4;
        options.dense_fraction = k.dense_fraction;
        EXPECT_EQ(run(image, options).lines, reference(image, options))
            << "radius " << k.radius << ", grow " << k.grow << ", dense " << k.dense_fraction;
    }
}

TEST(DustRemover, RefusesBadUse)
{
    const auto noop = [](const Line&) {};
    DustOptions bad = small_options();
    EXPECT_THROW(DustRemover(0, small_options(), noop), std::invalid_argument);
    bad.radius = 0;
    EXPECT_THROW(DustRemover(10, bad, noop), std::invalid_argument);
    bad = small_options();
    bad.threshold = 1.5;
    EXPECT_THROW(DustRemover(10, bad, noop), std::invalid_argument);
    bad = small_options();
    bad.opaque = 1.5;
    EXPECT_THROW(DustRemover(10, bad, noop), std::invalid_argument);
    bad = small_options();
    bad.dense_fraction = -0.1;
    EXPECT_THROW(DustRemover(10, bad, noop), std::invalid_argument);
    EXPECT_THROW(DustRemover(10, small_options(), nullptr), std::invalid_argument);

    DustRemover remover(10, small_options(), noop);
    EXPECT_THROW(remover.push(Line(30)), std::invalid_argument); // RGB only
    remover.finish();
    EXPECT_THROW(remover.push(Line(40)), std::logic_error);
    EXPECT_THROW(remover.finish(), std::logic_error);
}

} // namespace
} // namespace scan135::image
