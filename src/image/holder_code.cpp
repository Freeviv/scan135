#include "scan135/image/holder_code.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace scan135::image {

namespace {

constexpr double kMmPerInch = 25.4;
constexpr std::size_t kGreen = 1;

// Geometry in mm (see header).
constexpr double kEdgeSearchLeftMm = 2.0;    // the holder's top edge is straight from here ...
constexpr double kEdgeSearchRightMm = 28.0;  // ... to here (a notch follows on the right)
constexpr double kHoleCentreYMm = 6.0;       // holes span 3.0..9.1 mm below the top edge
constexpr double kHoleHalfHeightMm = 1.5;
constexpr double kFirstHoleCentreXMm = 4.6;
constexpr double kHolePitchMm = 7.0;
constexpr double kHoleHalfWidthMm = 1.0;
constexpr double kBrightFraction = 0.5;  // of the reference level above the holder

[[nodiscard]] auto mm_to_px(double mm, unsigned dpi) noexcept -> std::size_t
{
    return static_cast<std::size_t>(std::lround(mm * dpi / kMmPerInch));
}

class GreenView {
public:
    GreenView(const std::vector<Line>& lines, std::size_t pixels, std::size_t channels) noexcept
        : lines_(&lines), pixels_(pixels), channels_(channels)
    {
    }

    /**
     * @brief Mean green over lines [y0, y1] and raw columns [raw_x0, raw_x1]
     * (inclusive, clamped; raw_x0 <= raw_x1 < pixels).
     * Raw columns count from the start of the transferred line, which is the
     * right edge of the mirrored output lines this view reads.
     */
    [[nodiscard]] auto mean(std::size_t y0, std::size_t y1, std::size_t raw_x0, std::size_t raw_x1) const -> double
    {
        raw_x1 = std::min(raw_x1, pixels_ - 1);
        const std::size_t x0 = pixels_ - 1 - raw_x1;
        const std::size_t x1 = pixels_ - 1 - raw_x0;
        y1 = std::min(y1, lines_->size() - 1);
        double sum = 0.0;
        std::size_t count = 0;
        for (std::size_t y = y0; y <= y1; ++y) {
            const Line& line = (*lines_)[y];
            for (std::size_t x = x0; x <= x1; ++x) {
                sum += line[(x * channels_) + kGreen];
                ++count;
            }
        }
        return count == 0 ? 0.0 : sum / static_cast<double>(count);
    }

private:
    const std::vector<Line>* lines_;
    std::size_t pixels_;
    std::size_t channels_;
};

}  // namespace

auto read_holder_code(const std::vector<Line>& lines, std::size_t pixels, std::size_t channels, unsigned dpi)
    -> HolderCode
{
    if (pixels == 0 || dpi == 0 || (channels != kChannels && channels != kChannels + 1)) {
        throw std::invalid_argument("read_holder_code: invalid pixels, channels or dpi");
    }
    for (const Line& line : lines) {
        if (line.size() != pixels * channels) {
            throw std::invalid_argument("read_holder_code: line size does not match pixels * channels");
        }
    }

    HolderCode code;
    if (lines.empty()) {
        return code;
    }

    const GreenView green(lines, pixels, channels);
    const std::size_t edge_x0 = mm_to_px(kEdgeSearchLeftMm, dpi);
    const std::size_t edge_x1 = mm_to_px(kEdgeSearchRightMm, dpi);
    if (edge_x1 >= pixels) {
        return code;  // line narrower than a holder head
    }
    const double reference = green.mean(0, 0, edge_x0, edge_x1);
    const double threshold = reference * kBrightFraction;

    std::size_t top = 0;
    while (top < lines.size() && green.mean(top, top, edge_x0, edge_x1) >= threshold) {
        ++top;
    }
    const std::size_t hole_y = top + mm_to_px(kHoleCentreYMm, dpi);
    const std::size_t half_height = mm_to_px(kHoleHalfHeightMm, dpi);
    if (top == 0 || top >= lines.size() || hole_y + half_height >= lines.size()) {
        return code;  // no bright area above, no holder, or not enough lines
    }

    code.holder_found = true;
    code.top_line = top;
    const std::size_t half_width = mm_to_px(kHoleHalfWidthMm, dpi);
    for (std::size_t i = 0; i < kHolderCodeHoles; ++i) {
        const std::size_t centre = mm_to_px(kFirstHoleCentreXMm + (kHolePitchMm * static_cast<double>(i)), dpi);
        code.holes.at(i) =
            green.mean(hole_y - half_height, hole_y + half_height, centre - half_width, centre + half_width) >=
            threshold;
    }
    return code;
}

auto classify_holder(const HolderCode& code) noexcept -> HolderType
{
    if (!code.holder_found) {
        return HolderType::Unknown;
    }
    const auto& h = code.holes;
    if (h[0] && h[1] && h[2] && h[3]) {
        return HolderType::FilmStrip;
    }
    if (h[0] && !h[1] && !h[2] && !h[3]) {
        return HolderType::MountedSlide;
    }
    return HolderType::Unknown;
}

}  // namespace scan135::image
