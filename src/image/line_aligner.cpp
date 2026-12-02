#include "scan135/image/line_aligner.hpp"

#include <algorithm>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <utility>

namespace scan135::image {

namespace {

constexpr std::size_t kRed = 0;
constexpr std::size_t kGreen = 1;
constexpr std::size_t kBlue = 2;

}  // namespace

auto ChannelDelays::max() const noexcept -> std::size_t
{
    return std::max({red, green, blue}) + odd_pixels;
}

auto channel_delays(int line_space, unsigned hw_dpi, unsigned scan_dpi) -> ChannelDelays
{
    if (hw_dpi == 0 || scan_dpi == 0) {
        throw std::invalid_argument("channel_delays: resolution must not be zero");
    }
    const auto magnitude = static_cast<unsigned long long>(std::llabs(static_cast<long long>(line_space)));
    const unsigned long long scaled = magnitude * scan_dpi;
    if (scaled % hw_dpi != 0) {
        throw std::invalid_argument("channel_delays: line space " + std::to_string(line_space) + " at " +
                                    std::to_string(scan_dpi) + " dpi is not a whole number of lines");
    }
    const auto step = static_cast<std::size_t>(scaled / hw_dpi);
    if (line_space < 0) {
        return {2 * step, step, 0};
    }
    return {0, step, 2 * step};
}

auto decode_le16(const usb::Bytes& bytes) -> Line
{
    if (bytes.size() % 2 != 0) {
        throw std::invalid_argument("decode_le16: odd byte count");
    }
    Line samples(bytes.size() / 2);
    for (std::size_t i = 0; i < samples.size(); ++i) {
        samples[i] = static_cast<Sample>(bytes[2 * i] | (static_cast<unsigned>(bytes[(2 * i) + 1]) << 8U));
    }
    return samples;
}

LineAligner::LineAligner(std::size_t pixels_per_line, ChannelDelays delays)
    : pixels_per_line_(pixels_per_line), delays_(delays)
{
    if (pixels_per_line == 0) {
        throw std::invalid_argument("LineAligner: pixels_per_line must not be zero");
    }
}

auto LineAligner::push(Line raw) -> std::optional<Line>
{
    if (raw.size() != pixels_per_line_ * kChannels) {
        throw std::invalid_argument("LineAligner: expected " + std::to_string(pixels_per_line_ * kChannels) +
                                    " samples, got " + std::to_string(raw.size()));
    }
    window_.push_back(std::move(raw));
    if (window_.size() <= delays_.max()) {
        return std::nullopt;
    }

    Line out(pixels_per_line_ * kChannels);
    for (std::size_t x = 0; x < pixels_per_line_; ++x) {
        const std::size_t base = x * kChannels;
        const std::size_t extra = (x % 2 == 1) ? delays_.odd_pixels : 0;
        out[base + kRed] = window_[delays_.red + extra][base + kRed];
        out[base + kGreen] = window_[delays_.green + extra][base + kGreen];
        out[base + kBlue] = window_[delays_.blue + extra][base + kBlue];
    }
    window_.pop_front();
    return out;
}

void LineAligner::reset() noexcept
{
    window_.clear();
}

}  // namespace scan135::image
