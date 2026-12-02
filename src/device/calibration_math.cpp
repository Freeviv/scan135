#include "scan135/device/calibration_math.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace scan135::device::calib {

namespace {

constexpr std::uint16_t kOffsetSignBit = 0x100;
constexpr unsigned kOffsetMagnitudeMask = 0xFF;
constexpr double kProbeDistance = kProbeOffsetHigh - kProbeOffsetLow;
constexpr std::uint32_t kGainOne = kUnityShadingGain;

void append_u16(usb::Bytes& out, std::uint16_t value)
{
    out.push_back(static_cast<std::uint8_t>(value & 0xFFU));
    out.push_back(static_cast<std::uint8_t>(value >> 8U));
}

} // namespace

auto decode_samples(const usb::Bytes& data) -> std::vector<std::uint16_t>
{
    std::vector<std::uint16_t> samples(data.size() / 2);
    for (std::size_t i = 0; i < samples.size(); ++i) {
        samples[i] = static_cast<std::uint16_t>(data[2 * i] | (static_cast<unsigned>(data[(2 * i) + 1]) << 8U));
    }
    return samples;
}

auto channel_of_line(const std::vector<std::uint16_t>& samples, std::size_t width, std::size_t line,
                     std::size_t channel) -> std::vector<std::uint16_t>
{
    if (channel >= kChannels || width == 0 || (line + 1) * width * kChannels > samples.size()) {
        throw std::out_of_range("channel_of_line: line or channel outside the data");
    }
    std::vector<std::uint16_t> out(width);
    const std::size_t base = (line * width * kChannels) + channel;
    for (std::size_t x = 0; x < width; ++x) {
        out[x] = samples[base + (x * kChannels)];
    }
    return out;
}

auto encode_offset(int value) -> std::uint16_t
{
    const int clamped = std::clamp(value, -kMaxOffset, kMaxOffset);
    const auto magnitude = static_cast<std::uint16_t>(std::abs(clamped));
    return clamped < 0 ? static_cast<std::uint16_t>(kOffsetSignBit | magnitude) : magnitude;
}

auto decode_offset(std::uint16_t code) noexcept -> int
{
    const auto magnitude = static_cast<int>(code & kOffsetMagnitudeMask);
    return (code & kOffsetSignBit) != 0 ? -magnitude : magnitude;
}

auto optical_black(const std::vector<std::uint16_t>& channel, std::size_t first, std::size_t last) -> double
{
    if (first > last || last >= channel.size()) {
        throw std::out_of_range("optical_black: pixel range outside the line");
    }
    const double sum = std::accumulate(channel.begin() + static_cast<std::ptrdiff_t>(first),
                                       channel.begin() + static_cast<std::ptrdiff_t>(last) + 1, 0.0);
    return sum / static_cast<double>(last - first + 1);
}

auto offset_slope(double black_low, double black_high) -> double
{
    const double slope = (black_high - black_low) / kProbeDistance;
    if (!(slope > 0.0)) {
        throw std::runtime_error("offset calibration: black level does not rise with the offset");
    }
    return slope;
}

auto black_offset(double black_low, double black_high) -> int
{
    const double exact = kProbeOffsetLow - (black_low / offset_slope(black_low, black_high));
    return std::clamp(static_cast<int>(std::ceil(exact + kBlackOffsetMargin)), -kMaxOffset, kMaxOffset);
}

auto pedestal_offset(int zero_offset, double slope, double target) -> int
{
    if (!(slope > 0.0) || target < 0.0) {
        throw std::invalid_argument("pedestal_offset: slope must be positive and target not negative");
    }
    return std::clamp(zero_offset + static_cast<int>(std::floor(target / slope)), -kMaxOffset, kMaxOffset);
}

auto lit_percentile95(const std::vector<std::uint16_t>& channel, std::uint16_t lit_threshold) -> double
{
    std::vector<std::uint16_t> lit;
    std::copy_if(channel.begin(), channel.end(), std::back_inserter(lit),
                 [lit_threshold](std::uint16_t v) { return v > lit_threshold; });
    if (lit.empty()) {
        return 0.0;
    }
    constexpr std::size_t kPercent = 95;
    constexpr std::size_t kHundred = 100;
    const std::size_t rank = lit.size() * kPercent / kHundred;
    std::nth_element(lit.begin(), lit.begin() + static_cast<std::ptrdiff_t>(rank), lit.end());
    return lit[rank];
}

auto gain_code(double level, double target) -> std::uint8_t
{
    if (!(target > 0.0) || level < 0.0) {
        throw std::invalid_argument("gain_code: target must be positive and level not negative");
    }
    const double exact = std::floor(kGainLaw - (kGainLaw * level / target));
    return static_cast<std::uint8_t>(std::clamp(exact, 0.0, static_cast<double>(kMaxGainCode)));
}

auto trimmed_mean(std::vector<std::uint16_t> samples) -> std::uint16_t
{
    if (samples.size() <= kTrimLow + kTrimHigh) {
        throw std::invalid_argument("trimmed_mean: too few samples");
    }
    std::sort(samples.begin(), samples.end());
    const auto first = samples.begin() + static_cast<std::ptrdiff_t>(kTrimLow);
    const auto last = samples.end() - static_cast<std::ptrdiff_t>(kTrimHigh);
    const std::uint64_t sum = std::accumulate(first, last, std::uint64_t{0});
    return static_cast<std::uint16_t>(sum / static_cast<std::uint64_t>(last - first));
}

auto shading_gain(std::uint32_t pixel_gain, std::uint16_t white) noexcept -> std::uint16_t
{
    constexpr std::uint64_t kMaxGain = std::numeric_limits<std::uint16_t>::max();
    if (white == 0) {
        return static_cast<std::uint16_t>(kMaxGain);
    }
    const std::uint64_t gain = std::uint64_t{pixel_gain} * kGainOne / white;
    return static_cast<std::uint16_t>(std::min(gain, kMaxGain));
}

auto exposure_lines(const std::vector<std::uint16_t>& samples, std::size_t width, std::size_t exposures,
                    std::size_t index) -> std::vector<std::uint16_t>
{
    const std::size_t per_line = width * kChannels;
    if (width == 0 || exposures == 0 || index >= exposures || samples.size() % (per_line * exposures) != 0) {
        throw std::invalid_argument("exposure_lines: data is not a whole number of line groups");
    }
    const std::size_t lines = samples.size() / per_line;
    std::vector<std::uint16_t> out;
    out.reserve(samples.size() / exposures);
    for (std::size_t line = index; line < lines; line += exposures) {
        const auto first = samples.begin() + static_cast<std::ptrdiff_t>(line * per_line);
        out.insert(out.end(), first, first + static_cast<std::ptrdiff_t>(per_line));
    }
    return out;
}

auto trimmed_means(const std::vector<std::uint16_t>& samples, std::size_t width) -> std::vector<std::uint16_t>
{
    const std::size_t per_line = width * kChannels;
    if (width == 0 || samples.size() % per_line != 0) {
        throw std::invalid_argument("trimmed_means: data is not a whole number of lines");
    }
    const std::size_t lines = samples.size() / per_line;
    std::vector<std::uint16_t> out(per_line);
    std::vector<std::uint16_t> column(lines);
    for (std::size_t i = 0; i < per_line; ++i) {
        for (std::size_t line = 0; line < lines; ++line) {
            column[line] = samples[(line * per_line) + i];
        }
        out[i] = trimmed_mean(column);
    }
    return out;
}

auto shading_table_bytes(const std::vector<ShadingEntry>& entries) -> usb::Bytes
{
    usb::Bytes out;
    const std::size_t blocks = (entries.size() + kShadingEntriesPerBlock - 1) / kShadingEntriesPerBlock;
    out.reserve(blocks * kShadingBlockBytes);
    for (std::size_t i = 0; i < entries.size(); ++i) {
        if (i > 0 && i % kShadingEntriesPerBlock == 0) {
            out.resize(out.size() + kShadingBlockBytes - (kShadingEntriesPerBlock * kShadingEntryBytes), 0);
        }
        append_u16(out, entries[i].dark);
        append_u16(out, entries[i].gain);
    }
    return out; // no padding after the last entry (10528 bytes for 2592 entries, as recorded)
}

} // namespace scan135::device::calib
