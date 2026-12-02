#ifndef SCAN135_DEVICE_CALIBRATION_MATH_HPP
#define SCAN135_DEVICE_CALIBRATION_MATH_HPP

#include "scan135/usb/transport.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

/// Calculations of the calibration, derived from the Windows driver's
/// recordings (NOTES.md, "Calibration"). Every rule here reproduces the
/// values the driver programmed in recording01 (600 dpi, with and without IR).
/// No USB access: the sequence lives in calibration.hpp.
namespace scan135::device::calib {

inline constexpr std::size_t kChannels = 3;
using ChannelValues = std::array<double, kChannels>;

/// Image lines arrive as 16-bit little-endian, pixel-interleaved R,G,B.
[[nodiscard]] auto decode_samples(const usb::Bytes& data) -> std::vector<std::uint16_t>;

/// Samples of one channel of one line (line-major, `width` pixels per line).
[[nodiscard]] auto channel_of_line(const std::vector<std::uint16_t>& samples, std::size_t width, std::size_t line,
                                   std::size_t channel) -> std::vector<std::uint16_t>;

// --- AFE offsets ---------------------------------------------------------------

/// AFE offsets are 9-bit sign-magnitude: bit 8 = negative, bits 0..7 = amount.
/// Written as AFE register 5..7 with bit 8 in register 0x5D, bits 0..7 in 0x5E.
inline constexpr int kMaxOffset = 255;
[[nodiscard]] auto encode_offset(int value) -> std::uint16_t; ///< clamps to +-255
[[nodiscard]] auto decode_offset(std::uint16_t code) noexcept -> int;

/// Offsets the driver measures at (sign-magnitude values).
inline constexpr int kProbeOffsetLow = 0x80;
inline constexpr int kProbeOffsetHigh = 0xFF;

/// Mean of the optical black pixels [first, last] (INI OPTICALBLACK = 5,17).
[[nodiscard]] auto optical_black(const std::vector<std::uint16_t>& channel, std::size_t first, std::size_t last)
    -> double;

/// Black level change per offset step, from two probe reads.
[[nodiscard]] auto offset_slope(double black_low, double black_high) -> double;

/// Offset that brings the black level to just above 0: linear interpolation
/// of the two probe reads (black_low at +128, black_high at +255), rounded up
/// after adding kBlackOffsetMargin steps. Matches 11 of the 12 recorded values;
/// the twelfth (IR, G, second pass) is 2 steps higher than any simple rule gives.
[[nodiscard]] auto black_offset(double black_low, double black_high) -> int;
inline constexpr double kBlackOffsetMargin = 0.1;

/// Offset that lifts the black level from ~0 (at `zero_offset`) to `target`:
/// zero_offset + floor(target / slope). Targets: INI LINEDARK (0x300) for the
/// dark shading read, kScanBlackLevel for the white read and the scan.
[[nodiscard]] auto pedestal_offset(int zero_offset, double slope, double target) -> int;

/// Black level of the white shading read and the scan. Not in the model file;
/// fitted to the six recorded values (5 exact, 1 one step off: they need
/// 1248.4..1248.8 and no single value satisfies all, within measuring noise).
inline constexpr double kScanBlackLevel = 1250.0;

// --- AFE gains -----------------------------------------------------------------

/// Gain law of the AFE, fitted to the recordings: amplification
/// kGainLaw / (kGainLaw - code), relative to code 0.
inline constexpr double kGainLaw = 75.0;
inline constexpr std::uint8_t kMaxGainCode = 63;

/// 95th percentile of the pixels brighter than `lit_threshold` (excludes the
/// unlit border). Returns 0 if no pixel is lit.
[[nodiscard]] auto lit_percentile95(const std::vector<std::uint16_t>& channel, std::uint16_t lit_threshold) -> double;
inline constexpr std::uint16_t kLitThreshold = 10000;

/// floor(kGainLaw - kGainLaw * level / target), clamped to 0..kMaxGainCode.
/// `level` = lit_percentile95() of a line read at gain code 0, `target` = INI
/// LINEGAIN (0xD600).
[[nodiscard]] auto gain_code(double level, double target) -> std::uint8_t;

// --- shading -------------------------------------------------------------------

/// The driver reads 128 lines and averages the middle 96 samples per pixel
/// (INI PIXELDARKFILTER / PIXELGAINFILTER = 128,16,16).
inline constexpr std::size_t kTrimLow = 16;
inline constexpr std::size_t kTrimHigh = 16;

/// floor(sum of the samples without the kTrimLow lowest and kTrimHigh highest
/// / count). Throws std::invalid_argument if fewer than kTrimLow+kTrimHigh+1.
[[nodiscard]] auto trimmed_mean(std::vector<std::uint16_t> samples) -> std::uint16_t;

/// Shading gain (0x4000 = 1.0): floor(pixel_gain * 0x4000 / white), capped
/// at 0xFFFF; `white` is the trimmed mean of the white read made with the
/// dark table active, so the dark is already subtracted. `pixel_gain` = INI
/// PIXELGAIN of the channel (0x14000, 0x14800, 0x15600).
[[nodiscard]] auto shading_gain(std::uint32_t pixel_gain, std::uint16_t white) noexcept -> std::uint16_t;
inline constexpr std::uint16_t kUnityShadingGain = 0x4000;

struct ShadingEntry {
    std::uint16_t dark{};
    std::uint16_t gain{kUnityShadingGain};
};

/// The lines of one exposure of a toggle (IR) read, whose lines alternate
/// between `exposures` exposures: lines index, index + exposures, ... With
/// exposures = 1 this is the whole read. Throws std::invalid_argument if the
/// data is not a whole number of line groups or index >= exposures.
[[nodiscard]] auto exposure_lines(const std::vector<std::uint16_t>& samples, std::size_t width, std::size_t exposures,
                                  std::size_t index) -> std::vector<std::uint16_t>;

/// Per-pixel trimmed means of a multi-line read: result[pixel * 3 + channel].
[[nodiscard]] auto trimmed_means(const std::vector<std::uint16_t>& samples, std::size_t width)
    -> std::vector<std::uint16_t>;

/// Shading memory layout: 512-byte blocks of 126 entries (42 pixels x R,G,B,
/// 4 bytes {u16 dark, u16 gain} LE each) followed by 8 unused bytes.
inline constexpr std::size_t kShadingBlockBytes = 512;
inline constexpr std::size_t kShadingEntriesPerBlock = 126;
inline constexpr std::size_t kShadingEntryBytes = 4;

/// Serialises entries (pixel-interleaved R,G,B) in that layout, without
/// padding after the last entry (2592 entries -> 10528 bytes, as recorded at
/// 600 dpi).
[[nodiscard]] auto shading_table_bytes(const std::vector<ShadingEntry>& entries) -> usb::Bytes;

} // namespace scan135::device::calib

#endif // SCAN135_DEVICE_CALIBRATION_MATH_HPP
