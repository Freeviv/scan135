#ifndef SCAN135_DEVICE_CALIBRATION_MATH_HPP
#define SCAN135_DEVICE_CALIBRATION_MATH_HPP

#include "scan135/usb/transport.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

/**
 * @file
 * @brief Calculations of the calibration, derived from the Windows driver's recordings.
 *
 * NOTES.md, "Calibration". Every rule here reproduces the values the driver
 * programmed in recording01 (600 dpi, with and without IR). No USB access: the
 * sequence lives in calibration.hpp.
 */

namespace scan135::device::calib {

inline constexpr std::size_t kChannels = 3;          ///< R, G, B
using ChannelValues = std::array<double, kChannels>; ///< one value per channel

/**
 * @brief Decodes image data: 16-bit little-endian, pixel-interleaved R,G,B.
 * @param data Raw bytes (an odd last byte is ignored).
 * @return The samples.
 */
[[nodiscard]] auto decode_samples(const usb::Bytes& data) -> std::vector<std::uint16_t>;

/**
 * @brief Samples of one channel of one line.
 * @param samples Line-major, pixel-interleaved R,G,B samples.
 * @param width Pixels per line.
 * @param line Line index.
 * @param channel 0..2.
 * @return The channel's samples of that line.
 * @throws std::out_of_range if the line or channel is outside the data.
 */
[[nodiscard]] auto channel_of_line(const std::vector<std::uint16_t>& samples, std::size_t width, std::size_t line,
                                   std::size_t channel) -> std::vector<std::uint16_t>;

// --- AFE offsets ---------------------------------------------------------------

/**
 * @brief Largest AFE offset amount.
 *
 * AFE offsets are 9-bit sign-magnitude: bit 8 = negative, bits 0..7 = amount.
 * Written as AFE register 5..7 with bit 8 in register 0x5D, bits 0..7 in 0x5E.
 */
inline constexpr int kMaxOffset = 255;

/**
 * @param value Offset, clamped to +-kMaxOffset.
 * @return The 9-bit sign-magnitude code.
 */
[[nodiscard]] auto encode_offset(int value) -> std::uint16_t;

/**
 * @param code 9-bit sign-magnitude code.
 * @return The offset.
 */
[[nodiscard]] auto decode_offset(std::uint16_t code) noexcept -> int;

inline constexpr int kProbeOffsetLow = 0x80;  ///< first offset the driver measures at
inline constexpr int kProbeOffsetHigh = 0xFF; ///< second offset the driver measures at

/**
 * @brief Mean of the optical black pixels [first, last] (INI OPTICALBLACK = 5,17).
 * @param channel Samples of one channel of one line.
 * @param first First optical black pixel.
 * @param last Last optical black pixel.
 * @return The mean.
 * @throws std::out_of_range if the range is outside the line.
 */
[[nodiscard]] auto optical_black(const std::vector<std::uint16_t>& channel, std::size_t first, std::size_t last)
    -> double;

/**
 * @brief Black level change per offset step, from the two probe reads.
 * @param black_low Black level at kProbeOffsetLow.
 * @param black_high Black level at kProbeOffsetHigh.
 * @return The slope.
 * @throws std::runtime_error if the black level does not rise with the offset.
 */
[[nodiscard]] auto offset_slope(double black_low, double black_high) -> double;

/**
 * @brief Offset that brings the black level to just above 0.
 *
 * Linear interpolation of the two probe reads, rounded up after adding
 * kBlackOffsetMargin steps. Matches 11 of the 12 recorded values; the twelfth
 * (IR, G, second pass) is 2 steps higher than any simple rule gives.
 * @param black_low Black level at kProbeOffsetLow (+128).
 * @param black_high Black level at kProbeOffsetHigh (+255).
 * @return The offset, clamped to +-kMaxOffset.
 * @throws std::runtime_error as offset_slope().
 */
[[nodiscard]] auto black_offset(double black_low, double black_high) -> int;
inline constexpr double kBlackOffsetMargin = 0.1; ///< steps added before rounding up in black_offset()

/**
 * @brief Offset that lifts the black level from ~0 to @p target.
 *
 * zero_offset + floor(target / slope). Targets: INI LINEDARK (0x300) for the
 * dark shading read, kScanBlackLevel for the white read and the scan.
 * @param zero_offset Offset of black level ~0 (black_offset()).
 * @param slope Black level change per offset step (offset_slope()).
 * @param target Black level wanted.
 * @return The offset.
 * @throws std::invalid_argument unless slope > 0 and target >= 0.
 */
[[nodiscard]] auto pedestal_offset(int zero_offset, double slope, double target) -> int;

/**
 * @brief Black level of the white shading read and the scan.
 *
 * Not in the model file; fitted to the six recorded values (5 exact, 1 one step
 * off: they need 1248.4..1248.8 and no single value satisfies all, within
 * measuring noise).
 */
inline constexpr double kScanBlackLevel = 1250.0;

// --- AFE gains -----------------------------------------------------------------

/**
 * @brief Gain law of the AFE, fitted to the recordings.
 *
 * Amplification kGainLaw / (kGainLaw - code), relative to code 0.
 */
inline constexpr double kGainLaw = 75.0;
inline constexpr std::uint8_t kMaxGainCode = 63; ///< largest AFE gain code

/**
 * @brief 95th percentile of the lit pixels (excludes the unlit border).
 * @param channel Samples of one channel.
 * @param lit_threshold Pixels brighter than this count as lit.
 * @return The percentile, 0 if no pixel is lit.
 */
[[nodiscard]] auto lit_percentile95(const std::vector<std::uint16_t>& channel, std::uint16_t lit_threshold) -> double;
inline constexpr std::uint16_t kLitThreshold = 10000; ///< lit pixel threshold of the calibration reads

/**
 * @brief AFE gain code: floor(kGainLaw - kGainLaw * level / target), clamped to 0..kMaxGainCode.
 * @param level lit_percentile95() of a line read at gain code 0.
 * @param target INI LINEGAIN (0xD600).
 * @return The gain code.
 * @throws std::invalid_argument unless target > 0 and level >= 0.
 */
[[nodiscard]] auto gain_code(double level, double target) -> std::uint8_t;

// --- shading -------------------------------------------------------------------

// The driver reads 128 lines and averages the middle 96 samples per pixel
// (INI PIXELDARKFILTER / PIXELGAINFILTER = 128,16,16).
inline constexpr std::size_t kTrimLow = 16;  ///< lowest samples per pixel left out of the mean
inline constexpr std::size_t kTrimHigh = 16; ///< highest samples per pixel left out of the mean

/**
 * @brief Trimmed mean: floor(sum without the kTrimLow lowest and kTrimHigh highest / count).
 * @param samples The samples of one pixel and channel.
 * @return The mean.
 * @throws std::invalid_argument for fewer than kTrimLow + kTrimHigh + 1 samples.
 */
[[nodiscard]] auto trimmed_mean(std::vector<std::uint16_t> samples) -> std::uint16_t;

/**
 * @brief Shading gain (0x4000 = 1.0): floor(pixel_gain * 0x4000 / white), capped at 0xFFFF.
 * @param pixel_gain INI PIXELGAIN of the channel (0x14000, 0x14800, 0x15600).
 * @param white Trimmed mean of the white read made with the dark table active
 *        (the dark is already subtracted).
 * @return The gain.
 */
[[nodiscard]] auto shading_gain(std::uint32_t pixel_gain, std::uint16_t white) noexcept -> std::uint16_t;
inline constexpr std::uint16_t kUnityShadingGain = 0x4000; ///< shading gain 1.0

/** @brief One shading table entry (one channel of one pixel). */
struct ShadingEntry {
    std::uint16_t dark{};                  ///< subtracted from the sample
    std::uint16_t gain{kUnityShadingGain}; ///< then multiplied by gain / 0x4000
};

/**
 * @brief The lines of one exposure of a toggle (IR) read.
 *
 * The read's lines alternate between @p exposures exposures; the result holds
 * lines index, index + exposures, ... With exposures = 1 this is the whole read.
 * @param samples Line-major, pixel-interleaved R,G,B samples.
 * @param width Pixels per line.
 * @param exposures Exposures per line group.
 * @param index Which exposure.
 * @return That exposure's samples.
 * @throws std::invalid_argument if the data is not a whole number of line
 *         groups or index >= exposures.
 */
[[nodiscard]] auto exposure_lines(const std::vector<std::uint16_t>& samples, std::size_t width, std::size_t exposures,
                                  std::size_t index) -> std::vector<std::uint16_t>;

/**
 * @brief Per-pixel trimmed means of a multi-line read.
 * @param samples Line-major, pixel-interleaved R,G,B samples.
 * @param width Pixels per line.
 * @return result[pixel * 3 + channel].
 * @throws std::invalid_argument if the data is not a whole number of lines.
 */
[[nodiscard]] auto trimmed_means(const std::vector<std::uint16_t>& samples, std::size_t width)
    -> std::vector<std::uint16_t>;

// Shading memory layout: 512-byte blocks of 126 entries (42 pixels x R,G,B,
// 4 bytes {u16 dark, u16 gain} LE each) followed by 8 unused bytes.
inline constexpr std::size_t kShadingBlockBytes = 512;      ///< bytes per shading block
inline constexpr std::size_t kShadingEntriesPerBlock = 126; ///< entries per block (42 pixels x 3)
inline constexpr std::size_t kShadingEntryBytes = 4;        ///< {u16 dark, u16 gain} LE

/**
 * @brief Serialises a shading table in the scanner's memory layout.
 *
 * No padding after the last entry (2592 entries -> 10528 bytes, as recorded at
 * 600 dpi).
 * @param entries Pixel-interleaved R,G,B entries.
 * @return The bytes to upload.
 */
[[nodiscard]] auto shading_table_bytes(const std::vector<ShadingEntry>& entries) -> usb::Bytes;

} // namespace scan135::device::calib

#endif // SCAN135_DEVICE_CALIBRATION_MATH_HPP
