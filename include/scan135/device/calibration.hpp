#ifndef SCAN135_DEVICE_CALIBRATION_HPP
#define SCAN135_DEVICE_CALIBRATION_HPP

#include "scan135/config/device_config.hpp"
#include "scan135/device/calibration_math.hpp"
#include "scan135/device/holder.hpp"
#include "scan135/genesys/protocol.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

/// Calibration of the 135i, as the Windows driver does it before a scan
/// (NOTES.md, "Calibration"). Implemented for 600 dpi colour, without IR and
/// with IR (toggle mode): the register blocks of the individual reads are the
/// ones recorded for these modes (recording01/full_size_no_ir, full_size_ir);
/// all values computed by the driver are computed here with calibration_math.hpp.
///
/// In toggle mode every read holds two lines per line, the IR exposure first.
/// The AFE values come from the visible line; dark and white shading are
/// computed per exposure into two tables (IR: PIXELGAIN 1..3, visible: 4..6),
/// and the IR LED is off for the dark read.
///
/// Phases (lamp on unless noted):
///   1. AFE offsets: gain 0, probe offsets +128/+255 on 512 pixels, solve for black 0
///   2. AFE gains: one line of 5184 pixels at gain 0 -> gain codes (target LINEGAIN)
///   3. offsets again with the new gains
///   4. lamp off, offsets at the LINEDARK pedestal, 128 dark lines -> dark shading
///   5. lamp on, offsets at the scan pedestal, 128 white lines with the dark
///      table active -> shading gains (PIXELGAIN)
///   6. verification: 128 more white lines with half the final gains (the
///      final table puts white at PIXELGAIN, above 65535); then the final
///      table is uploaded again
/// The motor is not used. At the end the lamp is switched off and the GPIO
/// registers 0x32/0x33/0x36/0x3A are restored (in the scan configuration
/// 0x101 bit 3 does not report the slot entrance).
namespace scan135::device {

/// Model file values the calibration uses (resolved mode settings).
struct CalibrationConstants {
    std::size_t optical_black_first{5}; ///< OPTICALBLACK
    std::size_t optical_black_last{17};
    double line_dark{0x300};  ///< LINEDARK (first channel; all three are equal)
    double line_gain{0xD600}; ///< LINEGAIN
    std::array<std::uint32_t, calib::kChannels> pixel_gain{0x14000, 0x14800, 0x15600}; ///< PIXELGAIN
    /// Set for toggle (IR) modes, whose PIXELGAIN has six values: the first
    /// three are for the IR exposure, `pixel_gain` holds the last three.
    std::optional<std::array<std::uint32_t, calib::kChannels>> ir_pixel_gain;
    std::uint8_t afe_reg0{0xF8}; ///< AFE registers 0 and 1 from "@"
    std::uint8_t afe_reg1{0x80};
};

/// Reads the constants from resolved mode settings (e.g. Positive/Color/600).
/// Throws ConfigError if a value is missing or malformed.
[[nodiscard]] CalibrationConstants calibration_constants(const config::Settings& mode);

/// Register set written before the first calibration read: the mode's
/// registers from the model file (low bank) with the values the Windows driver
/// used instead (0x0B = 0x8C, 0x7E/0x7F = 0x36/0xB0, 0x8A..0x8F = 0).
[[nodiscard]] std::vector<genesys::RegisterWrite> calibration_setup_registers(const config::Settings& mode);

/// Per-channel level summary of a read.
struct LevelStats {
    calib::ChannelValues mean{};      ///< mean over lit pixels (> kLitThreshold), or all if `dark`
    calib::ChannelValues deviation{}; ///< relative standard deviation over those pixels
};

struct CalibrationResult {
    std::array<int, calib::kChannels> first_zero_offsets{};
    calib::ChannelValues gain_levels{}; ///< p95 of the gain read at code 0
    std::array<std::uint8_t, calib::kChannels> gain_codes{};
    std::array<int, calib::kChannels> zero_offsets{};
    calib::ChannelValues offset_slopes{};
    std::array<int, calib::kChannels> dark_offsets{};
    std::array<int, calib::kChannels> scan_offsets{};
    std::vector<calib::ShadingEntry> shading; ///< pixel-interleaved R,G,B (visible exposure)
    LevelStats dark;                          ///< dark shading read (per-pixel trimmed means)
    LevelStats white;                         ///< white read with the dark table
    LevelStats verification;                  ///< white read with half the final gains (expect PIXELGAIN / 2, flat)
    /// Toggle (IR) mode only: the same for the IR exposure.
    std::vector<calib::ShadingEntry> ir_shading;
    LevelStats ir_dark;
    LevelStats ir_white;
    LevelStats ir_verification;

    [[nodiscard]] bool infrared() const noexcept { return !ir_shading.empty(); }
};

/// Width of the shading reads at 600 dpi and their line count.
inline constexpr std::size_t kShadingWidth = 864;
inline constexpr std::size_t kShadingLines = 128;

/// Runs the calibration. Needs power_on() first; the motor must be idle.
/// `timing.sleep` is used for the lamp delays and status polling.
/// Throws ProtocolError on device errors or timeouts (the lamp is switched off
/// on the way out) and std::runtime_error if the measured data is unusable
/// (e.g. no light reaches the sensor).
CalibrationResult calibrate(genesys::Protocol& protocol, const std::vector<genesys::RegisterWrite>& setup,
                            const CalibrationConstants& constants, const MotionTiming& timing);

} // namespace scan135::device

#endif // SCAN135_DEVICE_CALIBRATION_HPP
