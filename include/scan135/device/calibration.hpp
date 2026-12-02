#ifndef SCAN135_DEVICE_CALIBRATION_HPP
#define SCAN135_DEVICE_CALIBRATION_HPP

#include "scan135/config/device_config.hpp"
#include "scan135/device/calibration_math.hpp"
#include "scan135/device/holder.hpp"
#include "scan135/genesys/protocol.hpp"
#include "scan135/genesys/scan_plan.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

/**
 * @file
 * @brief Calibration of the 135i, as the Windows driver does it before a scan.
 *
 * NOTES.md, "Calibration". Implemented for colour at 600..7200 dpi, positive
 * and negative film, without and with IR (toggle mode). The register blocks of
 * the reads are the ones recorded at 600 dpi (recording01) with the
 * mode-dependent values replaced (resolution, window, line count and length,
 * 0x2B, acceleration), as all captures 600..3600 dpi show; all values computed
 * by the driver are computed here with calibration_math.hpp.
 *
 * In toggle mode every read holds two lines per line, the IR exposure first.
 * The AFE values come from the visible line; dark and white shading are
 * computed per exposure into two tables (IR: PIXELGAIN 1..3, visible: 4..6),
 * and the IR LED is off for the dark read.
 *
 * Phases (lamp on unless noted):
 * 1. AFE offsets: gain 0, probe offsets +128/+255 on 512 pixels, solve for black 0
 * 2. AFE gains: one line of 5184 pixels at gain 0 -> gain codes (target LINEGAIN)
 * 3. offsets again with the new gains
 * 4. lamp off, offsets at the LINEDARK pedestal, 128 dark lines of the scan's
 *    width and resolution -> dark shading
 * 5. lamp on, offsets at the scan pedestal, 128 white lines with the dark table
 *    active -> shading gains (PIXELGAIN)
 * 6. verification: 128 more white lines with half the final gains (the final
 *    table puts white at PIXELGAIN, above 65535); then the final table is
 *    uploaded again
 *
 * The motor is not used. At the end the lamp is switched off and the GPIO
 * registers 0x32/0x33/0x36/0x3A are restored (in the scan configuration
 * 0x101 bit 3 does not report the slot entrance).
 */

namespace scan135::device {

/** @brief Model file values the calibration uses (from the resolved mode settings). */
struct CalibrationConstants {
    std::size_t optical_black_first{5}; ///< OPTICALBLACK, first pixel
    std::size_t optical_black_last{17}; ///< OPTICALBLACK, last pixel
    double line_dark{0x300};  ///< LINEDARK (first channel; all three are equal)
    double line_gain{0xD600}; ///< LINEGAIN
    std::array<std::uint32_t, calib::kChannels> pixel_gain{0x14000, 0x14800, 0x15600}; ///< PIXELGAIN
    /**
     * @brief Set for toggle (IR) modes, whose PIXELGAIN has six values.
     *
     * The first three are for the IR exposure; pixel_gain holds the last three.
     */
    std::optional<std::array<std::uint32_t, calib::kChannels>> ir_pixel_gain;
    std::uint8_t afe_reg0{0xF8}; ///< AFE register 0 from "@"
    std::uint8_t afe_reg1{0x80}; ///< AFE register 1 from "@"
};

/**
 * @brief Reads the constants from resolved mode settings.
 * @param mode Settings of a mode, e.g. Positive/Color/600.
 * @return The constants.
 * @throws ConfigError if a value is missing or malformed.
 */
[[nodiscard]] auto calibration_constants(const config::Settings& mode) -> CalibrationConstants;

/**
 * @brief Register set written before the first calibration read.
 *
 * The mode's registers from the model file (low bank) with the values the
 * Windows driver used instead (0x0B = 0x8C, 0x7E/0x7F = 0x36/0xB0,
 * 0x8A..0x8F = 0).
 * @param mode Settings of a mode.
 * @return The writes.
 * @throws ConfigError on malformed register entries.
 */
[[nodiscard]] auto calibration_setup_registers(const config::Settings& mode) -> std::vector<genesys::RegisterWrite>;

/** @brief Per-channel level summary of a read. */
struct LevelStats {
    calib::ChannelValues mean{};      ///< mean over lit pixels (> kLitThreshold), or all for a dark read
    calib::ChannelValues deviation{}; ///< relative standard deviation over those pixels
};

/** @brief Result of a calibration; also what a later scan can reuse. */
struct CalibrationResult {
    /**
     * @brief The mode it was measured for (ScanRequest::lines is not used).
     *
     * A scan can reuse the calibration only in the same resolution, film and IR mode.
     */
    genesys::ScanRequest mode;
    std::array<int, calib::kChannels> first_zero_offsets{}; ///< AFE offsets for black 0 at gain 0
    calib::ChannelValues gain_levels{}; ///< p95 of the gain read at code 0
    std::array<std::uint8_t, calib::kChannels> gain_codes{}; ///< AFE gain codes
    std::array<int, calib::kChannels> zero_offsets{};        ///< AFE offsets for black 0 with the gains
    calib::ChannelValues offset_slopes{};                    ///< black level change per offset step
    std::array<int, calib::kChannels> dark_offsets{};        ///< AFE offsets of the dark read (LINEDARK pedestal)
    std::array<int, calib::kChannels> scan_offsets{};        ///< AFE offsets of the white read and the scan
    std::vector<calib::ShadingEntry> shading; ///< pixel-interleaved R,G,B (visible exposure)
    LevelStats dark;                          ///< dark shading read (per-pixel trimmed means)
    LevelStats white;                         ///< white read with the dark table
    LevelStats verification;                  ///< white read with half the final gains (expect PIXELGAIN / 2, flat)
    std::vector<calib::ShadingEntry> ir_shading; ///< toggle (IR) mode only: shading of the IR exposure
    LevelStats ir_dark;                          ///< toggle mode only: dark read of the IR exposure
    LevelStats ir_white;                         ///< toggle mode only: white read of the IR exposure
    LevelStats ir_verification;                  ///< toggle mode only: verification of the IR exposure

    /** @return true for a toggle (IR) mode calibration. */
    [[nodiscard]] auto infrared() const noexcept -> bool { return !ir_shading.empty(); }
};

/** @brief Width of the shading reads at 600 dpi (positive); other modes use the scan's width. */
inline constexpr std::size_t kShadingWidth = 864;
inline constexpr std::size_t kShadingLines = 128; ///< lines of each shading read

/**
 * @brief Runs the calibration for a mode.
 *
 * Needs power_on() first; the motor must be idle. The lamp is switched off on
 * every way out.
 * @param protocol The scanner.
 * @param setup calibration_setup_registers() of model_file_mode() of @p mode.
 * @param constants calibration_constants() of the same mode.
 * @param mode Resolution, film and IR setting (ScanRequest::lines is not used).
 * @param timing Its sleep is used for the lamp delays and status polling.
 * @return The calibration.
 * @throws std::invalid_argument for an unsupported mode or constants of the other
 *         exposure mode (before any device access).
 * @throws ProtocolError on device errors or timeouts.
 * @throws std::runtime_error if the measured data is unusable (e.g. no light reaches the sensor).
 */
auto calibrate(genesys::Protocol& protocol, const std::vector<genesys::RegisterWrite>& setup,
               const CalibrationConstants& constants, const genesys::ScanRequest& mode, const MotionTiming& timing)
    -> CalibrationResult;

} // namespace scan135::device

#endif // SCAN135_DEVICE_CALIBRATION_HPP
