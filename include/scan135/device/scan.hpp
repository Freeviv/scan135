#ifndef SCAN135_DEVICE_SCAN_HPP
#define SCAN135_DEVICE_SCAN_HPP

#include "scan135/config/device_config.hpp"
#include "scan135/device/calibration.hpp"
#include "scan135/device/line_sink.hpp"
#include "scan135/genesys/protocol.hpp"
#include "scan135/genesys/scan_plan.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

/**
 * @file
 * @brief A complete scan as the Windows driver does it.
 *
 * Calibration, then without switching the lamp off the scan itself
 * (recording01/full_size_no_ir). Supported: colour at 600, 1200, 1800, 2400,
 * 3600 and 7200 dpi, positive and negative film, without IR or with IR (toggle
 * mode: the stream alternates between an IR and a visible exposure; 3600 dpi
 * without IR uses an assumed register 0x2B, see plan_scan()). At 7200 dpi the
 * line interleaves two staggered CCD rows, realigned with
 * ChannelDelays::odd_pixels. Negative film is delivered as scanned (not
 * inverted).
 *
 * The scan moves the holder through the scanner by the planned number of lines
 * (6 motor steps per line at 600 dpi); the holder passes out at the back and the
 * scanner drives it home again by itself (AGOHOME). A holder must have been fed
 * in (feed_holder()) and stays inside afterwards; eject_holder() pushes it out
 * at the front.
 */

namespace scan135::device {

/** @brief Receives every raw block as read from the scanner (optional, for debugging). */
using RawSink = std::function<void(const usb::Bytes& block)>;

/** @brief How the image is delivered, from the model file. */
struct ScanOptions {
    bool horizontal_mirror{false}; ///< reverse the pixel order of every line
};

/**
 * @brief Delivery options of a resolved mode.
 * @param mode Resolved model file settings; HorizontalMirror absent or 0 = off.
 * @return The options.
 * @throws ConfigError if the value is malformed.
 */
[[nodiscard]] auto scan_options(const config::Settings& mode) -> ScanOptions;

/** @brief Result of a scan. */
struct ScanReport {
    CalibrationResult calibration; ///< the calibration used (new, or the one passed in)
    std::size_t raw_lines{};     ///< lines read from the scanner
    std::size_t output_lines{};  ///< aligned lines delivered to the sink
    std::uint8_t status_after{}; ///< 0x101 after the end-of-scan command
    std::uint8_t status_home{};  ///< 0x101 once the holder is home again (0xF8)
};

/**
 * @brief Lines per bulk transfer, as the Windows driver reads them.
 *
 * As many as fit into 512 KiB, with IR an even number (whole exposure pairs).
 * E.g. 101 at 600 dpi, 99 for negative film, 50 at 1200 dpi, 16 at 2400 dpi.
 * @param plan The scan.
 * @return Lines per block.
 */
[[nodiscard]] auto lines_per_block(const genesys::ScanPlan& plan) noexcept -> std::size_t;

/**
 * @brief The model file section of a scan mode, for config::DeviceConfig::resolve().
 * @param request The mode (lines are not used).
 * @return E.g. "NegativeToggle/Color/1200" for negative film at 1800 dpi with IR.
 * @throws std::invalid_argument for an unsupported resolution.
 */
[[nodiscard]] auto model_file_mode(const genesys::ScanRequest& request) -> std::string;

/**
 * @param plan The scan.
 * @return Samples per pixel of the delivered lines: 3 (R,G,B) or 4 (R,G,B,IR).
 */
[[nodiscard]] auto scan_channels(const genesys::ScanPlan& plan) noexcept -> std::size_t;

/**
 * @brief Static scan registers recorded for 600 dpi colour without IR.
 *
 * Everything the Windows driver writes for the scan that ScanPlan::registers()
 * does not compute (motor enable 0x02 = 0x30, sensor mode 0x04/0x05, motor and
 * shading control 0x7D..0x81, 0x8A..0x92, 0xAC..0xAF, ...).
 * @return The writes, in recorded order.
 */
[[nodiscard]] auto scan_static_registers() -> std::vector<genesys::RegisterWrite>;

/**
 * @brief Calibrates and scans.
 *
 * Needs power_on() and a fed-in holder; the motor must be idle. Lines go to
 * @p sink as they arrive. At the end the lamp is switched off and the GPIO
 * state of before the call restored, also when an exception leaves the
 * function. After a successful scan it waits until the holder is home again
 * (wait_for_holder_home()), so the motor is idle when it returns.
 * @param protocol The scanner.
 * @param setup calibration_setup_registers() of model_file_mode() of the plan's request.
 * @param constants calibration_constants() of the same mode (with IR a toggle
 *        mode: constants.ir_pixel_gain set).
 * @param plan plan_scan() of the request.
 * @param options scan_options() of the same mode.
 * @param timing Waits and timeouts.
 * @param sink Receives every output line.
 * @param raw Receives the unprocessed blocks (optional).
 * @return Calibration, line counts and status values.
 * @throws std::invalid_argument for an unsupported plan or constants of the other mode.
 * @throws ProtocolError on device errors and timeouts.
 * @throws std::runtime_error if the calibration finds no light.
 */
auto scan(genesys::Protocol& protocol, const std::vector<genesys::RegisterWrite>& setup,
          const CalibrationConstants& constants, const genesys::ScanPlan& plan, const ScanOptions& options,
          const MotionTiming& timing, const LineSink& sink, const RawSink& raw = {}) -> ScanReport;

/**
 * @brief The same scan with an earlier calibration instead of a new one.
 *
 * The lamp is switched on and given about two seconds, then the stored AFE
 * settings and shading tables are written (no calibration reads, ~5 s faster).
 * The Windows driver always calibrates; reuse a calibration for scans shortly
 * after one another.
 * @param protocol The scanner.
 * @param setup As for scan() above.
 * @param constants As for scan() above.
 * @param calibration From calibrate() or a previous scan, in the plan's
 *        resolution, film and IR mode.
 * @param plan plan_scan() of the request.
 * @param options As for scan() above.
 * @param timing Waits and timeouts.
 * @param sink Receives every output line.
 * @param raw Receives the unprocessed blocks (optional).
 * @return As scan() above; ScanReport::calibration is @p calibration.
 * @throws std::invalid_argument, before any device access, if @p calibration is of another mode.
 * @throws ProtocolError on device errors and timeouts.
 */
auto scan(genesys::Protocol& protocol, const std::vector<genesys::RegisterWrite>& setup,
          const CalibrationConstants& constants, const CalibrationResult& calibration, const genesys::ScanPlan& plan,
          const ScanOptions& options, const MotionTiming& timing, const LineSink& sink, const RawSink& raw = {})
    -> ScanReport;

} // namespace scan135::device

#endif // SCAN135_DEVICE_SCAN_HPP
