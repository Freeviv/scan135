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

/// A complete scan as the Windows driver does it: calibration, then without
/// switching the lamp off the scan itself (recording01/full_size_no_ir).
///
/// Supported: colour at 600, 1200, 1800, 2400, 3600 and 7200 dpi, positive and
/// negative film, without IR or with IR (toggle mode: the stream alternates
/// between an IR and a visible exposure; 3600 dpi without IR uses an assumed
/// register 0x2B, see plan_scan()). At 7200 dpi the line interleaves two
/// staggered CCD rows, realigned with ChannelDelays::odd_pixels. Negative film
/// is delivered as scanned (not inverted).
///
/// The scan moves the holder through the scanner by the planned number of
/// lines (6 motor steps per line at 600 dpi); the holder passes out at the back
/// and the scanner drives it home again by itself (AGOHOME). A holder must have
/// been fed in (load/feed_holder()) and stays inside afterwards; eject_holder()
/// pushes it out at the front.
namespace scan135::device {


/// Receives every raw block as read from the scanner (optional, for debugging).
using RawSink = std::function<void(const usb::Bytes& block)>;

/// How the image is delivered, from the model file.
struct ScanOptions {
    bool horizontal_mirror{false}; ///< reverse the pixel order of every line
};

/// Options of a resolved mode: HorizontalMirror (absent or 0 = off).
/// Throws ConfigError if the value is malformed.
[[nodiscard]] auto scan_options(const config::Settings& mode) -> ScanOptions;

struct ScanReport {
    CalibrationResult calibration;
    std::size_t raw_lines{};     ///< lines read from the scanner
    std::size_t output_lines{};  ///< aligned lines delivered to the sink
    std::uint8_t status_after{}; ///< 0x101 after the end-of-scan command
    std::uint8_t status_home{};  ///< 0x101 once the holder is home again (0xF8)
};

/// Lines per bulk transfer, as the Windows driver reads them: as many as fit
/// into 512 KiB, with IR an even number (whole exposure pairs). E.g. 101 at
/// 600 dpi, 99 for negative film, 50 at 1200 dpi, 16 at 2400 dpi.
[[nodiscard]] auto lines_per_block(const genesys::ScanPlan& plan) noexcept -> std::size_t;

/// The model file section of a scan mode, for config::DeviceConfig::resolve(),
/// e.g. "NegativeToggle/Color/1200" for negative film at 1800 dpi with IR.
/// Throws std::invalid_argument for an unsupported resolution.
[[nodiscard]] auto model_file_mode(const genesys::ScanRequest& request) -> std::string;

/// Samples per pixel of the lines a plan delivers: 3 (R,G,B) or 4 (R,G,B,IR).
[[nodiscard]] auto scan_channels(const genesys::ScanPlan& plan) noexcept -> std::size_t;

/// Static scan registers recorded for 600 dpi colour without IR: everything
/// the Windows driver writes for the scan that ScanPlan::registers() does not
/// compute (motor enable 0x02 = 0x30, sensor mode 0x04/0x05, motor and
/// shading control 0x7D..0x81, 0x8A..0x92, 0xAC..0xAF, ...).
[[nodiscard]] auto scan_static_registers() -> std::vector<genesys::RegisterWrite>;

/// Calibrates and scans. Needs power_on() and a fed-in holder; the motor must
/// be idle. `setup` and `constants` must come from model_file_mode() of the
/// plan's request (with IR a toggle mode: constants.ir_pixel_gain set). Lines
/// go to `sink` as they arrive (`raw` gets the unprocessed blocks if set). At
/// the end the lamp is switched off and the GPIO state of before the call
/// restored, also when an exception leaves the function. After a successful
/// scan it waits until the holder is home again (wait_for_holder_home()), so
/// the motor is idle when it returns.
///
/// Throws std::invalid_argument for an unsupported plan or constants of the
/// other mode, ProtocolError on
/// device errors and timeouts, and std::runtime_error if the calibration finds
/// no light.
auto scan(genesys::Protocol& protocol, const std::vector<genesys::RegisterWrite>& setup,
          const CalibrationConstants& constants, const genesys::ScanPlan& plan, const ScanOptions& options,
          const MotionTiming& timing, const LineSink& sink, const RawSink& raw = {}) -> ScanReport;

/// The same scan with an earlier calibration instead of a new one: the lamp is
/// switched on and given about two seconds, then the stored AFE settings and
/// shading tables are written (no calibration reads, ~5 s faster). The Windows
/// driver always calibrates; reuse it for scans shortly after one another.
///
/// Throws std::invalid_argument, before any device access, unless `calibration`
/// comes from calibrate() or scan() in the plan's resolution, film and IR mode;
/// otherwise as scan() above. ScanReport::calibration is `calibration`.
auto scan(genesys::Protocol& protocol, const std::vector<genesys::RegisterWrite>& setup,
          const CalibrationConstants& constants, const CalibrationResult& calibration, const genesys::ScanPlan& plan,
          const ScanOptions& options, const MotionTiming& timing, const LineSink& sink, const RawSink& raw = {})
    -> ScanReport;

} // namespace scan135::device

#endif // SCAN135_DEVICE_SCAN_HPP
