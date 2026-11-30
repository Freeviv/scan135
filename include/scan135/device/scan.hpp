#ifndef SCAN135_DEVICE_SCAN_HPP
#define SCAN135_DEVICE_SCAN_HPP

#include "scan135/config/device_config.hpp"
#include "scan135/device/calibration.hpp"
#include "scan135/genesys/protocol.hpp"
#include "scan135/genesys/scan_plan.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

/// A complete scan as the Windows driver does it: calibration, then without
/// switching the lamp off the scan itself (recording01/full_size_no_ir).
///
/// Supported for now: 600 dpi colour positive film, without IR or with IR
/// (toggle mode: the stream alternates between an IR and a visible exposure).
/// These are the modes whose calibration register blocks were recorded; other
/// modes need their own blocks (see NOTES.md, "Calibration").
///
/// The scan moves the holder through the scanner by the planned number of
/// lines (6 motor steps per line at 600 dpi); the holder passes out at the back
/// and the scanner drives it home again by itself (AGOHOME). A holder must have
/// been fed in (load/feed_holder()) and stays inside afterwards; eject_holder()
/// pushes it out at the front.
namespace scan135::device {

/// Receives each colour-aligned output line: pixel-interleaved 16-bit samples,
/// R,G,B without IR and R,G,B,IR with IR (scan_channels()),
/// geometry.transfer_pixels pixels (mirrored if ScanOptions say so, not scaled).
using LineSink = std::function<void(const std::vector<std::uint16_t>& line)>;

/// Receives every raw block as read from the scanner (optional, for debugging).
using RawSink = std::function<void(const usb::Bytes& block)>;

/// How the image is delivered, from the model file.
struct ScanOptions {
    bool horizontal_mirror{false}; ///< reverse the pixel order of every line
};

/// Options of a resolved mode: HorizontalMirror (absent or 0 = off).
/// Throws ConfigError if the value is malformed.
[[nodiscard]] ScanOptions scan_options(const config::Settings& mode);

struct ScanReport {
    CalibrationResult calibration;
    std::size_t raw_lines{};     ///< lines read from the scanner
    std::size_t output_lines{};  ///< aligned lines delivered to the sink
    std::uint8_t status_after{}; ///< 0x101 after the end-of-scan command
    std::uint8_t status_home{};  ///< 0x101 once the holder is home again (0xF8)
};

/// Lines per bulk transfer, as the Windows driver reads them at 600 dpi
/// (with IR an even number, so a block holds whole exposure pairs).
inline constexpr std::size_t kLinesPerBlock = 101;
inline constexpr std::size_t kLinesPerBlockIr = 100;

/// Samples per pixel of the lines a plan delivers: 3 (R,G,B) or 4 (R,G,B,IR).
[[nodiscard]] std::size_t scan_channels(const genesys::ScanPlan& plan) noexcept;

/// Static scan registers recorded for 600 dpi colour without IR: everything
/// the Windows driver writes for the scan that ScanPlan::registers() does not
/// compute (motor enable 0x02 = 0x30, sensor mode 0x04/0x05, motor and
/// shading control 0x7D..0x81, 0x8A..0x92, 0xAC..0xAF, ...).
[[nodiscard]] std::vector<genesys::RegisterWrite> scan_static_registers();

/// Calibrates and scans. Needs power_on() and a fed-in holder; the motor must
/// be idle. `setup` and `constants` must come from the mode that matches the
/// plan: PositiveToggle/Color/600 for IR (constants.ir_pixel_gain set),
/// Positive/Color/600 without. Lines go to `sink` as they arrive (`raw` gets the unprocessed
/// blocks if set). At the end the lamp is switched off and the GPIO state of
/// before the call restored, also when an exception leaves the function.
/// After a successful scan it waits until the holder is home again
/// (wait_for_holder_home()), so the motor is idle when it returns.
///
/// Throws std::invalid_argument for an unsupported plan or constants of the
/// other mode, ProtocolError on
/// device errors and timeouts, and std::runtime_error if the calibration finds
/// no light.
ScanReport scan(genesys::Protocol& protocol, const std::vector<genesys::RegisterWrite>& setup,
                const CalibrationConstants& constants, const genesys::ScanPlan& plan, const ScanOptions& options,
                const MotionTiming& timing, const LineSink& sink, const RawSink& raw = {});

} // namespace scan135::device

#endif // SCAN135_DEVICE_SCAN_HPP
