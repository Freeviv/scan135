#include "scan135/device/scan.hpp"

#include "calibration_internal.hpp"
#include "scan135/device/holder.hpp"
#include "scan135/device/power_on.hpp"
#include "scan135/error.hpp"
#include "scan135/image/line_aligner.hpp"
#include "scan135/image/mirror.hpp"
#include "scan135/image/resample.hpp"
#include "scan135/image/toggle_assembler.hpp"

#include <algorithm>
#include <functional>
#include <stdexcept>
#include <variant>

namespace scan135::device {

namespace {

using genesys::RegisterWrite;

constexpr std::size_t kBlockBytes = std::size_t{512} * 1024;
constexpr std::uint16_t kRegScanControl = 0x01;
constexpr std::uint8_t kScanWithShading = 0x23; // SCAN | shading
constexpr std::uint16_t kRegLamp = 0x03;
constexpr std::uint8_t kLampOn = 0x30;
constexpr std::uint16_t kRegStart = 0x0F;
constexpr std::uint8_t kStartValue = 0x01;
constexpr std::uint8_t kStatusBufferEmptyBit = 0x40;

constexpr unsigned kScanTables = 3;     // slope tables 0..2: the scan move
constexpr unsigned kFastTableFirst = 3; // tables 3 and 4: fast moves around the scan
constexpr unsigned kFastTableSecond = 4;

void check_plan(const genesys::ScanPlan& plan, const CalibrationConstants& constants)
{
    if (plan.stream_lines == 0 || plan.exposures != (plan.request.infrared ? 2U : 1U)) {
        throw std::invalid_argument("scan: the plan has no lines");
    }
    if (constants.ir_pixel_gain.has_value() != plan.request.infrared) {
        throw std::invalid_argument(plan.request.infrared
                                        ? "scan: IR needs the calibration constants of the toggle mode"
                                        : "scan: toggle mode calibration constants for a scan without IR");
    }
}

/**
 * @brief Turns raw stream lines into output lines: LineAligner without IR,
 * ToggleAssembler with IR.
 */
class LineAssembler {
public:
    explicit LineAssembler(const genesys::ScanPlan& plan) : impl_(make(plan)) {}

    [[nodiscard]] auto push(image::Line raw) -> std::optional<image::Line>
    {
        return std::visit([&raw](auto& impl) { return impl.push(std::move(raw)); }, impl_);
    }

private:
    using Impl = std::variant<image::LineAligner, image::ToggleAssembler>;

    static auto make(const genesys::ScanPlan& plan) -> Impl
    {
        const std::size_t pixels = plan.geometry.transfer_pixels;
        if (plan.request.infrared) {
            return Impl(std::in_place_type<image::ToggleAssembler>, pixels, plan.delays);
        }
        return Impl(std::in_place_type<image::LineAligner>, pixels, plan.delays);
    }

    Impl impl_;
};

void upload_slope_tables(genesys::Protocol& protocol, const genesys::ScanPlan& plan)
{
    const usb::Bytes fast = genesys::slope_table_bytes(genesys::fast_move_slope_table());
    protocol.ahb_write(genesys::slope_table_address(kFastTableFirst), fast);
    protocol.ahb_write(genesys::slope_table_address(kFastTableSecond), fast);
    const usb::Bytes scan = genesys::slope_table_bytes(plan.slope);
    for (unsigned table = 0; table < kScanTables; ++table) {
        protocol.ahb_write(genesys::slope_table_address(table), scan);
    }
}

auto read_image(genesys::Protocol& protocol, const genesys::ScanPlan& plan, const ScanOptions& options,
                const MotionTiming& timing, const LineSink& sink, const RawSink& raw)
    -> std::pair<std::size_t, std::size_t>
{
    const std::size_t pixels = plan.geometry.transfer_pixels;
    const std::size_t line_bytes = plan.geometry.transfer_line_bytes();
    const std::size_t per_block = lines_per_block(plan);
    const std::size_t channels = scan_channels(plan);
    const std::size_t output_pixels = plan.geometry.output_pixels;
    LineAssembler assembler(plan);
    detail::wait_for(protocol, kRegStatus, kStatusBufferEmptyBit, false, timing, "the first image data");

    std::size_t raw_lines = 0;
    std::size_t output_lines = 0;
    while (raw_lines < plan.stream_lines) {
        const std::size_t lines = std::min(per_block, plan.stream_lines - raw_lines);
        const auto kind = raw_lines == 0 ? genesys::BulkKind::ScanStart : genesys::BulkKind::Read;
        const usb::Bytes block = protocol.bulk_read(lines * line_bytes, kind);
        if (raw) {
            raw(block);
        }
        const std::vector<std::uint16_t> samples = calib::decode_samples(block);
        const std::size_t per_line = pixels * calib::kChannels;
        for (std::size_t line = 0; line < lines; ++line) {
            const auto first = samples.begin() + static_cast<std::ptrdiff_t>(line * per_line);
            auto aligned = assembler.push(image::Line(first, first + static_cast<std::ptrdiff_t>(per_line)));
            if (aligned) {
                if (output_pixels != pixels) { // 2400 dpi arrives 3600 dpi wide
                    aligned = image::downscale_line(*aligned, pixels, output_pixels, channels);
                }
                if (options.horizontal_mirror) {
                    image::mirror_line(*aligned, channels);
                }
                sink(*aligned);
                ++output_lines;
            }
        }
        raw_lines += lines;
    }
    return {raw_lines, output_lines};
}

} // namespace

auto scan_channels(const genesys::ScanPlan& plan) noexcept -> std::size_t
{
    return plan.request.infrared ? image::kChannelsWithIr : image::kChannels;
}

auto lines_per_block(const genesys::ScanPlan& plan) noexcept -> std::size_t
{
    const std::size_t lines = std::max<std::size_t>(1, kBlockBytes / plan.geometry.transfer_line_bytes());
    if (plan.request.infrared) {
        return std::max<std::size_t>(2, lines - (lines % 2));
    }
    return lines;
}

auto model_file_mode(const genesys::ScanRequest& request) -> std::string
{
    std::string path = request.film == genesys::FilmMode::Negative ? "Negative" : "Positive";
    if (request.infrared) {
        path += "Toggle";
    }
    path += "/Color/";
    // The model file has sections for 300, 600, 1200, 3600 and 7200 dpi; the
    // Windows driver uses 1200 for 1800 and 3600 for 2400 dpi (the captured
    // setups match those sections).
    switch (request.dpi) {
    case 600:
        return path + "600";
    case 1200:
    case 1800:
        return path + "1200";
    case 2400:
    case 3600:
        return path + "3600";
    case 7200:
        return path + "7200";
    default:
        throw std::invalid_argument("model_file_mode: unsupported resolution " + std::to_string(request.dpi));
    }
}

auto scan_static_registers() -> std::vector<RegisterWrite>
{
    return {{0x01, 0x22}, {0x04, 0x42}, {0x05, 0x40}, {0xA6, 0x00}, {0xA7, 0x00}, {0xA8, 0x00}, {0xA9, 0x00},
            {0x7D, 0x00}, {0x7E, 0x36}, {0x7F, 0xB0}, {0x80, 0x00}, {0x81, 0x23}, {0x1C, 0x00}, {0x02, 0x30},
            {0x8A, 0x00}, {0x8B, 0x00}, {0x8C, 0x00}, {0x8D, 0x00}, {0x8E, 0x00}, {0x8F, 0x00}, {0x90, 0x00},
            {0x91, 0x2A}, {0x92, 0xF8}, {0xAE, 0x00}, {0xAF, 0xFF}, {0xAC, 0x00}, {0xAD, 0x01}, {0x0D, 0x07}};
}

auto scan_options(const config::Settings& mode) -> ScanOptions
{
    ScanOptions options;
    const auto mirror = config::get_int_list(mode, "horizontalmirror");
    if (mirror) {
        if (mirror->size() != 1 || ((*mirror)[0] != 0 && (*mirror)[0] != 1)) {
            throw ConfigError("HorizontalMirror must be 0 or 1");
        }
        options.horizontal_mirror = (*mirror)[0] == 1;
    }
    return options;
}

namespace {

/**
 * @brief The scan after the argument checks; `calibrate` brings the scanner into the
 * calibrated state (measuring, or from a stored calibration) and returns it.
 */
auto run_scan(genesys::Protocol& protocol, const genesys::ScanPlan& plan, const ScanOptions& options,
              const MotionTiming& timing, const LineSink& sink, const RawSink& raw,
              const std::function<CalibrationResult()>& calibrate) -> ScanReport
{
    if (!sink) {
        throw std::invalid_argument("scan: no line sink");
    }
    if (!holder_present(protocol)) {
        throw ProtocolError("scan: no film holder inside (load one first)");
    }
    const std::uint8_t status = protocol.read_register(kRegStatus);
    if ((status & kStatusPowerBit) == 0) {
        throw ProtocolError("scanner is not initialised (run the power-on sequence first)");
    }
    if ((status & kStatusMotorEnabled) != 0) {
        throw ProtocolError("motor is running");
    }

    const detail::GpioSnapshot gpio = detail::save_gpio_state(protocol);
    ScanReport report;
    try {
        report.calibration = calibrate();

        protocol.write_registers(plan.registers());
        upload_slope_tables(protocol, plan);
        protocol.write_register(kRegLamp, kLampOn);
        protocol.write_registers(scan_static_registers());
        protocol.write_register(kRegScanControl, kScanWithShading);
        protocol.write_register(kRegStart, kStartValue);

        const auto [raw_lines, output_lines] = read_image(protocol, plan, options, timing, sink, raw);
        report.raw_lines = raw_lines;
        report.output_lines = output_lines;
        protocol.end_scan();
        report.status_after = protocol.read_register(kRegStatus);
        detail::finish_session(protocol, gpio, detail::SessionEnd::HolderReturning);
    }
    catch (...) {
        try {
            protocol.end_scan();
        }
        catch (...) { // NOLINT(bugprone-empty-catch): report the original error
        }
        try {
            detail::finish_session(protocol, gpio);
        }
        catch (...) { // NOLINT(bugprone-empty-catch): report the original error
        }
        throw;
    }
    // Lamp off while the holder is still travelling back (AGOHOME); clocks and
    // GPIOs only once it is home. Restoring the GPIO state of a holder that was
    // inside at init() (0x33 = 8E, 0x32 bit 1 set) during the return stopped it
    // early (2026-12-03); the clocks stay at the scan value as in the Windows driver.
    try {
        report.status_home = wait_for_holder_home(protocol, timing).status;
    }
    catch (...) {
        try {
            detail::finish_return(protocol, gpio);
        }
        catch (...) { // NOLINT(bugprone-empty-catch): report the original error
        }
        throw;
    }
    detail::finish_return(protocol, gpio);
    return report;
}

} // namespace

auto scan(genesys::Protocol& protocol, const std::vector<RegisterWrite>& setup, const CalibrationConstants& constants,
          const genesys::ScanPlan& plan, const ScanOptions& options, const MotionTiming& timing, const LineSink& sink,
          const RawSink& raw) -> ScanReport
{
    check_plan(plan, constants);
    return run_scan(protocol, plan, options, timing, sink, raw, [&] {
        return detail::run_calibration(protocol, setup, constants, plan.request, timing);
    });
}

auto scan(genesys::Protocol& protocol, const std::vector<RegisterWrite>& setup, const CalibrationConstants& constants,
          const CalibrationResult& calibration, const genesys::ScanPlan& plan, const ScanOptions& options,
          const MotionTiming& timing, const LineSink& sink, const RawSink& raw) -> ScanReport
{
    check_plan(plan, constants);
    detail::check_calibration(constants, calibration, plan.request); // before any device access
    return run_scan(protocol, plan, options, timing, sink, raw, [&] {
        detail::apply_calibration(protocol, setup, constants, calibration, timing);
        return calibration;
    });
}

} // namespace scan135::device
