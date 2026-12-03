// scan135ctl - diagnostics tool of the scan135 library (Plustek OpticFilm 135i).
//
//   scan135ctl probe                       open the device and print its endpoints
//   scan135ctl read-reg <addr>             read one ASIC register (hex address)
//   scan135ctl dump-config <ini> <mode>    print registers resolved from a model file
//   scan135ctl init <ini> [--older-driver-sequence]
//                                          run the power-on initialisation (register writes;
//                                          no motor or flash access); the option leaves out the
//                                          registers only the newer Windows driver writes
//   scan135ctl load [seconds]              wait for a holder being pushed in, then feed it (motor)
//   scan135ctl feed                        feed now (motor); only grips a holder that is being
//                                          pushed in, so normally use load
//   scan135ctl watch [seconds]             print events and holder sensor changes (read-only)
//   scan135ctl calibrate <ini> [mode options]
//                                          calibrate for a colour scan mode (lamp on, no motor)
//   scan135ctl scan <ini> <out> [lines] [mode options]
//                                          calibrate and scan (moves the holder); writes a 16-bit
//                                          image; lines default to the whole holder (10 inches).
//                                          <out>.tif/.tiff: deflate-
//                                          compressed TIFF (RGB, or RGBI with --ir); otherwise PPM
//                                          (with --ir plus the IR channel as <out>.ir.pgm)
//   mode options: --dpi 600|1200|1800|2400|3600|7200 (default 600), --negative, --ir (IR toggle
//                 mode: two exposures)
//   scan135ctl to-tiff <in.ppm> <out.tif> [--dpi N]
//                                          convert a 16-bit PPM scan (plus <in>.ir.pgm if present,
//                                          giving RGBI) to TIFF; works without the scanner
//   scan135ctl dust <in.tif> <out.tif> [--force] [--radius N] [--threshold 0.92]
//                                          remove dust and scratches from an RGBI scan using its IR
//                                          channel; writes RGB. Refuses (and writes nothing) if the
//                                          IR channel follows the image (silver black-and-white film)
//                                          unless --force; works without the scanner
//   scan135ctl split <in.tif> <prefix> [--list] [--all] [--inset MM]
//                                          find the frames of a whole-holder scan and write each to
//                                          <prefix>_<n>.tif (n = window, from the top), all channels;
//                                          empty windows are skipped unless --all, --list only
//                                          prints them; works without the scanner
//   scan135ctl eject                       push the film holder out (moves the motor)
//   scan135ctl version                     print the library version
//
// init, load, feed, eject, calibrate and scan change the device state; everything else only reads.

#include "scan135/config/device_config.hpp"
#include "scan135/device/calibration.hpp"
#include "scan135/device/events.hpp"
#include "scan135/device/scan.hpp"
#include "scan135/device/holder.hpp"
#include "scan135/device/power_on.hpp"
#include "scan135/device_ids.hpp"
#include "scan135/error.hpp"
#include "scan135/genesys/protocol.hpp"
#include "scan135/genesys/scan_geometry.hpp"
#include "scan135/image/dust.hpp"
#include "scan135/image/frames.hpp"
#include "scan135/image/tiff_reader.hpp"
#include "scan135/image/tiff_writer.hpp"
#include "scan135/usb/libusb_transport.hpp"
#include "scan135/util/text.hpp"
#include "scan135/version.hpp"

#include <cctype>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <iomanip>
#include <sstream>
#include <algorithm>
#include <array>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

namespace {

constexpr int kExitOk = 0;
constexpr int kExitError = 1;
constexpr int kExitUsage = 2;

void print_usage()
{
    std::cerr << "usage:\n"
                 "  scan135ctl probe\n"
                 "  scan135ctl read-reg <hex-address>\n"
                 "  scan135ctl dump-config <model.ini> <mode, e.g. Positive/Color/1200>\n"
                 "  scan135ctl init <model.ini> [--older-driver-sequence]\n"
                 "  scan135ctl load [seconds, default 60]\n"
                 "  scan135ctl feed\n"
                 "  scan135ctl watch [seconds, default 60]\n"
                 "  scan135ctl calibrate <model.ini> [--dpi N] [--negative] [--ir]\n"
                 "  scan135ctl scan <model.ini> <out.tif|out.ppm> [lines, default 10 inches] [--dpi N] [--negative]"
                 " [--ir]\n"
                 "  scan135ctl to-tiff <in.ppm> <out.tif> [--dpi N]\n"
                 "  scan135ctl dust <in.tif> <out.tif> [--force] [--radius N] [--threshold 0.92]\n"
                 "  scan135ctl split <in.tif> <prefix> [--list] [--all] [--inset 0.2]\n"
                 "  scan135ctl eject\n"
                 "  scan135ctl version\n";
}

auto hex(unsigned value, std::size_t width) -> std::string
{
    return "0x" + scan135::util::to_hex(value, width);
}

auto parse_register_address(std::string_view text) -> std::uint16_t
{
    if (text.size() > 2 && text[0] == '0' && (text[1] == 'x' || text[1] == 'X')) {
        text.remove_prefix(2);
    }
    const auto value = scan135::util::parse_unsigned(text, 16, scan135::genesys::kMaxRegisterAddress);
    if (!value) {
        throw std::invalid_argument("invalid register address: " + std::string(text));
    }
    return static_cast<std::uint16_t>(*value);
}

auto cmd_probe() -> int
{
    const auto transport =
        scan135::usb::LibusbTransport::open(scan135::kPlustekVendorId, scan135::kOpticFilm135iProductId);
    const auto& eps = transport->endpoints();
    std::cout << "OpticFilm 135i found\n"
              << "  bulk in:       " << hex(eps.bulk_in, 2) << '\n'
              << "  bulk out:      " << hex(eps.bulk_out, 2) << '\n'
              << "  interrupt in:  " << (eps.interrupt_in ? hex(*eps.interrupt_in, 2) : std::string("none")) << '\n';
    return kExitOk;
}

auto cmd_read_register(std::string_view address_text) -> int
{
    const std::uint16_t address = parse_register_address(address_text);
    const auto transport =
        scan135::usb::LibusbTransport::open(scan135::kPlustekVendorId, scan135::kOpticFilm135iProductId);
    scan135::genesys::Protocol protocol(*transport);
    std::cout << hex(address, 3) << " = " << hex(protocol.read_register(address), 2) << '\n';
    return kExitOk;
}

auto cmd_dump_config(const std::string& ini_path, std::string_view mode) -> int
{
    using namespace scan135::config;
    const DeviceConfig config(RegistryIni::load(ini_path), scan135::kPlustekVendorId,
                              scan135::kOpticFilm135iProductId);
    const Settings settings = config.resolve(mode);

    std::cout << "# device section: " << config.root_section() << "\n# mode: " << mode << "\n\n[asic]\n";
    for (const auto& write : asic_registers(settings).to_writes()) {
        std::cout << hex(write.address, 3) << " = " << hex(write.value, 2) << '\n';
    }
    std::cout << "\n[afe]\n";
    for (const auto& write : afe_writes(settings)) {
        std::cout << hex(write.address, 2) << " = " << hex(write.value, 2) << '\n';
    }
    std::cout << "\n[settings]\n";
    for (const auto& [key, value] : settings) {
        if (const auto* text = std::get_if<std::string>(&value)) {
            std::cout << key << " = \"" << *text << "\"\n";
        }
    }
    return kExitOk;
}

auto cmd_init(const std::string& ini_path, bool older_driver_sequence) -> int
{
    using namespace scan135::config;
    // Parse the model file before opening the device: a bad file never leads to USB traffic.
    const DeviceConfig config(RegistryIni::load(ini_path), scan135::kPlustekVendorId,
                              scan135::kOpticFilm135iProductId);
    scan135::device::PowerOnOptions options;
    options.newer_driver_registers = !older_driver_sequence;
    const auto plan = scan135::device::make_power_on_plan(config.resolve(""), options);

    const auto transport =
        scan135::usb::LibusbTransport::open(scan135::kPlustekVendorId, scan135::kOpticFilm135iProductId);
    scan135::genesys::Protocol protocol(*transport);
    const auto report = scan135::device::power_on(protocol, plan);

    const bool holder = (report.gpio_inputs & scan135::device::kGpioHolderAbsent) == 0;
    std::cout << "power-on done (" << plan.defaults.size() << " registers, " << plan.afe.size() << " AFE values, "
              << (older_driver_sequence ? "older" : "newer") << " driver sequence)\n"
              << "  status at attach: " << hex(report.status_at_attach, 2) << '\n'
              << "  status now:       " << hex(report.status, 2) << '\n'
              << "  gpio inputs 0x31: " << hex(report.gpio_inputs, 2) << (holder ? " (holder inserted)" : " (no holder)")
              << '\n';
    return kExitOk;
}

auto cmd_holder_move(bool feed) -> int
{
    const auto transport =
        scan135::usb::LibusbTransport::open(scan135::kPlustekVendorId, scan135::kOpticFilm135iProductId);
    scan135::genesys::Protocol protocol(*transport);
    const auto timing = scan135::device::default_motion_timing();
    const auto report = feed ? scan135::device::feed_holder(protocol, timing)
                             : scan135::device::eject_holder(protocol, timing);
    std::cout << (feed ? "holder fed in" : "holder ejected") << ", status " << hex(report.status, 2) << '\n';
    return kExitOk;
}

auto cmd_load(std::string_view seconds_text) -> int
{
    const auto seconds = scan135::util::parse_unsigned(seconds_text, 10, 3600);
    if (!seconds || *seconds == 0) {
        throw std::invalid_argument("invalid wait time in seconds: " + std::string(seconds_text));
    }
    const auto transport =
        scan135::usb::LibusbTransport::open(scan135::kPlustekVendorId, scan135::kOpticFilm135iProductId);
    scan135::genesys::Protocol protocol(*transport);
    if ((protocol.read_register(scan135::device::kRegStatus) & scan135::device::kStatusPowerBit) == 0) {
        throw std::runtime_error("scanner is not initialised; run 'scan135ctl init <model.ini>' first");
    }
    // A holder resting in the slot cannot be fed (the rollers only catch one that
    // is being pushed in), so it has to come out first.
    const auto slot_occupied = [&protocol] {
        return scan135::device::holder_present(protocol) || scan135::device::holder_at_entrance(protocol);
    };
    if (slot_occupied()) {
        std::cout << "a holder is in the slot: pull it out (waiting up to " << *seconds << " s)" << '\n' << std::flush;
        constexpr std::chrono::milliseconds kPoll{250};
        for (std::chrono::milliseconds waited{0}; slot_occupied(); waited += kPoll) {
            if (waited >= std::chrono::seconds{*seconds}) {
                std::cout << "slot still occupied, nothing done\n";
                return kExitError;
            }
            std::this_thread::sleep_for(kPoll);
        }
        std::cout << "slot is free" << '\n' << std::flush;
    }
    scan135::device::drain_events(*transport);

    std::cout << "waiting up to " << *seconds << " s: push the film holder into the slot until the scanner takes it"
              << '\n' << std::flush;
    // An insertion event while the entrance sensor is clear is stale (queued
    // before); keep waiting for a real one.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds{*seconds};
    bool inserted = false;
    while (!inserted) {
        const auto left =
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
        if (left.count() <= 0 ||
            !scan135::device::wait_for_holder_insertion(*transport, left, [](const scan135::device::DeviceEvent& event) {
                std::cout << "  ignored: " << scan135::device::to_string(event.kind) << " (" << hex(event.code, 2)
                          << ")" << '\n' << std::flush;
            })) {
            std::cout << "no holder inserted, nothing done\n";
            return kExitError;
        }
        inserted = scan135::device::holder_at_entrance(protocol);
        if (!inserted) {
            std::cout << "  ignored: stale insertion event (entrance sensor clear)" << '\n' << std::flush;
        }
    }
    std::cout << "holder detected, feeding" << '\n' << std::flush;
    const auto report = scan135::device::feed_holder(protocol, scan135::device::default_motion_timing());
    std::cout << "holder fed in, status " << hex(report.status, 2) << '\n';
    return kExitOk;
}

auto cmd_watch(std::string_view seconds_text) -> int
{
    const auto seconds = scan135::util::parse_unsigned(seconds_text, 10, 3600);
    if (!seconds || *seconds == 0) {
        throw std::invalid_argument("invalid watch time in seconds: " + std::string(seconds_text));
    }
    const auto transport =
        scan135::usb::LibusbTransport::open(scan135::kPlustekVendorId, scan135::kOpticFilm135iProductId);
    scan135::genesys::Protocol protocol(*transport);
    const auto start = std::chrono::steady_clock::now();
    const auto stamp = [&start] {
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start);
        return std::to_string(ms.count()) + " ms";
    };
    constexpr std::chrono::milliseconds kPoll{20};
    int last_status = -1;
    int last_gpio = -1;
    std::cout << "watching for " << *seconds << " s (read-only)" << '\n' << std::flush;
    while (std::chrono::steady_clock::now() - start < std::chrono::seconds{*seconds}) {
        const auto data = transport->interrupt_in(1, kPoll);
        if (!data.empty()) {
            const auto event = scan135::device::decode_event(data.front());
            std::cout << stamp() << "  EVENT " << scan135::device::to_string(event.kind) << " (" << hex(event.code, 2)
                      << ")" << '\n' << std::flush;
        }
        const int status = protocol.read_register(scan135::device::kRegStatus);
        const int gpio = protocol.read_register(scan135::device::kRegGpioInputs);
        if (status != last_status || gpio != last_gpio || !data.empty()) {
            std::cout << stamp() << "  0x101=" << hex(static_cast<unsigned>(status), 2)
                      << " 0x31=" << hex(static_cast<unsigned>(gpio), 2) << '\n' << std::flush;
            last_status = status;
            last_gpio = gpio;
        }
    }
    return kExitOk;
}

auto triple(const scan135::device::calib::ChannelValues& v, int precision = 0) -> std::string
{
    std::ostringstream out;
    out << std::fixed << std::setprecision(precision) << v[0] << " / " << v[1] << " / " << v[2];
    return out.str();
}

template <typename T> auto triple(const std::array<T, 3>& v) -> std::string
{
    return std::to_string(+v[0]) + " / " + std::to_string(+v[1]) + " / " + std::to_string(+v[2]);
}

/** @brief Scan mode from the command line: resolution, film and IR (lines unset). */
auto describe(const scan135::genesys::ScanRequest& request) -> std::string
{
    return std::to_string(request.dpi) + " dpi " +
           (request.film == scan135::genesys::FilmMode::Negative ? "negative" : "positive") + " colour" +
           (request.infrared ? " with IR" : "");
}

/** @brief The power-on sequence again before a calibration or scan (device::reinitialise()). */
void reinitialise(scan135::genesys::Protocol& protocol, const scan135::config::DeviceConfig& config)
{
    static_cast<void>(scan135::device::reinitialise(protocol, scan135::device::make_power_on_plan(config.resolve(""))));
}

auto cmd_calibrate(const std::string& ini_path, const scan135::genesys::ScanRequest& request) -> int
{
    using namespace scan135::config;
    namespace dev = scan135::device;
    const DeviceConfig config(RegistryIni::load(ini_path), scan135::kPlustekVendorId,
                              scan135::kOpticFilm135iProductId);
    const Settings mode = config.resolve(dev::model_file_mode(request));
    const auto constants = dev::calibration_constants(mode);
    const auto setup = dev::calibration_setup_registers(mode);

    const auto transport =
        scan135::usb::LibusbTransport::open(scan135::kPlustekVendorId, scan135::kOpticFilm135iProductId);
    scan135::genesys::Protocol protocol(*transport);
    reinitialise(protocol, config);
    std::cout << "calibrating (" << describe(request) << ", lamp on for a few seconds)"
              << '\n'
              << std::flush;
    const auto r = dev::calibrate(protocol, setup, constants, request, dev::default_motion_timing());

    const auto percent = [](const dev::calib::ChannelValues& v) {
        return dev::calib::ChannelValues{v[0] * 100, v[1] * 100, v[2] * 100};
    };
    std::cout << "AFE (R / G / B)\n"
              << "  black offsets, gain 0:  " << triple(r.first_zero_offsets) << '\n'
              << "  white level at gain 0:  " << triple(r.gain_levels) << " (p95)\n"
              << "  gain codes:             " << triple(r.gain_codes) << '\n'
              << "  black offsets:          " << triple(r.zero_offsets) << "   (step " << triple(r.offset_slopes, 1)
              << ")\n"
              << "  dark / scan offsets:    " << triple(r.dark_offsets) << "  |  " << triple(r.scan_offsets) << '\n'
              << "shading (" << r.shading.size() / 3 << " pixels)\n";
    const auto print_shading = [&](const char* name, const dev::LevelStats& dark, const dev::LevelStats& white,
                                   const dev::LevelStats& check) {
        std::cout << "  " << name << '\n'
                  << "    dark read, lamp off:  " << triple(dark.mean) << "   (spread "
                  << triple(percent(dark.deviation), 1) << " %)\n"
                  << "    white read:           " << triple(white.mean) << "   (spread "
                  << triple(percent(white.deviation), 1) << " %)\n"
                  << "    check with shading:   " << triple(check.mean) << "   (spread "
                  << triple(percent(check.deviation), 1) << " %)\n";
    };
    print_shading("visible exposure", r.dark, r.white, r.verification);
    if (r.infrared()) {
        print_shading("IR exposure (table at 0x14000)", r.ir_dark, r.ir_white, r.ir_verification);
    }
    return kExitOk;
}

/** @brief Where the scan's lines go: PPM (+ PGM for IR) or TIFF, chosen by the file name. */
class ImageOutput {
public:
    ImageOutput() = default;
    ImageOutput(const ImageOutput&) = delete;
    auto operator=(const ImageOutput&) -> ImageOutput& = delete;
    ImageOutput(ImageOutput&&) = delete;
    auto operator=(ImageOutput&&) -> ImageOutput& = delete;
    virtual ~ImageOutput() = default;

    /** @brief Pixel-interleaved samples: R,G,B or R,G,B,IR. */
    virtual void write_line(const std::vector<std::uint16_t>& line) = 0;
    virtual void finish() = 0;
    /** @brief The files written, for the report. */
    [[nodiscard]] virtual auto files() const -> std::string = 0;
};

auto open_output(const std::string& path) -> std::ofstream
{
    std::ofstream file(path, std::ios::binary);
    if (!file) {
        throw std::runtime_error("cannot write " + path);
    }
    file.exceptions(std::ios::badbit | std::ios::failbit);
    return file;
}

/** @brief 16-bit PPM; with a 4th (IR) channel that one goes to <path>.ir.pgm. Samples are big-endian. */
class PnmOutput final : public ImageOutput {
public:
    PnmOutput(const std::string& path, std::size_t width, std::size_t lines, std::size_t channels)
        : path_(path), channels_(channels), image_(open_output(path))
    {
        image_ << "P6\n" << width << ' ' << lines << "\n65535\n";
        if (channels_ == 4) {
            ir_ = open_output(ir_path());
            ir_ << "P5\n" << width << ' ' << lines << "\n65535\n";
        }
    }

    void write_line(const std::vector<std::uint16_t>& line) override
    {
        row_.clear();
        ir_row_.clear();
        for (std::size_t i = 0; i < line.size(); ++i) {
            auto& out = i % channels_ == 3 ? ir_row_ : row_;
            out.push_back(static_cast<char>(line[i] >> 8U));
            out.push_back(static_cast<char>(line[i] & 0xFFU));
        }
        image_.write(row_.data(), static_cast<std::streamsize>(row_.size()));
        if (channels_ == 4) {
            ir_.write(ir_row_.data(), static_cast<std::streamsize>(ir_row_.size()));
        }
    }

    void finish() override
    {
        image_.flush();
        if (channels_ == 4) {
            ir_.flush();
        }
    }

    [[nodiscard]] auto files() const -> std::string override
    {
        return path_ + (channels_ == 4 ? ", IR to " + ir_path() : std::string{});
    }

private:
    [[nodiscard]] auto ir_path() const -> std::string { return path_ + ".ir.pgm"; }

    std::string path_;
    std::size_t channels_;
    std::ofstream image_;
    std::ofstream ir_;
    std::vector<char> row_;
    std::vector<char> ir_row_;
};

/** @brief 16-bit deflate TIFF, RGB or RGBI. Reports the time spent compressing and writing. */
class TiffOutput final : public ImageOutput {
public:
    TiffOutput(const std::string& path, const scan135::image::TiffFormat& format)
        : path_(path), file_(open_output(path)), writer_(file_, format)
    {
    }

    void write_line(const std::vector<std::uint16_t>& line) override
    {
        const auto begin = std::chrono::steady_clock::now();
        writer_.write_line(line);
        busy_ += std::chrono::steady_clock::now() - begin;
    }

    void finish() override
    {
        const auto begin = std::chrono::steady_clock::now();
        writer_.finish();
        busy_ += std::chrono::steady_clock::now() - begin;
        bytes_ = static_cast<std::uint64_t>(std::streamoff{file_.tellp()});
    }

    [[nodiscard]] auto files() const -> std::string override
    {
        std::ostringstream text;
        text << path_ << " (" << (writer_.big_tiff() ? "BigTIFF, " : "") << bytes_ / (std::uint64_t{1024} * 1024U) << " MiB, "
             << std::fixed << std::setprecision(1) << std::chrono::duration<double>(busy_).count()
             << " s compressing)";
        return text.str();
    }

private:
    std::string path_;
    std::ofstream file_;
    scan135::image::TiffWriter writer_;
    std::chrono::steady_clock::duration busy_{};
    std::uint64_t bytes_{};
};

/**
 * @brief Runs another output on a worker thread, so the scan's USB read loop never
 * waits for compression or the disk (the scanner's buffer must not fill up).
 * The queue is unbounded; a write error is rethrown by the next call.
 */
class AsyncOutput final : public ImageOutput {
public:
    explicit AsyncOutput(std::unique_ptr<ImageOutput> inner) : inner_(std::move(inner)), worker_([this] { run(); })
    {
    }

    AsyncOutput(const AsyncOutput&) = delete;
    auto operator=(const AsyncOutput&) -> AsyncOutput& = delete;
    AsyncOutput(AsyncOutput&&) = delete;
    auto operator=(AsyncOutput&&) -> AsyncOutput& = delete;
    ~AsyncOutput() override
    {
        stop();
    }

    void write_line(const std::vector<std::uint16_t>& line) override
    {
        {
            const std::scoped_lock lock(mutex_);
            rethrow_locked();
            queue_.push_back(line);
        }
        wake_.notify_one();
    }

    void finish() override
    {
        stop();
        rethrow_locked(); // the worker has ended: no lock needed any more
        inner_->finish();
    }

    [[nodiscard]] auto files() const -> std::string override { return inner_->files(); }

private:
    void stop()
    {
        {
            const std::scoped_lock lock(mutex_);
            done_ = true;
        }
        wake_.notify_one();
        if (worker_.joinable()) {
            worker_.join();
        }
    }

    void rethrow_locked()
    {
        if (error_) {
            std::rethrow_exception(std::exchange(error_, nullptr));
        }
    }

    void run()
    {
        std::unique_lock<std::mutex> lock(mutex_);
        for (;;) {
            wake_.wait(lock, [this] { return done_ || !queue_.empty(); });
            if (queue_.empty()) {
                return; // done_ and everything written
            }
            const std::vector<std::uint16_t> line = std::move(queue_.front());
            queue_.pop_front();
            if (error_) {
                continue; // drop the rest after a failure
            }
            lock.unlock();
            try {
                inner_->write_line(line);
            }
            catch (...) {
                lock.lock();
                error_ = std::current_exception();
                continue;
            }
            lock.lock();
        }
    }

    std::unique_ptr<ImageOutput> inner_;
    std::mutex mutex_;
    std::condition_variable wake_;
    std::deque<std::vector<std::uint16_t>> queue_;
    bool done_{false};
    std::exception_ptr error_;
    std::thread worker_; // last: starts after everything it uses exists
};

auto is_tiff_path(std::string path) -> bool
{
    std::transform(path.begin(), path.end(), path.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    const auto ends_with = [&path](std::string_view suffix) {
        return path.size() >= suffix.size() && path.compare(path.size() - suffix.size(), suffix.size(), suffix) == 0;
    };
    return ends_with(".tif") || ends_with(".tiff");
}

auto make_output(const std::string& path, std::size_t width, std::size_t lines, std::size_t channels, unsigned dpi)
    -> std::unique_ptr<ImageOutput>
{
    if (!is_tiff_path(path)) {
        return std::make_unique<PnmOutput>(path, width, lines, channels);
    }
    scan135::image::TiffFormat format;
    format.width = static_cast<std::uint32_t>(width);
    format.height = static_cast<std::uint32_t>(lines);
    format.channels = static_cast<std::uint16_t>(channels);
    format.dpi = dpi;
    return std::make_unique<AsyncOutput>(std::make_unique<TiffOutput>(path, format));
}

auto cmd_scan(const std::string& ini_path, const std::string& out_path, std::string_view lines_text,
              scan135::genesys::ScanRequest request) -> int
{
    using namespace scan135::config;
    namespace dev = scan135::device;
    const unsigned max_lines = 10 * request.dpi; // the holder area (AreaPage: 10 inches)
    const auto lines = lines_text.empty() ? std::optional<std::uint64_t>(max_lines)
                                          : scan135::util::parse_unsigned(lines_text, 10, max_lines);
    if (!lines || *lines == 0) {
        throw std::invalid_argument("invalid line count (1.." + std::to_string(max_lines) +
                                    "): " + std::string(lines_text));
    }
    request.lines = *lines;
    const DeviceConfig config(RegistryIni::load(ini_path), scan135::kPlustekVendorId,
                              scan135::kOpticFilm135iProductId);
    const Settings mode = config.resolve(dev::model_file_mode(request));
    const auto constants = dev::calibration_constants(mode);
    const auto setup = dev::calibration_setup_registers(mode);
    const auto plan = scan135::genesys::plan_scan(request);
    const auto options = dev::scan_options(mode);

    const std::size_t width = plan.geometry.output_pixels;
    const auto image = make_output(out_path, width, *lines, dev::scan_channels(plan), request.dpi);
    const dev::LineSink sink = [&image](const std::vector<std::uint16_t>& line) { image->write_line(line); };

    const auto transport =
        scan135::usb::LibusbTransport::open(scan135::kPlustekVendorId, scan135::kOpticFilm135iProductId);
    scan135::genesys::Protocol protocol(*transport);
    reinitialise(protocol, config);
    std::cout << "calibrating and scanning " << *lines << " lines, " << describe(request) << " (" << plan.stream_lines
              << " raw lines, " << plan.stream_bytes() / 1024 << " KiB)" << '\n' << std::flush;
    const auto report =
        dev::scan(protocol, setup, constants, plan, options, dev::default_motion_timing(), sink);
    image->finish();
    std::cout << "gain codes " << triple(report.calibration.gain_codes) << ", scan offsets "
              << triple(report.calibration.scan_offsets) << '\n'
              << "read " << report.raw_lines << " raw lines, wrote " << report.output_lines << " lines, " << width
              << " px wide, " << (options.horizontal_mirror ? "mirrored" : "not mirrored") << ", to "
              << image->files() << '\n'
              << "status after the scan: " << hex(report.status_after, 2)
              << ", holder home: " << hex(report.status_home, 2) << '\n';
    return kExitOk;
}

/** @brief A 16-bit binary PNM (P6 colour or P5 grey), header read, samples next. */
struct PnmInput {
    std::ifstream file;
    std::size_t width{};
    std::size_t height{};
    std::size_t channels{};
};

auto open_pnm(const std::string& path, std::string_view magic) -> PnmInput
{
    PnmInput in{std::ifstream(path, std::ios::binary), 0, 0, magic == "P6" ? 3U : 1U};
    if (!in.file) {
        throw std::runtime_error("cannot read " + path);
    }
    const auto token = [&in, &path]() {
        std::string text;
        while (in.file >> text && text[0] == '#') {
            std::getline(in.file, text);
        }
        if (!in.file) {
            throw std::runtime_error(path + ": truncated header");
        }
        return text;
    };
    if (token() != magic) {
        throw std::runtime_error(path + ": not a binary " + std::string(magic) + " file");
    }
    const auto width = scan135::util::parse_unsigned(token(), 10, 1U << 20U);
    const auto height = scan135::util::parse_unsigned(token(), 10, 1U << 20U);
    if (!width || !height || *width == 0 || *height == 0 || token() != "65535") {
        throw std::runtime_error(path + ": expected a non-empty image with 16-bit samples (maxval 65535)");
    }
    in.file.get(); // the single whitespace before the samples
    in.width = static_cast<std::size_t>(*width);
    in.height = static_cast<std::size_t>(*height);
    in.file.exceptions(std::ios::badbit | std::ios::failbit);
    return in;
}

/**
 * @brief More defect pixels than this (share of the film area) means the IR
 * channel shows the picture, not dust: colour film stays far below.
 */
constexpr double kMaxDefectFraction = 0.02;

/** @brief Parses a decimal number in [min, max], the whole text. */
auto parse_double(const std::string& text, double min, double max) -> std::optional<double>
{
    std::size_t used = 0;
    double value = 0.0;
    try {
        value = std::stod(text, &used);
    }
    catch (const std::logic_error&) { // invalid_argument, out_of_range
        return std::nullopt;
    }
    if (used != text.size() || value < min || value > max || std::isnan(value)) {
        return std::nullopt;
    }
    return value;
}

auto holder_name(scan135::image::HolderType type) -> const char*
{
    switch (type) {
    case scan135::image::HolderType::FilmStrip:
        return "film strip holder";
    case scan135::image::HolderType::MountedSlide:
        return "mounted-slide holder";
    case scan135::image::HolderType::Unknown:
        break;
    }
    return "unknown holder";
}

auto cmd_split(const std::string& in_path, const std::string& prefix, bool list_only, bool all, double inset) -> int
{
    namespace img = scan135::image;
    if (is_tiff_path(prefix)) {
        throw std::invalid_argument("give a prefix, not a file name: frames go to <prefix>_<n>.tif");
    }
    const auto open = [&in_path](std::ifstream& in) {
        in.open(in_path, std::ios::binary);
        if (!in) {
            throw std::runtime_error("cannot open " + in_path);
        }
    };
    std::ifstream in;
    open(in);
    img::TiffReader reader(in);
    const img::TiffInfo info = reader.info();
    if (info.dpi == 0) {
        throw std::runtime_error(in_path + " has no resolution");
    }
    img::FrameOptions options;
    options.inset_mm = inset;
    img::FrameFinder finder(info.width, info.channels, info.dpi, options);
    img::Line line;
    while (reader.read_line(line)) {
        finder.push(line);
    }
    const img::FrameLayout layout = finder.finish();
    in.close();

    std::cout << holder_name(layout.holder) << ", " << layout.frames.size() << " windows" << '\n';
    std::vector<img::Frame> cut;
    std::vector<std::string> paths;
    const double mm = 25.4 / info.dpi;
    for (std::size_t i = 0; i < layout.frames.size(); ++i) {
        const img::Frame& f = layout.frames[i];
        const std::string path = prefix + "_" + std::to_string(i + 1) + ".tif";
        std::cout << std::fixed << std::setprecision(1) << "  " << i + 1 << ": " << f.width << " x " << f.height
                  << " px (" << static_cast<double>(f.width) * mm << " x " << static_cast<double>(f.height) * mm
                  << " mm) at " << f.x << ", " << f.y << (f.empty ? ", empty" : "");
        if (!f.empty || all) {
            cut.push_back(f);
            paths.push_back(path);
            if (!list_only) {
                std::cout << " -> " << path;
            }
        }
        std::cout << '\n';
    }
    if (layout.frames.empty()) {
        std::cerr << "error: no frames found\n";
        return kExitError;
    }
    if (list_only || cut.empty()) {
        return kExitOk;
    }

    open(in);
    img::TiffReader again(in);
    std::unique_ptr<ImageOutput> out;
    std::size_t current = cut.size();
    img::FrameSplitter splitter(info.width, info.channels, cut, [&](std::size_t frame, const img::Line& part) {
        if (frame != current) {
            if (out) {
                out->finish();
            }
            current = frame;
            out = make_output(paths[frame], cut[frame].width, cut[frame].height, info.channels, info.dpi);
        }
        out->write_line(part);
    });
    while (again.read_line(line)) {
        splitter.push(line);
    }
    if (out) {
        out->finish();
    }
    std::cout << "wrote " << cut.size() << " frames" << '\n';
    return kExitOk;
}

auto cmd_dust(const std::string& in_path, const std::string& out_path, bool force, std::size_t radius,
              std::optional<double> threshold) -> int
{
    namespace img = scan135::image;
    if (!is_tiff_path(out_path)) {
        throw std::invalid_argument("the output name must end in .tif or .tiff: " + out_path);
    }
    if (std::filesystem::exists(out_path) && std::filesystem::equivalent(in_path, out_path)) {
        throw std::invalid_argument("input and output are the same file");
    }
    std::ifstream in(in_path, std::ios::binary);
    if (!in) {
        throw std::runtime_error("cannot open " + in_path);
    }
    img::TiffReader reader(in);
    const img::TiffInfo info = reader.info();
    if (info.channels != 4) {
        throw std::runtime_error(in_path + " has no IR channel (scan with --ir)");
    }
    if (info.dpi == 0 && radius == 0) {
        throw std::runtime_error(in_path + " has no resolution; give --radius");
    }
    img::DustOptions options = img::dust_options_for(info.dpi == 0 ? 600 : info.dpi);
    if (radius != 0) {
        options.radius = radius;
        options.search = 2 * radius;
    }
    if (threshold) {
        options.threshold = *threshold;
    }
    std::cout << "dust removal: " << info.width << " x " << info.height << " at " << info.dpi
              << " dpi, defects up to ~" << 2 * options.radius << " px wide" << '\n'
              << std::flush;

    {
        const auto out = make_output(out_path, info.width, info.height, 3, info.dpi);
        img::DustRemover remover(info.width, options, [&out](const img::Line& line) { out->write_line(line); });
        img::Line line;
        while (reader.read_line(line)) {
            remover.push(line);
        }
        remover.finish();
        out->finish();

        const img::DustStats& s = remover.stats();
        const auto percent = [&s](std::uint64_t n) {
            return s.film == 0 ? 0.0 : 100.0 * static_cast<double>(n) / static_cast<double>(s.film);
        };
        std::cout << std::fixed << std::setprecision(3) << "film " << s.film << " px, defects " << s.defects << " ("
                  << percent(s.defects) << " %): corrected " << s.attenuated << ", filled " << s.filled
                  << ", left " << s.unresolved << '\n';
        if (s.defect_fraction() > kMaxDefectFraction && !force) {
            std::filesystem::remove(out_path);
            std::cerr << std::fixed << std::setprecision(1) << "error: " << percent(s.defects)
                      << " % of the film counts as defect: the IR channel follows the picture (silver "
                         "black-and-white film or Kodachrome?). Nothing written; --force writes it anyway.\n";
            return kExitError;
        }
        std::cout << "wrote " << out->files() << '\n';
    }
    return kExitOk;
}

auto cmd_to_tiff(const std::string& in_path, const std::string& out_path, unsigned dpi) -> int
{
    if (!is_tiff_path(out_path)) {
        throw std::invalid_argument("the output name must end in .tif or .tiff: " + out_path);
    }
    PnmInput rgb = open_pnm(in_path, "P6");
    const std::string ir_path = in_path + ".ir.pgm";
    std::optional<PnmInput> ir;
    if (std::ifstream(ir_path).good()) {
        ir = open_pnm(ir_path, "P5");
        if (ir->width != rgb.width || ir->height != rgb.height) {
            throw std::runtime_error(ir_path + " does not match the size of " + in_path);
        }
    }
    const std::size_t channels = ir ? 4 : 3;
    const auto out = make_output(out_path, rgb.width, rgb.height, channels, dpi);

    std::vector<char> rgb_bytes(rgb.width * 6);
    std::vector<char> ir_bytes(rgb.width * 2);
    std::vector<std::uint16_t> line(rgb.width * channels);
    const auto sample = [](const std::vector<char>& bytes, std::size_t i) {
        return static_cast<std::uint16_t>((static_cast<unsigned char>(bytes[2 * i]) << 8U) |
                                          static_cast<unsigned char>(bytes[(2 * i) + 1]));
    };
    for (std::size_t y = 0; y < rgb.height; ++y) {
        rgb.file.read(rgb_bytes.data(), static_cast<std::streamsize>(rgb_bytes.size()));
        if (ir) {
            ir->file.read(ir_bytes.data(), static_cast<std::streamsize>(ir_bytes.size()));
        }
        for (std::size_t x = 0; x < rgb.width; ++x) {
            for (std::size_t c = 0; c < 3; ++c) {
                line[(x * channels) + c] = sample(rgb_bytes, (x * 3) + c);
            }
            if (ir) {
                line[(x * channels) + 3] = sample(ir_bytes, x);
            }
        }
        out->write_line(line);
    }
    out->finish();
    std::cout << "wrote " << rgb.width << " x " << rgb.height << (ir ? " RGBI" : " RGB") << " to " << out->files()
              << '\n';
    return kExitOk;
}

auto parse_dpi(const std::string& text) -> unsigned
{
    const auto dpi = scan135::util::parse_unsigned(text, 10, 7200);
    if (!dpi || !scan135::genesys::is_supported_dpi(static_cast<unsigned>(*dpi))) {
        throw std::invalid_argument("unsupported resolution: " + text);
    }
    return static_cast<unsigned>(*dpi);
}

auto run(const std::vector<std::string>& args) -> int
{
    if (args.empty()) {
        print_usage();
        return kExitUsage;
    }
    const std::string& command = args[0];
    if (command == "probe" && args.size() == 1) {
        return cmd_probe();
    }
    if (command == "read-reg" && args.size() == 2) {
        return cmd_read_register(args[1]);
    }
    if (command == "init" && args.size() == 2) {
        return cmd_init(args[1], false);
    }
    if (command == "init" && args.size() == 3 && args[2] == "--older-driver-sequence") {
        return cmd_init(args[1], true);
    }
    if (command == "load" && (args.size() == 1 || args.size() == 2)) {
        return cmd_load(args.size() == 2 ? std::string_view(args[1]) : std::string_view("60"));
    }
    if (command == "scan" || command == "calibrate") {
        // Mode options anywhere after the command; the rest are positional.
        scan135::genesys::ScanRequest request;
        std::vector<std::string> rest;
        for (std::size_t i = 1; i < args.size(); ++i) {
            if (args[i] == "--ir") {
                request.infrared = true;
            }
            else if (args[i] == "--negative") {
                request.film = scan135::genesys::FilmMode::Negative;
            }
            else if (args[i] == "--dpi" && i + 1 < args.size()) {
                request.dpi = parse_dpi(args[++i]);
            }
            else {
                rest.push_back(args[i]);
            }
        }
        if (command == "scan" && (rest.size() == 2 || rest.size() == 3)) {
            return cmd_scan(rest[0], rest[1], rest.size() == 3 ? std::string_view(rest[2]) : std::string_view(),
                            request);
        }
        if (command == "calibrate" && rest.size() == 1) {
            return cmd_calibrate(rest[0], request);
        }
    }
    if (command == "watch" && (args.size() == 1 || args.size() == 2)) {
        return cmd_watch(args.size() == 2 ? std::string_view(args[1]) : std::string_view("60"));
    }
    if ((command == "feed" || command == "eject") && args.size() == 1) {
        return cmd_holder_move(command == "feed");
    }
    if (command == "to-tiff" && args.size() == 3) {
        return cmd_to_tiff(args[1], args[2], 0);
    }
    if (command == "to-tiff" && args.size() == 5 && args[3] == "--dpi") {
        return cmd_to_tiff(args[1], args[2], parse_dpi(args[4]));
    }
    if (command == "dust" && args.size() >= 3) {
        bool force = false;
        std::size_t radius = 0;
        std::optional<double> threshold;
        bool ok = true;
        for (std::size_t i = 3; i < args.size(); ++i) {
            if (args[i] == "--force") {
                force = true;
            }
            else if (args[i] == "--threshold" && i + 1 < args.size()) {
                threshold = parse_double(args[++i], 0.01, 1.0);
                ok = ok && threshold.has_value();
            }
            else if (args[i] == "--radius" && i + 1 < args.size()) {
                const auto value = scan135::util::parse_unsigned(args[++i], 10, 1000);
                ok = ok && value.has_value() && *value > 0;
                radius = value.value_or(0);
            }
            else {
                ok = false;
            }
        }
        if (ok) {
            return cmd_dust(args[1], args[2], force, radius, threshold);
        }
    }
    if (command == "version" && args.size() == 1) {
        std::cout << "scan135 " << scan135::kVersion << '\n';
        return kExitOk;
    }
    if (command == "split" && args.size() >= 3) {
        bool list_only = false;
        bool all = false;
        std::optional<double> inset = 0.2;
        bool ok = true;
        for (std::size_t i = 3; i < args.size(); ++i) {
            if (args[i] == "--list") {
                list_only = true;
            }
            else if (args[i] == "--all") {
                all = true;
            }
            else if (args[i] == "--inset" && i + 1 < args.size()) {
                inset = parse_double(args[++i], 0.0, 5.0);
                ok = ok && inset.has_value();
            }
            else {
                ok = false;
            }
        }
        if (ok) {
            return cmd_split(args[1], args[2], list_only, all, inset.value_or(0.2));
        }
    }
    if (command == "dump-config" && args.size() == 3) {
        return cmd_dump_config(args[1], args[2]);
    }
    print_usage();
    return kExitUsage;
}

}  // namespace

auto main(int argc, char* argv[]) -> int
{
    try {
        // Copy arguments into owning strings once; no pointer arithmetic beyond this point.
        const std::vector<std::string> args(argv + 1, argv + argc);  // NOLINT(*-pointer-arithmetic)
        return run(args);
    }
    catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << '\n';
        return kExitError;
    }
    catch (...) {
        std::cerr << "error: unknown exception\n";
        return kExitError;
    }
}
