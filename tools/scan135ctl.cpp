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
//   scan135ctl scan <ini> <out.ppm> [lines] [mode options]
//                                          calibrate and scan (moves the holder); writes a 16-bit
//                                          PPM and the raw stream as <out>.raw; lines default to
//                                          the whole holder (10 inches)
//   mode options: --dpi 600|1200|1800|2400|3600 (default 600), --negative, --ir (IR toggle
//                 mode: two exposures; scan writes the IR channel as <out>.ir.pgm)
//   scan135ctl eject                       push the film holder out (moves the motor)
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
#include "scan135/usb/libusb_transport.hpp"
#include "scan135/util/text.hpp"

#include <chrono>
#include <iomanip>
#include <sstream>
#include <algorithm>
#include <array>
#include <cstdint>
#include <exception>
#include <fstream>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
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
                 "  scan135ctl scan <model.ini> <out.ppm> [lines, default 10 inches] [--dpi N] [--negative] [--ir]\n"
                 "  scan135ctl eject\n";
}

std::string hex(unsigned value, std::size_t width)
{
    return "0x" + scan135::util::to_hex(value, width);
}

std::uint16_t parse_register_address(std::string_view text)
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

int cmd_probe()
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

int cmd_read_register(std::string_view address_text)
{
    const std::uint16_t address = parse_register_address(address_text);
    const auto transport =
        scan135::usb::LibusbTransport::open(scan135::kPlustekVendorId, scan135::kOpticFilm135iProductId);
    scan135::genesys::Protocol protocol(*transport);
    std::cout << hex(address, 3) << " = " << hex(protocol.read_register(address), 2) << '\n';
    return kExitOk;
}

int cmd_dump_config(const std::string& ini_path, std::string_view mode)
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

int cmd_init(const std::string& ini_path, bool older_driver_sequence)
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

int cmd_holder_move(bool feed)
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

int cmd_load(std::string_view seconds_text)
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

int cmd_watch(std::string_view seconds_text)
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

std::string triple(const scan135::device::calib::ChannelValues& v, int precision = 0)
{
    std::ostringstream out;
    out << std::fixed << std::setprecision(precision) << v[0] << " / " << v[1] << " / " << v[2];
    return out.str();
}

template <typename T>
std::string triple(const std::array<T, 3>& v)
{
    return std::to_string(+v[0]) + " / " + std::to_string(+v[1]) + " / " + std::to_string(+v[2]);
}

/// Scan mode from the command line: resolution, film and IR (lines unset).
std::string describe(const scan135::genesys::ScanRequest& request)
{
    return std::to_string(request.dpi) + " dpi " +
           (request.film == scan135::genesys::FilmMode::Negative ? "negative" : "positive") + " colour" +
           (request.infrared ? " with IR" : "");
}

int cmd_calibrate(const std::string& ini_path, const scan135::genesys::ScanRequest& request)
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

int cmd_scan(const std::string& ini_path, const std::string& out_path, std::string_view lines_text,
             scan135::genesys::ScanRequest request)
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
    const bool infrared = request.infrared;
    const DeviceConfig config(RegistryIni::load(ini_path), scan135::kPlustekVendorId,
                              scan135::kOpticFilm135iProductId);
    const Settings mode = config.resolve(dev::model_file_mode(request));
    const auto constants = dev::calibration_constants(mode);
    const auto setup = dev::calibration_setup_registers(mode);
    const auto plan = scan135::genesys::plan_scan(request);
    const auto options = dev::scan_options(mode);

    const std::string ir_path = out_path + ".ir.pgm";
    std::ofstream image(out_path, std::ios::binary);
    std::ofstream raw(out_path + ".raw", std::ios::binary);
    std::ofstream ir_image;
    if (infrared) {
        ir_image.open(ir_path, std::ios::binary);
    }
    if (!image || !raw || (infrared && !ir_image)) {
        throw std::runtime_error("cannot write " + out_path + ", " + out_path + ".raw" +
                                 (infrared ? " or " + ir_path : std::string{}));
    }
    for (auto* stream : {&image, &raw, &ir_image}) {
        stream->exceptions(std::ios::badbit | std::ios::failbit);
    }
    const std::size_t width = plan.geometry.output_pixels;
    image << "P6\n" << width << ' ' << *lines << "\n65535\n";
    if (infrared) {
        ir_image << "P5\n" << width << ' ' << *lines << "\n65535\n";
    }

    // PPM/PGM samples are big-endian. With IR the line is R,G,B,IR per pixel.
    const std::size_t channels = dev::scan_channels(plan);
    std::vector<char> row;
    std::vector<char> ir_row;
    const auto put = [](std::vector<char>& out, std::uint16_t sample) {
        out.push_back(static_cast<char>(sample >> 8U));
        out.push_back(static_cast<char>(sample & 0xFFU));
    };
    const dev::LineSink sink = [&](const std::vector<std::uint16_t>& line) {
        row.clear();
        ir_row.clear();
        for (std::size_t i = 0; i < line.size(); ++i) {
            put(i % channels == 3 ? ir_row : row, line[i]);
        }
        image.write(row.data(), static_cast<std::streamsize>(row.size()));
        if (infrared) {
            ir_image.write(ir_row.data(), static_cast<std::streamsize>(ir_row.size()));
        }
    };
    const dev::RawSink raw_sink = [&raw](const scan135::usb::Bytes& block) {
        raw.write(reinterpret_cast<const char*>(block.data()),  // NOLINT(cppcoreguidelines-pro-type-reinterpret-cast)
                  static_cast<std::streamsize>(block.size()));
    };

    const auto transport =
        scan135::usb::LibusbTransport::open(scan135::kPlustekVendorId, scan135::kOpticFilm135iProductId);
    scan135::genesys::Protocol protocol(*transport);
    std::cout << "calibrating and scanning " << *lines << " lines, " << describe(request) << " (" << plan.stream_lines
              << " raw lines, " << plan.stream_bytes() / 1024 << " KiB)" << '\n' << std::flush;
    const auto report =
        dev::scan(protocol, setup, constants, plan, options, dev::default_motion_timing(), sink, raw_sink);
    std::cout << "gain codes " << triple(report.calibration.gain_codes) << ", scan offsets "
              << triple(report.calibration.scan_offsets) << '\n'
              << "read " << report.raw_lines << " raw lines, wrote " << report.output_lines << " lines to " << out_path
              << " (" << width << " px wide, "
              << (options.horizontal_mirror ? "mirrored" : "not mirrored") << "), raw stream to " << out_path
              << ".raw (as read)" << (infrared ? ", IR to " + ir_path : std::string{}) << '\n'
              << "status after the scan: " << hex(report.status_after, 2)
              << ", holder home: " << hex(report.status_home, 2) << '\n';
    return kExitOk;
}

int run(const std::vector<std::string>& args)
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
                const auto dpi = scan135::util::parse_unsigned(args[++i], 10, 7200);
                if (!dpi || !scan135::genesys::is_supported_dpi(static_cast<unsigned>(*dpi))) {
                    throw std::invalid_argument("unsupported resolution: " + args[i]);
                }
                request.dpi = static_cast<unsigned>(*dpi);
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
    if (command == "dump-config" && args.size() == 3) {
        return cmd_dump_config(args[1], args[2]);
    }
    print_usage();
    return kExitUsage;
}

}  // namespace

int main(int argc, char* argv[])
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
