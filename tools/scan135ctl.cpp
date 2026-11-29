// scan135ctl - diagnostics tool of the scan135 library (Plustek OpticFilm 135i).
//
//   scan135ctl probe                       open the device and print its endpoints
//   scan135ctl read-reg <addr>             read one ASIC register (hex address)
//   scan135ctl dump-config <ini> <mode>    print registers resolved from a model file
//   scan135ctl init <ini>                  run the power-on initialisation (register writes;
//                                          no motor or flash access)
//   scan135ctl feed                        pull an inserted film holder in (moves the motor)
//   scan135ctl eject                       push the film holder out (moves the motor)
//
// init, feed and eject change the device state; everything else only reads.

#include "scan135/config/device_config.hpp"
#include "scan135/device/holder.hpp"
#include "scan135/device/power_on.hpp"
#include "scan135/device_ids.hpp"
#include "scan135/error.hpp"
#include "scan135/genesys/protocol.hpp"
#include "scan135/usb/libusb_transport.hpp"
#include "scan135/util/text.hpp"

#include <cstdint>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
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
                 "  scan135ctl init <model.ini>\n"
                 "  scan135ctl feed\n"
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

int cmd_init(const std::string& ini_path)
{
    using namespace scan135::config;
    // Parse the model file before opening the device: a bad file never leads to USB traffic.
    const DeviceConfig config(RegistryIni::load(ini_path), scan135::kPlustekVendorId,
                              scan135::kOpticFilm135iProductId);
    const auto plan = scan135::device::make_power_on_plan(config.resolve(""));

    const auto transport =
        scan135::usb::LibusbTransport::open(scan135::kPlustekVendorId, scan135::kOpticFilm135iProductId);
    scan135::genesys::Protocol protocol(*transport);
    const auto report = scan135::device::power_on(protocol, plan);

    const bool holder = (report.gpio_inputs & scan135::device::kGpioHolderAbsent) == 0;
    std::cout << "power-on done (" << plan.defaults.size() << " registers, " << plan.afe.size() << " AFE values)\n"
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
        return cmd_init(args[1]);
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
