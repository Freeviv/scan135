// Minimal scan135 program: initialise the scanner if needed, load a film
// holder, scan it completely into a 16-bit TIFF and eject it again.
//
//   scan_holder <Scanapi_07b3_1436.ini> <out.tif> [dpi]
//
// Walk-through: docs/library.md. Moves the motor: keep ~25 cm free behind the
// scanner (the holder passes out at the back during the scan).

#include "scan135/device/scan.hpp"
#include "scan135/error.hpp"
#include "scan135/genesys/scan_plan.hpp"
#include "scan135/image/tiff_writer.hpp"
#include "scan135/scanner.hpp"
#include "scan135/usb/open_scanner.hpp"

#include <chrono>
#include <cstdint>
#include <exception>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using namespace std::chrono_literals;

auto run(const std::string& model_file, const std::string& out_path, unsigned dpi) -> int
{
    using scan135::Scanner;

    // What to scan: the whole holder (10 inches) in colour. plan() checks the
    // request before anything touches the scanner.
    const scan135::genesys::ScanRequest request{dpi, scan135::genesys::FilmMode::Positive, /*infrared=*/false,
                                                std::size_t{10} * dpi};
    const scan135::genesys::ScanPlan plan = Scanner::plan(request);

    // Model file first (no USB access if it is bad), then the device.
    Scanner scanner = scan135::usb::open_scanner(model_file);
    if (scanner.initialise()) {
        std::cout << "scanner initialised\n";
    }

    const auto prompt = [](scan135::LoadPrompt p) {
        std::cout << (p == scan135::LoadPrompt::RemoveHolder ? "pull the holder out of the slot\n"
                                                             : "push the film holder into the slot\n")
                  << std::flush;
    };
    if (!scanner.load_holder(120s, prompt)) {
        throw std::runtime_error("no film holder inserted");
    }

    std::ofstream file(out_path, std::ios::binary);
    if (!file) {
        throw std::runtime_error("cannot write " + out_path);
    }
    scan135::image::TiffFormat format;
    format.width = static_cast<std::uint32_t>(plan.geometry.output_pixels);
    format.height = static_cast<std::uint32_t>(request.lines);
    format.channels = static_cast<std::uint16_t>(Scanner::channels(request));
    format.dpi = request.dpi;
    scan135::image::TiffWriter tiff(file, format);

    // Calibrates, scans, and returns once the holder is home again.
    std::cout << "scanning " << request.lines << " lines at " << dpi << " dpi\n" << std::flush;
    const auto report =
        scanner.scan(request, [&tiff](const std::vector<std::uint16_t>& line) { tiff.write_line(line); });
    tiff.finish();
    std::cout << "wrote " << report.output_lines << " lines to " << out_path << '\n';

    scanner.eject_holder();
    return 0;
}

} // namespace

auto main(int argc, char* argv[]) -> int
{
    try {
        const std::vector<std::string> args(argv + 1, argv + argc); // NOLINT(*-pointer-arithmetic)
        if (args.size() != 2 && args.size() != 3) {
            std::cerr << "usage: scan_holder <Scanapi_07b3_1436.ini> <out.tif> [dpi, default 600]\n";
            return 2;
        }
        const unsigned dpi = args.size() == 3 ? static_cast<unsigned>(std::stoul(args[2])) : 600U;
        return run(args[0], args[1], dpi);
    }
    catch (const scan135::Error& e) { // device, USB or model file problem
        std::cerr << "scanner error: " << e.what() << '\n';
    }
    catch (const std::exception& e) { // e.g. std::invalid_argument for an unsupported resolution
        std::cerr << "error: " << e.what() << '\n';
    }
    return 1;
}
