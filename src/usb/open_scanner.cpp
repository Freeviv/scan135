#include "scan135/usb/open_scanner.hpp"

#include "scan135/config/device_config.hpp"
#include "scan135/device/holder.hpp"
#include "scan135/device_ids.hpp"
#include "scan135/usb/libusb_transport.hpp"

#include <utility>

namespace scan135::usb {

auto open_scanner(const std::filesystem::path& model_file) -> Scanner
{
    return open_scanner(model_file, device::default_motion_timing());
}

auto open_scanner(const std::filesystem::path& model_file, device::MotionTiming timing) -> Scanner
{
    config::DeviceConfig model = Scanner::load_model(model_file); // before any USB access
    return {LibusbTransport::open(kPlustekVendorId, kOpticFilm135iProductId), std::move(model), std::move(timing)};
}

} // namespace scan135::usb
