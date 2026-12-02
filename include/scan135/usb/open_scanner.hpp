#ifndef SCAN135_USB_OPEN_SCANNER_HPP
#define SCAN135_USB_OPEN_SCANNER_HPP

#include "scan135/scanner.hpp"

#include <filesystem>

namespace scan135::usb {

/**
 * @brief Loads the model file, then opens the first 135i over libusb.
 * @param model_file Scanapi_07b3_1436.ini from the Windows driver package.
 * @return The scanner, with real waits (device::default_motion_timing()).
 * @throws ConfigError for a missing or malformed model file, before any USB access.
 * @throws UsbError if the scanner is missing, not accessible or claimed by another process.
 */
[[nodiscard]] auto open_scanner(const std::filesystem::path& model_file) -> Scanner;

/**
 * @brief As above, with the waits and timeouts of motor moves given.
 * @param model_file Scanapi_07b3_1436.ini from the Windows driver package.
 * @param timing Waits and timeouts.
 * @return The scanner.
 * @throws ConfigError, UsbError as above.
 */
[[nodiscard]] auto open_scanner(const std::filesystem::path& model_file, device::MotionTiming timing) -> Scanner;

} // namespace scan135::usb

#endif // SCAN135_USB_OPEN_SCANNER_HPP
