#ifndef SCAN135_USB_LIBUSB_TRANSPORT_HPP
#define SCAN135_USB_LIBUSB_TRANSPORT_HPP

#include "scan135/usb/transport.hpp"

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>

namespace scan135::usb {

/// Endpoint addresses discovered from interface 0 of the active configuration.
struct Endpoints {
    std::uint8_t bulk_in{};
    std::uint8_t bulk_out{};
    std::optional<std::uint8_t> interrupt_in;
};

/// Transport backed by libusb-1.0.
///
/// Owns the libusb context, the device handle and the claimed interface (RAII);
/// everything is released in reverse order when the object is destroyed.
/// libusb.h is kept out of this header (pimpl), so users don't need it.
class LibusbTransport final : public Transport {
    struct PrivateTag {
        explicit PrivateTag() = default;
    };

public:
    struct Impl;

    /// Opens the first device with the given IDs and claims interface 0.
    /// Throws scan135::UsbError if the device is missing or not accessible.
    [[nodiscard]] static auto open(std::uint16_t vendor_id, std::uint16_t product_id,
                                   std::chrono::milliseconds timeout = kDefaultTimeout)
        -> std::unique_ptr<LibusbTransport>;

    /// Use open(); public only so std::make_unique can be used.
    LibusbTransport(PrivateTag tag, std::unique_ptr<Impl> impl) noexcept;
    ~LibusbTransport() override;

    LibusbTransport(const LibusbTransport&) = delete;
    auto operator=(const LibusbTransport&) -> LibusbTransport& = delete;
    LibusbTransport(LibusbTransport&&) = delete;
    auto operator=(LibusbTransport&&) -> LibusbTransport& = delete;

    void control_out(const ControlSetup& setup, const Bytes& data) override;
    [[nodiscard]] auto control_in(const ControlSetup& setup, std::size_t length) -> Bytes override;
    void bulk_out(const Bytes& data) override;
    [[nodiscard]] auto bulk_in(std::size_t length) -> Bytes override;
    [[nodiscard]] auto interrupt_in(std::size_t length, std::chrono::milliseconds timeout) -> Bytes override;

    [[nodiscard]] auto endpoints() const noexcept -> const Endpoints&;

private:
    std::unique_ptr<Impl> impl_;
};

}  // namespace scan135::usb

#endif  // SCAN135_USB_LIBUSB_TRANSPORT_HPP
