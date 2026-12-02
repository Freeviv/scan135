#ifndef SCAN135_USB_LIBUSB_TRANSPORT_HPP
#define SCAN135_USB_LIBUSB_TRANSPORT_HPP

#include "scan135/usb/transport.hpp"

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>

namespace scan135::usb {

/** @brief Endpoint addresses discovered from interface 0 of the active configuration. */
struct Endpoints {
    std::uint8_t bulk_in{};                   ///< bulk IN endpoint (0x81 on the 135i)
    std::uint8_t bulk_out{};                  ///< bulk OUT endpoint (0x02)
    std::optional<std::uint8_t> interrupt_in; ///< interrupt IN endpoint (0x83), if present
};

/**
 * @brief Transport backed by libusb-1.0.
 *
 * Owns the libusb context, the device handle and the claimed interface (RAII);
 * everything is released in reverse order when the object is destroyed.
 * libusb.h is kept out of this header (pimpl), so users don't need it.
 */
class LibusbTransport final : public Transport {
    /** @brief Restricts the constructor to open(). */
    struct PrivateTag {
        explicit PrivateTag() = default; ///< only open() creates one
    };

public:
    struct Impl; ///< libusb handles (defined in the source file)

    /**
     * @brief Opens the first device with the given ids and claims interface 0.
     * @param vendor_id USB vendor id, e.g. kPlustekVendorId.
     * @param product_id USB product id, e.g. kOpticFilm135iProductId.
     * @param timeout Timeout of every transfer.
     * @return The open transport.
     * @throws scan135::UsbError if the device is missing, not accessible or claimed by another process.
     */
    [[nodiscard]] static auto open(std::uint16_t vendor_id, std::uint16_t product_id,
                                   std::chrono::milliseconds timeout = kDefaultTimeout)
        -> std::unique_ptr<LibusbTransport>;

    /**
     * @brief Use open(); public only so std::make_unique can be used.
     * @param tag Only open() can create one.
     * @param impl The opened libusb handles.
     */
    LibusbTransport(PrivateTag tag, std::unique_ptr<Impl> impl) noexcept;
    ~LibusbTransport() override; ///< releases the interface, the handle and the context

    LibusbTransport(const LibusbTransport&) = delete;                    ///< not copyable
    auto operator=(const LibusbTransport&) -> LibusbTransport& = delete; ///< not copyable
    LibusbTransport(LibusbTransport&&) = delete;                         ///< not movable
    auto operator=(LibusbTransport&&) -> LibusbTransport& = delete;      ///< not movable

    void control_out(const ControlSetup& setup, const Bytes& data) override;
    [[nodiscard]] auto control_in(const ControlSetup& setup, std::size_t length) -> Bytes override;
    void bulk_out(const Bytes& data) override;
    [[nodiscard]] auto bulk_in(std::size_t length) -> Bytes override;
    [[nodiscard]] auto interrupt_in(std::size_t length, std::chrono::milliseconds timeout) -> Bytes override;

    /** @return The endpoint addresses found on the device. */
    [[nodiscard]] auto endpoints() const noexcept -> const Endpoints&;

private:
    std::unique_ptr<Impl> impl_;
};

}  // namespace scan135::usb

#endif  // SCAN135_USB_LIBUSB_TRANSPORT_HPP
