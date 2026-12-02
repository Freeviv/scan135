#ifndef SCAN135_USB_TRANSPORT_HPP
#define SCAN135_USB_TRANSPORT_HPP

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <vector>

/** @file
 *  @brief The USB transport interface: the seam between the protocol logic and the OS. */

namespace scan135::usb {

using Bytes = std::vector<std::uint8_t>; ///< raw transfer data

inline constexpr std::chrono::milliseconds kDefaultTimeout{5000}; ///< default timeout of a transfer

inline constexpr std::uint8_t kDirectionIn = 0x80; ///< bmRequestType bit 7: data phase device to host

/** @brief Setup packet of a USB control transfer (wLength is derived from the data). */
struct ControlSetup {
    std::uint8_t request_type{}; ///< bmRequestType
    std::uint8_t request{};      ///< bRequest
    std::uint16_t value{};       ///< wValue
    std::uint16_t index{};       ///< wIndex
};

/**
 * @brief Abstract USB transport.
 *
 * Production code uses LibusbTransport, unit tests a fake or mock.
 * Implementations throw scan135::UsbError on transport failures. "In" transfers
 * may return fewer bytes than requested; validating the length is the caller's
 * job. Polymorphic base: not copyable or movable (CppCoreGuidelines C.67).
 */
class Transport {
public:
    Transport() = default;          ///< default constructor
    virtual ~Transport() = default; ///< closes the connection in derived classes

    Transport(const Transport&) = delete;                    ///< not copyable
    auto operator=(const Transport&) -> Transport& = delete; ///< not copyable
    Transport(Transport&&) = delete;                         ///< not movable
    auto operator=(Transport&&) -> Transport& = delete;      ///< not movable

    /**
     * @brief Control transfer, host to device.
     * @param setup The setup packet.
     * @param data The data phase (wLength = its size).
     * @throws UsbError if the transfer fails.
     */
    virtual void control_out(const ControlSetup& setup, const Bytes& data) = 0;

    /**
     * @brief Control transfer, device to host.
     * @param setup The setup packet.
     * @param length wLength.
     * @return The data received, possibly shorter than @p length.
     * @throws UsbError if the transfer fails.
     */
    [[nodiscard]] virtual auto control_in(const ControlSetup& setup, std::size_t length) -> Bytes = 0;

    /**
     * @brief Bulk transfer to the bulk OUT endpoint.
     * @param data The data.
     * @throws UsbError if the transfer fails.
     */
    virtual void bulk_out(const Bytes& data) = 0;

    /**
     * @brief Bulk transfer from the bulk IN endpoint.
     * @param length Bytes wanted.
     * @return The data received, possibly shorter than @p length.
     * @throws UsbError if the transfer fails.
     */
    [[nodiscard]] virtual auto bulk_in(std::size_t length) -> Bytes = 0;

    /**
     * @brief Waits for data on the interrupt endpoint (button and holder events).
     * @param length Bytes wanted.
     * @param timeout How long to wait.
     * @return The data, empty on timeout.
     * @throws UsbError if the transfer fails.
     */
    [[nodiscard]] virtual auto interrupt_in(std::size_t length, std::chrono::milliseconds timeout) -> Bytes = 0;
};

}  // namespace scan135::usb

#endif  // SCAN135_USB_TRANSPORT_HPP
