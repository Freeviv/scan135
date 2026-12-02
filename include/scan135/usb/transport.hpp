#ifndef SCAN135_USB_TRANSPORT_HPP
#define SCAN135_USB_TRANSPORT_HPP

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace scan135::usb {

using Bytes = std::vector<std::uint8_t>;

inline constexpr std::chrono::milliseconds kDefaultTimeout{5000};

/// bmRequestType bit 7: data phase direction.
inline constexpr std::uint8_t kDirectionIn = 0x80;

/// Setup packet of a USB control transfer (wLength is derived from the data).
struct ControlSetup {
    std::uint8_t request_type{};
    std::uint8_t request{};
    std::uint16_t value{};
    std::uint16_t index{};
};

/// Abstract USB transport.
///
/// This is the seam between the protocol logic and the OS: production code uses
/// LibusbTransport, unit tests use a mock. Implementations throw scan135::UsbError
/// on transport failures. "In" transfers may return fewer bytes than requested;
/// validating the length is the caller's job.
class Transport {
public:
    Transport() = default;
    virtual ~Transport() = default;

    // Polymorphic base: suppress copy and move (CppCoreGuidelines C.67).
    Transport(const Transport&) = delete;
    auto operator=(const Transport&) -> Transport& = delete;
    Transport(Transport&&) = delete;
    auto operator=(Transport&&) -> Transport& = delete;

    virtual void control_out(const ControlSetup& setup, const Bytes& data) = 0;
    [[nodiscard]] virtual auto control_in(const ControlSetup& setup, std::size_t length) -> Bytes = 0;

    virtual void bulk_out(const Bytes& data) = 0;
    [[nodiscard]] virtual auto bulk_in(std::size_t length) -> Bytes = 0;

    /// Waits for data on the interrupt endpoint (button events).
    /// Returns an empty buffer on timeout.
    [[nodiscard]] virtual auto interrupt_in(std::size_t length, std::chrono::milliseconds timeout) -> Bytes = 0;
};

}  // namespace scan135::usb

#endif  // SCAN135_USB_TRANSPORT_HPP
