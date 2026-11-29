#include "scan135/device/events.hpp"

#include <algorithm>

namespace scan135::device {

namespace {

constexpr std::uint8_t kCodeHolderInserted = 0x08;
constexpr std::uint8_t kCodePositive = 0x20;
constexpr std::uint8_t kCodeNegative = 0x40;
constexpr std::uint8_t kCodeCustom = 0x04;
constexpr std::uint8_t kCodeEject = 0x44;

constexpr std::size_t kEventSize = 1;
constexpr std::chrono::milliseconds kMinWait{1}; // 0 would mean "wait forever" in libusb
// The interrupt endpoint is polled every 16 ms (bInterval 8 at High Speed), so a
// queued event needs more than one interval to arrive; 1 ms reads saw nothing.
constexpr std::chrono::milliseconds kDrainTimeout{50};
constexpr std::size_t kMaxDrained = 16;

} // namespace

DeviceEvent decode_event(std::uint8_t code) noexcept
{
    switch (code) {
    case kCodeHolderInserted:
        return {Event::HolderInserted, code};
    case kCodePositive:
        return {Event::PositiveButton, code};
    case kCodeNegative:
        return {Event::NegativeButton, code};
    case kCodeCustom:
        return {Event::CustomButton, code};
    case kCodeEject:
        return {Event::EjectButton, code};
    default:
        return {Event::Unknown, code};
    }
}

std::string_view to_string(Event event) noexcept
{
    switch (event) {
    case Event::HolderInserted:
        return "holder inserted";
    case Event::PositiveButton:
        return "Positive button";
    case Event::NegativeButton:
        return "Negative button";
    case Event::CustomButton:
        return "Custom button";
    case Event::EjectButton:
        return "Eject button";
    case Event::Unknown:
        break;
    }
    return "unknown event";
}

std::optional<DeviceEvent> wait_for_event(usb::Transport& transport, std::chrono::milliseconds timeout)
{
    // Counting slices instead of reading a clock keeps the wait testable.
    std::chrono::milliseconds waited{0};
    do {
        const auto slice = std::min(kEventSlice, timeout - waited);
        const usb::Bytes data = transport.interrupt_in(kEventSize, std::max(slice, kMinWait));
        if (!data.empty()) {
            return decode_event(data.front());
        }
        waited += slice;
    } while (waited < timeout);
    return std::nullopt;
}

std::size_t drain_events(usb::Transport& transport)
{
    std::size_t drained = 0;
    while (drained < kMaxDrained && !transport.interrupt_in(kEventSize, kDrainTimeout).empty()) {
        ++drained;
    }
    return drained;
}

bool wait_for_holder_insertion(usb::Transport& transport, std::chrono::milliseconds timeout,
                               const std::function<void(const DeviceEvent&)>& on_other)
{
    std::chrono::milliseconds waited{0};
    while (waited < timeout) {
        const auto slice = std::min(kEventSlice, timeout - waited);
        const usb::Bytes data = transport.interrupt_in(kEventSize, std::max(slice, kMinWait));
        waited += slice;
        if (data.empty()) {
            continue;
        }
        const DeviceEvent event = decode_event(data.front());
        if (event.kind == Event::HolderInserted) {
            return true;
        }
        if (on_other) {
            on_other(event);
        }
    }
    return false;
}

} // namespace scan135::device
