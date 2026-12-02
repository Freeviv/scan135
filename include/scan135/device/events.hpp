#ifndef SCAN135_DEVICE_EVENTS_HPP
#define SCAN135_DEVICE_EVENTS_HPP

#include "scan135/usb/transport.hpp"

#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <string_view>

/// Events of the interrupt endpoint 0x83: one byte per event, sent on press
/// or insertion, no release events (NOTES.md, "Interrupt endpoint 0x83";
/// the codes match the model file's ButtonID="8,32,64,4,68").
namespace scan135::device {

enum class Event : std::uint8_t {
    HolderInserted, ///< 0x08: holder sensor triggered; the host must start the feed
    PositiveButton, ///< 0x20
    NegativeButton, ///< 0x40
    CustomButton,   ///< 0x04
    EjectButton,    ///< 0x44
    Unknown,
};

struct DeviceEvent {
    Event kind{Event::Unknown};
    std::uint8_t code{};
};

[[nodiscard]] auto decode_event(std::uint8_t code) noexcept -> DeviceEvent;
[[nodiscard]] auto to_string(Event event) noexcept -> std::string_view;

/// Length of one interrupt wait; long waits are split into slices of this.
inline constexpr std::chrono::milliseconds kEventSlice{250};

/// Waits up to `timeout` for the next event; std::nullopt on timeout.
/// Empty transfers are ignored, a transfer with several bytes yields its first.
[[nodiscard]] auto wait_for_event(usb::Transport& transport, std::chrono::milliseconds timeout)
    -> std::optional<DeviceEvent>;

/// Discards events that are already queued (e.g. from before the program
/// started; the scanner keeps an insertion event until the host reads it).
/// Each read waits 50 ms, longer than the endpoint's 16 ms polling interval.
/// Returns how many were discarded.
auto drain_events(usb::Transport& transport) -> std::size_t;

/// Waits up to `timeout` for a holder insertion. Other events are passed to
/// `on_other` (if set) and otherwise ignored. Returns false on timeout.
[[nodiscard]] auto wait_for_holder_insertion(usb::Transport& transport, std::chrono::milliseconds timeout,
                                             const std::function<void(const DeviceEvent&)>& on_other = {}) -> bool;

} // namespace scan135::device

#endif // SCAN135_DEVICE_EVENTS_HPP
