#ifndef SCAN135_DEVICE_EVENTS_HPP
#define SCAN135_DEVICE_EVENTS_HPP

#include "scan135/usb/transport.hpp"

#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <string_view>

/**
 * @file
 * @brief Events of the interrupt endpoint 0x83.
 *
 * One byte per event, sent on press or insertion, no release events (NOTES.md,
 * "Interrupt endpoint 0x83"; the codes match the model file's
 * ButtonID="8,32,64,4,68").
 */

namespace scan135::device {

/** @brief Kinds of events. */
enum class Event : std::uint8_t {
    HolderInserted, ///< 0x08: holder sensor triggered; the host must start the feed
    PositiveButton, ///< 0x20
    NegativeButton, ///< 0x40
    CustomButton,   ///< 0x04
    EjectButton,    ///< 0x44
    Unknown,        ///< any other code
};

/** @brief One event as received. */
struct DeviceEvent {
    Event kind{Event::Unknown}; ///< what happened
    std::uint8_t code{};        ///< the raw event byte
};

/**
 * @brief Decodes an event byte.
 * @param code The byte from the interrupt endpoint.
 * @return The event; Unknown for codes not listed in Event.
 */
[[nodiscard]] auto decode_event(std::uint8_t code) noexcept -> DeviceEvent;

/**
 * @param event An event kind.
 * @return A short English name, e.g. "holder inserted".
 */
[[nodiscard]] auto to_string(Event event) noexcept -> std::string_view;

inline constexpr std::chrono::milliseconds kEventSlice{250}; ///< length of one interrupt wait; longer waits are split

/**
 * @brief Waits for the next event.
 *
 * Empty transfers are ignored, a transfer with several bytes yields its first.
 * @param transport The scanner's transport.
 * @param timeout How long to wait (at least one read is made).
 * @return The event, std::nullopt on timeout.
 */
[[nodiscard]] auto wait_for_event(usb::Transport& transport, std::chrono::milliseconds timeout)
    -> std::optional<DeviceEvent>;

/**
 * @brief Discards events that are already queued.
 *
 * The scanner keeps an insertion event until the host reads it, possibly from
 * before the program started. Each read waits 50 ms, longer than the
 * endpoint's 16 ms polling interval.
 * @param transport The scanner's transport.
 * @return How many events were discarded.
 */
auto drain_events(usb::Transport& transport) -> std::size_t;

/**
 * @brief Waits for a holder insertion event.
 * @param transport The scanner's transport.
 * @param timeout How long to wait.
 * @param on_other Receives other events (optional); otherwise they are ignored.
 * @return true on an insertion event, false on timeout.
 */
[[nodiscard]] auto wait_for_holder_insertion(usb::Transport& transport, std::chrono::milliseconds timeout,
                                             const std::function<void(const DeviceEvent&)>& on_other = {}) -> bool;

} // namespace scan135::device

#endif // SCAN135_DEVICE_EVENTS_HPP
