#ifndef SCAN135_DEVICE_HOLDER_HPP
#define SCAN135_DEVICE_HOLDER_HPP

#include "scan135/genesys/protocol.hpp"

#include <chrono>
#include <cstdint>
#include <functional>

/// Film holder handling: feeding an inserted holder to the scan start position
/// and ejecting it again (NOTES.md, "Observed sequence", step 3, and the
/// recording02/03 holder captures, which all show the same moves).
///
/// Both functions move the motor. They only work after power_on().
namespace scan135::device {

/// Motor moves in motor steps (3600 per inch), as programmed by the Windows driver.
inline constexpr std::uint32_t kFeedForwardSteps = 0x001A22; ///< 6690 steps = 47.2 mm
inline constexpr std::uint32_t kFeedReverseLimit = 0x011742; ///< back until the home sensor
inline constexpr std::uint32_t kEjectSteps = 0x000C12;       ///< 3090 steps = 21.8 mm

/// Registers involved (SANE GL124 names where known).
inline constexpr std::uint16_t kRegMotorControl = 0x02; ///< MTRPWR 0x10, FASTFWD 0x08, MTRREV 0x04
inline constexpr std::uint16_t kRegStartMotor = 0x0F;
inline constexpr std::uint16_t kRegFeedSteps = 0x3D; ///< 0x3D..0x3F, big endian (FEEDL)
inline constexpr std::uint16_t kRegDataPending = 0x100;

inline constexpr std::uint8_t kMotorPower = 0x10;
inline constexpr std::uint8_t kStatusMotorEnabled = 0x01; ///< 0x101 MOTORENB
inline constexpr std::uint8_t kStatusFeedFinished = 0x20; ///< 0x101 FEEDFSH

/// Waiting during motor moves. `sleep` is called between status polls and
/// for the settle delay; tests pass a fake.
struct MotionTiming {
    std::function<void(std::chrono::milliseconds)> sleep;
    std::chrono::milliseconds poll_interval{15};    ///< Windows driver: ~15 ms
    std::chrono::milliseconds settle_delay{500};    ///< INI LoaderDelayTime
    std::chrono::milliseconds move_timeout{10'000}; ///< the longest recorded move took 1.6 s
    std::chrono::milliseconds start_timeout{300};   ///< MOTORENB must appear within this
};

/// MotionTiming that really sleeps (std::this_thread::sleep_for).
[[nodiscard]] MotionTiming default_motion_timing();

/// True if a film holder is in the slot (GPIO 0x31 bit 3 clear).
[[nodiscard]] bool holder_present(genesys::Protocol& protocol);

/// Result of a holder move.
struct HolderReport {
    std::uint8_t status{}; ///< 0x101 after the move (0xD8 = holder at the home sensor)
};

/// Pulls an inserted holder in: forward 6690 steps, then backwards until the
/// home sensor stops the motor, so the holder head sits at the scan start.
/// Leaves the GPIOs as the Windows driver does with a holder inside.
///
/// Throws ProtocolError if the scanner is not initialised, no holder is in
/// the slot, the motor is already running, or a move does not start or end
/// in time (the motor is then switched off).
HolderReport feed_holder(genesys::Protocol& protocol, const MotionTiming& timing);

/// Pushes the holder out: 3090 steps with register 0x09 = 0x08 during the move
/// (probably the direction; 0x02 is the same as for the forward feed). Same
/// errors as feed_holder().
HolderReport eject_holder(genesys::Protocol& protocol, const MotionTiming& timing);

} // namespace scan135::device

#endif // SCAN135_DEVICE_HOLDER_HPP
