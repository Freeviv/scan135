#ifndef SCAN135_DEVICE_HOLDER_HPP
#define SCAN135_DEVICE_HOLDER_HPP

#include "scan135/genesys/protocol.hpp"

#include <chrono>
#include <cstdint>
#include <functional>

/**
 * @file
 * @brief Film holder handling: feed an inserted holder to the scan start, eject it again.
 *
 * NOTES.md, "Observed sequence", step 3, and the recording02/03 holder
 * captures, which all show the same moves. The moves only work after power_on().
 */

namespace scan135::device {

// Motor moves in motor steps (3600 per inch), as programmed by the Windows driver.
inline constexpr std::uint32_t kFeedForwardSteps = 0x001A22; ///< feed, forward part: 6690 steps = 47.2 mm
inline constexpr std::uint32_t kFeedReverseLimit = 0x011742; ///< feed, backward part: until the home sensor
inline constexpr std::uint32_t kEjectSteps = 0x000C12;       ///< eject: 3090 steps = 21.8 mm

// Registers involved (SANE GL124 names where known).
inline constexpr std::uint16_t kRegMotorControl = 0x02; ///< MTRPWR 0x10, FASTFWD 0x08, MTRREV 0x04
inline constexpr std::uint16_t kRegStartMotor = 0x0F;   ///< write 1 to start a move or scan
inline constexpr std::uint16_t kRegFeedSteps = 0x3D; ///< 0x3D..0x3F, big endian (FEEDL)
inline constexpr std::uint16_t kRegDataPending =
    0x100; ///< has a "data pending" bit; read before moves, as the Windows driver does

inline constexpr std::uint8_t kMotorPower = 0x10;         ///< 0x02 MTRPWR
inline constexpr std::uint8_t kStatusMotorEnabled = 0x01; ///< 0x101 MOTORENB
inline constexpr std::uint8_t kStatusFeedFinished = 0x20; ///< 0x101 FEEDFSH
/**
 * @brief 0x101 bit 3: a holder is at the slot entrance.
 *
 * SANE: HOMESNR; INI LoaderSensorReg = 0x101,0x08. Set while a holder is pushed
 * in (the insertion event fires on it), after the feed (holder head at the
 * sensor) and after an eject until it is pulled out.
 */
inline constexpr std::uint8_t kStatusLoaderSensor = 0x08;

/** @brief Waits and timeouts of motor moves. */
struct MotionTiming {
    /** @brief Called between status polls and for the settle delay; tests pass a fake. */
    std::function<void(std::chrono::milliseconds)> sleep;
    std::chrono::milliseconds poll_interval{15};    ///< Windows driver: ~15 ms
    std::chrono::milliseconds settle_delay{500};    ///< INI LoaderDelayTime
    std::chrono::milliseconds move_timeout{10'000}; ///< the longest recorded move took 1.6 s
    std::chrono::milliseconds start_timeout{300};   ///< MOTORENB must appear within this
    /**
     * @brief Return of the holder after a scan (AGOHOME).
     *
     * recording01: more than 10 s after a 10 inch scan; generous, as it depends
     * on the scan length.
     */
    std::chrono::milliseconds home_timeout{60'000};
};

/** @return MotionTiming that really sleeps (std::this_thread::sleep_for). */
[[nodiscard]] auto default_motion_timing() -> MotionTiming;

/**
 * @brief Whether a film holder is fully inside (GPIO 0x31 bit 3 clear).
 *
 * While a holder is only pushed into the slot entrance this is still false;
 * see kStatusLoaderSensor.
 * @param protocol The scanner.
 * @return true if a holder is inside.
 */
[[nodiscard]] auto holder_present(genesys::Protocol& protocol) -> bool;

/**
 * @param protocol The scanner.
 * @return true if the loader sensor (0x101 bit 3) sees a holder at the slot entrance.
 */
[[nodiscard]] auto holder_at_entrance(genesys::Protocol& protocol) -> bool;

/** @brief Result of a holder move. */
struct HolderReport {
    std::uint8_t status{}; ///< 0x101 after the move (0xD8 = holder at the home sensor)
};

/**
 * @brief Pulls an inserted holder in, so its head sits at the scan start.
 *
 * Forward 6690 steps, then backwards until the home sensor stops the motor.
 * Leaves the GPIOs as the Windows driver does with a holder inside. Call it
 * right after the insertion event (wait_for_holder_insertion()), while the user
 * still pushes the holder: the rollers only catch it then. It waits
 * MotionTiming::settle_delay first, as the Windows driver does.
 * @param protocol The scanner, initialised.
 * @param timing Waits and timeouts.
 * @return The status after the move.
 * @throws ProtocolError if the scanner is not initialised, the loader sensor
 *         sees no holder (before or after the settle delay), the motor is
 *         already running, or a move does not start or end in time (the motor
 *         is then switched off).
 */
auto feed_holder(genesys::Protocol& protocol, const MotionTiming& timing) -> HolderReport;

/**
 * @brief Waits until the holder is home after a scan (the scan sets AGOHOME).
 *
 * Home means: the motor has stopped (0x101 MOTORENB clear) with FEEDFSH set,
 * status 0xF8 as in every recording. Returns at once if that is already so.
 * @param protocol The scanner.
 * @param timing Waits and timeouts (MotionTiming::home_timeout).
 * @return The status once home.
 * @throws ProtocolError if the motor stops with FEEDFSH clear (the return
 *         ended early, e.g. 0xD8 after a full-holder 7200 dpi scan whose clocks
 *         were switched during the return), or, after switching the motor off,
 *         if it still runs after MotionTiming::home_timeout.
 */
auto wait_for_holder_home(genesys::Protocol& protocol, const MotionTiming& timing) -> HolderReport;

/**
 * @brief Pushes the holder out at the front.
 *
 * 3090 steps with register 0x09 = 0x08 during the move (probably the
 * direction; 0x02 is the same as for the forward feed).
 * @param protocol The scanner, initialised.
 * @param timing Waits and timeouts.
 * @return The status after the move.
 * @throws ProtocolError as feed_holder(), except that it needs a holder fully
 *         inside (holder_present()).
 */
auto eject_holder(genesys::Protocol& protocol, const MotionTiming& timing) -> HolderReport;

} // namespace scan135::device

#endif // SCAN135_DEVICE_HOLDER_HPP
