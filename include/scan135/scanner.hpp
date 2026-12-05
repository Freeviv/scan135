#ifndef SCAN135_SCANNER_HPP
#define SCAN135_SCANNER_HPP

#include "scan135/device/line_sink.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>

/**
 * @file
 * @brief High-level access to one 135i (docs/library.md).
 *
 * The types in the signatures are only declared here. Include what you use:
 * genesys/scan_plan.hpp (ScanRequest, ScanPlan), device/scan.hpp (ScanReport),
 * device/calibration.hpp (CalibrationResult), device/events.hpp (DeviceEvent),
 * device/holder.hpp (MotionTiming), config/device_config.hpp (DeviceConfig).
 */

namespace scan135::usb {
class Transport;
} // namespace scan135::usb

namespace scan135::config {
class DeviceConfig;
} // namespace scan135::config

namespace scan135::genesys {
class Protocol;
struct ScanRequest;
struct ScanPlan;
} // namespace scan135::genesys

namespace scan135::device {
struct MotionTiming;
struct PowerOnOptions;
struct CalibrationResult;
struct ScanReport;
struct DeviceEvent;
} // namespace scan135::device

namespace scan135 {

/** @brief Where a film holder is, from the two holder sensors. */
enum class HolderPosition : std::uint8_t {
    None,       ///< slot empty
    AtEntrance, ///< in the slot, not fed (pushed in, resting, or ejected and not pulled out)
    Inside,     ///< fed in, ready to scan
};

/** @brief What Scanner::load_holder() needs the user to do, e.g. to show a message. */
enum class LoadPrompt : std::uint8_t {
    RemoveHolder, ///< a holder rests in the slot: it cannot be fed, pull it out first
    InsertHolder, ///< push the holder into the slot until the scanner takes it
};

/**
 * @brief One 135i: owns the USB transport and the model file, and combines the
 *        device:: steps into the operations an application needs.
 *
 * The device:: functions stay available for finer control through protocol()
 * and transport(). Not thread-safe: use a Scanner from one thread at a time.
 * All calls block until the device operation has finished. A moved-from
 * Scanner may only be destroyed or assigned to.
 */
class Scanner {
public:
    /**
     * @brief Takes an open transport and the scanner's model file, with real waits.
     *
     * The transport is shared: a std::unique_ptr passes ownership over, a
     * std::shared_ptr lets the caller keep a reference (e.g. a transport
     * implemented in another language whose object must stay owned there).
     * The transport then lives as long as its last owner.
     * @param transport usb::LibusbTransport::open() or a test double; must not be null.
     * @param model The model file, e.g. from load_model().
     * @throws std::invalid_argument for a null transport.
     */
    Scanner(std::shared_ptr<usb::Transport> transport, config::DeviceConfig model);

    /**
     * @brief As above, with the waits and timeouts of motor moves given.
     * @param transport usb::LibusbTransport::open() or a test double; must not be null.
     * @param model The model file, e.g. from load_model().
     * @param timing Waits and timeouts; tests pass one with a fake sleep.
     * @throws std::invalid_argument for a null transport or a timing without sleep function.
     */
    Scanner(std::shared_ptr<usb::Transport> transport, config::DeviceConfig model, device::MotionTiming timing);

    Scanner(const Scanner&) = delete;                    ///< not copyable
    auto operator=(const Scanner&) -> Scanner& = delete; ///< not copyable
    /**
     * @brief Takes over the connection.
     * @param other Left empty: it may only be destroyed or assigned to.
     */
    Scanner(Scanner&& other) noexcept;
    /**
     * @brief Takes over the connection; the previous one is closed.
     * @param other Left empty: it may only be destroyed or assigned to.
     * @return This scanner.
     */
    auto operator=(Scanner&& other) noexcept -> Scanner&;
    ~Scanner(); ///< closes the connection

    /**
     * @brief Loads the 135i's model file Scanapi_07b3_1436.ini (from the Windows driver).
     * @param model_file Path of the file.
     * @return The model, for the constructor.
     * @throws ConfigError if it is missing, malformed or for another device.
     */
    [[nodiscard]] static auto load_model(const std::filesystem::path& model_file) -> config::DeviceConfig;

    /** @name Power-on */
    /** @brief @{ */

    /** @return true once the power-on sequence ran since the scanner was switched on. */
    [[nodiscard]] auto initialised() -> bool;

    /**
     * @brief Runs the power-on sequence (device::power_on()) unless the scanner is initialised.
     *
     * No motor movement. Uses the newer Windows driver's register set.
     * @return true if it ran, false if the scanner was initialised already.
     */
    auto initialise() -> bool;

    /**
     * @brief As initialise(), with the power-on options given.
     * @param options Choices of the power-on sequence.
     * @return true if it ran.
     */
    auto initialise(const device::PowerOnOptions& options) -> bool;
    /** @brief @} */

    /** @name Film holder */
    /** @brief @{ */

    /** @return where the holder is, from the entrance and the inside sensor. */
    [[nodiscard]] auto holder() -> HolderPosition;

    /**
     * @brief Gets a holder in; moves the motor.
     *
     * Returns at once if a holder is inside already. Otherwise a holder resting in
     * the slot has to be pulled out first (it cannot be fed), then the function
     * waits for one to be pushed in and feeds it while it is being pushed: the
     * rollers catch it only then. Old queued insertion events are ignored.
     *
     * @param timeout How long to wait for the user in total.
     * @param prompt Called when the user has to act (optional).
     * @param cancelled Asked at least every 250 ms while waiting for the user
     *        (optional); true ends the wait as a timeout would. The feed itself,
     *        once started, is not interrupted.
     * @return true if a holder is inside, false if nothing happened within
     *         @p timeout or the wait was cancelled. Nothing has moved then.
     * @throws ProtocolError if the scanner is not initialised or the feed fails.
     */
    auto load_holder(std::chrono::milliseconds timeout, const std::function<void(LoadPrompt)>& prompt = {},
                     const std::function<bool()>& cancelled = {}) -> bool;

    /**
     * @brief Pushes the holder out at the front; moves the motor.
     * @throws ProtocolError without a holder inside or if the move fails.
     */
    void eject_holder();
    /** @brief @} */

    /** @name Calibration and scan */
    /** @brief @{ */

    /**
     * @brief The plan of a request, without device access.
     * @param request What to scan.
     * @return Output width (geometry.output_pixels), raw line count etc.
     * @throws std::invalid_argument for an unsupported request.
     */
    [[nodiscard]] static auto plan(const genesys::ScanRequest& request) -> genesys::ScanPlan;

    /**
     * @param request What to scan.
     * @return Samples per pixel the scan delivers: 3 (R,G,B) or 4 (R,G,B,IR).
     * @throws std::invalid_argument for an unsupported request.
     */
    [[nodiscard]] static auto channels(const genesys::ScanRequest& request) -> std::size_t;

    /**
     * @brief Calibrates for a mode, lamp only; no holder needed, no motor movement.
     *
     * Runs the power-on sequence again first (device::reinitialise()): a
     * calibration after some scans hangs otherwise. The scan() overloads do the same.
     * @param mode Resolution, film and IR setting (ScanRequest::lines is not used).
     * @return The calibration; scan() can reuse it in the same mode.
     * @throws ConfigError if the model file lacks the mode, ProtocolError on device errors.
     */
    auto calibrate(const genesys::ScanRequest& mode) -> device::CalibrationResult;

    /**
     * @brief Calibrates and scans @p request.lines lines from the holder head.
     *
     * Needs a holder inside; it is home again when the function returns.
     * @param request What to scan.
     * @param sink Receives every output line as it arrives; runs inside the USB read loop.
     *        It may throw to abort the scan: the scan is ended, lamp off, clocks and
     *        GPIOs restored, and the exception propagates unchanged at once. The
     *        scanner then drives the holder home by itself, within seconds
     *        (docs/library.md, "Stopping a scan").
     * @return Calibration, line counts and status values.
     * @throws std::invalid_argument for an unsupported request (before device access),
     *         ProtocolError on device errors and timeouts.
     */
    auto scan(const genesys::ScanRequest& request, const device::LineSink& sink) -> device::ScanReport;

    /**
     * @brief Scans with an earlier calibration of the same mode instead of a new one.
     * @param request What to scan.
     * @param calibration From calibrate() or a previous ScanReport::calibration.
     * @param sink Receives every output line as it arrives.
     * @return As scan() above; ScanReport::calibration is @p calibration.
     * @throws std::invalid_argument, before device access, if @p calibration is of another mode.
     */
    auto scan(const genesys::ScanRequest& request, const device::CalibrationResult& calibration,
              const device::LineSink& sink) -> device::ScanReport;
    /** @brief @} */

    /**
     * @brief Waits for the next button press or holder insertion.
     * @param timeout How long to wait.
     * @param cancelled Asked at least every 250 ms (optional); true ends the wait.
     * @return The event, or std::nullopt after @p timeout or when cancelled.
     */
    [[nodiscard]] auto wait_for_event(std::chrono::milliseconds timeout, const std::function<bool()>& cancelled = {})
        -> std::optional<device::DeviceEvent>;

    /** @name Lower layers */
    /** @brief @{ */
    /** @return The register and bulk protocol, for the device:: functions. */
    [[nodiscard]] auto protocol() noexcept -> genesys::Protocol&;
    /** @return The USB transport, e.g. for device::wait_for_event(). */
    [[nodiscard]] auto transport() noexcept -> usb::Transport&;
    /** @return The model file. */
    [[nodiscard]] auto model() const noexcept -> const config::DeviceConfig&;
    /** @return The waits and timeouts of motor moves. */
    [[nodiscard]] auto timing() const noexcept -> const device::MotionTiming&;
    /** @brief @} */

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace scan135

#endif // SCAN135_SCANNER_HPP
