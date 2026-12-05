#include "scan135/scanner.hpp"

#include "scan135/config/device_config.hpp"
#include "scan135/device/calibration.hpp"
#include "scan135/device/events.hpp"
#include "scan135/device/holder.hpp"
#include "scan135/device/power_on.hpp"
#include "scan135/device/scan.hpp"
#include "scan135/device_ids.hpp"
#include "scan135/error.hpp"
#include "scan135/genesys/protocol.hpp"
#include "scan135/genesys/scan_plan.hpp"
#include "scan135/usb/transport.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>
#include <vector>

namespace scan135 {

namespace {

constexpr std::chrono::milliseconds kSlotPoll{250};

/** @brief Model-file values of one scan mode. */
struct ModeSettings {
    std::vector<genesys::RegisterWrite> setup;
    device::CalibrationConstants constants;
    device::ScanOptions options;
};

auto checked(std::shared_ptr<usb::Transport> transport) -> std::shared_ptr<usb::Transport>
{
    if (!transport) {
        throw std::invalid_argument("Scanner: no transport");
    }
    return transport;
}

} // namespace

struct Scanner::Impl {
    Impl(std::shared_ptr<usb::Transport> t, config::DeviceConfig m, device::MotionTiming mt)
        : transport(checked(std::move(t))), model(std::move(m)), timing(std::move(mt)), protocol(*transport)
    {
        if (!timing.sleep) {
            throw std::invalid_argument("Scanner: MotionTiming without a sleep function");
        }
    }

    [[nodiscard]] auto mode_settings(const genesys::ScanRequest& request) const -> ModeSettings
    {
        const config::Settings mode = model.resolve(device::model_file_mode(request));
        return {device::calibration_setup_registers(mode), device::calibration_constants(mode),
                device::scan_options(mode)};
    }

    /**
     * @brief The power-on sequence again before a calibration or scan
     * (device::reinitialise(), open question C); nothing if not initialised.
     */
    void reinitialise()
    {
        static_cast<void>(
            device::reinitialise(protocol, device::make_power_on_plan(model.resolve(""), power_on_options)));
    }

    std::shared_ptr<usb::Transport> transport; // before protocol, which points to it
    config::DeviceConfig model;
    device::MotionTiming timing;
    genesys::Protocol protocol;
    device::PowerOnOptions power_on_options; ///< as last passed to initialise()
};

Scanner::Scanner(std::shared_ptr<usb::Transport> transport, config::DeviceConfig model)
    : Scanner(std::move(transport), std::move(model), device::default_motion_timing())
{
}

Scanner::Scanner(std::shared_ptr<usb::Transport> transport, config::DeviceConfig model, device::MotionTiming timing)
    : impl_(std::make_unique<Impl>(std::move(transport), std::move(model), std::move(timing)))
{
}

Scanner::Scanner(Scanner&& other) noexcept = default;
auto Scanner::operator=(Scanner&& other) noexcept -> Scanner& = default;
Scanner::~Scanner() = default;

auto Scanner::load_model(const std::filesystem::path& model_file) -> config::DeviceConfig
{
    return {config::RegistryIni::load(model_file), kPlustekVendorId, kOpticFilm135iProductId};
}

auto Scanner::initialised() -> bool
{
    return (impl_->protocol.read_register(device::kRegStatus) & device::kStatusPowerBit) != 0;
}

auto Scanner::initialise() -> bool
{
    return initialise(device::PowerOnOptions{});
}

auto Scanner::initialise(const device::PowerOnOptions& options) -> bool
{
    impl_->power_on_options = options; // also for the re-runs before calibrations and scans
    if (initialised()) {
        return false;
    }
    static_cast<void>(
        device::power_on(impl_->protocol, device::make_power_on_plan(impl_->model.resolve(""), options)));
    return true;
}

auto Scanner::holder() -> HolderPosition
{
    if (device::holder_present(impl_->protocol)) {
        return HolderPosition::Inside;
    }
    return device::holder_at_entrance(impl_->protocol) ? HolderPosition::AtEntrance : HolderPosition::None;
}

auto Scanner::load_holder(std::chrono::milliseconds timeout, const std::function<void(LoadPrompt)>& prompt,
                          const std::function<bool()>& cancelled) -> bool
{
    if (!initialised()) {
        throw ProtocolError("scanner is not initialised (call initialise() first)");
    }
    const HolderPosition start = holder();
    if (start == HolderPosition::Inside) {
        return true;
    }
    // Waits are counted, not clocked, as in device::wait_for_event(): testable.
    std::chrono::milliseconds waited{0};
    if (start == HolderPosition::AtEntrance) {
        if (prompt) {
            prompt(LoadPrompt::RemoveHolder);
        }
        while (holder() != HolderPosition::None) {
            if (waited >= timeout || (cancelled && cancelled())) {
                return false;
            }
            impl_->timing.sleep(kSlotPoll);
            waited += kSlotPoll;
        }
    }
    static_cast<void>(device::drain_events(*impl_->transport)); // the scanner keeps old events queued
    if (prompt) {
        prompt(LoadPrompt::InsertHolder);
    }
    for (;;) {
        if (waited >= timeout || (cancelled && cancelled())) {
            return false;
        }
        const auto slice = std::min(device::kEventSlice, timeout - waited);
        const bool inserted = device::wait_for_holder_insertion(*impl_->transport, slice);
        waited += slice;
        // An insertion event while the entrance sensor is clear was queued
        // before: keep waiting for a real one.
        if (inserted && device::holder_at_entrance(impl_->protocol)) {
            break;
        }
    }
    static_cast<void>(device::feed_holder(impl_->protocol, impl_->timing));
    return true;
}

void Scanner::eject_holder()
{
    static_cast<void>(device::eject_holder(impl_->protocol, impl_->timing));
}

auto Scanner::plan(const genesys::ScanRequest& request) -> genesys::ScanPlan
{
    return genesys::plan_scan(request);
}

auto Scanner::channels(const genesys::ScanRequest& request) -> std::size_t
{
    return device::scan_channels(plan(request));
}

auto Scanner::calibrate(const genesys::ScanRequest& mode) -> device::CalibrationResult
{
    const ModeSettings settings = impl_->mode_settings(mode);
    impl_->reinitialise();
    return device::calibrate(impl_->protocol, settings.setup, settings.constants, mode, impl_->timing);
}

auto Scanner::scan(const genesys::ScanRequest& request, const device::LineSink& sink) -> device::ScanReport
{
    const genesys::ScanPlan scan_plan = plan(request);
    const ModeSettings settings = impl_->mode_settings(request);
    impl_->reinitialise();
    return device::scan(impl_->protocol, settings.setup, settings.constants, scan_plan, settings.options,
                        impl_->timing, sink);
}

auto Scanner::scan(const genesys::ScanRequest& request, const device::CalibrationResult& calibration,
                   const device::LineSink& sink) -> device::ScanReport
{
    const genesys::ScanPlan scan_plan = plan(request);
    const ModeSettings settings = impl_->mode_settings(request);
    const genesys::ScanRequest& c = calibration.mode;
    if (c.dpi == request.dpi && c.film == request.film && c.infrared == request.infrared) {
        impl_->reinitialise(); // otherwise device::scan() refuses before any device access
    }
    return device::scan(impl_->protocol, settings.setup, settings.constants, calibration, scan_plan,
                        settings.options, impl_->timing, sink);
}

auto Scanner::wait_for_event(std::chrono::milliseconds timeout, const std::function<bool()>& cancelled)
    -> std::optional<device::DeviceEvent>
{
    return device::wait_for_event(*impl_->transport, timeout, cancelled);
}

auto Scanner::protocol() noexcept -> genesys::Protocol&
{
    return impl_->protocol;
}

auto Scanner::transport() noexcept -> usb::Transport&
{
    return *impl_->transport;
}

auto Scanner::model() const noexcept -> const config::DeviceConfig&
{
    return impl_->model;
}

auto Scanner::timing() const noexcept -> const device::MotionTiming&
{
    return impl_->timing;
}

} // namespace scan135
