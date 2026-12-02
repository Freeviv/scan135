#include "scan135/device/holder.hpp"

#include "scan135/device/power_on.hpp"
#include "scan135/error.hpp"
#include "scan135/genesys/scan_plan.hpp"
#include "scan135/util/text.hpp"

#include <thread>
#include <vector>

namespace scan135::device {

namespace {

using genesys::RegisterWrite;

constexpr std::uint8_t kMotorFastForward = 0x18; // MTRPWR | FASTFWD
constexpr std::uint8_t kMotorFastReverse = 0x1C; // MTRPWR | FASTFWD | MTRREV
constexpr std::uint8_t kStartValue = 0x01;

constexpr std::uint16_t kRegEjectControl = 0x09;
constexpr std::uint8_t kEjectBit = 0x08;
constexpr std::uint8_t kEjectOff = 0x00;

constexpr std::uint16_t kRegGpioOutputs = 0x32;
constexpr std::uint8_t kLoaderGpioBit = 0x02; // INI LoaderHomeSensorReg = 0x32,0x02
constexpr std::uint16_t kRegGpioDirection = 0x36;
constexpr std::uint16_t kRegGpioEnable = 0x33;
constexpr std::uint16_t kRegGpio3A = 0x3A;
constexpr std::uint8_t kGpioDirectionValue = 0xFC;
constexpr std::uint8_t kGpioEnableIdle = 0x8E;   // no holder
constexpr std::uint8_t kGpioEnableHolder = 0x0E; // holder inside

constexpr unsigned kFastTableFirst = 3;
constexpr unsigned kFastTableSecond = 4;

constexpr auto byte_of(std::uint32_t value, unsigned shift) noexcept -> std::uint8_t
{
    return static_cast<std::uint8_t>((value >> shift) & 0xFFU);
}

void add_steps(std::vector<RegisterWrite>& writes, std::uint32_t steps)
{
    writes.push_back({kRegFeedSteps, byte_of(steps, 16)});
    writes.push_back({kRegFeedSteps + 1, byte_of(steps, 8)});
    writes.push_back({kRegFeedSteps + 2, byte_of(steps, 0)});
}

/** @brief The first move after holder insertion: only direction and distance. */
auto short_move_setup(std::uint8_t motor, std::uint32_t steps) -> std::vector<RegisterWrite>
{
    std::vector<RegisterWrite> writes{{kRegMotorControl, motor}, {0xAE, 0x00}, {0xAF, 0xFF}};
    add_steps(writes, steps);
    return writes;
}

/**
 * @brief Later moves: the Windows driver rewrites its copy of the motor registers.
 * 0x7E/0x7F are the model file defaults, 0x90..0x92 the value every mode
 * section of the model file sets.
 */
auto full_move_setup(std::uint8_t motor, std::uint32_t steps) -> std::vector<RegisterWrite>
{
    std::vector<RegisterWrite> writes{{0x1C, 0x00}, {kRegMotorControl, motor}};
    add_steps(writes, steps);
    const std::vector<RegisterWrite> rest{{0x7D, 0x00}, {0x7E, 0x75}, {0x7F, 0x30}, {0x8A, 0x00}, {0x8B, 0x00},
                                          {0x8C, 0x00}, {0x8D, 0x00}, {0x8E, 0x00}, {0x8F, 0x00}, {0x90, 0x00},
                                          {0x91, 0x2A}, {0x92, 0xF8}, {0xAE, 0x00}, {0xAF, 0xFF}};
    writes.insert(writes.end(), rest.begin(), rest.end());
    return writes;
}

/**
 * @brief Switches the motor power off (SANE gl124 stop: clear MTRPWR). Best effort:
 * used while another error is already being reported.
 */
void stop_motor(genesys::Protocol& protocol) noexcept
{
    try {
        const std::uint8_t control = protocol.read_register(kRegMotorControl);
        protocol.write_register(kRegMotorControl, static_cast<std::uint8_t>(control & ~unsigned{kMotorPower}));
    }
    catch (...) { // NOLINT(bugprone-empty-catch): the original error matters more
    }
}

/** @brief Polls 0x101 until the motor has started (MOTORENB set) and stopped again. */
auto wait_for_motor(genesys::Protocol& protocol, const MotionTiming& timing) -> std::uint8_t
{
    bool started = false;
    std::chrono::milliseconds elapsed{0};
    while (true) {
        const std::uint8_t status = protocol.read_register(kRegStatus);
        if ((status & kStatusMotorEnabled) != 0) {
            started = true;
        }
        else if (started) {
            return status;
        }
        else if (elapsed >= timing.start_timeout) {
            stop_motor(protocol);
            throw ProtocolError("motor move did not start");
        }
        if (elapsed >= timing.move_timeout) {
            stop_motor(protocol);
            throw ProtocolError("motor move did not finish in time; motor switched off");
        }
        timing.sleep(timing.poll_interval);
        elapsed += timing.poll_interval;
    }
}

auto move(genesys::Protocol& protocol, const std::vector<RegisterWrite>& setup, const MotionTiming& timing)
    -> std::uint8_t
{
    protocol.write_registers(setup);
    const usb::Bytes table = genesys::slope_table_bytes(genesys::holder_move_slope_table());
    protocol.ahb_write(genesys::slope_table_address(kFastTableFirst), table);
    protocol.ahb_write(genesys::slope_table_address(kFastTableSecond), table);
    protocol.write_register(kRegStartMotor, kStartValue);
    return wait_for_motor(protocol, timing);
}

/** @brief Throws unless the scanner is powered up and the motor idle. Returns the status. */
auto check_ready(genesys::Protocol& protocol) -> std::uint8_t
{
    const std::uint8_t status = protocol.read_register(kRegStatus);
    if ((status & kStatusPowerBit) == 0) {
        throw ProtocolError("scanner is not initialised (run the power-on sequence first)");
    }
    if ((status & kStatusMotorEnabled) != 0) {
        throw ProtocolError("motor is already running");
    }
    return status;
}

/** @brief check_ready() plus: a holder is at the slot entrance (loader sensor). */
void check_ready_to_feed(genesys::Protocol& protocol)
{
    if ((check_ready(protocol) & kStatusLoaderSensor) == 0) {
        throw ProtocolError("no film holder at the slot entrance");
    }
}

void require_holder_inside(genesys::Protocol& protocol)
{
    if (!holder_present(protocol)) {
        throw ProtocolError("no film holder in the scanner");
    }
}

void set_gpio_bits(genesys::Protocol& protocol, std::uint8_t bits)
{
    protocol.write_register(kRegGpioOutputs, static_cast<std::uint8_t>(protocol.read_register(kRegGpioOutputs) | bits));
}

void clear_gpio_bits(genesys::Protocol& protocol, std::uint8_t bits)
{
    protocol.write_register(kRegGpioOutputs,
                            static_cast<std::uint8_t>(protocol.read_register(kRegGpioOutputs) & ~unsigned{bits}));
}

} // namespace

auto default_motion_timing() -> MotionTiming
{
    MotionTiming timing;
    timing.sleep = [](std::chrono::milliseconds duration) { std::this_thread::sleep_for(duration); };
    return timing;
}

auto holder_present(genesys::Protocol& protocol) -> bool
{
    return (protocol.read_register(kRegGpioInputs) & kGpioHolderAbsent) == 0;
}

auto holder_at_entrance(genesys::Protocol& protocol) -> bool
{
    return (protocol.read_register(kRegStatus) & kStatusLoaderSensor) != 0;
}

auto feed_holder(genesys::Protocol& protocol, const MotionTiming& timing) -> HolderReport
{
    // As the Windows driver: status before and after the settle delay, never 0x31
    // (it only reports the holder once it is fully inside).
    check_ready_to_feed(protocol);
    timing.sleep(timing.settle_delay);
    check_ready_to_feed(protocol);

    clear_gpio_bits(protocol, kLoaderGpioBit);
    static_cast<void>(protocol.read_register(kRegDataPending));
    check_ready_to_feed(protocol);

    static_cast<void>(move(protocol, short_move_setup(kMotorFastForward, kFeedForwardSteps), timing));
    HolderReport report;
    report.status = move(protocol, full_move_setup(kMotorFastReverse, kFeedReverseLimit), timing);

    protocol.write_register(kRegGpioDirection, kGpioDirectionValue);
    protocol.write_register(kRegGpio3A, 0x00);
    protocol.write_register(kRegGpioDirection, kGpioDirectionValue);
    protocol.write_register(kRegGpioEnable, kGpioEnableHolder);
    return report;
}

auto wait_for_holder_home(genesys::Protocol& protocol, const MotionTiming& timing) -> HolderReport
{
    for (std::chrono::milliseconds elapsed{0};; elapsed += timing.poll_interval) {
        const std::uint8_t status = protocol.read_register(kRegStatus);
        if ((status & kStatusMotorEnabled) == 0) {
            if ((status & kStatusFeedFinished) == 0) {
                throw ProtocolError("the holder stopped before reaching home (status 0x" + util::to_hex(status, 2) +
                                    ", FEEDFSH clear); it may stick out at the back");
            }
            return HolderReport{status};
        }
        if (elapsed >= timing.home_timeout) {
            stop_motor(protocol);
            throw ProtocolError("the holder did not return home in time; motor switched off");
        }
        timing.sleep(timing.poll_interval);
    }
}

auto eject_holder(genesys::Protocol& protocol, const MotionTiming& timing) -> HolderReport
{
    require_holder_inside(protocol);
    static_cast<void>(protocol.read_register(kRegDataPending));
    timing.sleep(timing.settle_delay);

    clear_gpio_bits(protocol, kLoaderGpioBit);
    static_cast<void>(check_ready(protocol));
    protocol.write_register(kRegGpioDirection, kGpioDirectionValue);
    protocol.write_register(kRegGpioEnable, kGpioEnableIdle);
    set_gpio_bits(protocol, kLoaderGpioBit);
    static_cast<void>(check_ready(protocol));

    protocol.write_register(kRegEjectControl, kEjectBit);
    HolderReport report;
    try {
        report.status = move(protocol, full_move_setup(kMotorFastForward, kEjectSteps), timing);
    }
    catch (...) {
        try {
            protocol.write_register(kRegEjectControl, kEjectOff);
        }
        catch (...) { // NOLINT(bugprone-empty-catch): report the original error
        }
        throw;
    }
    protocol.write_register(kRegEjectControl, kEjectOff);
    return report;
}

} // namespace scan135::device
