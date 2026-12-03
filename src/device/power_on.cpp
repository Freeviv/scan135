#include "scan135/device/power_on.hpp"

#include "scan135/error.hpp"

#include <cstdint>

namespace scan135::device {

namespace {

using genesys::RegisterWrite;

constexpr std::uint16_t kHighBankStart = 0x100;

constexpr std::uint16_t kRegLampControl = 0x03; // bit 4 LAMPPWR
constexpr std::uint16_t kRegClockControl = 0x0B;
constexpr std::uint8_t kClockPulseBit = 0x08;
constexpr std::uint16_t kRegClockSelect = 0x13;
constexpr std::uint16_t kRegChipInfo = 0x37; // read by the Windows driver; meaning unknown
constexpr std::uint16_t kRegGpioOutputs = 0x32;
constexpr std::uint16_t kRegGpioEnable = 0x33;
constexpr std::uint16_t kRegGpioDirection = 0x36;

constexpr std::uint16_t kRegAfeAddress = 0x51; // INI AfeWriteReg
constexpr std::uint16_t kRegAfeDataHigh = 0x5D;
constexpr std::uint16_t kRegAfeDataLow = 0x5E;

// Values as programmed by the Windows driver in every recording.
constexpr std::uint8_t k8cIndexClock1 = 0x10;
constexpr std::uint8_t k8cIndexClock2 = 0x13;
constexpr std::uint8_t k8cClockIdle = 0x0D;
constexpr std::uint8_t kClockSelectValue = 0x0F;
constexpr std::uint8_t kLampPulse = 0x10;
constexpr std::uint8_t kLampOff = 0x00;
constexpr std::uint8_t kStandbyBit = 0x80;         // INI StandbyReg = 0x31,0x80
constexpr std::uint8_t kLoaderGpioBit = 0x02;      // INI LoaderHomeSensorReg = 0x32,0x02
constexpr std::uint8_t kLoaderInterruptBit = 0x01; // INI LoaderInterruptReg = 0x32,0x01,1
constexpr std::uint8_t kGpioDirectionValue = 0xFC;
constexpr std::uint8_t kGpioEnableValue = 0x8E;  // no holder
constexpr std::uint8_t kGpioEnableHolder = 0x0E; // holder inside, as after a feed
constexpr std::uint16_t kRegGpio3A = 0x3A;

constexpr auto low_byte(unsigned value) noexcept
{
    return static_cast<std::uint8_t>(value & 0xFFU);
}

void set_bits(genesys::Protocol& protocol, std::uint16_t address, std::uint8_t bits)
{
    protocol.write_register(address, static_cast<std::uint8_t>(protocol.read_register(address) | bits));
}

void clear_bits(genesys::Protocol& protocol, std::uint16_t address, std::uint8_t bits)
{
    protocol.write_register(address, low_byte(protocol.read_register(address) & ~static_cast<unsigned>(bits)));
}

auto wait_for_power(genesys::Protocol& protocol) -> std::uint8_t
{
    for (int poll = 0; poll < kMaxPowerPolls; ++poll) {
        const std::uint8_t status = protocol.read_register(kRegStatus);
        if ((status & kStatusPowerBit) != 0) {
            return status;
        }
    }
    throw ProtocolError("power-on: status register 0x101 never reported PWRBIT");
}

} // namespace

auto make_power_on_plan(const config::Settings& root, const PowerOnOptions& options) -> PowerOnPlan
{
    PowerOnPlan plan;
    genesys::RegisterSet registers = config::asic_registers(root);
    if (registers.empty()) {
        throw ConfigError("power-on: the device root section has no register table (\"0\")");
    }
    if (options.newer_driver_registers) {
        for (std::uint16_t reg = kNewerDriverZeroFirst; reg <= kNewerDriverZeroLast; ++reg) {
            registers.set(reg, 0x00);
        }
    }
    // to_writes() is in address order, so the 0x1xx registers come last and
    // Protocol::write_registers() sends them in their own transfer.
    for (const auto& write : registers.to_writes()) {
        if (options.newer_driver_registers || write.address < kHighBankStart) {
            plan.defaults.push_back(write);
        }
    }
    if (plan.defaults.empty()) {
        throw ConfigError("power-on: the device root section has no register table (\"0\")");
    }
    plan.afe = config::afe_writes(root);
    if (plan.afe.empty()) {
        throw ConfigError("power-on: the device root section has no AFE values (\"@\")");
    }
    return plan;
}

auto power_on(genesys::Protocol& protocol, const PowerOnPlan& plan) -> PowerOnReport
{
    PowerOnReport report;
    report.status_at_attach = protocol.read_register(kRegStatus);
    static_cast<void>(protocol.read_register(kRegChipInfo));

    protocol.write_registers(plan.defaults);

    protocol.write_0x8c(k8cIndexClock1, k8cClockIdle);
    protocol.write_0x8c(k8cIndexClock2, k8cClockIdle);
    // Pulse bit 3 of 0x0B around the clock select, from the default value.
    std::uint8_t clock_control = 0;
    for (const auto& write : plan.defaults) {
        if (write.address == kRegClockControl) {
            clock_control = write.value;
        }
    }
    protocol.write_register(kRegClockControl, low_byte(clock_control & ~static_cast<unsigned>(kClockPulseBit)));
    protocol.write_register(kRegClockSelect, kClockSelectValue);
    protocol.write_register(kRegClockControl, static_cast<std::uint8_t>(clock_control | kClockPulseBit));

    static_cast<void>(wait_for_power(protocol));

    protocol.write_register(kRegLampControl, kLampPulse);
    protocol.write_register(kRegLampControl, kLampOff);
    for (const auto& afe : plan.afe) {
        protocol.write_registers({RegisterWrite{kRegAfeAddress, afe.address}, RegisterWrite{kRegAfeDataHigh, 0},
                                  RegisterWrite{kRegAfeDataLow, afe.value}});
    }

    clear_bits(protocol, kRegGpioInputs, kStandbyBit);
    set_bits(protocol, kRegGpioInputs, kStandbyBit);
    clear_bits(protocol, kRegGpioOutputs, kLoaderGpioBit);
    static_cast<void>(protocol.read_register(kRegStatus));
    protocol.write_register(kRegGpioDirection, kGpioDirectionValue);
    protocol.write_register(kRegGpioEnable, kGpioEnableValue);
    set_bits(protocol, kRegGpioOutputs, kLoaderGpioBit);
    report.status = protocol.read_register(kRegStatus);
    // The recordings only show 0x03 -> 0x03 here; bit 0 is the loader
    // interrupt enable according to the model file.
    set_bits(protocol, kRegGpioOutputs, kLoaderInterruptBit);

    report.gpio_inputs = protocol.read_register(kRegGpioInputs);
    if ((report.gpio_inputs & kGpioHolderAbsent) == 0) {
        // A holder stayed inside over the power cycle: leave the GPIOs as a feed
        // does (holder.cpp), not in the "no holder" state above. A scan from the
        // "no holder" state did not return home (2026-12-03, NOTES.md). The
        // Windows driver was never recorded attaching with a holder inside.
        clear_bits(protocol, kRegGpioOutputs, kLoaderGpioBit);
        protocol.write_register(kRegGpioDirection, kGpioDirectionValue);
        protocol.write_register(kRegGpio3A, 0x00);
        protocol.write_register(kRegGpioDirection, kGpioDirectionValue);
        protocol.write_register(kRegGpioEnable, kGpioEnableHolder);
    }
    return report;
}

auto reinitialise(genesys::Protocol& protocol, const PowerOnPlan& plan) -> bool
{
    if ((protocol.read_register(kRegStatus) & kStatusPowerBit) == 0) {
        return false;
    }
    static_cast<void>(power_on(protocol, plan));
    return true;
}

} // namespace scan135::device
