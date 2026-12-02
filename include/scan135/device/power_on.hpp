#ifndef SCAN135_DEVICE_POWER_ON_HPP
#define SCAN135_DEVICE_POWER_ON_HPP

#include "scan135/config/device_config.hpp"
#include "scan135/genesys/protocol.hpp"

#include <cstdint>
#include <vector>

/// Power-on initialisation of the 135i: what the Windows driver does after the
/// scanner enumerates (NOTES.md, "Observed sequence", step 1). Identical in all
/// recordings. It writes registers but never starts the motor and never
/// touches the SPI flash; the lamp power bit is only pulsed (0x03 = 0x10 -> 0x00)
/// like the Windows driver does.
namespace scan135::device {

/// Status register 0x101 bits (SANE sanei_genesys names).
inline constexpr std::uint16_t kRegStatus = 0x101;
inline constexpr std::uint8_t kStatusPowerBit = 0x80;    ///< PWRBIT: set once the clocks run
inline constexpr std::uint8_t kStatusBufferEmpty = 0x40; ///< BUFEMPTY
inline constexpr std::uint8_t kStatusHomeSensor = 0x08;  ///< HOMESNR

/// GPIO input register; bit 3 clears while a film holder is inserted.
inline constexpr std::uint16_t kRegGpioInputs = 0x31;
inline constexpr std::uint8_t kGpioHolderAbsent = 0x08;

/// How often the status register is read while waiting for PWRBIT after the
/// clock setup (the Windows driver saw it set on the first read).
inline constexpr int kMaxPowerPolls = 10;

/// Choices for building the power-on plan.
struct PowerOnOptions {
    /// Also write the registers that only the newer Windows driver writes at
    /// power-on (recording04, a newer QuickScan installation; NOTES.md
    /// "Recording04"): 0x8A..0x92 = 0 and the root section's high-bank values
    /// (0x114 = 0x115 = 0x80). Off = the older driver's sequence (recording00..03).
    ///
    /// Measured on the hardware, neither changes the scanner's behaviour:
    /// 0x114/0x115 already hold 0x80 after switching on, and 0x8A..0x92 are
    /// written again before every holder move and calibration. Default on,
    /// to follow the newer driver.
    bool newer_driver_registers{true};
};

/// Registers the newer driver additionally zeroes at power-on.
inline constexpr std::uint16_t kNewerDriverZeroFirst = 0x8A;
inline constexpr std::uint16_t kNewerDriverZeroLast = 0x92;

/// Device-specific inputs of the sequence, taken from the model file.
struct PowerOnPlan {
    /// Register defaults of the device root section (INI "0" plus root
    /// overrides such as "4f.f0", "7e", "3b"), in address order. With
    /// PowerOnOptions::newer_driver_registers also 0x8A..0x92 = 0 and the
    /// root's 0x1xx registers (written last, in their own transfer, as the
    /// newer driver does); without, low bank only.
    std::vector<genesys::RegisterWrite> defaults;
    /// Analog front end registers (INI "@").
    std::vector<config::AfeWrite> afe;
};

/// Builds the plan from the settings of the device root section
/// (DeviceConfig::resolve("")). Throws ConfigError if the root section has no
/// register table or no AFE values.
[[nodiscard]] auto make_power_on_plan(const config::Settings& root, const PowerOnOptions& options = {}) -> PowerOnPlan;

/// Values read during the sequence, for diagnostics.
struct PowerOnReport {
    std::uint8_t status_at_attach{}; ///< 0x101 before anything is written (0x40 seen)
    std::uint8_t status{};           ///< 0x101 at the end (0xD0 idle, 0xD8 = carriage at home sensor)
    std::uint8_t gpio_inputs{};      ///< 0x31 at the end (bit 3 clear = holder inserted)
};

/// Runs the power-on sequence:
///   1. read status 0x101 and register 0x37
///   2. write the register defaults
///   3. clock setup: 0x8C wIndex 0x10/0x13 = 0x0D, pulse 0x0B bit 3, 0x13 = 0x0F
///   4. wait for PWRBIT in 0x101 (ProtocolError if it never comes)
///   5. pulse 0x03 = 0x10 -> 0x00 (lamp power bit), program the AFE
///   6. GPIO setup: toggle 0x31 bit 7, 0x32 bit 1 low, 0x36/0x33, 0x32 bit 1 high,
///      0x32 bit 0 high (read-modify-write, so input bits are preserved)
/// Left out on purpose: the SPI flash reads (stored calibration; the flash is
/// empty on the recorded unit) and two reads of unknown purpose
/// (wValue 0x8A/wIndex 0x26FE, wValue 0x8E/wIndex 0x00).
auto power_on(genesys::Protocol& protocol, const PowerOnPlan& plan) -> PowerOnReport;

} // namespace scan135::device

#endif // SCAN135_DEVICE_POWER_ON_HPP
