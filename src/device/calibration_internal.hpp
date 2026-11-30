#ifndef SCAN135_SRC_DEVICE_CALIBRATION_INTERNAL_HPP
#define SCAN135_SRC_DEVICE_CALIBRATION_INTERNAL_HPP

// Steps of the calibration that the scan reuses (not part of the public API).

#include "scan135/device/calibration.hpp"

#include <array>
#include <cstdint>

namespace scan135::device::detail {

/// Values of 0x3A, 0x36, 0x33, 0x32 (in that order) before a session.
using GpioSnapshot = std::array<std::uint8_t, 4>;

[[nodiscard]] GpioSnapshot save_gpio_state(genesys::Protocol& protocol);

/// Lamp off, shutter bit cleared, clocks idle, GPIO restored.
void finish_session(genesys::Protocol& protocol, const GpioSnapshot& gpio);

/// The calibration without the closing finish_session(): the lamp stays on,
/// the final shading table is uploaded, the AFE holds the scan offsets.
/// Throws std::invalid_argument for an unsupported mode or constants of the
/// other exposure mode.
[[nodiscard]] CalibrationResult run_calibration(genesys::Protocol& protocol,
                                                const std::vector<genesys::RegisterWrite>& setup,
                                                const CalibrationConstants& constants, const genesys::ScanRequest& mode,
                                                const MotionTiming& timing);

/// Polls `address` every timing.poll_interval until (value & mask) is set or
/// clear as requested; ProtocolError after 5 s.
void wait_for(genesys::Protocol& protocol, std::uint16_t address, std::uint8_t mask, bool set,
              const MotionTiming& timing, const char* what);

} // namespace scan135::device::detail

#endif // SCAN135_SRC_DEVICE_CALIBRATION_INTERNAL_HPP
