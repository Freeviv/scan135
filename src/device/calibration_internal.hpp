#ifndef SCAN135_SRC_DEVICE_CALIBRATION_INTERNAL_HPP
#define SCAN135_SRC_DEVICE_CALIBRATION_INTERNAL_HPP

// Steps of the calibration that the scan reuses (not part of the public API).

#include "scan135/device/calibration.hpp"

#include <array>
#include <cstdint>

namespace scan135::device::detail {

/** @brief Values of 0x3A, 0x36, 0x33, 0x32 (in that order) before a session. */
using GpioSnapshot = std::array<std::uint8_t, 4>;

[[nodiscard]] auto save_gpio_state(genesys::Protocol& protocol) -> GpioSnapshot;

/**
 * @brief Lamp off, shutter bit cleared, GPIO restored, and with `idle_clocks` the
 * clocks idle (0x8C = 0x0D). Pass false while the holder still travels home
 * after a scan and call idle_clocks() once it is there.
 */
void finish_session(genesys::Protocol& protocol, const GpioSnapshot& gpio, bool idle_clocks = true);

/** @brief Clocks idle (0x8C wIndex 0x10/0x13 = 0x0D), as after the power-on. */
void idle_clocks(genesys::Protocol& protocol);

/**
 * @brief The calibration without the closing finish_session(): the lamp stays on,
 * the final shading table is uploaded, the AFE holds the scan offsets.
 * Throws std::invalid_argument for an unsupported mode or constants of the
 * other exposure mode.
 */
[[nodiscard]] auto run_calibration(genesys::Protocol& protocol, const std::vector<genesys::RegisterWrite>& setup,
                                   const CalibrationConstants& constants, const genesys::ScanRequest& mode,
                                   const MotionTiming& timing) -> CalibrationResult;

/**
 * @brief Throws std::invalid_argument unless `calibration` was made for the
 * resolution, film and IR setting of `mode` and its shading tables fit.
 */
void check_calibration(const CalibrationConstants& constants, const CalibrationResult& calibration,
                       const genesys::ScanRequest& mode);

/**
 * @brief The state run_calibration() ends in, from a stored calibration (no reads):
 * lamp on, AFE gains and scan offsets, shading tables uploaded.
 */
void apply_calibration(genesys::Protocol& protocol, const std::vector<genesys::RegisterWrite>& setup,
                       const CalibrationConstants& constants, const CalibrationResult& calibration,
                       const MotionTiming& timing);

/**
 * @brief Polls `address` every timing.poll_interval until (value & mask) is set or
 * clear as requested; ProtocolError after 5 s.
 */
void wait_for(genesys::Protocol& protocol, std::uint16_t address, std::uint8_t mask, bool set,
              const MotionTiming& timing, const char* what);

} // namespace scan135::device::detail

#endif // SCAN135_SRC_DEVICE_CALIBRATION_INTERNAL_HPP
