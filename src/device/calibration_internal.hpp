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

/** @brief How far finish_session() goes. */
enum class SessionEnd : std::uint8_t {
    Complete,        ///< also clocks idle and GPIOs restored
    HolderReturning, ///< clocks and GPIOs untouched: the holder still travels home after a scan
};

/**
 * @brief Lamp off, shutter bit cleared; with SessionEnd::Complete also the clocks
 * idle (0x8C = 0x0D) and the GPIOs restored. After a scan pass
 * SessionEnd::HolderReturning and call finish_return() once the holder is home.
 */
void finish_session(genesys::Protocol& protocol, const GpioSnapshot& gpio, SessionEnd end = SessionEnd::Complete);

/** @brief The rest of finish_session() once the holder is home: clocks idle, GPIOs restored. */
void finish_return(genesys::Protocol& protocol, const GpioSnapshot& gpio);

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
