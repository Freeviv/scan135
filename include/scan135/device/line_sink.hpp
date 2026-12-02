#ifndef SCAN135_DEVICE_LINE_SINK_HPP
#define SCAN135_DEVICE_LINE_SINK_HPP

#include <cstdint>
#include <functional>
#include <vector>

namespace scan135::device {

/**
 * @brief Receives each colour-aligned output line of a scan.
 *
 * Pixel-interleaved 16-bit samples: R,G,B without IR and R,G,B,IR with IR
 * (scan_channels()), geometry.output_pixels pixels per line (2400 dpi is read
 * 3600 dpi wide and scaled down), mirrored if ScanOptions say so. Called inside
 * the USB read loop: keep it short.
 */
using LineSink = std::function<void(const std::vector<std::uint16_t>& line)>;

} // namespace scan135::device

#endif // SCAN135_DEVICE_LINE_SINK_HPP
