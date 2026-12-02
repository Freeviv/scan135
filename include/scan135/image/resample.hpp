#ifndef SCAN135_IMAGE_RESAMPLE_HPP
#define SCAN135_IMAGE_RESAMPLE_HPP

#include "scan135/image/line_aligner.hpp"

#include <cstddef>

namespace scan135::image {

/**
 * @brief Downscales one interleaved line horizontally by area averaging.
 *
 * Box filter with fractional pixel coverage. Used for 2400 dpi, where the
 * scanner delivers 3600 dpi wide lines (NOTES.md).
 * @param in The line, `in_pixels * channels` samples.
 * @param in_pixels Pixels of @p in.
 * @param out_pixels Pixels of the result, 0 < out_pixels <= in_pixels.
 * @param channels Samples per pixel.
 * @return The line with @p out_pixels pixels.
 * @throws std::invalid_argument for sizes that do not fit.
 */
[[nodiscard]] auto downscale_line(const Line& in, std::size_t in_pixels, std::size_t out_pixels, std::size_t channels)
    -> Line;

}  // namespace scan135::image

#endif  // SCAN135_IMAGE_RESAMPLE_HPP
