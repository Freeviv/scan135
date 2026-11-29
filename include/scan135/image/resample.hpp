#ifndef SCAN135_IMAGE_RESAMPLE_HPP
#define SCAN135_IMAGE_RESAMPLE_HPP

#include "scan135/image/line_aligner.hpp"

#include <cstddef>

namespace scan135::image {

/// Horizontal downscaling of one interleaved line by area averaging (box
/// filter with fractional pixel coverage). Used for 2400 dpi, where the scanner
/// delivers 3600 dpi wide lines (NOTES.md).
///
/// `channels` samples per pixel; `in.size()` must be in_pixels * channels.
/// Requires 0 < out_pixels <= in_pixels, else std::invalid_argument.
[[nodiscard]] Line downscale_line(const Line& in, std::size_t in_pixels, std::size_t out_pixels,
                                  std::size_t channels);

}  // namespace scan135::image

#endif  // SCAN135_IMAGE_RESAMPLE_HPP
