#ifndef SCAN135_IMAGE_MIRROR_HPP
#define SCAN135_IMAGE_MIRROR_HPP

#include "scan135/image/line_aligner.hpp"

#include <cstddef>

namespace scan135::image {

/**
 * @brief Reverses the pixel order of one interleaved line in place.
 *
 * The sample order within each pixel is kept (model file: HorizontalMirror = 1).
 * @param line Pixel-interleaved samples, changed in place.
 * @param channels Samples per pixel.
 * @throws std::invalid_argument if @p channels is 0 or `line.size()` is not a multiple of it.
 */
void mirror_line(Line& line, std::size_t channels);

} // namespace scan135::image

#endif // SCAN135_IMAGE_MIRROR_HPP
