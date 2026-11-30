#ifndef SCAN135_IMAGE_MIRROR_HPP
#define SCAN135_IMAGE_MIRROR_HPP

#include "scan135/image/line_aligner.hpp"

#include <cstddef>

namespace scan135::image {

/// Reverses the pixel order of one interleaved line in place, keeping the
/// sample order within each pixel (model file: HorizontalMirror = 1).
///
/// Throws std::invalid_argument if `channels` is 0 or `line.size()` is not a
/// multiple of it.
void mirror_line(Line& line, std::size_t channels);

} // namespace scan135::image

#endif // SCAN135_IMAGE_MIRROR_HPP
