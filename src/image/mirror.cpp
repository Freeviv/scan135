#include "scan135/image/mirror.hpp"

#include <stdexcept>
#include <utility>

namespace scan135::image {

void mirror_line(Line& line, std::size_t channels)
{
    if (channels == 0 || line.size() % channels != 0) {
        throw std::invalid_argument("mirror_line: line size is not a multiple of the channel count");
    }
    const std::size_t pixels = line.size() / channels;
    for (std::size_t left = 0; left < pixels / 2; ++left) {
        const std::size_t right = pixels - 1 - left;
        for (std::size_t c = 0; c < channels; ++c) {
            std::swap(line[(left * channels) + c], line[(right * channels) + c]);
        }
    }
}

} // namespace scan135::image
