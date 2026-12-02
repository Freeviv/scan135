#include "scan135/image/resample.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace scan135::image {

auto downscale_line(const Line& in, std::size_t in_pixels, std::size_t out_pixels, std::size_t channels) -> Line
{
    if (channels == 0 || in_pixels == 0 || out_pixels == 0 || out_pixels > in_pixels) {
        throw std::invalid_argument("downscale_line: need 0 < out_pixels <= in_pixels and channels > 0");
    }
    if (in.size() != in_pixels * channels) {
        throw std::invalid_argument("downscale_line: line size does not match in_pixels * channels");
    }

    // Output pixel o covers input range [o * scale, (o + 1) * scale).
    const double scale = static_cast<double>(in_pixels) / static_cast<double>(out_pixels);
    Line out(out_pixels * channels);
    std::vector<double> sums(channels);
    for (std::size_t o = 0; o < out_pixels; ++o) {
        const double begin = static_cast<double>(o) * scale;
        const double end = begin + scale;
        std::fill(sums.begin(), sums.end(), 0.0);
        auto first = static_cast<std::size_t>(std::floor(begin));
        const auto last = std::min(in_pixels, static_cast<std::size_t>(std::ceil(end)));
        for (; first < last; ++first) {
            const double lo = std::max(begin, static_cast<double>(first));
            const double hi = std::min(end, static_cast<double>(first + 1));
            const double weight = hi - lo;
            for (std::size_t c = 0; c < channels; ++c) {
                sums[c] += weight * in[(first * channels) + c];
            }
        }
        for (std::size_t c = 0; c < channels; ++c) {
            out[(o * channels) + c] = static_cast<Sample>(std::lround(sums[c] / scale));
        }
    }
    return out;
}

}  // namespace scan135::image
