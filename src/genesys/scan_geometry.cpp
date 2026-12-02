#include "scan135/genesys/scan_geometry.hpp"

#include <algorithm>
#include <array>
#include <stdexcept>
#include <string>

namespace scan135::genesys {

namespace {

// OpticFilm.ini SupportWhichDPI=2016 (bits 5..10); all six verified by the recording02 sweep.
constexpr std::array<unsigned, 6> kSupportedDpi{600, 1200, 1800, 2400, 3600, 7200};
constexpr unsigned kMaxBinnedDpi = 1800;  ///< above this the CCD reads at full resolution
constexpr unsigned kStaggeredDpi = 7200;
constexpr unsigned kDpisetDivisor = 3;

constexpr std::uint16_t kRegStaggered = 0x1D;
constexpr std::uint16_t kRegDpiset = 0x2C;
constexpr std::uint16_t kRegStartPixel = 0x82;
constexpr std::uint16_t kRegEndPixel = 0x85;

void append_big_endian(std::vector<RegisterWrite>& out, std::uint16_t first, std::uint32_t value, unsigned bytes)
{
    for (unsigned i = 0; i < bytes; ++i) {
        const unsigned shift = 8U * (bytes - 1 - i);
        out.push_back({static_cast<std::uint16_t>(first + i), static_cast<std::uint8_t>((value >> shift) & 0xFFU)});
    }
}

}  // namespace

auto is_supported_dpi(unsigned dpi) noexcept -> bool
{
    return std::any_of(kSupportedDpi.cbegin(), kSupportedDpi.cend(),
                       [dpi](unsigned supported) { return supported == dpi; });
}

auto scan_geometry(unsigned dpi, FilmMode mode) -> ScanGeometry
{
    if (!is_supported_dpi(dpi)) {
        throw std::invalid_argument("unsupported resolution: " + std::to_string(dpi) + " dpi");
    }
    const std::uint32_t span = mode == FilmMode::Negative ? kNegativeSpan : kPositiveSpan;

    ScanGeometry g;
    g.dpi = dpi;
    g.staggered = dpi == kStaggeredDpi;
    if (dpi <= kMaxBinnedDpi) {
        g.transfer_dpi = dpi;
    } else {
        g.transfer_dpi = g.staggered ? kStaggeredDpi : kSensorDpi;
    }
    g.dpiset = static_cast<std::uint16_t>((g.staggered ? kSensorDpi : g.transfer_dpi) / kDpisetDivisor);
    g.start_pixel = kStartPixel;
    g.end_pixel = kStartPixel + (g.staggered ? 2 * span : span);
    g.transfer_pixels = static_cast<std::size_t>(span) * g.transfer_dpi / kSensorDpi;
    g.output_pixels = static_cast<std::size_t>(span) * dpi / kSensorDpi;
    return g;
}

auto ScanGeometry::registers() const -> std::vector<RegisterWrite>
{
    std::vector<RegisterWrite> out;
    out.push_back({kRegStaggered, static_cast<std::uint8_t>(staggered ? 1 : 0)});
    append_big_endian(out, kRegDpiset, dpiset, 2);
    append_big_endian(out, kRegStartPixel, start_pixel, 3);
    append_big_endian(out, kRegEndPixel, end_pixel, 3);
    return out;
}

}  // namespace scan135::genesys
