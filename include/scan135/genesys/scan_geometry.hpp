#ifndef SCAN135_GENESYS_SCAN_GEOMETRY_HPP
#define SCAN135_GENESYS_SCAN_GEOMETRY_HPP

#include "scan135/genesys/protocol.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

/// Horizontal scan geometry of the 135i, as programmed by the Windows driver
/// (recording02 resolution sweep and recording03 negative scan, NOTES.md).
///
/// The CCD window is given in 3600 dpi sensor pixels: STRPIXEL is always 0x23,
/// the span is 5184 px (positive, 36.6 mm) or 5256 px (negative). Up to
/// 1800 dpi the ASIC bins to the requested resolution (DPISET = dpi / 3);
/// 2400 and 3600 dpi read the full 3600 dpi line, 7200 dpi uses both staggered
/// CCD rows (span doubled, reg 0x1D = 1). At 2400 dpi the line therefore
/// arrives 3600 dpi wide and has to be scaled down in software.
namespace scan135::genesys {

enum class FilmMode : std::uint8_t { Positive, Negative };

inline constexpr unsigned kSensorDpi = 3600;
inline constexpr std::uint32_t kStartPixel = 0x23;
inline constexpr std::uint32_t kPositiveSpan = 5184;
inline constexpr std::uint32_t kNegativeSpan = 5256;

struct ScanGeometry {
    unsigned dpi{};             ///< requested resolution (vertical = motor resolution)
    unsigned transfer_dpi{};    ///< horizontal resolution of the transferred line
    std::uint16_t dpiset{};     ///< regs 0x2C/0x2D
    std::uint32_t start_pixel{};  ///< regs 0x82..0x84
    std::uint32_t end_pixel{};    ///< regs 0x85..0x87
    bool staggered{};           ///< reg 0x1D = 1 (7200 dpi: both CCD rows)
    std::size_t transfer_pixels{};  ///< pixels per transferred line
    std::size_t output_pixels{};    ///< pixels per line after horizontal scaling

    [[nodiscard]] auto needs_horizontal_scaling() const noexcept -> bool { return transfer_pixels != output_pixels; }
    [[nodiscard]] auto transfer_line_bytes() const noexcept -> std::size_t { return transfer_pixels * 3 * 2; }

    /// The register writes for this geometry (0x1D, DPISET, STRPIXEL, ENDPIXEL).
    /// Timing registers come from the vendor INI (Speed1/Speed2), the line
    /// count and motor registers from the scan planning.
    [[nodiscard]] auto registers() const -> std::vector<RegisterWrite>;
};

/// Resolutions the application offers (600, 1200, 1800, 2400, 3600, 7200 dpi),
/// all verified on hardware. The scanner INI also has a 300 dpi section, but
/// the application never uses it.
[[nodiscard]] auto is_supported_dpi(unsigned dpi) noexcept -> bool;

/// Geometry for a resolution; throws std::invalid_argument for unsupported dpi.
[[nodiscard]] auto scan_geometry(unsigned dpi, FilmMode mode) -> ScanGeometry;

}  // namespace scan135::genesys

#endif  // SCAN135_GENESYS_SCAN_GEOMETRY_HPP
