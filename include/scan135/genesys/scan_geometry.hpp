#ifndef SCAN135_GENESYS_SCAN_GEOMETRY_HPP
#define SCAN135_GENESYS_SCAN_GEOMETRY_HPP

#include "scan135/genesys/protocol.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

/**
 * @file
 * @brief Horizontal scan geometry of the 135i, as programmed by the Windows driver.
 *
 * From the recording02 resolution sweep and the recording03 negative scan
 * (NOTES.md). The CCD window is given in 3600 dpi sensor pixels: STRPIXEL is
 * always 0x23, the span is 5184 px (positive, 36.6 mm) or 5256 px (negative).
 * Up to 1800 dpi the ASIC bins to the requested resolution (DPISET = dpi / 3);
 * 2400 and 3600 dpi read the full 3600 dpi line, 7200 dpi uses both staggered
 * CCD rows (span doubled, reg 0x1D = 1). At 2400 dpi the line therefore arrives
 * 3600 dpi wide and has to be scaled down in software.
 */

namespace scan135::genesys {

/** @brief Film type: selects the model file section and, for negatives, a wider window. */
enum class FilmMode : std::uint8_t {
    Positive, ///< slides and positive film
    Negative  ///< negative film (delivered as scanned, not inverted)
};

inline constexpr unsigned kSensorDpi = 3600;         ///< horizontal resolution of one CCD row
inline constexpr std::uint32_t kStartPixel = 0x23;   ///< STRPIXEL, the same in every mode
inline constexpr std::uint32_t kPositiveSpan = 5184; ///< window width in sensor pixels, positive film
inline constexpr std::uint32_t kNegativeSpan = 5256; ///< window width in sensor pixels, negative film

/** @brief Horizontal window and resolution of a scan mode. */
struct ScanGeometry {
    unsigned dpi{};             ///< requested resolution (vertical = motor resolution)
    unsigned transfer_dpi{};    ///< horizontal resolution of the transferred line
    std::uint16_t dpiset{};     ///< regs 0x2C/0x2D
    std::uint32_t start_pixel{};  ///< regs 0x82..0x84
    std::uint32_t end_pixel{};    ///< regs 0x85..0x87
    bool staggered{};           ///< reg 0x1D = 1 (7200 dpi: both CCD rows)
    std::size_t transfer_pixels{};  ///< pixels per transferred line
    std::size_t output_pixels{};    ///< pixels per line after horizontal scaling

    /** @return true if the transferred line must be scaled down (2400 dpi). */
    [[nodiscard]] auto needs_horizontal_scaling() const noexcept -> bool { return transfer_pixels != output_pixels; }
    /** @return Bytes of one transferred line: 3 channels of 16 bits per pixel. */
    [[nodiscard]] auto transfer_line_bytes() const noexcept -> std::size_t { return transfer_pixels * 3 * 2; }

    /**
     * @brief The register writes for this geometry (0x1D, DPISET, STRPIXEL, ENDPIXEL).
     *
     * Timing registers come from the vendor INI (Speed1/Speed2), the line
     * count and motor registers from the scan planning.
     * @return The writes, in the order the Windows driver uses.
     */
    [[nodiscard]] auto registers() const -> std::vector<RegisterWrite>;
};

/**
 * @brief The resolutions the Windows application offers, ascending.
 *
 * OpticFilm.ini SupportWhichDPI=2016 (bits 5..10); all six verified by the
 * recording02 sweep. The scanner INI also has a 300 dpi section, but the
 * application never uses it.
 */
inline constexpr std::array<unsigned, 6> kSupportedDpi{600, 1200, 1800, 2400, 3600, 7200};

/**
 * @brief Whether a resolution is one of kSupportedDpi.
 * @param dpi The resolution.
 * @return true if supported.
 */
[[nodiscard]] auto is_supported_dpi(unsigned dpi) noexcept -> bool;

/**
 * @brief Geometry of a scan mode.
 * @param dpi A supported resolution.
 * @param mode Positive or negative film.
 * @return The geometry.
 * @throws std::invalid_argument for an unsupported resolution.
 */
[[nodiscard]] auto scan_geometry(unsigned dpi, FilmMode mode) -> ScanGeometry;

}  // namespace scan135::genesys

#endif  // SCAN135_GENESYS_SCAN_GEOMETRY_HPP
