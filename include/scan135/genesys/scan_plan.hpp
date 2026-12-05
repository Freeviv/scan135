#ifndef SCAN135_GENESYS_SCAN_PLAN_HPP
#define SCAN135_GENESYS_SCAN_PLAN_HPP

#include "scan135/genesys/protocol.hpp"
#include "scan135/genesys/scan_geometry.hpp"
#include "scan135/image/line_aligner.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

/**
 * @file
 * @brief Scan planning: the per-scan computed registers and motor tables of the final scan.
 *
 * Derived from the Windows driver captures (NOTES.md, "Scan planning"). Static
 * per-mode registers (sensor timing, IR flags 0x0C/0x19, LED bits) come from the
 * vendor INI via config::DeviceConfig.
 */

namespace scan135::genesys {

inline constexpr std::size_t kSlopeTableEntries = 256;            ///< entries of a motor slope table
using SlopeTable = std::array<std::uint16_t, kSlopeTableEntries>; ///< step periods, decreasing to the plateau

/**
 * @brief AHB address of a motor slope table.
 *
 * The scan uses tables 0..2, the fast moves (holder feed/eject, moves around a
 * scan) tables 3 and 4.
 * @param table 0..4.
 * @return The address.
 */
[[nodiscard]] constexpr auto slope_table_address(unsigned table) noexcept -> std::uint32_t
{
    return kAhbImageBuffer + (0x4000U * table);
}

/**
 * @param dpi The scan resolution.
 * @return Line time in motor clock units per exposure: 7000, doubled at 7200 dpi.
 */
[[nodiscard]] auto line_time(unsigned dpi) noexcept -> unsigned;

/**
 * @brief Step period of the motor while scanning (the "plateau" of the slope table).
 *
 * floor(line_time * exposures * dpi / 3600), 3600 = motor steps per inch.
 * @param dpi The scan resolution.
 * @param exposures 1, or 2 with IR.
 * @return The period.
 * @throws std::invalid_argument for an unsupported resolution or exposure count.
 */
[[nodiscard]] auto scan_step_period(unsigned dpi, unsigned exposures) -> std::uint16_t;

/**
 * @brief Scan slope table: the captured acceleration ramp, clipped at @p plateau and filled with it.
 * @param plateau Step period while scanning (scan_step_period()).
 * @return The table.
 * @throws std::invalid_argument below the fastest captured plateau (1166, 600 dpi without IR).
 */
[[nodiscard]] auto scan_slope_table(std::uint16_t plateau) -> SlopeTable;

/**
 * @param table A slope table.
 * @return Entries up to and including the first plateau entry (regs 0xA4/0xA5 and 0xAA/0xAB).
 */
[[nodiscard]] auto acceleration_entries(const SlopeTable& table) noexcept -> std::size_t;

/** @return The slope table of the fast moves around a scan (captured, ends at 751). */
[[nodiscard]] auto fast_move_slope_table() noexcept -> const SlopeTable&;

/** @return The slope table of the holder feed and eject moves (captured, ends at 800). */
[[nodiscard]] auto holder_move_slope_table() noexcept -> const SlopeTable&;

/**
 * @param table A slope table.
 * @return The table as uploaded with Protocol::ahb_write (u16 little endian).
 */
[[nodiscard]] auto slope_table_bytes(const SlopeTable& table) -> usb::Bytes;

/** @brief Length of the scannable holder area in inches (model file AreaPage = 72000 lines at 7200 dpi). */
inline constexpr std::size_t kHolderAreaInches = 10;

/**
 * @brief The most lines a scan can have: the whole holder area.
 * @param dpi A supported resolution (kSupportedDpi).
 * @return kHolderAreaInches * dpi, the upper limit of ScanRequest::lines.
 * @throws std::invalid_argument for an unsupported resolution.
 */
[[nodiscard]] auto max_scan_lines(unsigned dpi) -> std::size_t;

/** @brief What to scan. */
struct ScanRequest {
    unsigned dpi{600};                 ///< 600, 1200, 1800, 2400, 3600 or 7200
    FilmMode film{FilmMode::Positive}; ///< positive or negative film
    bool infrared{false};              ///< add an IR channel (a second exposure per line)
    std::size_t lines{};  ///< aligned output lines wanted (per exposure)

    /** @brief Memberwise equality. */
    friend auto operator==(const ScanRequest& a, const ScanRequest& b) noexcept -> bool
    {
        return a.dpi == b.dpi && a.film == b.film && a.infrared == b.infrared && a.lines == b.lines;
    }
    /** @brief Negation of operator==. */
    friend auto operator!=(const ScanRequest& a, const ScanRequest& b) noexcept -> bool { return !(a == b); }
};

/** @brief Everything computed for one scan. */
struct ScanPlan {
    ScanRequest request;           ///< the request it was made for
    ScanGeometry geometry;         ///< horizontal window and widths
    unsigned exposures{};          ///< 1, or 2 for IR (toggle) scans
    image::ChannelDelays delays;   ///< colour-line delays per exposure
    std::uint32_t lincnt{};        ///< regs 0x25..0x27: exposures * (lines + delays.max())
    std::size_t stream_lines{};    ///< raw lines to read (= lincnt)
    std::uint32_t line_length{};   ///< regs 0x28..0x2A
    std::uint8_t reg_0x2b{};       ///< captured per (dpi, IR); meaning unknown
    SlopeTable slope{};            ///< for slope tables 0..2
    std::size_t acceleration{};    ///< regs 0xA4/0xA5, 0xAA/0xAB

    /** @return Bytes of the raw stream. */
    [[nodiscard]] auto stream_bytes() const noexcept -> std::size_t
    {
        return stream_lines * geometry.transfer_line_bytes();
    }

    /**
     * @brief All computed registers of the final scan.
     *
     * In the order the Windows driver writes them where known: geometry,
     * LINCNT, 0x28..0x2B, FEEDL (0x3D..0x3F = 1, the scan starts where the
     * holder is), acceleration counts and the 0xD0..0xF8 exposure segment table.
     * @return The writes.
     */
    [[nodiscard]] auto registers() const -> std::vector<RegisterWrite>;
};

/**
 * @brief Regs 0x28..0x2A for a read of @p pixels transferred pixels in a scan mode.
 *
 * 10807 + 44 without IR + pixels / 4 up to 1800 dpi (binned) or / 2 above. The
 * calibration reads use it too, with their own widths (NOTES.md).
 * @param dpi The scan resolution.
 * @param infrared IR (toggle) mode.
 * @param pixels Transferred pixels of the read.
 * @return The line length.
 */
[[nodiscard]] auto line_length(unsigned dpi, bool infrared, std::size_t pixels) noexcept -> std::uint32_t;

/**
 * @brief Plans a scan.
 *
 * Reg 0x2B at 3600 dpi without IR is assumed (2400 dpi value), not captured.
 * @param request What to scan.
 * @return The plan.
 * @throws std::invalid_argument for an unsupported resolution, zero lines or
 *         more lines than the holder area (AreaPage: 10 inches).
 */
[[nodiscard]] auto plan_scan(const ScanRequest& request) -> ScanPlan;

} // namespace scan135::genesys

#endif  // SCAN135_GENESYS_SCAN_PLAN_HPP
