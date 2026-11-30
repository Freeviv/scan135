#ifndef SCAN135_GENESYS_SCAN_PLAN_HPP
#define SCAN135_GENESYS_SCAN_PLAN_HPP

#include "scan135/genesys/protocol.hpp"
#include "scan135/genesys/scan_geometry.hpp"
#include "scan135/image/line_aligner.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

/// Scan planning: the per-scan computed registers and motor tables of the
/// final scan, derived from the Windows driver captures (NOTES.md, "Scan
/// planning"). Static per-mode registers (sensor timing, IR flags 0x0C/0x19,
/// LED bits) come from the vendor INI via config::DeviceConfig.
namespace scan135::genesys {

inline constexpr std::size_t kSlopeTableEntries = 256;
using SlopeTable = std::array<std::uint16_t, kSlopeTableEntries>;

/// AHB address of motor slope table n (0..4). The scan uses tables 0..2, the
/// fast moves (holder feed/eject, moves around a scan) tables 3 and 4.
[[nodiscard]] constexpr std::uint32_t slope_table_address(unsigned table) noexcept
{
    return kAhbImageBuffer + (0x4000U * table);
}

/// Line time in motor clock units per exposure: 7000, doubled at 7200 dpi.
[[nodiscard]] unsigned line_time(unsigned dpi) noexcept;

/// Step period of the motor while scanning ("plateau" of the slope table):
/// floor(line_time * exposures * dpi / 3600), 3600 = motor steps per inch.
[[nodiscard]] std::uint16_t scan_step_period(unsigned dpi, unsigned exposures);

/// Scan slope table: the captured acceleration ramp, clipped at `plateau` and
/// filled with it. Throws std::invalid_argument below the fastest captured
/// plateau (1166, 600 dpi without IR).
[[nodiscard]] SlopeTable scan_slope_table(std::uint16_t plateau);

/// Number of entries up to and including the first plateau entry (regs
/// 0xA4/0xA5 and 0xAA/0xAB).
[[nodiscard]] std::size_t acceleration_entries(const SlopeTable& table) noexcept;

/// Slope table of the fast moves around a scan, captured, ends at 751.
[[nodiscard]] const SlopeTable& fast_move_slope_table() noexcept;

/// Slope table of the holder feed and eject moves, captured, ends at 800.
[[nodiscard]] const SlopeTable& holder_move_slope_table() noexcept;

/// A slope table as uploaded with Protocol::ahb_write (u16 little endian).
[[nodiscard]] usb::Bytes slope_table_bytes(const SlopeTable& table);

struct ScanRequest {
    unsigned dpi{600};
    FilmMode film{FilmMode::Positive};
    bool infrared{false};
    std::size_t lines{};  ///< aligned output lines wanted (per exposure)
};

struct ScanPlan {
    ScanRequest request;
    ScanGeometry geometry;
    unsigned exposures{};          ///< 1, or 2 for IR (toggle) scans
    image::ChannelDelays delays;   ///< colour-line delays per exposure
    std::uint32_t lincnt{};        ///< regs 0x25..0x27: exposures * (lines + delays.max())
    std::size_t stream_lines{};    ///< raw lines to read (= lincnt)
    std::uint32_t line_length{};   ///< regs 0x28..0x2A
    std::uint8_t reg_0x2b{};       ///< captured per (dpi, IR); meaning unknown
    SlopeTable slope{};            ///< for slope tables 0..2
    std::size_t acceleration{};    ///< regs 0xA4/0xA5, 0xAA/0xAB

    [[nodiscard]] std::size_t stream_bytes() const noexcept { return stream_lines * geometry.transfer_line_bytes(); }

    /// All computed registers of the final scan, in the order the Windows
    /// driver writes them where known: geometry, LINCNT, 0x28..0x2B, FEEDL
    /// (0x3D..0x3F = 1, the scan starts where the holder is), acceleration
    /// counts and the 0xD0..0xF8 exposure segment table.
    [[nodiscard]] std::vector<RegisterWrite> registers() const;
};

/// Regs 0x28..0x2A for a read of `pixels` transferred pixels in a scan mode:
/// 10807 + 44 without IR + pixels / 4 up to 1800 dpi (binned) or / 2 above.
/// The calibration reads use it too, with their own widths (NOTES.md).
[[nodiscard]] std::uint32_t line_length(unsigned dpi, bool infrared, std::size_t pixels) noexcept;

/// Plans a scan. Throws std::invalid_argument for an unsupported resolution,
/// zero lines, more lines than the holder area (AreaPage: 10 inches), or a
/// combination whose reg 0x2B value has not been captured yet (no IR at
/// 1200..3600 dpi).
[[nodiscard]] ScanPlan plan_scan(const ScanRequest& request);

}  // namespace scan135::genesys

#endif  // SCAN135_GENESYS_SCAN_PLAN_HPP
