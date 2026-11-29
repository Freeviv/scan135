#include "scan135/genesys/scan_plan.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>

namespace scan135::genesys {

namespace {

constexpr unsigned kMotorDpi = 3600;  // INI MotorDPI
constexpr unsigned kLineTime = 7000;
constexpr unsigned kStaggeredLineTimeFactor = 2;
constexpr int kLineSpace = -24;  // INI LineSpace (7200 dpi units)
constexpr unsigned kHwDpi = 7200;
constexpr std::size_t kAreaPageInches = 10;  // INI AreaPage = 72000 lines at 7200 dpi

// Captured scan acceleration ramp (600 dpi without IR, the fastest scan),
// entries 0..115; entry 116 onwards is the plateau 1166 in that capture.
constexpr std::array<std::uint16_t, 116> kScanRamp{
    54484, 16345, 11122, 8887, 7564, 6689, 6044, 5544, 5149, 4819, 4545, 4311, 4108, 3932, 3770, 3628, 3503, 3386,
    3280,  3183,  3094,  3009, 2934, 2863, 2795, 2732, 2673, 2617, 2566, 2516, 2470, 2425, 2382, 2342, 2303, 2267,
    2231,  2198,  2165,  2134, 2104, 2075, 2048, 2022, 1996, 1971, 1947, 1923, 1901, 1880, 1859, 1839, 1819, 1800,
    1781,  1763,  1746,  1728, 1711, 1695, 1679, 1664, 1649, 1635, 1621, 1607, 1593, 1580, 1567, 1554, 1542, 1530,
    1518,  1506,  1495,  1484, 1473, 1462, 1452, 1442, 1432, 1421, 1412, 1402, 1393, 1384, 1375, 1366, 1358, 1349,
    1341,  1333,  1325,  1317, 1308, 1301, 1294, 1286, 1279, 1272, 1264, 1258, 1251, 1244, 1237, 1230, 1224, 1218,
    1211,  1205,  1199,  1193, 1187, 1181, 1176, 1170};
constexpr std::uint16_t kMinPlateau = 1166;

// Captured fast-move table (slope tables 3 and 4, holder feed and eject).
constexpr SlopeTable kFastMoveTable{
    55285, 16345, 11122, 8908, 7579, 6689, 6044, 5544, 5149, 4819, 4551, 4311, 4113, 3932, 3774, 3628, 3506, 3386,
    3280,  3185,  3096,  3012, 2937, 2865, 2797, 2732, 2673, 2617, 2567, 2516, 2470, 2425, 2382, 2343, 2303, 2267,
    2232,  2198,  2165,  2136, 2104, 2077, 2049, 2023, 1997, 1972, 1947, 1923, 1902, 1881, 1859, 1839, 1819, 1800,
    1781,  1763,  1746,  1729, 1711, 1696, 1679, 1664, 1650, 1635, 1621, 1607, 1594, 1580, 1567, 1554, 1542, 1530,
    1518,  1507,  1495,  1484, 1473, 1462, 1452, 1442, 1432, 1421, 1412, 1402, 1393, 1385, 1376, 1367, 1358, 1349,
    1341,  1333,  1325,  1317, 1308, 1301, 1294, 1286, 1279, 1272, 1264, 1258, 1251, 1244, 1238, 1230, 1224, 1218,
    1211,  1205,  1199,  1194, 1188, 1182, 1176, 1170, 1165, 1159, 1153, 1148, 1143, 1137, 1133, 1127, 1122, 1117,
    1112,  1107,  1103,  1097, 1093, 1089, 1084, 1079, 1075, 1071, 1066, 1061, 1057, 1053, 1049, 1045, 1041, 1037,
    1033,  1029,  1025,  1021, 1017, 1013, 1010, 1006, 1002, 998,  995,  991,  988,  984,  981,  977,  974,  970,
    967,   964,   960,   958,  954,  951,  948,  945,  942,  938,  936,  932,  930,  926,  924,  920,  918,  915,
    912,   909,   907,   904,  901,  898,  895,  893,  890,  888,  885,  882,  880,  877,  875,  873,  870,  867,
    865,   863,   860,   858,  855,  853,  851,  849,  846,  844,  842,  839,  837,  835,  833,  830,  828,  826,
    824,   822,   820,   818,  816,  814,  812,  810,  808,  806,  804,  802,  800,  798,  796,  794,  792,  790,
    788,   786,   785,   783,  781,  779,  777,  776,  774,  772,  770,  768,  767,  765,  763,  761,  760,  758,
    757,   755,   753,   751};

// regs 0x28..0x2A: base + 44 without IR + transferred pixels / divisor.
constexpr std::uint32_t kLineLengthBase = 10807;
constexpr std::uint32_t kLineLengthNoIr = 44;
constexpr unsigned kBinnedPixelDivisor = 4;
constexpr unsigned kFullPixelDivisor = 2;
constexpr unsigned kMaxBinnedDpi = 1800;

// 0xD0..0xF8: exposure segment table (6 segments [start, end]), fixed per mode.
struct SegmentTable {
    std::uint8_t d0, d1, d2;
    bool has_d2;
    std::array<std::uint16_t, 12> bounds;
    std::uint8_t f8;
};
constexpr SegmentTable kSegmentsVisible{
    0x0A, 0x0A, 0x0A, true, {104, 2816, 2817, 5529, 5530, 8242, 8243, 10955, 10956, 13668, 13669, 16381}, 0x05};
constexpr SegmentTable kSegmentsToggle{
    0x0A, 0x1A, 0x00, false, {168, 2869, 2870, 5571, 5572, 8273, 8274, 10975, 10976, 13677, 13678, 16379}, 0x05};

struct Reg2bEntry {
    unsigned dpi;
    bool infrared;
    std::uint8_t value;
};
// Captured final-scan values (positive and negative identical at 600 dpi).
constexpr std::array<Reg2bEntry, 8> kReg2b{{{600, false, 0x10},
                                            {600, true, 0x0A},
                                            {1200, true, 0x0D},
                                            {1800, true, 0x10},
                                            {2400, true, 0x1B},
                                            {3600, true, 0x1B},
                                            {7200, false, 0x2E},
                                            {7200, true, 0x26}}};

void append_big_endian(std::vector<RegisterWrite>& out, std::uint16_t first, std::uint32_t value, unsigned bytes)
{
    for (unsigned i = 0; i < bytes; ++i) {
        const unsigned shift = 8U * (bytes - 1 - i);
        out.push_back({static_cast<std::uint16_t>(first + i), static_cast<std::uint8_t>((value >> shift) & 0xFFU)});
    }
}

[[nodiscard]] std::uint8_t lookup_reg_0x2b(unsigned dpi, bool infrared)
{
    const auto* it = std::find_if(kReg2b.cbegin(), kReg2b.cend(), [&](const Reg2bEntry& e) {
        return e.dpi == dpi && e.infrared == infrared;
    });
    if (it == kReg2b.cend()) {
        throw std::invalid_argument("no captured value of register 0x2B for " + std::to_string(dpi) + " dpi " +
                                    (infrared ? "with" : "without") + " IR yet");
    }
    return it->value;
}

}  // namespace

unsigned line_time(unsigned dpi) noexcept
{
    return dpi == kHwDpi ? kLineTime * kStaggeredLineTimeFactor : kLineTime;
}

std::uint16_t scan_step_period(unsigned dpi, unsigned exposures)
{
    if (!is_supported_dpi(dpi) || exposures == 0 || exposures > 2) {
        throw std::invalid_argument("scan_step_period: unsupported resolution or exposure count");
    }
    const unsigned long long period =
        static_cast<unsigned long long>(line_time(dpi)) * exposures * dpi / kMotorDpi;
    return static_cast<std::uint16_t>(period);  // max 56000 at 7200 dpi with IR
}

SlopeTable scan_slope_table(std::uint16_t plateau)
{
    if (plateau < kMinPlateau) {
        throw std::invalid_argument("scan_slope_table: plateau below the captured ramp");
    }
    SlopeTable table{};
    table.fill(plateau);
    for (std::size_t i = 0; i < kScanRamp.size(); ++i) {
        table.at(i) = std::max(kScanRamp.at(i), plateau);
    }
    return table;
}

std::size_t acceleration_entries(const SlopeTable& table) noexcept
{
    const std::uint16_t plateau = table.back();
    const auto* first = std::find(table.cbegin(), table.cend(), plateau);
    return static_cast<std::size_t>(first - table.cbegin()) + 1;
}

const SlopeTable& fast_move_slope_table() noexcept
{
    return kFastMoveTable;
}

usb::Bytes slope_table_bytes(const SlopeTable& table)
{
    usb::Bytes out;
    out.reserve(table.size() * 2);
    for (const std::uint16_t v : table) {
        out.push_back(static_cast<std::uint8_t>(v & 0xFFU));
        out.push_back(static_cast<std::uint8_t>(v >> 8U));
    }
    return out;
}

ScanPlan plan_scan(const ScanRequest& request)
{
    ScanPlan plan;
    plan.request = request;
    plan.geometry = scan_geometry(request.dpi, request.film);  // validates dpi
    const std::size_t max_lines = kAreaPageInches * request.dpi;
    if (request.lines == 0 || request.lines > max_lines) {
        throw std::invalid_argument("plan_scan: lines must be in [1, " + std::to_string(max_lines) + "]");
    }

    plan.exposures = request.infrared ? 2 : 1;
    plan.delays = image::channel_delays(kLineSpace, kHwDpi, request.dpi);
    plan.lincnt = static_cast<std::uint32_t>(plan.exposures * (request.lines + plan.delays.max()));
    plan.stream_lines = plan.lincnt;

    // Binned modes (<= 1800 dpi) count a quarter, full-resolution modes half a unit per pixel.
    const auto divisor = request.dpi > kMaxBinnedDpi ? kFullPixelDivisor : kBinnedPixelDivisor;
    plan.line_length = kLineLengthBase + (request.infrared ? 0U : kLineLengthNoIr) +
                       static_cast<std::uint32_t>(plan.geometry.transfer_pixels / divisor);
    plan.reg_0x2b = lookup_reg_0x2b(request.dpi, request.infrared);

    plan.slope = scan_slope_table(scan_step_period(request.dpi, plan.exposures));
    plan.acceleration = acceleration_entries(plan.slope);
    return plan;
}

std::vector<RegisterWrite> ScanPlan::registers() const
{
    std::vector<RegisterWrite> out = geometry.registers();
    append_big_endian(out, 0x25, lincnt, 3);
    append_big_endian(out, 0x28, line_length, 3);
    out.push_back({0x2B, reg_0x2b});
    append_big_endian(out, 0x3D, 1, 3);  // FEEDL: start where the holder is
    append_big_endian(out, 0xA4, static_cast<std::uint32_t>(acceleration), 2);
    append_big_endian(out, 0xAA, static_cast<std::uint32_t>(acceleration), 2);

    const SegmentTable& seg = request.infrared ? kSegmentsToggle : kSegmentsVisible;
    out.push_back({0xD0, seg.d0});
    out.push_back({0xD1, seg.d1});
    if (seg.has_d2) {
        out.push_back({0xD2, seg.d2});
    }
    for (std::size_t i = 0; i < seg.bounds.size(); ++i) {
        append_big_endian(out, static_cast<std::uint16_t>(0xE0 + (2 * i)), seg.bounds.at(i), 2);
    }
    out.push_back({0xF8, seg.f8});
    return out;
}

}  // namespace scan135::genesys
