#include "scan135/genesys/scan_plan.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>

namespace scan135::genesys {

namespace {

constexpr unsigned kMotorDpi = 3600;  // INI MotorDPI
constexpr unsigned kLineTime = 7000;
constexpr unsigned kStaggeredLineTimeFactor = 2;
// INI StaggeredLine: the odd pixels of a 7200 dpi line lag 4 lines (measured).
constexpr std::size_t kStaggeredLines = 4;
constexpr int kLineSpace = -24;  // INI LineSpace (7200 dpi units)
constexpr unsigned kHwDpi = 7200;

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

// Captured fast-move table (slope tables 3 and 4 for the moves around a scan).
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

// Captured holder-move table (slope tables 3 and 4 for holder feed and eject),
// identical in every recording.
constexpr SlopeTable kHolderMoveTable{
    58823, 17391, 11834, 9478, 8064, 7117, 6430, 5899, 5479, 5128, 4842, 4587, 4376, 4184, 4016, 3861, 3731, 3603,
    3490, 3389, 3294, 3205, 3125, 3048, 2976, 2906, 2844, 2785, 2732, 2677, 2628, 2580, 2534, 2493, 2450, 2412,
    2375, 2339, 2304, 2272, 2239, 2209, 2181, 2152, 2125, 2098, 2072, 2047, 2024, 2002, 1978, 1956, 1936, 1915,
    1895, 1876, 1858, 1839, 1821, 1805, 1787, 1771, 1755, 1740, 1725, 1710, 1696, 1682, 1668, 1654, 1640, 1628,
    1615, 1603, 1591, 1579, 1567, 1556, 1545, 1534, 1524, 1512, 1502, 1492, 1482, 1473, 1464, 1454, 1445, 1435,
    1427, 1418, 1410, 1401, 1392, 1385, 1377, 1368, 1361, 1354, 1345, 1338, 1331, 1324, 1317, 1309, 1302, 1296,
    1289, 1282, 1276, 1270, 1264, 1257, 1251, 1245, 1239, 1233, 1227, 1221, 1216, 1210, 1205, 1199, 1194, 1189,
    1184, 1178, 1173, 1168, 1163, 1158, 1153, 1148, 1144, 1139, 1134, 1129, 1125, 1121, 1116, 1112, 1108, 1103,
    1099, 1095, 1091, 1086, 1082, 1078, 1074, 1070, 1066, 1062, 1058, 1055, 1051, 1047, 1043, 1040, 1036, 1033,
    1029, 1026, 1022, 1019, 1015, 1012, 1009, 1005, 1002, 999, 996, 992, 989, 986, 983, 979, 977, 974,
    970, 968, 965, 962, 959, 956, 953, 950, 947, 945, 942, 939, 936, 934, 931, 928, 926, 923,
    920, 918, 915, 913, 910, 908, 905, 903, 900, 898, 896, 893, 891, 888, 886, 884, 881, 879,
    877, 875, 872, 870, 868, 866, 864, 862, 859, 857, 855, 853, 851, 849, 847, 845, 843, 841,
    839, 837, 835, 833, 831, 829, 827, 825, 823, 822, 820, 817, 816, 814, 812, 810, 809, 807,
    805, 803, 801, 800};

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
// Exception: 3600 dpi without IR is not captured. With IR 2400 and 3600 dpi
// share their value, so the 2400 dpi value is assumed here (NOTES.md).
constexpr std::array<Reg2bEntry, 12> kReg2b{{{600, false, 0x10},
                                            {600, true, 0x0A},
                                            {1200, false, 0x13},
                                            {1200, true, 0x0D},
                                            {1800, false, 0x17},
                                            {1800, true, 0x10},
                                            {2400, false, 0x26},
                                            {2400, true, 0x1B},
                                            {3600, false, 0x26}, // assumed, not captured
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

[[nodiscard]] auto lookup_reg_0x2b(unsigned dpi, bool infrared) -> std::uint8_t
{
    const auto* it = std::find_if(kReg2b.cbegin(), kReg2b.cend(), [&](const Reg2bEntry& e) {
        return e.dpi == dpi && e.infrared == infrared;
    });
    if (it == kReg2b.cend()) {
        throw std::invalid_argument("no value of register 0x2B for " + std::to_string(dpi) + " dpi " +
                                    (infrared ? "with" : "without") + " IR yet");
    }
    return it->value;
}

}  // namespace

auto line_length(unsigned dpi, bool infrared, std::size_t pixels) noexcept -> std::uint32_t
{
    // Binned modes (<= 1800 dpi) count a quarter, full-resolution modes half a unit per pixel.
    const auto divisor = dpi > kMaxBinnedDpi ? kFullPixelDivisor : kBinnedPixelDivisor;
    return kLineLengthBase + (infrared ? 0U : kLineLengthNoIr) + static_cast<std::uint32_t>(pixels / divisor);
}

auto line_time(unsigned dpi) noexcept -> unsigned
{
    return dpi == kHwDpi ? kLineTime * kStaggeredLineTimeFactor : kLineTime;
}

auto scan_step_period(unsigned dpi, unsigned exposures) -> std::uint16_t
{
    if (!is_supported_dpi(dpi) || exposures == 0 || exposures > 2) {
        throw std::invalid_argument("scan_step_period: unsupported resolution or exposure count");
    }
    const unsigned long long period =
        static_cast<unsigned long long>(line_time(dpi)) * exposures * dpi / kMotorDpi;
    return static_cast<std::uint16_t>(period);  // max 56000 at 7200 dpi with IR
}

auto scan_slope_table(std::uint16_t plateau) -> SlopeTable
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

auto acceleration_entries(const SlopeTable& table) noexcept -> std::size_t
{
    const std::uint16_t plateau = table.back();
    const auto* first = std::find(table.cbegin(), table.cend(), plateau);
    return static_cast<std::size_t>(first - table.cbegin()) + 1;
}

auto fast_move_slope_table() noexcept -> const SlopeTable&
{
    return kFastMoveTable;
}

auto holder_move_slope_table() noexcept -> const SlopeTable&
{
    return kHolderMoveTable;
}

auto slope_table_bytes(const SlopeTable& table) -> usb::Bytes
{
    usb::Bytes out;
    out.reserve(table.size() * 2);
    for (const std::uint16_t v : table) {
        out.push_back(static_cast<std::uint8_t>(v & 0xFFU));
        out.push_back(static_cast<std::uint8_t>(v >> 8U));
    }
    return out;
}

auto max_scan_lines(unsigned dpi) -> std::size_t
{
    if (!is_supported_dpi(dpi)) {
        throw std::invalid_argument("unsupported resolution: " + std::to_string(dpi) + " dpi");
    }
    return kHolderAreaInches * dpi;
}

auto plan_scan(const ScanRequest& request) -> ScanPlan
{
    ScanPlan plan;
    plan.request = request;
    plan.geometry = scan_geometry(request.dpi, request.film);  // validates dpi
    const std::size_t max_lines = kHolderAreaInches * request.dpi;
    if (request.lines == 0 || request.lines > max_lines) {
        throw std::invalid_argument("plan_scan: lines must be in [1, " + std::to_string(max_lines) + "]");
    }

    plan.exposures = request.infrared ? 2 : 1;
    plan.delays = image::channel_delays(kLineSpace, kHwDpi, request.dpi);
    if (plan.geometry.staggered) {
        plan.delays.odd_pixels = kStaggeredLines;
    }
    plan.lincnt = static_cast<std::uint32_t>(plan.exposures * (request.lines + plan.delays.max()));
    plan.stream_lines = plan.lincnt;

    plan.line_length = line_length(request.dpi, request.infrared, plan.geometry.transfer_pixels);
    plan.reg_0x2b = lookup_reg_0x2b(request.dpi, request.infrared);

    plan.slope = scan_slope_table(scan_step_period(request.dpi, plan.exposures));
    plan.acceleration = acceleration_entries(plan.slope);
    return plan;
}

auto ScanPlan::registers() const -> std::vector<RegisterWrite>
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
