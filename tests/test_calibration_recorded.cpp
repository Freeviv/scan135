#include "scan135/device/calibration_math.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

// The calibration math checked against the Windows driver with excerpts of
// real reads (recording01, 600 dpi colour; full_size_no_ir and full_size_ir).
// Instead of the complete reads (several MB) only the numbers the driver's
// values depend on are kept here:
//   - per offset probe and channel the mean of the optical black pixels 5..17
//     of the read's (visible) line,
//   - per channel the 95th percentile of the lit pixels of the gain read,
//   - for a few shading entries (unlit border pixels 0 and 2, lit pixels 100,
//     431, 800 and 863) the per-pixel trimmed means of the dark and white
//     reads and the entry the driver uploaded,
//   - for one entry the 128 raw dark and white samples of the IR exposure.
// The register sequence and which line or exposure feeds what are covered by
// the fake-scanner tests in test_calibration.cpp.

namespace scan135::device::calib {
namespace {

constexpr double kLineDark = 0x300;
constexpr std::size_t kEntries = 18;      // 6 pixels x 3 channels
constexpr std::size_t kColumnLines = 128; // lines of a shading read
constexpr double kLineGain = 0xD600;

/**
 * @brief One shading entry: index (pixel * 3 + channel), trimmed means of the dark
 * and white reads, and the uploaded {dark, gain}.
 */
struct RecordedEntry {
    std::size_t index;
    std::uint16_t dark_mean;
    std::uint16_t white_mean;
    std::uint16_t table_dark;
    std::uint16_t table_gain;
};

struct RecordedSession {
    /** @brief Optical black means: pass 1 at +128 and +255, pass 2 at +128 and +255. */
    std::array<std::array<double, 3>, 4> black;
    std::array<double, 3> gain_level; ///< p95 of the gain read
    // What the driver programmed.
    std::array<int, 3> first_zero_offsets;
    std::array<std::uint8_t, 3> gain_codes;
    std::array<int, 3> zero_offsets;
    std::array<int, 3> dark_offsets;
    std::array<int, 3> scan_offsets;
};

constexpr RecordedSession kNoIr{
    {{
        {2940.6923076923076, 2908.2307692307691, 2982.3846153846152},
        {5286.1538461538457, 5291.0769230769229, 5333.5384615384619},
        {6110.9230769230771, 4298, 5062.3846153846152},
        {11348.384615384615, 7985.1538461538457, 9317.9230769230762},
    }},
    {24787, 35390, 30333},
    {-31, -26, -32},
    {0x29, 0x1A, 0x21},
    {-20, -19, -22},
    {-2, 7, 0},
    {10, 24, 15},
};

constexpr RecordedSession kIr{
    {{
        {2836.0769230769229, 2807.6923076923076, 2887.2307692307691},
        {5261.3076923076924, 5278, 5322.6923076923076},
        {6393.9230769230771, 4466.3076923076924, 5274},
        {11972.307692307691, 8431.3076923076915, 9937.0769230769238},
    }},
    {23282, 33074, 28348},
    {-20, -16, -22},
    {0x2B, 0x1D, 0x24},
    {-17, -13, -15},
    {0, 11, 5},
    {11, 27, 18},
};

/** @brief No IR: the only table (0x14000), PIXELGAIN 0x14000, 0x14800, 0x15600. */
constexpr std::array<RecordedEntry, kEntries> kNoIrEntries{{
    {0, 267, 480, 267, 65535},
    {1, 459, 510, 459, 65535},
    {2, 393, 494, 393, 65535},
    {6, 514, 566, 514, 65535},
    {7, 605, 540, 605, 65535},
    {8, 568, 510, 568, 65535},
    {300, 455, 50074, 455, 26803},
    {301, 556, 48906, 556, 28130},
    {302, 518, 50844, 518, 28212},
    {1293, 470, 55048, 470, 24381},
    {1294, 571, 54410, 571, 25284},
    {1295, 536, 53835, 536, 26645},
    {2400, 440, 50749, 440, 26447},
    {2401, 547, 50397, 547, 27297},
    {2402, 519, 50098, 519, 28632},
    {2589, 465, 46584, 465, 28811},
    {2590, 568, 46761, 568, 29420},
    {2591, 532, 46639, 532, 30756},
}};

/** @brief IR mode, IR exposure: table at 0x14000, PIXELGAIN 0xF000 x 3. */
constexpr std::array<RecordedEntry, kEntries> kIrExposureEntries{{
    {0, 386, 472, 386, 65535},
    {1, 609, 505, 609, 65535},
    {2, 586, 488, 586, 65535},
    {6, 634, 1059, 634, 65535},
    {7, 747, 796, 747, 65535},
    {8, 769, 876, 769, 65535},
    {300, 585, 43313, 585, 23240},
    {301, 722, 29586, 722, 34023},
    {302, 730, 35865, 730, 28067},
    {1293, 591, 49869, 591, 20185},
    {1294, 718, 33938, 718, 29660},
    {1295, 725, 40999, 725, 24552},
    {2400, 577, 45545, 577, 22101},
    {2401, 719, 30393, 719, 33120},
    {2402, 732, 36819, 732, 27340},
    {2589, 580, 38468, 580, 26168},
    {2590, 717, 26074, 717, 38606},
    {2591, 734, 31454, 734, 32003},
}};

/** @brief IR mode, visible exposure: table at 0x34000, PIXELGAIN 0x16000 x 3. */
constexpr std::array<RecordedEntry, kEntries> kVisibleExposureEntries{{
    {0, 390, 461, 390, 65535},
    {1, 613, 494, 613, 65535},
    {2, 592, 482, 592, 65535},
    {6, 623, 566, 623, 65535},
    {7, 751, 538, 751, 65535},
    {8, 777, 482, 777, 65535},
    {300, 579, 49389, 579, 29893},
    {301, 719, 48198, 719, 30631},
    {302, 726, 50633, 726, 29158},
    {1293, 581, 54395, 581, 27142},
    {1294, 722, 53796, 722, 27444},
    {1295, 727, 53699, 727, 27493},
    {2400, 577, 50585, 577, 29186},
    {2401, 711, 49985, 711, 29536},
    {2402, 714, 50332, 714, 29333},
    {2589, 592, 46545, 592, 31719},
    {2590, 721, 46310, 721, 31880},
    {2591, 730, 46610, 730, 31675},
}};

/** @brief IR mode, IR exposure, entry 300 (pixel 100, R): the 128 raw samples. */
constexpr std::array<std::uint16_t, kColumnLines> kIrDarkColumn{
    {591, 554, 599, 602, 514, 400, 611, 526, 704, 568, 465, 587, 640, 594, 602, 548, 596, 610, 561, 529, 586, 546,
     502, 495, 559, 597, 618, 677, 655, 572, 456, 775, 557, 502, 573, 566, 655, 470, 582, 638, 553, 570, 623, 565,
     509, 703, 532, 627, 685, 498, 545, 701, 585, 558, 673, 595, 691, 594, 528, 627, 618, 749, 603, 620, 605, 480,
     534, 608, 549, 504, 484, 649, 565, 562, 580, 559, 711, 630, 644, 521, 598, 624, 484, 588, 658, 593, 666, 578,
     556, 559, 499, 611, 629, 437, 544, 530, 686, 628, 565, 628, 534, 653, 540, 699, 550, 500, 548, 621, 633, 622,
     657, 697, 561, 634, 515, 588, 543, 471, 534, 703, 548, 646, 617, 579, 612, 689, 606, 621}};
constexpr std::array<std::uint16_t, kColumnLines> kIrWhiteColumn{
    {42994, 43759, 42705, 43173, 42733, 43808, 44241, 42944, 42829, 44195, 44026, 43407, 43775, 43428, 43620, 42944,
     43350, 43631, 41697, 42631, 43233, 42522, 43423, 43439, 43386, 44100, 42650, 43405, 44156, 43212, 43113, 43174,
     42833, 43447, 43462, 43353, 43242, 44074, 44087, 43969, 43965, 42255, 43770, 44247, 42584, 43941, 43469, 42321,
     43310, 43360, 43198, 43018, 43247, 43917, 43923, 43328, 43044, 42772, 43147, 43364, 43450, 43751, 43112, 43933,
     43709, 43762, 43182, 43039, 43011, 43499, 42958, 42783, 43030, 42833, 43224, 43307, 43798, 43391, 42682, 43485,
     43260, 43083, 43355, 43180, 44113, 43076, 43710, 44494, 43644, 44925, 42661, 43985, 42889, 43379, 44136, 43044,
     43094, 42488, 43981, 43165, 43248, 43227, 43376, 43265, 41801, 41972, 42431, 43189, 43714, 43633, 42720, 43157,
     43456, 43062, 43820, 42834, 43935, 43040, 42419, 42811, 43548, 43101, 42920, 42543, 44105, 44460, 42616, 43306}};

void expect_afe_values(const RecordedSession& s)
{
    for (std::size_t c = 0; c < 3; ++c) {
        const auto& b = s.black;
        EXPECT_NEAR(black_offset(b[0][c], b[1][c]), s.first_zero_offsets[c], 1) << c;
        EXPECT_EQ(gain_code(s.gain_level[c], kLineGain), s.gain_codes[c]) << c;
        const int zero = black_offset(b[2][c], b[3][c]);
        const double slope = offset_slope(b[2][c], b[3][c]);
        EXPECT_NEAR(zero, s.zero_offsets[c], 1) << c;
        EXPECT_NEAR(pedestal_offset(zero, slope, kLineDark), s.dark_offsets[c], 1) << c;
        EXPECT_NEAR(pedestal_offset(zero, slope, kScanBlackLevel), s.scan_offsets[c], 1) << c;
    }
}

void expect_shading_entries(const std::array<RecordedEntry, kEntries>& entries,
                            const std::array<std::uint32_t, 3>& pixel_gain)
{
    for (const auto& e : entries) {
        EXPECT_EQ(e.dark_mean, e.table_dark) << e.index;
        EXPECT_EQ(shading_gain(pixel_gain[e.index % 3], e.white_mean), e.table_gain) << e.index;
    }
}

TEST(RecordedCalibration, AfeValuesWithoutIr)
{
    expect_afe_values(kNoIr);
}

TEST(RecordedCalibration, AfeValuesWithIr)
{
    expect_afe_values(kIr);
}

TEST(RecordedCalibration, ShadingWithoutIr)
{
    expect_shading_entries(kNoIrEntries, {0x14000, 0x14800, 0x15600});
}

TEST(RecordedCalibration, ShadingOfTheIrExposure)
{
    expect_shading_entries(kIrExposureEntries, {0xF000, 0xF000, 0xF000});
}

TEST(RecordedCalibration, ShadingOfTheVisibleExposure)
{
    expect_shading_entries(kVisibleExposureEntries, {0x16000, 0x16000, 0x16000});
}

TEST(RecordedCalibration, TrimmedMeansOfRealSamples)
{
    const std::vector<std::uint16_t> dark(kIrDarkColumn.begin(), kIrDarkColumn.end());
    const std::vector<std::uint16_t> white(kIrWhiteColumn.begin(), kIrWhiteColumn.end());
    const RecordedEntry& entry = kIrExposureEntries.at(6);
    ASSERT_EQ(entry.index, 300U);
    EXPECT_EQ(trimmed_mean(dark), entry.table_dark);
    EXPECT_EQ(trimmed_mean(white), entry.white_mean);
    EXPECT_EQ(shading_gain(0xF000, trimmed_mean(white)), entry.table_gain);
}

} // namespace
} // namespace scan135::device::calib
