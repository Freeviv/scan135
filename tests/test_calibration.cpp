#include "fake_scanner.hpp"
#include "scan135/device/calibration.hpp"
#include "scan135/device/power_on.hpp"
#include "scan135/error.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iterator>
#include <string>
#include <vector>

namespace scan135::device {
namespace {

using test::FakeScanner;
using ::testing::Contains;
using ::testing::HasSubstr;
using ::testing::Not;

/// RGB16 line data: value(pixel, channel, line) for `lines` x `width` pixels.
usb::Bytes image(std::size_t width, std::size_t lines,
                 const std::function<std::uint16_t(std::size_t, std::size_t, std::size_t)>& value)
{
    usb::Bytes out;
    out.reserve(width * lines * 6);
    for (std::size_t line = 0; line < lines; ++line) {
        for (std::size_t x = 0; x < width; ++x) {
            for (std::size_t c = 0; c < 3; ++c) {
                const std::uint16_t v = value(x, c, line);
                out.push_back(static_cast<std::uint8_t>(v & 0xFFU));
                out.push_back(static_cast<std::uint8_t>(v >> 8U));
            }
        }
    }
    return out;
}

/// Offset probe line: optical black pixels 0..30 at `black`, the rest lit.
usb::Bytes probe(std::uint16_t black)
{
    return image(512, 1,
                 [black](std::size_t x, std::size_t, std::size_t) { return x < 31 ? black : std::uint16_t{25000}; });
}

class CalibrationTest : public ::testing::Test {
protected:
    FakeScanner scanner;
    genesys::Protocol protocol{scanner};
    MotionTiming timing;
    std::vector<std::chrono::milliseconds> sleeps;
    CalibrationConstants constants; // defaults = the model file's values
    std::vector<genesys::RegisterWrite> setup{{0x01, 0x22}, {0x32, 0x9F}};

    void SetUp() override
    {
        timing.sleep = [this](std::chrono::milliseconds d) { sleeps.push_back(d); };
        scanner.reads[kRegStatus] = {0xD8, 0x9D}; // ready, then "data available" for every read
        scanner.reads[0x100] = {0xF0};
        scanner.reads[0x32] = {0x8F};
        scanner.reads[0x15] = {0x90};
        scanner.reads[0x3A] = {0x00};
        scanner.reads[0x36] = {0xFC};
        scanner.reads[0x33] = {0x8E};
    }

    /// Reads with known answers (see the test below).
    void queue_reads(std::uint16_t white_gain_read = 26000)
    {
        scanner.bulk_responses = {
            probe(3000), // pass 1, +128
            probe(5540), // pass 1, +255: slope 20 -> offset ceil(128 - 150 + 0.1) = -21
            image(5184, 1,
                  [white_gain_read](std::size_t x, std::size_t, std::size_t) {
                      return x < 6 ? std::uint16_t{500} : white_gain_read;
                  }),
            probe(6000),  // pass 2, +128
            probe(11080), // pass 2, +255: slope 40 -> -21; pedestals -21+19 = -2, -21+31 = 10
            image(kShadingWidth, kShadingLines,
                  [](std::size_t x, std::size_t c, std::size_t) {
                      return static_cast<std::uint16_t>(500 + (x % 7) + c);
                  }),
            image(kShadingWidth, kShadingLines,
                  [](std::size_t x, std::size_t, std::size_t) {
                      return x < 6 ? std::uint16_t{40} : std::uint16_t{54000};
                  }),
            image(kShadingWidth, kShadingLines,
                  [](std::size_t x, std::size_t, std::size_t) {
                      return x < 6 ? std::uint16_t{0} : std::uint16_t{40000};
                  }),
        };
    }

    [[nodiscard]] std::string last_lamp_write() const
    {
        const auto it = std::find_if(scanner.log.rbegin(), scanner.log.rend(),
                                     [](const std::string& l) { return l.rfind("WREG 003=", 0) == 0; });
        return it == scanner.log.rend() ? std::string{} : *it;
    }

    [[nodiscard]] long count(const std::string& line) const
    {
        return std::count(scanner.log.begin(), scanner.log.end(), line);
    }
};

TEST_F(CalibrationTest, ComputesValuesFromTheReads)
{
    queue_reads();
    const CalibrationResult r = calibrate(protocol, setup, constants, timing);

    EXPECT_EQ(r.first_zero_offsets, (std::array<int, 3>{-21, -21, -21}));
    EXPECT_EQ(r.gain_codes, (std::array<std::uint8_t, 3>{39, 39, 39})); // floor(75 - 75 * 26000 / 54784)
    EXPECT_EQ(r.zero_offsets, (std::array<int, 3>{-21, -21, -21}));
    EXPECT_EQ(r.dark_offsets, (std::array<int, 3>{-2, -2, -2}));
    EXPECT_EQ(r.scan_offsets, (std::array<int, 3>{10, 10, 10}));

    ASSERT_EQ(r.shading.size(), kShadingWidth * 3);
    EXPECT_EQ(r.shading[0].dark, 500);
    EXPECT_EQ(r.shading[(3 * 3) + 2].dark, 505); // pixel 3, B: 500 + 3 + 2
    EXPECT_EQ(r.shading[0].gain, 0xFFFF);        // unlit border
    EXPECT_EQ(r.shading[std::size_t{100} * 3].gain, 0x14000ULL * 0x4000 / 54000);
    EXPECT_EQ(r.shading[(std::size_t{100} * 3) + 2].gain, 0x15600ULL * 0x4000 / 54000);
    EXPECT_DOUBLE_EQ(r.white.mean[0], 54000);
    EXPECT_DOUBLE_EQ(r.verification.mean[1], 40000);
    EXPECT_DOUBLE_EQ(r.verification.deviation[1], 0.0);
}

TEST_F(CalibrationTest, ProgramsTheComputedAfeValues)
{
    queue_reads();
    static_cast<void>(calibrate(protocol, setup, constants, timing));
    // Offsets are 9-bit sign-magnitude, high bit in 0x5D.
    EXPECT_EQ(count("WREG 051=05 05d=01 05e=15"), 2); // -21 after pass 1 and after pass 2
    EXPECT_EQ(count("WREG 051=02 05d=00 05e=27"), 1); // gain 39 (R)
    EXPECT_EQ(count("WREG 051=05 05d=01 05e=02"), 1); // dark pedestal -2
    EXPECT_EQ(count("WREG 051=05 05d=00 05e=0a"), 1); // scan pedestal +10
}

TEST_F(CalibrationTest, UploadsDarkThenFinalShadingAndSwitchesLampOff)
{
    queue_reads();
    static_cast<void>(calibrate(protocol, setup, constants, timing));
    EXPECT_EQ(count("BULKHDR idx=0001 addr=10014000 len=10528"), 4); // dark, final, half, final
    // The dark-only table carries unity gains.
    ASSERT_GE(scanner.bulk_data.size(), 2U);
    EXPECT_EQ(scanner.bulk_data[0][2], 0x00);
    EXPECT_EQ(scanner.bulk_data[0][3], 0x40);
    // Lamp off for the dark read, on again, off at the end.
    EXPECT_EQ(count("WREG 003=30"), 2);
    EXPECT_EQ(last_lamp_write(), "WREG 003=00");
    EXPECT_THAT(scanner.log, Contains("WREG 015=80")); // shutter bit cleared
    // Shading reads use 0x01 = 0x23, plain reads 0x03.
    EXPECT_EQ(count("WREG 001=23"), 2);
    EXPECT_EQ(count("WREG 001=03"), 6);
    EXPECT_THAT(scanner.log, Not(Contains(HasSubstr("00f=01 ")))); // start is always written alone
    EXPECT_EQ(count("WREG 00f=01"), 8);
}

TEST_F(CalibrationTest, RestoresGpioAndFinalTable)
{
    queue_reads();
    static_cast<void>(calibrate(protocol, setup, constants, timing));
    const std::vector<std::string> tail(scanner.log.end() - 4, scanner.log.end());
    EXPECT_EQ(tail, (std::vector<std::string>{"WREG 03a=00", "WREG 036=fc", "WREG 033=8e", "WREG 032=8f"}));
    // The last upload is the final table, not the half-gain one.
    ASSERT_GE(scanner.bulk_data.size(), 2U);
    const usb::Bytes& last = scanner.bulk_data.back();
    const auto gain_of = [&last](std::size_t entry) {
        const std::size_t offset = ((entry / 126) * 512) + ((entry % 126) * 4) + 2;
        return static_cast<unsigned>(last[offset] | (last[offset + 1] << 8U));
    };
    EXPECT_EQ(gain_of(std::size_t{100} * 3), 0x14000U * 0x4000U / 54000U);
}

TEST_F(CalibrationTest, NoMotorMove)
{
    queue_reads();
    static_cast<void>(calibrate(protocol, setup, constants, timing));
    for (const auto& line : scanner.log) {
        EXPECT_EQ(line.find("002=30"), std::string::npos) << line; // scan motor enable
        EXPECT_EQ(line.find("002=18"), std::string::npos) << line; // holder move
    }
}

TEST_F(CalibrationTest, DarkSensorStopsWithLampOff)
{
    queue_reads(0); // gain read without light
    EXPECT_THROW(static_cast<void>(calibrate(protocol, setup, constants, timing)), std::runtime_error);
    EXPECT_EQ(last_lamp_write(), "WREG 003=00");
}

TEST_F(CalibrationTest, DataTimeoutStopsWithLampOff)
{
    scanner.reads[kRegStatus] = {0xD8, 0xDD}; // buffer never fills
    EXPECT_THROW(static_cast<void>(calibrate(protocol, setup, constants, timing)), ProtocolError);
    EXPECT_THAT(scanner.log, Contains("WREG 003=20"));
    EXPECT_EQ(last_lamp_write(), "WREG 003=00");
}

TEST_F(CalibrationTest, RefusesBeforePowerOn)
{
    scanner.reads[kRegStatus] = {0x40};
    EXPECT_THROW(static_cast<void>(calibrate(protocol, setup, constants, timing)), ProtocolError);
    EXPECT_EQ(scanner.log.size(), 1U); // only the status read
}

/// Toggle (IR) mode: every read holds two lines per line, IR exposure first.
/// The IR lines carry values that would give wrong AFE results if used.
class ToggleCalibrationTest : public CalibrationTest {
protected:
    void SetUp() override
    {
        CalibrationTest::SetUp();
        constants.pixel_gain = {0x16000, 0x16000, 0x16000};
        constants.ir_pixel_gain = std::array<std::uint32_t, 3>{0xF000, 0xF000, 0xF000};
        scanner.reads[0x32] = {0xBF}; // IR LED bit (0x20) set by the mode setup
        const auto toggle = [](std::size_t width, std::size_t lines, std::uint16_t ir, std::uint16_t visible,
                               std::uint16_t border) {
            return image(width, 2 * lines, [=](std::size_t x, std::size_t c, std::size_t line) {
                if (x < 6) {
                    return border;
                }
                return static_cast<std::uint16_t>((line % 2 == 0 ? ir : visible) + c);
            });
        };
        const auto toggle_probe = [](std::uint16_t ir_black, std::uint16_t black) {
            return image(512, 2, [=](std::size_t x, std::size_t, std::size_t line) {
                if (x >= 31) {
                    return std::uint16_t{25000};
                }
                return line == 0 ? ir_black : black;
            });
        };
        scanner.bulk_responses = {
            toggle_probe(9000, 3000),
            toggle_probe(9000, 5540), // visible: slope 20 -> offset -21 (IR lines would give another)
            toggle(5184, 1, 60000, 26000, 500),
            toggle_probe(9000, 6000),
            toggle_probe(9000, 11080),
            toggle(kShadingWidth, kShadingLines, 300, 500, 0),
            toggle(kShadingWidth, kShadingLines, 30000, 54000, 40),
            toggle(kShadingWidth, kShadingLines, 15000, 40000, 0),
        };
    }

    [[nodiscard]] std::ptrdiff_t position(const std::string& line) const
    {
        return std::find(scanner.log.begin(), scanner.log.end(), line) - scanner.log.begin();
    }
};

TEST_F(ToggleCalibrationTest, AfeValuesComeFromTheVisibleLine)
{
    const CalibrationResult r = calibrate(protocol, setup, constants, timing);
    EXPECT_EQ(r.first_zero_offsets, (std::array<int, 3>{-21, -21, -21}));
    EXPECT_EQ(r.gain_codes, (std::array<std::uint8_t, 3>{39, 39, 39}));
    EXPECT_EQ(r.scan_offsets, (std::array<int, 3>{10, 10, 10}));
}

TEST_F(ToggleCalibrationTest, ShadingPerExposure)
{
    const CalibrationResult r = calibrate(protocol, setup, constants, timing);
    ASSERT_TRUE(r.infrared());
    ASSERT_EQ(r.shading.size(), kShadingWidth * 3);
    ASSERT_EQ(r.ir_shading.size(), kShadingWidth * 3);
    EXPECT_EQ(r.shading[std::size_t{100} * 3].dark, 500);
    EXPECT_EQ(r.ir_shading[std::size_t{100} * 3].dark, 300);
    EXPECT_EQ(r.shading[std::size_t{100} * 3].gain, 0x16000ULL * 0x4000 / 54000);
    EXPECT_EQ(r.ir_shading[std::size_t{100} * 3].gain, 0xF000ULL * 0x4000 / 30000);
    EXPECT_DOUBLE_EQ(r.white.mean[0], 54000);
    EXPECT_DOUBLE_EQ(r.ir_white.mean[0], 30000);
    EXPECT_DOUBLE_EQ(r.verification.mean[1], 40001);
    EXPECT_DOUBLE_EQ(r.ir_verification.mean[1], 15001);
}

TEST_F(ToggleCalibrationTest, UploadsBothTablesIrFirst)
{
    static_cast<void>(calibrate(protocol, setup, constants, timing));
    EXPECT_EQ(count("BULKHDR idx=0001 addr=10014000 len=10528"), 4);
    EXPECT_EQ(count("BULKHDR idx=0001 addr=10034000 len=10528"), 4);
    // Dark tables: 0x14000 holds the IR exposure (300), 0x34000 the visible one (500).
    ASSERT_GE(scanner.bulk_data.size(), 2U);
    const auto first_dark = [](const usb::Bytes& table) {
        const std::size_t entry = std::size_t{100} * 3;
        const std::size_t offset = ((entry / 126) * 512) + ((entry % 126) * 4);
        return static_cast<unsigned>(table.at(offset) | (table.at(offset + 1) << 8U));
    };
    EXPECT_EQ(first_dark(scanner.bulk_data[0]), 300U);
    EXPECT_EQ(first_dark(scanner.bulk_data[1]), 500U);
}

TEST_F(ToggleCalibrationTest, IrLedOffForTheDarkRead)
{
    static_cast<void>(calibrate(protocol, setup, constants, timing));
    const auto off = position("WREG 019=00");
    const auto dark_upload = position("BULKHDR idx=0001 addr=10014000 len=10528");
    const auto on = position("WREG 019=08");
    EXPECT_LT(position("WREG 003=20"), off);
    EXPECT_LT(off, position("WREG 032=9f")); // bit 5 cleared
    EXPECT_LT(off, dark_upload);
    EXPECT_LT(dark_upload, on);
    EXPECT_LT(on, position("WREG 001=23")); // before the white read
    EXPECT_THAT(scanner.log, Contains("WREG 032=bf"));
}

TEST(CalibrationMath, ExposureLinesSplitsAlternatingLines)
{
    // 2 pixels wide: 6 samples per line, 4 lines.
    std::vector<std::uint16_t> samples;
    for (std::uint16_t line = 0; line < 4; ++line) {
        samples.insert(samples.end(), 6, line);
    }
    EXPECT_EQ(calib::exposure_lines(samples, 2, 2, 0),
              (std::vector<std::uint16_t>{0, 0, 0, 0, 0, 0, 2, 2, 2, 2, 2, 2}));
    EXPECT_EQ(calib::exposure_lines(samples, 2, 2, 1),
              (std::vector<std::uint16_t>{1, 1, 1, 1, 1, 1, 3, 3, 3, 3, 3, 3}));
    EXPECT_EQ(calib::exposure_lines(samples, 2, 1, 0), samples);
    EXPECT_THROW(static_cast<void>(calib::exposure_lines(samples, 2, 2, 2)), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(calib::exposure_lines(samples, 2, 3, 0)), std::invalid_argument);
}

TEST(CalibrationConfig, ToggleModeHasSixPixelGains)
{
    config::Settings mode;
    mode["opticalblack"] = std::string("5,17");
    mode["linedark"] = std::string("0x300,0x300,0x300");
    mode["linegain"] = std::string("0xd600,0xd600,0xd600");
    mode["pixelgain"] = std::string("0xf000,0xf000,0xf000,0x16000,0x16000,0x16000");
    const CalibrationConstants k = calibration_constants(mode);
    EXPECT_EQ(k.ir_pixel_gain.value_or(std::array<std::uint32_t, 3>{}),
              (std::array<std::uint32_t, 3>{0xF000, 0xF000, 0xF000}));
    EXPECT_EQ(k.pixel_gain[0], 0x16000U);

    mode["pixelgain"] = std::string("0xf000,0xf000,0xf000,0x16000");
    EXPECT_THROW(static_cast<void>(calibration_constants(mode)), ConfigError);
    mode["pixelgain"] = std::string("0,0x14800,0x15600");
    EXPECT_THROW(static_cast<void>(calibration_constants(mode)), ConfigError);
}

TEST(CalibrationConfig, ConstantsFromSettings)
{
    config::Settings mode;
    mode["opticalblack"] = std::string("5,17");
    mode["linedark"] = std::string("0x300,0x300,0x300");
    mode["linegain"] = std::string("0xd600,0xd600,0xd600");
    mode["pixelgain"] = std::string("0x14000,0x14800,0x15600");
    mode["@"] = std::vector<std::uint8_t>{0x00, 0xF8, 0x01, 0x80};
    const CalibrationConstants k = calibration_constants(mode);
    EXPECT_EQ(k.optical_black_first, 5U);
    EXPECT_EQ(k.optical_black_last, 17U);
    EXPECT_DOUBLE_EQ(k.line_dark, 768);
    EXPECT_DOUBLE_EQ(k.line_gain, 54784);
    EXPECT_EQ(k.pixel_gain[2], 0x15600U);
    EXPECT_EQ(k.afe_reg0, 0xF8);

    mode.erase("pixelgain");
    EXPECT_THROW(static_cast<void>(calibration_constants(mode)), ConfigError);
}

TEST(CalibrationConfig, SetupRegistersUseRecordedOverrides)
{
    config::Settings mode;
    mode["0"] = std::vector<std::uint8_t>{0x0B, 0x6C, 0x7E, 0x75, 0x7F, 0x30, 0x32, 0x9F};
    mode["114"] = std::vector<std::uint8_t>{0x80};
    const auto writes = calibration_setup_registers(mode);
    const auto value = [&writes](std::uint16_t reg) {
        const auto it = std::find_if(writes.begin(), writes.end(), [reg](const auto& w) { return w.address == reg; });
        return it == writes.end() ? -1 : it->value;
    };
    EXPECT_EQ(value(0x0B), 0x8C);
    EXPECT_EQ(value(0x7E), 0x36);
    EXPECT_EQ(value(0x7F), 0xB0);
    EXPECT_EQ(value(0x8D), 0x00);
    EXPECT_EQ(value(0x32), 0x9F);
    EXPECT_EQ(value(0x114), -1); // high bank left out, as recorded
}

} // namespace
} // namespace scan135::device

// --- optional: the recorded calibration reads of recording01/full_size_no_ir ---
// Set SCAN135_CALIBRATION_READS to a directory with the driver's reads, named
// as tools/capture/extract_bulk_in.py writes them (005_idx0_3072.bin ...
// 012_idx0_663552.bin), and its final shading upload as shading_final.bin.

namespace scan135::device {
namespace {

usb::Bytes load(const std::string& path)
{
    std::ifstream file(path, std::ios::binary);
    return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

TEST_F(CalibrationTest, RecordedReadsGiveRecordedValues)
{
    const char* dir = std::getenv("SCAN135_CALIBRATION_READS"); // NOLINT(concurrency-mt-unsafe)
    if (dir == nullptr) {
        GTEST_SKIP() << "SCAN135_CALIBRATION_READS not set";
    }
    const std::string base = std::string(dir) + "/";
    for (const char* name :
         {"005_idx0_3072.bin", "006_idx0_3072.bin", "007_idx0_31104.bin", "008_idx0_3072.bin", "009_idx0_3072.bin",
          "010_idx0_663552.bin", "012_idx0_663552.bin", "012_idx0_663552.bin"}) {
        scanner.bulk_responses.push_back(load(base + name));
        ASSERT_FALSE(scanner.bulk_responses.back().empty()) << name;
    }
    const CalibrationResult r = calibrate(protocol, setup, constants, timing);

    // What the Windows driver programmed in that session.
    EXPECT_EQ(r.gain_codes, (std::array<std::uint8_t, 3>{0x29, 0x1A, 0x21}));
    const std::array<int, 3> first{-31, -26, -32};
    const std::array<int, 3> zero{-20, -19, -22};
    const std::array<int, 3> dark{-2, 7, 0};
    const std::array<int, 3> scan{10, 24, 15};
    for (std::size_t c = 0; c < 3; ++c) {
        EXPECT_NEAR(r.first_zero_offsets[c], first[c], 1) << c;
        EXPECT_NEAR(r.zero_offsets[c], zero[c], 1) << c;
        EXPECT_NEAR(r.dark_offsets[c], dark[c], 1) << c;
        EXPECT_NEAR(r.scan_offsets[c], scan[c], 1) << c;
    }

    // The shading table must equal the driver's upload, except the unused bytes.
    const usb::Bytes recorded = load(base + "shading_final.bin");
    const usb::Bytes ours = calib::shading_table_bytes(r.shading);
    ASSERT_EQ(ours.size(), 10528U);
    ASSERT_GE(recorded.size(), ours.size());
    std::size_t differences = 0;
    for (std::size_t i = 0; i < ours.size(); ++i) {
        if (i % calib::kShadingBlockBytes < calib::kShadingEntriesPerBlock * calib::kShadingEntryBytes) {
            differences += ours[i] != recorded[i] ? 1U : 0U;
        }
    }
    EXPECT_EQ(differences, 0U);
}

/// Recorded toggle (IR) reads of recording01/full_size_ir, extracted with the
/// files named after their bulk transfer number: 005..009 the probes and the
/// gain read, 010 dark, 013 white, 014/015 the final tables (0x14000 IR,
/// 0x34000 visible).
TEST_F(CalibrationTest, RecordedToggleReadsGiveRecordedValues)
{
    const char* dir = std::getenv("SCAN135_CALIBRATION_READS_IR"); // NOLINT(concurrency-mt-unsafe)
    if (dir == nullptr) {
        GTEST_SKIP() << "SCAN135_CALIBRATION_READS_IR not set";
    }
    const std::string base = std::string(dir) + "/";
    for (const char* name : {"005_in_10000000_6144.bin", "006_in_10000000_6144.bin", "007_in_10000000_62208.bin",
                             "008_in_10000000_6144.bin", "009_in_10000000_6144.bin", "010_in_10000000_1327104.bin",
                             "013_in_10000000_1327104.bin", "013_in_10000000_1327104.bin"}) {
        scanner.bulk_responses.push_back(load(base + name));
        ASSERT_FALSE(scanner.bulk_responses.back().empty()) << name;
    }
    constants.pixel_gain = {0x16000, 0x16000, 0x16000};
    constants.ir_pixel_gain = std::array<std::uint32_t, 3>{0xF000, 0xF000, 0xF000};
    const CalibrationResult r = calibrate(protocol, setup, constants, timing);

    // What the Windows driver programmed in that session.
    EXPECT_EQ(r.gain_codes, (std::array<std::uint8_t, 3>{0x2B, 0x1D, 0x24}));
    const std::array<int, 3> first{-20, -16, -22};
    const std::array<int, 3> zero{-17, -13, -15};
    const std::array<int, 3> dark{0, 11, 5};
    const std::array<int, 3> scan{11, 27, 18};
    for (std::size_t c = 0; c < 3; ++c) {
        EXPECT_NEAR(r.first_zero_offsets[c], first[c], 1) << c;
        EXPECT_NEAR(r.zero_offsets[c], zero[c], 1) << c;
        EXPECT_NEAR(r.dark_offsets[c], dark[c], 1) << c;
        EXPECT_NEAR(r.scan_offsets[c], scan[c], 1) << c;
    }

    const auto differences = [](const usb::Bytes& ours, const usb::Bytes& recorded) {
        std::size_t count = 0;
        for (std::size_t i = 0; i < ours.size(); ++i) {
            if (i % calib::kShadingBlockBytes < calib::kShadingEntriesPerBlock * calib::kShadingEntryBytes) {
                count += ours[i] != recorded.at(i) ? 1U : 0U;
            }
        }
        return count;
    };
    ASSERT_TRUE(r.infrared());
    EXPECT_EQ(differences(calib::shading_table_bytes(r.ir_shading), load(base + "014_out_10014000_10528.bin")), 0U);
    EXPECT_EQ(differences(calib::shading_table_bytes(r.shading), load(base + "015_out_10034000_10528.bin")), 0U);
}

} // namespace
} // namespace scan135::device
