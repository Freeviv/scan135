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
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace scan135::device {
namespace {

using test::FakeScanner;
using ::testing::Contains;
using ::testing::HasSubstr;
using ::testing::Not;

/** @brief RGB16 line data: value(pixel, channel, line) for `lines` x `width` pixels. */
auto image(std::size_t width, std::size_t lines,
           const std::function<std::uint16_t(std::size_t, std::size_t, std::size_t)>& value) -> usb::Bytes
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

/** @brief Offset probe line: optical black pixels 0..30 at `black`, the rest lit. */
auto probe(std::uint16_t black) -> usb::Bytes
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
    genesys::ScanRequest mode{600, genesys::FilmMode::Positive, false, 1};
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

    /** @brief Reads with known answers (see the test below). */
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

    [[nodiscard]] auto last_lamp_write() const -> std::string
    {
        const auto it = std::find_if(scanner.log.rbegin(), scanner.log.rend(),
                                     [](const std::string& l) { return l.rfind("WREG 003=", 0) == 0; });
        return it == scanner.log.rend() ? std::string{} : *it;
    }

    [[nodiscard]] auto count(const std::string& line) const -> long
    {
        return std::count(scanner.log.begin(), scanner.log.end(), line);
    }
};

TEST_F(CalibrationTest, ComputesValuesFromTheReads)
{
    queue_reads();
    const CalibrationResult r = calibrate(protocol, setup, constants, mode, timing);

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
    static_cast<void>(calibrate(protocol, setup, constants, mode, timing));
    // Offsets are 9-bit sign-magnitude, high bit in 0x5D.
    EXPECT_EQ(count("WREG 051=05 05d=01 05e=15"), 2); // -21 after pass 1 and after pass 2
    EXPECT_EQ(count("WREG 051=02 05d=00 05e=27"), 1); // gain 39 (R)
    EXPECT_EQ(count("WREG 051=05 05d=01 05e=02"), 1); // dark pedestal -2
    EXPECT_EQ(count("WREG 051=05 05d=00 05e=0a"), 1); // scan pedestal +10
}

TEST_F(CalibrationTest, UploadsDarkThenFinalShadingAndSwitchesLampOff)
{
    queue_reads();
    static_cast<void>(calibrate(protocol, setup, constants, mode, timing));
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
    static_cast<void>(calibrate(protocol, setup, constants, mode, timing));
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
    static_cast<void>(calibrate(protocol, setup, constants, mode, timing));
    for (const auto& line : scanner.log) {
        EXPECT_EQ(line.find("002=30"), std::string::npos) << line; // scan motor enable
        EXPECT_EQ(line.find("002=18"), std::string::npos) << line; // holder move
    }
}

TEST_F(CalibrationTest, DarkSensorStopsWithLampOff)
{
    queue_reads(0); // gain read without light
    EXPECT_THROW(static_cast<void>(calibrate(protocol, setup, constants, mode, timing)), std::runtime_error);
    EXPECT_EQ(last_lamp_write(), "WREG 003=00");
}

TEST_F(CalibrationTest, DataTimeoutStopsWithLampOff)
{
    scanner.reads[kRegStatus] = {0xD8, 0xDD}; // buffer never fills
    EXPECT_THROW(static_cast<void>(calibrate(protocol, setup, constants, mode, timing)), ProtocolError);
    EXPECT_THAT(scanner.log, Contains("WREG 003=20"));
    EXPECT_EQ(last_lamp_write(), "WREG 003=00");
}

TEST_F(CalibrationTest, DataTimeoutReportsRegistersBeforeLampOff)
{
    scanner.reads[kRegStatus] = {0xD8, 0xC9}; // open question C: engine started, no data
    scanner.reads[0x100] = {0xF2};
    scanner.reads[0x002] = {0x00};
    try {
        static_cast<void>(calibrate(protocol, setup, constants, mode, timing));
        FAIL() << "no timeout";
    }
    catch (const ProtocolError& e) {
        const std::string message = e.what();
        EXPECT_THAT(message, HasSubstr("timeout waiting for image data"));
        EXPECT_THAT(message, HasSubstr("100=f2 101=c9"));
        EXPECT_THAT(message, HasSubstr("002=00"));
        EXPECT_THAT(message, HasSubstr("102=??")); // unreadable registers do not hide the timeout
    }
    EXPECT_EQ(last_lamp_write(), "WREG 003=00");
}

TEST_F(CalibrationTest, RefusesBeforePowerOn)
{
    scanner.reads[kRegStatus] = {0x40};
    EXPECT_THROW(static_cast<void>(calibrate(protocol, setup, constants, mode, timing)), ProtocolError);
    EXPECT_EQ(scanner.log.size(), 1U); // only the status read
}

/**
 * @brief Toggle (IR) mode: every read holds two lines per line, IR exposure first.
 * The IR lines carry values that would give wrong AFE results if used.
 */
class ToggleCalibrationTest : public CalibrationTest {
protected:
    void SetUp() override
    {
        CalibrationTest::SetUp();
        constants.pixel_gain = {0x16000, 0x16000, 0x16000};
        constants.ir_pixel_gain = std::array<std::uint32_t, 3>{0xF000, 0xF000, 0xF000};
        mode.infrared = true;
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

    [[nodiscard]] auto position(const std::string& line) const -> std::ptrdiff_t
    {
        return std::find(scanner.log.begin(), scanner.log.end(), line) - scanner.log.begin();
    }
};

TEST_F(ToggleCalibrationTest, AfeValuesComeFromTheVisibleLine)
{
    const CalibrationResult r = calibrate(protocol, setup, constants, mode, timing);
    EXPECT_EQ(r.first_zero_offsets, (std::array<int, 3>{-21, -21, -21}));
    EXPECT_EQ(r.gain_codes, (std::array<std::uint8_t, 3>{39, 39, 39}));
    EXPECT_EQ(r.scan_offsets, (std::array<int, 3>{10, 10, 10}));
}

TEST_F(ToggleCalibrationTest, ShadingPerExposure)
{
    const CalibrationResult r = calibrate(protocol, setup, constants, mode, timing);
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
    static_cast<void>(calibrate(protocol, setup, constants, mode, timing));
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
    static_cast<void>(calibrate(protocol, setup, constants, mode, timing));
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

/**
 * @brief Registers in effect at the start of a calibration read, as recorded.
 * -1: not checked.
 */
struct ReadRegisters {
    std::size_t read; ///< 0/1 probes, 2 gain read, 3/4 probes again, 5 dark, 6 white
    long lincnt;      ///< 0x25..0x27
    long line_length; ///< 0x28..0x2A
    long reg_0x2b;
    long dpiset;    ///< 0x2C/0x2D
    long end_pixel; ///< 0x85..0x87
    long reg_0x1d;
    long acceleration; ///< 0xA4/0xA5 (= 0xAA/0xAB in the white read)
};

struct ModeCase {
    const char* name;
    genesys::ScanRequest mode;
    std::size_t shading_width;
    std::size_t table_bytes; ///< length of each shading upload
    std::vector<ReadRegisters> reads;
};

/**
 * @brief Values from recording05 (1200 dpi), recording03 (negative 600 dpi),
 * recording00 (7200 dpi) and the recording02 sweep (2400 dpi with IR),
 * decoded per read.
 */
auto mode_cases() -> const std::vector<ModeCase>&
{
    static const std::vector<ModeCase> cases{
        {"positive_1200",
         {1200, genesys::FilmMode::Positive, false, 1},
         1728,
         21064,
         {{0, 1, 10979, 3, 1200, 547, 0, 1},
          {2, 1, 12147, 31, 1200, 5219, 0, 1},
          {5, 128, 11283, 11, 400, 5219, 0, 1},
          {6, 128, 11283, 13, 400, 5219, 0, 11}}},
        {"negative_600",
         {600, genesys::FilmMode::Negative, false, 1},
         876,
         10672,
         {{0, 1, 10979, 3, 1200, 547, 0, 1},
          {2, 1, 12147, 31, 1200, 5219, 0, 1},
          {5, 128, 11070, -1, 200, 5291, 0, 1}, // 0x2B of the dark read varies between sessions
          {6, 128, 11070, 7, 200, 5291, 0, 11}}},
        {"positive_7200",
         {7200, genesys::FilmMode::Positive, false, 1},
         10368,
         126384,
         {{0, 1, 11107, 3, 1200, 547, 0, 1},
          {2, 1, 16035, 61, 1200, 10403, 0, 1},
          {5, 128, 16035, 61, 1200, 10403, 2, 1},
          {6, 128, 16035, 61, 1200, 10403, 2, 3}}},
        {"positive_2400_ir",
         {2400, genesys::FilmMode::Positive, true, 1},
         5184,
         63192,
         {{0, 2, 11063, 3, 1200, 547, 0, 1},
          {2, 2, 13399, 31, 1200, 5219, 0, 1},
          {5, 256, 13399, 31, 1200, 5219, 1, 1},
          {6, 256, 13399, 31, 1200, 5219, 1, 4}}},
    };
    return cases;
}

/** @brief Every line `times` times (toggle reads hold an IR and a visible line per line). */
auto repeated_lines(const usb::Bytes& data, std::size_t width, std::size_t times) -> usb::Bytes
{
    const std::size_t line_bytes = width * 6;
    usb::Bytes out;
    out.reserve(times * data.size());
    for (std::size_t at = 0; at < data.size(); at += line_bytes) {
        for (std::size_t i = 0; i < times; ++i) {
            out.insert(out.end(), data.begin() + static_cast<std::ptrdiff_t>(at),
                       data.begin() + static_cast<std::ptrdiff_t>(at + line_bytes));
        }
    }
    return out;
}

class CalibrationModeTest : public CalibrationTest, public ::testing::WithParamInterface<ModeCase> {
protected:
    void SetUp() override
    {
        CalibrationTest::SetUp();
        const ModeCase& c = GetParam();
        mode = c.mode;
        const std::size_t exposures = mode.infrared ? 2 : 1;
        if (mode.infrared) {
            constants.pixel_gain = {0x16000, 0x16000, 0x16000};
            constants.ir_pixel_gain = std::array<std::uint32_t, 3>{0xF000, 0xF000, 0xF000};
        }
        const auto flat = [](std::uint16_t v) {
            return [v](std::size_t x, std::size_t, std::size_t) { return x < 6 ? std::uint16_t{40} : v; };
        };
        const std::size_t w = c.shading_width;
        const std::size_t gain_width = mode.dpi == 7200 ? 10368 : 5184; // both CCD rows at 7200 dpi
        for (const auto& read :
             {probe(3000), probe(5540), image(gain_width, 1, flat(26000)), probe(6000), probe(11080)}) {
            scanner.bulk_responses.push_back(repeated_lines(read, read.size() / 6, exposures));
        }
        for (const std::uint16_t level : std::array<std::uint16_t, 3>{500, 54000, 40000}) {
            scanner.bulk_responses.push_back(repeated_lines(image(w, kShadingLines, flat(level)), w, exposures));
        }
    }

    /** @brief Register state at the start of each read (0x0F = 01), from the log. */
    [[nodiscard]] auto states_at_reads() const -> std::vector<std::map<std::uint16_t, std::uint8_t>>
    {
        std::vector<std::map<std::uint16_t, std::uint8_t>> states;
        std::map<std::uint16_t, std::uint8_t> state;
        for (const auto& line : scanner.log) {
            if (line.rfind("WREG ", 0) != 0) {
                continue;
            }
            for (std::size_t at = 5; at + 6 <= line.size(); at += 7) {
                const auto reg = static_cast<std::uint16_t>(std::stoul(line.substr(at, 3), nullptr, 16));
                const auto value = static_cast<std::uint8_t>(std::stoul(line.substr(at + 4, 2), nullptr, 16));
                state[reg] = value;
                if (reg == 0x0F && value == 0x01) {
                    states.push_back(state);
                }
            }
        }
        return states;
    }
};

TEST_P(CalibrationModeTest, ReadRegistersMatchTheRecording)
{
    static_cast<void>(calibrate(protocol, setup, constants, mode, timing));
    const auto states = states_at_reads();
    ASSERT_EQ(states.size(), 8U); // 4 probes, gain, dark, white, verification
    for (const ReadRegisters& r : GetParam().reads) {
        const auto& st = states.at(r.read);
        const auto value = [&st](std::uint16_t first, unsigned bytes) {
            long v = 0;
            for (unsigned i = 0; i < bytes; ++i) {
                v = (v << 8U) | st.at(static_cast<std::uint16_t>(first + i));
            }
            return v;
        };
        SCOPED_TRACE("read " + std::to_string(r.read));
        EXPECT_EQ(value(0x25, 3), r.lincnt);
        EXPECT_EQ(value(0x28, 3), r.line_length);
        if (r.reg_0x2b >= 0) {
            EXPECT_EQ(value(0x2B, 1), r.reg_0x2b);
        }
        EXPECT_EQ(value(0x2C, 2), r.dpiset);
        EXPECT_EQ(value(0x85, 3), r.end_pixel);
        EXPECT_EQ(value(0x1D, 1), r.reg_0x1d);
        EXPECT_EQ(value(0xA4, 2), r.acceleration);
        if (r.read == 6) {
            EXPECT_EQ(value(0xAA, 2), r.acceleration);
        }
    }
}

TEST_P(CalibrationModeTest, ShadingTablesHaveTheScanWidth)
{
    const CalibrationResult r = calibrate(protocol, setup, constants, mode, timing);
    const ModeCase& c = GetParam();
    EXPECT_EQ(r.mode.dpi, mode.dpi); // recorded for reuse
    EXPECT_EQ(r.mode.film, mode.film);
    EXPECT_EQ(r.mode.infrared, mode.infrared);
    EXPECT_EQ(r.shading.size(), c.shading_width * 3);
    const std::string upload = "addr=10014000 len=" + std::to_string(c.table_bytes);
    EXPECT_EQ(count("BULKHDR idx=0001 " + upload), 4);
    EXPECT_EQ(count("BULKHDR idx=0001 addr=10034000 len=" + std::to_string(c.table_bytes)), mode.infrared ? 4 : 0);
}

INSTANTIATE_TEST_SUITE_P(RecordedModes, CalibrationModeTest, ::testing::ValuesIn(mode_cases()),
                         [](const ::testing::TestParamInfo<ModeCase>& param) { return std::string(param.param.name); });

/**
 * @brief 3600 dpi without IR is not captured: expected values follow the rules all
 * recorded modes obey (NOTES.md): 2400 dpi IR with 0x28..0x2A + 44 and one exposure.
 */
auto derived_mode_cases() -> const std::vector<ModeCase>&
{
    static const std::vector<ModeCase> cases{
        {"positive_3600",
         {3600, genesys::FilmMode::Positive, false, 1},
         5184,
         63192,
         {{0, 1, 11107, 3, 1200, 547, 0, 1},
          {2, 1, 13443, 31, 1200, 5219, 0, 1},
          {5, 128, 13443, 31, 1200, 5219, 1, 1},
          {6, 128, 13443, 31, 1200, 5219, 1, 4}}},
    };
    return cases;
}

INSTANTIATE_TEST_SUITE_P(DerivedModes, CalibrationModeTest, ::testing::ValuesIn(derived_mode_cases()),
                         [](const ::testing::TestParamInfo<ModeCase>& param) { return std::string(param.param.name); });

TEST_F(CalibrationTest, RefusesUnsupportedModesBeforeTouchingTheDevice)
{
    mode.dpi = 300;
    EXPECT_THROW(static_cast<void>(calibrate(protocol, setup, constants, mode, timing)), std::invalid_argument);
    mode.dpi = 600;
    mode.infrared = true; // but constants without IR gains
    EXPECT_THROW(static_cast<void>(calibrate(protocol, setup, constants, mode, timing)), std::invalid_argument);
    EXPECT_TRUE(scanner.log.empty());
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
