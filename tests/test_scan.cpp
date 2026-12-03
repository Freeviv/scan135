#include "fake_scanner.hpp"
#include "scan135/device/power_on.hpp"
#include "scan135/device/scan.hpp"
#include "scan135/error.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <string>
#include <vector>

namespace scan135::device {
namespace {

using test::FakeScanner;
using ::testing::Contains;
using ::testing::ElementsAre;
using ::testing::HasSubstr;
using ::testing::Not;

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

auto probe(std::uint16_t black) -> usb::Bytes
{
    return image(512, 1,
                 [black](std::size_t x, std::size_t, std::size_t) { return x < 31 ? black : std::uint16_t{25000}; });
}

class ScanTest : public ::testing::Test {
protected:
    FakeScanner scanner;
    genesys::Protocol protocol{scanner};
    MotionTiming timing;
    CalibrationConstants constants;
    std::vector<genesys::RegisterWrite> setup{{0x01, 0x22}};
    genesys::ScanPlan plan = genesys::plan_scan({600, genesys::FilmMode::Positive, false, 200});
    ScanOptions options;
    std::vector<std::vector<std::uint16_t>> lines;
    /**
     * @brief 0x101 from the last line on, as on the hardware: 0xD5 after the scan,
     * 0xD1/0xF1 while the holder travels back (AGOHOME), 0xF8 once home.
     */
    std::deque<std::uint8_t> status_after_scan{0xD5, 0xD1, 0xF1, 0xF8};
    LineSink sink = [this](const std::vector<std::uint16_t>& line) {
        lines.push_back(line);
        if (lines.size() == plan.request.lines) {
            scanner.reads[kRegStatus] = status_after_scan;
        }
    };

    void SetUp() override
    {
        timing.sleep = [](std::chrono::milliseconds) {};
        scanner.reads[kRegGpioInputs] = {0xF7}; // holder inside
        scanner.reads[kRegStatus] = {0xD8, 0x9D};
        scanner.reads[0x100] = {0xF0};
        scanner.reads[0x32] = {0x8F};
        scanner.reads[0x15] = {0x90};
        scanner.reads[0x3A] = {0x00};
        scanner.reads[0x36] = {0xFC};
        scanner.reads[0x33] = {0x0E};
    }

    void queue_calibration(std::size_t shading_width = kShadingWidth)
    {
        const auto flat = [](std::uint16_t v) {
            return [v](std::size_t x, std::size_t, std::size_t) { return x < 6 ? std::uint16_t{100} : v; };
        };
        scanner.bulk_responses = {probe(3000),
                                  probe(5540),
                                  image(5184, 1, flat(26000)),
                                  probe(6000),
                                  probe(11080),
                                  image(shading_width, kShadingLines, flat(500)),
                                  image(shading_width, kShadingLines, flat(54000)),
                                  image(shading_width, kShadingLines, flat(40000))};
    }

    /**
     * @brief Raw scan stream: sample = 1000 * channel + raw line number, so the
     * aligned output shows which raw line each channel came from.
     */
    void queue_scan()
    {
        const std::size_t width = plan.geometry.transfer_pixels;
        std::size_t line = 0;
        while (line < plan.stream_lines) {
            const std::size_t n = std::min(lines_per_block(plan), plan.stream_lines - line);
            const std::size_t first = line;
            scanner.bulk_responses.push_back(image(width, n, [first](std::size_t, std::size_t c, std::size_t l) {
                return static_cast<std::uint16_t>((1000 * c) + first + l);
            }));
            line += n;
        }
    }

    [[nodiscard]] auto last_lamp_write() const -> std::string
    {
        const auto it = std::find_if(scanner.log.rbegin(), scanner.log.rend(),
                                     [](const std::string& l) { return l.rfind("WREG 003=", 0) == 0; });
        return it == scanner.log.rend() ? std::string{} : *it;
    }
};

TEST_F(ScanTest, ReadsBlocksAndAlignsLines)
{
    queue_calibration();
    queue_scan();
    const ScanReport report = scan(protocol, setup, constants, plan, options, timing, sink);

    EXPECT_EQ(plan.stream_lines, 204U); // 200 lines + 4 colour delay
    EXPECT_EQ(report.raw_lines, 204U);
    EXPECT_EQ(report.output_lines, 200U);
    ASSERT_EQ(lines.size(), 200U);
    ASSERT_EQ(lines[0].size(), 864U * 3);
    // R lags B by 4 lines and G by 2 (NOTES.md): aligned line 0 takes R from
    // raw line 4, G from raw line 2 and B from raw line 0 - or the other way
    // round; either way the three channels differ by the delays.
    const int r = lines[0][0];
    const int g = lines[0][1] - 1000;
    const int b = lines[0][2] - 2000;
    EXPECT_EQ(std::abs(r - b), 4);
    EXPECT_EQ(std::abs(g - b), 2);

    // Blocks of 101 lines, the first one announced with wIndex 8.
    const std::string bytes = std::to_string(101 * 864 * 6);
    EXPECT_THAT(scanner.log, Contains("BULKHDR idx=0008 addr=10000000 len=" + bytes));
    EXPECT_THAT(scanner.log, Contains("BULKHDR idx=0000 addr=10000000 len=" + bytes));
    EXPECT_THAT(scanner.log, Contains("BULKHDR idx=0000 addr=10000000 len=" + std::to_string(2 * 864 * 6)));
}

TEST_F(ScanTest, MirrorsLinesWhenAsked)
{
    queue_calibration();
    // Sample = 10 * x + channel, the same on every line.
    const std::size_t width = plan.geometry.transfer_pixels;
    std::size_t line = 0;
    while (line < plan.stream_lines) {
        const std::size_t n = std::min(lines_per_block(plan), plan.stream_lines - line);
        scanner.bulk_responses.push_back(image(width, n, [](std::size_t x, std::size_t c, std::size_t) {
            return static_cast<std::uint16_t>((10 * x) + c);
        }));
        line += n;
    }
    options.horizontal_mirror = true;
    static_cast<void>(scan(protocol, setup, constants, plan, options, timing, sink));
    ASSERT_EQ(lines.at(0).size(), 3 * width);
    // Last pixel first, channel order kept.
    EXPECT_EQ(lines[0][0], 10 * (width - 1));
    EXPECT_EQ(lines[0][1], (10 * (width - 1)) + 1);
    EXPECT_EQ(lines[0][2], (10 * (width - 1)) + 2);
    EXPECT_EQ(lines[0][(3 * width) - 3], 0);
    EXPECT_EQ(lines[0][(3 * width) - 1], 2);
}

TEST_F(ScanTest, WaitsUntilTheHolderIsHome)
{
    queue_calibration();
    queue_scan();
    const ScanReport report = scan(protocol, setup, constants, plan, options, timing, sink);
    EXPECT_EQ(report.status_after, 0xD5);
    EXPECT_EQ(report.status_home, 0xF8);
    // The lamp goes off at once; 0x101 is polled while the holder returns
    // (D1, F1, F8). Only then the clocks go idle (as the Windows driver, which
    // leaves them during the return) and the GPIOs are restored: restoring the
    // state init() leaves with a holder inside stopped the return (2026-12-03).
    const auto end_scan = std::find(scanner.log.rbegin(), scanner.log.rend(), "OUT 008d/0000");
    ASSERT_NE(end_scan, scanner.log.rend());
    const auto home_poll = std::find(scanner.log.rbegin(), end_scan, "RREG 101");
    ASSERT_NE(home_poll, end_scan);
    EXPECT_EQ(std::count(home_poll, end_scan, std::string("RREG 101")), 4); // after the scan, D1, F1, F8
    EXPECT_EQ(std::count_if(home_poll, end_scan,
                            [](const std::string& line) {
                                return line.rfind("8C ", 0) == 0 || line.rfind("WREG 032", 0) == 0 ||
                                       line.rfind("WREG 033", 0) == 0;
                            }),
              0);
    EXPECT_THAT(std::vector<std::string>(home_poll.base(), scanner.log.end()),
                ElementsAre("8C 10=0d", "8C 13=0d", "WREG 03a=00", "WREG 036=fc", "WREG 033=0e", "WREG 032=8f"));
}

TEST_F(ScanTest, ReusesACalibrationWithoutReadingAgain)
{
    queue_calibration();
    queue_scan();
    const ScanReport first = scan(protocol, setup, constants, plan, options, timing, sink);
    EXPECT_EQ(first.calibration.mode.dpi, 600U);

    // Second scan: only scan data is queued, so any calibration read would
    // consume it and the scan would come out short.
    scanner.log.clear();
    scanner.reads[kRegStatus] = {0xD8, 0x9D};
    lines.clear();
    queue_scan();
    std::vector<std::chrono::milliseconds> sleeps;
    timing.sleep = [&sleeps](std::chrono::milliseconds ms) { sleeps.push_back(ms); };
    const ScanReport second = scan(protocol, setup, constants, first.calibration, plan, options, timing, sink);

    EXPECT_EQ(second.output_lines, plan.request.lines);
    EXPECT_EQ(lines.size(), plan.request.lines);
    EXPECT_EQ(second.calibration.gain_codes, first.calibration.gain_codes);
    const std::string upload = "BULKHDR idx=0001 addr=10014000 len=" + std::to_string(10528);
    EXPECT_EQ(std::count(scanner.log.begin(), scanner.log.end(), upload), 1); // the stored table, once
    EXPECT_THAT(sleeps, Contains(std::chrono::milliseconds{2000}));            // lamp settle
    EXPECT_EQ(last_lamp_write(), "WREG 003=00");
}

TEST_F(ScanTest, RefusesACalibrationOfAnotherModeBeforeTouchingTheDevice)
{
    queue_calibration();
    queue_scan();
    const ScanReport first = scan(protocol, setup, constants, plan, options, timing, sink);
    scanner.log.clear();
    const auto negative = genesys::plan_scan({600, genesys::FilmMode::Negative, false, 200});
    EXPECT_THROW(static_cast<void>(scan(protocol, setup, constants, first.calibration, negative, options, timing, sink)),
                 std::invalid_argument);
    CalibrationResult truncated = first.calibration;
    truncated.shading.pop_back();
    EXPECT_THROW(static_cast<void>(scan(protocol, setup, constants, truncated, plan, options, timing, sink)),
                 std::invalid_argument);
    EXPECT_TRUE(scanner.log.empty());
}

TEST_F(ScanTest, HolderStoppingBeforeHomeIsAnError)
{
    // Full-holder 7200 dpi scan on the hardware (2026-12-02): the return ended at
    // 0xD8 (motor off, FEEDFSH clear) with the holder still out at the back.
    queue_calibration();
    queue_scan();
    status_after_scan = {0xD5, 0xD1, 0xD8};
    try {
        static_cast<void>(scan(protocol, setup, constants, plan, options, timing, sink));
        FAIL() << "expected ProtocolError";
    }
    catch (const ProtocolError& e) {
        EXPECT_THAT(e.what(), HasSubstr("before reaching home"));
    }
    EXPECT_THAT(scanner.log, Contains("8C 13=0d")); // clocks idle even then
    EXPECT_EQ(scanner.log.back(), "WREG 032=8f");    // and the GPIOs restored
}

TEST_F(ScanTest, HolderNotReturningIsAnError)
{
    queue_calibration();
    queue_scan();
    status_after_scan = {0xD5, 0xD1}; // motor never stops
    scanner.reads[0x02] = {0x30};
    timing.home_timeout = std::chrono::milliseconds{30};
    EXPECT_THROW(static_cast<void>(scan(protocol, setup, constants, plan, options, timing, sink)), ProtocolError);
    EXPECT_EQ(last_lamp_write(), "WREG 003=00");
    // Motor off, then clocks idle and GPIOs restored.
    EXPECT_THAT(std::vector<std::string>(scanner.log.end() - 7, scanner.log.end()),
                ElementsAre("WREG 002=20", "8C 10=0d", "8C 13=0d", "WREG 03a=00", "WREG 036=fc", "WREG 033=0e",
                            "WREG 032=8f"));
}

/** @brief Every line twice: toggle reads hold an IR and a visible line per line. */
auto doubled(const usb::Bytes& data, std::size_t width) -> usb::Bytes
{
    const std::size_t line_bytes = width * 6;
    usb::Bytes out;
    out.reserve(2 * data.size());
    for (std::size_t at = 0; at < data.size(); at += line_bytes) {
        const auto first = data.begin() + static_cast<std::ptrdiff_t>(at);
        const auto last = first + static_cast<std::ptrdiff_t>(line_bytes);
        out.insert(out.end(), first, last);
        out.insert(out.end(), first, last);
    }
    return out;
}

class IrScanTest : public ScanTest {
protected:
    void SetUp() override
    {
        ScanTest::SetUp();
        plan = genesys::plan_scan({600, genesys::FilmMode::Positive, true, 200});
        constants.pixel_gain = {0x16000, 0x16000, 0x16000};
        constants.ir_pixel_gain = std::array<std::uint32_t, 3>{0xF000, 0xF000, 0xF000};
        queue_calibration();
        const std::array<std::size_t, 8> widths{512, 512, 5184, 512, 512, kShadingWidth, kShadingWidth, kShadingWidth};
        for (std::size_t i = 0; i < widths.size(); ++i) {
            scanner.bulk_responses[i] = doubled(scanner.bulk_responses[i], widths[i]);
        }
        queue_ir_scan();
    }

    /**
     * @brief Stream: even lines IR (all channels 7000 + x), odd lines visible
     * (1000 * channel + x).
     */
    void queue_ir_scan()
    {
        const std::size_t width = plan.geometry.transfer_pixels;
        std::size_t line = 0;
        while (line < plan.stream_lines) {
            const std::size_t n = std::min(lines_per_block(plan), plan.stream_lines - line);
            const std::size_t first = line;
            scanner.bulk_responses.push_back(image(width, n, [first](std::size_t x, std::size_t c, std::size_t l) {
                return static_cast<std::uint16_t>((first + l) % 2 == 0 ? 7000 + x : (1000 * c) + x);
            }));
            line += n;
        }
    }
};

TEST_F(IrScanTest, DeliversRgbIrLines)
{
    const ScanReport report = scan(protocol, setup, constants, plan, options, timing, sink);
    EXPECT_EQ(plan.stream_lines, 408U); // 2 x (200 + 4)
    EXPECT_EQ(report.raw_lines, 408U);
    EXPECT_EQ(report.output_lines, 200U);
    EXPECT_TRUE(report.calibration.infrared());
    ASSERT_EQ(lines.size(), 200U);
    ASSERT_EQ(lines[0].size(), 864U * 4);
    // Pixel 5: R, G, B from the visible exposure, IR from the IR exposure.
    EXPECT_EQ(lines[0][(5 * 4) + 0], 5);
    EXPECT_EQ(lines[0][(5 * 4) + 1], 1005);
    EXPECT_EQ(lines[0][(5 * 4) + 2], 2005);
    EXPECT_EQ(lines[0][(5 * 4) + 3], 7005);
    EXPECT_EQ(report.status_home, 0xF8);
}

TEST_F(IrScanTest, ReusedCalibrationUploadsBothTablesAndSwitchesTheIrLedOn)
{
    const ScanReport first = scan(protocol, setup, constants, plan, options, timing, sink);
    const auto first_line = lines.at(0);
    scanner.log.clear();
    scanner.reads[kRegStatus] = {0xD8, 0x9D};
    lines.clear();
    queue_ir_scan();
    const ScanReport second = scan(protocol, setup, constants, first.calibration, plan, options, timing, sink);
    EXPECT_EQ(second.output_lines, 200U);
    ASSERT_EQ(lines.size(), 200U);
    EXPECT_EQ(lines[0], first_line);
    const auto count = [this](const std::string& line) {
        return std::count(scanner.log.begin(), scanner.log.end(), line);
    };
    EXPECT_EQ(count("BULKHDR idx=0001 addr=10014000 len=10528"), 1); // IR table
    EXPECT_EQ(count("BULKHDR idx=0001 addr=10034000 len=10528"), 1); // visible table
    EXPECT_THAT(scanner.log, Contains("WREG 019=08"));               // IR exposure on
}

TEST_F(IrScanTest, ReadsBlocksOfHundredLines)
{
    static_cast<void>(scan(protocol, setup, constants, plan, options, timing, sink));
    const std::string bytes = std::to_string(100 * 864 * 6);
    EXPECT_THAT(scanner.log, Contains("BULKHDR idx=0008 addr=10000000 len=" + bytes));
    EXPECT_THAT(scanner.log, Contains("BULKHDR idx=0000 addr=10000000 len=" + std::to_string(8 * 864 * 6)));
}

TEST_F(IrScanTest, MirrorKeepsIrWithItsPixel)
{
    options.horizontal_mirror = true;
    static_cast<void>(scan(protocol, setup, constants, plan, options, timing, sink));
    ASSERT_EQ(lines.at(0).size(), 864U * 4);
    const std::size_t last = 863;
    EXPECT_EQ(lines[0][0], last);
    EXPECT_EQ(lines[0][3], 7000 + last);
    EXPECT_EQ(lines[0][(last * 4) + 3], 7000);
}

TEST_F(IrScanTest, RefusesConstantsOfTheOtherMode)
{
    constants.ir_pixel_gain.reset();
    EXPECT_THROW(static_cast<void>(scan(protocol, setup, constants, plan, options, timing, sink)),
                 std::invalid_argument);
    const auto no_ir = genesys::plan_scan({600, genesys::FilmMode::Positive, false, 200});
    constants.ir_pixel_gain = std::array<std::uint32_t, 3>{0xF000, 0xF000, 0xF000};
    EXPECT_THROW(static_cast<void>(scan(protocol, setup, constants, no_ir, options, timing, sink)),
                 std::invalid_argument);
    EXPECT_TRUE(scanner.log.empty());
}

TEST_F(ScanTest, NegativeFilmUsesTheWiderWindow)
{
    plan = genesys::plan_scan({600, genesys::FilmMode::Negative, false, 50});
    queue_calibration(876);
    queue_scan();
    const ScanReport report = scan(protocol, setup, constants, plan, options, timing, sink);
    EXPECT_EQ(report.output_lines, 50U);
    ASSERT_EQ(lines.at(0).size(), 876U * 3);
    // 99 lines per block (512 KiB / 5256 B): 54 raw lines fit into one.
    EXPECT_THAT(scanner.log, Contains("BULKHDR idx=0008 addr=10000000 len=" + std::to_string(54 * 876 * 6)));
}

TEST_F(ScanTest, ScalesTwentyFourHundredDpiDown)
{
    plan = genesys::plan_scan({2400, genesys::FilmMode::Positive, false, 4});
    ASSERT_EQ(plan.geometry.transfer_pixels, 5184U);
    ASSERT_EQ(plan.geometry.output_pixels, 3456U);
    queue_calibration(5184);
    // Each transferred pixel x carries x, so a 3:2 area average is predictable.
    const std::size_t width = plan.geometry.transfer_pixels;
    std::size_t line = 0;
    while (line < plan.stream_lines) {
        const std::size_t n = std::min(lines_per_block(plan), plan.stream_lines - line);
        scanner.bulk_responses.push_back(
            image(width, n, [](std::size_t x, std::size_t, std::size_t) { return static_cast<std::uint16_t>(x); }));
        line += n;
    }
    const ScanReport report = scan(protocol, setup, constants, plan, options, timing, sink);
    EXPECT_EQ(report.output_lines, 4U);
    ASSERT_EQ(lines.at(0).size(), 3456U * 3);
    // Output pixel 0 covers input pixels 0 and half of 1: (0 + 0.5) / 1.5.
    EXPECT_NEAR(lines[0][0], 1.0 / 3.0, 1.0);
    EXPECT_NEAR(lines[0][std::size_t{3} * 3455], 5183 - (1.0 / 3.0), 1.0);
}

TEST(ScanModes, ModelFileSections)
{
    using genesys::FilmMode;
    EXPECT_EQ(model_file_mode({600, FilmMode::Positive, false, 1}), "Positive/Color/600");
    EXPECT_EQ(model_file_mode({600, FilmMode::Positive, true, 1}), "PositiveToggle/Color/600");
    EXPECT_EQ(model_file_mode({1800, FilmMode::Negative, true, 1}), "NegativeToggle/Color/1200");
    EXPECT_EQ(model_file_mode({1200, FilmMode::Negative, false, 1}), "Negative/Color/1200");
    EXPECT_EQ(model_file_mode({2400, FilmMode::Positive, false, 1}), "Positive/Color/3600");
    EXPECT_EQ(model_file_mode({3600, FilmMode::Positive, true, 1}), "PositiveToggle/Color/3600");
    EXPECT_THROW(static_cast<void>(model_file_mode({300, FilmMode::Positive, false, 1})), std::invalid_argument);
}

TEST(ScanModes, LinesPerBlockAsRecorded)
{
    using genesys::FilmMode;
    const auto per_block = [](unsigned dpi, FilmMode film, bool ir) {
        return lines_per_block(genesys::plan_scan({dpi, film, ir, 10}));
    };
    // Block sizes of the recorded scans divided by their line sizes.
    EXPECT_EQ(per_block(600, FilmMode::Positive, false), 101U);
    EXPECT_EQ(per_block(600, FilmMode::Positive, true), 100U);
    EXPECT_EQ(per_block(600, FilmMode::Negative, false), 99U);
    EXPECT_EQ(per_block(600, FilmMode::Negative, true), 98U);
    EXPECT_EQ(per_block(1200, FilmMode::Positive, false), 50U);
    EXPECT_EQ(per_block(1200, FilmMode::Positive, true), 50U);
    EXPECT_EQ(per_block(1800, FilmMode::Positive, false), 33U);
    EXPECT_EQ(per_block(2400, FilmMode::Positive, false), 16U);
    EXPECT_EQ(per_block(3600, FilmMode::Positive, true), 16U);
    EXPECT_EQ(per_block(7200, FilmMode::Positive, false), 8U);
    EXPECT_EQ(per_block(7200, FilmMode::Positive, true), 8U);
}

TEST_F(ScanTest, SevenThousandTwoHundredDpiRealignsTheStaggeredRows)
{
    plan = genesys::plan_scan({7200, genesys::FilmMode::Positive, false, 3});
    ASSERT_EQ(plan.geometry.transfer_pixels, 10368U);
    ASSERT_EQ(plan.delays.odd_pixels, 4U);
    ASSERT_EQ(lines_per_block(plan), 8U);
    EXPECT_EQ(plan.stream_lines, 3U + 48U + 4U);
    // Gain read and shading reads of the 7200 dpi width.
    queue_calibration(10368);
    scanner.bulk_responses[2] = image(10368, 1, [](std::size_t x, std::size_t, std::size_t) {
        return x < 6 ? std::uint16_t{500} : std::uint16_t{26000};
    });
    // Sample = raw line number, so each output sample tells which line it came from.
    const std::size_t width = plan.geometry.transfer_pixels;
    std::size_t line = 0;
    while (line < plan.stream_lines) {
        const std::size_t n = std::min(lines_per_block(plan), plan.stream_lines - line);
        const std::size_t first = line;
        scanner.bulk_responses.push_back(image(width, n, [first](std::size_t, std::size_t, std::size_t l) {
            return static_cast<std::uint16_t>(first + l);
        }));
        line += n;
    }
    const ScanReport report = scan(protocol, setup, constants, plan, options, timing, sink);
    EXPECT_EQ(report.output_lines, 3U);
    ASSERT_EQ(lines.at(0).size(), 10368U * 3);
    // Output line 0: R/G/B of the even pixels from raw lines 48/24/0, of the
    // odd pixels 4 lines later.
    EXPECT_EQ(lines[0][0], 48);
    EXPECT_EQ(lines[0][1], 24);
    EXPECT_EQ(lines[0][2], 0);
    EXPECT_EQ(lines[0][3], 52);
    EXPECT_EQ(lines[0][4], 28);
    EXPECT_EQ(lines[0][5], 4);
}

TEST(ScanOptionsTest, ReadsHorizontalMirror)
{
    config::Settings mode;
    EXPECT_FALSE(scan_options(mode).horizontal_mirror);
    mode["horizontalmirror"] = std::string("1");
    EXPECT_TRUE(scan_options(mode).horizontal_mirror);
    mode["horizontalmirror"] = std::string("0");
    EXPECT_FALSE(scan_options(mode).horizontal_mirror);
    mode["horizontalmirror"] = std::string("2");
    EXPECT_THROW(static_cast<void>(scan_options(mode)), ConfigError);
}

TEST_F(ScanTest, StartsWithShadingAndMotorAndEndsCleanly)
{
    queue_calibration();
    queue_scan();
    static_cast<void>(scan(protocol, setup, constants, plan, options, timing, sink));
    const auto pos = [this](const std::string& line) {
        return std::find(scanner.log.begin(), scanner.log.end(), line) - scanner.log.begin();
    };
    // Five slope tables, then scan enable with shading, then start.
    EXPECT_THAT(scanner.log, Contains("BULKHDR idx=0001 addr=10000000 len=512"));
    EXPECT_THAT(scanner.log, Contains("BULKHDR idx=0001 addr=10008000 len=512"));
    EXPECT_LT(pos("WREG 001=23"), static_cast<long>(scanner.log.size()));
    const auto start = std::find(scanner.log.rbegin(), scanner.log.rend(), "WREG 00f=01");
    ASSERT_NE(start, scanner.log.rend());
    // End-of-scan command, then lamp off and the GPIO state restored.
    EXPECT_THAT(scanner.log, Contains("OUT 008d/0000"));
    EXPECT_EQ(last_lamp_write(), "WREG 003=00");
    EXPECT_THAT(scanner.log, Contains("WREG 032=8f"));
}

TEST_F(ScanTest, InterruptedScanStillSwitchesLampOff)
{
    queue_calibration();
    // No scan data: the first block read comes back short.
    EXPECT_THROW(static_cast<void>(scan(protocol, setup, constants, plan, options, timing, sink)), Error);
    EXPECT_THAT(scanner.log, Contains("OUT 008d/0000"));
    EXPECT_EQ(last_lamp_write(), "WREG 003=00");
}

TEST_F(ScanTest, RefusesWithoutHolder)
{
    scanner.reads[kRegGpioInputs] = {0xFF};
    EXPECT_THROW(static_cast<void>(scan(protocol, setup, constants, plan, options, timing, sink)), ProtocolError);
    EXPECT_THAT(scanner.log, Not(Contains("WREG 003=30")));
}

} // namespace
} // namespace scan135::device
