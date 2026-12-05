#include "fake_scanner.hpp"
#include "scan135/config/device_config.hpp"
#include "scan135/device/calibration.hpp"
#include "scan135/device/events.hpp"
#include "scan135/device/holder.hpp"
#include "scan135/device/power_on.hpp"
#include "scan135/device/scan.hpp"
#include "scan135/device_ids.hpp"
#include "scan135/genesys/scan_plan.hpp"
#include "scan135/error.hpp"
#include "scan135/scanner.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace scan135 {
namespace {

using test::FakeScanner;
using ::testing::Contains;
using ::testing::ElementsAre;
using ::testing::IsEmpty;
using ::testing::StartsWith;

using std::chrono::milliseconds;

/** @brief Hands a FakeScanner owned by the fixture (by value) to the Scanner. */
class ForwardingTransport : public usb::Transport {
public:
    explicit ForwardingTransport(FakeScanner& fake) : fake_(&fake) {}
    void control_out(const usb::ControlSetup& setup, const usb::Bytes& data) override { fake_->control_out(setup, data); }
    auto control_in(const usb::ControlSetup& setup, std::size_t length) -> usb::Bytes override
    {
        return fake_->control_in(setup, length);
    }
    void bulk_out(const usb::Bytes& data) override { fake_->bulk_out(data); }
    auto bulk_in(std::size_t length) -> usb::Bytes override { return fake_->bulk_in(length); }
    auto interrupt_in(std::size_t length, milliseconds timeout) -> usb::Bytes override
    {
        return fake_->interrupt_in(length, timeout);
    }

private:
    FakeScanner* fake_; // never null
};

// Miniature model file: root table and AFE, one positive colour mode.
constexpr const char* kModel = R"(REGEDIT4
[HKEY_LOCAL_MACHINE\SOFTWARE\Film Scanner\A81\VxD\VID_07b3&PID_1436]
"0"=hex:01,22,02,78
"@"=hex:00,f8,01,80

[HKEY_LOCAL_MACHINE\SOFTWARE\Film Scanner\A81\VxD\VID_07b3&PID_1436\Positive\Color\600]
"OPTICALBLACK"="5,17"
"LINEDARK"="0x300,0x300,0x300"
"LINEGAIN"="0xd600,0xd600,0xd600"
"PIXELGAIN"="0x14000,0x14800,0x15600"
)";

constexpr std::uint8_t kInitialisedIdle = 0xD0;
constexpr std::uint8_t kGpioNoHolder = 0xFF;
constexpr std::uint8_t kGpioWithHolder = 0xF7;

class ScannerTest : public ::testing::Test {
protected:
    FakeScanner fake;
    std::vector<milliseconds> sleeps;
    std::vector<LoadPrompt> prompts;
    std::unique_ptr<Scanner> scanner;

    void SetUp() override
    {
        device::MotionTiming timing;
        timing.sleep = [this](milliseconds ms) { sleeps.push_back(ms); };
        scanner = std::make_unique<Scanner>(std::make_unique<ForwardingTransport>(fake),
                                            config::DeviceConfig(config::RegistryIni::parse(kModel),
                                                                 kPlustekVendorId, kOpticFilm135iProductId),
                                            timing);
        fake.reads[device::kRegGpioInputs] = {kGpioNoHolder};
        fake.reads[device::kRegStatus] = {kInitialisedIdle};
    }

    [[nodiscard]] auto record_prompts() -> std::function<void(LoadPrompt)>
    {
        return [this](LoadPrompt p) { prompts.push_back(p); };
    }

    [[nodiscard]] auto fed() const -> bool // the holder slope tables go up before a feed
    {
        return std::find(fake.log.begin(), fake.log.end(), "BULKHDR idx=0001 addr=1000c000 len=512") != fake.log.end();
    }
};

TEST(Scanner, NeedsATransport)
{
    EXPECT_THROW(Scanner(nullptr, config::DeviceConfig(config::RegistryIni::parse(kModel), kPlustekVendorId,
                                                      kOpticFilm135iProductId)),
                 std::invalid_argument);
}

TEST(Scanner, SharesItsTransportWithTheCaller)
{
    auto fake = std::make_shared<FakeScanner>();
    fake->reads[device::kRegStatus] = {kInitialisedIdle};
    {
        Scanner scanner(fake, config::DeviceConfig(config::RegistryIni::parse(kModel), kPlustekVendorId,
                                                   kOpticFilm135iProductId));
        EXPECT_EQ(fake.use_count(), 2);
        EXPECT_EQ(&scanner.transport(), fake.get());
        EXPECT_TRUE(scanner.initialised());
    }
    EXPECT_EQ(fake.use_count(), 1); // the caller's reference outlives the scanner
    EXPECT_THAT(fake->log, ElementsAre("RREG 101"));
}

TEST(Scanner, LoadModelRefusesAMissingFile)
{
    EXPECT_THROW(static_cast<void>(Scanner::load_model("/nonexistent/Scanapi_07b3_1436.ini")), Error);
}

TEST_F(ScannerTest, InitialiseSkipsAnInitialisedScanner)
{
    EXPECT_TRUE(scanner->initialised());
    EXPECT_FALSE(scanner->initialise());
    EXPECT_THAT(fake.log, ElementsAre("RREG 101", "RREG 101"));
}

TEST_F(ScannerTest, InitialiseRunsThePowerOn)
{
    fake.reads[device::kRegStatus] = {0x40, 0x40, 0xD0};
    fake.reads[0x37] = {0x15};
    fake.reads[0x0B] = {0x00};
    fake.reads[0x31] = {0xFF};
    fake.reads[0x32] = {0x03};
    EXPECT_TRUE(scanner->initialise());
    // The model file's register table (with the newer driver's 0x8A..0x92), then the clocks.
    EXPECT_THAT(fake.log, Contains(StartsWith("WREG 001=22 002=78 08a=00")));
    EXPECT_THAT(fake.log, Contains("8C 10=0d"));
}

TEST_F(ScannerTest, CalibrateRunsThePowerOnSequenceFirst)
{
    // Open question C: after an 1800 dpi IR scan the next 2400 dpi calibration
    // hung unless the power-on sequence ran in between.
    fake.reads[0x37] = {0x15};
    fake.reads[0x32] = {0x03};
    for (const std::uint16_t gpio : {std::uint16_t{0x15}, std::uint16_t{0x33}, std::uint16_t{0x36}, std::uint16_t{0x3A}}) {
        fake.reads[gpio] = {0x00};
    }
    // Status 0xD0 keeps BUFEMPTY set: the first read times out, which ends the test.
    EXPECT_THROW(static_cast<void>(scanner->calibrate({600, genesys::FilmMode::Positive, false, 1})), ProtocolError);
    const auto power_on = std::find_if(fake.log.begin(), fake.log.end(),
                                       [](const std::string& line) { return line.rfind("WREG 001=22 002=78", 0) == 0; });
    const auto scan_clock = std::find(fake.log.begin(), fake.log.end(), "8C 10=0e");
    ASSERT_NE(power_on, fake.log.end());
    ASSERT_NE(scan_clock, fake.log.end());
    EXPECT_LT(power_on, scan_clock);
}

TEST_F(ScannerTest, CalibrateDoesNotInitialiseByItself)
{
    fake.reads[device::kRegStatus] = {0x40};
    EXPECT_THROW(static_cast<void>(scanner->calibrate({600, genesys::FilmMode::Positive, false, 1})), ProtocolError);
    EXPECT_THAT(fake.log, ::testing::Each("RREG 101"));
}

TEST_F(ScannerTest, ReportsTheHolderPosition)
{
    EXPECT_EQ(scanner->holder(), HolderPosition::None);
    fake.reads[device::kRegStatus] = {0xD8}; // entrance sensor
    EXPECT_EQ(scanner->holder(), HolderPosition::AtEntrance);
    fake.reads[device::kRegGpioInputs] = {kGpioWithHolder};
    EXPECT_EQ(scanner->holder(), HolderPosition::Inside);
}

TEST_F(ScannerTest, LoadHolderNeedsAnInitialisedScanner)
{
    fake.reads[device::kRegStatus] = {0x40};
    EXPECT_THROW(static_cast<void>(scanner->load_holder(milliseconds{1000})), ProtocolError);
}

TEST_F(ScannerTest, LoadHolderReturnsAtOnceWithAHolderInside)
{
    fake.reads[device::kRegGpioInputs] = {kGpioWithHolder};
    EXPECT_TRUE(scanner->load_holder(milliseconds{1000}, record_prompts()));
    EXPECT_THAT(prompts, IsEmpty());
    EXPECT_THAT(fake.interrupt_timeouts, IsEmpty());
}

TEST_F(ScannerTest, LoadHolderTimesOutWithoutAnInsertion)
{
    EXPECT_FALSE(scanner->load_holder(milliseconds{1000}, record_prompts()));
    EXPECT_THAT(prompts, ElementsAre(LoadPrompt::InsertHolder));
    EXPECT_FALSE(fed());
}

TEST_F(ScannerTest, LoadHolderIgnoresAStaleEventAndFeedsOnARealOne)
{
    // drain_events() reads until a timeout (the empty entry); then a stale event
    // (entrance sensor clear), then a real one.
    fake.interrupts = {{}, {0x08}, {0x08}};
    // initialised, holder(), stale check, real check, then the feed as recorded.
    fake.reads[device::kRegStatus] = {0xD0, 0xD0, 0xD0, 0xD8, 0xD8, 0xD8, 0xD8, 0xD9, 0xD1, 0xF0, 0xD9, 0xD1, 0xD9, 0xD8};
    fake.reads[device::kRegDataPending] = {0xF0};
    fake.reads[device::kRegMotorControl] = {0x18};
    fake.reads[0x32] = {0x03};
    EXPECT_TRUE(scanner->load_holder(milliseconds{5000}, record_prompts()));
    EXPECT_THAT(prompts, ElementsAre(LoadPrompt::InsertHolder));
    EXPECT_TRUE(fed());
}

TEST_F(ScannerTest, LoadHolderStopsWhenCancelled)
{
    int asked = 0;
    EXPECT_FALSE(scanner->load_holder(milliseconds{60000}, record_prompts(), [&asked] { return ++asked == 3; }));
    EXPECT_EQ(asked, 3);
    EXPECT_THAT(prompts, ElementsAre(LoadPrompt::InsertHolder));
    EXPECT_FALSE(fed());
    EXPECT_LT(fake.interrupt_timeouts.size(), 10U); // drain + two slices, not 240 slices
}

TEST_F(ScannerTest, LoadHolderStopsWaitingForARemovalWhenCancelled)
{
    fake.reads[device::kRegStatus] = {0xD0, 0xD8, 0xD8}; // initialised, a holder resting in the slot
    EXPECT_FALSE(scanner->load_holder(milliseconds{60000}, record_prompts(), [] { return true; }));
    EXPECT_THAT(prompts, ElementsAre(LoadPrompt::RemoveHolder));
    EXPECT_FALSE(fed());
}

TEST_F(ScannerTest, WaitForEventStopsWhenCancelled)
{
    EXPECT_FALSE(scanner->wait_for_event(milliseconds{60000}, [] { return true; }).has_value());
    EXPECT_THAT(fake.interrupt_timeouts, IsEmpty());
}

TEST_F(ScannerTest, LoadHolderWaitsForARestingHolderToBePulledOut)
{
    fake.reads[device::kRegStatus] = {0xD0, 0xD8, 0xD8, 0xD0}; // initialised, resting, still there, gone
    EXPECT_FALSE(scanner->load_holder(milliseconds{1000}, record_prompts()));
    EXPECT_THAT(prompts, ElementsAre(LoadPrompt::RemoveHolder, LoadPrompt::InsertHolder));
    EXPECT_THAT(sleeps, Contains(milliseconds{250}));
}

TEST_F(ScannerTest, ResolvesTheModeAndRefusesAForeignCalibrationBeforeTheDevice)
{
    const genesys::ScanRequest request{600, genesys::FilmMode::Positive, false, 100};
    EXPECT_EQ(Scanner::channels(request), 3U);
    EXPECT_EQ(Scanner::plan(request).geometry.output_pixels, 864U);
    device::CalibrationResult foreign;
    foreign.mode = {1200, genesys::FilmMode::Positive, false, 0};
    fake.log.clear();
    EXPECT_THROW(static_cast<void>(scanner->scan(request, foreign, [](const std::vector<std::uint16_t>&) {})),
                 std::invalid_argument);
    EXPECT_THAT(fake.log, IsEmpty());
}

TEST_F(ScannerTest, UnknownModeIsAConfigError)
{
    // 1200 dpi is not in the miniature model file.
    EXPECT_THROW(static_cast<void>(scanner->calibrate({1200, genesys::FilmMode::Positive, false, 0})), ConfigError);
    EXPECT_THAT(fake.log, IsEmpty());
}

TEST_F(ScannerTest, IsMovable)
{
    Scanner moved = std::move(*scanner);
    EXPECT_TRUE(moved.initialised()); // the protocol still reaches the transport
}

} // namespace
} // namespace scan135
