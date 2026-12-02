#include "fake_scanner.hpp"
#include "scan135/device/holder.hpp"
#include "scan135/device/power_on.hpp"
#include "scan135/error.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <string>
#include <vector>

namespace scan135::device {
namespace {

using test::FakeScanner;
using ::testing::Contains;
using ::testing::ElementsAre;
using ::testing::ElementsAreArray;
using ::testing::HasSubstr;
using ::testing::Not;

constexpr std::uint8_t kStatusHomeIdle = 0xD8;
constexpr std::uint8_t kGpioWithHolder = 0xF7;

class HolderTest : public ::testing::Test {
protected:
    FakeScanner scanner;
    genesys::Protocol protocol{scanner};
    std::vector<std::chrono::milliseconds> sleeps;
    MotionTiming timing;

    void SetUp() override
    {
        timing.sleep = [this](std::chrono::milliseconds duration) { sleeps.push_back(duration); };
        scanner.reads[kRegGpioInputs] = {kGpioWithHolder};
        scanner.reads[kRegDataPending] = {0xF0};
        scanner.reads[kRegMotorControl] = {0x18};
    }

    [[nodiscard]] auto wrote(const std::string& line) const -> bool
    {
        return std::find(scanner.log.begin(), scanner.log.end(), line) != scanner.log.end();
    }

    [[nodiscard]] auto any_register_write_before_failure() const -> bool
    {
        return std::any_of(scanner.log.begin(), scanner.log.end(),
                           [](const std::string& line) { return line.rfind("WREG", 0) == 0; });
    }
};

/** @brief Upload of the holder slope table to tables 3 and 4. */
auto tables_upload() -> std::vector<std::string>
{
    return {"BULKHDR idx=0001 addr=1000c000 len=512", "BULK OUT len=512", "BULKHDR idx=0001 addr=10010000 len=512",
            "BULK OUT len=512"};
}

/** @brief Register setup of the later holder moves, as recorded. */
auto full_move_line(const std::string& motor_and_steps) -> std::string
{
    return "WREG 01c=00 " + motor_and_steps +
           " 07d=00 07e=75 07f=30 08a=00 08b=00 08c=00 08d=00 08e=00 08f=00 090=00 091=2a 092=f8 0ae=00 0af=ff";
}

auto concat(std::initializer_list<std::vector<std::string>> parts) -> std::vector<std::string>
{
    std::vector<std::string> out;
    for (const auto& part : parts) {
        out.insert(out.end(), part.begin(), part.end());
    }
    return out;
}

TEST_F(HolderTest, FeedFollowsRecording)
{
    // recording02/film_holder_insert_eject from 3.004 s (statuses shortened).
    scanner.reads[kRegStatus] = {0xD8, 0xD8, 0xD8, 0xD9, 0xD1, 0xF0, 0xD9, 0xD1, 0xD9, kStatusHomeIdle};
    scanner.reads[0x32] = {0x07};

    const HolderReport report = feed_holder(protocol, timing);

    const auto expected = concat({
        {"RREG 101", "RREG 101", "RREG 032", "WREG 032=05", "RREG 100", "RREG 101",
         "WREG 002=18 0ae=00 0af=ff 03d=00 03e=1a 03f=22"},
        tables_upload(),
        {"WREG 00f=01", "RREG 101", "RREG 101", "RREG 101", full_move_line("002=1c 03d=01 03e=17 03f=42")},
        tables_upload(),
        {"WREG 00f=01", "RREG 101", "RREG 101", "RREG 101", "RREG 101", "WREG 036=fc", "WREG 03a=00", "WREG 036=fc",
         "WREG 033=0e"},
    });
    EXPECT_THAT(scanner.log, ElementsAreArray(expected));
    EXPECT_EQ(report.status, kStatusHomeIdle);
    EXPECT_EQ(sleeps.front(), timing.settle_delay);
}

TEST_F(HolderTest, EjectFollowsRecording)
{
    // recording02/film_holder_insert_eject from 7.997 s.
    scanner.reads[kRegStatus] = {0xD8, 0xD8, 0xD9, 0xF9, 0xF1, 0xF0};
    scanner.reads[0x32] = {0x05};

    const HolderReport report = eject_holder(protocol, timing);

    const auto expected = concat({
        {"RREG 031", "RREG 100", "RREG 032", "WREG 032=05", "RREG 101", "WREG 036=fc", "WREG 033=8e", "RREG 032",
         "WREG 032=07", "RREG 101", "WREG 009=08", full_move_line("002=18 03d=00 03e=0c 03f=12")},
        tables_upload(),
        {"WREG 00f=01", "RREG 101", "RREG 101", "RREG 101", "RREG 101", "WREG 009=00"},
    });
    EXPECT_THAT(scanner.log, ElementsAreArray(expected));
    EXPECT_EQ(report.status, 0xF0);
}

TEST_F(HolderTest, UploadsRecordedFastTable)
{
    scanner.reads[kRegStatus] = {0xD8, 0xD8, 0xD8, 0xD9, 0xF0, 0xD9, kStatusHomeIdle};
    scanner.reads[0x32] = {0x07};
    static_cast<void>(feed_holder(protocol, timing));
    ASSERT_EQ(scanner.bulk_data.size(), 4U);
    // Recorded: head=c7e5ef433a2e0625801fcd1b1e190b17, same table in both slots.
    EXPECT_THAT(std::vector<std::uint8_t>(scanner.bulk_data[0].begin(), scanner.bulk_data[0].begin() + 8),
                ElementsAre(0xC7, 0xE5, 0xEF, 0x43, 0x3A, 0x2E, 0x06, 0x25));
    EXPECT_EQ(scanner.bulk_data[0], scanner.bulk_data[1]);
}

TEST_F(HolderTest, RefusesWithoutHolder)
{
    scanner.reads[kRegGpioInputs] = {0xFF};
    scanner.reads[kRegStatus] = {0xD0}; // loader sensor clear
    EXPECT_THROW(static_cast<void>(feed_holder(protocol, timing)), ProtocolError);
    EXPECT_THROW(static_cast<void>(eject_holder(protocol, timing)), ProtocolError);
    EXPECT_FALSE(any_register_write_before_failure());
}

TEST_F(HolderTest, FeedIgnoresGpio31)
{
    // Right after the insertion event 0x31 still reads ff (seen on hardware);
    // the Windows driver only looks at the loader sensor in 0x101.
    scanner.reads[kRegGpioInputs] = {0xFF};
    scanner.reads[kRegStatus] = {0xD8, 0xD8, 0xD8, 0xD9, 0xF0, 0xD9, kStatusHomeIdle};
    scanner.reads[0x32] = {0x07};
    EXPECT_NO_THROW(static_cast<void>(feed_holder(protocol, timing)));
    EXPECT_THAT(scanner.log, Not(Contains("RREG 031")));
}

TEST_F(HolderTest, FeedStopsIfHolderIsPulledBackDuringSettleDelay)
{
    scanner.reads[kRegStatus] = {0xD8, 0xD0};
    EXPECT_THROW(static_cast<void>(feed_holder(protocol, timing)), ProtocolError);
    EXPECT_FALSE(any_register_write_before_failure());
    EXPECT_EQ(sleeps.size(), 1U);
}

TEST_F(HolderTest, HolderSensors)
{
    scanner.reads[kRegStatus] = {0xD8, 0xD0};
    EXPECT_TRUE(holder_at_entrance(protocol));
    EXPECT_FALSE(holder_at_entrance(protocol));
    scanner.reads[kRegGpioInputs] = {0xF7, 0xFF};
    EXPECT_TRUE(holder_present(protocol));
    EXPECT_FALSE(holder_present(protocol));
}

TEST_F(HolderTest, RefusesBeforePowerOn)
{
    scanner.reads[kRegStatus] = {0x40};
    EXPECT_THROW(static_cast<void>(feed_holder(protocol, timing)), ProtocolError);
    EXPECT_FALSE(any_register_write_before_failure());
}

TEST_F(HolderTest, RefusesWhileMotorRuns)
{
    scanner.reads[kRegStatus] = {0xD9};
    EXPECT_THROW(static_cast<void>(feed_holder(protocol, timing)), ProtocolError);
    EXPECT_FALSE(any_register_write_before_failure());
}

TEST_F(HolderTest, MoveTimeoutSwitchesMotorOff)
{
    scanner.reads[kRegStatus] = {0xD8, 0xD8, 0xD8, 0xD9}; // motor never stops
    scanner.reads[0x32] = {0x07};
    try {
        static_cast<void>(feed_holder(protocol, timing));
        FAIL() << "expected ProtocolError";
    }
    catch (const ProtocolError& e) {
        EXPECT_THAT(e.what(), HasSubstr("did not finish"));
    }
    EXPECT_TRUE(wrote("WREG 002=08"));                            // MTRPWR cleared
    EXPECT_THAT(scanner.log, Not(Contains(HasSubstr("002=1c")))); // no second move
    // Polled for about move_timeout, not forever.
    EXPECT_LE(sleeps.size(), 1 + timing.move_timeout / timing.poll_interval + 1);
}

TEST_F(HolderTest, MotorThatNeverStartsIsReported)
{
    scanner.reads[kRegStatus] = {kStatusHomeIdle};
    scanner.reads[0x32] = {0x07};
    try {
        static_cast<void>(feed_holder(protocol, timing));
        FAIL() << "expected ProtocolError";
    }
    catch (const ProtocolError& e) {
        EXPECT_THAT(e.what(), HasSubstr("did not start"));
    }
    EXPECT_TRUE(wrote("WREG 002=08"));
}

TEST_F(HolderTest, FailedEjectStillResetsRegister09)
{
    scanner.reads[kRegStatus] = {0xD8, 0xD8, 0xD9}; // motor never stops
    scanner.reads[0x32] = {0x05};
    EXPECT_THROW(static_cast<void>(eject_holder(protocol, timing)), ProtocolError);
    EXPECT_EQ(scanner.log.back(), "WREG 009=00");
}

TEST_F(HolderTest, WaitForHomePollsUntilTheMotorStops)
{
    // After a scan (recording01/full_size_no_ir and the first hardware scan):
    // 0xD1 while the holder travels back, 0xF8 once it is home.
    scanner.reads[kRegStatus] = {0xD1, 0xF1, 0xF1, 0xF8};

    const HolderReport report = wait_for_holder_home(protocol, timing);

    EXPECT_EQ(report.status, 0xF8);
    EXPECT_THAT(scanner.log, ElementsAre("RREG 101", "RREG 101", "RREG 101", "RREG 101"));
    EXPECT_EQ(sleeps.size(), 3U);
}

TEST_F(HolderTest, WaitForHomeReturnsAtOnceWhenIdle)
{
    scanner.reads[kRegStatus] = {0xF8};
    EXPECT_EQ(wait_for_holder_home(protocol, timing).status, 0xF8);
    EXPECT_TRUE(sleeps.empty());
}

TEST_F(HolderTest, WaitForHomeRejectsAMotorStopWithoutFeedFinished)
{
    // 0xD8: motor off but FEEDFSH clear, the holder stopped on its way back.
    scanner.reads[kRegStatus] = {0xD1, 0xD8};
    try {
        static_cast<void>(wait_for_holder_home(protocol, timing));
        FAIL() << "expected ProtocolError";
    }
    catch (const ProtocolError& e) {
        EXPECT_THAT(e.what(), HasSubstr("0xd8"));
    }
}

TEST_F(HolderTest, WaitForHomeTimesOutAndStopsTheMotor)
{
    scanner.reads[kRegStatus] = {0xD1}; // never home
    scanner.reads[kRegMotorControl] = {0x30};
    timing.home_timeout = std::chrono::milliseconds{150};
    try {
        static_cast<void>(wait_for_holder_home(protocol, timing));
        FAIL() << "expected ProtocolError";
    }
    catch (const ProtocolError& e) {
        EXPECT_THAT(e.what(), HasSubstr("did not return home"));
    }
    EXPECT_EQ(scanner.log.back(), "WREG 002=20"); // MTRPWR cleared, AGOHOME kept
    EXPECT_EQ(sleeps.size(), 10U);                // 150 ms in 15 ms polls
}

TEST(MotionTiming, DefaultSleepsForReal)
{
    const MotionTiming timing = default_motion_timing();
    ASSERT_TRUE(timing.sleep);
    const auto start = std::chrono::steady_clock::now();
    timing.sleep(std::chrono::milliseconds{5});
    EXPECT_GE(std::chrono::steady_clock::now() - start, std::chrono::milliseconds{5});
}

} // namespace
} // namespace scan135::device
