#include "fake_scanner.hpp"
#include "scan135/device/events.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <string>
#include <vector>

namespace scan135::device {
namespace {

using namespace std::chrono_literals;
using test::FakeScanner;
using ::testing::Each;
using ::testing::Le;

TEST(DecodeEvent, RecordedCodes)
{
    // recording01/Buttons and the holder recordings.
    EXPECT_EQ(decode_event(0x08).kind, Event::HolderInserted);
    EXPECT_EQ(decode_event(0x20).kind, Event::PositiveButton);
    EXPECT_EQ(decode_event(0x40).kind, Event::NegativeButton);
    EXPECT_EQ(decode_event(0x04).kind, Event::CustomButton);
    EXPECT_EQ(decode_event(0x44).kind, Event::EjectButton);
    const DeviceEvent unknown = decode_event(0x99);
    EXPECT_EQ(unknown.kind, Event::Unknown);
    EXPECT_EQ(unknown.code, 0x99);
    EXPECT_EQ(to_string(Event::EjectButton), "eject button");
}

TEST(WaitForEvent, ReturnsFirstEvent)
{
    FakeScanner scanner;
    scanner.interrupts = {{}, {0x20}};
    const auto event = wait_for_event(scanner, 10s);
    ASSERT_TRUE(event.has_value());
    EXPECT_EQ(event.value_or(DeviceEvent{}).kind, Event::PositiveButton);
    EXPECT_EQ(scanner.interrupt_timeouts.size(), 2U);
}

TEST(WaitForEvent, TimesOutInSlices)
{
    FakeScanner scanner;
    EXPECT_FALSE(wait_for_event(scanner, 1s).has_value());
    EXPECT_EQ(scanner.interrupt_timeouts.size(), 4U); // 4 x 250 ms
    EXPECT_THAT(scanner.interrupt_timeouts, Each(Le(kEventSlice)));
}

TEST(WaitForEvent, ZeroTimeoutStillPollsOnceWithoutBlockingForever)
{
    FakeScanner scanner;
    EXPECT_FALSE(wait_for_event(scanner, 0ms).has_value());
    ASSERT_EQ(scanner.interrupt_timeouts.size(), 1U);
    EXPECT_GT(scanner.interrupt_timeouts[0], 0ms); // libusb: 0 = infinite
}

TEST(DecodeEvent, NamesAreLowerCase)
{
    for (const Event e : {Event::HolderInserted, Event::PositiveButton, Event::NegativeButton, Event::CustomButton,
                          Event::EjectButton, Event::Unknown}) {
        const std::string name(to_string(e));
        SCOPED_TRACE(name);
        EXPECT_FALSE(name.empty());
        EXPECT_TRUE(std::none_of(name.begin(), name.end(), [](char c) { return c >= 'A' && c <= 'Z'; }));
    }
}

TEST(DeviceEvent, ComparesKindAndCode)
{
    EXPECT_EQ(decode_event(0x20), (DeviceEvent{Event::PositiveButton, 0x20}));
    EXPECT_NE(decode_event(0x20), decode_event(0x40));
    EXPECT_NE((DeviceEvent{Event::Unknown, 0x01}), (DeviceEvent{Event::Unknown, 0x02}));
}

TEST(WaitForEvent, StopsWhenCancelled)
{
    FakeScanner scanner;
    int asked = 0;
    EXPECT_FALSE(wait_for_event(scanner, 10s, [&asked] { return ++asked == 3; }).has_value());
    EXPECT_EQ(asked, 3);
    EXPECT_EQ(scanner.interrupt_timeouts.size(), 2U); // two slices, then cancelled before the third
}

TEST(WaitForHolderInsertion, StopsWhenCancelled)
{
    FakeScanner scanner;
    EXPECT_FALSE(wait_for_holder_insertion(scanner, 10s, {}, [] { return true; }));
    EXPECT_TRUE(scanner.interrupt_timeouts.empty());
}

TEST(DrainEvents, DiscardsQueuedEvents)
{
    FakeScanner scanner;
    scanner.interrupts = {{0x08}, {0x44}};
    EXPECT_EQ(drain_events(scanner), 2U);
    EXPECT_TRUE(scanner.interrupts.empty());
}

TEST(DrainEvents, WaitsLongerThanThePollingInterval)
{
    // bInterval 8 at High Speed = 16 ms; a 1 ms read never saw a queued event.
    FakeScanner scanner;
    static_cast<void>(drain_events(scanner));
    ASSERT_EQ(scanner.interrupt_timeouts.size(), 1U);
    EXPECT_GE(scanner.interrupt_timeouts[0], std::chrono::milliseconds{32});
}

TEST(DrainEvents, IsBounded)
{
    FakeScanner scanner;
    for (int i = 0; i < 100; ++i) {
        scanner.interrupts.push_back({0x20});
    }
    EXPECT_EQ(drain_events(scanner), 16U);
}

TEST(WaitForHolderInsertion, ReportsOtherEventsAndStopsAtInsertion)
{
    FakeScanner scanner;
    scanner.interrupts = {{}, {0x40}, {0x08}, {0x20}};
    std::vector<Event> others;
    EXPECT_TRUE(wait_for_holder_insertion(scanner, 10s, [&](const DeviceEvent& e) { others.push_back(e.kind); }));
    EXPECT_EQ(others, std::vector<Event>{Event::NegativeButton});
    EXPECT_EQ(scanner.interrupts.size(), 1U); // the 0x20 after it is left alone
}

TEST(WaitForHolderInsertion, TimesOut)
{
    FakeScanner scanner;
    scanner.interrupts = {{0x20}};
    EXPECT_FALSE(wait_for_holder_insertion(scanner, 500ms));
    EXPECT_EQ(scanner.interrupt_timeouts.size(), 2U);
}

} // namespace
} // namespace scan135::device
