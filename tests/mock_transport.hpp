#ifndef SCAN135_TESTS_MOCK_TRANSPORT_HPP
#define SCAN135_TESTS_MOCK_TRANSPORT_HPP

#include "scan135/usb/transport.hpp"

#include <gmock/gmock.h>

namespace scan135::test {

// GMock macros generate these declarations: they cannot use trailing return
// types or the project's naming.
// NOLINTBEGIN(modernize-use-trailing-return-type)
// NOLINTBEGIN(readability-identifier-naming)
// NOLINTBEGIN(cppcoreguidelines-avoid-const-or-ref-data-members)
class MockTransport : public usb::Transport {
public:
    MOCK_METHOD(void, control_out, (const usb::ControlSetup& setup, const usb::Bytes& data), (override));
    MOCK_METHOD(usb::Bytes, control_in, (const usb::ControlSetup& setup, std::size_t length), (override));
    MOCK_METHOD(void, bulk_out, (const usb::Bytes& data), (override));
    MOCK_METHOD(usb::Bytes, bulk_in, (std::size_t length), (override));
    MOCK_METHOD(usb::Bytes, interrupt_in, (std::size_t length, std::chrono::milliseconds timeout), (override));
};

/** @brief Matches a ControlSetup field by field. */
MATCHER_P4(SetupIs, want_type, want_request, want_value, want_index, "")
{
    return arg.request_type == want_type && arg.request == want_request && arg.value == want_value &&
           arg.index == want_index;
}
// NOLINTEND(cppcoreguidelines-avoid-const-or-ref-data-members)
// NOLINTEND(readability-identifier-naming)
// NOLINTEND(modernize-use-trailing-return-type)

}  // namespace scan135::test

#endif  // SCAN135_TESTS_MOCK_TRANSPORT_HPP
