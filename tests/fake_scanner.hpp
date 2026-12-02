#ifndef SCAN135_TESTS_FAKE_SCANNER_HPP
#define SCAN135_TESTS_FAKE_SCANNER_HPP

#include "scan135/genesys/protocol.hpp"
#include "scan135/usb/transport.hpp"
#include "scan135/util/text.hpp"

#include <algorithm>
#include <chrono>
#include <deque>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace scan135::test {

/**
 * @brief Fake scanner that answers register reads from per-register queues and logs
 * every Genesys-level operation in the format of tools/capture/decode_usbpcap.py
 * ("RREG 101", "WREG 001=22 002=78", "8C 10=0d"), so expectations can be
 * copied from the recordings. Write acknowledge polls are answered, not logged.
 */
class FakeScanner : public usb::Transport {
public:
    std::map<std::uint16_t, std::deque<std::uint8_t>> reads;
    std::vector<std::string> log;
    std::vector<usb::Bytes> bulk_data;
    std::deque<usb::Bytes> interrupts;
    std::vector<std::chrono::milliseconds> interrupt_timeouts;

    void control_out(const usb::ControlSetup& setup, const usb::Bytes& data) override
    {
        if ((setup.value & 0xFFU) == genesys::kValueSetRegister) {
            const unsigned bank = setup.value & genesys::kHighBankFlag;
            std::string line = "WREG";
            for (std::size_t i = 0; i + 1 < data.size(); i += 2) {
                line += ' ' + util::to_hex(bank | data[i], 3) + '=' + util::to_hex(data[i + 1], 2);
            }
            log.push_back(line);
        }
        else if (setup.value == genesys::kValueBuffer && data.size() == genesys::kBulkHeaderSize) {
            const auto u32 = [&data](std::size_t at) {
                return static_cast<unsigned>(data[at]) | (static_cast<unsigned>(data[at + 1]) << 8U) |
                       (static_cast<unsigned>(data[at + 2]) << 16U) | (static_cast<unsigned>(data[at + 3]) << 24U);
            };
            log.push_back("BULKHDR idx=" + util::to_hex(setup.index, 4) + " addr=" + util::to_hex(u32(0), 8) +
                          " len=" + std::to_string(u32(4)));
        }
        else if (setup.value == genesys::kValueWrite0x8C) {
            log.push_back("8C " + util::to_hex(setup.index, 2) + '=' + util::to_hex(data.at(0), 2));
        }
        else {
            log.push_back("OUT " + util::to_hex(setup.value, 4) + '/' + util::to_hex(setup.index, 4));
        }
    }

    auto control_in(const usb::ControlSetup& setup, std::size_t /*length*/) -> usb::Bytes override
    {
        if ((setup.value & 0xFFU) == genesys::kValueGetRegister && setup.index == genesys::kIndexWriteAck) {
            return {genesys::kWriteAckReady};
        }
        if ((setup.value & 0xFFU) == genesys::kValueGetRegister && setup.index == genesys::kIndexBulkDone) {
            return {0x02};
        }
        if ((setup.value & 0xFFU) == genesys::kValueGetRegister &&
            (setup.index & 0xFFU) == genesys::kIndexReadRegister) {
            const auto address =
                static_cast<std::uint16_t>((setup.value & genesys::kHighBankFlag) | (setup.index >> 8U));
            log.push_back("RREG " + util::to_hex(address, 3));
            auto& queue = reads[address];
            if (queue.empty()) {
                throw std::logic_error("unexpected read of register " + util::to_hex(address, 3));
            }
            const std::uint8_t value = queue.front();
            if (queue.size() > 1) {
                queue.pop_front(); // the last value repeats
            }
            return {value, genesys::kReadAck};
        }
        log.push_back("IN " + util::to_hex(setup.value, 4) + '/' + util::to_hex(setup.index, 4));
        return {0};
    }

    void bulk_out(const usb::Bytes& data) override
    {
        log.push_back("BULK OUT len=" + std::to_string(data.size()));
        bulk_data.push_back(data);
    }
    /**
     * @brief Serves bulk_responses one after the other as a byte stream (a response
     * may span several bulk_in() calls); logs one line per call.
     */
    auto bulk_in(std::size_t length) -> usb::Bytes override
    {
        log.push_back("BULK IN len=" + std::to_string(length));
        if (bulk_responses.empty()) {
            return {};
        }
        usb::Bytes& current = bulk_responses.front();
        const std::size_t n = std::min(length, current.size() - bulk_offset);
        usb::Bytes out(current.begin() + static_cast<std::ptrdiff_t>(bulk_offset),
                       current.begin() + static_cast<std::ptrdiff_t>(bulk_offset + n));
        bulk_offset += n;
        if (bulk_offset == current.size()) {
            bulk_responses.pop_front();
            bulk_offset = 0;
        }
        return out;
    }

    std::deque<usb::Bytes> bulk_responses;
    std::size_t bulk_offset{0};
    /**
     * @brief Each interrupt_in() call takes the next entry; an empty entry or an
     * empty queue is a timeout. The requested timeouts are recorded.
     */
    auto interrupt_in(std::size_t /*length*/, std::chrono::milliseconds timeout) -> usb::Bytes override
    {
        interrupt_timeouts.push_back(timeout);
        if (interrupts.empty()) {
            return {};
        }
        usb::Bytes next = interrupts.front();
        interrupts.pop_front();
        return next;
    }
};

} // namespace scan135::test

#endif // SCAN135_TESTS_FAKE_SCANNER_HPP
