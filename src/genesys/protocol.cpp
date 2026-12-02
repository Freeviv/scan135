#include "scan135/genesys/protocol.hpp"

#include "scan135/error.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <string>

namespace scan135::genesys {

namespace {

constexpr std::uint16_t kLowByteMask = 0x00FF;

void check_address(std::uint16_t address)
{
    if (address > kMaxRegisterAddress) {
        throw std::out_of_range("register address out of range: " + std::to_string(address));
    }
}

[[nodiscard]] auto is_high_bank(std::uint16_t address) noexcept -> bool
{
    return (address & kHighBankFlag) != 0U;
}

[[nodiscard]] auto low_byte(std::uint16_t value) noexcept -> std::uint8_t
{
    return static_cast<std::uint8_t>(value & kLowByteMask);
}

[[nodiscard]] auto byte_of(std::uint32_t value, unsigned index) noexcept -> std::uint8_t
{
    return static_cast<std::uint8_t>((value >> (8U * index)) & 0xFFU);
}

}  // namespace

auto make_bulk_header(std::uint32_t address, std::uint32_t length) noexcept -> std::array<std::uint8_t, kBulkHeaderSize>
{
    return {
        byte_of(address, 0), byte_of(address, 1), byte_of(address, 2), byte_of(address, 3),
        byte_of(length, 0),  byte_of(length, 1),  byte_of(length, 2),  byte_of(length, 3),
    };
}

Protocol::Protocol(usb::Transport& transport) noexcept : transport_(&transport) {}

auto Protocol::poll_write_ack() -> bool
{
    constexpr std::size_t kAckSize = 1;
    const usb::ControlSetup setup{kRequestTypeIn, request_for_length(kAckSize), kValueGetRegister, kIndexWriteAck};
    for (int poll = 0; poll < kMaxAckPolls; ++poll) {
        const usb::Bytes reply = transport_->control_in(setup, kAckSize);
        if (reply.size() == kAckSize && (reply[0] & kWriteAckReady) != 0U) {
            return true;
        }
    }
    return false;
}

void Protocol::acknowledged_write(const usb::ControlSetup& setup, const usb::Bytes& data)
{
    for (int attempt = 0; attempt < kMaxWriteAttempts; ++attempt) {
        transport_->control_out(setup, data);
        if (poll_write_ack()) {
            return;
        }
    }
    throw ProtocolError("control write (wValue " + std::to_string(setup.value) + ") not acknowledged after " +
                        std::to_string(kMaxWriteAttempts) + " attempts");
}

auto Protocol::read_register(std::uint16_t address) -> std::uint8_t
{
    check_address(address);

    constexpr std::size_t kReplySize = 2;
    const usb::ControlSetup setup{
        kRequestTypeIn,
        request_for_length(kReplySize),
        static_cast<std::uint16_t>(kValueGetRegister | (address & kHighBankFlag)),
        static_cast<std::uint16_t>((static_cast<unsigned>(low_byte(address)) << 8U) | kIndexReadRegister),
    };

    const usb::Bytes reply = transport_->control_in(setup, kReplySize);
    if (reply.size() != kReplySize) {
        throw ProtocolError("register read: expected 2 bytes, got " + std::to_string(reply.size()));
    }
    if (reply[1] != kReadAck) {
        throw ProtocolError("register read: missing acknowledge byte");
    }
    return reply[0];
}

void Protocol::write_register(std::uint16_t address, std::uint8_t value)
{
    write_registers({RegisterWrite{address, value}});
}

void Protocol::write_registers(const std::vector<RegisterWrite>& writes)
{
    // Validate everything first so an invalid entry never leaves the device
    // half configured.
    for (const RegisterWrite& write : writes) {
        check_address(write.address);
    }

    auto it = writes.cbegin();
    while (it != writes.cend()) {
        const bool high = is_high_bank(it->address);
        usb::Bytes payload;
        payload.reserve(kMaxPairsPerWrite * 2);

        while (it != writes.cend() && is_high_bank(it->address) == high &&
               payload.size() < kMaxPairsPerWrite * 2) {
            payload.push_back(low_byte(it->address));
            payload.push_back(it->value);
            ++it;
        }

        const usb::ControlSetup setup{
            kRequestTypeOut,
            request_for_length(payload.size()),
            static_cast<std::uint16_t>(high ? (kValueSetRegister | kHighBankFlag) : kValueSetRegister),
            kIndexDefault,
        };
        acknowledged_write(setup, payload);
    }
}

void Protocol::write_0x8c(std::uint8_t index, std::uint8_t value)
{
    const usb::Bytes payload{value};
    acknowledged_write({kRequestTypeOut, request_for_length(payload.size()), kValueWrite0x8C, index}, payload);
}

void Protocol::end_scan()
{
    const usb::Bytes payload{0x00};
    acknowledged_write({kRequestTypeOut, request_for_length(payload.size()), kValueEndScan, kIndexDefault},
                       payload);
}

void Protocol::send_bulk_header(BulkKind kind, std::uint32_t address, std::size_t length)
{
    // Callers guarantee length <= kMaxBulkTransfer < 2^32.
    const auto header = make_bulk_header(address, static_cast<std::uint32_t>(length));
    const usb::ControlSetup setup{kRequestTypeOut, request_for_length(header.size()), kValueBuffer,
                                  static_cast<std::uint16_t>(static_cast<std::uint8_t>(kind))};
    acknowledged_write(setup, usb::Bytes(header.cbegin(), header.cend()));
}

void Protocol::finish_bulk()
{
    // The Windows driver reads this byte after every bulk transfer and always
    // got 0x02. Its meaning is unknown, so only the transfer itself is checked.
    constexpr std::size_t kStatusSize = 1;
    const usb::Bytes reply = transport_->control_in(
        {kRequestTypeIn, request_for_length(kStatusSize), kValueGetRegister, kIndexBulkDone}, kStatusSize);
    if (reply.size() != kStatusSize) {
        throw ProtocolError("bulk status: expected 1 byte, got " + std::to_string(reply.size()));
    }
}

auto Protocol::bulk_read(std::size_t length, BulkKind kind) -> usb::Bytes
{
    if (length > kMaxBulkTransfer) {
        throw std::length_error("bulk_read: length exceeds limit");
    }
    if (kind == BulkKind::Write) {
        throw std::invalid_argument("bulk_read: BulkKind::Write is not a read");
    }
    if (length == 0) {
        return {};
    }

    send_bulk_header(kind, kAhbImageBuffer, length);

    usb::Bytes result;
    result.reserve(length);
    while (result.size() < length) {
        const std::size_t chunk = std::min(length - result.size(), max_bulk_chunk_);
        const usb::Bytes data = transport_->bulk_in(chunk);
        if (data.size() != chunk) {
            throw ProtocolError("bulk read: expected " + std::to_string(chunk) + " bytes, got " +
                                std::to_string(data.size()));
        }
        result.insert(result.end(), data.cbegin(), data.cend());
    }
    finish_bulk();
    return result;
}

void Protocol::ahb_write(std::uint32_t address, const usb::Bytes& data)
{
    if (data.size() > kMaxBulkTransfer) {
        throw std::length_error("ahb_write: length exceeds limit");
    }
    if (data.empty()) {
        return;
    }

    send_bulk_header(BulkKind::Write, address, data.size());

    usb::Bytes padded(data);
    padded.resize(padded_bulk_length(data.size()), 0x00);

    std::size_t offset = 0;
    while (offset < padded.size()) {
        const std::size_t chunk = std::min(padded.size() - offset, max_bulk_chunk_);
        const auto first = padded.cbegin() + static_cast<std::ptrdiff_t>(offset);
        transport_->bulk_out(usb::Bytes(first, first + static_cast<std::ptrdiff_t>(chunk)));
        offset += chunk;
    }
    finish_bulk();
}

void Protocol::set_max_bulk_chunk(std::size_t bytes)
{
    if (bytes == 0 || bytes % kBulkPacketSize != 0 || bytes > std::numeric_limits<std::uint32_t>::max()) {
        throw std::invalid_argument("max bulk chunk must be a non-zero multiple of 512");
    }
    max_bulk_chunk_ = bytes;
}

}  // namespace scan135::genesys
