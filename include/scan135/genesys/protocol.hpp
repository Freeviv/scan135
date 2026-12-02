#ifndef SCAN135_GENESYS_PROTOCOL_HPP
#define SCAN135_GENESYS_PROTOCOL_HPP

#include "scan135/usb/transport.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

/**
 * @file
 * @brief Low level USB protocol of the Genesys Logic GL12x scanner ASIC family.
 *
 * GL124 descendant, as used by the 135i (bcdDevice 0x0702). Decoded from the
 * Windows driver (Scanapi_x64.dll, CUsb class) and verified against USBPcap
 * captures of it. usbscan.sys turns IOCTL_READ/WRITE_REGISTERS into vendor
 * control transfers with bRequest 0x0C (1 byte) or 0x04 (more bytes). The
 * wValue constants match the SANE "genesys" backend. See NOTES.md.
 */

namespace scan135::genesys {

inline constexpr std::uint8_t kRequestTypeOut = 0x40;  ///< vendor, host -> device
inline constexpr std::uint8_t kRequestTypeIn = 0xC0;   ///< vendor, device -> host
inline constexpr std::uint8_t kRequestRegister = 0x0C; ///< bRequest for 1-byte transfers
inline constexpr std::uint8_t kRequestBuffer = 0x04;   ///< bRequest for longer transfers

inline constexpr std::uint16_t kValueBuffer = 0x82;       ///< bulk transfer header
inline constexpr std::uint16_t kValueSetRegister = 0x83;  ///< write (reg, value) pairs
inline constexpr std::uint16_t kValueGpioRead = 0x8A;     ///< GPIO read (SANE name)
inline constexpr std::uint16_t kValueGpioWrite = 0x8B;    ///< GPIO write (SANE name); also the flash counter writes
inline constexpr std::uint16_t kValueWrite0x8C = 0x8C;  ///< 1-byte write; clock setup (wIndex 0x10, 0x13)
inline constexpr std::uint16_t kValueEndScan = 0x8D;    ///< sent once after the last image read
inline constexpr std::uint16_t kValueGetRegister = 0x8E; ///< register read and status reads
inline constexpr std::uint16_t kHighBankFlag = 0x100;  ///< set in wValue for registers 0x100-0x1FF

inline constexpr std::uint16_t kIndexDefault = 0x00;      ///< wIndex of most writes
inline constexpr std::uint16_t kIndexReadRegister = 0x22; ///< wIndex low byte of a register read
inline constexpr std::uint16_t kIndexWriteAck = 0x20;  ///< wValue 0x8E: write acknowledge, bit0 = done
inline constexpr std::uint16_t kIndexBulkDone = 0x18;  ///< wValue 0x8E: read after every bulk transfer

inline constexpr std::uint16_t kMaxRegisterAddress = 0x1FF; ///< highest register address
inline constexpr std::uint8_t kReadAck = 0x55;        ///< 2nd byte of a register read reply
inline constexpr std::uint8_t kWriteAckReady = 0x01;  ///< bit in the write acknowledge byte
inline constexpr std::size_t kMaxPairsPerWrite = 32;  ///< 64 byte buffers in the Windows driver

inline constexpr int kMaxAckPolls = 10;      ///< acknowledge polls per write, as the Windows driver
inline constexpr int kMaxWriteAttempts = 10; ///< repeats of an unacknowledged write, as the Windows driver

inline constexpr std::uint32_t kAhbImageBuffer = 0x10000000; ///< AHB address of the image FIFO

inline constexpr std::size_t kBulkHeaderSize = 8;    ///< bytes of a bulk header
inline constexpr std::size_t kBulkPacketSize = 512;  ///< wMaxPacketSize of EP 0x81 / 0x02 (High Speed)
/**
 * @brief Default size of a single bulk_in()/bulk_out() call.
 *
 * The Windows driver uses one bulk header per transfer (up to ~8 MB) and reads
 * it in several URBs.
 */
inline constexpr std::size_t kDefaultMaxBulkChunk = 0x10000;
/** @brief Sanity limit for a single bulk_read()/ahb_write() call (fits the u32 header field). */
inline constexpr std::size_t kMaxBulkTransfer = std::size_t{1} << 30U;

/** @brief One register write. */
struct RegisterWrite {
    std::uint16_t address{}; ///< 0x000-0x1FF
    std::uint8_t value{};    ///< value to write

    /** @brief Equal if address and value are equal. */
    friend auto operator==(const RegisterWrite& a, const RegisterWrite& b) noexcept -> bool
    {
        return a.address == b.address && a.value == b.value;
    }
    /** @brief Negation of operator==. */
    friend auto operator!=(const RegisterWrite& a, const RegisterWrite& b) noexcept -> bool { return !(a == b); }
};

/** @brief wIndex of the bulk header (wValue 0x82). */
enum class BulkKind : std::uint8_t {
    Read = 0x00,       ///< read from the image FIFO
    Write = 0x01,      ///< write to AHB memory (slope tables, shading)
    ScanStart = 0x08,  ///< first read of the final scan; later blocks use Read
};

/**
 * @brief bRequest for a transfer (usbscan.sys rule).
 * @param length Bytes of the data phase.
 * @return kRequestRegister for one byte, otherwise kRequestBuffer.
 */
[[nodiscard]] constexpr auto request_for_length(std::size_t length) noexcept -> std::uint8_t
{
    return length > 1 ? kRequestBuffer : kRequestRegister;
}

/**
 * @brief Rounds up to a multiple of kBulkPacketSize (bulk OUT padding).
 * @param length Bytes.
 * @return The padded length.
 */
[[nodiscard]] constexpr auto padded_bulk_length(std::size_t length) noexcept -> std::size_t
{
    return (length + kBulkPacketSize - 1) / kBulkPacketSize * kBulkPacketSize;
}

/**
 * @brief The 8 byte header announcing a bulk transfer.
 * @param address AHB address.
 * @param length Bytes of the transfer.
 * @return {address (uint32 LE), length (uint32 LE)}.
 */
[[nodiscard]] auto make_bulk_header(std::uint32_t address, std::uint32_t length) noexcept
    -> std::array<std::uint8_t, kBulkHeaderSize>;

/**
 * @brief Register and bulk access to a GL12x ASIC over a Transport.
 *
 * Every control OUT transfer is acknowledged: the device is polled with
 * wValue 0x8E / wIndex 0x20 until bit0 is set, and the write is repeated if it
 * never is (ProtocolError after kMaxWriteAttempts). Register addresses above
 * kMaxRegisterAddress throw std::out_of_range. Does not own the transport; the
 * transport must outlive this object.
 */
class Protocol {
public:
    /**
     * @brief Uses @p transport for all transfers.
     * @param transport The scanner's transport; must outlive the protocol.
     */
    explicit Protocol(usb::Transport& transport) noexcept;

    /**
     * @brief Reads one register.
     * @param address 0x000-0x1FF.
     * @return The value.
     * @throws ProtocolError if the reply is short or lacks the acknowledge byte.
     */
    [[nodiscard]] auto read_register(std::uint16_t address) -> std::uint8_t;

    /**
     * @brief Writes one register.
     * @param address 0x000-0x1FF.
     * @param value The value.
     * @throws ProtocolError if the write is never acknowledged.
     */
    void write_register(std::uint16_t address, std::uint8_t value);

    /**
     * @brief Writes registers in the given order.
     *
     * Consecutive writes to the same bank are batched (max kMaxPairsPerWrite
     * per transfer). All addresses are validated before anything is sent.
     * @param writes The writes.
     * @throws ProtocolError if a write is never acknowledged.
     */
    void write_registers(const std::vector<RegisterWrite>& writes);

    /**
     * @brief One-byte write with wValue 0x8C (SANE: write_0x8c).
     *
     * The Windows driver uses wIndex 0x10 and 0x13 for the clock setup
     * (0x0D idle, 0x0E scanning).
     * @param index wIndex.
     * @param value The byte.
     * @throws ProtocolError if the write is never acknowledged.
     */
    void write_0x8c(std::uint8_t index, std::uint8_t value);

    /**
     * @brief Tells the device that the scan is complete (wValue 0x8D, data 0x00).
     * @throws ProtocolError if the write is never acknowledged.
     */
    void end_scan();

    /**
     * @brief Reads from the image FIFO: one bulk header, then the data in pieces.
     * @param length Bytes to read, in bulk_in() calls of at most max_bulk_chunk() bytes.
     * @param kind Read, or ScanStart for the first block of the final scan.
     * @return The data.
     * @throws std::length_error above kMaxBulkTransfer.
     * @throws std::invalid_argument for BulkKind::Write.
     * @throws ProtocolError if a piece comes back short or the bulk status read fails.
     */
    [[nodiscard]] auto bulk_read(std::size_t length, BulkKind kind = BulkKind::Read) -> usb::Bytes;

    /**
     * @brief Writes to AHB memory (slope tables, shading).
     *
     * The header carries the real length; the data is zero-padded to a
     * multiple of kBulkPacketSize like the Windows driver does.
     * @param address AHB address.
     * @param data The bytes.
     * @throws std::length_error above kMaxBulkTransfer.
     * @throws ProtocolError if the bulk status read fails.
     */
    void ahb_write(std::uint32_t address, const usb::Bytes& data);

    /**
     * @brief Maximum bytes per bulk_in()/bulk_out() call.
     * @param bytes A non-zero multiple of kBulkPacketSize (so only the last piece of a read can be short).
     * @throws std::invalid_argument otherwise.
     */
    void set_max_bulk_chunk(std::size_t bytes);
    /** @return Maximum bytes per bulk_in()/bulk_out() call. */
    [[nodiscard]] auto max_bulk_chunk() const noexcept -> std::size_t { return max_bulk_chunk_; }

private:
    /** @brief Control OUT followed by the write acknowledge handshake. */
    void acknowledged_write(const usb::ControlSetup& setup, const usb::Bytes& data);
    [[nodiscard]] auto poll_write_ack() -> bool;
    void send_bulk_header(BulkKind kind, std::uint32_t address, std::size_t length);
    void finish_bulk();

    usb::Transport* transport_;  // never null
    std::size_t max_bulk_chunk_{kDefaultMaxBulkChunk};
};

}  // namespace scan135::genesys

#endif  // SCAN135_GENESYS_PROTOCOL_HPP
