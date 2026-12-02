#include "mock_transport.hpp"

#include "scan135/error.hpp"
#include "scan135/genesys/protocol.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <stdexcept>

namespace scan135::genesys {
namespace {

using test::MockTransport;
using test::SetupIs;
using ::testing::_;
using ::testing::Each;
using ::testing::ElementsAre;
using ::testing::InSequence;
using ::testing::Return;
using ::testing::SizeIs;
using ::testing::StrictMock;

constexpr std::uint8_t kAckReadyByte = 0x01;
constexpr std::uint8_t kAckBusyByte = 0x00;

class ProtocolTest : public ::testing::Test {
protected:
    StrictMock<MockTransport> transport;
    Protocol protocol{transport};

    /** @brief One write acknowledge poll (wValue 0x8E, wIndex 0x20) answering `reply`. */
    void expect_ack(const usb::Bytes& reply = usb::Bytes{kAckReadyByte})
    {
        EXPECT_CALL(transport, control_in(SetupIs(0xC0, 0x0C, 0x8E, 0x20), 1)).WillOnce(Return(reply));
    }

    /** @brief The status read the driver does after every bulk transfer. */
    void expect_bulk_done()
    {
        EXPECT_CALL(transport, control_in(SetupIs(0xC0, 0x0C, 0x8E, 0x18), 1)).WillOnce(Return(usb::Bytes{0x02}));
    }
};

// --- helpers -----------------------------------------------------------------

TEST(RequestForLength, SingleByteUsesRegisterRequest)
{
    EXPECT_EQ(request_for_length(0), kRequestRegister);
    EXPECT_EQ(request_for_length(1), kRequestRegister);
}

TEST(RequestForLength, MultipleBytesUseBufferRequest)
{
    EXPECT_EQ(request_for_length(2), kRequestBuffer);
    EXPECT_EQ(request_for_length(64), kRequestBuffer);
}

TEST(BulkHeader, EncodesAddressAndLengthLittleEndian)
{
    // Captured: read of 515088 bytes from the image FIFO.
    EXPECT_THAT(make_bulk_header(kAhbImageBuffer, 515088U), ElementsAre(0x00, 0x00, 0x00, 0x10, 0x10, 0xDC, 0x07, 0x00));
    // Captured: shading upload of 10672 bytes to 0x10014000.
    EXPECT_THAT(make_bulk_header(0x10014000U, 10672U), ElementsAre(0x00, 0x40, 0x01, 0x10, 0xB0, 0x29, 0x00, 0x00));
}

TEST(PaddedBulkLength, RoundsUpToPacketSize)
{
    EXPECT_EQ(padded_bulk_length(0), 0U);
    EXPECT_EQ(padded_bulk_length(1), 512U);
    EXPECT_EQ(padded_bulk_length(512), 512U);
    EXPECT_EQ(padded_bulk_length(10528), 10752U);  // captured shading upload
    EXPECT_EQ(padded_bulk_length(10672), 10752U);
}

// --- register reads ------------------------------------------------------------

TEST_F(ProtocolTest, ReadLowBankRegister)
{
    EXPECT_CALL(transport, control_in(SetupIs(0xC0, 0x04, 0x8E, 0x3B22), 2)).WillOnce(Return(usb::Bytes{0xAB, 0x55}));
    EXPECT_EQ(protocol.read_register(0x3B), 0xAB);
}

TEST_F(ProtocolTest, ReadHighBankRegisterSetsBankFlag)
{
    EXPECT_CALL(transport, control_in(SetupIs(0xC0, 0x04, 0x18E, 0x0722), 2)).WillOnce(Return(usb::Bytes{0x42, 0x55}));
    EXPECT_EQ(protocol.read_register(0x107), 0x42);
}

TEST_F(ProtocolTest, ReadIsNotAcknowledged)
{
    // Only control OUT transfers get the acknowledge handshake.
    EXPECT_CALL(transport, control_in(SetupIs(0xC0, 0x04, 0x18E, 0x0122), 2)).WillOnce(Return(usb::Bytes{0xD8, 0x55}));
    EXPECT_EQ(protocol.read_register(0x101), 0xD8);
}

TEST_F(ProtocolTest, ReadWithoutAckThrows)
{
    EXPECT_CALL(transport, control_in(_, 2)).WillOnce(Return(usb::Bytes{0x42, 0x00}));
    EXPECT_THROW(static_cast<void>(protocol.read_register(0x10)), ProtocolError);
}

TEST_F(ProtocolTest, ShortReadThrows)
{
    EXPECT_CALL(transport, control_in(_, 2)).WillOnce(Return(usb::Bytes{0x42}));
    EXPECT_THROW(static_cast<void>(protocol.read_register(0x10)), ProtocolError);
}

TEST_F(ProtocolTest, ReadOutOfRangeThrowsWithoutTraffic)
{
    EXPECT_THROW(static_cast<void>(protocol.read_register(0x200)), std::out_of_range);
}

// --- register writes -----------------------------------------------------------

TEST_F(ProtocolTest, WriteSingleRegisterIsAcknowledged)
{
    const InSequence in_order;
    EXPECT_CALL(transport, control_out(SetupIs(0x40, 0x04, 0x83, 0x00), ElementsAre(0x01, 0x22)));
    expect_ack();
    protocol.write_register(0x01, 0x22);
}

TEST_F(ProtocolTest, WriteHighBankRegister)
{
    const InSequence in_order;
    EXPECT_CALL(transport, control_out(SetupIs(0x40, 0x04, 0x183, 0x00), ElementsAre(0x14, 0x80)));
    expect_ack();
    protocol.write_register(0x114, 0x80);
}

TEST_F(ProtocolTest, WritesAreGroupedByBankPreservingOrder)
{
    const InSequence in_order;
    EXPECT_CALL(transport, control_out(SetupIs(0x40, 0x04, 0x83, 0x00), ElementsAre(0x01, 0x11, 0x02, 0x22)));
    expect_ack();
    EXPECT_CALL(transport, control_out(SetupIs(0x40, 0x04, 0x183, 0x00), ElementsAre(0x14, 0x33)));
    expect_ack();
    EXPECT_CALL(transport, control_out(SetupIs(0x40, 0x04, 0x83, 0x00), ElementsAre(0x03, 0x44)));
    expect_ack();
    protocol.write_registers({{0x01, 0x11}, {0x02, 0x22}, {0x114, 0x33}, {0x03, 0x44}});
}

TEST_F(ProtocolTest, LargeWritesAreSplitIntoChunks)
{
    std::vector<RegisterWrite> writes;
    writes.reserve(70);
    for (std::uint16_t reg = 0; reg < 70; ++reg) {
        writes.push_back({reg, static_cast<std::uint8_t>(reg)});
    }
    const InSequence in_order;
    EXPECT_CALL(transport, control_out(_, SizeIs(kMaxPairsPerWrite * 2)));
    expect_ack();
    EXPECT_CALL(transport, control_out(_, SizeIs(kMaxPairsPerWrite * 2)));
    expect_ack();
    EXPECT_CALL(transport, control_out(_, SizeIs((70 - 2 * kMaxPairsPerWrite) * 2)));
    expect_ack();
    protocol.write_registers(writes);
}

TEST_F(ProtocolTest, EmptyWriteSendsNothing)
{
    protocol.write_registers({});
}

TEST_F(ProtocolTest, InvalidAddressRejectsWholeBatchBeforeSending)
{
    EXPECT_THROW(protocol.write_registers({{0x01, 0x00}, {0x200, 0x00}}), std::out_of_range);
}

// --- write acknowledge ---------------------------------------------------------

TEST_F(ProtocolTest, AckIsPolledUntilReady)
{
    const InSequence in_order;
    EXPECT_CALL(transport, control_out(_, _));
    expect_ack(usb::Bytes{kAckBusyByte});
    expect_ack(usb::Bytes{});  // short reply counts as not ready
    expect_ack(usb::Bytes{0xFF});
    protocol.write_register(0x0F, 0x01);
}

TEST_F(ProtocolTest, UnacknowledgedWriteIsRepeated)
{
    const InSequence in_order;
    EXPECT_CALL(transport, control_out(SetupIs(0x40, 0x04, 0x83, 0x00), ElementsAre(0x0F, 0x01)));
    EXPECT_CALL(transport, control_in(SetupIs(0xC0, 0x0C, 0x8E, 0x20), 1))
        .Times(kMaxAckPolls)
        .WillRepeatedly(Return(usb::Bytes{kAckBusyByte}));
    EXPECT_CALL(transport, control_out(SetupIs(0x40, 0x04, 0x83, 0x00), ElementsAre(0x0F, 0x01)));
    expect_ack();
    protocol.write_register(0x0F, 0x01);
}

TEST_F(ProtocolTest, WriteThatIsNeverAcknowledgedThrows)
{
    EXPECT_CALL(transport, control_out(_, _)).Times(kMaxWriteAttempts);
    EXPECT_CALL(transport, control_in(SetupIs(0xC0, 0x0C, 0x8E, 0x20), 1))
        .Times(kMaxWriteAttempts * kMaxAckPolls)
        .WillRepeatedly(Return(usb::Bytes{kAckBusyByte}));
    EXPECT_THROW(protocol.write_register(0x0F, 0x01), ProtocolError);
}

// --- other commands ------------------------------------------------------------

TEST_F(ProtocolTest, Write0x8cUsesIndexAndSingleByteRequest)
{
    // Captured clock setup: 8C idx 0x10 <- 0x0E.
    const InSequence in_order;
    EXPECT_CALL(transport, control_out(SetupIs(0x40, 0x0C, 0x8C, 0x10), ElementsAre(0x0E)));
    expect_ack();
    protocol.write_0x8c(0x10, 0x0E);
}

TEST_F(ProtocolTest, EndScanSendsZeroWith0x8d)
{
    const InSequence in_order;
    EXPECT_CALL(transport, control_out(SetupIs(0x40, 0x0C, 0x8D, 0x00), ElementsAre(0x00)));
    expect_ack();
    protocol.end_scan();
}

// --- bulk read ------------------------------------------------------------------

TEST_F(ProtocolTest, BulkReadSendsOneHeaderAndReadsInChunks)
{
    protocol.set_max_bulk_chunk(512);
    const usb::Bytes first(512, 0xAA);
    const InSequence in_order;
    EXPECT_CALL(transport, control_out(SetupIs(0x40, 0x04, 0x82, 0x00), ElementsAre(0, 0, 0, 0x10, 0x04, 0x02, 0, 0)));
    expect_ack();
    EXPECT_CALL(transport, bulk_in(512)).WillOnce(Return(first));
    EXPECT_CALL(transport, bulk_in(4)).WillOnce(Return(usb::Bytes{1, 2, 3, 4}));
    expect_bulk_done();

    const usb::Bytes data = protocol.bulk_read(516);
    ASSERT_THAT(data, SizeIs(516));
    EXPECT_EQ(data[0], 0xAA);
    EXPECT_EQ(data[515], 4);
}

TEST_F(ProtocolTest, ScanStartReadUsesIndex8)
{
    const InSequence in_order;
    EXPECT_CALL(transport, control_out(SetupIs(0x40, 0x04, 0x82, 0x08), ElementsAre(0, 0, 0, 0x10, 2, 0, 0, 0)));
    expect_ack();
    EXPECT_CALL(transport, bulk_in(2)).WillOnce(Return(usb::Bytes{7, 8}));
    expect_bulk_done();
    EXPECT_THAT(protocol.bulk_read(2, BulkKind::ScanStart), ElementsAre(7, 8));
}

TEST_F(ProtocolTest, BulkReadShortTransferThrows)
{
    EXPECT_CALL(transport, control_out(_, _));
    expect_ack();
    EXPECT_CALL(transport, bulk_in(8)).WillOnce(Return(usb::Bytes{1, 2, 3}));
    EXPECT_THROW(static_cast<void>(protocol.bulk_read(8)), ProtocolError);
}

TEST_F(ProtocolTest, BulkReadZeroLengthSendsNothing)
{
    EXPECT_TRUE(protocol.bulk_read(0).empty());
}

TEST_F(ProtocolTest, BulkReadAboveLimitThrows)
{
    EXPECT_THROW(static_cast<void>(protocol.bulk_read(kMaxBulkTransfer + 1)), std::length_error);
}

TEST_F(ProtocolTest, BulkReadRejectsWriteKind)
{
    EXPECT_THROW(static_cast<void>(protocol.bulk_read(4, BulkKind::Write)), std::invalid_argument);
}

// --- AHB write -------------------------------------------------------------------

TEST_F(ProtocolTest, AhbWriteAnnouncesRealLengthAndPadsData)
{
    const InSequence in_order;
    EXPECT_CALL(transport,
                control_out(SetupIs(0x40, 0x04, 0x82, 0x01), ElementsAre(0x00, 0xC0, 0x00, 0x10, 3, 0, 0, 0)));
    expect_ack();
    EXPECT_CALL(transport, bulk_out(SizeIs(512)))
        .WillOnce([](const usb::Bytes& data) {
            EXPECT_THAT(usb::Bytes(data.cbegin(), data.cbegin() + 3), ElementsAre(9, 8, 7));
            EXPECT_THAT(usb::Bytes(data.cbegin() + 3, data.cend()), Each(0));
        });
    expect_bulk_done();
    protocol.ahb_write(0x1000C000U, {9, 8, 7});
}

TEST_F(ProtocolTest, AhbWriteSplitsPaddedDataIntoChunks)
{
    protocol.set_max_bulk_chunk(1024);
    const InSequence in_order;
    EXPECT_CALL(transport, control_out(SetupIs(0x40, 0x04, 0x82, 0x01), _));
    expect_ack();
    EXPECT_CALL(transport, bulk_out(SizeIs(1024)));
    EXPECT_CALL(transport, bulk_out(SizeIs(512)));  // 1100 bytes -> padded 1536
    expect_bulk_done();
    protocol.ahb_write(0x10014000U, usb::Bytes(1100, 0x11));
}

TEST_F(ProtocolTest, AhbWriteEmptySendsNothing)
{
    protocol.ahb_write(0x10000000U, {});
}

// --- configuration ---------------------------------------------------------------

TEST_F(ProtocolTest, InvalidChunkSizeRejected)
{
    EXPECT_THROW(protocol.set_max_bulk_chunk(0), std::invalid_argument);
    EXPECT_THROW(protocol.set_max_bulk_chunk(1000), std::invalid_argument);
    EXPECT_EQ(protocol.max_bulk_chunk(), kDefaultMaxBulkChunk);
    protocol.set_max_bulk_chunk(2048);
    EXPECT_EQ(protocol.max_bulk_chunk(), 2048U);
}

}  // namespace
}  // namespace scan135::genesys
