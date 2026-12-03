#include "scan135/image/tiff_reader.hpp"

#include "scan135/error.hpp"
#include "scan135/image/tiff_writer.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <sstream>
#include <string>
#include <vector>

namespace scan135::image {
namespace {

/** @brief A deterministic test image: every sample differs, with steps the predictor must undo. */
auto test_lines(std::uint32_t width, std::uint32_t height, std::uint16_t channels) -> std::vector<std::vector<std::uint16_t>>
{
    std::vector<std::vector<std::uint16_t>> lines(height);
    for (std::uint32_t y = 0; y < height; ++y) {
        for (std::uint32_t i = 0; i < width * channels; ++i) {
            lines[y].push_back(static_cast<std::uint16_t>((y * 7919U) + (i * 104729U) + ((i % 5) == 0 ? 60000U : 0U)));
        }
    }
    return lines;
}

auto write_file(const TiffFormat& format, const std::vector<std::vector<std::uint16_t>>& lines) -> std::string
{
    std::stringstream out(std::ios::in | std::ios::out | std::ios::binary);
    TiffWriter writer(out, format);
    for (const auto& line : lines) {
        writer.write_line(line);
    }
    writer.finish();
    return out.str();
}

auto read_all(const std::string& file, TiffInfo* info = nullptr) -> std::vector<std::vector<std::uint16_t>>
{
    std::istringstream in(file, std::ios::binary);
    TiffReader reader(in);
    if (info != nullptr) {
        *info = reader.info();
    }
    std::vector<std::vector<std::uint16_t>> lines;
    std::vector<std::uint16_t> line;
    while (reader.read_line(line)) {
        lines.push_back(line);
    }
    EXPECT_EQ(reader.lines_read(), reader.info().height);
    return lines;
}

struct RoundTrip {
    std::uint16_t channels;
    TiffCompression compression;
    bool big_tiff;
};

class TiffRoundTrip : public ::testing::TestWithParam<RoundTrip> {};

TEST_P(TiffRoundTrip, ReadsBackWhatTheWriterWrote)
{
    const RoundTrip p = GetParam();
    TiffFormat format;
    format.width = 37;
    format.height = 3000; // several strips, the last one short
    format.channels = p.channels;
    format.dpi = 3600;
    format.compression = p.compression;
    format.big_tiff = p.big_tiff;
    const auto lines = test_lines(format.width, format.height, format.channels);
    TiffInfo info;
    EXPECT_EQ(read_all(write_file(format, lines), &info), lines);
    EXPECT_EQ(info.width, 37U);
    EXPECT_EQ(info.height, 3000U);
    EXPECT_EQ(info.channels, p.channels);
    EXPECT_EQ(info.dpi, 3600U);
    EXPECT_EQ(info.big_tiff, p.big_tiff);
    EXPECT_EQ(info.compression, p.compression);
}

INSTANTIATE_TEST_SUITE_P(Layouts, TiffRoundTrip,
                         ::testing::Values(RoundTrip{1, TiffCompression::None, false},
                                           RoundTrip{3, TiffCompression::Deflate, false},
                                           RoundTrip{4, TiffCompression::Deflate, false},
                                           RoundTrip{4, TiffCompression::Deflate, true},
                                           RoundTrip{3, TiffCompression::None, true}));

TEST(TiffReader, NoResolutionGivesZeroDpi)
{
    TiffFormat format;
    format.width = 4;
    format.height = 2;
    TiffInfo info;
    static_cast<void>(read_all(write_file(format, test_lines(4, 2, 3)), &info));
    EXPECT_EQ(info.dpi, 0U);
}

TEST(TiffReader, RefusesOtherFiles)
{
    const auto refuses = [](const std::string& file) {
        std::istringstream in(file, std::ios::binary);
        EXPECT_THROW(const TiffReader reader(in), FileFormatError) << file.size() << " bytes";
    };
    refuses("");
    refuses("P6\n2 2\n65535\n");                             // a PPM
    refuses(std::string("MM\0\x2a\0\0\0\x08", 8) + std::string(32, '\0')); // big-endian
    refuses(std::string("II\x2a\0\xff\xff\xff\x7f", 8));      // IFD beyond the end
}

TEST(TiffReader, NamesAnUnfinishedFile)
{
    // What a writer leaves behind when it never gets to finish(): IFD offset 0.
    TiffFormat format;
    format.width = 8;
    format.height = 8;
    std::string file = write_file(format, test_lines(8, 8, 3));
    file.replace(4, 4, std::string(4, '\0'));
    std::istringstream in(file, std::ios::binary);
    try {
        const TiffReader reader(in);
        FAIL() << "no exception";
    }
    catch (const FileFormatError& e) {
        EXPECT_THAT(e.what(), ::testing::HasSubstr("never finished"));
    }
}

TEST(TiffReader, RefusesATruncatedFile)
{
    TiffFormat format;
    format.width = 64;
    format.height = 64;
    format.compression = TiffCompression::None;
    const std::string file = write_file(format, test_lines(64, 64, 3));
    // The IFD sits at the end of the file, so every cut loses it (or a strip).
    for (const std::size_t cut : {std::size_t{100}, file.size() / 2, file.size() - 10}) {
        std::istringstream in(file.substr(0, cut), std::ios::binary);
        EXPECT_THROW(
            {
                TiffReader reader(in);
                std::vector<std::uint16_t> line;
                while (reader.read_line(line)) {
                }
            },
            FileFormatError)
            << "cut at " << cut;
    }
}

TEST(TiffReader, RefusesADamagedStrip)
{
    TiffFormat format;
    format.width = 64;
    format.height = 8;
    std::string file = write_file(format, test_lines(64, 8, 3));
    file[20] = static_cast<char>(file[20] ^ 0x5A); // inside the first (only) deflate strip
    std::istringstream in(file, std::ios::binary);
    TiffReader reader(in);
    std::vector<std::uint16_t> line;
    EXPECT_THROW(static_cast<void>(reader.read_line(line)), FileFormatError);
}

} // namespace
} // namespace scan135::image
