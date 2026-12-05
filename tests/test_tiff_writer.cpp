#include "scan135/image/tiff_writer.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <zlib.h>

#include <cstddef>
#include <cstdint>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace scan135::image {
namespace {

using ::testing::ElementsAre;

/**
 * @brief Minimal independent TIFF reader: first IFD, chunky 16-bit strips,
 * compression 1 or 8, predictor 1 or 2, classic or BigTIFF.
 */
class TiffReader {
public:
    explicit TiffReader(std::string file) : file_(std::move(file))
    {
        if (file_.substr(0, 2) != "II") {
            throw std::runtime_error("not little-endian");
        }
        const auto version = get(2, 2);
        big_ = version == 43;
        if (!big_ && version != 42) {
            throw std::runtime_error("bad version");
        }
        std::uint64_t at = big_ ? get(8, 8) : get(4, 4);
        const std::uint64_t count = get(at, big_ ? 8 : 2);
        at += big_ ? 8 : 2;
        std::uint16_t previous = 0;
        for (std::uint64_t i = 0; i < count; ++i, at += big_ ? 20 : 12) {
            const auto tag = static_cast<std::uint16_t>(get(at, 2));
            if (tag <= previous) {
                throw std::runtime_error("tags not ascending");
            }
            previous = tag;
            types_[tag] = static_cast<std::uint16_t>(get(at + 2, 2));
            const std::uint64_t n = get(at + 4, big_ ? 8 : 4);
            const unsigned size = type_size(types_[tag]);
            const std::uint64_t field = at + (big_ ? 12 : 8);
            const std::uint64_t data = n * size <= (big_ ? 8U : 4U) ? field : get(field, big_ ? 8 : 4);
            if (data % 2 != 0) {
                throw std::runtime_error("odd value offset");
            }
            auto& values = tags_[tag];
            if (types_[tag] == 2) {
                text_[tag] = file_.substr(data, n);
            }
            for (std::uint64_t k = 0; k < n && types_[tag] != 2; ++k) {
                if (types_[tag] == 5) { // numerator, denominator
                    values.push_back(get(data + (k * size), 4));
                    values.push_back(get(data + (k * size) + 4, 4));
                }
                else {
                    values.push_back(get(data + (k * size), size));
                }
            }
        }
    }

    [[nodiscard]] auto big() const -> bool { return big_; }
    [[nodiscard]] auto tag(std::uint16_t t) const -> const std::vector<std::uint64_t>& { return tags_.at(t); }
    [[nodiscard]] auto type(std::uint16_t t) const -> std::uint16_t { return types_.at(t); }
    [[nodiscard]] auto has(std::uint16_t t) const -> bool { return tags_.count(t) != 0; }
    [[nodiscard]] auto text(std::uint16_t t) const -> const std::string& { return text_.at(t); }

    /** @brief All samples, decoded. */
    [[nodiscard]] auto samples() const -> std::vector<std::uint16_t>
    {
        const std::uint64_t width = tag(256).at(0);
        const std::uint64_t height = tag(257).at(0);
        const std::uint64_t channels = tag(277).at(0);
        const std::uint64_t rows = tag(278).at(0);
        const bool deflate = tag(259).at(0) == 8;
        const bool predictor = has(317) && tag(317).at(0) == 2;
        const auto& offsets = tag(273);
        const auto& counts = tag(279);
        const std::uint64_t line = width * channels;
        std::vector<std::uint16_t> out;
        for (std::size_t s = 0; s < offsets.size(); ++s) {
            const std::uint64_t strip_rows = std::min(rows, height - (s * rows));
            std::string bytes = file_.substr(offsets[s], counts[s]);
            if (deflate) {
                std::string raw(strip_rows * line * 2, '\0');
                uLongf size = raw.size();
                // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): zlib takes bytes
                if (uncompress(reinterpret_cast<Bytef*>(raw.data()), &size,
                               // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast)
                               reinterpret_cast<const Bytef*>(bytes.data()), bytes.size()) != Z_OK ||
                    size != raw.size()) {
                    throw std::runtime_error("inflate failed");
                }
                bytes = raw;
            }
            if (bytes.size() != strip_rows * line * 2) {
                throw std::runtime_error("strip size");
            }
            for (std::uint64_t r = 0; r < strip_rows; ++r) {
                for (std::uint64_t i = 0; i < line; ++i) {
                    const std::size_t at = (r * line + i) * 2;
                    auto v = static_cast<std::uint16_t>(static_cast<std::uint8_t>(bytes[at]) |
                                                        (static_cast<std::uint8_t>(bytes[at + 1]) << 8U));
                    if (predictor && i >= channels) {
                        v = static_cast<std::uint16_t>(v + out[out.size() - channels]);
                    }
                    out.push_back(v);
                }
            }
        }
        return out;
    }

private:
    static auto type_size(std::uint16_t type) -> unsigned
    {
        switch (type) {
        case 2: return 1;
        case 3: return 2;
        case 4: return 4;
        case 5:  // two LONGs
        case 16: // LONG8
            return 8;
        default: throw std::runtime_error("unknown type");
        }
    }
    [[nodiscard]] auto get(std::uint64_t at, unsigned bytes) const -> std::uint64_t
    {
        if (at + bytes > file_.size()) {
            throw std::runtime_error("read past the end");
        }
        std::uint64_t v = 0;
        for (unsigned i = 0; i < bytes; ++i) {
            v |= std::uint64_t{static_cast<std::uint8_t>(file_[at + i])} << (8U * i);
        }
        return v;
    }

    std::string file_;
    bool big_{false};
    std::map<std::uint16_t, std::vector<std::uint64_t>> tags_;
    std::map<std::uint16_t, std::uint16_t> types_;
    std::map<std::uint16_t, std::string> text_;
};

/** @brief A deterministic test pattern: ramps plus wrap-around neighbours for the predictor. */
auto pattern_line(std::uint32_t width, std::uint16_t channels, std::uint32_t y) -> std::vector<std::uint16_t>
{
    std::vector<std::uint16_t> line;
    for (std::uint32_t x = 0; x < width; ++x) {
        for (std::uint16_t c = 0; c < channels; ++c) {
            const std::uint32_t v = (x % 2 == 0 && c == 0) ? 65535U : (x * 977U) + (y * 131U) + (c * 4099U);
            line.push_back(static_cast<std::uint16_t>(v));
        }
    }
    return line;
}

struct Written {
    std::string file;
    std::vector<std::uint16_t> samples;
    std::uint32_t rows_per_strip;
    bool big;
};

auto write_pattern(const TiffFormat& format, const std::string& prefix = {}) -> Written
{
    std::ostringstream out;
    out << prefix;
    TiffWriter writer(out, format);
    std::vector<std::uint16_t> all;
    for (std::uint32_t y = 0; y < format.height; ++y) {
        const auto line = pattern_line(format.width, format.channels, y);
        all.insert(all.end(), line.begin(), line.end());
        writer.write_line(line);
    }
    writer.finish();
    return {out.str().substr(prefix.size()), all, writer.rows_per_strip(), writer.big_tiff()};
}

auto small(std::uint16_t channels, TiffCompression compression) -> TiffFormat
{
    TiffFormat f;
    f.width = 7;
    f.height = 5;
    f.channels = channels;
    f.dpi = 3600;
    f.compression = compression;
    return f;
}

// --- round trips -----------------------------------------------------------------

TEST(TiffWriter, RgbDeflateRoundTripAndTags)
{
    const Written w = write_pattern(small(3, TiffCompression::Deflate));
    const TiffReader r(w.file);
    EXPECT_FALSE(r.big());
    EXPECT_EQ(r.samples(), w.samples);
    EXPECT_THAT(r.tag(256), ElementsAre(7));
    EXPECT_THAT(r.tag(257), ElementsAre(5));
    EXPECT_THAT(r.tag(258), ElementsAre(16, 16, 16));
    EXPECT_THAT(r.tag(259), ElementsAre(8));
    EXPECT_THAT(r.tag(262), ElementsAre(2));
    EXPECT_THAT(r.tag(277), ElementsAre(3));
    EXPECT_THAT(r.tag(282), ElementsAre(3600, 1));
    EXPECT_THAT(r.tag(283), ElementsAre(3600, 1));
    EXPECT_THAT(r.tag(284), ElementsAre(1));
    EXPECT_THAT(r.tag(296), ElementsAre(2));
    EXPECT_THAT(r.tag(317), ElementsAre(2));
    EXPECT_EQ(r.text(305), std::string("scan135") + '\0');
    EXPECT_FALSE(r.has(338));
    EXPECT_EQ(r.type(273), 4);
}

TEST(TiffWriter, RgbiHasAnUnspecifiedExtraSample)
{
    const Written w = write_pattern(small(4, TiffCompression::Deflate));
    const TiffReader r(w.file);
    EXPECT_EQ(r.samples(), w.samples);
    EXPECT_THAT(r.tag(258), ElementsAre(16, 16, 16, 16));
    EXPECT_THAT(r.tag(262), ElementsAre(2));
    EXPECT_THAT(r.tag(338), ElementsAre(0));
}

TEST(TiffWriter, GreyUncompressedRoundTrip)
{
    TiffFormat f = small(1, TiffCompression::None);
    f.dpi = 0;
    f.software.clear();
    const Written w = write_pattern(f);
    const TiffReader r(w.file);
    EXPECT_EQ(r.samples(), w.samples);
    EXPECT_THAT(r.tag(259), ElementsAre(1));
    EXPECT_THAT(r.tag(262), ElementsAre(1));
    EXPECT_FALSE(r.has(282));
    EXPECT_FALSE(r.has(296));
    EXPECT_FALSE(r.has(305));
    EXPECT_FALSE(r.has(317));
    // Uncompressed: header, then the samples as they are.
    EXPECT_EQ(r.tag(273).at(0), 8U);
    EXPECT_EQ(r.tag(279).at(0), 7U * 5U * 2U);
}

TEST(TiffWriter, ManyStripsWithAShortLastOne)
{
    TiffFormat f = small(3, TiffCompression::Deflate);
    f.width = 40000; // 240 000 bytes per line: 2 rows per strip
    const Written w = write_pattern(f);
    EXPECT_EQ(w.rows_per_strip, 2U);
    const TiffReader r(w.file);
    EXPECT_THAT(r.tag(278), ElementsAre(2));
    EXPECT_EQ(r.tag(273).size(), 3U); // 2 + 2 + 1 rows
    EXPECT_EQ(r.samples(), w.samples);
}

TEST(TiffWriter, ForcedBigTiffRoundTrip)
{
    for (const auto compression : {TiffCompression::None, TiffCompression::Deflate}) {
        TiffFormat f = small(4, compression);
        f.big_tiff = true;
        const Written w = write_pattern(f);
        EXPECT_TRUE(w.big);
        const TiffReader r(w.file);
        EXPECT_TRUE(r.big());
        EXPECT_EQ(r.type(273), 16);
        EXPECT_EQ(r.type(279), 16);
        EXPECT_EQ(r.samples(), w.samples);
    }
}

TEST(TiffWriter, OffsetsAreRelativeToTheStartOfTheTiff)
{
    const Written w = write_pattern(small(3, TiffCompression::Deflate), "prefix!");
    const TiffReader r(w.file);
    EXPECT_EQ(r.samples(), w.samples);
}

TEST(TiffWriter, ConstantImageCompressesWell)
{
    TiffFormat f = small(3, TiffCompression::Deflate);
    f.width = 1000;
    f.height = 100;
    std::ostringstream out;
    TiffWriter writer(out, f);
    const std::vector<std::uint16_t> line(3000, 12345);
    for (int y = 0; y < 100; ++y) {
        writer.write_line(line);
    }
    writer.finish();
    EXPECT_LT(out.str().size(), 10000U); // 600 000 bytes of samples
    EXPECT_EQ(TiffReader(out.str()).samples(), std::vector<std::uint16_t>(300000, 12345));
}

// --- errors ----------------------------------------------------------------------

TEST(TiffWriter, RejectsInvalidFormats)
{
    std::ostringstream out;
    TiffFormat f = small(3, TiffCompression::Deflate);
    f.channels = 2;
    EXPECT_THROW(TiffWriter(out, f), std::invalid_argument);
    f = small(3, TiffCompression::Deflate);
    f.width = 0;
    EXPECT_THROW(TiffWriter(out, f), std::invalid_argument);
    f = small(3, TiffCompression::Deflate);
    f.height = 0;
    EXPECT_THROW(TiffWriter(out, f), std::invalid_argument);
    f = small(3, TiffCompression::Deflate);
    f.deflate_level = 0;
    EXPECT_THROW(TiffWriter(out, f), std::invalid_argument);
    f.deflate_level = 10;
    EXPECT_THROW(TiffWriter(out, f), std::invalid_argument);
}

TEST(TiffWriter, BufferAndVectorLinesWriteTheSameFile)
{
    for (const auto compression : {TiffCompression::None, TiffCompression::Deflate}) {
        const TiffFormat format = small(3, compression);
        std::ostringstream out;
        TiffWriter writer(out, format);
        for (std::uint32_t y = 0; y < format.height; ++y) {
            const auto line = pattern_line(format.width, format.channels, y);
            writer.write_line(line.data(), line.size());
        }
        writer.finish();
        EXPECT_EQ(out.str(), write_pattern(format).file);
    }
}

TEST(TiffWriter, RejectsANullBuffer)
{
    std::ostringstream out;
    TiffWriter writer(out, small(3, TiffCompression::None));
    EXPECT_THROW(writer.write_line(nullptr, 21), std::invalid_argument);
}

TEST(TiffWriter, RejectsWrongLineLengthAndLineCounts)
{
    std::ostringstream out;
    TiffWriter writer(out, small(3, TiffCompression::Deflate));
    EXPECT_THROW(writer.write_line(std::vector<std::uint16_t>(20)), std::invalid_argument);
    for (std::uint32_t y = 0; y < 4; ++y) {
        writer.write_line(pattern_line(7, 3, y));
    }
    EXPECT_THROW(writer.finish(), std::logic_error); // 4 of 5 lines
    writer.write_line(pattern_line(7, 3, 4));
    EXPECT_THROW(writer.write_line(pattern_line(7, 3, 5)), std::logic_error);
    writer.finish();
    EXPECT_THROW(writer.finish(), std::logic_error);
}

TEST(TiffWriter, ReportsWriteErrors)
{
    std::ostringstream out;
    out.setstate(std::ios::badbit);
    EXPECT_THROW(TiffWriter(out, small(3, TiffCompression::Deflate)), std::runtime_error);
}

/** @brief A seekable buffer that refuses to grow past `limit` bytes (a full disk). */
class FullDisk : public std::stringbuf {
public:
    explicit FullDisk(std::streamsize limit) : limit_(limit) {}

protected:
    auto xsputn(const char* s, std::streamsize n) -> std::streamsize override
    {
        const auto at = static_cast<std::streamsize>(pptr() - pbase()); // NOLINT(*-pointer-arithmetic)
        if (at + n > limit_) {
            return 0;
        }
        return std::stringbuf::xsputn(s, n);
    }

private:
    std::streamsize limit_;
};

TEST(TiffWriter, ReportsAFullDiskWhileWritingStrips)
{
    TiffFormat f = small(3, TiffCompression::None);
    f.width = 100000; // 600 000 bytes per line: one strip per line
    FullDisk disk(1000000);
    std::ostream out(&disk);
    TiffWriter writer(out, f);
    writer.write_line(pattern_line(f.width, 3, 0));
    EXPECT_THROW(writer.write_line(pattern_line(f.width, 3, 1)), std::runtime_error);
}

// --- sizes -----------------------------------------------------------------------

TEST(TiffWriter, RowsPerStripFillHalfAMebibyte)
{
    EXPECT_EQ(tiff_rows_per_strip(std::size_t{5256} * 6U), 16U);  // 3600 dpi RGB
    EXPECT_EQ(tiff_rows_per_strip(std::size_t{10512} * 8U), 6U);  // 7200 dpi RGBI
    EXPECT_EQ(tiff_rows_per_strip(1U << 20U), 1U);    // longer than a strip
    EXPECT_EQ(tiff_rows_per_strip(0), 1U);
}

TEST(TiffWriter, BigTiffOnlyWhenAWholeHolderPasses4GiB)
{
    TiffFormat f;
    f.channels = 3;
    f.width = 10512; // 7200 dpi, 10 inches: 4.5 GB
    f.height = 72000;
    EXPECT_TRUE(tiff_needs_big_tiff(f));
    f.width = 5256; // 3600 dpi RGBI: 1.5 GB
    f.height = 36000;
    f.channels = 4;
    EXPECT_FALSE(tiff_needs_big_tiff(f));
    f.compression = TiffCompression::None;
    f.width = 0xFFFFFFFFU; // overflow guard
    f.height = 0xFFFFFFFFU;
    EXPECT_TRUE(tiff_needs_big_tiff(f));
}

} // namespace
} // namespace scan135::image
