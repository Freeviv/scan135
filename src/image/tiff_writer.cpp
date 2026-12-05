#include "scan135/image/tiff_writer.hpp"

#include <zlib.h>

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <utility>

namespace scan135::image {
namespace {

constexpr std::size_t kStripTarget = std::size_t{512} * 1024U;
constexpr std::uint64_t kClassicLimit = std::numeric_limits<std::uint32_t>::max();
// Longest line the writer accepts (zlib sizes are 32-bit on some platforms).
constexpr std::uint64_t kMaxLineBytes = std::numeric_limits<std::int32_t>::max() / 2;

// TIFF field types.
constexpr std::uint16_t kAscii = 2;
constexpr std::uint16_t kShort = 3;
constexpr std::uint16_t kLong = 4;
constexpr std::uint16_t kRational = 5;
constexpr std::uint16_t kLong8 = 16;

// Tags, in the ascending order the IFD needs.
constexpr std::uint16_t kImageWidth = 256;
constexpr std::uint16_t kImageLength = 257;
constexpr std::uint16_t kBitsPerSample = 258;
constexpr std::uint16_t kCompression = 259;
constexpr std::uint16_t kPhotometric = 262;
constexpr std::uint16_t kStripOffsets = 273;
constexpr std::uint16_t kSamplesPerPixel = 277;
constexpr std::uint16_t kRowsPerStrip = 278;
constexpr std::uint16_t kStripByteCounts = 279;
constexpr std::uint16_t kXResolution = 282;
constexpr std::uint16_t kYResolution = 283;
constexpr std::uint16_t kPlanarConfig = 284;
constexpr std::uint16_t kResolutionUnit = 296;
constexpr std::uint16_t kSoftware = 305;
constexpr std::uint16_t kPredictor = 317;
constexpr std::uint16_t kExtraSamples = 338;

constexpr std::uint16_t kCompressionNone = 1;
constexpr std::uint16_t kCompressionDeflate = 8;
constexpr std::uint16_t kBlackIsZero = 1;
constexpr std::uint16_t kRgb = 2;
constexpr std::uint16_t kChunky = 1;
constexpr std::uint16_t kInch = 2;
constexpr std::uint16_t kHorizontalPredictor = 2;
constexpr std::uint16_t kUnspecifiedExtra = 0;
constexpr std::uint16_t kBitsPerSampleValue = 16;

void put_le(std::vector<std::uint8_t>& out, std::uint64_t value, unsigned bytes)
{
    for (unsigned i = 0; i < bytes; ++i) {
        out.push_back(static_cast<std::uint8_t>((value >> (8U * i)) & 0xFFU));
    }
}

struct Entry {
    std::uint16_t tag;
    std::uint16_t type;
    std::uint64_t count;
    std::vector<std::uint8_t> data; ///< little-endian values
};

auto shorts(std::uint16_t tag, const std::vector<std::uint16_t>& values) -> Entry
{
    Entry e{tag, kShort, values.size(), {}};
    for (const auto v : values) {
        put_le(e.data, v, 2);
    }
    return e;
}

auto longs(std::uint16_t tag, const std::vector<std::uint64_t>& values, bool long8) -> Entry
{
    Entry e{tag, long8 ? kLong8 : kLong, values.size(), {}};
    for (const auto v : values) {
        put_le(e.data, v, long8 ? 8 : 4);
    }
    return e;
}

auto rational(std::uint16_t tag, std::uint32_t numerator) -> Entry
{
    Entry e{tag, kRational, 1, {}};
    put_le(e.data, numerator, 4);
    put_le(e.data, 1, 4);
    return e;
}

auto ascii(std::uint16_t tag, const std::string& text) -> Entry
{
    Entry e{tag, kAscii, text.size() + 1, {text.begin(), text.end()}};
    e.data.push_back(0);
    return e;
}

[[nodiscard]] auto line_bytes(const TiffFormat& f) noexcept -> std::uint64_t
{
    return std::uint64_t{f.width} * f.channels * 2U;
}

} // namespace

auto tiff_rows_per_strip(std::size_t line_bytes) noexcept -> std::uint32_t
{
    if (line_bytes == 0 || line_bytes >= kStripTarget) {
        return 1;
    }
    return static_cast<std::uint32_t>(kStripTarget / line_bytes);
}

auto tiff_needs_big_tiff(const TiffFormat& format) noexcept -> bool
{
    const std::uint64_t line = line_bytes(format);
    if (line == 0 || format.height == 0) {
        return false;
    }
    if (line > kClassicLimit / format.height) {
        return true;
    }
    const std::uint64_t total = line * format.height;
    const std::uint64_t rows = tiff_rows_per_strip(static_cast<std::size_t>(line));
    const std::uint64_t strips = (format.height + rows - 1) / rows;
    std::uint64_t worst = total;
    if (format.compression == TiffCompression::Deflate) {
        // zlib's compressBound(), summed over the strips.
        worst += (total >> 12U) + (total >> 14U) + (total >> 25U) + (13U * strips);
    }
    // Header, IFD, both strip arrays, resolution and software text.
    worst += 1024U + (16U * strips) + format.software.size();
    return worst > kClassicLimit;
}

TiffWriter::TiffWriter(std::ostream& out, TiffFormat format) : out_(&out), format_(std::move(format))
{
    if (format_.width == 0 || format_.height == 0) {
        throw std::invalid_argument("TIFF: empty image");
    }
    if (format_.channels != 1 && format_.channels != 3 && format_.channels != 4) {
        throw std::invalid_argument("TIFF: unsupported channel count " + std::to_string(format_.channels));
    }
    if (format_.compression == TiffCompression::Deflate && (format_.deflate_level < 1 || format_.deflate_level > 9)) {
        throw std::invalid_argument("TIFF: deflate level must be 1..9");
    }
    const std::uint64_t line = line_bytes(format_);
    if (line > kMaxLineBytes) {
        throw std::invalid_argument("TIFF: line too long");
    }
    rows_per_strip_ = std::min(tiff_rows_per_strip(static_cast<std::size_t>(line)), format_.height);
    big_ = format_.big_tiff || tiff_needs_big_tiff(format_);
    start_ = out_->tellp();
    if (start_ < 0) {
        throw std::runtime_error("TIFF: the output stream is not seekable");
    }
    std::vector<std::uint8_t> header{'I', 'I'};
    if (big_) {
        put_le(header, 43, 2);
        put_le(header, 8, 2); // offset size
        put_le(header, 0, 2);
        put_le(header, 0, 8); // first IFD, patched by finish()
    }
    else {
        put_le(header, 42, 2);
        put_le(header, 0, 4);
    }
    write_bytes(header);
    strip_.reserve(static_cast<std::size_t>(line) * rows_per_strip_);
}

void TiffWriter::write_line(const std::vector<std::uint16_t>& samples)
{
    write_line(samples.data(), samples.size());
}

void TiffWriter::write_line(const std::uint16_t* samples, std::size_t size)
{
    if (finished_ || lines_ >= format_.height) {
        throw std::logic_error("TIFF: more lines than the image height");
    }
    if (size != std::size_t{format_.width} * format_.channels) {
        throw std::invalid_argument("TIFF: line has " + std::to_string(size) + " samples, expected " +
                                    std::to_string(std::size_t{format_.width} * format_.channels));
    }
    if (samples == nullptr) {
        throw std::invalid_argument("TIFF: no line data");
    }
    const std::uint16_t* line = samples;
    if (format_.compression == TiffCompression::Deflate) {
        // Predictor 2: every sample minus the same channel of the pixel before (mod 2^16).
        predicted_.assign(samples, samples + size); // NOLINT(cppcoreguidelines-pro-bounds-pointer-arithmetic)
        for (std::size_t i = size; i-- > format_.channels;) {
            // NOLINTNEXTLINE(cppcoreguidelines-pro-bounds-pointer-arithmetic)
            predicted_[i] = static_cast<std::uint16_t>(samples[i] - samples[i - format_.channels]);
        }
        line = predicted_.data();
    }
    for (std::size_t i = 0; i < size; ++i) {
        const std::uint16_t sample = line[i]; // NOLINT(cppcoreguidelines-pro-bounds-pointer-arithmetic)
        strip_.push_back(static_cast<std::uint8_t>(sample & 0xFFU));
        strip_.push_back(static_cast<std::uint8_t>(sample >> 8U));
    }
    ++lines_;
    if (lines_ % rows_per_strip_ == 0 || lines_ == format_.height) {
        flush_strip();
    }
}

void TiffWriter::flush_strip()
{
    if (strip_.empty()) {
        return;
    }
    const std::uint64_t offset = position();
    if (format_.compression == TiffCompression::Deflate) {
        uLongf size = compressBound(static_cast<uLong>(strip_.size()));
        std::vector<std::uint8_t> packed(size);
        if (compress2(packed.data(), &size, strip_.data(), static_cast<uLong>(strip_.size()), format_.deflate_level) !=
            Z_OK) {
            throw std::runtime_error("TIFF: deflate failed");
        }
        packed.resize(size);
        write_bytes(packed);
    }
    else {
        write_bytes(strip_);
    }
    strip_offsets_.push_back(offset);
    strip_byte_counts_.push_back(position() - offset);
    strip_.clear();
}

void TiffWriter::finish()
{
    if (finished_) {
        throw std::logic_error("TIFF: finish() called twice");
    }
    if (lines_ != format_.height) {
        throw std::logic_error("TIFF: " + std::to_string(lines_) + " of " + std::to_string(format_.height) +
                               " lines written");
    }
    finished_ = true;
    flush_strip();

    const bool deflate = format_.compression == TiffCompression::Deflate;
    std::vector<Entry> entries;
    entries.push_back(longs(kImageWidth, {format_.width}, false));
    entries.push_back(longs(kImageLength, {format_.height}, false));
    entries.push_back(shorts(kBitsPerSample, std::vector<std::uint16_t>(format_.channels, kBitsPerSampleValue)));
    entries.push_back(shorts(kCompression, {deflate ? kCompressionDeflate : kCompressionNone}));
    entries.push_back(shorts(kPhotometric, {format_.channels == 1 ? kBlackIsZero : kRgb}));
    entries.push_back(longs(kStripOffsets, strip_offsets_, big_));
    entries.push_back(shorts(kSamplesPerPixel, {format_.channels}));
    entries.push_back(longs(kRowsPerStrip, {rows_per_strip_}, false));
    entries.push_back(longs(kStripByteCounts, strip_byte_counts_, big_));
    if (format_.dpi != 0) {
        entries.push_back(rational(kXResolution, format_.dpi));
        entries.push_back(rational(kYResolution, format_.dpi));
    }
    entries.push_back(shorts(kPlanarConfig, {kChunky}));
    if (format_.dpi != 0) {
        entries.push_back(shorts(kResolutionUnit, {kInch}));
    }
    if (!format_.software.empty()) {
        entries.push_back(ascii(kSoftware, format_.software));
    }
    if (deflate) {
        entries.push_back(shorts(kPredictor, {kHorizontalPredictor}));
    }
    if (format_.channels == 4) {
        entries.push_back(shorts(kExtraSamples, {kUnspecifiedExtra}));
    }

    // The IFD starts on a word boundary; values that do not fit into an entry follow it.
    if (position() % 2 != 0) {
        write_bytes({0});
    }
    const std::uint64_t ifd_offset = position();
    const unsigned offset_bytes = big_ ? 8 : 4;
    const std::uint64_t entry_bytes = big_ ? 20 : 12;
    const unsigned count_bytes = big_ ? 8 : 2;
    const std::uint64_t ifd_end = ifd_offset + count_bytes + (entries.size() * entry_bytes) + offset_bytes;

    std::vector<std::uint8_t> ifd;
    std::vector<std::uint8_t> extra;
    put_le(ifd, entries.size(), count_bytes);
    for (const Entry& e : entries) {
        put_le(ifd, e.tag, 2);
        put_le(ifd, e.type, 2);
        put_le(ifd, e.count, big_ ? 8 : 4);
        if (e.data.size() <= offset_bytes) {
            std::vector<std::uint8_t> value = e.data;
            value.resize(offset_bytes, 0);
            ifd.insert(ifd.end(), value.begin(), value.end());
        }
        else {
            put_le(ifd, ifd_end + extra.size(), offset_bytes);
            extra.insert(extra.end(), e.data.begin(), e.data.end());
            if (extra.size() % 2 != 0) {
                extra.push_back(0);
            }
        }
    }
    put_le(ifd, 0, offset_bytes); // no further IFD
    if (!big_ && ifd_offset + ifd.size() + extra.size() > kClassicLimit) {
        throw std::runtime_error("TIFF: file passed 4 GiB without BigTIFF");
    }
    write_bytes(ifd);
    write_bytes(extra);

    const std::streampos end = out_->tellp();
    out_->seekp(std::streampos{start_ + std::streamoff{big_ ? 8 : 4}});
    std::vector<std::uint8_t> pointer;
    put_le(pointer, ifd_offset, offset_bytes);
    write_bytes(pointer);
    out_->seekp(end);
    out_->flush();
    if (!*out_) {
        throw std::runtime_error("TIFF: write failed");
    }
}

void TiffWriter::write_bytes(const std::vector<std::uint8_t>& bytes)
{
    out_->write(reinterpret_cast<const char*>(bytes.data()), // NOLINT(cppcoreguidelines-pro-type-reinterpret-cast)
               static_cast<std::streamsize>(bytes.size()));
    if (!*out_) {
        throw std::runtime_error("TIFF: write failed");
    }
}

auto TiffWriter::position() const -> std::uint64_t
{
    return static_cast<std::uint64_t>(std::streamoff{out_->tellp()} - start_);
}

} // namespace scan135::image
