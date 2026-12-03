#include "scan135/image/tiff_reader.hpp"

#include "scan135/error.hpp"

#include <zlib.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <string>

namespace scan135::image {

namespace {

// Field types.
constexpr std::uint16_t kByte = 1;
constexpr std::uint16_t kAscii = 2;
constexpr std::uint16_t kShort = 3;
constexpr std::uint16_t kLong = 4;
constexpr std::uint16_t kRational = 5;
constexpr std::uint16_t kLong8 = 16;

// Tags.
constexpr std::uint16_t kImageWidth = 256;
constexpr std::uint16_t kImageLength = 257;
constexpr std::uint16_t kBitsPerSample = 258;
constexpr std::uint16_t kCompression = 259;
constexpr std::uint16_t kStripOffsets = 273;
constexpr std::uint16_t kSamplesPerPixel = 277;
constexpr std::uint16_t kRowsPerStrip = 278;
constexpr std::uint16_t kStripByteCounts = 279;
constexpr std::uint16_t kXResolution = 282;
constexpr std::uint16_t kPlanarConfig = 284;
constexpr std::uint16_t kResolutionUnit = 296;
constexpr std::uint16_t kTileWidth = 322;
constexpr std::uint16_t kPredictor = 317;

constexpr std::uint64_t kCompressionNone = 1;
constexpr std::uint64_t kCompressionDeflate = 8;
constexpr std::uint64_t kCompressionDeflateOld = 32946;
constexpr std::uint64_t kChunky = 1;
constexpr std::uint64_t kInch = 2;
constexpr std::uint64_t kCentimetre = 3;
constexpr std::uint64_t kNoPredictor = 1;
constexpr std::uint64_t kHorizontalPredictor = 2;
constexpr std::uint64_t kBitsPerSampleValue = 16;

constexpr std::uint16_t kClassicMagic = 42;
constexpr std::uint16_t kBigMagic = 43;
constexpr std::uint64_t kMaxEntries = 4096;          // far more than any real IFD
constexpr std::uint64_t kMaxValues = std::uint64_t{1} << 24U; // values of one field
constexpr std::uint64_t kMaxStripBytes = std::uint64_t{1} << 30U;

/** @brief One IFD field, integers widened; a RATIONAL keeps numerator, denominator pairs. */
struct Field {
    std::uint16_t type{};
    std::vector<std::uint64_t> values;
};

[[noreturn]] void fail(const std::string& what)
{
    throw FileFormatError("TIFF: " + what);
}

auto type_size(std::uint16_t type) -> std::uint64_t
{
    switch (type) {
    case kByte:
    case kAscii:
        return 1;
    case kShort:
        return 2;
    case kLong:
        return 4;
    case kRational:
    case kLong8:
        return 8;
    default:
        return 0; // other types are skipped
    }
}

auto le(const std::uint8_t* p, unsigned bytes) noexcept -> std::uint64_t
{
    std::uint64_t value = 0;
    for (unsigned i = bytes; i-- > 0;) {
        value = (value << 8U) | p[i]; // NOLINT(*-pointer-arithmetic): bounded by the caller
    }
    return value;
}

/** @brief Reads exactly @p size bytes at @p offset, which must lie inside the file. */
auto read_at(std::istream& in, std::uint64_t file_size, std::uint64_t offset, std::uint64_t size)
    -> std::vector<std::uint8_t>
{
    if (offset > file_size || size > file_size - offset) {
        fail("offset outside the file");
    }
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(size));
    in.clear();
    in.seekg(static_cast<std::streamoff>(offset));
    in.read(reinterpret_cast<char*>(bytes.data()), // NOLINT(*-reinterpret-cast): byte buffer
            static_cast<std::streamsize>(size));
    if (!in || static_cast<std::uint64_t>(in.gcount()) != size) {
        fail("read error");
    }
    return bytes;
}

auto single(const std::map<std::uint16_t, Field>& fields, std::uint16_t tag, std::uint64_t fallback,
            const char* name) -> std::uint64_t
{
    const auto it = fields.find(tag);
    if (it == fields.end()) {
        return fallback;
    }
    if (it->second.type == kRational || it->second.values.empty()) {
        fail(std::string("bad ") + name);
    }
    return it->second.values.front();
}

auto required(const std::map<std::uint16_t, Field>& fields, std::uint16_t tag, const char* name)
    -> const std::vector<std::uint64_t>&
{
    const auto it = fields.find(tag);
    if (it == fields.end() || it->second.values.empty() || it->second.type == kRational) {
        fail(std::string("missing ") + name);
    }
    return it->second.values;
}

/** @brief Resolution in dpi from XResolution/ResolutionUnit, 0 if absent or unusable. */
auto resolution_dpi(const std::map<std::uint16_t, Field>& fields) -> unsigned
{
    const auto it = fields.find(kXResolution);
    if (it == fields.end() || it->second.type != kRational || it->second.values.size() < 2 ||
        it->second.values[1] == 0) {
        return 0;
    }
    const double value = static_cast<double>(it->second.values[0]) / static_cast<double>(it->second.values[1]);
    const std::uint64_t unit = single(fields, kResolutionUnit, kInch, "ResolutionUnit");
    double dpi = 0.0;
    if (unit == kInch) {
        dpi = value;
    }
    else if (unit == kCentimetre) {
        dpi = value * 2.54;
    }
    if (dpi <= 0.0 || dpi > 1e6) {
        return 0;
    }
    return static_cast<unsigned>(std::lround(dpi));
}

} // namespace

TiffReader::TiffReader(std::istream& in) : in_(&in)
{
    in.clear();
    in.seekg(0, std::ios::end);
    const std::streamoff end = in.tellg();
    if (!in || end < 0) {
        fail("stream is not seekable");
    }
    file_size_ = static_cast<std::uint64_t>(end);
    if (file_size_ < 8) {
        fail("file too short");
    }
    const auto header = read_at(in, file_size_, 0, std::min<std::uint64_t>(16, file_size_));
    if (header[0] != 'I' || header[1] != 'I') {
        fail(header[0] == 'M' && header[1] == 'M' ? "big-endian files are not supported" : "not a TIFF file");
    }
    const auto magic = le(&header[2], 2);
    std::uint64_t ifd = 0;
    if (magic == kClassicMagic) {
        ifd = le(&header[4], 4);
    }
    else if (magic == kBigMagic) {
        if (header.size() < 16 || le(&header[4], 2) != 8 || le(&header[6], 2) != 0) {
            fail("bad BigTIFF header");
        }
        info_.big_tiff = true;
        ifd = le(&header[8], 8);
    }
    else {
        fail("not a TIFF file");
    }
    if (ifd == 0) {
        // TiffWriter fills in the IFD offset when it closes the file
        fail("no image directory: the file was never finished (scan interrupted?)");
    }

    // The IFD: entry count, entries.
    const unsigned count_size = info_.big_tiff ? 8 : 2;
    const unsigned entry_size = info_.big_tiff ? 20 : 12;
    const unsigned inline_size = info_.big_tiff ? 8 : 4;
    const std::uint64_t entries = le(read_at(in, file_size_, ifd, count_size).data(), count_size);
    if (entries == 0 || entries > kMaxEntries) {
        fail("bad IFD");
    }
    const auto table = read_at(in, file_size_, ifd + count_size, entries * entry_size);
    std::map<std::uint16_t, Field> fields;
    for (std::uint64_t e = 0; e < entries; ++e) {
        const std::uint8_t* entry = &table[static_cast<std::size_t>(e * entry_size)];
        const auto tag = static_cast<std::uint16_t>(le(entry, 2));
        const auto type = static_cast<std::uint16_t>(le(entry + 2, 2)); // NOLINT(*-pointer-arithmetic)
        const std::uint64_t count = le(entry + 4, info_.big_tiff ? 8 : 4); // NOLINT(*-pointer-arithmetic)
        const std::uint8_t* value = entry + (info_.big_tiff ? 12 : 8); // NOLINT(*-pointer-arithmetic)
        const std::uint64_t size = type_size(type);
        if (size == 0 || type == kAscii) {
            continue; // not needed
        }
        if (count == 0 || count > kMaxValues) {
            fail("bad field count");
        }
        const std::uint64_t bytes = size * count;
        std::vector<std::uint8_t> data = bytes <= inline_size
                                             ? std::vector<std::uint8_t>(value, value + bytes) // NOLINT(*-pointer-arithmetic)
                                             : read_at(in, file_size_, le(value, inline_size), bytes);
        Field field{type, {}};
        if (type == kRational) {
            for (std::uint64_t i = 0; i < count * 2; ++i) {
                field.values.push_back(le(&data[static_cast<std::size_t>(i * 4)], 4));
            }
        }
        else {
            for (std::uint64_t i = 0; i < count; ++i) {
                field.values.push_back(le(&data[static_cast<std::size_t>(i * size)], static_cast<unsigned>(size)));
            }
        }
        fields[tag] = std::move(field);
    }

    if (fields.count(kTileWidth) != 0) {
        fail("tiled files are not supported");
    }
    const std::uint64_t width = required(fields, kImageWidth, "ImageWidth").front();
    const std::uint64_t height = required(fields, kImageLength, "ImageLength").front();
    const std::uint64_t channels = single(fields, kSamplesPerPixel, 1, "SamplesPerPixel");
    if (width == 0 || height == 0 || width > std::numeric_limits<std::uint32_t>::max() ||
        height > std::numeric_limits<std::uint32_t>::max()) {
        fail("bad image size");
    }
    if (channels != 1 && channels != 3 && channels != 4) {
        fail("unsupported samples per pixel: " + std::to_string(channels));
    }
    for (const std::uint64_t bits : required(fields, kBitsPerSample, "BitsPerSample")) {
        if (bits != kBitsPerSampleValue) {
            fail("only 16-bit samples are supported");
        }
    }
    if (single(fields, kPlanarConfig, kChunky, "PlanarConfiguration") != kChunky) {
        fail("planar files are not supported");
    }
    const std::uint64_t compression = single(fields, kCompression, kCompressionNone, "Compression");
    if (compression == kCompressionDeflate || compression == kCompressionDeflateOld) {
        info_.compression = TiffCompression::Deflate;
    }
    else if (compression != kCompressionNone) {
        fail("unsupported compression " + std::to_string(compression));
    }
    const std::uint64_t predictor = single(fields, kPredictor, kNoPredictor, "Predictor");
    if (predictor != kNoPredictor && predictor != kHorizontalPredictor) {
        fail("unsupported predictor");
    }
    predictor_ = predictor == kHorizontalPredictor;

    info_.width = static_cast<std::uint32_t>(width);
    info_.height = static_cast<std::uint32_t>(height);
    info_.channels = static_cast<std::uint16_t>(channels);
    info_.dpi = resolution_dpi(fields);

    const std::uint64_t rows = std::min(single(fields, kRowsPerStrip, height, "RowsPerStrip"), height);
    const std::uint64_t line_bytes = width * channels * 2U;
    if (rows == 0 || line_bytes > kMaxStripBytes / rows) {
        fail("bad RowsPerStrip");
    }
    rows_per_strip_ = static_cast<std::uint32_t>(rows);
    strip_offsets_ = required(fields, kStripOffsets, "StripOffsets");
    strip_byte_counts_ = required(fields, kStripByteCounts, "StripByteCounts");
    const std::uint64_t strips = (height + rows - 1) / rows;
    if (strip_offsets_.size() != strips || strip_byte_counts_.size() != strips) {
        fail("strip count does not match the image size");
    }
    for (std::size_t s = 0; s < strips; ++s) {
        if (strip_offsets_[s] > file_size_ || strip_byte_counts_[s] > file_size_ - strip_offsets_[s]) {
            fail("strip outside the file");
        }
    }
}

void TiffReader::load_strip(std::size_t strip)
{
    const std::uint64_t first = std::uint64_t{strip} * rows_per_strip_;
    strip_lines_ = static_cast<std::size_t>(std::min<std::uint64_t>(rows_per_strip_, info_.height - first));
    const std::size_t line_samples = std::size_t{info_.width} * info_.channels;
    const std::size_t expected = strip_lines_ * line_samples * 2;
    const auto stored = read_at(*in_, file_size_, strip_offsets_[strip], strip_byte_counts_[strip]);

    std::vector<std::uint8_t> raw;
    if (info_.compression == TiffCompression::Deflate) {
        raw.resize(expected);
        auto length = static_cast<uLongf>(expected);
        if (uncompress(raw.data(), &length, stored.data(), static_cast<uLong>(stored.size())) != Z_OK ||
            length != expected) {
            fail("damaged strip " + std::to_string(strip));
        }
    }
    else {
        if (stored.size() < expected) {
            fail("short strip " + std::to_string(strip));
        }
        raw = stored;
    }

    strip_.resize(strip_lines_ * line_samples);
    for (std::size_t i = 0; i < strip_.size(); ++i) {
        strip_[i] = static_cast<std::uint16_t>(raw[2 * i] | (raw[(2 * i) + 1] << 8U));
    }
    if (predictor_) {
        const std::size_t channels = info_.channels;
        for (std::size_t line = 0; line < strip_lines_; ++line) {
            std::uint16_t* row = &strip_[line * line_samples];
            for (std::size_t i = channels; i < line_samples; ++i) {
                row[i] = static_cast<std::uint16_t>(row[i] + row[i - channels]); // NOLINT(*-pointer-arithmetic)
            }
        }
    }
    strip_line_ = 0;
}

auto TiffReader::read_line(std::vector<std::uint16_t>& samples) -> bool
{
    if (lines_ >= info_.height) {
        return false;
    }
    if (strip_line_ >= strip_lines_) {
        load_strip(strip_index_++);
    }
    const std::size_t line_samples = std::size_t{info_.width} * info_.channels;
    const auto begin = strip_.begin() + static_cast<std::ptrdiff_t>(strip_line_ * line_samples);
    samples.assign(begin, begin + static_cast<std::ptrdiff_t>(line_samples));
    ++strip_line_;
    ++lines_;
    return true;
}

} // namespace scan135::image
