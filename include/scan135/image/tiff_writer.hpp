#ifndef SCAN135_IMAGE_TIFF_WRITER_HPP
#define SCAN135_IMAGE_TIFF_WRITER_HPP

#include <cstddef>
#include <cstdint>
#include <ostream>
#include <string>
#include <vector>

/// Streaming writer for 16-bit TIFF images (little-endian, chunky samples).
///
/// Lines are written as they arrive; the strips go to the stream directly and
/// the IFD is appended by finish(), which then patches the header's IFD offset.
/// So the stream must be seekable (a file or a string stream).
///
/// Channels: 1 = grey (BlackIsZero), 3 = RGB, 4 = RGB plus an IR sample
/// (ExtraSamples = unspecified, the RGBI layout other film scanner software
/// writes). Deflate compression uses the horizontal predictor (Predictor 2).
/// BigTIFF is chosen automatically when the file could exceed 4 GiB (e.g. a
/// whole holder at 7200 dpi), or forced with TiffFormat::big_tiff.
namespace scan135::image {

enum class TiffCompression : std::uint8_t {
    None,
    Deflate, ///< zlib, TIFF compression 8 (Adobe Deflate)
};

struct TiffFormat {
    std::uint32_t width{};
    std::uint32_t height{};
    std::uint16_t channels{3}; ///< 1, 3 or 4
    unsigned dpi{};            ///< resolution tags; 0 leaves them out
    TiffCompression compression{TiffCompression::Deflate};
    int deflate_level{1}; ///< zlib level 1 (fastest; level 6 is under 1 % smaller on scans) .. 9
    bool big_tiff{false}; ///< force BigTIFF even when a classic TIFF fits
    std::string software{"scan135"};
};

class TiffWriter {
public:
    /// Writes the file header. Throws std::invalid_argument for an empty image,
    /// an unsupported channel count or deflate level, std::runtime_error if the
    /// stream fails.
    TiffWriter(std::ostream& out, TiffFormat format);

    /// One line of width × channels samples, pixel-interleaved.
    /// Throws std::invalid_argument for a wrong length, std::logic_error after
    /// `height` lines or finish(), std::runtime_error on a write error.
    void write_line(const std::vector<std::uint16_t>& samples);

    /// Writes the last strip and the IFD. Throws std::logic_error unless
    /// exactly `height` lines were written. Without it the file has no IFD and
    /// no reader will open it.
    void finish();

    [[nodiscard]] auto big_tiff() const noexcept -> bool { return big_; }
    [[nodiscard]] auto rows_per_strip() const noexcept -> std::uint32_t { return rows_per_strip_; }
    [[nodiscard]] auto lines_written() const noexcept -> std::uint32_t { return lines_; }

private:
    void flush_strip();
    void write_bytes(const std::vector<std::uint8_t>& bytes);
    [[nodiscard]] auto position() const -> std::uint64_t;

    std::ostream* out_; // never null
    TiffFormat format_;
    bool big_{false};
    std::uint32_t rows_per_strip_{};
    std::uint32_t lines_{};
    bool finished_{false};
    std::streamoff start_{};
    std::vector<std::uint8_t> strip_; ///< little-endian samples of the open strip
    std::vector<std::uint16_t> predicted_;
    std::vector<std::uint64_t> strip_offsets_;
    std::vector<std::uint64_t> strip_byte_counts_;
};

/// Rows per strip for a line of `line_bytes`: as many as fit into 512 KiB, at least 1.
[[nodiscard]] auto tiff_rows_per_strip(std::size_t line_bytes) noexcept -> std::uint32_t;

/// True if a file with these properties could pass 4 GiB as classic TIFF
/// (uncompressed size plus the worst deflate growth and the IFD).
[[nodiscard]] auto tiff_needs_big_tiff(const TiffFormat& format) noexcept -> bool;

} // namespace scan135::image

#endif // SCAN135_IMAGE_TIFF_WRITER_HPP
