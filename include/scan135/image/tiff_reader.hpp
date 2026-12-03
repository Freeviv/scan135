#ifndef SCAN135_IMAGE_TIFF_READER_HPP
#define SCAN135_IMAGE_TIFF_READER_HPP

#include "scan135/image/tiff_writer.hpp"

#include <cstdint>
#include <istream>
#include <vector>

/**
 * @file
 * @brief Streaming reader for the 16-bit TIFF files TiffWriter produces.
 *
 * Reads the first image of a little-endian classic TIFF or BigTIFF with 16-bit
 * chunky samples (1, 3 or 4 per pixel) in strips, uncompressed or deflate with
 * or without the horizontal predictor. That covers scan135's own files, which
 * is what post-processing (e.g. dust removal) reads; other layouts (tiles,
 * planar, big-endian, 8-bit, LZW) are refused. Every offset and size in the
 * file is checked against the file size before it is used.
 */

namespace scan135::image {

/** @brief What a TIFF file holds. */
struct TiffInfo {
    std::uint32_t width{};      ///< pixels per line
    std::uint32_t height{};     ///< lines
    std::uint16_t channels{};   ///< samples per pixel: 1, 3 or 4
    unsigned dpi{};             ///< horizontal resolution in dpi, 0 if the file has none
    bool big_tiff{false};       ///< BigTIFF layout
    TiffCompression compression{TiffCompression::None}; ///< strip compression
};

/** @brief Reads one TIFF image line by line. Does not own the stream. */
class TiffReader {
public:
    /**
     * @brief Reads and checks the header and the first IFD.
     * @param in Seekable input stream, positioned anywhere; must outlive the reader.
     * @throws FileFormatError if the file is not a TIFF this reader supports or is inconsistent.
     */
    explicit TiffReader(std::istream& in);

    /** @return The image properties. */
    [[nodiscard]] auto info() const noexcept -> const TiffInfo& { return info_; }

    /**
     * @brief Reads the next line.
     * @param samples Receives `width * channels` pixel-interleaved samples.
     * @return false (and @p samples unchanged) after the last line.
     * @throws FileFormatError if a strip is damaged (short, does not inflate to its size).
     */
    auto read_line(std::vector<std::uint16_t>& samples) -> bool;

    /** @return Lines read so far. */
    [[nodiscard]] auto lines_read() const noexcept -> std::uint32_t { return lines_; }

private:
    void load_strip(std::size_t strip);

    std::istream* in_; // never null
    TiffInfo info_;
    std::uint64_t file_size_{};
    std::uint32_t rows_per_strip_{};
    bool predictor_{false};
    std::vector<std::uint64_t> strip_offsets_;
    std::vector<std::uint64_t> strip_byte_counts_;
    std::vector<std::uint16_t> strip_; ///< samples of the loaded strip
    std::size_t strip_index_{};        ///< next strip to load
    std::size_t strip_line_{};         ///< next line within the loaded strip
    std::size_t strip_lines_{};        ///< lines in the loaded strip
    std::uint32_t lines_{};
};

} // namespace scan135::image

#endif // SCAN135_IMAGE_TIFF_READER_HPP
