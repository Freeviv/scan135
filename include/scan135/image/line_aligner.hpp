#ifndef SCAN135_IMAGE_LINE_ALIGNER_HPP
#define SCAN135_IMAGE_LINE_ALIGNER_HPP

#include "scan135/usb/transport.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

/**
 * @file
 * @brief Realignment of the colour channels of a CCD scan.
 *
 * The R, G and B sensor rows of the 135i are physically apart, so in the raw
 * stream the channels of one scene line arrive on different stream lines.
 * Measured on captures from 600 to 7200 dpi (NOTES.md): R lags B by
 * 2 * |LineSpace| * dpi / 7200 lines and G by half of that (LineSpace = -24
 * from the vendor INI), e.g. 4/2 lines at 600 dpi and 48/24 at 7200 dpi,
 * with dpi the vertical (motor) resolution.
 */

namespace scan135::image {

using Sample = std::uint16_t; ///< one 16-bit sample
/** @brief One line of pixel-interleaved samples (R,G,B, or R,G,B,IR). */
using Line = std::vector<Sample>;

inline constexpr std::size_t kChannels = 3; ///< samples per pixel of a raw line: R, G, B

/** @brief Number of stream lines by which each channel lags behind the scene line. */
struct ChannelDelays {
    std::size_t red{};   ///< lag of the red channel
    std::size_t green{}; ///< lag of the green channel
    std::size_t blue{};  ///< lag of the blue channel
    /**
     * @brief Extra lag of the odd pixels (x = 1, 3, ...) in all channels.
     *
     * At 7200 dpi the line interleaves two staggered CCD rows: the odd pixels
     * see a scene line 4 lines after the even ones (INI StaggeredLine = 4;
     * measured on the recording02 7200 dpi scan, NOTES.md). 0 at the other
     * resolutions.
     */
    std::size_t odd_pixels{};

    /** @return The largest total lag (a channel plus odd_pixels). */
    [[nodiscard]] auto max() const noexcept -> std::size_t;

    /** @brief Equal if all four lags are equal. */
    friend auto operator==(const ChannelDelays& a, const ChannelDelays& b) noexcept -> bool
    {
        return a.red == b.red && a.green == b.green && a.blue == b.blue && a.odd_pixels == b.odd_pixels;
    }
    /** @brief Negation of operator==. */
    friend auto operator!=(const ChannelDelays& a, const ChannelDelays& b) noexcept -> bool { return !(a == b); }
};

/**
 * @brief Channel delays for a scan resolution.
 *
 * Negative @p line_space: red lags most (the 135i; measured on captures from
 * 600 to 7200 dpi). Positive: blue lags most (an assumption, not seen on
 * hardware).
 * @param line_space The INI value LineSpace, in @p hw_dpi lines (135i: -24).
 * @param hw_dpi Resolution of @p line_space (135i: 7200).
 * @param scan_dpi The vertical scan resolution.
 * @return The delays.
 * @throws std::invalid_argument if a resolution is zero or a delay is not a whole number of lines.
 */
[[nodiscard]] auto channel_delays(int line_space, unsigned hw_dpi, unsigned scan_dpi) -> ChannelDelays;

/**
 * @brief Converts raw little-endian 16-bit image bytes into samples.
 * @param bytes The raw bytes.
 * @return The samples.
 * @throws std::invalid_argument for an odd byte count.
 */
[[nodiscard]] auto decode_le16(const usb::Bytes& bytes) -> Line;

/**
 * @brief Streaming realignment of the colour channels.
 *
 * Feed raw stream lines in order, receive aligned scene lines. Output line y
 * takes R from stream line y + delays.red, G from y + delays.green and B from
 * y + delays.blue (odd pixels each another delays.odd_pixels lines later), so
 * the first output appears after delays.max() + 1 input lines and the last
 * delays.max() stream lines only complete earlier scene lines. A scan
 * therefore has to read delays.max() extra lines to deliver the requested
 * height.
 *
 * For IR ("toggle") scans use ToggleAssembler, which splits the two
 * alternating exposures and aligns each with these delays.
 */
class LineAligner {
public:
    /**
     * @brief Creates an empty aligner.
     * @param pixels_per_line Pixels of every raw line.
     * @param delays The channel delays.
     * @throws std::invalid_argument if @p pixels_per_line is zero.
     */
    LineAligner(std::size_t pixels_per_line, ChannelDelays delays);

    /**
     * @brief Feeds one raw line.
     * @param raw `pixels_per_line * 3` samples.
     * @return The next aligned line once available, else std::nullopt.
     * @throws std::invalid_argument for a line of the wrong length.
     */
    [[nodiscard]] auto push(Line raw) -> std::optional<Line>;

    /** @brief Drops all buffered lines (e.g. for a new scan). */
    void reset() noexcept;

    /** @return Pixels per line. */
    [[nodiscard]] auto pixels_per_line() const noexcept -> std::size_t { return pixels_per_line_; }
    /** @return The channel delays. */
    [[nodiscard]] auto delays() const noexcept -> const ChannelDelays& { return delays_; }

private:
    std::size_t pixels_per_line_;
    ChannelDelays delays_;
    std::deque<Line> window_;  // at most delays_.max() + 1 lines
};

}  // namespace scan135::image

#endif  // SCAN135_IMAGE_LINE_ALIGNER_HPP
