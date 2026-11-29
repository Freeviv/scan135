#ifndef SCAN135_IMAGE_LINE_ALIGNER_HPP
#define SCAN135_IMAGE_LINE_ALIGNER_HPP

#include "scan135/usb/transport.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

/// Realignment of the colour channels of a CCD scan.
///
/// The R, G and B sensor rows of the 135i are physically apart, so in the raw
/// stream the channels of one scene line arrive on different stream lines.
/// Measured on captures from 600 to 7200 dpi (NOTES.md): R lags B by
/// 2 * |LineSpace| * dpi / 7200 lines and G by half of that (LineSpace = -24
/// from the vendor INI), e.g. 4/2 lines at 600 dpi and 48/24 at 7200 dpi.
/// `dpi` is the vertical (motor) resolution.
namespace scan135::image {

using Sample = std::uint16_t;
/// One line of pixel-interleaved R,G,B samples (3 per pixel).
using Line = std::vector<Sample>;

inline constexpr std::size_t kChannels = 3;

/// Number of stream lines by which each channel lags behind the scene line.
struct ChannelDelays {
    std::size_t red{};
    std::size_t green{};
    std::size_t blue{};

    [[nodiscard]] std::size_t max() const noexcept;

    friend bool operator==(const ChannelDelays& a, const ChannelDelays& b) noexcept
    {
        return a.red == b.red && a.green == b.green && a.blue == b.blue;
    }
    friend bool operator!=(const ChannelDelays& a, const ChannelDelays& b) noexcept { return !(a == b); }
};

/// Channel delays for a scan resolution.
///
/// `line_space` is the INI value `LineSpace` in `hw_dpi` lines (135i: -24 at
/// 7200); `scan_dpi` is the vertical resolution. Negative: red lags most
/// (verified on hardware at 600, 1200, 1800, 2400, 3600 and 7200 dpi). Positive: blue lags
/// most (ASSUMPTION, not seen on hardware). Throws std::invalid_argument if a
/// resolution is zero or the delay is not a whole number of lines.
[[nodiscard]] ChannelDelays channel_delays(int line_space, unsigned hw_dpi, unsigned scan_dpi);

/// Converts raw little-endian 16-bit image bytes into samples.
/// Throws std::invalid_argument for an odd byte count.
[[nodiscard]] Line decode_le16(const usb::Bytes& bytes);

/// Streaming realignment: feed raw stream lines in order, receive aligned scene
/// lines. Output line y takes R from stream line y + delays.red, G from
/// y + delays.green and B from y + delays.blue, so the first output appears
/// after delays.max() + 1 input lines and the last delays.max() stream lines
/// only complete earlier scene lines. A scan therefore has to read
/// delays.max() extra lines to deliver the requested height.
///
/// For IR ("toggle") scans use ToggleAssembler, which splits the two
/// alternating exposures and aligns each with these delays.
class LineAligner {
public:
    /// Throws std::invalid_argument if pixels_per_line is zero.
    LineAligner(std::size_t pixels_per_line, ChannelDelays delays);

    /// Feeds one raw line (pixels_per_line * 3 samples, else
    /// std::invalid_argument). Returns the next aligned line once available.
    [[nodiscard]] std::optional<Line> push(Line raw);

    /// Drops all buffered lines (e.g. for a new scan).
    void reset() noexcept;

    [[nodiscard]] std::size_t pixels_per_line() const noexcept { return pixels_per_line_; }
    [[nodiscard]] const ChannelDelays& delays() const noexcept { return delays_; }

private:
    std::size_t pixels_per_line_;
    ChannelDelays delays_;
    std::deque<Line> window_;  // at most delays_.max() + 1 lines
};

}  // namespace scan135::image

#endif  // SCAN135_IMAGE_LINE_ALIGNER_HPP
