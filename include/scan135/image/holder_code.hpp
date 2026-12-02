#ifndef SCAN135_IMAGE_HOLDER_CODE_HPP
#define SCAN135_IMAGE_HOLDER_CODE_HPP

#include "scan135/image/line_aligner.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

/// Optical film holder identification.
///
/// The scanner has no holder-type sensor; the head of every holder carries a
/// row of up to four code holes that show up bright in a transmitted-light
/// scan (FilmSetting.ini: [ILEX_Film_GetType]). Geometry measured on 600 dpi
/// captures, in mm, x from the left edge of the transferred line, y from the
/// top edge of the holder: holes 3.5 x 6.1 mm, y 3.0..9.1, centres at
/// x = 4.6 + 7.0 * i (NOTES.md). Observed codes: film strip holder 1111,
/// mounted-slide holder 1000.
namespace scan135::image {

inline constexpr std::size_t kHolderCodeHoles = 4;

enum class HolderType : std::uint8_t {
    Unknown,
    FilmStrip,     ///< 6-frame 35 mm strip holder (FilmSetting Type2..4)
    MountedSlide,  ///< 4 mounted slides (FilmSetting Type0)
};

struct HolderCode {
    bool holder_found{};                  ///< the holder's top edge was found
    std::size_t top_line{};               ///< line of the holder's top edge
    std::array<bool, kHolderCodeHoles> holes{};  ///< true = hole open (bright), index 0 = leftmost
};

/// Reads the code holes from the first lines of a scan.
///
/// `lines` are scan lines from the start of the scan (raw or aligned; only the
/// green channel is used), each `pixels * channels` samples with channels 3
/// (RGB) or 4 (RGBI), at horizontal and vertical resolution `dpi`. The first
/// line must be above the holder (bright, no holder in the light path), which
/// is the case for a scan from the home position. Throws std::invalid_argument
/// for malformed input.
[[nodiscard]] auto read_holder_code(const std::vector<Line>& lines, std::size_t pixels, std::size_t channels,
                                    unsigned dpi) -> HolderCode;

/// Maps a code to a holder type (Unknown if no holder or an unknown pattern).
[[nodiscard]] auto classify_holder(const HolderCode& code) noexcept -> HolderType;

}  // namespace scan135::image

#endif  // SCAN135_IMAGE_HOLDER_CODE_HPP
