#ifndef SCAN135_IMAGE_TOGGLE_ASSEMBLER_HPP
#define SCAN135_IMAGE_TOGGLE_ASSEMBLER_HPP

#include "scan135/image/line_aligner.hpp"

#include <cstddef>
#include <optional>

namespace scan135::image {

inline constexpr std::size_t kChannelsWithIr = 4; ///< samples per pixel with IR: R, G, B, IR

/**
 * @brief Turns the raw stream of an IR ("toggle") scan into aligned R,G,B,IR lines.
 *
 * In toggle mode the stream alternates between two exposures, verified on a
 * real slide scan (recording03, NOTES.md): stream lines 0, 2, 4, ... are the
 * IR exposure (all three CCD rows see the IR LED), lines 1, 3, 5, ... the
 * visible RGB exposure. Each exposure is aligned on its own with the same
 * channel delays (counted in that exposure's lines). The IR value is the
 * mean of the three aligned channels of the IR exposure (equal noise, so the
 * average has sqrt(3) less noise). The RGB exposure of a pair is taken about
 * half a line before the IR one; this sub-line offset is not corrected.
 */
class ToggleAssembler {
public:
    /**
     * @brief Creates an empty assembler.
     * @param pixels_per_line Pixels of every raw line.
     * @param delays Channel delays, in lines of one exposure.
     * @throws std::invalid_argument if @p pixels_per_line is zero.
     */
    ToggleAssembler(std::size_t pixels_per_line, ChannelDelays delays);

    /**
     * @brief Feeds the next raw stream line.
     * @param raw `pixels_per_line * 3` samples.
     * @return A line of `pixels_per_line * 4` samples (R, G, B, IR) once both
     *         exposures of a scene line are complete, else std::nullopt.
     */
    [[nodiscard]] auto push(Line raw) -> std::optional<Line>;

    /** @brief Drops all buffered lines; the next pushed line is treated as IR again. */
    void reset() noexcept;

    /** @return Pixels per line. */
    [[nodiscard]] auto pixels_per_line() const noexcept -> std::size_t { return pixels_per_line_; }

private:
    std::size_t pixels_per_line_;
    LineAligner ir_;
    LineAligner rgb_;
    std::optional<Line> pending_ir_;
    bool next_is_ir_{true};
};

}  // namespace scan135::image

#endif  // SCAN135_IMAGE_TOGGLE_ASSEMBLER_HPP
