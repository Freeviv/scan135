#ifndef SCAN135_IMAGE_DUST_HPP
#define SCAN135_IMAGE_DUST_HPP

#include "scan135/image/line_aligner.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>

/**
 * @file
 * @brief Infrared dust and scratch removal for RGBI scans.
 *
 * The dyes of colour film (negatives, slides, chromogenic black-and-white)
 * are almost transparent to infrared, dust and scratches are not: in the IR
 * channel they are the only dark features. Silver-based black-and-white film
 * (and Kodachrome) blocks IR with the image itself, so the method does not
 * apply there; DustStats::defect_fraction() then comes out high.
 *
 * Per pixel:
 * 1. Clean IR level: a morphological closing of the IR channel (sliding
 *    maximum, then sliding minimum, square window of DustOptions::radius).
 *    It fills dark features narrower than about twice the radius (dust,
 *    scratches of any length) and keeps large ones (the holder, frame edges).
 * 2. Defect: IR below DustOptions::threshold times the clean level, where the
 *    clean level shows film (at least DustOptions::min_film_level); the mask
 *    is grown by DustOptions::grow pixels to catch the soft edges.
 * 3. Correction of a defect pixel with transmission t = IR / clean level:
 *    t >= DustOptions::opaque: R, G, B divided by t (keeps the image under a
 *    thin speck); below: filled from the nearest clean pixels left, right,
 *    above and below (up to DustOptions::search pixels away), weighted by
 *    1 / distance. A pixel with no clean neighbour in reach stays as it is.
 *
 * The filter streams: it holds a window of lines and emits each line
 * DustRemover::delay() lines after it came in, so whole 7200 dpi holders need
 * only a few hundred lines of memory.
 */

namespace scan135::image {

/** @brief Parameters of the dust removal. */
struct DustOptions {
    std::size_t radius{7};          ///< closing radius in pixels: defects up to ~2 * radius wide are found
    double threshold{0.85};         ///< IR below this fraction of the clean level is a defect
    double opaque{0.5};             ///< below this transmission a pixel is filled instead of divided
    std::size_t grow{1};            ///< mask growth in pixels
    std::size_t search{14};         ///< how far to look for clean pixels when filling
    Sample min_film_level{2000};    ///< clean IR below this is no film (holder, mask): left alone
};

/**
 * @brief Defaults for a scan resolution: radius ~0.3 mm, search twice the
 * radius, growth 1 pixel per 1200 dpi (at least 1).
 * @param dpi The scan resolution.
 * @return The options.
 * @throws std::invalid_argument for 0 dpi.
 */
[[nodiscard]] auto dust_options_for(unsigned dpi) -> DustOptions;

/** @brief What the filter did, for reporting and for the silver-film check. */
struct DustStats {
    std::uint64_t pixels{};     ///< all pixels
    std::uint64_t film{};       ///< pixels whose clean IR level shows film
    std::uint64_t defects{};    ///< pixels in the (grown) defect mask
    std::uint64_t attenuated{}; ///< defect pixels corrected by division
    std::uint64_t filled{};     ///< defect pixels filled from neighbours
    std::uint64_t unresolved{}; ///< defect pixels left as they were (no clean neighbour in reach)

    /** @return defects / film, 0 without film. Colour film: well under 1 %. */
    [[nodiscard]] auto defect_fraction() const noexcept -> double;
};

/**
 * @brief Streaming dust removal: R,G,B,IR lines in, cleaned R,G,B lines out.
 *
 * Not copyable; movable.
 */
class DustRemover {
public:
    /** @brief Receives each cleaned line: `width * 3` samples, R,G,B. */
    using Output = std::function<void(const Line&)>;

    /**
     * @param width Pixels per line.
     * @param options Parameters (see dust_options_for()).
     * @param output Receives the cleaned lines, in order.
     * @throws std::invalid_argument for width 0, radius 0, a threshold outside
     *         (0, 1], opaque outside [0, threshold], or an empty @p output.
     */
    DustRemover(std::size_t width, const DustOptions& options, Output output);
    DustRemover(const DustRemover&) = delete;
    auto operator=(const DustRemover&) -> DustRemover& = delete;
    DustRemover(DustRemover&& other) noexcept;
    auto operator=(DustRemover&& other) noexcept -> DustRemover&;
    ~DustRemover();

    /**
     * @brief Feeds the next line.
     * @param rgbi `width * 4` samples, R,G,B,IR.
     * @throws std::invalid_argument for a wrong length.
     * @throws std::logic_error after finish().
     */
    void push(const Line& rgbi);

    /**
     * @brief Emits the remaining lines. Every pushed line has been emitted afterwards.
     * @throws std::logic_error if called twice.
     */
    void finish();

    /** @return Lines a pushed line waits before it is emitted (until finish()). */
    [[nodiscard]] auto delay() const noexcept -> std::size_t;

    /** @return Counts over the lines emitted so far. */
    [[nodiscard]] auto stats() const noexcept -> const DustStats&;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace scan135::image

#endif // SCAN135_IMAGE_DUST_HPP
