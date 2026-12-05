#ifndef SCAN135_IMAGE_FRAMES_HPP
#define SCAN135_IMAGE_FRAMES_HPP

#include "scan135/image/holder_code.hpp"
#include "scan135/image/line_aligner.hpp"

#include <cstddef>
#include <functional>
#include <memory>
#include <vector>

/**
 * @file
 * @brief Finding the frames in a whole-holder scan and cutting them out.
 *
 * The holder is dark, its windows let light through, so every window is
 * framed by straight edges across its whole width: a step up into the window
 * at the top, a step down at the bottom. Picture content rarely makes such an
 * edge along a whole line, even where a dense negative is as dark as the
 * holder itself.
 *
 * FrameFinder collects a small brightness map of the scan (200 dpi, the
 * brightest channel per pixel, log scale) and works on that:
 * 1. Holder type from the code holes in its head (read_holder_code()).
 * 2. Left and right window edges: the strongest rising and falling column
 *    edges 20..28 mm apart.
 * 3. Top and bottom edges per line, averaged across the window width.
 *    - Film strip holder: a rigid grid of 6 windows, 36.02 mm high on a
 *      37.92 mm pitch (FilmSetting.ini), placed where its 12 edges are
 *      strongest in total; each edge then refined within 0.6 mm. The strip in
 *      the holder has its own edges (clear film between the frames), which a
 *      free search would take for window edges.
 *    - Mounted slides and unknown holders: the strongest pairs of a top and a
 *      bottom edge 30..40 mm apart, without overlap (slide mounts sit in their
 *      slots with a millimetre of play). Each edge then moves outward to the
 *      outermost edge within 1.5 mm: a slide's black film border inside the
 *      mount opening makes a second, inner step, often the stronger one
 *      without IR.
 * 4. Left and right edges again per frame (within 1 mm of step 2, then
 *    outward the same way).
 * 5. A window whose green is nearly all as bright as the light above the
 *    holder is empty (no film in it). Film passes at most ~60 % of visible
 *    light even where it is clearest; IR it passes almost fully, so IR is
 *    left out here.
 *
 * Positions are accurate to a map cell (0.127 mm); FrameOptions::inset keeps
 * the holder's edge out of the crop.
 */

namespace scan135::image {

/** @brief A frame in scan pixels: columns [x, x + width), lines [y, y + height). */
struct Frame {
    std::size_t x{};      ///< first column
    std::size_t y{};      ///< first line
    std::size_t width{};  ///< columns
    std::size_t height{}; ///< lines
    bool empty{};         ///< the window holds no film

    /** @brief Memberwise equality. */
    friend auto operator==(const Frame& a, const Frame& b) noexcept -> bool
    {
        return a.x == b.x && a.y == b.y && a.width == b.width && a.height == b.height && a.empty == b.empty;
    }
    /** @brief Negation of operator==. */
    friend auto operator!=(const Frame& a, const Frame& b) noexcept -> bool { return !(a == b); }
};

/** @brief What FrameFinder found. */
struct FrameLayout {
    HolderType holder{HolderType::Unknown}; ///< from the code holes in the holder head
    std::vector<Frame> frames;              ///< top to bottom
};

/** @brief Parameters of the frame search. */
struct FrameOptions {
    double inset_mm{0.2}; ///< each frame shrunk by this much on every side
};

/**
 * @brief Collects a scan line by line and finds its frames at the end.
 *
 * Memory: the brightness map only (about 4 MB for a whole holder), at any
 * resolution. Not copyable; movable.
 */
class FrameFinder {
public:
    /**
     * @param width Pixels per line.
     * @param channels Samples per pixel (1 to 4; green is channel 1 when there are 3 or more).
     * @param dpi Scan resolution (horizontal and vertical).
     * @param options Parameters.
     * @throws std::invalid_argument for width 0, channels outside 1..4, dpi 0 or a negative inset.
     */
    FrameFinder(std::size_t width, std::size_t channels, unsigned dpi, const FrameOptions& options = {});
    FrameFinder(const FrameFinder&) = delete;
    auto operator=(const FrameFinder&) -> FrameFinder& = delete;
    /** @param other Left empty: it may only be destroyed or assigned to. */
    FrameFinder(FrameFinder&& other) noexcept;
    /**
     * @param other Left empty: it may only be destroyed or assigned to.
     * @return This finder.
     */
    auto operator=(FrameFinder&& other) noexcept -> FrameFinder&;
    ~FrameFinder();

    /**
     * @brief Feeds the next line.
     * @param line `width * channels` samples.
     * @throws std::invalid_argument for a wrong length.
     * @throws std::logic_error after finish().
     */
    void push(const Line& line);

    /**
     * @brief Feeds the next line from any buffer, without copying it into a vector first.
     * @param line Points to @p size samples.
     * @param size Must be `width * channels`.
     * @throws std::invalid_argument for a wrong length or a null @p line.
     * @throws std::logic_error after finish().
     */
    void push(const Sample* line, std::size_t size);

    /**
     * @brief Finds the frames in the lines pushed so far.
     * @return The holder type and the frames, top to bottom; no frames if none were found.
     * @throws std::logic_error if called twice.
     */
    [[nodiscard]] auto finish() -> FrameLayout;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

/**
 * @brief Cuts frames out of a scan, line by line.
 *
 * Frames must not overlap vertically (as FrameFinder returns them).
 */
class FrameSplitter {
public:
    /** @brief Receives one line of one frame: `frame.width * channels` samples. */
    using Output = std::function<void(std::size_t frame, const Line& line)>;

    /**
     * @param width Pixels per scan line.
     * @param channels Samples per pixel.
     * @param frames The frames to cut; the index passed to @p output is the position in this list.
     * @param output Receives the frame lines, in order.
     * @throws std::invalid_argument for width or channels 0, a frame outside the
     *         line width or of size 0, frames overlapping vertically, or an empty @p output.
     */
    FrameSplitter(std::size_t width, std::size_t channels, std::vector<Frame> frames, Output output);

    /**
     * @brief Feeds the next scan line.
     * @param line `width * channels` samples.
     * @throws std::invalid_argument for a wrong length.
     */
    void push(const Line& line);

    /**
     * @brief Feeds the next scan line from any buffer, without copying it into a vector first.
     * @param line Points to @p size samples.
     * @param size Must be `width * channels`.
     * @throws std::invalid_argument for a wrong length or a null @p line.
     */
    void push(const Sample* line, std::size_t size);

    /** @return Scan lines pushed so far. */
    [[nodiscard]] auto lines() const noexcept -> std::size_t { return line_; }

private:
    std::size_t width_;
    std::size_t channels_;
    std::vector<Frame> frames_; ///< sorted by y
    std::vector<std::size_t> order_; ///< caller's index of each sorted frame
    Output output_;
    std::size_t line_{};
    std::size_t next_{}; ///< first sorted frame not yet finished
};

} // namespace scan135::image

#endif // SCAN135_IMAGE_FRAMES_HPP
