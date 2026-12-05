#include "scan135/image/frames.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <utility>

namespace scan135::image {

namespace {

constexpr double kMmPerInch = 25.4;
constexpr unsigned kMapDpi = 200;          // brightness map resolution (0.127 mm cells)
constexpr std::size_t kGreen = 1;          // green channel index with 3 or more channels
constexpr double kMinFrameWidthMm = 20.0;  // window widths: strip 24.6 mm, slide mounts ~23.5 mm
constexpr double kMaxFrameWidthMm = 28.0;
constexpr double kMinFrameHeightMm = 30.0; // window heights: strip 36.0 mm, slide mounts ~35 mm, empty slot ~38 mm
constexpr double kMaxFrameHeightMm = 40.0;
constexpr double kHeadMm = 16.0;           // holder head below its top edge: code holes, no windows
constexpr double kStripHeightMm = 36.02;   // FilmSetting.ini Type2..4 FilmHei
constexpr double kStripPitchMm = 37.92;    // FilmHei + GapSize
constexpr std::size_t kStripWindows = 6;
constexpr double kStripFirstMm = 21.6;     // first window top below the holder's top edge (measured)
constexpr double kStripSearchMm = 3.0;     // play around that
constexpr double kEdgeRefineMm = 0.6;      // per-edge refinement around the rigid grid
constexpr double kSideRefineMm = 1.0;      // per-frame refinement of the side edges
constexpr double kOuterEdgeMm = 1.5;       // look this far outward for the outermost edge
constexpr double kBandMarginMm = 1.0;      // stay this far inside the side edges for line edges
constexpr double kEmptyMarginMm = 1.0;     // and inside all edges for the empty check
constexpr double kMinEdge = 0.25;          // log brightness step (holder ~930 -> film >= ~1200)
constexpr double kMinSideEdge = 0.1;       // averaged over all lines, holder lines included
constexpr double kMinStep = 0.15;          // single-cell step for the outermost edge (blur spreads a step over ~2 cells)
constexpr double kEmptyLevel = 0.8;        // green within 80 % of the light above the holder
constexpr double kEmptyQuantile = 0.1;     // ... for 90 % of the window
constexpr std::size_t kMaxSlides = 4;

/** @brief Map cell size in scan pixels: the largest divisor of dpi giving at least kMapDpi. */
auto cell_size(unsigned dpi) -> std::size_t
{
    std::size_t cell = std::max(1U, dpi / kMapDpi);
    while (dpi % cell != 0) {
        --cell;
    }
    return cell;
}

auto quantile(std::vector<float> values, double q) -> double
{
    if (values.empty()) {
        return 0.0;
    }
    const auto k = static_cast<std::size_t>(q * static_cast<double>(values.size() - 1));
    std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(k), values.end());
    return values[k];
}

/** @brief Frame edges in map cells: columns [left, right), rows [top, bottom). */
struct Box {
    std::size_t left{};
    std::size_t right{};
    std::size_t top{};
    std::size_t bottom{};
};

/**
 * @brief Moves an edge outward to the farthest real edge within @p reach.
 *
 * A slide shows a two-step edge: holder to the film's black border inside
 * the mount opening, then border to picture. Without IR the second step is
 * often the stronger one. Whatever lies between a chosen edge and the holder
 * can only be mount or film border, so the outermost step is the window edge.
 * @param edge Single-cell step at a position (rising positive): the wider
 *        edge kernel merges the two steps of a slide, 2..3 cells apart.
 * @param at The chosen edge.
 * @param sign 1 for a rising edge (top, left), -1 for a falling one.
 * @param step -1 to look towards smaller positions (top, left), 1 for larger.
 * @param reach How far to look.
 * @param size Number of positions.
 */
template <typename Edge>
auto outermost(const Edge& edge, std::size_t at, double sign, int step, std::size_t reach, std::size_t size)
    -> std::size_t
{
    const auto value = [&](std::size_t i) { return sign * edge(i); };
    const auto is_peak = [&](std::size_t i) {
        return value(i) >= kMinStep && (i == 0 || value(i - 1) <= value(i)) &&
               (i + 1 == size || value(i + 1) <= value(i));
    };
    std::size_t pick = at;
    for (std::size_t k = 1; k <= reach; ++k) {
        if (step < 0 ? k > at : at + k >= size) {
            break;
        }
        const std::size_t i = step < 0 ? at - k : at + k;
        if (is_peak(i)) {
            pick = i;
        }
    }
    return pick;
}

/** @brief The brightness map and the analysis on it. */
class Map {
public:
    Map(std::size_t cols, std::size_t rows, std::vector<float> bright, unsigned dpi)
        : cols_(cols), rows_(rows), bright_(std::move(bright)), dpi_(dpi)
    {
    }

    [[nodiscard]] auto cells(double mm) const -> std::size_t
    {
        return static_cast<std::size_t>(std::lround(mm * dpi_ / kMmPerInch));
    }

    [[nodiscard]] auto at(std::size_t x, std::size_t y) const -> double { return bright_[(y * cols_) + x]; }

    /** @brief Mean step between columns x-1 and x over rows [y0, y1). */
    [[nodiscard]] auto column_edge(std::size_t x, std::size_t y0, std::size_t y1) const -> double
    {
        if (x < 2 || x + 1 >= cols_ || y1 <= y0) {
            return 0.0;
        }
        double sum = 0.0;
        for (std::size_t y = y0; y < y1; ++y) {
            sum += at(x, y) + at(x + 1, y) - at(x - 1, y) - at(x - 2, y);
        }
        return sum / (2.0 * static_cast<double>(y1 - y0));
    }

    /** @brief Single-cell step between columns x-1 and x over rows [y0, y1). */
    [[nodiscard]] auto column_step(std::size_t x, std::size_t y0, std::size_t y1) const -> double
    {
        if (x < 1 || x >= cols_ || y1 <= y0) {
            return 0.0;
        }
        double sum = 0.0;
        for (std::size_t y = y0; y < y1; ++y) {
            sum += at(x, y) - at(x - 1, y);
        }
        return sum / static_cast<double>(y1 - y0);
    }

    /** @brief Single-cell step between rows y-1 and y for every y, averaged over columns [x0, x1). */
    [[nodiscard]] auto row_steps(std::size_t x0, std::size_t x1) const -> std::vector<double>
    {
        std::vector<double> d(rows_);
        if (x1 <= x0) {
            return d;
        }
        for (std::size_t y = 1; y < rows_; ++y) {
            double sum = 0.0;
            for (std::size_t x = x0; x < x1; ++x) {
                sum += at(x, y) - at(x, y - 1);
            }
            d[y] = sum / static_cast<double>(x1 - x0);
        }
        return d;
    }

    /** @brief Step between rows y-1 and y for every y, averaged over columns [x0, x1). */
    [[nodiscard]] auto row_edges(std::size_t x0, std::size_t x1) const -> std::vector<double>
    {
        std::vector<double> d(rows_);
        if (x1 <= x0) {
            return d;
        }
        for (std::size_t y = 2; y + 1 < rows_; ++y) {
            double sum = 0.0;
            for (std::size_t x = x0; x < x1; ++x) {
                sum += at(x, y) + at(x, y + 1) - at(x, y - 1) - at(x, y - 2);
            }
            d[y] = sum / (2.0 * static_cast<double>(x1 - x0));
        }
        return d;
    }

    /** @brief Strongest rising then falling column edge kMin..kMaxFrameWidthMm apart, over rows [y0, y1). */
    [[nodiscard]] auto sides(std::size_t y0, std::size_t y1) const -> std::pair<std::size_t, std::size_t>
    {
        std::vector<double> dc(cols_);
        for (std::size_t x = 0; x < cols_; ++x) {
            dc[x] = column_edge(x, y0, y1);
        }
        const std::size_t min_width = cells(kMinFrameWidthMm);
        const std::size_t max_width = cells(kMaxFrameWidthMm);
        double best = kMinSideEdge;
        std::pair<std::size_t, std::size_t> found{0, 0};
        for (std::size_t l = 0; l < cols_; ++l) {
            if (dc[l] <= 0.0) {
                continue;
            }
            for (std::size_t r = l + min_width; r <= std::min(cols_ - 1, l + max_width); ++r) {
                if (dc[l] - dc[r] > best) {
                    best = dc[l] - dc[r];
                    found = {l, r};
                }
            }
        }
        return found;
    }

    /** @brief Refines a frame's side edges within kSideRefineMm, over its own rows. */
    void refine_sides(Box& box) const
    {
        const std::size_t reach = cells(kSideRefineMm);
        const std::size_t margin = std::min<std::size_t>(2, (box.bottom - box.top) / 4);
        const std::size_t y0 = box.top + margin;
        const std::size_t y1 = box.bottom - margin;
        const auto best = [&](std::size_t centre, double sign) {
            std::size_t pick = centre;
            double value = sign * column_edge(centre, y0, y1);
            for (std::size_t x = centre > reach ? centre - reach : 0; x <= std::min(cols_ - 1, centre + reach); ++x) {
                const double v = sign * column_edge(x, y0, y1);
                if (v > value) {
                    value = v;
                    pick = x;
                }
            }
            return pick;
        };
        const auto edge = [&](std::size_t x) { return column_step(x, y0, y1); };
        const std::size_t outer = cells(kOuterEdgeMm);
        const std::size_t left = outermost(edge, best(box.left, 1.0), 1.0, -1, outer, cols_);
        const std::size_t right = outermost(edge, best(box.right, -1.0), -1.0, 1, outer, cols_);
        if (right > left) {
            box.left = left;
            box.right = right;
        }
    }

    [[nodiscard]] auto cols() const noexcept -> std::size_t { return cols_; }
    [[nodiscard]] auto rows() const noexcept -> std::size_t { return rows_; }

private:
    std::size_t cols_;
    std::size_t rows_;
    std::vector<float> bright_; ///< log of the mean brightest channel per cell
    double dpi_;
};

/** @brief Index of the largest (sign 1) or smallest (sign -1) d within reach of centre. */
auto extreme_near(const std::vector<double>& d, std::size_t centre, std::size_t reach, double sign) -> std::size_t
{
    std::size_t pick = centre;
    for (std::size_t y = centre > reach ? centre - reach : 0; y <= std::min(d.size() - 1, centre + reach); ++y) {
        if (sign * d[y] > sign * d[pick]) {
            pick = y;
        }
    }
    return pick;
}

/** @brief Film strip holder: the rigid window grid placed on the strongest edges. */
auto strip_windows(const Map& map, const std::vector<double>& d, const HolderCode& code) -> std::vector<Box>
{
    const double cells_per_mm = static_cast<double>(map.cells(100.0)) / 100.0;
    const double pitch = kStripPitchMm * cells_per_mm;
    const double height = kStripHeightMm * cells_per_mm;
    const std::size_t rows = map.rows();
    const auto edge = [&](double y) -> std::pair<std::size_t, bool> {
        const long row = std::lround(y);
        return {static_cast<std::size_t>(std::max(0L, row)), row >= 0 && static_cast<std::size_t>(row) + 1 < rows};
    };
    std::size_t from = 0;
    std::size_t to = rows;
    if (code.holder_found) {
        const std::size_t expected = code.top_line + map.cells(kStripFirstMm);
        const std::size_t play = map.cells(kStripSearchMm);
        from = expected > play ? expected - play : 0;
        to = std::min(rows, expected + play + 1);
    }
    double best = 0.0;
    std::size_t offset = rows;
    for (std::size_t o = from; o < to; ++o) {
        double score = 0.0;
        for (std::size_t i = 0; i < kStripWindows; ++i) {
            const double top = static_cast<double>(o) + (static_cast<double>(i) * pitch);
            const auto [t, t_inside] = edge(top);
            const auto [b, b_inside] = edge(top + height);
            if (t_inside && b_inside) {
                score += d[t] - d[b];
            }
        }
        if (score > best) {
            best = score;
            offset = o;
        }
    }
    std::vector<Box> boxes;
    if (offset == rows) {
        return boxes;
    }
    const std::size_t reach = map.cells(kEdgeRefineMm);
    for (std::size_t i = 0; i < kStripWindows; ++i) {
        const double top = static_cast<double>(offset) + (static_cast<double>(i) * pitch);
        const auto [t, t_inside] = edge(top);
        const auto [b, b_inside] = edge(top + height);
        if (!t_inside || !b_inside) {
            continue;
        }
        Box box;
        box.top = extreme_near(d, t, reach, 1.0);
        box.bottom = extreme_near(d, b, reach, -1.0);
        if (box.bottom > box.top) {
            boxes.push_back(box);
        }
    }
    return boxes;
}

/** @brief Slides and unknown holders: the strongest non-overlapping top/bottom edge pairs. */
auto paired_windows(const Map& map, const std::vector<double>& d, const std::vector<double>& steps,
                    std::size_t max_frames) -> std::vector<Box>
{
    const auto is_peak = [&d](std::size_t y, double sign) {
        if (sign * d[y] < kMinEdge) {
            return false;
        }
        for (std::size_t k = y > 2 ? y - 2 : 0; k <= std::min(d.size() - 1, y + 2); ++k) {
            if (sign * d[k] > sign * d[y]) {
                return false;
            }
        }
        return true;
    };
    std::vector<std::size_t> tops;
    std::vector<std::size_t> bottoms;
    for (std::size_t y = 0; y < d.size(); ++y) {
        if (is_peak(y, 1.0)) {
            tops.push_back(y);
        }
        if (is_peak(y, -1.0)) {
            bottoms.push_back(y);
        }
    }
    struct Pair {
        double score;
        std::size_t top;
        std::size_t bottom;
    };
    std::vector<Pair> pairs;
    const std::size_t min_height = map.cells(kMinFrameHeightMm);
    const std::size_t max_height = map.cells(kMaxFrameHeightMm);
    for (const std::size_t t : tops) {
        for (const std::size_t b : bottoms) {
            if (b >= t + min_height && b <= t + max_height) {
                pairs.push_back({d[t] - d[b], t, b});
            }
        }
    }
    std::stable_sort(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) { return a.score > b.score; });
    std::vector<Box> boxes;
    for (const Pair& p : pairs) {
        if (boxes.size() == max_frames) {
            break;
        }
        const bool overlaps = std::any_of(boxes.begin(), boxes.end(), [&p](const Box& b) {
            return p.top < b.bottom && b.top < p.bottom;
        });
        if (!overlaps) {
            const auto edge = [&steps](std::size_t y) { return steps[y]; };
            const std::size_t outer = map.cells(kOuterEdgeMm);
            Box box;
            box.top = outermost(edge, p.top, 1.0, -1, outer, steps.size());
            box.bottom = outermost(edge, p.bottom, -1.0, 1, outer, steps.size());
            boxes.push_back(box);
        }
    }
    std::sort(boxes.begin(), boxes.end(), [](const Box& a, const Box& b) { return a.top < b.top; });
    return boxes;
}

} // namespace

class FrameFinder::Impl {
public:
    Impl(std::size_t width, std::size_t channels, unsigned dpi, const FrameOptions& options)
        : width_(width), channels_(channels), dpi_(dpi), options_(options), cell_(cell_size(dpi)),
          cols_((width + cell_ - 1) / cell_), bright_sum_(cols_), green_sum_(cols_)
    {
    }

    void push(const Sample* line, std::size_t size)
    {
        if (finished_) {
            throw std::logic_error("FrameFinder: push() after finish()");
        }
        if (size != width_ * channels_) {
            throw std::invalid_argument("FrameFinder: line length does not match width * channels");
        }
        if (line == nullptr) {
            throw std::invalid_argument("FrameFinder: no line data");
        }
        const std::size_t green = channels_ >= 3 ? kGreen : 0;
        for (std::size_t x = 0; x < width_; ++x) {
            const Sample* pixel = &line[x * channels_]; // NOLINT(cppcoreguidelines-pro-bounds-pointer-arithmetic)
            Sample brightest = 0;
            for (std::size_t c = 0; c < channels_; ++c) {
                brightest = std::max(brightest, pixel[c]); // NOLINT(cppcoreguidelines-pro-bounds-pointer-arithmetic)
            }
            bright_sum_[x / cell_] += brightest;
            green_sum_[x / cell_] += pixel[green]; // NOLINT(cppcoreguidelines-pro-bounds-pointer-arithmetic)
        }
        if (++row_lines_ == cell_) {
            end_row();
        }
        ++lines_;
    }

    auto finish() -> FrameLayout
    {
        if (finished_) {
            throw std::logic_error("FrameFinder: finish() called twice");
        }
        finished_ = true;
        if (row_lines_ != 0) {
            end_row();
        }
        return analyse();
    }

private:
    void end_row()
    {
        for (std::size_t c = 0; c < cols_; ++c) {
            const std::size_t pixels = std::min(cell_, width_ - (c * cell_));
            const auto count = static_cast<double>(pixels * row_lines_);
            bright_.push_back(static_cast<float>(std::log(std::max(1.0, bright_sum_[c] / count))));
            green_.push_back(static_cast<Sample>(std::lround(green_sum_[c] / count)));
        }
        std::fill(bright_sum_.begin(), bright_sum_.end(), 0.0);
        std::fill(green_sum_.begin(), green_sum_.end(), 0.0);
        row_lines_ = 0;
    }

    /**
     * @brief True if 90 % of the frame (inside a margin) is within 80 % of the
     * light above the holder, in green: IR passes film dyes almost unhindered,
     * so the brightest channel of a slide scanned with IR looks like no film.
     */
    [[nodiscard]] auto is_empty(const Map& map, const Box& box, double bare_light) const -> bool
    {
        const std::size_t m = map.cells(kEmptyMarginMm);
        std::vector<float> values;
        for (std::size_t y = box.top + m; y + m < box.bottom; ++y) {
            for (std::size_t x = box.left + m; x + m < box.right; ++x) {
                values.push_back(static_cast<float>(green_[(y * cols_) + x]));
            }
        }
        return !values.empty() && quantile(std::move(values), kEmptyQuantile) >= kEmptyLevel * bare_light;
    }

    [[nodiscard]] auto read_code(std::size_t rows) const -> HolderCode
    {
        std::vector<Line> lines(rows, Line(cols_ * 3));
        for (std::size_t y = 0; y < rows; ++y) {
            for (std::size_t x = 0; x < cols_; ++x) {
                std::fill_n(lines[y].begin() + static_cast<std::ptrdiff_t>(x * 3), 3, green_[(y * cols_) + x]);
            }
        }
        return read_holder_code(lines, cols_, 3, dpi_ / static_cast<unsigned>(cell_));
    }

    auto analyse() -> FrameLayout
    {
        FrameLayout layout;
        const std::size_t rows = cols_ == 0 ? 0 : bright_.size() / cols_;
        if (rows < 4 || cols_ < 4) {
            return layout;
        }
        const Map map(cols_, rows, std::move(bright_), dpi_ / static_cast<unsigned>(cell_));
        const HolderCode code = read_code(rows);
        layout.holder = classify_holder(code);

        std::size_t first_row = 0;
        double bare_light = std::numeric_limits<double>::infinity();
        if (code.holder_found) {
            first_row = std::min(rows, code.top_line + map.cells(kHeadMm));
            std::vector<float> above(green_.begin(), green_.begin() + static_cast<std::ptrdiff_t>(code.top_line * cols_));
            bare_light = quantile(std::move(above), 0.5);
        }
        const auto [left, right] = map.sides(first_row, rows);
        if (right == 0) {
            return layout;
        }
        const std::size_t margin = map.cells(kBandMarginMm);
        const std::size_t band_right = right > margin ? right - margin : 0;
        const std::vector<double> d = map.row_edges(left + margin, band_right);
        const std::vector<double> steps = map.row_steps(left + margin, band_right);
        std::vector<Box> boxes;
        switch (layout.holder) {
        case HolderType::FilmStrip:
            boxes = strip_windows(map, d, code);
            break;
        case HolderType::MountedSlide:
            boxes = paired_windows(map, d, steps, kMaxSlides);
            break;
        case HolderType::Unknown:
            boxes = paired_windows(map, d, steps, std::numeric_limits<std::size_t>::max());
            break;
        }

        const auto inset = static_cast<std::size_t>(std::lround(options_.inset_mm * dpi_ / kMmPerInch));
        for (Box& box : boxes) {
            if (box.top < first_row) {
                continue; // an edge pair in the holder head
            }
            box.left = left;
            box.right = right;
            map.refine_sides(box);
            Frame frame;
            const std::size_t x0 = (box.left * cell_) + inset;
            const std::size_t x1 = std::min(width_, box.right * cell_);
            const std::size_t y0 = (box.top * cell_) + inset;
            const std::size_t y1 = std::min(lines_, box.bottom * cell_);
            if (x1 <= x0 + inset || y1 <= y0 + inset) {
                continue;
            }
            frame.x = x0;
            frame.y = y0;
            frame.width = x1 - inset - x0;
            frame.height = y1 - inset - y0;
            frame.empty = is_empty(map, box, bare_light);
            layout.frames.push_back(frame);
        }
        return layout;
    }

    std::size_t width_;
    std::size_t channels_;
    unsigned dpi_;
    FrameOptions options_;
    std::size_t cell_;
    std::size_t cols_;
    std::vector<double> bright_sum_; ///< current map row, per cell
    std::vector<double> green_sum_;
    std::size_t row_lines_{};        ///< lines in the current map row
    std::size_t lines_{};
    std::vector<float> bright_;      ///< finished map rows: log brightest channel
    std::vector<Sample> green_;      ///< finished map rows: green, for the holder code
    bool finished_{false};
};

FrameFinder::FrameFinder(std::size_t width, std::size_t channels, unsigned dpi, const FrameOptions& options)
{
    if (width == 0 || channels == 0 || channels > 4 || dpi == 0) {
        throw std::invalid_argument("FrameFinder: invalid width, channels or dpi");
    }
    if (!(options.inset_mm >= 0.0)) {
        throw std::invalid_argument("FrameFinder: negative inset");
    }
    impl_ = std::make_unique<Impl>(width, channels, dpi, options);
}

FrameFinder::FrameFinder(FrameFinder&& other) noexcept = default;
auto FrameFinder::operator=(FrameFinder&& other) noexcept -> FrameFinder& = default;
FrameFinder::~FrameFinder() = default;

void FrameFinder::push(const Line& line)
{
    impl_->push(line.data(), line.size());
}

void FrameFinder::push(const Sample* line, std::size_t size)
{
    impl_->push(line, size);
}

auto FrameFinder::finish() -> FrameLayout
{
    return impl_->finish();
}

FrameSplitter::FrameSplitter(std::size_t width, std::size_t channels, std::vector<Frame> frames, Output output)
    : width_(width), channels_(channels), output_(std::move(output))
{
    if (width == 0 || channels == 0 || !output_) {
        throw std::invalid_argument("FrameSplitter: invalid width, channels or output");
    }
    order_.resize(frames.size());
    std::iota(order_.begin(), order_.end(), std::size_t{0});
    std::sort(order_.begin(), order_.end(), [&frames](std::size_t a, std::size_t b) { return frames[a].y < frames[b].y; });
    for (const std::size_t i : order_) {
        const Frame& f = frames[i];
        if (f.width == 0 || f.height == 0 || f.x + f.width > width) {
            throw std::invalid_argument("FrameSplitter: frame empty or outside the line");
        }
        if (!frames_.empty() && frames_.back().y + frames_.back().height > f.y) {
            throw std::invalid_argument("FrameSplitter: frames overlap vertically");
        }
        frames_.push_back(f);
    }
}

void FrameSplitter::push(const Line& line)
{
    push(line.data(), line.size());
}

void FrameSplitter::push(const Sample* line, std::size_t size)
{
    if (size != width_ * channels_) {
        throw std::invalid_argument("FrameSplitter: line length does not match width * channels");
    }
    if (line == nullptr) {
        throw std::invalid_argument("FrameSplitter: no line data");
    }
    const std::size_t y = line_++;
    while (next_ < frames_.size() && y >= frames_[next_].y + frames_[next_].height) {
        ++next_;
    }
    if (next_ == frames_.size() || y < frames_[next_].y) {
        return;
    }
    const Frame& f = frames_[next_];
    const Sample* begin = line + (f.x * channels_);                             // NOLINT(cppcoreguidelines-pro-bounds-pointer-arithmetic)
    output_(order_[next_], Line(begin, begin + (f.width * channels_))); // NOLINT(cppcoreguidelines-pro-bounds-pointer-arithmetic)
}

} // namespace scan135::image
