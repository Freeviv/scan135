#include "scan135/image/dust.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace scan135::image {

namespace {

constexpr std::size_t kInChannels = 4; // R, G, B, IR
constexpr std::size_t kIr = 3;
constexpr double kMaxSample = std::numeric_limits<Sample>::max();
constexpr double kMillimetresPerInch = 25.4;
constexpr double kRadiusMillimetres = 0.3;
constexpr unsigned kGrowDpi = 1200;

using Mask = std::vector<std::uint8_t>;

/** @brief Sliding maximum (or minimum) over [x - radius, x + radius] along a line, cut at the ends. */
template <typename T>
auto horizontal_extreme(const std::vector<T>& in, std::size_t radius, bool maximum) -> std::vector<T>
{
    const std::size_t n = in.size();
    std::vector<T> out(n);
    std::deque<std::size_t> window; // indices, values monotonic from the front
    const auto better = [maximum](T a, T b) { return maximum ? a >= b : a <= b; };
    std::size_t next = 0; // next index to enter the window
    for (std::size_t x = 0; x < n; ++x) {
        const std::size_t last = std::min(n - 1, x + radius);
        for (; next <= last; ++next) {
            while (!window.empty() && better(in[next], in[window.back()])) {
                window.pop_back();
            }
            window.push_back(next);
        }
        while (window.front() + radius < x) {
            window.pop_front();
        }
        out[x] = in[window.front()];
    }
    return out;
}

/**
 * @brief Sliding maximum (or minimum) over the lines [y - radius, y + radius],
 * per column, cut at the first and last line. Lines go in one by one; the
 * result for line y comes out when line y + radius goes in (or at flush()).
 * Monotonic queue per column: O(1) per sample.
 */
template <typename T>
class VerticalExtreme {
public:
    VerticalExtreme(std::size_t width, std::size_t radius, bool maximum)
        : width_(width), radius_(radius), capacity_(window(radius)), maximum_(maximum),
          rows_(window(radius), std::vector<T>(width)), queue_(width * window(radius)), head_(width), size_(width)
    {
    }

    /** @return The result for line pushed - radius, once there is one. */
    auto push(const std::vector<T>& row) -> std::vector<std::vector<T>>
    {
        const std::size_t index = pushed_++;
        // Drop what no later window reaches (and whose row slot is about to be reused).
        for (std::size_t c = 0; c < width_; ++c) {
            while (size_[c] > 0 && front(c) + (2 * radius_) < index) {
                head_[c] = (head_[c] + 1) % capacity_;
                --size_[c];
            }
        }
        rows_[index % capacity_] = row;
        for (std::size_t c = 0; c < width_; ++c) {
            while (size_[c] > 0 && better(row[c], value(c, back(c)))) {
                --size_[c];
            }
            queue_[(c * capacity_) + ((head_[c] + size_[c]) % capacity_)] = index;
            ++size_[c];
        }
        std::vector<std::vector<T>> out;
        if (index >= radius_) {
            out.push_back(result(index - radius_));
        }
        return out;
    }

    /** @return The results still owed, for the last min(radius, pushed) lines. */
    auto flush() -> std::vector<std::vector<T>>
    {
        std::vector<std::vector<T>> out;
        for (std::size_t y = pushed_ > radius_ ? pushed_ - radius_ : 0; y < pushed_; ++y) {
            out.push_back(result(y));
        }
        return out;
    }

private:
    /** @return Lines in a window of @p radius. */
    [[nodiscard]] static constexpr auto window(std::size_t radius) noexcept -> std::size_t { return (2 * radius) + 1; }
    [[nodiscard]] auto better(T a, T b) const -> bool { return maximum_ ? a >= b : a <= b; }
    [[nodiscard]] auto front(std::size_t c) const -> std::size_t { return queue_[(c * capacity_) + head_[c]]; }
    [[nodiscard]] auto back(std::size_t c) const -> std::size_t
    {
        return queue_[(c * capacity_) + ((head_[c] + size_[c] - 1) % capacity_)];
    }
    [[nodiscard]] auto value(std::size_t c, std::size_t index) const -> T { return rows_[index % capacity_][c]; }

    auto result(std::size_t y) -> std::vector<T>
    {
        std::vector<T> out(width_);
        for (std::size_t c = 0; c < width_; ++c) {
            while (front(c) + radius_ < y) {
                head_[c] = (head_[c] + 1) % capacity_;
                --size_[c];
            }
            out[c] = value(c, front(c));
        }
        return out;
    }

    std::size_t width_;
    std::size_t radius_;
    std::size_t capacity_;
    bool maximum_;
    std::vector<std::vector<T>> rows_; ///< the last `capacity_` lines, by index % capacity_
    std::vector<std::size_t> queue_;   ///< per column: ring of line indices, values monotonic
    std::vector<std::size_t> head_;
    std::vector<std::size_t> size_;
    std::size_t pushed_{};
};

/** @brief Sum over [x - radius, x + radius] along a mask line, cut at the ends. */
auto horizontal_sum(const Mask& in, std::size_t radius) -> std::vector<std::uint32_t>
{
    const std::size_t n = in.size();
    std::vector<std::uint32_t> out(n);
    std::uint32_t sum = 0;
    for (std::size_t x = 0; x < std::min(n, radius); ++x) {
        sum += in[x];
    }
    for (std::size_t x = 0; x < n; ++x) {
        if (x + radius < n) {
            sum += in[x + radius];
        }
        if (x > radius) {
            sum -= in[x - radius - 1];
        }
        out[x] = sum;
    }
    return out;
}

/**
 * @brief Share of set mask pixels in the square of @p radius around each pixel
 * (cut at the image borders), streamed like VerticalExtreme: horizontal sums go
 * in line by line, the share for line y comes out with line y + radius.
 */
class MaskDensity {
public:
    MaskDensity(std::size_t width, std::size_t radius)
        : width_(width), radius_(radius), rows_((2 * radius) + 1, std::vector<std::uint32_t>(width)), sum_(width)
    {
    }

    auto push(const Mask& mask) -> std::vector<std::vector<float>>
    {
        const std::size_t index = pushed_++;
        drop_below(index > 2 * radius_ ? index - (2 * radius_) : 0);
        rows_[index % rows_.size()] = horizontal_sum(mask, radius_);
        add(rows_[index % rows_.size()]);
        std::vector<std::vector<float>> out;
        if (index >= radius_) {
            out.push_back(result(index - radius_));
        }
        return out;
    }

    auto flush() -> std::vector<std::vector<float>>
    {
        std::vector<std::vector<float>> out;
        for (std::size_t y = pushed_ > radius_ ? pushed_ - radius_ : 0; y < pushed_; ++y) {
            out.push_back(result(y));
        }
        return out;
    }

private:
    void add(const std::vector<std::uint32_t>& row)
    {
        for (std::size_t x = 0; x < width_; ++x) {
            sum_[x] += row[x];
        }
    }

    void drop_below(std::size_t first)
    {
        for (; low_ < first; ++low_) {
            const auto& row = rows_[low_ % rows_.size()];
            for (std::size_t x = 0; x < width_; ++x) {
                sum_[x] -= row[x];
            }
        }
    }

    auto result(std::size_t y) -> std::vector<float>
    {
        drop_below(y > radius_ ? y - radius_ : 0);
        const auto lines = static_cast<float>(pushed_ - low_);
        std::vector<float> out(width_);
        for (std::size_t x = 0; x < width_; ++x) {
            const std::size_t columns = std::min(width_ - 1, x + radius_) - (x > radius_ ? x - radius_ : 0) + 1;
            out[x] = static_cast<float>(sum_[x]) / (lines * static_cast<float>(columns));
        }
        return out;
    }

    std::size_t width_;
    std::size_t radius_;
    std::vector<std::vector<std::uint32_t>> rows_; ///< horizontal sums of the last lines, by index % size
    std::vector<std::uint32_t> sum_;               ///< per column: sum of the lines low_ .. pushed_ - 1
    std::size_t low_{};
    std::size_t pushed_{};
};

/** @brief One buffered line and what the stages found for it. */
struct Row {
    Line pixels;                ///< R,G,B,IR
    std::vector<Sample> clean;  ///< clean IR level (closing)
    Mask mask;                  ///< grown defect mask
    std::vector<float> density; ///< share of defect pixels around each pixel
};

} // namespace

auto dust_options_for(unsigned dpi) -> DustOptions
{
    if (dpi == 0) {
        throw std::invalid_argument("dust_options_for: 0 dpi");
    }
    DustOptions options;
    options.radius = std::max<std::size_t>(
        3, static_cast<std::size_t>(std::lround(dpi * kRadiusMillimetres / kMillimetresPerInch)));
    options.search = 2 * options.radius;
    options.grow = std::max<std::size_t>(1, dpi / kGrowDpi);
    return options;
}

auto DustStats::defect_fraction() const noexcept -> double
{
    return film == 0 ? 0.0 : static_cast<double>(defects) / static_cast<double>(film);
}

class DustRemover::Impl {
public:
    Impl(std::size_t width, const DustOptions& options, Output output)
        : width_(width), options_(options), output_(std::move(output)), dilate_(width, options.radius, true),
          erode_(width, options.radius, false), grow_(width, options.grow, true), density_(width, options.radius)
    {
    }

    void push(const Sample* data, std::size_t size)
    {
        if (finished_) {
            throw std::logic_error("DustRemover: push() after finish()");
        }
        if (size != width_ * kInChannels) {
            throw std::invalid_argument("DustRemover: line of " + std::to_string(size) + " samples, expected " +
                                        std::to_string(width_ * kInChannels));
        }
        if (data == nullptr) {
            throw std::invalid_argument("DustRemover: no line data");
        }
        // NOLINTNEXTLINE(cppcoreguidelines-pro-bounds-pointer-arithmetic)
        rows_.push_back(Row{Line(data, data + size), {}, {}, {}});
        std::vector<Sample> ir(width_);
        for (std::size_t x = 0; x < width_; ++x) {
            ir[x] = data[(x * kInChannels) + kIr]; // NOLINT(cppcoreguidelines-pro-bounds-pointer-arithmetic)
        }
        for (auto& dilated : dilate_.push(horizontal_extreme(ir, options_.radius, true))) {
            on_dilated(dilated);
        }
    }

    void finish()
    {
        if (finished_) {
            throw std::logic_error("DustRemover: finish() called twice");
        }
        finished_ = true;
        for (auto& dilated : dilate_.flush()) {
            on_dilated(dilated);
        }
        for (auto& clean : erode_.flush()) {
            on_clean(std::move(clean));
        }
        for (auto& mask : grow_.flush()) {
            on_mask(std::move(mask));
        }
        for (auto& density : density_.flush()) {
            on_density(std::move(density));
        }
        complete_ = true;
        drain();
    }

    [[nodiscard]] auto delay() const noexcept -> std::size_t
    {
        return (2 * options_.radius) + options_.grow + std::max(options_.search, options_.radius);
    }

    [[nodiscard]] auto stats() const noexcept -> const DustStats& { return stats_; }

private:
    auto row(std::size_t y) -> Row& { return rows_[y - first_]; }

    void on_dilated(const std::vector<Sample>& dilated)
    {
        for (auto& clean : erode_.push(horizontal_extreme(dilated, options_.radius, false))) {
            on_clean(std::move(clean));
        }
    }

    void on_clean(std::vector<Sample> clean)
    {
        Row& r = row(cleaned_++);
        Mask defects(width_);
        for (std::size_t x = 0; x < width_; ++x) {
            const Sample ir = r.pixels[(x * kInChannels) + kIr];
            defects[x] = static_cast<std::uint8_t>(clean[x] >= options_.min_film_level &&
                                                   ir < options_.threshold * clean[x] &&
                                                   clean[x] - ir >= options_.min_drop);
        }
        r.clean = std::move(clean);
        for (auto& mask : grow_.push(horizontal_extreme(defects, options_.grow, true))) {
            on_mask(std::move(mask));
        }
    }

    void on_mask(Mask mask)
    {
        Row& r = row(masked_++);
        r.mask = std::move(mask);
        for (auto& density : density_.push(r.mask)) {
            on_density(std::move(density));
        }
        drain();
    }

    void on_density(std::vector<float> density)
    {
        row(densities_++).density = std::move(density);
        drain();
    }

    /**
     * @brief Emits every line that has its density and whose fill search area
     * (search lines below) has its mask.
     */
    void drain()
    {
        while (emitted_ < densities_ && (complete_ || masked_ > emitted_ + options_.search)) {
            emit(emitted_++);
        }
        while (first_ + options_.search < emitted_) {
            rows_.pop_front();
            ++first_;
        }
    }

    [[nodiscard]] auto is_defect(std::size_t y, std::size_t x) -> bool
    {
        const Row& r = row(y);
        return r.mask[x] != 0 && r.clean[x] >= options_.min_film_level;
    }

    /** @brief Weighted mean of the nearest clean pixels in the four directions; false if none in reach. */
    auto fill(std::size_t y, std::size_t x, Line& out) -> bool
    {
        std::array<double, 3> sum{};
        double weights = 0;
        const auto take = [&](std::size_t yy, std::size_t xx, std::size_t distance) {
            const Line& p = row(yy).pixels;
            const double w = 1.0 / static_cast<double>(distance);
            for (std::size_t c = 0; c < 3; ++c) {
                sum[c] += w * p[(xx * kInChannels) + c];
            }
            weights += w;
        };
        const std::size_t reach = options_.search;
        for (std::size_t d = 1; d <= reach && d <= x; ++d) {
            if (!is_defect(y, x - d)) {
                take(y, x - d, d);
                break;
            }
        }
        for (std::size_t d = 1; d <= reach && x + d < width_; ++d) {
            if (!is_defect(y, x + d)) {
                take(y, x + d, d);
                break;
            }
        }
        for (std::size_t d = 1; d <= reach && d <= y - first_; ++d) {
            if (!is_defect(y - d, x)) {
                take(y - d, x, d);
                break;
            }
        }
        for (std::size_t d = 1; d <= reach && y + d < masked_; ++d) {
            if (!is_defect(y + d, x)) {
                take(y + d, x, d);
                break;
            }
        }
        if (weights == 0) {
            return false;
        }
        for (std::size_t c = 0; c < 3; ++c) {
            out[(x * 3) + c] = static_cast<Sample>(std::lround(sum[c] / weights));
        }
        return true;
    }

    void emit(std::size_t y)
    {
        const Row& r = row(y);
        Line out(width_ * 3);
        for (std::size_t x = 0; x < width_; ++x) {
            for (std::size_t c = 0; c < 3; ++c) {
                out[(x * 3) + c] = r.pixels[(x * kInChannels) + c];
            }
        }
        stats_.pixels += width_;
        for (std::size_t x = 0; x < width_; ++x) {
            if (r.clean[x] < options_.min_film_level) {
                continue;
            }
            ++stats_.film;
            if (r.mask[x] == 0) {
                continue;
            }
            ++stats_.defects;
            const double transmission =
                std::min(1.0, static_cast<double>(r.pixels[(x * kInChannels) + kIr]) / r.clean[x]);
            const bool dense = static_cast<double>(r.density[x]) > options_.dense_fraction;
            if (dense && transmission >= options_.opaque && transmission > 0.0) {
                for (std::size_t c = 0; c < 3; ++c) {
                    const double corrected = r.pixels[(x * kInChannels) + c] / transmission;
                    out[(x * 3) + c] = static_cast<Sample>(std::lround(std::min(corrected, kMaxSample)));
                }
                ++stats_.attenuated;
            }
            else if (fill(y, x, out)) {
                ++stats_.filled;
            }
            else {
                ++stats_.unresolved;
            }
        }
        output_(out);
    }

    std::size_t width_;
    DustOptions options_;
    Output output_;
    VerticalExtreme<Sample> dilate_;
    VerticalExtreme<Sample> erode_;
    VerticalExtreme<std::uint8_t> grow_;
    MaskDensity density_;
    std::deque<Row> rows_;
    std::size_t first_{};   ///< line index of rows_.front()
    std::size_t cleaned_{}; ///< lines with their clean level
    std::size_t masked_{};  ///< lines with their grown mask
    std::size_t densities_{}; ///< lines with their mask density
    std::size_t emitted_{};
    bool finished_{false};
    bool complete_{false}; ///< every stage flushed: the remaining lines can go
    DustStats stats_;
};

DustRemover::DustRemover(std::size_t width, const DustOptions& options, Output output)
{
    if (width == 0) {
        throw std::invalid_argument("DustRemover: width 0");
    }
    if (options.radius == 0) {
        throw std::invalid_argument("DustRemover: radius 0");
    }
    if (options.threshold <= 0.0 || options.threshold > 1.0 || std::isnan(options.threshold)) {
        throw std::invalid_argument("DustRemover: threshold outside (0, 1]");
    }
    if (options.opaque < 0.0 || options.opaque > 1.0 || std::isnan(options.opaque)) {
        throw std::invalid_argument("DustRemover: opaque outside [0, 1]");
    }
    if (options.dense_fraction < 0.0 || options.dense_fraction > 1.0 || std::isnan(options.dense_fraction)) {
        throw std::invalid_argument("DustRemover: dense_fraction outside [0, 1]");
    }
    if (!output) {
        throw std::invalid_argument("DustRemover: no output");
    }
    impl_ = std::make_unique<Impl>(width, options, std::move(output));
}

DustRemover::DustRemover(DustRemover&& other) noexcept = default;
auto DustRemover::operator=(DustRemover&& other) noexcept -> DustRemover& = default;
DustRemover::~DustRemover() = default;

void DustRemover::push(const Line& rgbi)
{
    impl_->push(rgbi.data(), rgbi.size());
}

void DustRemover::push(const Sample* rgbi, std::size_t size)
{
    impl_->push(rgbi, size);
}

void DustRemover::finish()
{
    impl_->finish();
}

auto DustRemover::delay() const noexcept -> std::size_t
{
    return impl_->delay();
}

auto DustRemover::stats() const noexcept -> const DustStats&
{
    return impl_->stats();
}

} // namespace scan135::image
