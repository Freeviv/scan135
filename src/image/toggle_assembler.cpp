#include "scan135/image/toggle_assembler.hpp"

#include <utility>

namespace scan135::image {

ToggleAssembler::ToggleAssembler(std::size_t pixels_per_line, ChannelDelays delays)
    : pixels_per_line_(pixels_per_line), ir_(pixels_per_line, delays), rgb_(pixels_per_line, delays)
{
}

auto ToggleAssembler::push(Line raw) -> std::optional<Line>
{
    const bool is_ir = next_is_ir_;
    next_is_ir_ = !next_is_ir_;

    if (is_ir) {
        if (auto line = ir_.push(std::move(raw))) {
            pending_ir_ = std::move(line);
        }
        return std::nullopt;
    }

    auto rgb = rgb_.push(std::move(raw));
    if (!rgb || !pending_ir_) {
        return std::nullopt;
    }

    // Both aligners see the same number of lines and use the same delays, so
    // they complete the same scene line in the same pair.
    const Line& ir = *pending_ir_;
    Line out(pixels_per_line_ * kChannelsWithIr);
    for (std::size_t x = 0; x < pixels_per_line_; ++x) {
        const std::size_t in = x * kChannels;
        const std::size_t to = x * kChannelsWithIr;
        out[to] = (*rgb)[in];
        out[to + 1] = (*rgb)[in + 1];
        out[to + 2] = (*rgb)[in + 2];
        const unsigned sum = static_cast<unsigned>(ir[in]) + ir[in + 1] + ir[in + 2];
        out[to + 3] = static_cast<Sample>((sum + 1) / kChannels);
    }
    pending_ir_.reset();
    return out;
}

void ToggleAssembler::reset() noexcept
{
    ir_.reset();
    rgb_.reset();
    pending_ir_.reset();
    next_is_ir_ = true;
}

}  // namespace scan135::image
