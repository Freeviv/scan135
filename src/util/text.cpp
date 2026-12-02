#include "scan135/util/text.hpp"

#include <algorithm>
#include <limits>

namespace scan135::util {

namespace {

constexpr unsigned kDecimal = 10;
constexpr unsigned kHex = 16;

}  // namespace

auto hex_digit_value(char c) noexcept -> std::optional<unsigned>
{
    if (c >= '0' && c <= '9') {
        return static_cast<unsigned>(c - '0');
    }
    if (c >= 'a' && c <= 'f') {
        return static_cast<unsigned>(c - 'a') + kDecimal;
    }
    if (c >= 'A' && c <= 'F') {
        return static_cast<unsigned>(c - 'A') + kDecimal;
    }
    return std::nullopt;
}

auto parse_unsigned(std::string_view digits, unsigned base, std::uint64_t max) noexcept -> std::optional<std::uint64_t>
{
    if (digits.empty() || (base != kDecimal && base != kHex)) {
        return std::nullopt;
    }
    std::uint64_t value = 0;
    for (const char c : digits) {
        const auto digit = hex_digit_value(c);
        if (!digit || *digit >= base) {
            return std::nullopt;
        }
        // Overflow-safe form of: value * base + digit > max
        if (value > (max - *digit) / base) {
            return std::nullopt;
        }
        value = (value * base) + *digit;
    }
    return value;
}

auto parse_integer(std::string_view text) noexcept -> std::optional<std::int64_t>
{
    bool negative = false;
    if (!text.empty() && text.front() == '-') {
        negative = true;
        text.remove_prefix(1);
    }
    unsigned base = kDecimal;
    if (text.size() >= 2 && text[0] == '0' && (text[1] == 'x' || text[1] == 'X')) {
        base = kHex;
        text.remove_prefix(2);
    }
    constexpr auto kMax = static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max());
    const auto magnitude = parse_unsigned(text, base, kMax);
    if (!magnitude) {
        return std::nullopt;
    }
    const auto value = static_cast<std::int64_t>(*magnitude);
    return negative ? -value : value;
}

auto to_hex(std::uint64_t value, std::size_t width) -> std::string
{
    constexpr std::string_view kDigits = "0123456789abcdef";
    std::string reversed(1, kDigits[value % kHex]);
    value /= kHex;
    while (value != 0) {
        reversed.push_back(kDigits[value % kHex]);
        value /= kHex;
    }
    if (reversed.size() < width) {
        reversed.append(width - reversed.size(), '0');
    }
    return {reversed.rbegin(), reversed.rend()};
}

}  // namespace scan135::util
