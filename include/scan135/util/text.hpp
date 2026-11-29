#ifndef SCAN135_UTIL_TEXT_HPP
#define SCAN135_UTIL_TEXT_HPP

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

/// Small, strict, locale-independent text helpers shared by the parsers and tools.
namespace scan135::util {

/// Value of a hex digit (0-9, a-f, A-F), std::nullopt otherwise.
[[nodiscard]] std::optional<unsigned> hex_digit_value(char c) noexcept;

/// Parses a non-empty run of digits (no sign, no prefix, no whitespace) in
/// base 10 or 16. Returns std::nullopt on an invalid digit, unsupported base
/// or a value above `max`.
[[nodiscard]] std::optional<std::uint64_t> parse_unsigned(std::string_view digits, unsigned base,
                                                          std::uint64_t max) noexcept;

/// Parses a signed integer: optional '-', then decimal digits or "0x"/"0X"
/// followed by hex digits. Magnitude is limited to INT64_MAX.
[[nodiscard]] std::optional<std::int64_t> parse_integer(std::string_view text) noexcept;

/// Lower-case hex, zero padded to at least `width` digits: to_hex(0x7b3, 4) == "07b3".
[[nodiscard]] std::string to_hex(std::uint64_t value, std::size_t width);

}  // namespace scan135::util

#endif  // SCAN135_UTIL_TEXT_HPP
