#ifndef SCAN135_UTIL_TEXT_HPP
#define SCAN135_UTIL_TEXT_HPP

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

/** @file
 *  @brief Small, strict, locale-independent text helpers shared by the parsers and tools. */

namespace scan135::util {

/**
 * @brief Value of a hex digit.
 * @param c 0-9, a-f or A-F.
 * @return The value, std::nullopt for any other character.
 */
[[nodiscard]] auto hex_digit_value(char c) noexcept -> std::optional<unsigned>;

/**
 * @brief Parses a non-empty run of digits (no sign, no prefix, no whitespace).
 * @param digits The digits.
 * @param base 10 or 16.
 * @param max Largest accepted value.
 * @return The value, std::nullopt on an invalid digit, unsupported base or a value above @p max.
 */
[[nodiscard]] auto parse_unsigned(std::string_view digits, unsigned base, std::uint64_t max) noexcept
    -> std::optional<std::uint64_t>;

/**
 * @brief Parses a signed integer: optional '-', then decimal digits or "0x"/"0X" and hex digits.
 * @param text The number.
 * @return The value, std::nullopt if malformed or its magnitude exceeds INT64_MAX.
 */
[[nodiscard]] auto parse_integer(std::string_view text) noexcept -> std::optional<std::int64_t>;

/**
 * @brief Lower-case hex, zero padded: to_hex(0x7b3, 4) == "07b3".
 * @param value The number.
 * @param width Minimum number of digits.
 * @return The hex digits, without prefix.
 */
[[nodiscard]] auto to_hex(std::uint64_t value, std::size_t width) -> std::string;

}  // namespace scan135::util

#endif  // SCAN135_UTIL_TEXT_HPP
