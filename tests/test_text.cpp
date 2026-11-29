#include "scan135/util/text.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <limits>

namespace scan135::util {
namespace {

constexpr auto kU64Max = std::numeric_limits<std::uint64_t>::max();

TEST(HexDigitValue, AcceptsAllHexDigits)
{
    EXPECT_EQ(hex_digit_value('0'), 0U);
    EXPECT_EQ(hex_digit_value('9'), 9U);
    EXPECT_EQ(hex_digit_value('a'), 10U);
    EXPECT_EQ(hex_digit_value('F'), 15U);
}

TEST(HexDigitValue, RejectsOthers)
{
    for (const char c : {'g', 'G', 'x', ' ', '-', '\0', '/', ':', '@', '`'}) {
        EXPECT_FALSE(hex_digit_value(c).has_value()) << int{c};
    }
}

TEST(ParseUnsigned, DecimalAndHex)
{
    EXPECT_EQ(parse_unsigned("1234", 10, kU64Max), 1234U);
    EXPECT_EQ(parse_unsigned("1fF", 16, kU64Max), 0x1FFU);
    EXPECT_EQ(parse_unsigned("007", 10, kU64Max), 7U);  // leading zeros are decimal, not octal
}

TEST(ParseUnsigned, RejectsInvalidInput)
{
    EXPECT_FALSE(parse_unsigned("", 10, kU64Max));
    EXPECT_FALSE(parse_unsigned("12a", 10, kU64Max));  // hex digit in decimal
    EXPECT_FALSE(parse_unsigned(" 1", 10, kU64Max));
    EXPECT_FALSE(parse_unsigned("-1", 10, kU64Max));
    EXPECT_FALSE(parse_unsigned("10", 8, kU64Max));  // unsupported base
}

TEST(ParseUnsigned, EnforcesMaximumWithoutOverflow)
{
    EXPECT_EQ(parse_unsigned("ff", 16, 0xFF), 0xFFU);
    EXPECT_FALSE(parse_unsigned("100", 16, 0xFF));
    EXPECT_EQ(parse_unsigned("18446744073709551615", 10, kU64Max), kU64Max);
    EXPECT_FALSE(parse_unsigned("18446744073709551616", 10, kU64Max));
    EXPECT_FALSE(parse_unsigned("10000000000000000", 16, kU64Max));
}

TEST(ParseInteger, SignAndPrefix)
{
    EXPECT_EQ(parse_integer("0"), 0);
    EXPECT_EQ(parse_integer("-10"), -10);
    EXPECT_EQ(parse_integer("0x1F"), 31);
    EXPECT_EQ(parse_integer("-0X10"), -16);
    EXPECT_EQ(parse_integer("9223372036854775807"), std::numeric_limits<std::int64_t>::max());
}

TEST(ParseInteger, RejectsMalformed)
{
    for (const char* bad : {"", "-", "0x", "--1", "1.5", "1 ", "+1", "9223372036854775808", "0xg"}) {
        EXPECT_FALSE(parse_integer(bad).has_value()) << "input: '" << bad << "'";
    }
}

TEST(ToHex, PadsAndFormats)
{
    EXPECT_EQ(to_hex(0, 0), "0");
    EXPECT_EQ(to_hex(0x7b3, 4), "07b3");
    EXPECT_EQ(to_hex(0xABCDEF, 2), "abcdef");
    EXPECT_EQ(to_hex(kU64Max, 0), "ffffffffffffffff");
}

}  // namespace
}  // namespace scan135::util
