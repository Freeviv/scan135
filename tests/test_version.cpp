#include "scan135/version.hpp"

#include <gtest/gtest.h>

#include <string>

namespace scan135 {
namespace {

TEST(Version, StringStartsWithTheNumbers)
{
    const std::string numbers =
        std::to_string(kVersionMajor) + "." + std::to_string(kVersionMinor) + "." + std::to_string(kVersionPatch);
    const std::string full = kVersion;
    ASSERT_GE(full.size(), numbers.size());
    EXPECT_EQ(full.substr(0, numbers.size()), numbers);
    EXPECT_TRUE(full.size() == numbers.size() || full[numbers.size()] == '-') << full;
}

} // namespace
} // namespace scan135
