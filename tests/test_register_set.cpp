#include "scan135/genesys/register_set.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <stdexcept>

namespace scan135::genesys {
namespace {

using ::testing::ElementsAre;

TEST(RegisterSet, StartsEmpty)
{
    const RegisterSet regs;
    EXPECT_TRUE(regs.empty());
    EXPECT_FALSE(regs.get(0x01).has_value());
}

TEST(RegisterSet, SetAndGet)
{
    RegisterSet regs;
    regs.set(0x01, 0x22);
    regs.set(0x1FF, 0x33);
    EXPECT_EQ(regs.get(0x01), 0x22);
    EXPECT_EQ(regs.get(0x1FF), 0x33);
    EXPECT_EQ(regs.size(), 2U);
}

TEST(RegisterSet, SetOutOfRangeThrows)
{
    RegisterSet regs;
    EXPECT_THROW(regs.set(0x200, 0), std::out_of_range);
    EXPECT_TRUE(regs.empty());
}

TEST(RegisterSet, MaskedChangesOnlySelectedBits)
{
    RegisterSet regs;
    regs.set(0x32, 0b1010'0101);
    regs.set_masked(0x32, 0b0101'0000, 0b1111'0000);
    EXPECT_EQ(regs.get(0x32), 0b0101'0101);
}

TEST(RegisterSet, MaskedOnUnsetRegisterStartsFromZero)
{
    RegisterSet regs;
    regs.set_masked(0x15, 0xFF, 0x10);
    EXPECT_EQ(regs.get(0x15), 0x10);
}

TEST(RegisterSet, MultiByteIsBigEndianConsecutive)
{
    RegisterSet regs;
    regs.set_multi(0x90, {0x00, 0x2A, 0xF8});
    EXPECT_EQ(regs.get(0x90), 0x00);
    EXPECT_EQ(regs.get(0x91), 0x2A);
    EXPECT_EQ(regs.get(0x92), 0xF8);
}

TEST(RegisterSet, MultiByteBeyondLastRegisterThrowsAndChangesNothing)
{
    RegisterSet regs;
    EXPECT_THROW(regs.set_multi(0x1FE, {1, 2, 3}), std::out_of_range);
    EXPECT_TRUE(regs.empty());
}

TEST(RegisterSet, MultiByteEmptyThrows)
{
    RegisterSet regs;
    EXPECT_THROW(regs.set_multi(0x10, {}), std::out_of_range);
}

TEST(RegisterSet, MergeOverridesExisting)
{
    RegisterSet base;
    base.set(0x01, 0x11);
    base.set(0x02, 0x22);
    RegisterSet overlay;
    overlay.set(0x02, 0x99);
    overlay.set(0x03, 0x33);

    base.merge(overlay);
    EXPECT_EQ(base.get(0x01), 0x11);
    EXPECT_EQ(base.get(0x02), 0x99);
    EXPECT_EQ(base.get(0x03), 0x33);
}

TEST(RegisterSet, ToWritesIsSortedByAddress)
{
    RegisterSet regs;
    regs.set(0x114, 0x80);
    regs.set(0x01, 0x22);
    regs.set(0x3B, 0x00);
    EXPECT_THAT(regs.to_writes(),
                ElementsAre(RegisterWrite{0x01, 0x22}, RegisterWrite{0x3B, 0x00}, RegisterWrite{0x114, 0x80}));
}

TEST(RegisterSet, Equality)
{
    RegisterSet a;
    RegisterSet b;
    a.set(1, 2);
    EXPECT_NE(a, b);
    b.set(1, 2);
    EXPECT_EQ(a, b);
}

}  // namespace
}  // namespace scan135::genesys
