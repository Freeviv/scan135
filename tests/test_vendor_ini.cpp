// Integration test against the real vendor model file. The file is not part of
// the repository; CMake defines SCAN135_VENDOR_INI_PATH if it is available.

#include "scan135/config/device_config.hpp"
#include "scan135/device_ids.hpp"

#include <gtest/gtest.h>

#include <string>

namespace scan135::config {
namespace {

#ifdef SCAN135_VENDOR_INI_PATH
constexpr bool kHaveVendorIni = true;
constexpr const char* kVendorIni = SCAN135_VENDOR_INI_PATH;
#else
constexpr bool kHaveVendorIni = false;
constexpr const char* kVendorIni = "";
#endif

class VendorIni : public ::testing::Test {
protected:
    void SetUp() override
    {
        if (!kHaveVendorIni) {
            GTEST_SKIP() << "vendor model file not available";
        }
    }
};

TEST_F(VendorIni, AllModesResolveToRegisters)
{
    const DeviceConfig config(RegistryIni::load(kVendorIni), kPlustekVendorId, kOpticFilm135iProductId);

    for (const char* source : {"Positive", "Negative", "PositiveIR", "NegativeIR", "PositiveToggle", "NegativeToggle"}) {
        for (const char* color : {"Color", "Gray"}) {
            for (const char* dpi : {"600", "1200", "3600", "7200"}) {
                const std::string mode = std::string(source) + "/" + color + "/" + dpi;
                SCOPED_TRACE(mode);
                const Settings settings = config.resolve(mode);
                const auto regs = asic_registers(settings);
                EXPECT_GT(regs.size(), 100U);
                EXPECT_FALSE(afe_writes(settings).empty());
                EXPECT_TRUE(get_string(settings, "SystemClock").has_value());
            }
        }
    }
}

TEST_F(VendorIni, KnownValues)
{
    const DeviceConfig config(RegistryIni::load(kVendorIni), kPlustekVendorId, kOpticFilm135iProductId);
    const Settings settings = config.resolve("Positive/Color/7200");

    EXPECT_EQ(get_string(settings, "HwDpi"), "7200");
    EXPECT_EQ(get_string(settings, "SystemClock"), "60");  // from Speed1
    const auto regs = asic_registers(settings);
    EXPECT_EQ(regs.get(0x01), 0x22);  // base table
    EXPECT_EQ(regs.get(0x114), 0x80);  // high bank register
    EXPECT_EQ(regs.get(0x06), 0xF8);  // Speed1 override
}

}  // namespace
}  // namespace scan135::config
