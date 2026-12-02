#ifndef SCAN135_CONFIG_DEVICE_CONFIG_HPP
#define SCAN135_CONFIG_DEVICE_CONFIG_HPP

#include "scan135/config/registry_ini.hpp"
#include "scan135/genesys/register_set.hpp"

#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

namespace scan135::config {

/** @brief Flattened settings: lower-case value name -> value. Later sections override earlier ones. */
using Settings = std::map<std::string, IniValue>;

/** @brief One AFE (analog front end) register write, from the "@" key. */
struct AfeWrite {
    std::uint8_t address{}; ///< AFE register
    std::uint8_t value{};   ///< value to write

    /** @brief Equal if address and value are equal. */
    friend auto operator==(const AfeWrite& a, const AfeWrite& b) noexcept -> bool
    {
        return a.address == b.address && a.value == b.value;
    }
    /** @brief Negation of operator==. */
    friend auto operator!=(const AfeWrite& a, const AfeWrite& b) noexcept -> bool { return !(a == b); }
};

/**
 * @brief Device view on a model file: resolves settings for a scan mode.
 *
 * The model file has one root section per device (`...\VID_07b3&PID_1436`)
 * and sub sections per mode, e.g. `Positive\Color\1200`. Resolving a mode
 * merges root -> `Positive` -> `Positive\Color` -> `Positive\Color\1200`. A
 * section's `#INCLUDE` (path relative to the section, e.g.
 * `..\..\..\Speed2`) is applied before the section's own values.
 */
class DeviceConfig {
public:
    static constexpr int kMaxIncludeDepth = 16; ///< longest `#INCLUDE` chain (guards against cycles)

    /**
     * @brief Finds the device's root section.
     * @param ini The parsed model file.
     * @param vendor_id USB vendor id of the device.
     * @param product_id USB product id of the device.
     * @throws ConfigError if the device root section is missing or ambiguous.
     */
    DeviceConfig(RegistryIni ini, std::uint16_t vendor_id, std::uint16_t product_id);

    /** @return The full name of the device's root section. */
    [[nodiscard]] auto root_section() const noexcept -> const std::string& { return root_; }

    /**
     * @brief The merged settings of a mode.
     * @param mode_path '\' or '/' separated, e.g. "Positive/Color/1200"; "" for the root section alone.
     * @return The settings.
     * @throws ConfigError if the mode does not exist or an include is broken.
     */
    [[nodiscard]] auto resolve(std::string_view mode_path) const -> Settings;

    /**
     * @brief Values of a single sub section without chaining.
     * @param relative_path E.g. "Add-On" or "Motor".
     * @return The section's values.
     * @throws ConfigError if the section does not exist.
     */
    [[nodiscard]] auto section(std::string_view relative_path) const -> Settings;

private:
    void apply_section(const std::vector<std::string>& path, Settings& out,
                       std::set<std::string>& active, int depth) const;

    RegistryIni ini_;
    std::string root_;
    std::vector<std::string> root_path_;
};

/**
 * @brief ASIC registers described by settings.
 *
 * - "0" = hex list of (register, value) pairs (base table, applied first)
 * - "3b" = bytes for consecutive registers starting at 0x3b (big endian)
 * - "32.20" = one byte, written to register 0x32 under mask 0x20 (applied last)
 *
 * Other keys are ignored.
 * @param settings Resolved settings.
 * @return The registers.
 * @throws ConfigError on malformed entries.
 */
[[nodiscard]] auto asic_registers(const Settings& settings) -> genesys::RegisterSet;

/**
 * @param settings Resolved settings.
 * @return The AFE writes of the "@" key ((address, value) pairs); empty if absent.
 * @throws ConfigError on a malformed value.
 */
[[nodiscard]] auto afe_writes(const Settings& settings) -> std::vector<AfeWrite>;

/**
 * @param settings Resolved settings.
 * @param name Value name (case-insensitive).
 * @return The string value, std::nullopt if absent or not a string.
 */
[[nodiscard]] auto get_string(const Settings& settings, std::string_view name) -> std::optional<std::string>;

/**
 * @brief Parses a comma separated integer list such as "0x10000,0x10000" or "1,-10".
 * @param settings Resolved settings.
 * @param name Value name (case-insensitive).
 * @return The numbers (decimal or 0x-prefixed hex), std::nullopt if absent.
 * @throws ConfigError on malformed numbers.
 */
[[nodiscard]] auto get_int_list(const Settings& settings, std::string_view name)
    -> std::optional<std::vector<std::int64_t>>;

}  // namespace scan135::config

#endif  // SCAN135_CONFIG_DEVICE_CONFIG_HPP
