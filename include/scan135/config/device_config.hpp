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

/// Flattened settings: lower-case value name -> value. Later sections override
/// earlier ones.
using Settings = std::map<std::string, IniValue>;

/// One AFE (analog front end) register write, from the "@" key.
struct AfeWrite {
    std::uint8_t address{};
    std::uint8_t value{};

    friend bool operator==(const AfeWrite& a, const AfeWrite& b) noexcept
    {
        return a.address == b.address && a.value == b.value;
    }
    friend bool operator!=(const AfeWrite& a, const AfeWrite& b) noexcept { return !(a == b); }
};

/// Device view on a model file: resolves settings for a scan mode.
///
/// The model file has one root section per device
/// (`...\VID_07b3&PID_1436`) and sub sections per mode, e.g.
/// `Positive\Color\1200`. Resolving a mode merges root -> Positive ->
/// Positive\Color -> Positive\Color\1200. A section's `#INCLUDE` (path
/// relative to the section, e.g. `..\..\..\Speed2`) is applied before the
/// section's own values.
class DeviceConfig {
public:
    static constexpr int kMaxIncludeDepth = 16;

    /// Throws ConfigError if the device root section is missing or ambiguous.
    DeviceConfig(RegistryIni ini, std::uint16_t vendor_id, std::uint16_t product_id);

    [[nodiscard]] const std::string& root_section() const noexcept { return root_; }

    /// `mode_path` uses '\' or '/' as separator, e.g. "Positive/Color/1200".
    /// Throws ConfigError if the mode does not exist.
    [[nodiscard]] Settings resolve(std::string_view mode_path) const;

    /// Values of a single sub section without chaining (e.g. "Add-On", "Motor").
    [[nodiscard]] Settings section(std::string_view relative_path) const;

private:
    void apply_section(const std::vector<std::string>& path, Settings& out,
                       std::set<std::string>& active, int depth) const;

    RegistryIni ini_;
    std::string root_;
    std::vector<std::string> root_path_;
};

/// ASIC registers described by settings:
///   "0"     = hex list of (register, value) pairs (base table, applied first)
///   "3b"    = bytes for consecutive registers starting at 0x3b (big endian)
///   "32.20" = one byte, written to register 0x32 under mask 0x20 (applied last)
/// Other keys are ignored. Throws ConfigError on malformed entries.
[[nodiscard]] genesys::RegisterSet asic_registers(const Settings& settings);

/// AFE writes from the "@" key ((address, value) pairs); empty if absent.
[[nodiscard]] std::vector<AfeWrite> afe_writes(const Settings& settings);

/// String value or std::nullopt (also if the value is not a string).
[[nodiscard]] std::optional<std::string> get_string(const Settings& settings, std::string_view name);

/// Parses a comma separated integer list such as "0x10000,0x10000" or "1,-10".
/// Decimal or 0x-prefixed hex. Throws ConfigError on malformed numbers.
[[nodiscard]] std::optional<std::vector<std::int64_t>> get_int_list(const Settings& settings,
                                                                    std::string_view name);

}  // namespace scan135::config

#endif  // SCAN135_CONFIG_DEVICE_CONFIG_HPP
