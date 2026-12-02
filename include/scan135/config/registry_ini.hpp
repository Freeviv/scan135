#ifndef SCAN135_CONFIG_REGISTRY_INI_HPP
#define SCAN135_CONFIG_REGISTRY_INI_HPP

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

/// Parser for the REGEDIT4 style model files shipped with the Windows driver
/// (e.g. Scanapi_07b3_1436.ini).
///
/// The input is treated as untrusted: size limits are enforced, parsing is
/// strict and every error is reported as scan135::ConfigError with a line
/// number. Section and value names are matched case-insensitively (as in the
/// Windows registry).
namespace scan135::config {

/// "string", hex:xx,xx,... (bytes) or dword:xxxxxxxx.
using IniValue = std::variant<std::string, std::vector<std::uint8_t>, std::uint32_t>;

struct IniEntry {
    std::string name;
    IniValue value;
    std::size_t line{};  ///< 1-based source line
};

class IniSection {
public:
    explicit IniSection(std::string name) : name_(std::move(name)) {}

    [[nodiscard]] auto name() const noexcept -> const std::string& { return name_; }
    [[nodiscard]] auto entries() const noexcept -> const std::vector<IniEntry>& { return entries_; }

    /// Case-insensitive lookup; nullptr if not present.
    [[nodiscard]] auto find(std::string_view name) const -> const IniValue*;

    /// Adds an entry; an existing entry with the same name is replaced.
    void set(IniEntry entry);

private:
    std::string name_;
    std::vector<IniEntry> entries_;
};

class RegistryIni {
public:
    static constexpr std::size_t kMaxInputSize = std::size_t{4} * 1024U * 1024U;
    static constexpr std::size_t kMaxLogicalLineLength = std::size_t{256} * 1024U;

    [[nodiscard]] static auto parse(std::string_view text) -> RegistryIni;
    [[nodiscard]] static auto load(const std::filesystem::path& path) -> RegistryIni;

    /// Case-insensitive lookup by full section name; nullptr if not present.
    [[nodiscard]] auto find_section(std::string_view name) const -> const IniSection*;

    /// Sections in file order.
    [[nodiscard]] auto sections() const noexcept -> const std::vector<IniSection>& { return sections_; }

private:
    auto section_for(const std::string& name) -> IniSection&;

    std::vector<IniSection> sections_;
    std::unordered_map<std::string, std::size_t> index_;  // lower-case name -> position
};

/// ASCII lower-case copy (registry names are ASCII).
[[nodiscard]] auto to_lower_ascii(std::string_view text) -> std::string;

}  // namespace scan135::config

#endif  // SCAN135_CONFIG_REGISTRY_INI_HPP
