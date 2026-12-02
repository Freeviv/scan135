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

/**
 * @file
 * @brief Parser for the REGEDIT4 style model files shipped with the Windows driver.
 *
 * E.g. Scanapi_07b3_1436.ini. The input is treated as untrusted: size limits
 * are enforced, parsing is strict and every error is reported as
 * scan135::ConfigError with a line number. Section and value names are matched
 * case-insensitively (as in the Windows registry).
 */

namespace scan135::config {

/** @brief A value: "string", hex:xx,xx,... (bytes) or dword:xxxxxxxx. */
using IniValue = std::variant<std::string, std::vector<std::uint8_t>, std::uint32_t>;

/** @brief One "name"=value line. */
struct IniEntry {
    std::string name;    ///< value name as written
    IniValue value;      ///< the parsed value
    std::size_t line{};  ///< 1-based source line
};

/** @brief One [section] with its entries. */
class IniSection {
public:
    /**
     * @brief Creates an empty section.
     * @param name Full section name (the registry path).
     */
    explicit IniSection(std::string name) : name_(std::move(name)) {}

    /** @return The full section name. */
    [[nodiscard]] auto name() const noexcept -> const std::string& { return name_; }
    /** @return The entries in file order. */
    [[nodiscard]] auto entries() const noexcept -> const std::vector<IniEntry>& { return entries_; }

    /**
     * @brief Case-insensitive lookup.
     * @param name Value name.
     * @return The value, nullptr if not present.
     */
    [[nodiscard]] auto find(std::string_view name) const -> const IniValue*;

    /**
     * @brief Adds an entry; an existing entry with the same name is replaced.
     * @param entry The entry.
     */
    void set(IniEntry entry);

private:
    std::string name_;
    std::vector<IniEntry> entries_;
};

/** @brief A parsed model file. */
class RegistryIni {
public:
    static constexpr std::size_t kMaxInputSize = std::size_t{4} * 1024U * 1024U; ///< largest accepted file
    static constexpr std::size_t kMaxLogicalLineLength =
        std::size_t{256} * 1024U; ///< longest line after joining continuations

    /**
     * @brief Parses a model file's text.
     * @param text The file content.
     * @return The parsed file.
     * @throws ConfigError on malformed input, with the line number.
     */
    [[nodiscard]] static auto parse(std::string_view text) -> RegistryIni;

    /**
     * @brief Reads and parses a model file.
     * @param path The file.
     * @return The parsed file.
     * @throws ConfigError if the file cannot be read, is too large or malformed.
     */
    [[nodiscard]] static auto load(const std::filesystem::path& path) -> RegistryIni;

    /**
     * @brief Case-insensitive lookup by full section name.
     * @param name The section name.
     * @return The section, nullptr if not present.
     */
    [[nodiscard]] auto find_section(std::string_view name) const -> const IniSection*;

    /** @return The sections in file order. */
    [[nodiscard]] auto sections() const noexcept -> const std::vector<IniSection>& { return sections_; }

private:
    auto section_for(const std::string& name) -> IniSection&;

    std::vector<IniSection> sections_;
    std::unordered_map<std::string, std::size_t> index_;  // lower-case name -> position
};

/**
 * @brief ASCII lower-case copy (registry names are ASCII).
 * @param text The text.
 * @return The lower-case copy.
 */
[[nodiscard]] auto to_lower_ascii(std::string_view text) -> std::string;

}  // namespace scan135::config

#endif  // SCAN135_CONFIG_REGISTRY_INI_HPP
