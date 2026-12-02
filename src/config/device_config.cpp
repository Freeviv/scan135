#include "scan135/config/device_config.hpp"

#include "scan135/error.hpp"
#include "scan135/util/text.hpp"

#include <cstdint>
#include <stdexcept>
#include <utility>

namespace scan135::config {

namespace {

constexpr std::string_view kIncludeKey = "#include";
constexpr std::string_view kBaseTableKey = "0";
constexpr std::string_view kAfeKey = "@";
constexpr std::size_t kMaxRegisterKeyDigits = 3;
constexpr std::size_t kMaxMaskDigits = 2;
constexpr unsigned kHexRadix = 16;

[[nodiscard]] auto is_separator(char c) noexcept -> bool
{
    return c == '\\' || c == '/';
}

/** @brief Splits on '\' and '/'. Empty segments are dropped. */
[[nodiscard]] auto split_path(std::string_view path) -> std::vector<std::string>
{
    std::vector<std::string> segments;
    std::string current;
    for (const char c : path) {
        if (is_separator(c)) {
            if (!current.empty()) {
                segments.push_back(std::move(current));
                current.clear();
            }
        }
        else {
            current.push_back(c);
        }
    }
    if (!current.empty()) {
        segments.push_back(std::move(current));
    }
    return segments;
}

/** @brief Mode paths come from users: only plain segment names are allowed. */
[[nodiscard]] auto split_mode_path(std::string_view path) -> std::vector<std::string>
{
    auto segments = split_path(path);
    for (const auto& segment : segments) {
        if (segment == "." || segment == "..") {
            throw ConfigError("relative segments are not allowed in mode path: " + std::string(path));
        }
    }
    return segments;
}

[[nodiscard]] auto hex4(std::uint16_t value) -> std::string
{
    return util::to_hex(value, 4);
}

/** @brief Joins path segments with '\' (registry key syntax). */
[[nodiscard]] auto join_path(const std::vector<std::string>& path) -> std::string
{
    std::string name;
    for (const auto& segment : path) {
        if (!name.empty()) {
            name.push_back('\\');
        }
        name += segment;
    }
    return name;
}

[[nodiscard]] auto ends_with(std::string_view text, std::string_view suffix) noexcept -> bool
{
    return text.size() >= suffix.size() && text.substr(text.size() - suffix.size()) == suffix;
}

/** @brief Parses 1..max_digits hex digits; std::nullopt if not a hex number. */
[[nodiscard]] auto parse_hex(std::string_view text, std::size_t max_digits) noexcept -> std::optional<std::uint64_t>
{
    if (text.size() > max_digits) {
        return std::nullopt;
    }
    return util::parse_unsigned(text, kHexRadix, UINT16_MAX);
}

[[nodiscard]] auto as_bytes(const IniValue& value) noexcept -> const std::vector<std::uint8_t>*
{
    return std::get_if<std::vector<std::uint8_t>>(&value);
}

[[nodiscard]] auto trim(std::string_view text) noexcept -> std::string_view
{
    constexpr std::string_view kWhitespace = " \t";
    const auto first = text.find_first_not_of(kWhitespace);
    if (first == std::string_view::npos) {
        return {};
    }
    return text.substr(first, text.find_last_not_of(kWhitespace) - first + 1);
}

[[nodiscard]] auto parse_int(std::string_view token, std::string_view name) -> std::int64_t
{
    const auto value = util::parse_integer(token);
    if (!value) {
        throw ConfigError("malformed integer '" + std::string(token) + "' in " + std::string(name));
    }
    return *value;
}

}  // namespace

DeviceConfig::DeviceConfig(RegistryIni ini, std::uint16_t vendor_id, std::uint16_t product_id)
    : ini_(std::move(ini))
{
    const std::string device_key = "vid_" + hex4(vendor_id) + "&pid_" + hex4(product_id);
    const std::string suffix = "\\" + device_key;

    const IniSection* found = nullptr;
    for (const IniSection& section : ini_.sections()) {
        const std::string lower = to_lower_ascii(section.name());
        if (lower == device_key || ends_with(lower, suffix)) {
            if (found != nullptr) {
                throw ConfigError("ambiguous device sections for " + device_key);
            }
            found = &section;
        }
    }
    if (found == nullptr) {
        throw ConfigError("no section for device " + device_key);
    }
    root_ = found->name();
    root_path_ = split_path(root_);
}

// Recursion is bounded by kMaxIncludeDepth and guarded against cycles.
// NOLINTNEXTLINE(misc-no-recursion)
void DeviceConfig::apply_section(const std::vector<std::string>& path, Settings& out,
                                 std::set<std::string>& active, int depth) const
{
    if (depth > kMaxIncludeDepth) {
        throw ConfigError("#INCLUDE nesting too deep");
    }
    const std::string name = join_path(path);
    const IniSection* section = ini_.find_section(name);
    if (section == nullptr) {
        throw ConfigError("missing section: " + name);
    }
    const std::string key = to_lower_ascii(name);
    if (!active.insert(key).second) {
        throw ConfigError("#INCLUDE cycle at section: " + name);
    }

    if (const IniValue* include = section->find(kIncludeKey)) {
        const auto* target_text = std::get_if<std::string>(include);
        if (target_text == nullptr) {
            throw ConfigError("#INCLUDE must be a string in section: " + name);
        }
        std::vector<std::string> target = path;
        for (const auto& segment : split_path(*target_text)) {
            if (segment == ".") {
                continue;
            }
            if (segment == "..") {
                if (target.size() <= root_path_.size()) {
                    throw ConfigError("#INCLUDE escapes the device section: " + name);
                }
                target.pop_back();
            }
            else {
                target.push_back(segment);
            }
        }
        apply_section(target, out, active, depth + 1);
    }

    for (const IniEntry& entry : section->entries()) {
        std::string entry_key = to_lower_ascii(entry.name);
        if (entry_key != kIncludeKey) {
            out[std::move(entry_key)] = entry.value;
        }
    }
    active.erase(key);
}

auto DeviceConfig::resolve(std::string_view mode_path) const -> Settings
{
    const auto segments = split_mode_path(mode_path);
    Settings settings;
    std::set<std::string> active;
    std::vector<std::string> path = root_path_;
    apply_section(path, settings, active, 0);

    for (std::size_t i = 0; i < segments.size(); ++i) {
        path.push_back(segments[i]);
        if (ini_.find_section(join_path(path)) == nullptr) {
            // Intermediate levels are optional, the requested mode itself is not.
            if (i + 1 == segments.size()) {
                throw ConfigError("unknown mode: " + std::string(mode_path));
            }
            continue;
        }
        apply_section(path, settings, active, 0);
    }
    return settings;
}

auto DeviceConfig::section(std::string_view relative_path) const -> Settings
{
    std::vector<std::string> path = root_path_;
    for (auto& segment : split_mode_path(relative_path)) {
        path.push_back(std::move(segment));
    }
    Settings settings;
    std::set<std::string> active;
    apply_section(path, settings, active, 0);
    return settings;
}

auto asic_registers(const Settings& settings) -> genesys::RegisterSet
{
    genesys::RegisterSet registers;
    try {
        // 1. Base table of (register, value) pairs.
        if (const auto it = settings.find(std::string(kBaseTableKey)); it != settings.end()) {
            if (const auto* bytes = as_bytes(it->second)) {
                if (bytes->size() % 2 != 0) {
                    throw ConfigError("register table \"0\" has an odd number of bytes");
                }
                for (std::size_t i = 0; i < bytes->size(); i += 2) {
                    registers.set((*bytes)[i], (*bytes)[i + 1]);
                }
            }
        }

        // 2. Whole registers ("3b" = bytes starting at 0x3b).
        for (const auto& [key, value] : settings) {
            const auto* bytes = as_bytes(value);
            if (key == kBaseTableKey || bytes == nullptr) {
                continue;
            }
            if (const auto address = parse_hex(key, kMaxRegisterKeyDigits)) {
                registers.set_multi(static_cast<std::uint16_t>(*address), *bytes);
            }
        }

        // 3. Masked updates ("32.20" = register 0x32, mask 0x20).
        for (const auto& [key, value] : settings) {
            const auto* bytes = as_bytes(value);
            const auto dot = key.find('.');
            if (bytes == nullptr || dot == std::string::npos) {
                continue;
            }
            const auto address = parse_hex(std::string_view(key).substr(0, dot), kMaxRegisterKeyDigits);
            const auto mask = parse_hex(std::string_view(key).substr(dot + 1), kMaxMaskDigits);
            if (!address || !mask) {
                continue;
            }
            if (bytes->size() != 1) {
                throw ConfigError("masked register entry '" + key + "' must have exactly one byte");
            }
            registers.set_masked(static_cast<std::uint16_t>(*address), bytes->front(),
                                 static_cast<std::uint8_t>(*mask));
        }
    }
    catch (const std::out_of_range& e) {
        throw ConfigError(std::string("register entry out of range: ") + e.what());
    }
    return registers;
}

auto afe_writes(const Settings& settings) -> std::vector<AfeWrite>
{
    std::vector<AfeWrite> writes;
    const auto it = settings.find(std::string(kAfeKey));
    if (it == settings.end()) {
        return writes;
    }
    const auto* bytes = as_bytes(it->second);
    if (bytes == nullptr || bytes->size() % 2 != 0) {
        throw ConfigError("AFE table \"@\" must be an even number of hex bytes");
    }
    writes.reserve(bytes->size() / 2);
    for (std::size_t i = 0; i < bytes->size(); i += 2) {
        writes.push_back(AfeWrite{(*bytes)[i], (*bytes)[i + 1]});
    }
    return writes;
}

auto get_string(const Settings& settings, std::string_view name) -> std::optional<std::string>
{
    const auto it = settings.find(to_lower_ascii(name));
    if (it == settings.end()) {
        return std::nullopt;
    }
    if (const auto* text = std::get_if<std::string>(&it->second)) {
        return *text;
    }
    return std::nullopt;
}

auto get_int_list(const Settings& settings, std::string_view name) -> std::optional<std::vector<std::int64_t>>
{
    const auto text = get_string(settings, name);
    if (!text) {
        return std::nullopt;
    }
    std::vector<std::int64_t> values;
    std::string_view rest(*text);
    while (true) {
        const auto comma = rest.find(',');
        values.push_back(parse_int(trim(rest.substr(0, comma)), name));
        if (comma == std::string_view::npos) {
            break;
        }
        rest.remove_prefix(comma + 1);
    }
    return values;
}

}  // namespace scan135::config
