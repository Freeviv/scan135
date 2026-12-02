#include "scan135/config/registry_ini.hpp"

#include "scan135/error.hpp"
#include "scan135/util/text.hpp"

#include <algorithm>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <optional>
#include <system_error>
#include <utility>

namespace scan135::config {

namespace {

constexpr std::string_view kWhitespace = " \t\r";
constexpr std::size_t kMaxDwordDigits = 8;
constexpr std::size_t kMaxByteDigits = 2;
constexpr unsigned kHexRadix = 16;

[[nodiscard]] auto trim(std::string_view text) noexcept -> std::string_view
{
    const auto first = text.find_first_not_of(kWhitespace);
    if (first == std::string_view::npos) {
        return {};
    }
    const auto last = text.find_last_not_of(kWhitespace);
    return text.substr(first, last - first + 1);
}

[[nodiscard]] auto lower(char c) noexcept -> char
{
    if (c >= 'A' && c <= 'Z') {
        return static_cast<char>(c - 'A' + 'a');
    }
    return c;
}

[[nodiscard]] auto iequals(std::string_view a, std::string_view b) noexcept -> bool
{
    return a.size() == b.size() &&
           std::equal(a.cbegin(), a.cend(), b.cbegin(), [](char x, char y) { return lower(x) == lower(y); });
}

[[nodiscard]] auto istarts_with(std::string_view text, std::string_view prefix) noexcept -> bool
{
    return text.size() >= prefix.size() && iequals(text.substr(0, prefix.size()), prefix);
}

/**
 * @brief Parses a registry quoted string at text[0] == '"'. Only \\ and \" escapes
 * are defined by REGEDIT4; anything else is rejected.
 * Returns the unescaped string and the index just after the closing quote.
 */
[[nodiscard]] auto parse_quoted(std::string_view text, std::size_t line) -> std::pair<std::string, std::size_t>
{
    std::string result;
    std::size_t i = 1;
    while (i < text.size()) {
        const char c = text[i];
        if (c == '"') {
            return {std::move(result), i + 1};
        }
        if (c == '\\') {
            if (i + 1 >= text.size() || (text[i + 1] != '\\' && text[i + 1] != '"')) {
                throw ConfigError("invalid escape sequence in quoted string", line);
            }
            result.push_back(text[i + 1]);
            i += 2;
            continue;
        }
        result.push_back(c);
        ++i;
    }
    throw ConfigError("unterminated quoted string", line);
}

[[nodiscard]] auto parse_hex_list(std::string_view text, std::size_t line) -> std::vector<std::uint8_t>
{
    std::vector<std::uint8_t> bytes;
    text = trim(text);
    if (text.empty()) {
        return bytes;
    }

    std::size_t start = 0;
    while (true) {
        const std::size_t comma = text.find(',', start);
        const std::string_view token =
            trim(text.substr(start, comma == std::string_view::npos ? std::string_view::npos : comma - start));
        // Exactly one or two digits per byte: "123" or "" are malformed, not truncated.
        const auto value = token.size() <= kMaxByteDigits ? util::parse_unsigned(token, kHexRadix, UINT8_MAX)
                                                          : std::nullopt;
        if (!value) {
            throw ConfigError("malformed hex byte list", line);
        }
        bytes.push_back(static_cast<std::uint8_t>(*value));

        if (comma == std::string_view::npos) {
            break;
        }
        start = comma + 1;
    }
    return bytes;
}

[[nodiscard]] auto parse_dword(std::string_view text, std::size_t line) -> std::uint32_t
{
    text = trim(text);
    const auto value = text.size() <= kMaxDwordDigits ? util::parse_unsigned(text, kHexRadix, UINT32_MAX)
                                                      : std::nullopt;
    if (!value) {
        throw ConfigError("malformed dword value", line);
    }
    return static_cast<std::uint32_t>(*value);
}

[[nodiscard]] auto is_hex_value(std::string_view value_text) noexcept -> bool
{
    return istarts_with(value_text, "hex:") || istarts_with(value_text, "hex(");
}

[[nodiscard]] auto parse_value(std::string_view text, std::size_t line) -> IniValue
{
    if (!text.empty() && text.front() == '"') {
        auto [value, end] = parse_quoted(text, line);
        const std::string_view rest = trim(text.substr(end));
        if (!rest.empty() && rest.front() != ';') {
            throw ConfigError("unexpected characters after quoted value", line);
        }
        return std::move(value);
    }
    if (istarts_with(text, "hex:")) {
        return parse_hex_list(text.substr(4), line);
    }
    if (istarts_with(text, "hex(")) {
        const std::size_t close = text.find("):");
        if (close == std::string_view::npos) {
            throw ConfigError("malformed typed hex value", line);
        }
        return parse_hex_list(text.substr(close + 2), line);
    }
    if (istarts_with(text, "dword:")) {
        return parse_dword(text.substr(6), line);
    }
    // Plain INI style "key=value" (used in the [system] section).
    return std::string(text);
}

/**
 * @brief Splits "name=value" (name optionally quoted). Returns the name and the
 * offset of the value text in `line_text`.
 */
[[nodiscard]] auto parse_name(std::string_view line_text, std::size_t line) -> std::pair<std::string, std::size_t>
{
    std::string name;
    std::size_t pos = 0;
    if (line_text.front() == '"') {
        auto [quoted, end] = parse_quoted(line_text, line);
        name = std::move(quoted);
        pos = line_text.find_first_not_of(kWhitespace, end);
        if (pos == std::string_view::npos || line_text[pos] != '=') {
            throw ConfigError("expected '=' after value name", line);
        }
    }
    else {
        pos = line_text.find('=');
        if (pos == std::string_view::npos) {
            throw ConfigError("expected 'name=value'", line);
        }
        name = std::string(trim(line_text.substr(0, pos)));
        if (name.find('"') != std::string::npos) {
            throw ConfigError("malformed value name", line);
        }
    }
    if (name.empty()) {
        throw ConfigError("empty value name", line);
    }
    return {std::move(name), pos + 1};
}

/** @brief Physical lines of the input with 1-based numbers. */
class LineReader {
public:
    explicit LineReader(std::string_view text) noexcept : text_(text) {}

    [[nodiscard]] auto next(std::string_view& line) -> bool
    {
        if (pos_ > text_.size()) {
            return false;
        }
        const std::size_t end = text_.find('\n', pos_);
        line = text_.substr(pos_, end == std::string_view::npos ? std::string_view::npos : end - pos_);
        pos_ = end == std::string_view::npos ? text_.size() + 1 : end + 1;
        ++number_;
        return true;
    }

    [[nodiscard]] auto number() const noexcept -> std::size_t { return number_; }

private:
    std::string_view text_;
    std::size_t pos_{0};
    std::size_t number_{0};
};

}  // namespace

auto to_lower_ascii(std::string_view text) -> std::string
{
    std::string result(text);
    std::transform(result.begin(), result.end(), result.begin(), lower);
    return result;
}

auto IniSection::find(std::string_view name) const -> const IniValue*
{
    const auto it = std::find_if(entries_.cbegin(), entries_.cend(),
                                 [name](const IniEntry& e) { return iequals(e.name, name); });
    return it == entries_.cend() ? nullptr : &it->value;
}

void IniSection::set(IniEntry entry)
{
    const auto it = std::find_if(entries_.begin(), entries_.end(),
                                 [&entry](const IniEntry& e) { return iequals(e.name, entry.name); });
    if (it != entries_.end()) {
        *it = std::move(entry);
    }
    else {
        entries_.push_back(std::move(entry));
    }
}

auto RegistryIni::section_for(const std::string& name) -> IniSection&
{
    const std::string key = to_lower_ascii(name);
    const auto it = index_.find(key);
    if (it != index_.end()) {
        return sections_[it->second];
    }
    index_.emplace(key, sections_.size());
    sections_.emplace_back(name);
    return sections_.back();
}

auto RegistryIni::find_section(std::string_view name) const -> const IniSection*
{
    const auto it = index_.find(to_lower_ascii(name));
    return it == index_.end() ? nullptr : &sections_[it->second];
}

auto RegistryIni::parse(std::string_view text) -> RegistryIni
{
    if (text.size() > kMaxInputSize) {
        throw ConfigError("input exceeds size limit");
    }
    if (text.size() >= 2 && static_cast<unsigned char>(text[0]) == 0xFFU &&
        static_cast<unsigned char>(text[1]) == 0xFEU) {
        throw ConfigError("UTF-16 input is not supported");
    }
    if (text.find('\0') != std::string_view::npos) {
        throw ConfigError("input contains NUL characters");
    }
    constexpr std::string_view kUtf8Bom = "\xEF\xBB\xBF";
    if (text.substr(0, kUtf8Bom.size()) == kUtf8Bom) {
        text.remove_prefix(kUtf8Bom.size());
    }

    RegistryIni ini;
    IniSection* current = nullptr;
    bool seen_content = false;
    LineReader reader(text);
    std::string_view physical;

    while (reader.next(physical)) {
        const std::size_t line_no = reader.number();
        const std::string_view line = trim(physical);
        if (line.empty() || line.front() == ';') {
            continue;
        }

        if (!seen_content) {
            seen_content = true;
            if (line == "REGEDIT4" || istarts_with(line, "Windows Registry Editor")) {
                continue;
            }
        }

        if (line.front() == '[') {
            if (line.back() != ']') {
                throw ConfigError("malformed section header", line_no);
            }
            const std::string_view name = trim(line.substr(1, line.size() - 2));
            if (name.empty()) {
                throw ConfigError("empty section name", line_no);
            }
            if (name.front() == '-') {
                throw ConfigError("registry delete sections are not supported", line_no);
            }
            current = &ini.section_for(std::string(name));
            continue;
        }

        if (current == nullptr) {
            throw ConfigError("value outside of a section", line_no);
        }

        auto [name, value_pos] = parse_name(line, line_no);

        // Hex values may continue on the next line with a trailing backslash.
        std::string logical(line);
        if (is_hex_value(trim(std::string_view(logical).substr(value_pos)))) {
            while (!logical.empty() && logical.back() == '\\') {
                logical.pop_back();
                std::string_view continuation;
                if (!reader.next(continuation)) {
                    throw ConfigError("unexpected end of input after line continuation", line_no);
                }
                logical.append(trim(continuation));
                if (logical.size() > kMaxLogicalLineLength) {
                    throw ConfigError("logical line exceeds length limit", line_no);
                }
            }
        }

        current->set(IniEntry{std::move(name),
                              parse_value(trim(std::string_view(logical).substr(value_pos)), line_no), line_no});
    }
    return ini;
}

auto RegistryIni::load(const std::filesystem::path& path) -> RegistryIni
{
    std::error_code ec;
    if (!std::filesystem::is_regular_file(path, ec)) {
        throw ConfigError("not a regular file: " + path.string());
    }
    const auto size = std::filesystem::file_size(path, ec);
    if (ec) {
        throw ConfigError("cannot determine size of " + path.string() + ": " + ec.message());
    }
    if (size > kMaxInputSize) {
        throw ConfigError("file exceeds size limit: " + path.string());
    }

    std::ifstream stream(path, std::ios::binary);
    if (!stream) {
        throw ConfigError("cannot open " + path.string());
    }
    // Bounded read: the file may have grown since the size check (TOCTOU), so
    // never read more than the limit + 1 byte; parse() rejects oversize input.
    std::string content(kMaxInputSize + 1, '\0');
    stream.read(content.data(), static_cast<std::streamsize>(content.size()));
    if (stream.bad()) {
        throw ConfigError("read error on " + path.string());
    }
    content.resize(static_cast<std::size_t>(stream.gcount()));
    return parse(content);
}

}  // namespace scan135::config
