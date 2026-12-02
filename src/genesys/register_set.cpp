#include "scan135/genesys/register_set.hpp"

#include <stdexcept>
#include <string>

namespace scan135::genesys {

namespace {

void check_range(std::size_t first, std::size_t count)
{
    if (count == 0 || first > kMaxRegisterAddress || count - 1 > kMaxRegisterAddress - first) {
        throw std::out_of_range("register range out of bounds: first=" + std::to_string(first) +
                                " count=" + std::to_string(count));
    }
}

}  // namespace

void RegisterSet::set(std::uint16_t address, std::uint8_t value)
{
    check_range(address, 1);
    values_[address] = value;
}

void RegisterSet::set_masked(std::uint16_t address, std::uint8_t value, std::uint8_t mask)
{
    check_range(address, 1);
    const unsigned current = values_.count(address) != 0U ? values_[address] : 0U;
    const unsigned updated = (current & ~static_cast<unsigned>(mask)) | (static_cast<unsigned>(value) & mask);
    values_[address] = static_cast<std::uint8_t>(updated);
}

void RegisterSet::set_multi(std::uint16_t first, const std::vector<std::uint8_t>& bytes)
{
    check_range(first, bytes.size());
    std::uint16_t address = first;
    for (const std::uint8_t byte : bytes) {
        values_[address] = byte;
        ++address;
    }
}

auto RegisterSet::get(std::uint16_t address) const -> std::optional<std::uint8_t>
{
    const auto it = values_.find(address);
    if (it == values_.end()) {
        return std::nullopt;
    }
    return it->second;
}

void RegisterSet::merge(const RegisterSet& other)
{
    for (const auto& [address, value] : other.values_) {
        values_[address] = value;
    }
}

auto RegisterSet::to_writes() const -> std::vector<RegisterWrite>
{
    std::vector<RegisterWrite> writes;
    writes.reserve(values_.size());
    for (const auto& [address, value] : values_) {
        writes.push_back(RegisterWrite{address, value});
    }
    return writes;
}

}  // namespace scan135::genesys
