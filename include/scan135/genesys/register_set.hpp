#ifndef SCAN135_GENESYS_REGISTER_SET_HPP
#define SCAN135_GENESYS_REGISTER_SET_HPP

#include "scan135/genesys/protocol.hpp"

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <vector>

namespace scan135::genesys {

/// Value semantic model of the ASIC register file (0x000-0x1FF).
///
/// Holds only registers that were explicitly set. Throws std::out_of_range
/// for addresses beyond kMaxRegisterAddress.
class RegisterSet {
public:
    void set(std::uint16_t address, std::uint8_t value);

    /// Changes only the bits selected by `mask`; unset registers start at 0.
    void set_masked(std::uint16_t address, std::uint8_t value, std::uint8_t mask);

    /// Sets consecutive registers starting at `first`. Genesys multi-byte
    /// registers are big endian: bytes[0] goes to `first`.
    void set_multi(std::uint16_t first, const std::vector<std::uint8_t>& bytes);

    [[nodiscard]] std::optional<std::uint8_t> get(std::uint16_t address) const;

    /// Copies all registers of `other` into this set, overriding existing ones.
    void merge(const RegisterSet& other);

    /// All registers, sorted by address.
    [[nodiscard]] std::vector<RegisterWrite> to_writes() const;

    [[nodiscard]] std::size_t size() const noexcept { return values_.size(); }
    [[nodiscard]] bool empty() const noexcept { return values_.empty(); }

    friend bool operator==(const RegisterSet& a, const RegisterSet& b) { return a.values_ == b.values_; }
    friend bool operator!=(const RegisterSet& a, const RegisterSet& b) { return !(a == b); }

private:
    std::map<std::uint16_t, std::uint8_t> values_;
};

}  // namespace scan135::genesys

#endif  // SCAN135_GENESYS_REGISTER_SET_HPP
