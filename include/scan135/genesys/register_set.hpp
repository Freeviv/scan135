#ifndef SCAN135_GENESYS_REGISTER_SET_HPP
#define SCAN135_GENESYS_REGISTER_SET_HPP

#include "scan135/genesys/protocol.hpp"

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <vector>

namespace scan135::genesys {

/**
 * @brief Value semantic model of the ASIC register file (0x000-0x1FF).
 *
 * Holds only registers that were explicitly set. All functions taking an
 * address throw std::out_of_range for addresses beyond kMaxRegisterAddress.
 */
class RegisterSet {
public:
    /**
     * @brief Sets a register.
     * @param address 0x000-0x1FF.
     * @param value The new value.
     */
    void set(std::uint16_t address, std::uint8_t value);

    /**
     * @brief Changes only the bits selected by @p mask; unset registers start at 0.
     * @param address 0x000-0x1FF.
     * @param value Bits to set (only those in @p mask are used).
     * @param mask Bits to change.
     */
    void set_masked(std::uint16_t address, std::uint8_t value, std::uint8_t mask);

    /**
     * @brief Sets consecutive registers starting at @p first.
     *
     * Genesys multi-byte registers are big endian: `bytes[0]` goes to @p first.
     * @param first Address of the first register.
     * @param bytes The values.
     */
    void set_multi(std::uint16_t first, const std::vector<std::uint8_t>& bytes);

    /**
     * @param address 0x000-0x1FF.
     * @return The value, std::nullopt if the register was never set.
     */
    [[nodiscard]] auto get(std::uint16_t address) const -> std::optional<std::uint8_t>;

    /**
     * @brief Copies all registers of @p other into this set, overriding existing ones.
     * @param other The registers to copy.
     */
    void merge(const RegisterSet& other);

    /** @return All registers, sorted by address. */
    [[nodiscard]] auto to_writes() const -> std::vector<RegisterWrite>;

    /** @return The number of registers set. */
    [[nodiscard]] auto size() const noexcept -> std::size_t { return values_.size(); }
    /** @return true if no register is set. */
    [[nodiscard]] auto empty() const noexcept -> bool { return values_.empty(); }

    /** @brief Equal if the same registers are set to the same values. */
    friend auto operator==(const RegisterSet& a, const RegisterSet& b) -> bool { return a.values_ == b.values_; }
    /** @brief Negation of operator==. */
    friend auto operator!=(const RegisterSet& a, const RegisterSet& b) -> bool { return !(a == b); }

private:
    std::map<std::uint16_t, std::uint8_t> values_;
};

}  // namespace scan135::genesys

#endif  // SCAN135_GENESYS_REGISTER_SET_HPP
