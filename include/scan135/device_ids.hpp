#ifndef SCAN135_DEVICE_IDS_HPP
#define SCAN135_DEVICE_IDS_HPP

#include <cstdint>

/** @file
 *  @brief USB ids of the scanner. */

namespace scan135 {

inline constexpr std::uint16_t kPlustekVendorId = 0x07b3;        ///< USB vendor id of Plustek
inline constexpr std::uint16_t kOpticFilm135iProductId = 0x1436; ///< USB product id of the OpticFilm 135i

}  // namespace scan135

#endif  // SCAN135_DEVICE_IDS_HPP
