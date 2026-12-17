// Altitude from pressure, International Standard Atmosphere, troposphere.
#pragma once

#include <cmath>

namespace fc {

inline float pressure_to_altitude(float pa) {
    return 44330.77F * (1.0F - std::pow(pa / 101325.0F, 0.190263F));
}

inline float altitude_to_pressure(float m) {
    return 101325.0F * std::pow(1.0F - m / 44330.77F, 5.255877F);
}

}  // namespace fc
