// The little maths the core needs, without pulling in <cmath>.
#pragma once

namespace fc {

// Newton iteration. Good for the small positive values used here.
inline float sqrt_newton(float x) {
    if (x <= 0.0F) return 1e-6F;
    float r = x > 1.0F ? x : 1.0F;
    for (int i = 0; i < 24; ++i) r = 0.5F * (r + x / r);
    return r;
}

}  // namespace fc
