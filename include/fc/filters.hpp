// Fixed-size building blocks. No heap, no exceptions.
#pragma once

#include <cstddef>

namespace fc {

// Median of the last N samples. Removes spikes shorter than N/2 samples.
template <std::size_t N>
class Median {
    static_assert(N % 2 == 1, "window must be odd");

  public:
    float push(float x) {
        if (count_ == 0) {
            for (float& v : ring_) v = x;
        }
        ring_[next_] = x;
        next_ = (next_ + 1) % N;
        if (count_ < N) ++count_;

        float sorted[N];
        for (std::size_t i = 0; i < N; ++i) {
            const float v = ring_[i];
            std::size_t j = i;
            for (; j > 0 && sorted[j - 1] > v; --j) sorted[j] = sorted[j - 1];
            sorted[j] = v;
        }
        return sorted[N / 2];
    }

  private:
    float ring_[N] = {};
    std::size_t next_ = 0;
    std::size_t count_ = 0;
};

// True once a condition has held without a break for the given time.
class Debounce {
  public:
    bool update(bool condition, float t_s, float hold_s) {
        if (!condition) {
            active_ = false;
            return false;
        }
        if (!active_) {
            active_ = true;
            since_ = t_s;
        }
        return t_s - since_ >= hold_s;
    }
    void reset() { active_ = false; }

  private:
    bool active_ = false;
    float since_ = 0.0F;
};

}  // namespace fc
