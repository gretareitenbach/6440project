#ifndef CITY_RANDOM_H_
#define CITY_RANDOM_H_

#include <cstdint>

namespace GLOO {
// Small deterministic RNG (SplitMix64). We avoid std::uniform_*_distribution
// because its output differs between compilers (MSVC vs. clang vs. gcc), and
// we want the same seed to give the same city on every partner's laptop.
class Random {
 public:
  explicit Random(uint64_t seed = 1) : state_(seed * 0x9E3779B97F4A7C15ull + 1) {
  }

  uint64_t NextU64() {
    uint64_t z = (state_ += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
  }

  // Uniform float in [0, 1).
  float Uniform() {
    return (float)(NextU64() >> 40) * (1.0f / 16777216.0f);
  }

  // Uniform float in [lo, hi).
  float Uniform(float lo, float hi) {
    return lo + (hi - lo) * Uniform();
  }

  bool Chance(float p) {
    return Uniform() < p;
  }

 private:
  uint64_t state_;
};

// Stateless hash of an integer lattice point to [0, 1); used by value noise.
inline float HashToUnit(int x, int y, uint64_t seed) {
  uint64_t h = seed * 0x9E3779B97F4A7C15ull;
  h ^= (uint64_t)(uint32_t)x * 0xC2B2AE3D27D4EB4Full;
  h ^= (uint64_t)(uint32_t)y * 0x165667B19E3779F9ull;
  h = (h ^ (h >> 33)) * 0xFF51AFD7ED558CCDull;
  h = (h ^ (h >> 33)) * 0xC4CEB9FE1A85EC53ull;
  h ^= h >> 33;
  return (float)(h >> 40) * (1.0f / 16777216.0f);
}
}  // namespace GLOO

#endif
