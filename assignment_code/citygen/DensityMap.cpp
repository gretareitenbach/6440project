#include "DensityMap.hpp"

#include <cmath>

#include "Random.hpp"

namespace GLOO {
void DensityMap::Generate(unsigned int seed, float city_radius) {
  seed_ = seed;
  city_radius_ = city_radius;
  centers_.clear();
  Random rng(seed * 7919u + 13u);

  // The main downtown sits near the origin, where road growth starts.
  centers_.push_back({glm::vec2(rng.Uniform(-0.1f, 0.1f),
                                rng.Uniform(-0.1f, 0.1f)) * city_radius,
                      0.38f * city_radius, 1.0f});
  // A few smaller satellite towns.
  int satellites = 2 + (int)(rng.Uniform() * 3.0f);
  for (int i = 0; i < satellites; i++) {
    float angle = rng.Uniform(0.0f, 6.2831853f);
    float dist = rng.Uniform(0.35f, 0.75f) * city_radius;
    centers_.push_back({dist * glm::vec2(std::cos(angle), std::sin(angle)),
                        rng.Uniform(0.12f, 0.22f) * city_radius,
                        rng.Uniform(0.45f, 0.8f)});
  }
}

float DensityMap::ValueNoise(const glm::vec2& p) const {
  // Bilinear interpolation of random lattice values with smoothstep weights.
  glm::vec2 f = glm::floor(p);
  glm::vec2 t = p - f;
  t = t * t * (3.0f - 2.0f * t);
  int x = (int)f.x, y = (int)f.y;
  float v00 = HashToUnit(x, y, seed_);
  float v10 = HashToUnit(x + 1, y, seed_);
  float v01 = HashToUnit(x, y + 1, seed_);
  float v11 = HashToUnit(x + 1, y + 1, seed_);
  return glm::mix(glm::mix(v00, v10, t.x), glm::mix(v01, v11, t.x), t.y);
}

float DensityMap::Sample(const glm::vec2& p) const {
  float value = 0.0f;
  for (const Center& c : centers_) {
    glm::vec2 d = p - c.position;
    value += c.weight * std::exp(-glm::dot(d, d) / (2.0f * c.sigma * c.sigma));
  }

  // Two octaves of noise so density is not perfectly radial.
  glm::vec2 q = p / (0.18f * city_radius_);
  float noise = 0.65f * ValueNoise(q) + 0.35f * ValueNoise(2.1f * q + 17.0f);
  value = value * (0.75f + 0.5f * noise) + 0.08f * noise;

  // Fade out toward the edge of the city square.
  float edge = std::fmax(std::fabs(p.x), std::fabs(p.y)) / city_radius_;
  value *= glm::clamp((1.05f - edge) * 4.0f, 0.0f, 1.0f);
  return glm::clamp(value, 0.0f, 1.0f);
}
}  // namespace GLOO
