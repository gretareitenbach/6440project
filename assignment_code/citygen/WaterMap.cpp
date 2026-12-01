#include "WaterMap.hpp"

#include <cmath>

#include "Random.hpp"

namespace GLOO {
void WaterMap::Generate(unsigned int seed, float city_radius, bool enabled) {
  centerline_.clear();
  if (!enabled) {
    return;
  }
  Random rng(seed * 104729u + 7u);
  half_width_ = 0.045f * city_radius;

  // A river that crosses the whole city, off-center so downtown stays dry.
  float side = rng.Chance(0.5f) ? 1.0f : -1.0f;
  float offset = side * rng.Uniform(0.22f, 0.38f) * city_radius;
  float amp1 = rng.Uniform(0.05f, 0.10f) * city_radius;
  float amp2 = rng.Uniform(0.02f, 0.04f) * city_radius;
  float phase1 = rng.Uniform(0.0f, 6.2831853f);
  float phase2 = rng.Uniform(0.0f, 6.2831853f);
  bool horizontal = rng.Chance(0.5f);

  const int kSamples = 80;
  float extent = 1.3f * city_radius;
  for (int i = 0; i <= kSamples; i++) {
    float s = -extent + 2.0f * extent * i / kSamples;
    float w = offset + amp1 * std::sin(s / city_radius * 3.0f + phase1) +
              amp2 * std::sin(s / city_radius * 7.0f + phase2);
    centerline_.push_back(horizontal ? glm::vec2(s, w) : glm::vec2(w, s));
  }
}

bool WaterMap::SegmentTouches(const glm::vec2& a,
                              const glm::vec2& b,
                              float margin) const {
  for (size_t i = 0; i + 1 < centerline_.size(); i++) {
    if (Geometry2D::SegmentSegmentDistance(a, b, centerline_[i],
                                           centerline_[i + 1]) <
        half_width_ + margin) {
      return true;
    }
  }
  return false;
}

bool WaterMap::PointTouches(const glm::vec2& p, float margin) const {
  for (size_t i = 0; i + 1 < centerline_.size(); i++) {
    if (Geometry2D::PointSegmentDistance(p, centerline_[i], centerline_[i + 1]) <
        half_width_ + margin) {
      return true;
    }
  }
  return false;
}

bool WaterMap::RectTouches(const Geometry2D::OrientedRect& r,
                           float margin) const {
  for (size_t i = 0; i + 1 < centerline_.size(); i++) {
    if (Geometry2D::RectSegmentDistance(r, centerline_[i],
                                        centerline_[i + 1]) <
        half_width_ + margin) {
      return true;
    }
  }
  return false;
}
}  // namespace GLOO
