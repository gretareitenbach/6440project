#ifndef CITY_WATER_MAP_H_
#define CITY_WATER_MAP_H_

#include <vector>

#include <glm/glm.hpp>

#include "Geometry2D.hpp"

namespace GLOO {
// Bodies of water as a meandering river: a centerline polyline with a fixed
// half-width. Used by the "water" local constraint and by the lot placer.
class WaterMap {
 public:
  void Generate(unsigned int seed, float city_radius, bool enabled);

  bool IsEnabled() const {
    return !centerline_.empty();
  }
  // True if segment [a, b] comes within `margin` of the water.
  bool SegmentTouches(const glm::vec2& a,
                      const glm::vec2& b,
                      float margin) const;
  bool PointTouches(const glm::vec2& p, float margin) const;
  bool RectTouches(const Geometry2D::OrientedRect& r, float margin) const;

  const std::vector<glm::vec2>& GetCenterline() const {
    return centerline_;
  }
  float GetHalfWidth() const {
    return half_width_;
  }

 private:
  std::vector<glm::vec2> centerline_;
  float half_width_ = 1.0f;
};
}  // namespace GLOO

#endif
