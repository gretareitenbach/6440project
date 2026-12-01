#ifndef CITY_GEOMETRY_2D_H_
#define CITY_GEOMETRY_2D_H_

#include <vector>

#include <glm/glm.hpp>

// 2D helpers on the ground plane. A glm::vec2 (x, y) here means world (x, z).
namespace GLOO {
namespace Geometry2D {
float Cross(const glm::vec2& a, const glm::vec2& b);

// Perpendicular (rotated +90 degrees).
glm::vec2 Perp(const glm::vec2& v);

glm::vec2 Rotate(const glm::vec2& v, float radians);

// Proper intersection of segments [p, p2] and [q, q2]. On success returns
// true and the parameters t (along p) and u (along q), both in [0, 1].
bool SegmentIntersection(const glm::vec2& p,
                         const glm::vec2& p2,
                         const glm::vec2& q,
                         const glm::vec2& q2,
                         float& t,
                         float& u);

// Closest point on segment [a, b] to p, and its parameter t in [0, 1].
glm::vec2 ClosestPointOnSegment(const glm::vec2& p,
                                const glm::vec2& a,
                                const glm::vec2& b,
                                float* t_out = nullptr);

float PointSegmentDistance(const glm::vec2& p,
                           const glm::vec2& a,
                           const glm::vec2& b);

float SegmentSegmentDistance(const glm::vec2& a,
                             const glm::vec2& b,
                             const glm::vec2& c,
                             const glm::vec2& d);

// Unsigned angle in [0, pi] between two direction vectors.
float AngleBetween(const glm::vec2& u, const glm::vec2& v);

// Oriented rectangle (building footprint / lot).
struct OrientedRect {
  glm::vec2 center;
  glm::vec2 axis;      // unit vector along "width"
  float half_width;    // along axis
  float half_depth;    // along Perp(axis)

  void GetCorners(glm::vec2 corners[4]) const;
};

bool PointInRect(const glm::vec2& p, const OrientedRect& r);

// Separating-axis test between two oriented rectangles.
bool RectsOverlap(const OrientedRect& a, const OrientedRect& b);

// Distance from a rectangle to a segment (0 if they touch or overlap).
float RectSegmentDistance(const OrientedRect& r,
                          const glm::vec2& a,
                          const glm::vec2& b);
}  // namespace Geometry2D
}  // namespace GLOO

#endif
