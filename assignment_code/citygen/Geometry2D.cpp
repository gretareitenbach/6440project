#include "Geometry2D.hpp"

#include <algorithm>
#include <cmath>

namespace GLOO {
namespace Geometry2D {
float Cross(const glm::vec2& a, const glm::vec2& b) {
  return a.x * b.y - a.y * b.x;
}

glm::vec2 Perp(const glm::vec2& v) {
  return glm::vec2(-v.y, v.x);
}

glm::vec2 Rotate(const glm::vec2& v, float radians) {
  float c = std::cos(radians), s = std::sin(radians);
  return glm::vec2(c * v.x - s * v.y, s * v.x + c * v.y);
}

bool SegmentIntersection(const glm::vec2& p,
                         const glm::vec2& p2,
                         const glm::vec2& q,
                         const glm::vec2& q2,
                         float& t,
                         float& u) {
  glm::vec2 r = p2 - p;
  glm::vec2 s = q2 - q;
  float denom = Cross(r, s);
  if (std::fabs(denom) < 1e-9f) {
    return false;  // parallel (collinear overlap is handled elsewhere)
  }
  glm::vec2 qp = q - p;
  t = Cross(qp, s) / denom;
  u = Cross(qp, r) / denom;
  return t >= 0.0f && t <= 1.0f && u >= 0.0f && u <= 1.0f;
}

glm::vec2 ClosestPointOnSegment(const glm::vec2& p,
                                const glm::vec2& a,
                                const glm::vec2& b,
                                float* t_out) {
  glm::vec2 ab = b - a;
  float len2 = glm::dot(ab, ab);
  float t = 0.0f;
  if (len2 > 1e-12f) {
    t = glm::clamp(glm::dot(p - a, ab) / len2, 0.0f, 1.0f);
  }
  if (t_out != nullptr) {
    *t_out = t;
  }
  return a + t * ab;
}

float PointSegmentDistance(const glm::vec2& p,
                           const glm::vec2& a,
                           const glm::vec2& b) {
  return glm::length(p - ClosestPointOnSegment(p, a, b));
}

float SegmentSegmentDistance(const glm::vec2& a,
                             const glm::vec2& b,
                             const glm::vec2& c,
                             const glm::vec2& d) {
  float t, u;
  if (SegmentIntersection(a, b, c, d, t, u)) {
    return 0.0f;
  }
  float d1 = PointSegmentDistance(a, c, d);
  float d2 = PointSegmentDistance(b, c, d);
  float d3 = PointSegmentDistance(c, a, b);
  float d4 = PointSegmentDistance(d, a, b);
  return std::min(std::min(d1, d2), std::min(d3, d4));
}

float AngleBetween(const glm::vec2& u, const glm::vec2& v) {
  float lu = glm::length(u), lv = glm::length(v);
  if (lu < 1e-9f || lv < 1e-9f) {
    return 0.0f;
  }
  float c = glm::clamp(glm::dot(u, v) / (lu * lv), -1.0f, 1.0f);
  return std::acos(c);
}

void OrientedRect::GetCorners(glm::vec2 corners[4]) const {
  glm::vec2 w = axis * half_width;
  glm::vec2 d = Perp(axis) * half_depth;
  corners[0] = center - w - d;
  corners[1] = center + w - d;
  corners[2] = center + w + d;
  corners[3] = center - w + d;
}

bool PointInRect(const glm::vec2& p, const OrientedRect& r) {
  glm::vec2 rel = p - r.center;
  return std::fabs(glm::dot(rel, r.axis)) <= r.half_width &&
         std::fabs(glm::dot(rel, Perp(r.axis))) <= r.half_depth;
}

namespace {
// Projection radius of a rectangle onto a unit axis.
float ProjectedRadius(const OrientedRect& r, const glm::vec2& axis) {
  return r.half_width * std::fabs(glm::dot(r.axis, axis)) +
         r.half_depth * std::fabs(glm::dot(Perp(r.axis), axis));
}
}  // namespace

bool RectsOverlap(const OrientedRect& a, const OrientedRect& b) {
  glm::vec2 axes[4] = {a.axis, Perp(a.axis), b.axis, Perp(b.axis)};
  glm::vec2 delta = b.center - a.center;
  for (int i = 0; i < 4; i++) {
    float dist = std::fabs(glm::dot(delta, axes[i]));
    if (dist > ProjectedRadius(a, axes[i]) + ProjectedRadius(b, axes[i])) {
      return false;  // found a separating axis
    }
  }
  return true;
}

float RectSegmentDistance(const OrientedRect& r,
                          const glm::vec2& a,
                          const glm::vec2& b) {
  if (PointInRect(a, r) || PointInRect(b, r)) {
    return 0.0f;
  }
  glm::vec2 c[4];
  r.GetCorners(c);
  float best = 1e30f;
  for (int i = 0; i < 4; i++) {
    best = std::min(best, SegmentSegmentDistance(a, b, c[i], c[(i + 1) % 4]));
  }
  return best;
}
}  // namespace Geometry2D
}  // namespace GLOO
