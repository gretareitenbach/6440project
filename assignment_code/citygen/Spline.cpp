#include "Spline.hpp"

#include <algorithm>
#include <cmath>

namespace GLOO {
namespace Spline {
namespace {
float KnotStep(const glm::vec3& a, const glm::vec3& b) {
  // alpha = 0.5 (centripetal); epsilon keeps coincident points finite.
  return std::max(std::sqrt(glm::length(b - a)), 1e-4f);
}
}  // namespace

glm::vec3 CentripetalCatmullRom(const glm::vec3& p0,
                                const glm::vec3& p1,
                                const glm::vec3& p2,
                                const glm::vec3& p3,
                                float s) {
  float t0 = 0.0f;
  float t1 = t0 + KnotStep(p0, p1);
  float t2 = t1 + KnotStep(p1, p2);
  float t3 = t2 + KnotStep(p2, p3);
  float t = t1 + s * (t2 - t1);

  // Barry-Goldman pyramid: repeated linear interpolation (like de Casteljau
  // for Bezier curves, but with non-uniform knots).
  glm::vec3 a1 = (t1 - t) / (t1 - t0) * p0 + (t - t0) / (t1 - t0) * p1;
  glm::vec3 a2 = (t2 - t) / (t2 - t1) * p1 + (t - t1) / (t2 - t1) * p2;
  glm::vec3 a3 = (t3 - t) / (t3 - t2) * p2 + (t - t2) / (t3 - t2) * p3;
  glm::vec3 b1 = (t2 - t) / (t2 - t0) * a1 + (t - t0) / (t2 - t0) * a2;
  glm::vec3 b2 = (t3 - t) / (t3 - t1) * a2 + (t - t1) / (t3 - t1) * a3;
  return (t2 - t) / (t2 - t1) * b1 + (t - t1) / (t2 - t1) * b2;
}

std::vector<glm::vec3> Sample(const std::vector<glm::vec3>& points,
                              bool closed,
                              int samples_per_span) {
  std::vector<glm::vec3> out;
  size_t n = points.size();
  if (n < 3) {
    return points;  // a single straight span stays straight
  }
  auto at = [&](long i) -> glm::vec3 {
    if (closed) {
      return points[(size_t)((i % (long)n + (long)n) % (long)n)];
    }
    if (i < 0)
      return 2.0f * points[0] - points[1];
    if (i >= (long)n)
      return 2.0f * points[n - 1] - points[n - 2];
    return points[(size_t)i];
  };
  long spans = closed ? (long)n : (long)n - 1;
  for (long i = 0; i < spans; i++) {
    for (int k = 0; k < samples_per_span; k++) {
      float s = (float)k / samples_per_span;
      out.push_back(
          CentripetalCatmullRom(at(i - 1), at(i), at(i + 1), at(i + 2), s));
    }
  }
  out.push_back(closed ? points[0] : points[n - 1]);
  return out;
}

void ArcLengthSpline::Build(const std::vector<glm::vec3>& control_points,
                            bool closed,
                            int samples_per_span) {
  closed_ = closed;
  samples_ = Sample(control_points, closed, samples_per_span);
  cumulative_.assign(samples_.size(), 0.0f);
  for (size_t i = 1; i < samples_.size(); i++) {
    cumulative_[i] =
        cumulative_[i - 1] + glm::length(samples_[i] - samples_[i - 1]);
  }
}

glm::vec3 ArcLengthSpline::Evaluate(float u) const {
  if (samples_.empty()) {
    return glm::vec3(0.0f);
  }
  if (closed_) {
    u = u - std::floor(u);
  } else {
    u = glm::clamp(u, 0.0f, 1.0f);
  }
  float target = u * GetLength();
  // Binary search for the sample interval containing this arc length.
  size_t idx = (size_t)(std::upper_bound(cumulative_.begin(), cumulative_.end(),
                                         target) -
                        cumulative_.begin());
  if (idx == 0)
    return samples_.front();
  if (idx >= samples_.size())
    return samples_.back();
  float seg = cumulative_[idx] - cumulative_[idx - 1];
  float f = seg > 1e-6f ? (target - cumulative_[idx - 1]) / seg : 0.0f;
  return glm::mix(samples_[idx - 1], samples_[idx], f);
}
}  // namespace Spline
}  // namespace GLOO
