#ifndef CITY_SPLINE_H_
#define CITY_SPLINE_H_

#include <vector>

#include <glm/glm.hpp>

namespace GLOO {
// Catmull-Rom splines (interpolating cubic splines; see the splines lecture).
// We use the *centripetal* parameterization (knot spacing = sqrt of the
// distance between control points), which never forms cusps or loops even
// when neighboring control points are spaced unevenly -- e.g. a short "cut"
// road segment next to a long one.
namespace Spline {
// Point on the span between p1 and p2, for s in [0, 1].
glm::vec3 CentripetalCatmullRom(const glm::vec3& p0,
                                const glm::vec3& p1,
                                const glm::vec3& p2,
                                const glm::vec3& p3,
                                float s);

// Densely samples a spline through all `points`. Open curves get phantom
// end points (reflections), so the curve still starts/ends exactly at the
// first/last point. Closed curves wrap around.
std::vector<glm::vec3> Sample(const std::vector<glm::vec3>& points,
                              bool closed,
                              int samples_per_span);

// A closed spline re-parameterized by arc length, so evaluating at evenly
// spaced u gives constant speed (important for a smooth camera flythrough).
class ArcLengthSpline {
 public:
  void Build(const std::vector<glm::vec3>& control_points, bool closed,
             int samples_per_span = 64);
  // u in [0, 1] covers the whole curve (wraps for closed curves).
  glm::vec3 Evaluate(float u) const;
  float GetLength() const {
    return cumulative_.empty() ? 0.0f : cumulative_.back();
  }

 private:
  std::vector<glm::vec3> samples_;
  std::vector<float> cumulative_;
  bool closed_ = true;
};
}  // namespace Spline
}  // namespace GLOO

#endif
