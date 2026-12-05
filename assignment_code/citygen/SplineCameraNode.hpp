#ifndef CITY_SPLINE_CAMERA_NODE_H_
#define CITY_SPLINE_CAMERA_NODE_H_

#include "gloo/SceneNode.hpp"

#include "Spline.hpp"

namespace GLOO {
// Camera that flies along a closed Catmull-Rom path over the city, at
// constant speed (arc-length parameterized), always looking a little ahead
// of itself and down toward the city.
class SplineCameraNode : public SceneNode {
 public:
  SplineCameraNode();

  // Builds the flight path for a city of the given radius whose tallest
  // buildings are about `max_building_height` high.
  void BuildPath(float city_radius, float max_building_height);

  void Update(double delta_time) override;

  // Seconds for one full loop.
  void SetDuration(float seconds) {
    duration_ = seconds;
  }
  float GetDuration() const {
    return duration_;
  }
  void SetPlaying(bool playing) {
    playing_ = playing;
  }
  // Jump to a point on the loop (u in [0, 1)); used for frame-exact recording.
  void SetProgress(float u);
  float GetProgress() const {
    return u_;
  }

 private:
  void UpdateView();

  Spline::ArcLengthSpline position_path_;
  Spline::ArcLengthSpline target_path_;
  float u_;
  float duration_;
  bool playing_;
};
}  // namespace GLOO

#endif
