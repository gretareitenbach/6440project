#ifndef CITY_GEN_APP_H_
#define CITY_GEN_APP_H_

#include <string>

#include "gloo/Application.hpp"

#include "CityParams.hpp"

namespace GLOO {
class CityNode;
class SunNode;
class SplineCameraNode;
class CameraComponent;

class CityGenApp : public Application {
 public:
  CityGenApp(const std::string& app_name, glm::ivec2 window_size);
  void SetupScene() override;

 protected:
  void DrawGUI() override;
  void AfterRender() override;

 private:
  void Regenerate();
  void RunBenchmark();
  void HandleHideKey();
  void HandleFlythroughKey();
  void SetFlythrough(bool on);
  void StartRecording();

  CityParams params_;
  CityNode* city_node_;
  SunNode* sun_node_;

  bool live_update_;
  bool show_gui_;
  float sun_azimuth_;
  float sun_elevation_;
  std::string benchmark_text_;

  // Cameras: interactive orbit camera and the spline flythrough.
  CameraComponent* orbit_camera_;
  SplineCameraNode* fly_camera_;
  bool flythrough_;

  // Flythrough recording: one PNG per frame at a fixed frame rate.
  bool recording_;
  int record_fps_;
  int record_frame_;
  int record_total_;
  std::string record_dir_;
  std::string record_message_;
};
}  // namespace GLOO

#endif
