#ifndef CITY_GEN_APP_H_
#define CITY_GEN_APP_H_

#include <string>

#include "gloo/Application.hpp"

#include "CityParams.hpp"

namespace GLOO {
class CityNode;
class SunNode;

class CityGenApp : public Application {
 public:
  CityGenApp(const std::string& app_name, glm::ivec2 window_size);
  void SetupScene() override;

 protected:
  void DrawGUI() override;

 private:
  void Regenerate();
  void RunBenchmark();
  void HandleHideKey();

  CityParams params_;
  CityNode* city_node_;
  SunNode* sun_node_;

  bool live_update_;
  bool show_gui_;
  float sun_azimuth_;
  float sun_elevation_;
  std::string benchmark_text_;
};
}  // namespace GLOO

#endif
