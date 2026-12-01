#ifndef CITY_SUN_NODE_H_
#define CITY_SUN_NODE_H_

#include "gloo/SceneNode.hpp"

#include "gloo/lights/DirectionalLight.hpp"

namespace GLOO {
// Directional "sun" light that casts shadows (shadow mapping from
// assignment 5). Its node transform is the light's camera for the shadow
// pass, so it must look at the city center from the sun's direction.
class SunNode : public SceneNode {
 public:
  SunNode();

  // Angles in degrees. Azimuth is measured around +y, elevation above the
  // horizon.
  void SetAngles(float azimuth_deg, float elevation_deg);

 private:
  std::shared_ptr<DirectionalLight> light_;
};
}  // namespace GLOO

#endif
