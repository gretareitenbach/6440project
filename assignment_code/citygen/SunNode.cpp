#include "SunNode.hpp"

#include <cmath>

#include <glm/gtc/matrix_transform.hpp>

#include "gloo/components/LightComponent.hpp"
#include "gloo/utils.hpp"

namespace GLOO {
SunNode::SunNode() {
  light_ = std::make_shared<DirectionalLight>();
  light_->SetDiffuseColor(glm::vec3(0.85f, 0.82f, 0.75f));
  light_->SetSpecularColor(glm::vec3(0.8f, 0.8f, 0.8f));
  CreateComponent<LightComponent>(light_);
  SetAngles(35.0f, 50.0f);
}

void SunNode::SetAngles(float azimuth_deg, float elevation_deg) {
  float az = ToRadian(azimuth_deg);
  float el = ToRadian(elevation_deg);
  glm::vec3 to_sun(std::cos(el) * std::cos(az), std::sin(el),
                   std::cos(el) * std::sin(az));
  light_->SetDirection(-to_sun);

  // Same construction as SunNode::UpdateSun in assignment 5: place the light
  // "camera" far along the sun direction, looking at the origin.
  glm::vec3 eye = 60.0f * to_sun;
  glm::vec3 up = glm::cross(-to_sun, glm::vec3(0.0f, 0.0f, 1.0f));
  up = glm::length(up) < 1e-3f ? glm::vec3(1.0f, 0.0f, 0.0f)
                               : glm::normalize(up);
  glm::mat4 sun_view = glm::lookAt(eye, glm::vec3(0.0f), up);
  GetTransform().SetMatrix4x4(glm::inverse(sun_view));
}
}  // namespace GLOO
