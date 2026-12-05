#include "SplineCameraNode.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <glm/gtc/matrix_transform.hpp>

#include "gloo/components/CameraComponent.hpp"
#include "gloo/InputManager.hpp"
#include "gloo/utils.hpp"

namespace GLOO {
SplineCameraNode::SplineCameraNode()
    : u_(0.0f), duration_(30.0f), playing_(true) {
  AddComponent(make_unique<CameraComponent>(50.0f, 1.6f, 0.1f, 500.0f));
  BuildPath(24.0f, 4.5f);
}

void SplineCameraNode::BuildPath(float R, float max_building_height) {
  // Control points (x, y, z), as fractions of the city radius / heights.
  // The loop starts high over the south edge, sweeps around the east side,
  // drops low over the river and across downtown, then climbs back out.
  float low = std::max(1.2f * max_building_height + 2.0f, 5.0f);
  float high = 0.55f * R;
  struct Key {
    float x, y, z;  // x, z in units of R; y as a blend between low and high
  };
  const Key keys[] = {
      {0.00f, 1.00f, 1.15f},  {0.75f, 0.80f, 0.85f}, {1.00f, 0.50f, 0.05f},
      {0.65f, 0.20f, -0.65f}, {0.05f, 0.00f, -0.55f}, {-0.25f, 0.00f, 0.00f},
      {-0.05f, 0.05f, 0.45f}, {-0.70f, 0.35f, 0.55f}, {-0.95f, 0.70f, -0.10f},
      {-0.70f, 0.95f, -0.85f}, {-0.10f, 1.00f, -1.10f}, {-0.30f, 1.10f, 0.40f},
  };
  std::vector<glm::vec3> pos, target;
  int n = (int)(sizeof(keys) / sizeof(keys[0]));
  for (int i = 0; i < n; i++) {
    glm::vec3 p(keys[i].x * R, low + keys[i].y * (high - low), keys[i].z * R);
    pos.push_back(p);
  }
  // Look-at targets: on the ground, pulled from below the camera toward the
  // city center, so the city stays in frame without the camera spinning.
  for (int i = 0; i < n; i++) {
    const glm::vec3& next = pos[(i + 1) % n];
    glm::vec3 ahead(next.x, 0.0f, next.z);
    target.push_back(glm::mix(ahead, glm::vec3(0.0f), 0.45f));
  }
  position_path_.Build(pos, true);
  target_path_.Build(target, true);
  UpdateView();
}

void SplineCameraNode::SetProgress(float u) {
  u_ = u - std::floor(u);
  UpdateView();
}

void SplineCameraNode::Update(double delta_time) {
  if (playing_ && duration_ > 0.0f) {
    u_ += (float)delta_time / duration_;
    u_ -= std::floor(u_);
  }
  UpdateView();
}

void SplineCameraNode::UpdateView() {
  glm::ivec2 size = InputManager::GetInstance().GetWindowSize();
  CameraComponent* camera = GetComponentPtr<CameraComponent>();
  if (size.x > 0 && size.y > 0) {
    camera->SetAspectRatio((float)size.x / (float)size.y);
  }

  glm::vec3 eye = position_path_.Evaluate(u_);
  glm::vec3 look = target_path_.Evaluate(u_);
  // The node's position is the eye, so Phong specular highlights are right.
  GetTransform().SetPosition(eye);
  camera->SetViewMatrix(make_unique<glm::mat4>(
      glm::lookAt(eye, look, glm::vec3(0.0f, 1.0f, 0.0f))));
}
}  // namespace GLOO
