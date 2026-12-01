#include "CityGenApp.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>

#include "gloo/external.hpp"
#include "gloo/InputManager.hpp"
#include "gloo/components/CameraComponent.hpp"
#include "gloo/components/LightComponent.hpp"
#include "gloo/lights/AmbientLight.hpp"
#include "gloo/cameras/ArcBallCameraNode.hpp"
#include "gloo/utils.hpp"

#include "CityNode.hpp"
#include "SunNode.hpp"
#include "DensityMap.hpp"
#include "WaterMap.hpp"
#include "RoadNetwork.hpp"
#include "BuildingPlacer.hpp"

namespace GLOO {
CityGenApp::CityGenApp(const std::string& app_name, glm::ivec2 window_size)
    : Application(app_name, window_size),
      city_node_(nullptr),
      sun_node_(nullptr),
      live_update_(true),
      show_gui_(true),
      sun_azimuth_(35.0f),
      sun_elevation_(50.0f) {
}

void CityGenApp::SetupScene() {
  SceneNode& root = scene_->GetRootNode();

  // Camera: orbit around the city center, looking down at ~55 degrees.
  auto camera_node = make_unique<ArcBallCameraNode>(45.0f, 1.0f, 55.0f);
  camera_node->GetTransform().SetPosition(glm::vec3(0.0f));
  camera_node->GetTransform().SetRotation(glm::vec3(1.0f, 0.0f, 0.0f),
                                          ToRadian(55.0f));
  camera_node->Calibrate();
  scene_->ActivateCamera(camera_node->GetComponentPtr<CameraComponent>());
  root.AddChild(std::move(camera_node));

  // Ambient light so shadowed sides are not pitch black.
  auto ambient_light = std::make_shared<AmbientLight>();
  ambient_light->SetAmbientColor(glm::vec3(0.35f));
  auto ambient_node = make_unique<SceneNode>();
  ambient_node->CreateComponent<LightComponent>(ambient_light);
  root.AddChild(std::move(ambient_node));

  // Shadow-casting sun.
  auto sun = make_unique<SunNode>();
  sun_node_ = sun.get();
  sun_node_->SetAngles(sun_azimuth_, sun_elevation_);
  root.AddChild(std::move(sun));

  // The city itself.
  auto city = make_unique<CityNode>();
  city_node_ = city.get();
  root.AddChild(std::move(city));
  Regenerate();
}

void CityGenApp::Regenerate() {
  city_node_->Regenerate(params_);
}

void CityGenApp::HandleHideKey() {
  // 'H' toggles the panel so screenshots are clean (same pattern as the
  // C-key color toggle in assignment 0).
  static bool prev_released = true;
  if (ImGui::GetIO().WantCaptureKeyboard) {
    return;
  }
  if (InputManager::GetInstance().IsKeyPressed('H')) {
    if (prev_released) {
      show_gui_ = !show_gui_;
    }
    prev_released = false;
  } else if (InputManager::GetInstance().IsKeyReleased('H')) {
    prev_released = true;
  }
}

void CityGenApp::DrawGUI() {
  HandleHideKey();
  if (!show_gui_) {
    return;
  }

  bool changed = false;       // needs a new city
  bool view_changed = false;  // only needs new meshes
  CityViewOptions& view = city_node_->GetViewOptions();

  ImGui::SetNextWindowPos(ImVec2(10, 10), ImGuiCond_FirstUseEver);
  ImGui::SetNextWindowSize(ImVec2(360, 0), ImGuiCond_FirstUseEver);
  ImGui::Begin("City Generator");
  ImGui::TextWrapped(
      "Left-drag: rotate   Right-drag/scroll: zoom   Middle-drag: pan   "
      "H: hide this panel");
  ImGui::Separator();

  if (ImGui::CollapsingHeader("City", ImGuiTreeNodeFlags_DefaultOpen)) {
    int seed = (int)params_.seed;
    if (ImGui::InputInt("Seed", &seed)) {
      params_.seed = (unsigned int)std::max(seed, 0);
      changed = true;
    }
    ImGui::SameLine();
    if (ImGui::Button("Random")) {
      params_.seed = (unsigned int)(std::chrono::steady_clock::now()
                                        .time_since_epoch()
                                        .count() %
                                    100000);
      changed = true;
    }
    int pattern = (int)params_.pattern;
    changed |= ImGui::RadioButton("Grid", &pattern, 0);
    ImGui::SameLine();
    changed |= ImGui::RadioButton("Organic", &pattern, 1);
    params_.pattern = (RoadPattern)pattern;
    changed |= ImGui::Checkbox("River", &params_.river);
    ImGui::SameLine();
    changed |= ImGui::Checkbox("Highway bridges", &params_.highway_bridges);
    changed |= ImGui::SliderInt("Max segments", &params_.max_segments, 50, 6000);
    changed |= ImGui::SliderFloat("City radius", &params_.city_radius, 12.0f, 30.0f);
  }

  if (ImGui::CollapsingHeader("Global goals")) {
    changed |= ImGui::SliderFloat("Highway branch p", &params_.highway_branch_prob, 0.0f, 0.3f);
    changed |= ImGui::SliderFloat("Street branch p", &params_.street_branch_prob, 0.0f, 1.0f);
    changed |= ImGui::SliderFloat("Organic angle", &params_.organic_angle_deg, 0.0f, 45.0f, "%.0f deg");
    changed |= ImGui::SliderFloat("Min street density", &params_.min_street_density, 0.0f, 0.6f);
    changed |= ImGui::SliderInt("Street delay", &params_.street_delay, 0, 30);
  }

  if (ImGui::CollapsingHeader("Local constraints")) {
    changed |= ImGui::SliderFloat("Snap radius", &params_.snap_radius, 0.0f, 1.2f);
    changed |= ImGui::SliderFloat("Min crossing angle", &params_.min_intersection_angle_deg, 0.0f, 60.0f, "%.0f deg");
    changed |= ImGui::SliderFloat("Max shore turn", &params_.max_water_turn_deg, 0.0f, 90.0f, "%.0f deg");
  }

  if (ImGui::CollapsingHeader("Buildings")) {
    changed |= ImGui::Checkbox("Place buildings", &params_.buildings);
    changed |= ImGui::SliderFloat("Max height", &params_.max_height, 0.5f, 8.0f);
    changed |= ImGui::SliderFloat("Min density", &params_.min_building_density, 0.0f, 0.6f);
    changed |= ImGui::SliderFloat("Lot width", &params_.lot_width, 0.3f, 1.2f);
    changed |= ImGui::SliderFloat("Lot depth", &params_.lot_depth, 0.3f, 1.2f);
  }

  if (ImGui::CollapsingHeader("View", ImGuiTreeNodeFlags_DefaultOpen)) {
    view_changed |= ImGui::Checkbox("Color roads by constraint", &view.color_by_constraint);
    if (view.color_by_constraint) {
      const char* names[] = {"unchanged", "cut at crossing", "snapped to intersection",
                             "extended to road", "bent along shore", "bridge"};
      for (int i = 0; i < (int)ConstraintResult::kCount; i++) {
        glm::vec3 c = CityNode::ConstraintColor((ConstraintResult)i);
        ImGui::TextColored(ImVec4(c.r, c.g, c.b, 1.0f), "  %s", names[i]);
      }
    }
    view_changed |= ImGui::Checkbox("Show rejected proposals", &view.show_rejected);
    if (view.show_rejected) {
      ImGui::TextColored(ImVec4(1.0f, 0.0f, 0.75f, 1.0f), "  rejected: water");
      ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.0f, 1.0f), "  rejected: angle / overlap");
    }
    view_changed |= ImGui::Checkbox("Show buildings", &view.show_buildings);
    bool sun_changed = ImGui::SliderFloat("Sun azimuth", &sun_azimuth_, 0.0f, 360.0f, "%.0f deg");
    sun_changed |= ImGui::SliderFloat("Sun elevation", &sun_elevation_, 10.0f, 89.0f, "%.0f deg");
    if (sun_changed) {
      sun_node_->SetAngles(sun_azimuth_, sun_elevation_);
    }
  }

  ImGui::Separator();
  ImGui::Checkbox("Live update", &live_update_);
  ImGui::SameLine();
  bool regenerate = ImGui::Button("Regenerate");
  ImGui::SameLine();
  if (ImGui::Button("Reset defaults")) {
    params_ = CityParams();
    regenerate = true;
  }

  // Stats.
  const RoadStats& rs = city_node_->GetRoads().GetStats();
  const BuildingStats& bs = city_node_->GetBuildings().GetStats();
  ImGui::Separator();
  ImGui::Text("Road segments: %d   (%d proposals)", rs.accepted, rs.proposals);
  ImGui::Text("  cut %d  snapped %d  extended %d",
              rs.by_constraint[(int)ConstraintResult::Cut],
              rs.by_constraint[(int)ConstraintResult::Snapped],
              rs.by_constraint[(int)ConstraintResult::Extended]);
  ImGui::Text("  shore-bent %d  bridges %d",
              rs.by_constraint[(int)ConstraintResult::WaterAdjusted],
              rs.by_constraint[(int)ConstraintResult::Bridge]);
  ImGui::Text("  rejected: water %d  angle %d  overlap %d", rs.rejected_water,
              rs.rejected_angle, rs.rejected_overlap);
  ImGui::Text("Buildings: %d (of %d lots tried)", bs.placed, bs.lots_tried);
  ImGui::Text("Time: roads %.1f ms, lots %.1f ms, scene %.1f ms",
              rs.milliseconds, bs.milliseconds,
              city_node_->GetSceneBuildMilliseconds());
  ImGui::Text("%.0f FPS", ImGui::GetIO().Framerate);

  if (ImGui::CollapsingHeader("Benchmark (time vs. city size)")) {
    if (ImGui::Button("Run benchmark -> timing.csv")) {
      RunBenchmark();
    }
    if (!benchmark_text_.empty()) {
      ImGui::TextUnformatted(benchmark_text_.c_str());
    }
  }
  ImGui::End();

  if ((changed && live_update_) || regenerate) {
    Regenerate();
  } else if (view_changed) {
    city_node_->RebuildScene();
  }
}

// Times road + lot generation for growing cities (no rendering) and writes
// a CSV next to the project root, for the "generation time vs. city size"
// graph.
void CityGenApp::RunBenchmark() {
  const int sizes[] = {250, 500, 1000, 2000, 4000, 8000, 16000};
  const int kRepeats = 3;
  std::ostringstream csv, text;
  csv << "max_segments,city_radius,segments,buildings,road_ms,building_ms\n";
  text << "segments  buildings  roads ms  lots ms\n";

  CityParams p = params_;
  for (int n : sizes) {
    p.max_segments = n;
    // Grow the map with the segment budget so the city can actually reach it.
    p.city_radius = 24.0f * std::sqrt(n / 2000.0f) + 4.0f;
    p.min_street_density = 0.0f;
    double road_ms = 0.0, lot_ms = 0.0;
    int segs = 0, blds = 0;
    for (int r = 0; r < kRepeats; r++) {
      DensityMap density;
      WaterMap water;
      RoadNetwork roads;
      BuildingPlacer placer;
      density.Generate(p.seed, p.city_radius);
      water.Generate(p.seed, p.city_radius, p.river);
      roads.Generate(p, density, water);
      placer.Generate(p, density, water, roads);
      road_ms += roads.GetStats().milliseconds / kRepeats;
      lot_ms += placer.GetStats().milliseconds / kRepeats;
      segs = (int)roads.GetSegments().size();
      blds = (int)placer.GetBuildings().size();
    }
    csv << n << "," << p.city_radius << "," << segs << "," << blds << ","
        << road_ms << "," << lot_ms << "\n";
    char line[128];
    snprintf(line, sizeof(line), "%8d  %9d  %8.2f  %7.2f\n", segs, blds,
             road_ms, lot_ms);
    text << line;
  }

  std::string path = GetProjectRootDir() + "timing.csv";
  std::ofstream out(path);
  out << csv.str();
  text << "Saved to " << path;
  benchmark_text_ = text.str();
}
}  // namespace GLOO
