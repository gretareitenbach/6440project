#include "CityNode.hpp"

#include <chrono>
#include <cmath>

#include "gloo/components/RenderingComponent.hpp"
#include "gloo/components/ShadingComponent.hpp"
#include "gloo/components/MaterialComponent.hpp"

#include "CityMeshes.hpp"

namespace GLOO {
namespace {
// Small height offsets keep the flat layers from z-fighting.
const float kWaterY = 0.010f;
const float kStreetY = 0.020f;
const float kHighwayY = 0.030f;
const float kDebugY = 0.045f;
}  // namespace

CityNode::CityNode() : scene_ms_(0.0) {
  shader_ = std::make_shared<PhongShader>();
  unit_box_ = CityMeshes::CreateUnitBox();

  // A small palette; taller (denser) lots lean toward the glassier colors.
  building_materials_.push_back(MakeMaterial(glm::vec3(0.78f, 0.74f, 0.66f), 0.10f, 10.0f));  // sandstone
  building_materials_.push_back(MakeMaterial(glm::vec3(0.62f, 0.38f, 0.30f), 0.05f, 8.0f));   // brick
  building_materials_.push_back(MakeMaterial(glm::vec3(0.70f, 0.70f, 0.72f), 0.15f, 16.0f));  // concrete
  building_materials_.push_back(MakeMaterial(glm::vec3(0.86f, 0.84f, 0.80f), 0.10f, 10.0f));  // plaster
  building_materials_.push_back(MakeMaterial(glm::vec3(0.45f, 0.55f, 0.66f), 0.60f, 48.0f));  // glass
  building_materials_.push_back(MakeMaterial(glm::vec3(0.35f, 0.40f, 0.48f), 0.60f, 48.0f));  // dark glass
}

std::shared_ptr<Material> CityNode::MakeMaterial(const glm::vec3& color,
                                                 float specular,
                                                 float shininess) {
  return std::make_shared<Material>(color, color, glm::vec3(specular),
                                    shininess);
}

glm::vec3 CityNode::ConstraintColor(ConstraintResult c) {
  switch (c) {
    case ConstraintResult::Cut:
      return glm::vec3(0.90f, 0.15f, 0.15f);  // red
    case ConstraintResult::Snapped:
      return glm::vec3(0.15f, 0.45f, 0.95f);  // blue
    case ConstraintResult::Extended:
      return glm::vec3(0.65f, 0.30f, 0.85f);  // purple
    case ConstraintResult::WaterAdjusted:
      return glm::vec3(0.10f, 0.75f, 0.30f);  // green
    case ConstraintResult::Bridge:
      return glm::vec3(1.00f, 0.55f, 0.05f);  // orange
    default:
      return glm::vec3(0.22f, 0.22f, 0.24f);  // unmodified: asphalt
  }
}

void CityNode::Regenerate(const CityParams& params) {
  params_ = params;
  density_.Generate(params_.seed, params_.city_radius);
  water_.Generate(params_.seed, params_.city_radius, params_.river);
  roads_.Generate(params_, density_, water_);
  buildings_.Generate(params_, density_, water_, roads_);
  RebuildScene();
}

void CityNode::RebuildScene() {
  auto start = std::chrono::steady_clock::now();
  ClearChildren();
  BuildGroundAndWater();
  BuildRoads();
  if (view_.show_rejected) {
    BuildRejected();
  }
  if (view_.show_buildings) {
    BuildBuildingNodes();
  }
  auto end = std::chrono::steady_clock::now();
  scene_ms_ = std::chrono::duration<double, std::milli>(end - start).count();
}

SceneNode& CityNode::AddMeshChild(std::shared_ptr<VertexObject> mesh,
                                  std::shared_ptr<Material> material) {
  auto node = make_unique<SceneNode>();
  node->CreateComponent<ShadingComponent>(shader_);
  node->CreateComponent<RenderingComponent>(mesh);
  node->CreateComponent<MaterialComponent>(material);
  SceneNode& ref = *node;
  AddChild(std::move(node));
  return ref;
}

void CityNode::BuildGroundAndWater() {
  AddMeshChild(CityMeshes::CreateGround(params_.city_radius * 2.5f),
               MakeMaterial(glm::vec3(0.36f, 0.45f, 0.30f), 0.0f, 1.0f));

  if (water_.IsEnabled()) {
    MeshBuilder mb;
    mb.AddPolylineStrip(water_.GetCenterline(), 2.0f * water_.GetHalfWidth(),
                        kWaterY);
    AddMeshChild(mb.Build(),
                 MakeMaterial(glm::vec3(0.18f, 0.38f, 0.62f), 0.7f, 64.0f));
  }
}

void CityNode::BuildRoads() {
  const auto& segments = roads_.GetSegments();
  const auto& nodes = roads_.GetNodes();

  if (!view_.color_by_constraint) {
    // Two meshes: streets and highways (highways sit slightly higher).
    MeshBuilder streets, highways;
    for (const RoadSegment& s : segments) {
      if (s.highway) {
        highways.AddRibbon(roads_.PositionA(s), roads_.PositionB(s),
                           params_.highway_width, kHighwayY);
      } else {
        streets.AddRibbon(roads_.PositionA(s), roads_.PositionB(s),
                          params_.street_width, kStreetY);
      }
    }
    // Round caps at every node so bends and junctions look continuous.
    std::vector<int> has_highway(nodes.size(), 0);
    for (const RoadSegment& s : segments) {
      if (s.highway) {
        has_highway[s.a] = 1;
        has_highway[s.b] = 1;
      }
    }
    for (size_t i = 0; i < nodes.size(); i++) {
      if (nodes[i].degree == 0)
        continue;
      if (has_highway[i]) {
        highways.AddDisk(nodes[i].position, 0.5f * params_.highway_width,
                         kHighwayY);
      } else {
        streets.AddDisk(nodes[i].position, 0.5f * params_.street_width,
                        kStreetY);
      }
    }
    if (!streets.IsEmpty())
      AddMeshChild(streets.Build(),
                   MakeMaterial(glm::vec3(0.30f, 0.30f, 0.32f), 0.05f, 4.0f));
    if (!highways.IsEmpty())
      AddMeshChild(highways.Build(),
                   MakeMaterial(glm::vec3(0.16f, 0.16f, 0.18f), 0.05f, 4.0f));
    return;
  }

  // Debug view: one mesh per constraint outcome, each in its own color.
  const int kTypes = (int)ConstraintResult::kCount;
  std::vector<MeshBuilder> builders(kTypes);
  for (const RoadSegment& s : segments) {
    float width = s.highway ? params_.highway_width : params_.street_width;
    float y = s.highway ? kHighwayY : kStreetY;
    builders[(int)s.constraint].AddRibbon(roads_.PositionA(s),
                                          roads_.PositionB(s), width, y);
  }
  for (int t = 0; t < kTypes; t++) {
    if (builders[t].IsEmpty())
      continue;
    AddMeshChild(builders[t].Build(),
                 MakeMaterial(ConstraintColor((ConstraintResult)t), 0.0f, 1.0f));
  }
}

void CityNode::BuildRejected() {
  MeshBuilder water_rejects, other_rejects;
  for (const RejectedProposal& r : roads_.GetRejected()) {
    if (r.reason == RejectReason::Water) {
      water_rejects.AddRibbon(r.a, r.b, 0.08f, kDebugY);
    } else if (r.reason != RejectReason::TooShort) {
      other_rejects.AddRibbon(r.a, r.b, 0.06f, kDebugY);
    }
  }
  if (!water_rejects.IsEmpty())
    AddMeshChild(water_rejects.Build(),
                 MakeMaterial(glm::vec3(1.0f, 0.0f, 0.75f), 0.0f, 1.0f));
  if (!other_rejects.IsEmpty())
    AddMeshChild(other_rejects.Build(),
                 MakeMaterial(glm::vec3(1.0f, 0.85f, 0.0f), 0.0f, 1.0f));
}

void CityNode::BuildBuildingNodes() {
  for (const Building& b : buildings_.GetBuildings()) {
    auto node = make_unique<SceneNode>();
    const Geometry2D::OrientedRect& r = b.footprint;

    // Unit box -> scale to footprint and height -> rotate to face the road
    // -> translate to the lot. GLOO composes these as T * R * S.
    Transform& t = node->GetTransform();
    t.SetPosition(glm::vec3(r.center.x, 0.0f, r.center.y));
    t.SetRotation(glm::vec3(0.0f, 1.0f, 0.0f), std::atan2(-r.axis.y, r.axis.x));
    t.SetScale(glm::vec3(2.0f * r.half_width, b.height, 2.0f * r.half_depth));

    // Tall downtown towers get glass; everything else a random masonry color.
    size_t material = (size_t)b.variant;
    if (b.height > 0.6f * params_.max_height) {
      material = 4 + (size_t)(b.variant % 2);
    }
    node->CreateComponent<ShadingComponent>(shader_);
    node->CreateComponent<RenderingComponent>(unit_box_);
    node->CreateComponent<MaterialComponent>(building_materials_[material]);
    AddChild(std::move(node));
  }
}
}  // namespace GLOO
