#include "CityNode.hpp"

#include <chrono>
#include <cmath>

#include "gloo/components/RenderingComponent.hpp"
#include "gloo/components/ShadingComponent.hpp"
#include "gloo/components/MaterialComponent.hpp"

#include "CityMeshes.hpp"
#include "Spline.hpp"

namespace GLOO {
namespace {
// Small height offsets keep the flat layers from z-fighting.
const float kWaterY = 0.010f;
const float kStreetY = 0.020f;
const float kHighwayY = 0.030f;
const float kDebugY = 0.045f;
const float kCapLift = 0.006f;  // junction caps sit just above their road

// Cuts `start` off the beginning and `end` off the end of a polyline
// (measured along it). Returns an empty list if nothing is left.
std::vector<glm::vec2> TrimPolyline(const std::vector<glm::vec2>& pts,
                                    float start, float end) {
  std::vector<float> len(pts.size(), 0.0f);
  for (size_t i = 1; i < pts.size(); i++)
    len[i] = len[i - 1] + glm::length(pts[i] - pts[i - 1]);
  float total = pts.empty() ? 0.0f : len.back();
  float lo = start, hi = total - end;
  if (pts.size() < 2 || hi - lo < 1e-3f)
    return std::vector<glm::vec2>();
  auto point_at = [&](float d) {
    for (size_t i = 1; i < pts.size(); i++) {
      if (len[i] >= d) {
        float seg = len[i] - len[i - 1];
        float f = seg > 1e-6f ? (d - len[i - 1]) / seg : 0.0f;
        return glm::mix(pts[i - 1], pts[i], f);
      }
    }
    return pts.back();
  };
  std::vector<glm::vec2> out;
  out.push_back(point_at(lo));
  for (size_t i = 1; i + 1 < pts.size(); i++) {
    if (len[i] > lo && len[i] < hi)
      out.push_back(pts[i]);
  }
  out.push_back(point_at(hi));
  return out;
}
}  // namespace

CityNode::CityNode() : scene_ms_(0.0) {
  for (int i = 0; i < (int)BuildingStyle::kCount; i++)
    style_counts_[i] = 0;
  shader_ = std::make_shared<PhongShader>();
  unit_box_ = CityMeshes::CreateUnitBox();

  // A small palette; taller (denser) lots lean toward the glassier colors.
  building_materials_.push_back(MakeMaterial(glm::vec3(0.78f, 0.74f, 0.66f), 0.10f, 10.0f));  // sandstone
  building_materials_.push_back(MakeMaterial(glm::vec3(0.62f, 0.38f, 0.30f), 0.05f, 8.0f));   // brick
  building_materials_.push_back(MakeMaterial(glm::vec3(0.70f, 0.70f, 0.72f), 0.15f, 16.0f));  // concrete
  building_materials_.push_back(MakeMaterial(glm::vec3(0.86f, 0.84f, 0.80f), 0.10f, 10.0f));  // plaster
  building_materials_.push_back(MakeMaterial(glm::vec3(0.45f, 0.55f, 0.66f), 0.60f, 48.0f));  // glass
  building_materials_.push_back(MakeMaterial(glm::vec3(0.35f, 0.40f, 0.48f), 0.60f, 48.0f));  // dark glass
  // Extra materials for the hierarchical buildings (order = BuildingMaterial).
  building_materials_.push_back(MakeMaterial(glm::vec3(0.88f, 0.87f, 0.84f), 0.10f, 10.0f));  // ledge
  building_materials_.push_back(MakeMaterial(glm::vec3(0.16f, 0.20f, 0.27f), 0.70f, 64.0f));  // window
  building_materials_.push_back(MakeMaterial(glm::vec3(0.58f, 0.27f, 0.20f), 0.05f, 6.0f));   // roof tile
  building_materials_.push_back(MakeMaterial(glm::vec3(0.30f, 0.31f, 0.34f), 0.10f, 10.0f));  // roof slate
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
  for (int i = 0; i < (int)BuildingStyle::kCount; i++)
    style_counts_[i] = 0;
  if (view_.show_buildings) {
    if (view_.hierarchical_buildings) {
      BuildHierarchicalBuildings();
    } else {
      BuildBuildingNodes();
    }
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

  // Per-node info: how many roads (and highways) meet there.
  std::vector<int> highway_count(nodes.size(), 0);
  for (const RoadSegment& s : segments) {
    if (s.highway) {
      highway_count[s.a]++;
      highway_count[s.b]++;
    }
  }
  auto half_width = [&](bool highway) {
    return 0.5f * (highway ? params_.highway_width : params_.street_width);
  };
  // The renderer adds its light passes together, so two coplanar road pieces
  // at a junction would be lit twice (bright streaks). Road strips therefore
  // stop short of junctions, and a slightly raised round cap covers the gap;
  // the depth pre-pass then keeps only the cap there.
  auto trim_at = [&](int node, bool highway) {
    return nodes[node].degree >= 2 ? half_width(highway) : 0.0f;
  };
  auto add_cap = [&](MeshBuilder& mb, int node, float y) {
    bool highway = highway_count[node] > 0;
    float r = half_width(highway) * (nodes[node].degree >= 2 ? 1.45f : 1.0f);
    mb.AddDisk(nodes[node].position, r, y + kCapLift, 12);
  };

  if (!view_.color_by_constraint) {
    // Two meshes: streets and highways (highways sit slightly higher).
    MeshBuilder streets, highways;
    std::vector<char> needs_cap(nodes.size(), 0);
    if (view_.spline_roads) {
      // Each chain of segments becomes one smooth Catmull-Rom curve through
      // its nodes, drawn as a strip of constant width.
      for (const RoadChain& chain : roads_.BuildChains()) {
        std::vector<glm::vec3> control;
        for (int n : chain.nodes) {
          glm::vec2 p = nodes[n].position;
          control.push_back(glm::vec3(p.x, 0.0f, p.y));
        }
        std::vector<glm::vec3> curve = Spline::Sample(control, chain.closed, 8);
        std::vector<glm::vec2> strip;
        for (const glm::vec3& p : curve)
          strip.push_back(glm::vec2(p.x, p.z));
        if (!chain.closed) {
          int first = chain.nodes.front(), last = chain.nodes.back();
          strip = TrimPolyline(strip, trim_at(first, chain.highway),
                               trim_at(last, chain.highway));
          needs_cap[first] = needs_cap[last] = 1;
        }
        if (chain.highway) {
          highways.AddPolylineStrip(strip, params_.highway_width, kHighwayY);
        } else {
          streets.AddPolylineStrip(strip, params_.street_width, kStreetY);
        }
      }
    } else {
      // Straight segments, as in the check-in version.
      for (const RoadSegment& s : segments) {
        std::vector<glm::vec2> strip = {roads_.PositionA(s), roads_.PositionB(s)};
        strip = TrimPolyline(strip, trim_at(s.a, s.highway), trim_at(s.b, s.highway));
        if (s.highway) {
          highways.AddPolylineStrip(strip, params_.highway_width, kHighwayY);
        } else {
          streets.AddPolylineStrip(strip, params_.street_width, kStreetY);
        }
        needs_cap[s.a] = needs_cap[s.b] = 1;
      }
    }
    for (size_t i = 0; i < nodes.size(); i++) {
      if (!needs_cap[i] || nodes[i].degree == 0)
        continue;
      if (highway_count[i] > 0) {
        add_cap(highways, (int)i, kHighwayY);
      } else {
        add_cap(streets, (int)i, kStreetY);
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

  // Debug view: one mesh per constraint outcome, each in its own color, with
  // neutral caps at the junctions.
  const int kTypes = (int)ConstraintResult::kCount;
  std::vector<MeshBuilder> builders(kTypes);
  MeshBuilder caps;
  for (const RoadSegment& s : segments) {
    float width = s.highway ? params_.highway_width : params_.street_width;
    float y = s.highway ? kHighwayY : kStreetY;
    std::vector<glm::vec2> strip = {roads_.PositionA(s), roads_.PositionB(s)};
    strip = TrimPolyline(strip, trim_at(s.a, s.highway), trim_at(s.b, s.highway));
    builders[(int)s.constraint].AddPolylineStrip(strip, width, y);
  }
  for (size_t i = 0; i < nodes.size(); i++) {
    if (nodes[i].degree >= 2)
      add_cap(caps, (int)i, highway_count[i] > 0 ? kHighwayY : kStreetY);
  }
  if (!caps.IsEmpty())
    AddMeshChild(caps.Build(),
                 MakeMaterial(glm::vec3(0.55f, 0.55f, 0.55f), 0.0f, 1.0f));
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
namespace {
// Flattens a building hierarchy into per-material meshes: walk the tree,
// multiplying transforms down from the root (a matrix stack), and emit each
// primitive in world space.
void BakePart(const BuildingPart& part, const glm::mat4& parent,
              std::vector<MeshBuilder>& per_material) {
  glm::mat4 world = parent * part.local;
  if (part.shape == PartShape::Box) {
    per_material[(int)part.material].Append(CityMeshes::UnitBoxBuilder(), world);
  } else if (part.shape == PartShape::Prism) {
    per_material[(int)part.material].Append(CityMeshes::UnitPrismBuilder(), world);
  }
  for (const BuildingPart& child : part.children) {
    BakePart(child, world, per_material);
  }
}
}  // namespace

void CityNode::BuildHierarchicalBuildings() {
  // Thousands of buildings x dozens of parts would be far too many scene
  // nodes (each costs a draw call per light pass), so every building's
  // hierarchy is evaluated on the CPU and merged into one mesh per material.
  std::vector<MeshBuilder> per_material((size_t)BuildingMaterial::kCount);
  for (const Building& b : buildings_.GetBuildings()) {
    style_counts_[(int)BuildingModels::ChooseStyle(b, params_)]++;
    BakePart(BuildingModels::Build(b, params_), glm::mat4(1.0f), per_material);
  }
  for (size_t m = 0; m < per_material.size(); m++) {
    if (!per_material[m].IsEmpty()) {
      AddMeshChild(per_material[m].Build(), building_materials_[m]);
    }
  }
}
}  // namespace GLOO
