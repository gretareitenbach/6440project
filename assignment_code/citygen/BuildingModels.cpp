#include "BuildingModels.hpp"

#include <algorithm>
#include <cmath>

#include <glm/gtc/matrix_transform.hpp>

#include "Random.hpp"

namespace GLOO {
namespace BuildingModels {
namespace {
glm::mat4 T(float x, float y, float z) {
  return glm::translate(glm::mat4(1.0f), glm::vec3(x, y, z));
}
glm::mat4 S(float x, float y, float z) {
  return glm::scale(glm::mat4(1.0f), glm::vec3(x, y, z));
}

BuildingPart Group(const glm::mat4& local) {
  BuildingPart p;
  p.local = local;
  return p;
}

BuildingPart Box(const glm::mat4& local, BuildingMaterial m) {
  BuildingPart p;
  p.local = local;
  p.shape = PartShape::Box;
  p.material = m;
  return p;
}

BuildingPart Prism(const glm::mat4& local, BuildingMaterial m) {
  BuildingPart p;
  p.local = local;
  p.shape = PartShape::Prism;
  p.material = m;
  return p;
}

// Each building gets its own deterministic random stream from its position,
// so styles and details do not change when unrelated parameters change.
Random BuildingRng(const Building& b) {
  int hx = (int)std::floor(b.footprint.center.x * 97.0f);
  int hy = (int)std::floor(b.footprint.center.y * 89.0f);
  return Random((uint64_t)(HashToUnit(hx, hy, 12345) * 4294967295.0));
}

BuildingMaterial WallMaterial(int variant) {
  const BuildingMaterial walls[] = {
      BuildingMaterial::Sandstone, BuildingMaterial::Brick,
      BuildingMaterial::Concrete, BuildingMaterial::Plaster};
  return walls[variant % 4];
}

// ---- Style 1: house -------------------------------------------------------
// Walls + gable roof (the ridge runs parallel to the street) + chimney.
void BuildHouse(const Building& b, Random& rng, BuildingPart& root) {
  float w = 2.0f * b.footprint.half_width * 0.9f;
  float d = 2.0f * b.footprint.half_depth * 0.85f;
  int floors = b.height > 0.45f ? 2 : 1;
  float wall_h = floors * kFloorHeight;

  root.children.push_back(Box(S(w, wall_h, d), WallMaterial(b.variant)));
  // A dark band per floor reads as windows from a distance.
  for (int i = 0; i < floors; i++) {
    root.children.push_back(Box(T(0.0f, (i + 0.35f) * kFloorHeight, 0.0f) *
                                    S(w * 1.01f, 0.3f * kFloorHeight, d * 1.01f),
                                BuildingMaterial::Window));
  }

  BuildingPart roof = Group(T(0.0f, wall_h, 0.0f));
  float roof_h = 0.45f * d;
  BuildingMaterial roof_mat = rng.Chance(0.6f) ? BuildingMaterial::RoofTile
                                               : BuildingMaterial::RoofSlate;
  roof.children.push_back(Prism(S(w * 1.08f, roof_h, d * 1.1f), roof_mat));
  if (rng.Chance(0.6f)) {
    float cx = rng.Uniform(-0.3f, 0.3f) * w;
    roof.children.push_back(Box(T(cx, 0.0f, 0.18f * d) *
                                    S(0.08f, roof_h * 1.1f, 0.08f),
                                BuildingMaterial::Brick));
  }
  root.children.push_back(roof);
}

// ---- Style 2: apartment block ----------------------------------------------
// Ground-floor base, repeated floors (wall core + window band), flat roof
// with a parapet and a rooftop stair/mechanical box.
void BuildApartment(const Building& b, Random& rng, BuildingPart& root) {
  float w = 2.0f * b.footprint.half_width;
  float d = 2.0f * b.footprint.half_depth;
  int floors = std::max(2, (int)std::round(b.height / kFloorHeight));
  BuildingMaterial wall = WallMaterial(b.variant);

  root.children.push_back(
      Box(S(w, kFloorHeight, d), BuildingMaterial::Concrete));

  BuildingPart floor_group = Group(T(0.0f, kFloorHeight, 0.0f));
  for (int i = 0; i < floors - 1; i++) {
    BuildingPart floor = Group(T(0.0f, i * kFloorHeight, 0.0f));
    floor.children.push_back(Box(S(w * 0.96f, kFloorHeight, d * 0.96f), wall));
    floor.children.push_back(Box(T(0.0f, 0.3f * kFloorHeight, 0.0f) *
                                     S(w * 0.97f, 0.45f * kFloorHeight, d * 0.97f),
                                 BuildingMaterial::Window));
    floor_group.children.push_back(floor);
  }
  root.children.push_back(floor_group);

  BuildingPart roof = Group(T(0.0f, floors * kFloorHeight, 0.0f));
  roof.children.push_back(Box(S(w, 0.04f, d), BuildingMaterial::Ledge));
  roof.children.push_back(Box(T(rng.Uniform(-0.2f, 0.2f) * w, 0.0f,
                                rng.Uniform(-0.15f, 0.15f) * d) *
                                  S(0.3f * w, 0.12f, 0.3f * d),
                              BuildingMaterial::Concrete));
  root.children.push_back(roof);
}

// ---- Style 3: tower -------------------------------------------------------
// Podium, then glass sections that step back (each section node scales its
// children in x/z), with a ledge at every floor, then a crown and antenna.
void BuildTower(const Building& b, Random& rng, BuildingPart& root) {
  float w = 2.0f * b.footprint.half_width;
  float d = 2.0f * b.footprint.half_depth;
  int floors = std::max(4, (int)std::round(b.height / kFloorHeight));
  BuildingMaterial glass = (b.variant % 2) ? BuildingMaterial::DarkGlass
                                           : BuildingMaterial::Glass;

  float podium_h = 2.0f * kFloorHeight;
  root.children.push_back(Box(S(w, podium_h, d), BuildingMaterial::Concrete));

  int sections = floors > 14 ? 3 : (floors > 8 ? 2 : 1);
  int remaining = floors - 2;
  float y = podium_h;
  float shrink = 0.86f;
  for (int s = 0; s < sections; s++) {
    int n = (s == sections - 1) ? remaining : remaining / (sections - s) + 1;
    remaining -= n;
    // Section group: translate up, and scale x/z for the setback. Every
    // floor below inherits the setback through the hierarchy.
    float k = std::pow(shrink, (float)(s + 1));
    BuildingPart section = Group(T(0.0f, y, 0.0f) * S(k, 1.0f, k));
    for (int i = 0; i < n; i++) {
      BuildingPart floor = Group(T(0.0f, i * kFloorHeight, 0.0f));
      floor.children.push_back(Box(S(w, kFloorHeight, d), glass));
      floor.children.push_back(
          Box(S(w * 1.02f, 0.1f * kFloorHeight, d * 1.02f),
              BuildingMaterial::Ledge));
      section.children.push_back(floor);
    }
    root.children.push_back(section);
    y += n * kFloorHeight;
  }

  float k = std::pow(shrink, (float)sections);
  BuildingPart roof = Group(T(0.0f, y, 0.0f) * S(k, 1.0f, k));
  roof.children.push_back(Box(S(w * 1.03f, 0.06f, d * 1.03f), BuildingMaterial::Ledge));
  roof.children.push_back(Box(S(0.55f * w, 0.18f, 0.55f * d), BuildingMaterial::Concrete));
  // Only a few of the tallest towers get an antenna.
  if (floors > 18 && rng.Chance(0.35f)) {
    roof.children.push_back(
        Box(T(0.0f, 0.18f, 0.0f) * S(0.03f, 0.3f + 0.015f * floors, 0.03f),
            BuildingMaterial::Ledge));
  }
  root.children.push_back(roof);
}
}  // namespace

BuildingStyle ChooseStyle(const Building& b, const CityParams& params) {
  float tower_height = 0.5f * params.max_height;
  if (b.height >= std::max(tower_height, 6.0f * kFloorHeight))
    return BuildingStyle::Tower;
  if (b.height >= 3.0f * kFloorHeight)
    return BuildingStyle::Apartment;
  return BuildingStyle::House;
}

BuildingPart Build(const Building& b, const CityParams& params) {
  Random rng = BuildingRng(b);
  const Geometry2D::OrientedRect& r = b.footprint;

  // Root: place the building on its lot, facing the road (local x = road).
  BuildingPart root = Group(
      glm::translate(glm::mat4(1.0f), glm::vec3(r.center.x, 0.0f, r.center.y)) *
      glm::rotate(glm::mat4(1.0f), std::atan2(-r.axis.y, r.axis.x),
                  glm::vec3(0.0f, 1.0f, 0.0f)));

  switch (ChooseStyle(b, params)) {
    case BuildingStyle::House:
      BuildHouse(b, rng, root);
      break;
    case BuildingStyle::Apartment:
      BuildApartment(b, rng, root);
      break;
    default:
      BuildTower(b, rng, root);
      break;
  }
  return root;
}
}  // namespace BuildingModels
}  // namespace GLOO
