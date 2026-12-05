#ifndef CITY_BUILDING_MODELS_H_
#define CITY_BUILDING_MODELS_H_

#include <vector>

#include <glm/glm.hpp>

#include "BuildingPlacer.hpp"
#include "CityParams.hpp"

namespace GLOO {
enum class BuildingStyle { House = 0, Apartment, Tower, kCount };

enum class PartShape { None = 0, Box, Prism };

// Materials shared by every building (CityNode creates one Material each).
enum class BuildingMaterial {
  Sandstone = 0,
  Brick,
  Concrete,
  Plaster,
  Glass,
  DarkGlass,
  Ledge,
  Window,
  RoofTile,
  RoofSlate,
  kCount
};

// One node of a building's transformation hierarchy (hierarchical modeling
// lecture): a transform relative to its parent, an optional primitive drawn
// in that node's frame, and child nodes. Group nodes have shape None.
struct BuildingPart {
  glm::mat4 local = glm::mat4(1.0f);
  PartShape shape = PartShape::None;
  BuildingMaterial material = BuildingMaterial::Concrete;
  std::vector<BuildingPart> children;
};

// Builds the hierarchy for one building:
//
//   root (translate to lot, rotate to face road)
//   +-- base / podium
//   +-- floors (group)
//   |     +-- floor i (translate up by i floors)
//   |           +-- wall core (scale)
//   |           +-- window band / floor ledge (translate, scale)
//   +-- roof (translate to top)
//         +-- gable prism / parapet / mechanical box / antenna ...
//
// Primitives are the unit box (x, z in [-0.5, 0.5], y in [0, 1]) and the
// unit gable prism (same box, with a ridge along x at y = 1).
namespace BuildingModels {
BuildingStyle ChooseStyle(const Building& building, const CityParams& params);
BuildingPart Build(const Building& building, const CityParams& params);

// Floor-to-floor height in world units, used by every style.
const float kFloorHeight = 0.2f;
}  // namespace BuildingModels
}  // namespace GLOO

#endif
