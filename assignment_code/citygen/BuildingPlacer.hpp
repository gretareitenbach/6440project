#ifndef CITY_BUILDING_PLACER_H_
#define CITY_BUILDING_PLACER_H_

#include <vector>

#include <glm/glm.hpp>

#include "CityParams.hpp"
#include "DensityMap.hpp"
#include "WaterMap.hpp"
#include "RoadNetwork.hpp"
#include "Geometry2D.hpp"

namespace GLOO {
struct Building {
  Geometry2D::OrientedRect footprint;  // axis runs along the road
  float height;
  float density;  // population density at the lot (drives height/color)
  int variant;    // random 0..N, used to pick a material
};

struct BuildingStats {
  int lots_tried = 0;
  int placed = 0;
  int rejected_road = 0;
  int rejected_water = 0;
  int rejected_overlap = 0;
  int rejected_density = 0;
  double milliseconds = 0.0;
};

// Simplified lot subdivision (our proposal's scope cut): rather than
// extracting closed blocks from the road graph (Parish & Muller Sec. 4),
// we walk along both sides of every road and drop rectangular lots, keeping
// each lot that does not overlap a road, the water, or an earlier lot.
class BuildingPlacer {
 public:
  void Generate(const CityParams& params,
                const DensityMap& density,
                const WaterMap& water,
                const RoadNetwork& roads);

  const std::vector<Building>& GetBuildings() const {
    return buildings_;
  }
  const BuildingStats& GetStats() const {
    return stats_;
  }

 private:
  std::vector<Building> buildings_;
  BuildingStats stats_;
};
}  // namespace GLOO

#endif
