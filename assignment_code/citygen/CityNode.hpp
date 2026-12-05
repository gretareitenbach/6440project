#ifndef CITY_NODE_H_
#define CITY_NODE_H_

#include <memory>
#include <vector>

#include "gloo/SceneNode.hpp"
#include "gloo/VertexObject.hpp"
#include "gloo/Material.hpp"
#include "gloo/shaders/PhongShader.hpp"

#include "CityParams.hpp"
#include "DensityMap.hpp"
#include "WaterMap.hpp"
#include "RoadNetwork.hpp"
#include "BuildingPlacer.hpp"
#include "BuildingModels.hpp"

namespace GLOO {
// Display-only switches that do not change the generated city.
struct CityViewOptions {
  bool color_by_constraint = false;  // color each road by its local constraint
  bool show_rejected = false;        // draw proposals the constraints rejected
  bool show_buildings = true;
  bool spline_roads = true;            // smooth Catmull-Rom roads
  bool hierarchical_buildings = true;  // styled buildings vs. plain boxes
};

// Scene node that owns one generated city. Its children are:
//   ground, water, road meshes (one per road class), and one child node per
//   building. Each building node scales/rotates/translates a shared unit box
//   (the "transformed parts" approach from the hierarchical modeling lecture).
class CityNode : public SceneNode {
 public:
  CityNode();

  // Runs the whole pipeline (density -> water -> roads -> lots) and rebuilds
  // the scene graph.
  void Regenerate(const CityParams& params);
  // Rebuilds only the meshes (e.g. after toggling a view option).
  void RebuildScene();

  CityViewOptions& GetViewOptions() {
    return view_;
  }
  const RoadNetwork& GetRoads() const {
    return roads_;
  }
  const BuildingPlacer& GetBuildings() const {
    return buildings_;
  }
  double GetSceneBuildMilliseconds() const {
    return scene_ms_;
  }
  int GetStyleCount(BuildingStyle style) const {
    return style_counts_[(int)style];
  }
  const CityParams& GetParams() const {
    return params_;
  }

  // Colors used by the "color by constraint" view (also shown in the GUI).
  static glm::vec3 ConstraintColor(ConstraintResult c);

 private:
  SceneNode& AddMeshChild(std::shared_ptr<VertexObject> mesh,
                          std::shared_ptr<Material> material);
  void BuildGroundAndWater();
  void BuildRoads();
  void BuildRejected();
  void BuildBuildingNodes();
  void BuildHierarchicalBuildings();
  static std::shared_ptr<Material> MakeMaterial(const glm::vec3& color,
                                                float specular,
                                                float shininess);

  CityParams params_;
  CityViewOptions view_;
  DensityMap density_;
  WaterMap water_;
  RoadNetwork roads_;
  BuildingPlacer buildings_;

  std::shared_ptr<PhongShader> shader_;
  std::shared_ptr<VertexObject> unit_box_;
  std::vector<std::shared_ptr<Material>> building_materials_;
  double scene_ms_;
  int style_counts_[(int)BuildingStyle::kCount];
};
}  // namespace GLOO

#endif
