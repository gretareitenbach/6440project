#ifndef CITY_MESHES_H_
#define CITY_MESHES_H_

#include <memory>
#include <vector>

#include "gloo/VertexObject.hpp"
#include "gloo/alias_types.hpp"

namespace GLOO {
// Accumulates triangles on the CPU, then uploads them as one VertexObject.
// All roads of one kind share a single mesh, so drawing thousands of road
// segments costs a single draw call per rendering pass.
class MeshBuilder {
 public:
  // Flat quad p0-p1-p2-p3 (counter-clockwise seen from `normal`).
  void AddQuad(const glm::vec3& p0, const glm::vec3& p1, const glm::vec3& p2,
               const glm::vec3& p3, const glm::vec3& normal);

  void AddTriangle(const glm::vec3& p0, const glm::vec3& p1,
                   const glm::vec3& p2, const glm::vec3& normal);

  // Appends every triangle of `src`, transformed by M (normals by the
  // inverse transpose of M). Used to flatten building hierarchies.
  void Append(const MeshBuilder& src, const glm::mat4& M);

  // Flat horizontal strip of width `width` from a to b at height y
  // (a, b are ground-plane points: x -> world x, y -> world z).
  void AddRibbon(const glm::vec2& a, const glm::vec2& b, float width, float y);

  // Horizontal disk at height y, used to round off road joints.
  void AddDisk(const glm::vec2& center, float radius, float y, int sides = 10);

  // Strip of constant width that follows a polyline (the river).
  void AddPolylineStrip(const std::vector<glm::vec2>& points, float width,
                        float y);

  bool IsEmpty() const {
    return indices_.empty();
  }
  std::shared_ptr<VertexObject> Build() const;

 private:
  PositionArray positions_;
  NormalArray normals_;
  IndexArray indices_;
};

namespace CityMeshes {
// Unit box: x and z in [-0.5, 0.5], y in [0, 1] (sits on the ground). A
// building is this box scaled/rotated/translated by its node's Transform.
std::shared_ptr<VertexObject> CreateUnitBox();

// The same primitives on the CPU, for baking building hierarchies.
const MeshBuilder& UnitBoxBuilder();
// Gable prism: footprint like the unit box, ridge along x at y = 1, z = 0.
const MeshBuilder& UnitPrismBuilder();

// Large flat square centered at the origin.
std::shared_ptr<VertexObject> CreateGround(float half_size);
}  // namespace CityMeshes
}  // namespace GLOO

#endif
