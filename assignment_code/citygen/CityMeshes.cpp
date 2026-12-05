#include "CityMeshes.hpp"

#include <cmath>

#include "gloo/utils.hpp"

namespace GLOO {
namespace {
glm::vec3 Lift(const glm::vec2& p, float y) {
  return glm::vec3(p.x, y, p.y);
}
glm::vec2 PerpOf(const glm::vec2& v) {
  return glm::vec2(-v.y, v.x);
}
}  // namespace

void MeshBuilder::AddQuad(const glm::vec3& p0, const glm::vec3& p1,
                          const glm::vec3& p2, const glm::vec3& p3,
                          const glm::vec3& normal) {
  unsigned int base = (unsigned int)positions_.size();
  positions_.push_back(p0);
  positions_.push_back(p1);
  positions_.push_back(p2);
  positions_.push_back(p3);
  for (int i = 0; i < 4; i++)
    normals_.push_back(normal);
  indices_.insert(indices_.end(), {base, base + 1, base + 2});
  indices_.insert(indices_.end(), {base, base + 2, base + 3});
}

void MeshBuilder::AddTriangle(const glm::vec3& p0, const glm::vec3& p1,
                              const glm::vec3& p2, const glm::vec3& normal) {
  unsigned int base = (unsigned int)positions_.size();
  positions_.push_back(p0);
  positions_.push_back(p1);
  positions_.push_back(p2);
  for (int i = 0; i < 3; i++)
    normals_.push_back(normal);
  indices_.insert(indices_.end(), {base, base + 1, base + 2});
}

void MeshBuilder::Append(const MeshBuilder& src, const glm::mat4& M) {
  glm::mat3 normal_matrix = glm::transpose(glm::inverse(glm::mat3(M)));
  unsigned int base = (unsigned int)positions_.size();
  for (size_t i = 0; i < src.positions_.size(); i++) {
    positions_.push_back(glm::vec3(M * glm::vec4(src.positions_[i], 1.0f)));
    normals_.push_back(glm::normalize(normal_matrix * src.normals_[i]));
  }
  for (unsigned int idx : src.indices_) {
    indices_.push_back(base + idx);
  }
}

void MeshBuilder::AddRibbon(const glm::vec2& a, const glm::vec2& b,
                            float width, float y) {
  glm::vec2 d = b - a;
  float len = glm::length(d);
  if (len < 1e-6f)
    return;
  glm::vec2 n = PerpOf(d / len) * (0.5f * width);
  glm::vec3 up(0.0f, 1.0f, 0.0f);
  // Order chosen so the quad faces +y.
  AddQuad(Lift(a + n, y), Lift(b + n, y), Lift(b - n, y), Lift(a - n, y), up);
}

void MeshBuilder::AddDisk(const glm::vec2& center, float radius, float y,
                          int sides) {
  unsigned int base = (unsigned int)positions_.size();
  positions_.push_back(Lift(center, y));
  normals_.push_back(glm::vec3(0.0f, 1.0f, 0.0f));
  for (int i = 0; i < sides; i++) {
    float angle = 2.0f * kPi * i / sides;
    positions_.push_back(
        Lift(center + radius * glm::vec2(std::cos(angle), std::sin(angle)), y));
    normals_.push_back(glm::vec3(0.0f, 1.0f, 0.0f));
  }
  for (int i = 0; i < sides; i++) {
    unsigned int i1 = base + 1 + i;
    unsigned int i2 = base + 1 + (i + 1) % sides;
    indices_.insert(indices_.end(), {base, i2, i1});
  }
}

void MeshBuilder::AddPolylineStrip(const std::vector<glm::vec2>& points,
                                   float width, float y) {
  if (points.size() < 2)
    return;
  unsigned int base = (unsigned int)positions_.size();
  for (size_t i = 0; i < points.size(); i++) {
    // Average the neighboring segment directions for a smooth miter.
    glm::vec2 prev = points[i > 0 ? i - 1 : i];
    glm::vec2 next = points[i + 1 < points.size() ? i + 1 : i];
    glm::vec2 n = PerpOf(glm::normalize(next - prev)) * (0.5f * width);
    positions_.push_back(Lift(points[i] + n, y));
    positions_.push_back(Lift(points[i] - n, y));
    normals_.push_back(glm::vec3(0.0f, 1.0f, 0.0f));
    normals_.push_back(glm::vec3(0.0f, 1.0f, 0.0f));
  }
  for (unsigned int i = 0; i + 1 < points.size(); i++) {
    unsigned int l0 = base + 2 * i, r0 = l0 + 1, l1 = l0 + 2, r1 = l0 + 3;
    indices_.insert(indices_.end(), {l0, l1, r1});
    indices_.insert(indices_.end(), {l0, r1, r0});
  }
}

std::shared_ptr<VertexObject> MeshBuilder::Build() const {
  auto obj = std::make_shared<VertexObject>();
  obj->UpdatePositions(make_unique<PositionArray>(positions_));
  obj->UpdateNormals(make_unique<NormalArray>(normals_));
  obj->UpdateIndices(make_unique<IndexArray>(indices_));
  return obj;
}

namespace CityMeshes {
std::shared_ptr<VertexObject> CreateUnitBox() {
  return UnitBoxBuilder().Build();
}

const MeshBuilder& UnitBoxBuilder() {
  static MeshBuilder mb;
  if (!mb.IsEmpty())
    return mb;
  // Each face gets its own 4 vertices so normals stay flat (sharp edges).
  glm::vec3 p[8] = {{-0.5f, 0.0f, -0.5f}, {0.5f, 0.0f, -0.5f},
                    {0.5f, 0.0f, 0.5f},   {-0.5f, 0.0f, 0.5f},
                    {-0.5f, 1.0f, -0.5f}, {0.5f, 1.0f, -0.5f},
                    {0.5f, 1.0f, 0.5f},   {-0.5f, 1.0f, 0.5f}};
  mb.AddQuad(p[4], p[7], p[6], p[5], glm::vec3(0, 1, 0));   // top
  mb.AddQuad(p[0], p[1], p[2], p[3], glm::vec3(0, -1, 0));  // bottom
  mb.AddQuad(p[3], p[2], p[6], p[7], glm::vec3(0, 0, 1));   // +z
  mb.AddQuad(p[1], p[0], p[4], p[5], glm::vec3(0, 0, -1));  // -z
  mb.AddQuad(p[2], p[1], p[5], p[6], glm::vec3(1, 0, 0));   // +x
  mb.AddQuad(p[0], p[3], p[7], p[4], glm::vec3(-1, 0, 0));  // -x
  return mb;
}

const MeshBuilder& UnitPrismBuilder() {
  static MeshBuilder mb;
  if (!mb.IsEmpty())
    return mb;
  glm::vec3 b0(-0.5f, 0.0f, -0.5f), b1(0.5f, 0.0f, -0.5f), b2(0.5f, 0.0f, 0.5f),
      b3(-0.5f, 0.0f, 0.5f), r0(-0.5f, 1.0f, 0.0f), r1(0.5f, 1.0f, 0.0f);
  glm::vec3 n_front = glm::normalize(glm::vec3(0.0f, 0.5f, 1.0f));
  glm::vec3 n_back = glm::normalize(glm::vec3(0.0f, 0.5f, -1.0f));
  mb.AddQuad(b3, b2, r1, r0, n_front);                  // +z roof slope
  mb.AddQuad(b1, b0, r0, r1, n_back);                   // -z roof slope
  mb.AddTriangle(b2, b1, r1, glm::vec3(1, 0, 0));       // +x gable end
  mb.AddTriangle(b0, b3, r0, glm::vec3(-1, 0, 0));      // -x gable end
  mb.AddQuad(b0, b1, b2, b3, glm::vec3(0, -1, 0));      // bottom
  return mb;
}

std::shared_ptr<VertexObject> CreateGround(float half_size) {
  MeshBuilder mb;
  float h = half_size;
  mb.AddQuad(glm::vec3(-h, 0.0f, -h), glm::vec3(-h, 0.0f, h),
             glm::vec3(h, 0.0f, h), glm::vec3(h, 0.0f, -h),
             glm::vec3(0.0f, 1.0f, 0.0f));
  return mb.Build();
}
}  // namespace CityMeshes
}  // namespace GLOO
