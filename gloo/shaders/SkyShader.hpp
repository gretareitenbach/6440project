#ifndef GLOO_SKY_SHADER_H_
#define GLOO_SKY_SHADER_H_

#include "ShaderProgram.hpp"

#include "gloo/VertexObject.hpp"

namespace GLOO {
// Full-screen vertical gradient drawn behind everything (at the far plane).
class SkyShader : public ShaderProgram {
 public:
  SkyShader();
  void SetVertexObject(const VertexObject& obj) const;
};
}  // namespace GLOO

#endif
