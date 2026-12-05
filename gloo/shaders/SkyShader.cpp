#include "SkyShader.hpp"

#include <stdexcept>

namespace GLOO {
SkyShader::SkyShader()
    : ShaderProgram(std::unordered_map<GLenum, std::string>{
          {GL_VERTEX_SHADER, "sky.vert"}, {GL_FRAGMENT_SHADER, "sky.frag"}}) {
}

void SkyShader::SetVertexObject(const VertexObject& obj) const {
  const VertexArray& vertex_array = obj.GetVertexArray();
  if (!vertex_array.HasPositionBuffer()) {
    throw std::runtime_error("Sky shader requires vertex positions!");
  }
  vertex_array.LinkPositionBuffer(GetAttributeLocation("vertex_ndc_position"));
}
}  // namespace GLOO
