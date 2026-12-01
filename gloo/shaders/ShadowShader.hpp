#ifndef GLOO_SHADOW_SHADER_H_
#define GLOO_SHADOW_SHADER_H_

#include "ShaderProgram.hpp"

namespace GLOO {
    class ShadowShader : public ShaderProgram {
    public:
        ShadowShader();
        void SetTargetNode(const SceneNode& node,
            const glm::mat4& model_matrix) const override;
        void SetLightMatrix(const glm::mat4& matrix) const;

    private:
        void AssociateVertexArray(VertexArray& vertex_array) const;
    };
}  // namespace GLOO

#endif