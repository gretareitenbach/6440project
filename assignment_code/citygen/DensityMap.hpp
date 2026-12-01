#ifndef CITY_DENSITY_MAP_H_
#define CITY_DENSITY_MAP_H_

#include <vector>

#include <glm/glm.hpp>

namespace GLOO {
// Population density in [0, 1] over the ground plane. Parish & Muller read
// this from an input image; we synthesize one from a few Gaussian "town
// centers" plus fractal value noise so every seed gives a different city.
class DensityMap {
 public:
  void Generate(unsigned int seed, float city_radius);
  float Sample(const glm::vec2& p) const;

 private:
  float ValueNoise(const glm::vec2& p) const;

  struct Center {
    glm::vec2 position;
    float sigma;
    float weight;
  };
  std::vector<Center> centers_;
  unsigned int seed_ = 1;
  float city_radius_ = 24.0f;
};
}  // namespace GLOO

#endif
