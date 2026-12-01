#ifndef CITY_SPATIAL_GRID_H_
#define CITY_SPATIAL_GRID_H_

#include <unordered_map>
#include <vector>
#include <cmath>
#include <cstdint>

#include <glm/glm.hpp>

namespace GLOO {
// Uniform grid that buckets item ids by bounding box. Local-constraint checks
// only look at nearby roads/buildings, so generation stays close to linear in
// the number of segments instead of quadratic.
class SpatialGrid {
 public:
  explicit SpatialGrid(float cell_size = 1.0f)
      : cell_size_(cell_size), stamp_(0) {
  }

  void Clear(float cell_size) {
    cell_size_ = cell_size;
    cells_.clear();
    seen_.clear();
    stamp_ = 0;
  }

  void Insert(int id, glm::vec2 lo, glm::vec2 hi) {
    int x0, y0, x1, y1;
    CellRange(lo, hi, x0, y0, x1, y1);
    for (int x = x0; x <= x1; x++)
      for (int y = y0; y <= y1; y++)
        cells_[Key(x, y)].push_back(id);
    if ((int)seen_.size() <= id) {
      seen_.resize(id + 1, 0);
    }
  }

  // Appends every id whose box may overlap [lo, hi] (each id at most once).
  void Query(glm::vec2 lo, glm::vec2 hi, std::vector<int>& out) {
    out.clear();
    stamp_++;
    int x0, y0, x1, y1;
    CellRange(lo, hi, x0, y0, x1, y1);
    for (int x = x0; x <= x1; x++)
      for (int y = y0; y <= y1; y++) {
        auto it = cells_.find(Key(x, y));
        if (it == cells_.end())
          continue;
        for (int id : it->second) {
          if (seen_[id] != stamp_) {
            seen_[id] = stamp_;
            out.push_back(id);
          }
        }
      }
  }

 private:
  static int64_t Key(int x, int y) {
    return ((int64_t)x << 32) ^ (int64_t)(uint32_t)y;
  }
  void CellRange(glm::vec2 lo, glm::vec2 hi, int& x0, int& y0, int& x1,
                 int& y1) const {
    x0 = (int)std::floor(lo.x / cell_size_);
    y0 = (int)std::floor(lo.y / cell_size_);
    x1 = (int)std::floor(hi.x / cell_size_);
    y1 = (int)std::floor(hi.y / cell_size_);
  }

  float cell_size_;
  std::unordered_map<int64_t, std::vector<int>> cells_;
  std::vector<unsigned int> seen_;
  unsigned int stamp_;
};
}  // namespace GLOO

#endif
