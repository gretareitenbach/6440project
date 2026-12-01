#include "BuildingPlacer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "Random.hpp"
#include "SpatialGrid.hpp"

namespace GLOO {
void BuildingPlacer::Generate(const CityParams& params,
                              const DensityMap& density,
                              const WaterMap& water,
                              const RoadNetwork& roads) {
  auto start_time = std::chrono::steady_clock::now();
  buildings_.clear();
  stats_ = BuildingStats();
  if (!params.buildings) {
    return;
  }

  Random rng(params.seed * 31337u + 5u);
  const auto& segments = roads.GetSegments();

  // Roads in a grid so each lot only checks the roads around it.
  float cell = params.highway_length;
  SpatialGrid road_grid(cell);
  for (size_t i = 0; i < segments.size(); i++) {
    glm::vec2 a = roads.PositionA(segments[i]), b = roads.PositionB(segments[i]);
    road_grid.Insert((int)i, glm::min(a, b), glm::max(a, b));
  }
  SpatialGrid building_grid(cell);
  std::vector<int> nearby;

  for (size_t si = 0; si < segments.size(); si++) {
    const RoadSegment& seg = segments[si];
    glm::vec2 a = roads.PositionA(seg), b = roads.PositionB(seg);
    float len = glm::length(b - a);
    if (len < 1e-4f)
      continue;
    glm::vec2 dir = (b - a) / len;
    glm::vec2 normal = Geometry2D::Perp(dir);
    float road_half = 0.5f * (seg.highway ? params.highway_width
                                          : params.street_width);

    for (int side = -1; side <= 1; side += 2) {
      // Walk along this side of the road, one lot at a time.
      float u = 0.5f * params.lot_width + params.lot_gap;
      while (u + 0.5f * params.lot_width < len) {
        float width = params.lot_width * rng.Uniform(0.75f, 1.0f);
        float depth = params.lot_depth * rng.Uniform(0.7f, 1.0f);
        float u_center = u;
        u += width + params.lot_gap;
        stats_.lots_tried++;

        Geometry2D::OrientedRect rect;
        rect.axis = dir;
        rect.half_width = 0.5f * width;
        rect.half_depth = 0.5f * depth;
        rect.center = a + dir * u_center +
                      normal * (float)side *
                          (road_half + params.setback + rect.half_depth);

        // Population decides whether anything gets built here at all.
        float pop = density.Sample(rect.center);
        if (pop < params.min_building_density ||
            rng.Uniform() > std::min(1.0f, pop * 1.6f + 0.15f)) {
          stats_.rejected_density++;
          continue;
        }
        if (std::fabs(rect.center.x) > params.city_radius ||
            std::fabs(rect.center.y) > params.city_radius) {
          continue;
        }

        // Must not overlap any road (including the setback).
        glm::vec2 corners[4];
        rect.GetCorners(corners);
        glm::vec2 lo = corners[0], hi = corners[0];
        for (int k = 1; k < 4; k++) {
          lo = glm::min(lo, corners[k]);
          hi = glm::max(hi, corners[k]);
        }
        float pad = 0.5f * params.highway_width + params.setback;
        road_grid.Query(lo - glm::vec2(pad), hi + glm::vec2(pad), nearby);
        bool blocked = false;
        for (int id : nearby) {
          const RoadSegment& other = segments[id];
          float other_half = 0.5f * (other.highway ? params.highway_width
                                                   : params.street_width);
          if (Geometry2D::RectSegmentDistance(rect, roads.PositionA(other),
                                              roads.PositionB(other)) <
              other_half + 0.5f * params.setback) {
            blocked = true;
            break;
          }
        }
        if (blocked) {
          stats_.rejected_road++;
          continue;
        }

        if (water.IsEnabled() && water.RectTouches(rect, params.setback)) {
          stats_.rejected_water++;
          continue;
        }

        // Must not overlap a building placed earlier.
        building_grid.Query(lo, hi, nearby);
        for (int id : nearby) {
          if (Geometry2D::RectsOverlap(rect, buildings_[id].footprint)) {
            blocked = true;
            break;
          }
        }
        if (blocked) {
          stats_.rejected_overlap++;
          continue;
        }

        // Taller buildings downtown (height grows faster than density).
        Building building;
        building.footprint = rect;
        building.density = pop;
        // A few random towers keep downtown from looking like a flat block.
        float spread = rng.Chance(0.15f) ? rng.Uniform(1.1f, 1.5f)
                                         : rng.Uniform(0.45f, 1.0f);
        building.height =
            params.min_height + (params.max_height - params.min_height) *
                                    std::pow(pop, 2.4f) * spread;
        building.variant = (int)(rng.Uniform() * 4.0f);
        buildings_.push_back(building);
        building_grid.Insert((int)buildings_.size() - 1, lo, hi);
        stats_.placed++;
      }
    }
  }

  auto end_time = std::chrono::steady_clock::now();
  stats_.milliseconds =
      std::chrono::duration<double, std::milli>(end_time - start_time).count();
}
}  // namespace GLOO
