// Headless preview / benchmark for the city generator (no OpenGL needed).
//
// Writes a top-down SVG of the roads, water, rejected proposals and building
// footprints, and prints generation stats. Handy for checking the algorithm
// and for making figures for the write-up.
//
// Build from the project root (any C++11 compiler):
//   g++ -O2 -std=c++11 -I. -Iexternal/src/glm-0.9.9.8 tools/preview_city.cpp
//       assignment_code/citygen/Geometry2D.cpp
//       assignment_code/citygen/DensityMap.cpp
//       assignment_code/citygen/WaterMap.cpp
//       assignment_code/citygen/RoadNetwork.cpp
//       assignment_code/citygen/BuildingPlacer.cpp -o preview_city
//   (all on one line)
//
// Usage:
//   ./preview_city <out.svg> [seed] [grid|organic] [river 0|1] [max_segments]
//   ./preview_city --bench            (prints a timing CSV)

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "assignment_code/citygen/CityParams.hpp"
#include "assignment_code/citygen/DensityMap.hpp"
#include "assignment_code/citygen/WaterMap.hpp"
#include "assignment_code/citygen/RoadNetwork.hpp"
#include "assignment_code/citygen/BuildingPlacer.hpp"

using namespace GLOO;

static const char* kConstraintColors[] = {"#3a3a3a", "#d62728", "#1f77b4",
                                          "#9467bd", "#2ca02c", "#ff7f0e"};

static void WriteSvg(const char* path, const CityParams& params,
                     const DensityMap& density, const WaterMap& water,
                     const RoadNetwork& roads, const BuildingPlacer& placer,
                     bool color_by_constraint) {
  FILE* f = std::fopen(path, "w");
  if (!f) {
    std::perror(path);
    return;
  }
  float R = params.city_radius;
  const int kSize = 1000;
  float s = kSize / (2.0f * R);
  auto X = [&](float x) { return (x + R) * s; };
  auto Y = [&](float y) { return (y + R) * s; };
  std::fprintf(f,
               "<svg xmlns='http://www.w3.org/2000/svg' width='%d' "
               "height='%d'>\n<rect width='100%%' height='100%%' "
               "fill='#f4f1ea'/>\n",
               kSize, kSize);

  // Density as a coarse heat map.
  const int kCells = 50;
  for (int i = 0; i < kCells; i++)
    for (int j = 0; j < kCells; j++) {
      glm::vec2 p(-R + (i + 0.5f) * 2 * R / kCells,
                  -R + (j + 0.5f) * 2 * R / kCells);
      float d = density.Sample(p);
      std::fprintf(f,
                   "<rect x='%.1f' y='%.1f' width='%.1f' height='%.1f' "
                   "fill='#e8a33d' fill-opacity='%.2f'/>\n",
                   X(p.x) - kSize / (2.0f * kCells),
                   Y(p.y) - kSize / (2.0f * kCells), (float)kSize / kCells,
                   (float)kSize / kCells, 0.35f * d);
    }

  if (water.IsEnabled()) {
    std::fprintf(f, "<polyline fill='none' stroke='#6fa8dc' "
                    "stroke-linecap='round' stroke-width='%.1f' points='",
                 2 * water.GetHalfWidth() * s);
    for (const glm::vec2& p : water.GetCenterline())
      std::fprintf(f, "%.1f,%.1f ", X(p.x), Y(p.y));
    std::fprintf(f, "'/>\n");
  }

  for (const Building& b : placer.GetBuildings()) {
    glm::vec2 c[4];
    b.footprint.GetCorners(c);
    std::fprintf(f,
                 "<polygon points='%.1f,%.1f %.1f,%.1f %.1f,%.1f %.1f,%.1f' "
                 "fill='#8c8c9c' fill-opacity='%.2f'/>\n",
                 X(c[0].x), Y(c[0].y), X(c[1].x), Y(c[1].y), X(c[2].x),
                 Y(c[2].y), X(c[3].x), Y(c[3].y),
                 0.35f + 0.6f * b.height / params.max_height);
  }

  for (const RejectedProposal& r : roads.GetRejected()) {
    if (r.reason != RejectReason::Water)
      continue;
    std::fprintf(f,
                 "<line x1='%.1f' y1='%.1f' x2='%.1f' y2='%.1f' "
                 "stroke='#ff00aa' stroke-width='1.5' stroke-dasharray='3,2'/>\n",
                 X(r.a.x), Y(r.a.y), X(r.b.x), Y(r.b.y));
  }

  for (const RoadSegment& seg : roads.GetSegments()) {
    glm::vec2 a = roads.PositionA(seg), b = roads.PositionB(seg);
    const char* color = color_by_constraint
                            ? kConstraintColors[(int)seg.constraint]
                            : (seg.highway ? "#222222" : "#555555");
    float w = (seg.highway ? params.highway_width : params.street_width) * s;
    std::fprintf(f,
                 "<line x1='%.1f' y1='%.1f' x2='%.1f' y2='%.1f' stroke='%s' "
                 "stroke-width='%.1f' stroke-linecap='round'/>\n",
                 X(a.x), Y(a.y), X(b.x), Y(b.y), color, w);
  }
  std::fprintf(f, "</svg>\n");
  std::fclose(f);
}

static void Run(const CityParams& params, DensityMap& density, WaterMap& water,
                RoadNetwork& roads, BuildingPlacer& placer) {
  density.Generate(params.seed, params.city_radius);
  water.Generate(params.seed, params.city_radius, params.river);
  roads.Generate(params, density, water);
  placer.Generate(params, density, water, roads);
}

int main(int argc, char** argv) {
  CityParams params;
  DensityMap density;
  WaterMap water;
  RoadNetwork roads;
  BuildingPlacer placer;

  if (argc >= 2 && std::strcmp(argv[1], "--bench") == 0) {
    std::printf("max_segments,city_radius,segments,buildings,road_ms,building_ms\n");
    int sizes[] = {250, 500, 1000, 2000, 4000, 8000, 16000};
    for (int n : sizes) {
      params.max_segments = n;
      params.city_radius = 24.0f * std::sqrt(n / 2000.0f) + 4.0f;
      params.min_street_density = 0.0f;
      Run(params, density, water, roads, placer);
      std::printf("%d,%.1f,%d,%d,%.2f,%.2f\n", n, params.city_radius,
                  (int)roads.GetSegments().size(),
                  (int)placer.GetBuildings().size(),
                  roads.GetStats().milliseconds, placer.GetStats().milliseconds);
    }
    return 0;
  }
  if (argc < 2) {
    std::fprintf(stderr,
                 "usage: %s out.svg [seed] [grid|organic] [river 0|1] "
                 "[max_segments] [color_by_constraint 0|1]\n",
                 argv[0]);
    return 1;
  }
  if (argc > 2) params.seed = (unsigned)std::atoi(argv[2]);
  if (argc > 3)
    params.pattern = std::string(argv[3]) == "organic" ? RoadPattern::Organic
                                                       : RoadPattern::Grid;
  if (argc > 4) params.river = std::atoi(argv[4]) != 0;
  if (argc > 5) params.max_segments = std::atoi(argv[5]);
  bool color = argc > 6 && std::atoi(argv[6]) != 0;

  Run(params, density, water, roads, placer);
  WriteSvg(argv[1], params, density, water, roads, placer, color);

  const RoadStats& rs = roads.GetStats();
  const BuildingStats& bs = placer.GetStats();
  std::printf(
      "segments %d (none %d, cut %d, snapped %d, extended %d, water-adjusted "
      "%d, bridge %d) | proposals %d | rejected water %d, angle %d, overlap %d, other %d "
      "| %.2f ms\n",
      rs.accepted, rs.by_constraint[0], rs.by_constraint[1], rs.by_constraint[2],
      rs.by_constraint[3], rs.by_constraint[4], rs.by_constraint[5], rs.proposals, rs.rejected_water,
      rs.rejected_angle, rs.rejected_overlap, rs.rejected_other, rs.milliseconds);
  std::printf("buildings %d of %d lots (road %d, water %d, overlap %d, density "
              "%d) | %.2f ms\n",
              bs.placed, bs.lots_tried, bs.rejected_road, bs.rejected_water,
              bs.rejected_overlap, bs.rejected_density, bs.milliseconds);
  return 0;
}
