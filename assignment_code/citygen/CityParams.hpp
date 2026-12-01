#ifndef CITY_PARAMS_H_
#define CITY_PARAMS_H_

namespace GLOO {
// Global street pattern used by the global goals (Parish & Muller, Sec. 3.2).
enum class RoadPattern { Grid = 0, Organic = 1 };

// Every tunable number of the generator lives here so the ImGui panel and the
// headless preview tool can share them. Units are "world units" (roughly
// 10 m each); the city occupies the square [-city_radius, city_radius]^2 on
// the ground plane (x, z).
struct CityParams {
  // ---- General ----
  unsigned int seed = 1;
  RoadPattern pattern = RoadPattern::Grid;
  bool river = true;
  float city_radius = 24.0f;
  int max_segments = 2000;

  // ---- Global goals ----
  float highway_length = 2.4f;
  float street_length = 1.2f;  // grid blocks are highway_length / 2
  float highway_branch_prob = 0.06f;  // highway -> new perpendicular highway
  float street_branch_prob = 0.75f;   // scaled by population density
  float organic_angle_deg = 16.0f;    // max deviation per organic segment
  int highway_samples = 7;            // rays tested when following density
  int street_delay = 6;  // streets wait so highways spread first
  float min_street_density = 0.12f;  // streets stop growing below this

  // ---- Local constraints ----
  float snap_radius = 0.45f;          // "ends near an intersection" distance
  float min_intersection_angle_deg = 30.0f;
  float max_water_turn_deg = 60.0f;   // highways may bend this far along shore
  bool highway_bridges = true;  // highways may cross water if the span is short
  float max_bridge_widths = 2.0f;  // max bridge span, in river widths

  // ---- Rendering widths ----
  float highway_width = 0.30f;
  float street_width = 0.16f;

  // ---- Buildings / lots ----
  bool buildings = true;
  float lot_width = 0.55f;   // along the road
  float lot_depth = 0.55f;   // away from the road
  float lot_gap = 0.08f;
  float setback = 0.06f;
  float min_building_density = 0.12f;
  float min_height = 0.25f;
  float max_height = 3.0f;
};
}  // namespace GLOO

#endif
