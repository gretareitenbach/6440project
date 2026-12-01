# 6.4400 Final Project: Procedural City Generation
(ReadMe created by Claude Code)

Greta Reitenbach and Karsten Skildheim

A road network grown with the extended L-system of Parish & Müller,
*Procedural Modeling of Cities* (SIGGRAPH 2001), with box buildings on lots
along the roads, rendered with the course's GLOO framework (Phong shading +
shadow mapping from assignment 5).

## Build and run

1. Open CMake-GUI. Source = this folder (the one with `CMakeLists.txt`),
   build = `build/citygen`.
2. Configure (Visual Studio, x64), then Generate. The `CMakeLists.txt` now
   sets `CMAKE_POLICY_VERSION_MINIMUM = 3.5` itself. If CMake 4 still
   complains about GLFW, add that entry by hand like before.
3. Open `build/citygen/6440project.sln`, select **Release**, make `citygen`
   the startup project, and build.
4. Run `citygen.exe`. It finds the shaders by searching upward for
   `gloo.cfg`, so run it from somewhere inside this folder.

On Mac/Linux: `mkdir -p build && cd build && cmake .. && make && ./citygen`.

After adding a new `.cpp` under `assignment_code/citygen/`, re-run CMake
(Configure + Generate) and reload the solution.

## Controls

| Input | Action |
|---|---|
| Left-drag | rotate camera |
| Right-drag / scroll | zoom |
| Middle-drag | pan |
| H | hide / show the panel (for clean screenshots) |

The **City Generator** panel changes the seed, grid vs. organic pattern, the
river, segment budget, every global-goal and local-constraint parameter, and
building settings. With **Live update** on, the city regenerates as you drag.

Useful view options for the check-in and demo:

- **Color roads by constraint**: unchanged (asphalt), cut at a crossing
  (red), snapped to an intersection (blue), extended to meet a road
  (purple), bent along the shore (green), bridge (orange).
- **Show rejected proposals**: magenta = rejected by the water, yellow =
  rejected for a sharp angle or overlap.
- **Benchmark**: times road and lot generation for growing city sizes and
  writes `timing.csv` (for the generation-time vs. city-size graph).

## How it works

`assignment_code/citygen/`

| File | What it does |
|---|---|
| `CityParams.hpp` | Every tunable parameter, with comments |
| `DensityMap.*` | Population density in [0, 1]: Gaussian town centers + value noise |
| `WaterMap.*` | Meandering river (centerline + half-width) and overlap tests |
| `RoadNetwork.*` | **The core algorithm**: proposal queue, global goals, local constraints |
| `BuildingPlacer.*` | Lots along both sides of every road, box buildings with density-driven height |
| `Geometry2D.*`, `SpatialGrid.hpp`, `Random.hpp` | 2D segment/rectangle math, uniform grid for nearby queries, deterministic RNG |
| `CityMeshes.*` | Builds road/water/ground meshes and the shared unit box |
| `CityNode.*` | Scene node that owns a generated city and rebuilds its children |
| `SunNode.*` | Shadow-casting directional light with azimuth/elevation |
| `CityGenApp.*`, `main.cpp` | Application, camera, lights, ImGui panel |

**Road growth** (`RoadNetwork::Generate`). P&M's L-system is implemented in
its equivalent priority-queue form. The queue starts with two highways leaving
the origin. Each step pops the proposal with the smallest time and runs the
local constraints. An accepted proposal is added to the graph, and if it was
not cut or snapped, the global goals push its successors.

**Global goals** (`ApplyGlobalGoals`):
- *Grid*: roads continue straight and branch at exactly 90°. Streets are
  half a highway long, so crossing streets meet on a lattice.
- *Organic*: highways cast `highway_samples` rays within ±`organic_angle` and
  follow the most populated one. Streets wander by a random angle.
- *Density*: branching probability is scaled by population, streets stop
  below `min_street_density`, and streets start `street_delay` steps after
  highways so the highways spread out first.

**Local constraints** (`ApplyLocalConstraints`), in order:
1. *Water*: streets that touch the river are **rejected**. Highways may
   **bridge** it if the far bank is within `max_bridge_widths` (toggle
   "Highway bridges"), or else **bend** up to `max_water_turn` to run along
   the shore.
2. *Intersection*: if the proposal crosses an existing road, it is **cut**
   at the first crossing. The crossed road is split there, so the crossing
   becomes a real graph node.
3. *Snap*: if the proposal ends within `snap_radius` of an existing
   intersection, it **snaps** onto it.
4. *Extend*: if it ends just short of a road, it is **extended** to meet it
   (a variant of snapping from P&M).

Cut, snapped and extended segments stop growing, which closes off blocks.
Proposals that would create sliver angles, duplicate edges, or roads running
right alongside another road are rejected.

**Buildings** (`BuildingPlacer`): as scoped in the proposal, we place lots on
both sides of each road instead of extracting enclosed blocks. A lot is kept
if it does not overlap any road, the river, or an earlier lot (oriented-rectangle
SAT test). Height grows with density, with occasional towers. Each building is
its own scene node whose Transform scales, rotates and translates a shared unit
box (T·R·S), so the target hierarchical buildings can be built by adding child
nodes under it.

## Changes to the GLOO starter code

- `SceneNode::ClearChildren()`, so a city can be regenerated.
- `ArcBallCameraNode`: far plane 500, and the camera ignores the mouse while
  it is over the ImGui panel.
- `Renderer`: the shadow frustum covers the whole city (±44 units), and the
  assignment 5 depth-map corner view is turned off.
- `phong.frag`: depth bias rescaled for the deeper light frustum, plus 3×3
  PCF for softer shadow edges.

## Headless preview / benchmark tool

`tools/preview_city.cpp` runs the generator without OpenGL and writes a
top-down SVG (roads, river, rejected proposals, building footprints, density
heat map). It is useful for write-up figures. Build instructions are at the
top of the file.

## References

- Y. I. H. Parish and P. Müller. *Procedural Modeling of Cities.* SIGGRAPH 2001.
- 6.4400 lectures: Transformations, Hierarchical Modeling; assignment 5
  (shadow mapping) and the GLOO starter code.
