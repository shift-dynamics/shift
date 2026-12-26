// The grids of the wetness sensors (shift::core::sensor::Wetness), as the
// viewer uploads them (shift::gui::WetSurfaces): in the buffer bound at
// WET_GRIDS_BINDING, the number of grids, a WetGrid each, then the surface
// cell of each cell of each grid (-1 none); in the buffer bound at
// WET_CELLS_BINDING, each surface cell's soak and the drying time at which
// it was last wet (1e30 while it is).

struct WetGrid {
  mat4 world_to_grid; // world to cell coordinates: cell i spans [i, i + 1)
  mat4 grid_to_world;
  ivec4 dims;         // cells along x, y, z; w: its first slot
  vec4 params;        // x: cell size (m), y: the body's drying clock (s),
                      // z: run-off time (s), w: evaporation time (s)
  vec4 origin;        // xyz: the grid's origin in the body (m)
};

const int kWetGrids = 64;

layout(std430, binding = WET_GRIDS_BINDING) readonly buffer WetGrids {
  ivec4 wet_count; // x: grids
  WetGrid wet_grids[kWetGrids];
  int wet_slots[];
};

layout(std430, binding = WET_CELLS_BINDING) readonly buffer WetCells {
  vec2 wet_cells[];
};
