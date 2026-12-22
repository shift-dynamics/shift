// The grids of the wetness of the bodies a liquid meets (shift::gui::
// WetSurfaces): WetHeader, then a WetGrid per body, in the buffer bound at
// WET_GRIDS_BINDING; and a cell of each, vec2 (soak, time since last wet),
// in the buffer bound at WET_CELLS_BINDING. Defines WET_CELLS_WRITABLE to
// write the cells.

struct WetGrid {
  mat4 world_to_grid; // world to cell coordinates: cell i spans [i, i + 1)
  mat4 grid_to_world;
  ivec4 dims;         // cells along x, y, z; w: its first cell
  vec4 params;        // x: cell size (m), y: the rate its time passes
};

layout(std430, binding = WET_GRIDS_BINDING) readonly buffer WetGrids {
  vec4 wet_times;        // x: run-off (s), y: evaporation (s), z: grids,
                         // w: 1 to dry all first
  vec4 wet_frame;        // x: time step (s), y: reach of a particle (m),
                         // z: cells in all
  vec4 wet_still;        // still water: x: level (z, down), y: 1 if any
  vec4 wet_still_extent; // x0, x1, y0, y1
  vec4 wet_still_box;    // x0, x1, y0, y1 of the liquid's box
  WetGrid wet_grids[];
};

#ifdef WET_CELLS_WRITABLE
layout(std430, binding = WET_CELLS_BINDING) buffer WetCells {
#else
layout(std430, binding = WET_CELLS_BINDING) readonly buffer WetCells {
#endif
  vec2 wet_cells[];
};
