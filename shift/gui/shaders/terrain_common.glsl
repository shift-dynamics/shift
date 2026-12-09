// shared by terrain.tesc and terrain.tese: the terrain surface evaluated
// from its control points, as terrain::Basic::LocalZ does for the physics;
// and by terrain.frag (mesh.frag with TERRAIN), which has its own Frame

#ifndef TERRAIN
layout(std140, binding = 0) uniform Frame {
  mat4 view_projection;
  mat4 inverse_view_projection;
  vec4 camera_position;
  vec4 sun_direction;
  vec4 sun_color;
  vec4 sky_zenith;
  vec4 sky_horizon;
  vec4 floor_params;
} frame;
#endif

layout(std140, binding = 6) uniform Terrain {
  mat4 pose;         // terrain frame to world
  vec4 extent;       // x, y extent (m), patches along x, y
  vec4 tessellation; // x = pixels per unit angle, y = pixels per triangle
                     // edge, z = maximum level
  vec4 scale;        // x, y spacing of the control points (m)
  ivec4 samples;     // control points along x, y; z = 1 for the cubic
                     // B-spline, 0 for bilinear, 2 for Catmull-Rom; w = side
                     // of the tiles of a sparse terrain, 0 if not
  // of a sparse terrain, each level (SceneTerrain::Level): its control
  // points along x, y, tiles along x, the first entry of its table in
  // tiles.data
  ivec4 levels[12];
  ivec4 level_count; // x: levels, 1 for a dense terrain
} terrain;

// the control points: z (down) of the terrain frame, read exactly; of a
// sparse terrain, its tiles side by side, tiles.header.w a row
layout(binding = 7) uniform sampler2D control_points;

// of a sparse terrain: header = the entries of the tables, 0, patches drawn,
// tiles in a row of control_points; then data, the tables of the levels, the
// index of each tile (x fastest) in control_points or -1, then each patch
// drawn, two ints (terrain.vert)
layout(std430, binding = 10) readonly buffer TerrainTiles {
  ivec4 header;
  int data[];
} tiles;

// the z of a missing control point (SceneTerrain::kMissingZ)
const float kMissingZ = 3.0e38;

float Control(int l, int i, int j) {
  int size = terrain.samples.w;
  if(size == 0) {
    return texelFetch(control_points, ivec2(i, j), 0).x;
  }
  ivec4 level = terrain.levels[l];
  ivec2 t = ivec2(i, j) / size;
  int slot = tiles.data[level.w + t.y * level.z + t.x];
  if(slot < 0) {
    return kMissingZ;
  }
  int row = tiles.header.w;
  ivec2 texel = ivec2(slot % row, slot / row) * size + ivec2(i, j) - t * size;
  return texelFetch(control_points, texel, 0).x;
}

// control points along x and y of level l
ivec2 LevelSamples(int l) {
  return terrain.samples.w == 0 ? terrain.samples.xy : terrain.levels[l].xy;
}

// the indices and weights of the control points of the map that give index
// k along an axis of n, as in terrain::Basic::ControlZ
void Along(int k, int n, bool bicubic, out ivec2 index, out vec2 weight) {
  if(!bicubic || n < 2 || (k >= 0 && k < n)) {
    index = ivec2(clamp(k, 0, n - 1));
    weight = vec2(1.0, 0.0);
  } else if(k < 0) {
    index = ivec2(0, 1);
    weight = vec2(2.0, -1.0);
  } else {
    index = ivec2(n - 1, n - 2);
    weight = vec2(2.0, -1.0);
  }
}

// control point (i, j) of level l: beyond the map, the sample of its edge
// for the bilinear surface, and for the bicubic the control point
// extrapolated linearly by one more along each axis (the natural end
// condition); kMissingZ if one it needs is missing
float ControlZ(int l, int i, int j) {
  bool bicubic = terrain.samples.z == 1;
  ivec2 n = LevelSamples(l);
  ivec2 ii, jj;
  vec2 wi, wj;
  Along(i, n.x, bicubic, ii, wi);
  Along(j, n.y, bicubic, jj, wj);
  float c = Control(l, ii.x, jj.x);
  if(c >= kMissingZ) {
    return kMissingZ;
  }
  float z = wi.x * wj.x * c;
  if(wi.y != 0.0) {
    c = Control(l, ii.y, jj.x);
    if(c >= kMissingZ) {
      return kMissingZ;
    }
    z += wi.y * wj.x * c;
  }
  if(wj.y != 0.0) {
    c = Control(l, ii.x, jj.y);
    if(c >= kMissingZ) {
      return kMissingZ;
    }
    z += wi.x * wj.y * c;
    if(wi.y != 0.0) {
      c = Control(l, ii.y, jj.y);
      if(c >= kMissingZ) {
        return kMissingZ;
      }
      z += wi.y * wj.y * c;
    }
  }
  return z;
}

// uniform cubic B-spline basis b and its derivative db at a in [0, 1)
void Basis(float a, out vec4 b, out vec4 db) {
  float a2 = a * a;
  float a3 = a2 * a;
  b = vec4(1.0 - 3.0 * a + 3.0 * a2 - a3, 4.0 - 6.0 * a2 + 3.0 * a3,
           1.0 + 3.0 * a + 3.0 * a2 - 3.0 * a3, a3) / 6.0;
  db = vec4(-3.0 + 6.0 * a - 3.0 * a2, -12.0 * a + 9.0 * a2,
            3.0 + 6.0 * a - 9.0 * a2, 3.0 * a2) / 6.0;
}

// Catmull-Rom basis b and its derivative db at a in [0, 1): the cubic that
// passes through the control points, with the slopes of their neighbours
void CatmullRomBasis(float a, out vec4 b, out vec4 db) {
  float a2 = a * a;
  float a3 = a2 * a;
  b = vec4(-a + 2.0 * a2 - a3, 2.0 - 5.0 * a2 + 3.0 * a3,
           a + 4.0 * a2 - 3.0 * a3, -a2 + a3) * 0.5;
  db = vec4(-1.0 + 4.0 * a - 3.0 * a2, -10.0 * a + 9.0 * a2,
            1.0 + 8.0 * a - 9.0 * a2, -2.0 * a + 3.0 * a2) * 0.5;
}

// z (down) of the surface of level l over cell i at f in it (0 to 1 along
// x and y), and its slopes dz/dx, dz/dy; false where the level lacks a
// control point about it (terrain::Basic::CellZ)
bool CellZ(int l, ivec2 i, vec2 f, vec2 scale, out float z, out vec2 slope) {
  z = kMissingZ;
  slope = vec2(0.0);
  if(terrain.samples.z == 0) { // bilinear
    float z00 = ControlZ(l, i.x, i.y), z10 = ControlZ(l, i.x + 1, i.y);
    float z01 = ControlZ(l, i.x, i.y + 1), z11 = ControlZ(l, i.x + 1, i.y + 1);
    if(max(max(z00, z10), max(z01, z11)) >= kMissingZ) {
      return false;
    }
    slope = vec2(mix(z10 - z00, z11 - z01, f.y),
                 mix(z01 - z00, z11 - z10, f.x)) / scale;
    z = mix(mix(z00, z10, f.x), mix(z01, z11, f.x), f.y);
    return true;
  }
  // the 4 x 4 control points around the cell
  vec4 bs, dbs, bt, dbt;
  if(terrain.samples.z == 2) { // through the samples (deformable terrain)
    CatmullRomBasis(f.x, bs, dbs);
    CatmullRomBasis(f.y, bt, dbt);
  } else {
    Basis(f.x, bs, dbs);
    Basis(f.y, bt, dbt);
  }
  float sum = 0.0;
  vec2 dz = vec2(0.0);
  for(int b = 0; b < 4; b++) {
    for(int a = 0; a < 4; a++) {
      float c = ControlZ(l, i.x - 1 + a, i.y - 1 + b);
      if(c >= kMissingZ) {
        return false;
      }
      sum += bs[a] * bt[b] * c;
      dz.x += dbs[a] * bt[b] * c;
      dz.y += bs[a] * dbt[b] * c;
    }
  }
  z = sum;
  slope = dz / scale;
  return true;
}

// z (down) of the surface of level l at xy of the terrain frame and its
// slopes; false where the level lacks a control point about xy, or xy is
// beyond its control points and it is not the coarsest. On the side of a
// cell that lacks them, the end of the cell before it (terrain::Basic::
// LevelZ).
bool LevelZ(int l, vec2 xy, out float z, out vec2 slope) {
  z = kMissingZ;
  slope = vec2(0.0);
  vec2 scale = terrain.scale.xy * exp2(float(l));
  vec2 u = xy / scale;
  vec2 last = vec2(LevelSamples(l) - 1);
  if(l + 1 < terrain.level_count.x &&
     (any(lessThan(u, vec2(0.0))) || any(greaterThan(u, last)))) {
    return false;
  }
  ivec2 i = ivec2(floor(u));
  vec2 f = u - vec2(i);
  if(CellZ(l, i, f, scale, z, slope)) {
    return true;
  }
  if(f.x == 0.0 && CellZ(l, i - ivec2(1, 0), vec2(1.0, f.y), scale, z, slope)) {
    return true;
  }
  if(f.y == 0.0 && CellZ(l, i - ivec2(0, 1), vec2(f.x, 1.0), scale, z, slope)) {
    return true;
  }
  return f.x == 0.0 && f.y == 0.0 &&
         CellZ(l, i - ivec2(1, 1), vec2(1.0), scale, z, slope);
}

// z (down) of the surface at xy of the terrain frame and its slopes
// dz/dx, dz/dy: of the finest level with the control points about xy, as
// terrain::Basic::LocalZ finds it
float LocalZ(vec2 xy, out vec2 slope) {
  float z;
  for(int l = 0; l < terrain.level_count.x; l++) {
    if(LevelZ(l, xy, z, slope)) {
      return z;
    }
  }
  slope = vec2(0.0);
  return kMissingZ;
}

// a point of the surface over xy of the terrain frame, in world coordinates
vec3 SurfacePoint(vec2 xy) {
  vec2 slope;
  float z = LocalZ(xy, slope);
  return (terrain.pose * vec4(xy, z, 1.0)).xyz;
}
