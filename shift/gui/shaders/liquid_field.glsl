// The field of a liquid drawn by the ray tracer (raytrace.comp): the SPH
// estimate of the share of space the liquid fills,
//
//   phi(x) = sum_j V_j W(|x - x_j|, h),
//
// the "color field" of Mueller, Charypar and Gross (2003, Particle-based
// fluid simulation for interactive applications, SCA), with V_j = s^3 the
// volume of a particle at the spacing s and W the Wendland C2 kernel of the
// simulation (shift/core/sph). phi is about 1 inside the liquid, 0 outside
// and passes 1/2 near its free surface, which the ray tracer finds as the
// level set phi = 1/2. It is sampled at the centres of the voxels of a
// grid over the liquid and interpolated trilinearly between them. The
// kernel's h is that of the simulation times a smoothing factor
// (Viewport::set_liquid_smoothing): a wider kernel averages out the
// jitter of the particles at the free surface, and leaves phi about 1
// inside the liquid and 1/2 on a flat surface.
//
// Next to a wall, the particles hold only the liquid's side of the kernel,
// and phi falls to about 1/2 at the wall itself: the drawn surface would
// curl away from the wall and leave a gap of air along it. The markers on
// the walls (shift::core::sph, the bodies' markers) fill the wall's side:
// each adds its kernel times its wetness, min(1, 4 phi_l), with phi_l the
// field of the liquid alone at the marker, so that the markers under the
// liquid count as liquid and those above its surface, where phi_l is 0,
// add nothing.
//
// Built anew whenever the particles move, in passes, one shader each, that
// define LIQUID_STAGE and include this file:
//   0 (liquid_clear.comp): the field set to 0; the caustics' hash table
//     (raytrace.comp) emptied
//   1 (liquid_scatter.comp): each particle adds its kernel to the voxels
//     within its support 2h, in fixed point with atomic additions; run
//     again for the markers (control.z 1), each times its wetness (w of its
//     centre)
//   4 (liquid_wet.comp): after the particles' pass and before the
//     markers', the wetness of each marker, from the field of the liquid
//     alone, into w of its centre
//   2 (liquid_finalize.comp): the fixed point turned into floating point,
//     in place; with still water around the liquid (SphFluid's
//     still_water), the field faded from the liquid's to that of the still
//     water, phi_s = 1/2 + (z - level) / (2 dx) clamped to 0 and 1, across
//     the width w inside the sides of the liquid's box, phi = (1 - s) phi +
//     s phi_s with s = 1 - d / w at the distance d from the nearest side
//     (0 deeper in, 1 beyond the box): the waves of the liquid fade to
//     those of the still water, which carry them on (still_waves.glsl,
//     the level less their elevation in place of the level), and past the
//     box the field is the still water's, as liquid.glsl takes it beyond
//     the grid
//   3 (liquid_bricks.comp): for each brick of 8^3 voxels, the least and
//     greatest values that the trilinear field takes in it, and a bound on
//     the magnitude of its gradient there (a Lipschitz constant), from which
//     the ray tracer steps safely towards the surface or skips the brick

layout(local_size_x = 256) in;

layout(std140, binding = 0) uniform LiquidUniforms {
  vec4 box_min; // xyz: the corner of the grid (m, world), w: voxel size (m)
  ivec4 dims;   // voxels along x, y, z; w: particles in this dispatch
  ivec4 bricks; // bricks along x, y, z; w: voxels along a brick's edge
  vec4 kernel;  // x: h (m), y: a particle's volume V (m^3), z: the
                // constant of the kernel, 21 / (16 pi h^3), w: the scale
                // of the fixed point of pass 1
  ivec4 control; // x: 1 to clear the field in pass 0, y: entries of the
                 // caustics' hash table to clear (uvec4 each), z: 1 if the
                 // centres are markers, weighted by their wetness
  vec4 still;        // the still water around the liquid (pass 2): x: its
                     // level (z, down), y: 1 if any, z: the width inside
                     // the box's sides across which the liquid fades to it
  vec4 still_extent; // x0, x1, y0, y1 of the still water
  vec4 still_box;    // x0, x1, y0, y1 of the liquid's box
  vec4 wave_grid;    // the waves on the still water (still_waves.glsl)
  vec4 wave_dims;
} liquid;

layout(std430, binding = 1) buffer Field {
  uint field[]; // fixed point in passes 0 and 1, then float bits
};
layout(std430, binding = 2) buffer Bricks {
  vec4 bricks[]; // least, greatest, gradient bound, 0
};
#if LIQUID_STAGE == 4
layout(std430, binding = 3) buffer Centers {
#else
layout(std430, binding = 3) readonly buffer Centers {
#endif
  vec4 centers[]; // a particle's centre in the world; w: a marker's wetness
};
layout(std430, binding = 4) buffer Caustics {
  uvec4 caustics[];
};

// the share of the still water's field at q (x, y)
float StillShare(vec2 q) {
  if(liquid.still.y <= 0.0 || q.x < liquid.still_extent.x ||
     q.x > liquid.still_extent.y || q.y < liquid.still_extent.z ||
     q.y > liquid.still_extent.w) {
    return 0.0;
  }
  float d = min(min(q.x - liquid.still_box.x, liquid.still_box.y - q.x),
                min(q.y - liquid.still_box.z, liquid.still_box.w - q.y));
  if(d <= 0.0) {
    return 1.0;
  }
  return liquid.still.z > 0.0 ? clamp(1.0 - d / liquid.still.z, 0.0, 1.0)
                              : 0.0;
}

#if LIQUID_STAGE == 2 || LIQUID_STAGE == 3
#define WAVES_BINDING 5
#define WAVE_GRID liquid.wave_grid
#define WAVE_DIMS liquid.wave_dims
#include "still_waves.glsl"

// the still water's field at p, 1/2 at its surface: the level less the
// elevation of its waves there
float StillField(vec3 p) {
  float surface = liquid.still.x - WaveElevation(p.xy);
  return clamp(0.5 + (p.z - surface) / (2.0 * liquid.box_min.w), 0.0, 1.0);
}
#endif

int VoxelIndex(ivec3 v) {
  return v.x + liquid.dims.x * (v.y + liquid.dims.y * v.z);
}

int VoxelCount() {
  return liquid.dims.x * liquid.dims.y * liquid.dims.z;
}

// the threads of a dispatch of kGroups groups, each over a share of n
const uint kGroups = 4096u;
const uint kStride = kGroups * 256u;

#if LIQUID_STAGE == 0
void main() {
  uint n = liquid.control.x != 0 ? uint(VoxelCount()) : 0u;
  for(uint i = gl_GlobalInvocationID.x; i < n; i += kStride) {
    field[i] = 0u;
  }
  uint entries = uint(liquid.control.y);
  for(uint i = gl_GlobalInvocationID.x; i < entries; i += kStride) {
    caustics[i] = uvec4(0u);
  }
}
#elif LIQUID_STAGE == 1
// The Wendland C2 kernel in three dimensions, of support 2h (Wendland 1995;
// Dehnen and Aly 2012), as in shift/core/sph: W(q) = alpha (1 - q/2)^4
// (2q + 1), q = r/h, alpha = 21 / (16 pi h^3)
float Wendland(float r) {
  float q = r / liquid.kernel.x;
  if(q >= 2.0) {
    return 0.0;
  }
  float a = 1.0 - 0.5 * q;
  float a2 = a * a;
  return liquid.kernel.z * a2 * a2 * (2.0 * q + 1.0);
}

void main() {
  uint j = gl_GlobalInvocationID.x;
  if(j >= uint(liquid.dims.w)) {
    return;
  }
  vec3 x = centers[j].xyz;
  float dx = liquid.box_min.w;
  float support = 2.0 * liquid.kernel.x;
  // the voxels whose centres, box_min + (i + 1/2) dx, are within the
  // support
  ivec3 lo = max(ivec3(ceil((x - liquid.box_min.xyz - support) / dx - 0.5)),
                 ivec3(0));
  ivec3 hi = min(ivec3(floor((x - liquid.box_min.xyz + support) / dx - 0.5)),
                 liquid.dims.xyz - 1);
  float scale = liquid.kernel.y * liquid.kernel.w;
  if(liquid.control.z != 0) {
    scale *= centers[j].w;
    if(!(scale > 0.0)) {
      return;
    }
  }
  for(int k = lo.z; k <= hi.z; k++) {
    for(int i = lo.y; i <= hi.y; i++) {
      for(int l = lo.x; l <= hi.x; l++) {
        vec3 c = liquid.box_min.xyz + (vec3(l, i, k) + 0.5) * dx;
        float w = Wendland(distance(c, x));
        if(w > 0.0) {
          atomicAdd(field[VoxelIndex(ivec3(l, i, k))],
                    uint(w * scale + 0.5));
        }
      }
    }
  }
}
#elif LIQUID_STAGE == 4
// the field of the liquid alone, still in fixed point, at a voxel; 0
// beyond the grid
float FixedVoxel(ivec3 v) {
  if(any(lessThan(v, ivec3(0))) ||
     any(greaterThanEqual(v, liquid.dims.xyz))) {
    return 0.0;
  }
  return float(field[VoxelIndex(v)]) / liquid.kernel.w;
}

void main() {
  uint j = gl_GlobalInvocationID.x;
  if(j >= uint(liquid.dims.w)) {
    return;
  }
  // trilinear, as the ray tracer interpolates the field
  vec3 g = (centers[j].xyz - liquid.box_min.xyz) / liquid.box_min.w - 0.5;
  ivec3 c = ivec3(floor(g));
  vec3 f = g - vec3(c);
  float phi = 0.0;
  for(int corner = 0; corner < 8; corner++) {
    ivec3 o = ivec3(corner & 1, (corner >> 1) & 1, (corner >> 2) & 1);
    vec3 w = mix(1.0 - f, f, vec3(o));
    phi += w.x * w.y * w.z * FixedVoxel(c + o);
  }
  centers[j].w = clamp(4.0 * phi, 0.0, 1.0);
}
#elif LIQUID_STAGE == 2
void main() {
  uint n = uint(VoxelCount());
  for(uint i = gl_GlobalInvocationID.x; i < n; i += kStride) {
    float phi = float(field[i]) / liquid.kernel.w;
    if(liquid.still.y > 0.0) {
      ivec3 v = ivec3(int(i) % liquid.dims.x,
                      (int(i) / liquid.dims.x) % liquid.dims.y,
                      int(i) / (liquid.dims.x * liquid.dims.y));
      vec3 c = liquid.box_min.xyz + (vec3(v) + 0.5) * liquid.box_min.w;
      float share = StillShare(c.xy);
      if(share > 0.0) {
        phi = mix(phi, StillField(c), share);
      }
    }
    field[i] = floatBitsToUint(phi);
  }
}
#elif LIQUID_STAGE == 3
float Voxel(ivec3 v) {
  if(any(lessThan(v, ivec3(0))) ||
     any(greaterThanEqual(v, liquid.dims.xyz))) {
    // the grid's margin holds the field's zero beyond it, or the still
    // water's field around the liquid, as liquid.glsl takes it there
    vec3 c = liquid.box_min.xyz + (vec3(v) + 0.5) * liquid.box_min.w;
    return StillShare(c.xy) > 0.0 ? StillField(c) : 0.0;
  }
  return uintBitsToFloat(field[VoxelIndex(v)]);
}

void main() {
  int b = int(gl_GlobalInvocationID.x);
  ivec3 n = liquid.bricks.xyz;
  if(b >= n.x * n.y * n.z) {
    return;
  }
  ivec3 brick = ivec3(b % n.x, (b / n.x) % n.y, b / (n.x * n.y));
  int edge = liquid.bricks.w;
  // a point in the brick interpolates between the voxels from one before
  // its first to its last, with the trilinear interpolant's coordinate
  // (p - box_min) / dx - 1/2
  ivec3 first = brick * edge - 1;
  ivec3 last = brick * edge + edge;
  float least = 1e30;
  float most = -1e30;
  float steepest = 0.0;
  for(int k = first.z; k <= last.z; k++) {
    for(int j = first.y; j <= last.y; j++) {
      for(int i = first.x; i <= last.x; i++) {
        float f = Voxel(ivec3(i, j, k));
        least = min(least, f);
        most = max(most, f);
        if(i < last.x) {
          steepest = max(steepest, abs(Voxel(ivec3(i + 1, j, k)) - f));
        }
        if(j < last.y) {
          steepest = max(steepest, abs(Voxel(ivec3(i, j + 1, k)) - f));
        }
        if(k < last.z) {
          steepest = max(steepest, abs(Voxel(ivec3(i, j, k + 1)) - f));
        }
      }
    }
  }
  // each component of the gradient of the trilinear interpolant is an
  // interpolation of differences of adjacent voxels over dx, so its
  // magnitude is at most sqrt(3) times the greatest difference over dx
  bricks[b] = vec4(least, most, sqrt(3.0) * steepest / liquid.box_min.w, 0.0);
}
#endif
