// The liquid in the ray tracer (included by raytrace.comp, after Trace,
// GetSurface and Random): its surface, the level set phi = 1/2 of the
// field that liquid_field.glsl builds from the particles, found along a
// ray by stepping no further than the field's bound on its gradient
// allows (sphere tracing, Hart 1996, with a Lipschitz bound per brick of
// the grid), and the optics of its interface:
//   - reflection and refraction with the exact Fresnel equations of an
//     unpolarized wave, total internal reflection past the critical angle
//   - absorption along the path inside (Beer-Lambert)
//   - dispersion: each path follows one of the red, green and blue
//     wavelengths, with its own refractive index (Cauchy's equation fitted
//     to the index at the d line and the Abbe number)
// and the caustics: photons traced from the sun through the liquid
// (LiquidPhotons) leave their flux on the surfaces they reach in a hash
// table of cells, from which the camera's rays read the irradiance
// (CausticIrradiance).
//
// Needs, in the uniforms u: liquid_box, liquid_dims, liquid_bricks,
// liquid_optics, liquid_absorption, caustic_grid, liquid_control and
// section (see RtUniforms in viewport.cc).

layout(std430, binding = 32) readonly buffer LiquidField {
  float liquid_field[];
};
layout(std430, binding = 33) readonly buffer LiquidBricks {
  vec4 liquid_bricks[]; // least, greatest, gradient bound, 0
};
layout(std430, binding = 34) buffer Caustics {
  uvec4 caustics[]; // key, irradiance (r, g, b) in fixed point
};

// the level of the surface: phi is 1 deep in the liquid, 0 away from it
// and 1/2 about half a spacing out from the outermost particles, where a
// cell of the spacing around each particle would end
const float kLiquidLevel = 0.5;
// interfaces a path meets, at most, before it is dropped
const int kMostLiquidEvents = 12;
// the scale of the caustics' fixed point: units of irradiance per 1
const float kCausticScale = 4096.0;

bool HasLiquid() {
  return u.liquid_box.w > 0.0;
}

#define WAVES_BINDING 37
#define WAVE_GRID u.wave_grid
#define WAVE_DIMS u.wave_dims
#include "still_waves.glsl"

// The still water around the liquid (SphFluid's still_water): level at
// still_water.x within its extent, outside the liquid's box, wherever the
// ground is under the level (the ground hides the rest), less the
// elevation of the waves on it (still_waves.glsl). Its field is that of
// its surface, phi = 1/2 + (z - level + elevation) / (2 dx), clamped to 0
// and 1,
// so that the field's level set 1/2 is its surface, as the grid holds it
// where the grid reaches past the liquid's box (liquid_field.glsl); beyond
// the grid the field is this, and a ray meets its surface where it crosses
// the level.
bool HasStill() {
  return u.still_water.y > 0.0;
}

// within its extent, and outside the liquid's box or within the width
// inside its sides where the liquid fades to it (liquid_field.glsl)
bool InStill(vec2 q) {
  if(!HasStill() || q.x < u.still_extent.x || q.x > u.still_extent.y ||
     q.y < u.still_extent.z || q.y > u.still_extent.w) {
    return false;
  }
  float d = min(min(q.x - u.still_box.x, u.still_box.y - q.x),
                min(q.y - u.still_box.z, u.still_box.w - q.y));
  return d < u.still_water.z || d <= 0.0;
}

float StillPhi(vec3 p) {
  if(!InStill(p.xy)) {
    return 0.0;
  }
  float surface = u.still_water.x - WaveElevation(p.xy);
  return clamp(0.5 + (p.z - surface) / (2.0 * u.liquid_box.w), 0.0, 1.0);
}

vec3 LiquidBoxMax();

bool InLiquidGrid(vec3 p) {
  return all(greaterThanEqual(p, u.liquid_box.xyz)) &&
         all(lessThanEqual(p, LiquidBoxMax()));
}

// beyond the grid, the field of the still water at the voxel's centre
float LiquidVoxel(ivec3 v) {
  if(any(lessThan(v, ivec3(0))) ||
     any(greaterThanEqual(v, u.liquid_dims.xyz))) {
    return StillPhi(u.liquid_box.xyz + (vec3(v) + 0.5) * u.liquid_box.w);
  }
  return liquid_field[v.x + u.liquid_dims.x * (v.y + u.liquid_dims.y * v.z)];
}

// phi at p, interpolated trilinearly between the voxels' centres
float LiquidPhi(vec3 p) {
  vec3 g = (p - u.liquid_box.xyz) / u.liquid_box.w - 0.5;
  vec3 c = floor(g);
  vec3 f = g - c;
  ivec3 i = ivec3(c);
  float c00 = mix(LiquidVoxel(i), LiquidVoxel(i + ivec3(1, 0, 0)), f.x);
  float c10 = mix(LiquidVoxel(i + ivec3(0, 1, 0)),
                  LiquidVoxel(i + ivec3(1, 1, 0)), f.x);
  float c01 = mix(LiquidVoxel(i + ivec3(0, 0, 1)),
                  LiquidVoxel(i + ivec3(1, 0, 1)), f.x);
  float c11 = mix(LiquidVoxel(i + ivec3(0, 1, 1)),
                  LiquidVoxel(i + ivec3(1, 1, 1)), f.x);
  return mix(mix(c00, c10, f.y), mix(c01, c11, f.y), f.z);
}

// the side of the section's plane that is drawn (mesh.frag discards the
// points beyond it); with the section off, its normal is 0 and every
// point is kept
float SectionBeyond(vec3 p) {
  return dot(u.section.xyz, p) - u.section.w;
}

bool LiquidInside(vec3 p) {
  return HasLiquid() && SectionBeyond(p) <= 0.0 &&
         LiquidPhi(p) > kLiquidLevel;
}

// the unit normal out of the liquid at p, -grad phi / |grad phi|, by
// differences a voxel apart, which smooth the kinks of the trilinear
// interpolant at the faces of the voxels: phi at the corners k of a
// tetrahedron about p, a voxel from it, sum_k k phi(p + e k) = 4 e grad phi
// to second order (four samples in place of the six of central
// differences), with e = dx / sqrt(3)
vec3 LiquidNormal(vec3 p) {
  float e = u.liquid_box.w * 0.57735;
  const vec3 a = vec3(1.0, -1.0, -1.0);
  const vec3 b = vec3(-1.0, -1.0, 1.0);
  const vec3 c = vec3(-1.0, 1.0, -1.0);
  const vec3 d = vec3(1.0, 1.0, 1.0);
  vec3 g = a * LiquidPhi(p + e * a) + b * LiquidPhi(p + e * b) +
           c * LiquidPhi(p + e * c) + d * LiquidPhi(p + e * d);
  float m = length(g);
  return m > 1e-12 ? -g / m : vec3(0.0, 0.0, -1.0);
}

// the interval [t0, t1] of the ray o + t d (d a unit vector) in the box,
// false if it misses it
bool RayBox(vec3 o, vec3 d, vec3 lo, vec3 hi, inout float t0,
            inout float t1) {
  vec3 inverse = 1.0 / d;
  vec3 a = (lo - o) * inverse;
  vec3 b = (hi - o) * inverse;
  vec3 near = min(a, b);
  vec3 far = max(a, b);
  t0 = max(t0, max(near.x, max(near.y, near.z)));
  t1 = min(t1, min(far.x, min(far.y, far.z)));
  return t0 <= t1;
}

vec3 LiquidBoxMax() {
  return u.liquid_box.xyz + vec3(u.liquid_dims.xyz) * u.liquid_box.w;
}

// where the ray o + t d, from t0 to t1, first crosses the surface of the
// liquid: from outside into it (inside false), phi rising through the
// level, or from inside out of it, phi falling through it; with the
// section on, the plane of the section bounds the liquid too, as its cut
// face. t and the unit normal n out of the liquid there.
bool LiquidCrossing(vec3 o, vec3 d, float t0, float t1, bool inside,
                    out float t, out vec3 n) {
  t = t1;
  n = vec3(0.0, 0.0, -1.0);
  if(!HasLiquid()) {
    return false;
  }
  // the part of the ray on the drawn side of the section
  float s0 = SectionBeyond(o);
  float sd = dot(u.section.xyz, d);
  float kept0 = t0;
  float kept1 = t1;
  if(abs(sd) > 1e-9) {
    float t_plane = -s0 / sd;
    if(sd > 0.0) {
      kept1 = min(kept1, t_plane);
    } else {
      kept0 = max(kept0, t_plane);
    }
  } else if(s0 > 0.0) {
    return false;
  }
  if(kept0 > kept1) {
    return false;
  }
  vec3 cut_normal = dot(u.section.xyz, u.section.xyz) > 0.0
                      ? normalize(u.section.xyz)
                      : vec3(0.0, 0.0, -1.0);
  if(!inside && kept0 > t0) {
    // in from beyond the plane: the cut face, where the liquid is
    if(LiquidPhi(o + d * kept0) > kLiquidLevel) {
      t = kept0;
      n = cut_normal;
      return true;
    }
  }
  // the still water's surface beyond the grid, crossed down into it or up
  // out of it (z down)
  float t_still = -1.0;
  float t_level;
  if(HasStill() &&
     WaveCrossing(o, d, u.still_water.x, kept0, kept1, !inside, t_level)) {
    vec3 q = o + d * t_level;
    if(InStill(q.xy) && !InLiquidGrid(q)) {
      t_still = t_level;
    }
  }
  float a = kept0;
  float b = t_still >= 0.0 ? t_still : kept1;
  bool in_box = RayBox(o, d, u.liquid_box.xyz, LiquidBoxMax(), a, b);
  if(in_box) {
    float dx = u.liquid_box.w;
    float brick_size = dx * float(u.liquid_bricks.w);
    float sign_inside = inside ? 1.0 : -1.0;
    // phi - level is positive inside; the ray looks for it to change sign
    float before_t = a;
    float x = a;
    // the bricks are found from the ray in the grid's own coordinates,
    // where a float resolves the step past a brick's side; in world
    // coordinates, hundreds of metres out, it may not
    vec3 o_grid = o - u.liquid_box.xyz;
    for(int i = 0; i < 512 && x <= b; i++) {
      vec3 p = o + d * x;
      vec3 p_grid = o_grid + d * x;
      ivec3 brick = clamp(ivec3(floor(p_grid / brick_size)), ivec3(0),
                          u.liquid_bricks.xyz - 1);
      vec4 bounds = liquid_bricks[brick.x + u.liquid_bricks.x *
                                              (brick.y + u.liquid_bricks.y *
                                                           brick.z)];
      // where the ray leaves the brick
      vec3 lo = vec3(brick) * brick_size;
      float e0 = x;
      float e1 = b;
      RayBox(o_grid, d, lo, lo + brick_size, e0, e1);
      // just past the side, by more than the precision of a float at the
      // distance along the ray (about 1.2e-7 x): a nudge below it leaves x
      // on the side, in the same brick, and the ray runs out of steps
      // there and misses the surface
      float exit = max(e1, x) + max(1e-3 * dx, 1e-6 * abs(x));
      bool no_crossing = inside ? bounds.x > kLiquidLevel
                                : bounds.y < kLiquidLevel;
      if(no_crossing) {
        x = exit;
        before_t = x;
        continue;
      }
      float f = sign_inside * (LiquidPhi(p) - kLiquidLevel);
      if(f <= 0.0) {
        // between before_t, on the ray's side of the surface, and x: a
        // step of the least length, 0.05 dx, or less (a safe step does not
        // pass the surface), bisected to 0.05 dx / 2^6
        float lo_t = before_t;
        float hi_t = x;
        for(int k = 0; k < 6; k++) {
          float m = 0.5 * (lo_t + hi_t);
          if(sign_inside * (LiquidPhi(o + d * m) - kLiquidLevel) > 0.0) {
            lo_t = m;
          } else {
            hi_t = m;
          }
        }
        t = 0.5 * (lo_t + hi_t);
        n = LiquidNormal(o + d * t);
        return true;
      }
      before_t = x;
      // no closer to the surface than |phi - level| over the bound of the
      // gradient in this brick (exact for the trilinear field), at least a
      // twentieth of a voxel
      float step = max(f / max(bounds.z, 1e-6), 0.05 * dx);
      x = min(x + step, exit);
    }
  }
  if(t_still >= 0.0) {
    t = t_still;
    n = WaveNormal((o + d * t).xy);
    return true;
  }
  if(inside && kept1 < t1) {
    // out through the cut face
    t = kept1;
    n = cut_normal;
    return true;
  }
  return false;
}

// whether the ray o + t d, 0 < t < t_max, enters or leaves the liquid
bool LiquidBlocks(vec3 o, vec3 d, float t_max, out float t) {
  t = 0.0;
  if(!HasLiquid()) {
    return false;
  }
  if(LiquidInside(o)) {
    // a blocker distance of 0 is no blocker to the sun's shadow pass: the
    // smallest it can resolve
    t = 1e-3 * u.liquid_box.w;
    return true;
  }
  vec3 n;
  return LiquidCrossing(o, d, 0.0, t_max, false, t, n);
}

// the refractive index at the wavelength of channel c (0: red, 1: green,
// 2: blue), or at the d line (589 nm) with c < 0. Cauchy's equation
// n(lambda) = A + B / lambda^2 through n_d with the dispersion of the
// Abbe number V_d = (n_d - 1) / (n_F - n_C) (Born and Wolf, Principles of
// Optics, 2.3), with lambda_d = 587.6 nm, lambda_F = 486.1 nm and
// lambda_C = 656.3 nm; the channels at the dominant wavelengths of the
// sRGB primaries, 612, 549 and 465 nm.
float LiquidIndex(int c) {
  float n_d = u.liquid_optics.x;
  if(c < 0 || u.liquid_optics.y <= 0.0) {
    return n_d;
  }
  float b = (n_d - 1.0) / u.liquid_optics.y /
            (1.0 / (0.4861 * 0.4861) - 1.0 / (0.6563 * 0.6563));
  float a = n_d - b / (0.5876 * 0.5876);
  float lambda = c == 0 ? 0.612 : c == 1 ? 0.549 : 0.465;
  return a + b / (lambda * lambda);
}

// the reflectance of an unpolarized wave at an interface from index n1 to
// n2, at cos_i = cos of the angle of incidence (Fresnel's equations, Born
// and Wolf 1.5.2): 1 past the critical angle (total internal reflection)
float FresnelExact(float cos_i, float n1, float n2) {
  float eta = n1 / n2;
  float sin_t2 = eta * eta * max(1.0 - cos_i * cos_i, 0.0);
  if(sin_t2 >= 1.0) {
    return 1.0;
  }
  float cos_t = sqrt(1.0 - sin_t2);
  float r_s = (n1 * cos_i - n2 * cos_t) / (n1 * cos_i + n2 * cos_t);
  float r_p = (n1 * cos_t - n2 * cos_i) / (n1 * cos_t + n2 * cos_i);
  return 0.5 * (r_s * r_s + r_p * r_p);
}

// the state of a ray through the liquid
struct LiquidRay {
  vec3 origin;
  vec3 direction;
  vec3 weight;  // radiance (camera) or flux (photon) carried
  int channel;  // the wavelength followed, -1 before the first interface
  bool inside;
  bool touched; // met the liquid
};

// the wavelength a camera's ray in the liquid follows in this sample, -1:
// chosen at random (set by raytrace.comp's main from the pixel and the
// count of samples, cycling through the three)
int liquid_stratum = -1;

// the ray meets the interface at p, of unit normal n out of the liquid:
// reflected with the probability of the Fresnel reflectance, else
// refracted by Snell's law (Russian roulette between them: the weight
// stays, its mean that of the two branches together). camera: a ray from
// the camera, whose radiance changes as (n1/n2)^2 across the interface,
// the invariance of L/n^2 along a ray (Nicodemus 1963; Veach 1997, 5.2);
// a photon's flux does not.
void LiquidInterface(inout LiquidRay r, vec3 p, vec3 n, bool camera) {
  // the reflectance at the index of the d line: it hardly changes with
  // the wavelength, so that a ray reflected before it ever refracts stays
  // white (the sky and the sun it reflects then show no colour noise)
  int followed = r.channel < 0 ? -1 : (r.channel < 3 ? r.channel : -1);
  float n_d = LiquidIndex(followed);
  vec3 facing = r.inside ? -n : n; // towards the side the ray comes from
  float cos_i = clamp(-dot(r.direction, facing), 0.0, 1.0);
  float reflectance = FresnelExact(cos_i, r.inside ? n_d : 1.0,
                                   r.inside ? 1.0 : n_d);
  float epsilon = 1e-3 * u.liquid_box.w;
  if(Random() < reflectance) {
    r.direction = reflect(r.direction, facing);
    r.origin = p + facing * epsilon;
  } else {
    if(r.channel < 0) {
      // dispersion: on refracting, one wavelength from here on, its share
      // of the light weighted by the three chances of choosing it; a
      // camera's ray takes the pixel's channel of the sample
      // (liquid_stratum), so that each three samples of a pixel follow
      // each wavelength once (stratified)
      if(u.liquid_control.w != 0) {
        r.channel = camera && liquid_stratum >= 0
                      ? liquid_stratum
                      : min(int(Random() * 3.0), 2);
        vec3 one = vec3(0.0);
        one[r.channel] = 3.0;
        r.weight *= one;
      } else {
        r.channel = 3; // all of them, at the index of the d line
      }
    }
    float n_liquid = LiquidIndex(r.channel < 3 ? r.channel : -1);
    float n1 = r.inside ? n_liquid : 1.0;
    float n2 = r.inside ? 1.0 : n_liquid;
    r.direction = normalize(refract(r.direction, facing, n1 / n2));
    r.origin = p - facing * epsilon;
    r.inside = !r.inside;
    if(camera) {
      r.weight *= (n1 / n2) * (n1 / n2);
    }
  }
}

// follows r through the liquid's interfaces until it leaves the liquid for
// a surface or the sky without meeting the liquid again before it; false
// if it was dropped after kMostLiquidEvents interfaces or ends inside
// without meeting a surface
bool LiquidPath(inout LiquidRay r, bool camera) {
  for(int event = 0; event < kMostLiquidEvents; event++) {
    Hit hit;
    bool found = Trace(r.origin, r.direction, kInfinity, false, false, hit);
    float t_surface = found ? hit.t : kInfinity;
    float t;
    vec3 n;
    bool crossed = LiquidCrossing(r.origin, r.direction, 0.0, t_surface,
                                  r.inside, t, n);
    // a ray leaving the liquid within the kernel's support (2h = 2.6 s,
    // 5.2 voxels of half the spacing) of the surface it meets is taken to
    // meet the surface wet, as the liquid wets the walls it lies on: where
    // the walls' markers are not given (a body without them), the field
    // falls to the level about half a spacing short of the wall, and at the
    // line where the free surface meets a wall the markers' wetness leaves
    // it short too (liquid_field.glsl)
    if(crossed && r.inside && found &&
       t_surface - t < 5.2 * u.liquid_box.w) {
      crossed = false;
    }
    if(!crossed) {
      if(r.inside) {
        if(!found) {
          r.weight = vec3(0.0);
          return false;
        }
        // absorbed on the way to the surface inside the liquid
        r.weight *= exp(-u.liquid_absorption.rgb * t_surface);
      }
      return true;
    }
    if(r.inside) {
      // Beer-Lambert: dI/ds = -mu I
      r.weight *= exp(-u.liquid_absorption.rgb * t);
    }
    r.touched = true;
    LiquidInterface(r, r.origin + r.direction * t, n, camera);
  }
  r.weight = vec3(0.0);
  return false;
}

// whether the photons trace the caustics of the still water over q (x,
// y): within caustic_area, with the sun up
bool InCausticArea(vec2 q) {
  return u.liquid_control.y > 0 && q.x >= u.caustic_area.x &&
         q.x <= u.caustic_area.y && q.y >= u.caustic_area.z &&
         q.y <= u.caustic_area.w;
}

// the sunlight through the still water to p under it, beyond the grid and
// the photons' area (where the photons bring it, LiquidPhotons): through
// its surface (Fresnel, at the normal of the waves over p) and absorbed
// along the refracted path down to p (Beer-Lambert), the surface taken as
// flat; false where p is not under the still water, or the sun is under
// the horizon
bool StillSunlight(vec3 p, vec3 l, out vec3 through) {
  through = vec3(1.0);
  if(!HasStill() || InLiquidGrid(p) || StillPhi(p) <= kLiquidLevel ||
     l.z >= 0.0 || InCausticArea(p.xy)) {
    return false;
  }
  float n = LiquidIndex(-1);
  float cos_i = clamp(dot(l, WaveNormal(p.xy)), 0.0, 1.0);
  float sin_t = sqrt(max(1.0 - cos_i * cos_i, 0.0)) / n;
  float cos_t = sqrt(max(1.0 - sin_t * sin_t, 1e-6));
  float depth = max(p.z - u.still_water.x, 0.0);
  through = (1.0 - FresnelExact(cos_i, 1.0, n)) *
            exp(-u.liquid_absorption.rgb * depth / cos_t);
  return true;
}

// whether the ray o + t d, t > 0, crosses the still water's level down
// into it beyond the grid
bool StillCrossed(vec3 o, vec3 d) {
  float t;
  if(!HasStill() ||
     !WaveCrossing(o, d, u.still_water.x, 0.0, kInfinity, true, t)) {
    return false;
  }
  vec3 q = o + d * t;
  return InStill(q.xy) && !InLiquidGrid(q);
}

// the cell of the caustics' grid at p for a surface of normal n: its
// cubes, offset at random each frame, and the direction of the normal's
// largest component, so that the cells of a floor and of a wall at its
// foot stay apart
uint CausticKey(vec3 p, vec3 n) {
  ivec3 c = ivec3(floor((p - u.caustic_grid.xyz) / u.liquid_absorption.w));
  vec3 a = abs(n);
  int axis = a.x > a.y && a.x > a.z ? 0 : a.y > a.z ? 1 : 2;
  int face = 2 * axis + (n[axis] > 0.0 ? 1 : 0);
  uint h = Hash(uint(c.x) * 73856093u ^ Hash(uint(c.y) * 19349663u ^
                                             Hash(uint(c.z) * 83492791u ^
                                                  uint(face))));
  return h | 1u; // 0 marks an empty entry
}

// the irradiance that the photons of this frame leave at p, on a surface
// of normal n
vec3 CausticIrradiance(vec3 p, vec3 n) {
  if(!HasLiquid() || u.liquid_control.y == 0) {
    return vec3(0.0);
  }
  uint key = CausticKey(p, n);
  uint mask = uint(u.caustic_grid.w) - 1u;
  uint slot = key & mask;
  for(int k = 0; k < 16; k++) {
    uvec4 entry = caustics[slot];
    if(entry.x == key) {
      return vec3(entry.yzw) / kCausticScale;
    }
    if(entry.x == 0u) {
      break;
    }
    slot = (slot + 1u) & mask;
  }
  return vec3(0.0);
}

// adds the flux of a photon at p, on a surface of normal n, as irradiance:
// the flux over the area of the surface in its cell. A plane of normal n
// through a cube of edge c at a uniformly random offset cuts an area of
// c^3 over the cube's width along n, c (|n_x| + |n_y| + |n_z|), on
// average, which the offset of the grid, new each frame, makes the mean
// over the frames: a box filter of the irradiance, as in the density
// estimation of photon mapping (Jensen 1996).
void DepositCaustic(vec3 p, vec3 n, vec3 flux) {
  float c = u.liquid_absorption.w;
  vec3 e = flux * (abs(n.x) + abs(n.y) + abs(n.z)) / (c * c);
  uvec3 add = uvec3(min(e * kCausticScale + 0.5, vec3(1e9)));
  if(add == uvec3(0u)) {
    return;
  }
  uint key = CausticKey(p, n);
  uint mask = uint(u.caustic_grid.w) - 1u;
  uint slot = key & mask;
  for(int k = 0; k < 16; k++) {
    uint previous = atomicCompSwap(caustics[slot].x, 0u, key);
    if(previous == 0u || previous == key) {
      atomicAdd(caustics[slot].y, add.x);
      atomicAdd(caustics[slot].z, add.y);
      atomicAdd(caustics[slot].w, add.z);
      return;
    }
    slot = (slot + 1u) & mask;
  }
}

// an orthonormal basis a, b across the unit vector l (Duff et al. 2017,
// Building an orthonormal basis, revisited, JCGT 6(1))
void Across(vec3 l, out vec3 a, out vec3 b) {
  float s = l.z >= 0.0 ? 1.0 : -1.0;
  float p = -1.0 / (s + l.z);
  float q = l.x * l.y * p;
  a = vec3(1.0 + s * l.x * l.x * p, s * q, -s * l.x);
  b = vec3(q, s + l.y * l.y * p, -l.y);
}

// the photon pass: one photon per invocation, from a rectangle across the
// sun's rays that covers the liquid's grid and the still water whose
// caustics are traced (caustic_area), the photons stratified over
// it, each a direction within the sun's disk. A photon carries the flux of
// the sunlight through its share of the rectangle; it follows the liquid's
// interfaces (LiquidPath) and leaves its flux on the first surface it
// reaches after the liquid, through a transparent surface with the
// chance of the light that passes it. The sunlight that does not meet the
// liquid is the sun's light of SunLight, where the liquid casts its
// shadow; its light through the liquid is these photons', so the two do
// not count any light twice.
void LiquidPhotons() {
  int side = u.liquid_control.y;
  ivec2 id = ivec2(gl_GlobalInvocationID.xy);
  if(id.x >= side || id.y >= side || u.sun_direction.w <= 0.0) {
    return;
  }
  vec3 l = u.sun_direction.xyz;
  vec3 a;
  vec3 b;
  Across(l, a, b);
  vec3 lo = u.liquid_box.xyz;
  vec3 hi = LiquidBoxMax();
  // with the still water whose caustics are traced (caustic_area), the
  // slab of its waves' surface
  if(HasStill() && u.caustic_area.y > u.caustic_area.x &&
     u.caustic_area.w > u.caustic_area.z) {
    float peak = HasWaves() ? WAVE_GRID.w : 0.0;
    lo = min(lo, vec3(u.caustic_area.x, u.caustic_area.z,
                      u.still_water.x - peak));
    hi = max(hi, vec3(u.caustic_area.y, u.caustic_area.w,
                      u.still_water.x + peak));
  }
  vec2 least = vec2(1e30);
  vec2 most = vec2(-1e30);
  float top = -1e30;
  for(int k = 0; k < 8; k++) {
    vec3 corner = vec3((k & 1) != 0 ? hi.x : lo.x, (k & 2) != 0 ? hi.y : lo.y,
                       (k & 4) != 0 ? hi.z : lo.z);
    vec2 across = vec2(dot(corner, a), dot(corner, b));
    least = min(least, across);
    most = max(most, across);
    top = max(top, dot(corner, l));
  }
  vec2 size = most - least;
  vec2 xi = (vec2(id) + vec2(Random(), Random())) / float(side);
  vec2 at = least + xi * size;
  // a direction within the sun's disk, uniform over its solid angle
  float cos_max = cos(kSunRadius);
  float cos_theta = 1.0 - Random() * (1.0 - cos_max);
  float sin_theta = sqrt(max(1.0 - cos_theta * cos_theta, 0.0));
  float phi = 2.0 * PI * Random();
  vec3 towards_sun = cos_theta * l +
                     sin_theta * (cos(phi) * a + sin(phi) * b);
  LiquidRay r;
  r.origin = a * at.x + b * at.y + l * (top + u.liquid_box.w);
  r.direction = -towards_sun;
  // the sunlight's irradiance across its rays, times the rectangle's area
  // over the photons
  r.weight = u.sun_color.rgb * u.sun_direction.w * size.x * size.y /
             float(side * side);
  r.channel = -1;
  r.inside = false;
  r.touched = false;
  ray_footprint = 0.0;
  ray_spread = 0.0;
  for(int layer = 0; layer < kMostBounceLayers; layer++) {
    if(!LiquidPath(r, false)) {
      return; // dropped
    }
    Hit hit;
    if(!Trace(r.origin, r.direction, kInfinity, false, false, hit)) {
      return; // to the sky
    }
    if(Random() < Opacity(hit)) {
      // sunlight that has not met the liquid is the sun's shadow rays'
      if(r.touched) {
        Surface s = GetSurface(r.origin, r.direction, hit);
        if(dot(s.normal, r.direction) < 0.0) {
          DepositCaustic(s.position, s.normal, r.weight);
        }
      }
      return;
    }
    // through a transparent surface (a glass wall)
    r.origin = PastSurface(r.origin, r.direction, hit.t);
  }
}
