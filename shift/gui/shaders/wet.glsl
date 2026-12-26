// The look of a wet surface (shift::gui::WetSurfaces), for mesh.frag and
// raytrace.comp, which define WET_GRIDS_BINDING and WET_CELLS_BINDING.
//
// The surface cells of the body's grid around the point (wet_common.glsl),
// which the wetness sensor (shift::core::sensor::Wetness) wets, give its
// soak s and its age a, the body's drying clock less the time it was last
// wet, trilinearly. The water dries in two stages, as the sensor has it:
// - the film runs off: f = s exp(-a / t_r), t_r = T_r (0.3 + 0.7 u), u the
//   share of the normal facing up;
// - the damp layer evaporates: the point is dry once a / t_e passes a
//   threshold between 0.55 and 1.45 that varies over the surface (value
//   noise in the body's coordinates), so that it dries in patches;
//   t_e = T_e (1 + d) (1 - 0.5 l), d the share of the normal facing down, l
//   that facing the sun.
// Wet, the surface follows Lagarde (2013, "Water drop 3b - Physically
// based wet surfaces"), after Jensen, Legakis and Dorsey (1999, "Rendering
// of wet materials"): water in the pores of an absorbent material darkens
// it, by up to a factor 0.3 with its porosity, (1 - metallic) times how
// rough it is (rubber, canvas and matte plastic are, gloss paint and metal
// are not, and only become glossier); the film over it smooths it, its
// roughness toward 0.07. While the film runs off, streaks of water along
// the slope bend the normal.

#include "wet_common.glsl"

float WetHash(vec3 p) {
  p = fract(p * vec3(0.1031, 0.1030, 0.0973));
  p += dot(p, p.yxz + 33.33);
  return fract((p.x + p.y) * p.z);
}

// value noise in 0 to 1, of unit cells
float WetNoise(vec3 p) {
  vec3 i = floor(p);
  vec3 f = p - i;
  f = f * f * (3.0 - 2.0 * f);
  float n000 = WetHash(i);
  float n100 = WetHash(i + vec3(1.0, 0.0, 0.0));
  float n010 = WetHash(i + vec3(0.0, 1.0, 0.0));
  float n110 = WetHash(i + vec3(1.0, 1.0, 0.0));
  float n001 = WetHash(i + vec3(0.0, 0.0, 1.0));
  float n101 = WetHash(i + vec3(1.0, 0.0, 1.0));
  float n011 = WetHash(i + vec3(0.0, 1.0, 1.0));
  float n111 = WetHash(i + vec3(1.0, 1.0, 1.0));
  return mix(mix(mix(n000, n100, f.x), mix(n010, n110, f.x), f.y),
             mix(mix(n001, n101, f.x), mix(n011, n111, f.x), f.y), f.z);
}

// the wet look at world point p of normal n (unit, world) of an instance
// of grid + 1 (0: none), the sun toward sun: albedo, roughness and the
// shading normal changed
void WetLook(int grid_plus_one, vec3 p, vec3 sun, inout vec3 albedo,
             inout float roughness, float metallic, inout vec3 n) {
  int g = grid_plus_one - 1;
  if(g < 0 || g >= min(wet_count.x, kWetGrids)) {
    return;
  }
  WetGrid grid = wet_grids[g];
  vec3 q = (grid.world_to_grid * vec4(p, 1.0)).xyz - 0.5;
  ivec3 c = ivec3(floor(q));
  vec3 f = q - vec3(c);
  // up and down are -z and +z of the world
  float up = clamp(-n.z, 0.0, 1.0);
  float down = clamp(n.z, 0.0, 1.0);
  float sunward = clamp(dot(n, sun), 0.0, 1.0);
  float run_off = grid.params.z * (0.3 + 0.7 * up);
  float evaporation = grid.params.w * (1.0 + down) * (1.0 - 0.5 * sunward);
  float soak = 0.0;
  float film = 0.0;
  float dried = 0.0; // a / t_e, weighed by the soak
  for(int corner = 0; corner < 8; corner++) {
    ivec3 o = ivec3(corner & 1, (corner >> 1) & 1, (corner >> 2) & 1);
    ivec3 v = c + o;
    if(any(lessThan(v, ivec3(0))) || any(greaterThanEqual(v, grid.dims.xyz))) {
      continue;
    }
    vec3 w3 = mix(1.0 - f, f, vec3(o));
    float w = w3.x * w3.y * w3.z;
    int slot = wet_slots[grid.dims.w + v.x +
                         grid.dims.x * (v.y + grid.dims.y * v.z)];
    if(slot < 0) {
      continue;
    }
    vec2 s = wet_cells[slot];
    float age = s.y > 1e29 ? 0.0 : max(grid.params.y - s.y, 0.0);
    soak += w * s.x;
    film += w * s.x * exp(-age / max(run_off, 1e-3));
    dried += w * s.x * age / max(evaporation, 1e-3);
  }
  if(!(soak > 1e-3)) {
    return;
  }
  dried /= soak;
  // the edge of the water: the soak across a cell or so sharpened
  float wet = smoothstep(0.15, 0.55, soak);
  film = min(film / soak, 1.0) * wet;
  // the damp layer, dry where a / t_e passes its threshold
  vec3 body = grid.origin.xyz + (q + 0.5) * grid.params.x; // in the body
  float threshold = mix(0.55, 1.45, WetNoise(body * 6.0) * 0.7 +
                                     WetNoise(body * 23.0) * 0.3);
  float damp = wet * (1.0 - smoothstep(threshold - 0.12, threshold + 0.12,
                                       dried));
  float water = max(film, damp);
  if(!(water > 0.0)) {
    return;
  }
  float porosity = (1.0 - metallic) * smoothstep(0.25, 0.75, roughness);
  albedo *= mix(1.0, 0.3, porosity * water);
  roughness = mix(roughness, 0.07, max(film, 0.5 * damp * (1.0 - porosity)));
  roughness = mix(roughness, min(roughness, 0.35), damp * porosity);
  // streaks of the running film: along the slope, in the body
  vec3 fall = normalize(mat3(grid.world_to_grid) * vec3(0.0, 0.0, 1.0));
  vec3 n_body = normalize(mat3(grid.world_to_grid) * n);
  vec3 across = cross(n_body, fall);
  if(film > 0.01 && dot(across, across) > 1e-4) {
    across = normalize(across);
    float a = dot(body, across);
    float b = dot(body, fall);
    float streak = WetNoise(vec3(a * 45.0, b * 4.0, 0.0)) - 0.5;
    float drop = smoothstep(0.7, 0.9, WetNoise(body * 60.0));
    vec3 across_world = normalize(mat3(grid.grid_to_world) * across);
    n = normalize(n + film * (0.35 * streak + 0.2 * drop) * across_world);
  }
}
