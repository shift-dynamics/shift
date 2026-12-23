// The waves on the still water around a liquid (shift::core::sph::
// StillWaves, SphFluid's still_water): a grid of cells over the still
// water, each holding the elevation of the surface at its centre (m, up
// from the level), interpolated bilinearly between the centres. Shared by
// the passes that finish the liquid's field (liquid_field.glsl), the ray
// tracer (liquid.glsl) and the raster surface of the liquid (mesh.frag
// compiled with LIQUID). The including shader defines WAVES_BINDING, and
// WAVE_GRID and WAVE_DIMS, its vec4 uniforms (Viewport::WaveUniforms):
//   WAVE_GRID: x0, y0 of the grid's corner (world), the side of a cell (m)
//     and the greatest |elevation| of the cells now
//   WAVE_DIMS: cells along x and y, 1 if there are waves

layout(std430, binding = WAVES_BINDING) readonly buffer StillWaves {
  float still_waves[];
};

bool HasWaves() {
  return WAVE_DIMS.z > 0.5;
}

// the elevation of cell c, 0 (the level) beyond the grid
float WaveCell(ivec2 c) {
  ivec2 n = ivec2(WAVE_DIMS.xy);
  if(any(lessThan(c, ivec2(0))) || any(greaterThanEqual(c, n))) {
    return 0.0;
  }
  return still_waves[c.x + n.x * c.y];
}

// the slope of cell c, d elevation / dx and / dy, by central differences
vec2 WaveCellSlope(ivec2 c) {
  return vec2(WaveCell(c + ivec2(1, 0)) - WaveCell(c - ivec2(1, 0)),
              WaveCell(c + ivec2(0, 1)) - WaveCell(c - ivec2(0, 1))) /
         (2.0 * WAVE_GRID.z);
}

// the elevation at q (x, y, world), up from the level
float WaveElevation(vec2 q) {
  if(!HasWaves()) {
    return 0.0;
  }
  vec2 g = (q - WAVE_GRID.xy) / WAVE_GRID.z - 0.5;
  vec2 c = floor(g);
  vec2 f = g - c;
  ivec2 i = ivec2(c);
  return mix(mix(WaveCell(i), WaveCell(i + ivec2(1, 0)), f.x),
             mix(WaveCell(i + ivec2(0, 1)), WaveCell(i + ivec2(1, 1)), f.x),
             f.y);
}

// the slope at q: the cells' slopes interpolated as the elevation, so that
// the normal turns smoothly across the cells
vec2 WaveSlope(vec2 q) {
  if(!HasWaves()) {
    return vec2(0.0);
  }
  vec2 g = (q - WAVE_GRID.xy) / WAVE_GRID.z - 0.5;
  vec2 c = floor(g);
  vec2 f = g - c;
  ivec2 i = ivec2(c);
  return mix(mix(WaveCellSlope(i), WaveCellSlope(i + ivec2(1, 0)), f.x),
             mix(WaveCellSlope(i + ivec2(0, 1)),
                 WaveCellSlope(i + ivec2(1, 1)), f.x),
             f.y);
}

// the unit normal up out of the water at q (z down): the surface z = level
// - elevation(x, y), the water where z is greater
vec3 WaveNormal(vec2 q) {
  vec2 s = WaveSlope(q);
  return normalize(vec3(-s.x, -s.y, -1.0));
}

// how far the ray o + t d (d a unit vector) is under the surface at t,
// along z (positive in the water)
float WaveDepth(vec3 o, vec3 d, float t, float level) {
  vec3 p = o + d * t;
  return p.z - (level - WaveElevation(p.xy));
}

// where the ray o + t d, t0 <= t <= t1, first crosses the surface of the
// still water at level: down into it (down true) or up out of it. Within
// the slab of the waves' greatest elevation it is followed in steps of
// half a cell along the surface, at most 256 of them, then bisected; with
// no waves it is the plane of the level.
bool WaveCrossing(vec3 o, vec3 d, float level, float t0, float t1, bool down,
                  out float t) {
  t = t1;
  float peak = HasWaves() ? WAVE_GRID.w : 0.0;
  if(peak <= 0.0) {
    if(abs(d.z) <= 1e-9 || (down ? d.z < 0.0 : d.z > 0.0)) {
      return false;
    }
    float at = (level - o.z) / d.z;
    if(at < t0 || at > t1) {
      return false;
    }
    t = at;
    return true;
  }
  // the part of the ray within the slab level -+ peak (a little more)
  float top = level - 1.01 * peak;
  float bottom = level + 1.01 * peak;
  float a = t0;
  float b = t1;
  if(abs(d.z) > 1e-9) {
    float ta = (top - o.z) / d.z;
    float tb = (bottom - o.z) / d.z;
    a = max(a, min(ta, tb));
    b = min(b, max(ta, tb));
  } else if(o.z < top || o.z > bottom) {
    return false;
  }
  if(a > b) {
    return false;
  }
  float sign_side = down ? 1.0 : -1.0;
  float step = max(0.5 * WAVE_GRID.z / max(length(d.xy), 1e-3),
                   (b - a) / 256.0);
  float before = a;
  float f_before = sign_side * WaveDepth(o, d, a, level);
  if(f_before > 0.0) {
    // already on the far side where the ray enters the slab
    return false;
  }
  for(int i = 0; i < 256; i++) {
    float x = min(before + step, b);
    float f = sign_side * WaveDepth(o, d, x, level);
    if(f > 0.0) {
      float lo = before;
      float hi = x;
      for(int k = 0; k < 10; k++) {
        float m = 0.5 * (lo + hi);
        if(sign_side * WaveDepth(o, d, m, level) > 0.0) {
          hi = m;
        } else {
          lo = m;
        }
      }
      t = 0.5 * (lo + hi);
      return true;
    }
    before = x;
    if(x >= b) {
      break;
    }
  }
  return false;
}
