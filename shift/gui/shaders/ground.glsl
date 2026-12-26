// the surface materials of terrains by area (shift::core::terrain::
// MaterialMap), shared by mesh.frag and raytrace.comp; the layout is that of
// GroundBuffer in viewport.cc. Include after surfaces.glsl (Fbm) and define
// GROUND_BINDING.

const int kMaxGroundMaps = 8;
const int kMaxGroundMaterials = 64;

struct GroundMaterial {
  vec4 color;   // rgb: linear factor of the texture, w = roughness factor
  vec4 scale;   // x = 1 / texture scale, y = normal scale, z = height
                // scale (m, the depth of the height map's relief), w = 1:
                // hex-tiled (hex_tiling.glsl)
  ivec4 layers; // base color, normal, roughness (G), height (R); -1: none
  vec4 variation; // x = 1 / size of the patches of brightness and hue (m,
                  // 0: none), y = brightness, z = hue, w = fines share
  vec4 stones;    // x = coverage (0: none), y = 1 / median size (1/m), z =
                  // relief (m), w = shade
  vec4 marks;     // x = darkening (0: none), y = smoothing, z = 1 / size of
                  // the patches of fines (1/m), w = share of the surface
                  // wet
};

struct GroundMap {
  mat4 world_to_map;
  vec4 scale;  // x, y = 1 / spacing of the samples, z = blend width (m),
               // w = side of the tiles of a sparse map, 0 if not
  ivec4 size;  // x, y = samples along x, y; z = first index (byte) in
               // ground_indices, of a sparse map the first word of its
               // table of tiles (the byte of each tile's first index, -1
               // for none); w = first material in ground_materials
  vec4 image_scale; // x, y = spacing of the first level of its aerial image,
                    // z = m of a unit of its heights, w = the most of them
                    // (m), 0 for none
  ivec4 image;      // x = the word in ground_indices of the table of the
                    // image's levels, 6 words each: the first sample of its
                    // box, its samples along x and y, the word of its first
                    // sample (8 bit sRGBA, 0 for none), the word of its
                    // first height (8 bit, four a word, -1 for none); y =
                    // its levels, 0 for no image
  vec4 road_grid;   // x, y = the corner of the grid of its roads (terrain
                    // frame), z = 1 / the side of its squares (m)
  ivec4 roads;      // x = the word in ground_indices of the table of its
                    // roads, 35 words each: half width, middle and width of
                    // each of the double line, of each edge line (m), the
                    // linear colors of the double line and the edge lines,
                    // the asphalt (int, in ground_materials, -1 for none),
                    // the markers (12 to 25), the berms' section (26 to
                    // 30) and the word and count of the stretches (start,
                    // end) of those on the right (31, 32) and left (33, 34);
                    // y = the word of the grid's starts, a word per square
                    // (x fastest) and one after, each the word of the first
                    // entry of its list (the word of a piece: x0, y0, x1,
                    // y1, the distance along the road of its start, the
                    // road, an int); z, w = squares along x, y, w = 0 for
                    // no roads
};

layout(std430, binding = GROUND_BINDING) readonly buffer Ground {
  ivec4 ground_counts; // x = maps, y = materials
  // the tires' marks (shift::gui::TireMarks::Pack): x, y = the corner of
  // their grid (world), z = 1 / side of its squares, w = the time shown (s)
  vec4 ground_marks_grid;
  // squares along x, y (x = 0: no marks), the first word (of
  // ground_indices) of their starts and of the pieces
  ivec4 ground_marks;
  GroundMap ground_maps[kMaxGroundMaps];
  GroundMaterial ground_materials[kMaxGroundMaterials];
  uint ground_indices[]; // index in the map's materials, four per word
};

// the material (in ground_materials) of sample (i, j) of map m, clamped to
// the map; the map's first material where it has none
int GroundSample(GroundMap m, int i, int j) {
  i = clamp(i, 0, m.size.x - 1);
  j = clamp(j, 0, m.size.y - 1);
  int byte;
  int tile = int(m.scale.w);
  if(tile > 0) {
    int tiles_x = (m.size.x + tile - 1) / tile;
    ivec2 t = ivec2(i, j) / tile;
    int start = int(ground_indices[(m.size.z >> 2) + t.y * tiles_x + t.x]);
    if(start < 0) {
      return m.size.w;
    }
    byte = start + (j - t.y * tile) * tile + (i - t.x * tile);
  } else {
    byte = m.size.z + j * m.size.x + i;
  }
  uint word = ground_indices[byte >> 2];
  uint index = (word >> (8u * uint(byte & 3))) & 0xffu;
  return m.size.w + (index == 0xffu ? 0 : int(index));
}

// the materials at world position p of map index and their weights, at most
// four, summing to 1; returns how many. Each material's share of the nine
// nearest samples, weighted by the quadratic B-spline, has its contour at
// one half where the nearest sample changes, as the soils see it, though
// smoothly instead of in steps along the grid; noise moves it about. The
// shares are sharpened to blend over the blend width on either side of the
// contour (a softmax whose temperature makes the share of a pair of
// materials go from 0.12 to 0.88 over twice the blend width).
int GroundWeights(int index, vec3 p, out ivec4 material, out vec4 weight) {
  GroundMap m = ground_maps[index];
  vec2 xy = (m.world_to_map * vec4(p, 1.0)).xy;
  vec2 s = xy * m.scale.xy; // in samples
  vec2 jitter = vec2(Fbm(s * 0.3, 211u), Fbm(s * 0.3, 223u)) - 0.5;
  s += jitter * 2.0;
  vec2 center = floor(s + 0.5);
  vec2 t = s - center + 0.5; // 0 to 1
  vec2 w0 = 0.5 * (1.0 - t) * (1.0 - t);
  vec2 w1 = 0.5 + t * (1.0 - t);
  vec2 w2 = 0.5 * t * t;
  ivec2 c = ivec2(center);
  int count = 0;
  material = ivec4(0);
  vec4 share = vec4(0.0);
  for(int dy = -1; dy <= 1; dy++) {
    float wy = dy < 0 ? w0.y : (dy == 0 ? w1.y : w2.y);
    for(int dx = -1; dx <= 1; dx++) {
      float wx = dx < 0 ? w0.x : (dx == 0 ? w1.x : w2.x);
      int k = GroundSample(m, c.x + dx, c.y + dy);
      int found = -1;
      for(int e = 0; e < count; e++) {
        if(material[e] == k) {
          found = e;
        }
      }
      if(found < 0 && count < 4) {
        found = count++;
        material[found] = k;
      }
      if(found >= 0) {
        share[found] += wx * wy;
      }
    }
  }
  // the share changes by about 1 per sample across a boundary
  float samples = m.scale.z * 0.5 * (m.scale.x + m.scale.y);
  float temperature = max(samples, 1e-3);
  float top = max(max(share.x, share.y), max(share.z, share.w));
  weight = vec4(0.0);
  for(int e = 0; e < count; e++) {
    weight[e] = exp((share[e] - top) / temperature);
  }
  weight /= weight.x + weight.y + weight.z + weight.w;
  // drop the materials that hardly show
  int kept = 0;
  ivec4 kept_material = ivec4(0);
  vec4 kept_weight = vec4(0.0);
  for(int e = 0; e < count; e++) {
    if(weight[e] > 2e-3) {
      kept_material[kept] = material[e];
      kept_weight[kept] = weight[e];
      kept++;
    }
  }
  material = kept_material;
  weight = kept_weight / (kept_weight.x + kept_weight.y + kept_weight.z +
                          kept_weight.w);
  return kept;
}

// a sample of level l of the aerial image of map m at xy of the terrain
// frame: its sRGB color and its share over the materials, bilinear; false
// where the level lacks one of the four samples about xy
bool GroundImageLevel(GroundMap m, int l, vec2 xy, out vec4 color) {
  color = vec4(0.0);
  int t = m.image.x + 6 * l;
  ivec2 corner = ivec2(int(ground_indices[t]), int(ground_indices[t + 1]));
  ivec2 size = ivec2(int(ground_indices[t + 2]), int(ground_indices[t + 3]));
  int first = int(ground_indices[t + 4]);
  vec2 s = xy / (m.image_scale.xy * exp2(float(l))) - vec2(corner);
  if(size.x < 2 || size.y < 2 || any(lessThan(s, vec2(0.0))) ||
     any(greaterThan(s, vec2(size - 1)))) {
    return false;
  }
  ivec2 i = min(ivec2(floor(s)), size - 2);
  vec2 f = s - vec2(i);
  int k = first + i.y * size.x + i.x;
  uint p00 = ground_indices[k], p10 = ground_indices[k + 1];
  uint p01 = ground_indices[k + size.x], p11 = ground_indices[k + size.x + 1];
  if(p00 == 0u || p10 == 0u || p01 == 0u || p11 == 0u) {
    return false;
  }
  color = mix(mix(unpackUnorm4x8(p00), unpackUnorm4x8(p10), f.x),
              mix(unpackUnorm4x8(p01), unpackUnorm4x8(p11), f.x), f.y);
  return true;
}

// the first level of the image of m from l on with samples about xy
bool GroundImageFrom(GroundMap m, int l, vec2 xy, out vec4 color) {
  for(int k = max(l, 0); k < m.image.y; k++) {
    if(GroundImageLevel(m, k, xy, color)) {
      return true;
    }
  }
  color = vec4(0.0);
  return false;
}

// the aerial image of map index at world position p, for a pixel of
// footprint m: its sRGB color, and in w its share over the materials (0
// where it has none). Of the levels whose samples are about the size of the
// pixel, the two either side blended, or the coarser ones where they have
// none.
vec4 GroundImage(int index, vec3 p, float footprint) {
  GroundMap m = ground_maps[index];
  if(m.image.y == 0) {
    return vec4(0.0);
  }
  vec2 xy = (m.world_to_map * vec4(p, 1.0)).xy;
  float level = max(
    log2(max(footprint, 1e-6) / max(m.image_scale.x, m.image_scale.y)), 0.0);
  int l = int(floor(level));
  vec4 fine, coarse;
  bool has_fine = GroundImageFrom(m, l, xy, fine);
  bool has_coarse = GroundImageFrom(m, l + 1, xy, coarse);
  if(!has_fine) {
    return coarse;
  }
  if(!has_coarse) {
    return fine;
  }
  return mix(fine, coarse, level - float(l));
}

// height k (m) of the heights from word first of the image of m
float GroundImageHeightAt(GroundMap m, int first, int k) {
  uint word = ground_indices[first + (k >> 2)];
  return float((word >> (8u * uint(k & 3))) & 0xffu) * m.image_scale.z;
}

// the height (m) above the ground of what level l of the image of m shows
// at xy of the terrain frame, bilinear; false where the level has no
// heights about xy
bool GroundImageHeightLevel(GroundMap m, int l, vec2 xy, out float height) {
  height = 0.0;
  int t = m.image.x + 6 * l;
  int first = int(ground_indices[t + 5]);
  if(first < 0) {
    return false;
  }
  ivec2 corner = ivec2(int(ground_indices[t]), int(ground_indices[t + 1]));
  ivec2 size = ivec2(int(ground_indices[t + 2]), int(ground_indices[t + 3]));
  vec2 s = xy / (m.image_scale.xy * exp2(float(l))) - vec2(corner);
  if(size.x < 2 || size.y < 2 || any(lessThan(s, vec2(0.0))) ||
     any(greaterThan(s, vec2(size - 1)))) {
    return false;
  }
  ivec2 i = min(ivec2(floor(s)), size - 2);
  vec2 f = s - vec2(i);
  int k = i.y * size.x + i.x;
  height = mix(mix(GroundImageHeightAt(m, first, k),
                   GroundImageHeightAt(m, first, k + 1), f.x),
               mix(GroundImageHeightAt(m, first, k + size.x),
                   GroundImageHeightAt(m, first, k + size.x + 1), f.x),
               f.y);
  return true;
}

// the farthest (m) along the ground before a point of the terrain that
// GroundImageRelief looks for heights seen there
const float kGroundReliefReach = 40.0;

// where the line of sight meets what the aerial image of map index shows
// standing up (its heights): the line through the point p (world) of the
// terrain's surface along d (world, unit, away from the eye), from at most
// reach (m) before p; the surface about p is the plane of normal n. Returns
// the world position of the image seen, p where it has no heights there, and
// in normal (world, up) the normal of the heights there. The heights of the
// finest level with heights at p, unless a pixel (of footprint m) covers more
// than a few of its samples.
vec3 GroundImageRelief(int index, vec3 p, vec3 d, vec3 n, float footprint,
                       float reach, out vec3 normal) {
  normal = n;
  GroundMap m = ground_maps[index];
  if(m.image.y == 0 || m.image_scale.w <= 0.0) {
    return p;
  }
  mat3 r = mat3(m.world_to_map);
  vec3 o = (m.world_to_map * vec4(p, 1.0)).xyz;
  vec3 dm = r * d;
  vec3 up = r * n;
  up *= up.z > 0.0 ? -1.0 : 1.0; // z is down
  if(up.z > -0.3) {
    return p; // too steep a surface for heights along z
  }
  float spacing = min(m.image_scale.x, m.image_scale.y);
  int l = -1;
  float h;
  for(int k = 0; k < m.image.y && l < 0; k++) {
    if(GroundImageHeightLevel(m, k, o.xy, h)) {
      l = k;
    }
  }
  spacing *= exp2(float(max(l, 0)));
  // up close, where a sample covers many pixels, heights of a few samples
  // across would be smooth mounds, not trees: they rise from nothing as a
  // sample comes to cover 6 pixels, to their full height at 2
  float rise = smoothstep(spacing / 6.0, spacing / 2.0, footprint);
  if(l < 0 || footprint > 4.0 * spacing || rise <= 0.0) {
    return p;
  }
  // the height above the plane of a point o + dm t: rate t
  vec2 slope = -up.xy / up.z;
  float rate = dot(slope, dm.xy) - dm.z;
  if(rate >= -1e-4) {
    return p; // the line rises from the plane
  }
  // from where the line is the highest height above the plane, but no
  // farther than kGroundReliefReach along the ground (the plane departs from
  // the terrain), in steps of half a sample
  float along = max(length(dm.xy), 1e-6);
  float t0 = max(max(rise * m.image_scale.w / rate, -reach),
                 -kGroundReliefReach / along);
  int steps = clamp(int(along * -t0 / (0.5 * spacing)) + 2, 4, 128);
  float dt = -t0 / float(steps);
  float t_last = t0;
  float gap_last = rate * t0;
  float t_hit = 0.0;
  for(int s = 1; s <= steps; s++) {
    float t = t0 + dt * float(s);
    float above = rate * t;
    float h_here;
    GroundImageHeightLevel(m, l, (o + dm * t).xy, h_here);
    float gap = above - rise * h_here;
    if(gap <= 0.0) {
      t_hit = mix(t_last, t, gap_last / max(gap_last - gap, 1e-6));
      break;
    }
    t_last = t;
    gap_last = gap;
  }
  vec2 q = (o + dm * t_hit).xy;
  float hx0, hx1, hy0, hy1;
  GroundImageHeightLevel(m, l, q - vec2(0.5 * spacing, 0.0), hx0);
  GroundImageHeightLevel(m, l, q + vec2(0.5 * spacing, 0.0), hx1);
  GroundImageHeightLevel(m, l, q - vec2(0.0, 0.5 * spacing), hy0);
  GroundImageHeightLevel(m, l, q + vec2(0.0, 0.5 * spacing), hy1);
  // the surface z = plane - height, its normal up (toward -z)
  vec2 gradient = rise * vec2(hx1 - hx0, hy1 - hy0) / spacing;
  normal = normalize(transpose(r) * vec3(slope - gradient, -1.0));
  normal *= dot(normal, n) < 0.0 ? -1.0 : 1.0;
  return p + d * t_hit;
}

// the share of a pixel of footprint f (m) at distance d from the middle of
// a road that a line from distance a to b covers (box filtered)
float GroundLineCover(float d, float a, float b, float f) {
  return (clamp(d + 0.5 * f, a, b) - clamp(d - 0.5 * f, a, b)) / f;
}

// a point of the ground on or near a road of a material map (GroundRoadAt)
struct GroundRoadPoint {
  float cover;    // the share of the pixel on the road's asphalt, 0 off it
  vec2 uv;        // the distance along the road and across it (m)
  vec2 along;     // the direction of the road (map frame, unit)
  int material;   // the road's asphalt in ground_materials, -1 for none
  vec4 marking;   // the paint: linear color, its share in w
  float tar;      // the share of the pixel of the tar sealing the cracks
  vec2 slope;     // of the surface (up) along the road and across it, of
                  // its pavement markers and their recesses
  float retro;    // the share of the pixel of the markers' faces
  vec3 retro_color; // their color (linear)
};

// the retroreflective faces of the pavement markers: each end of a two-way
// marker a face whose normal is kRetroTilt above the road, facing the
// traffic coming toward it; light it returns back toward where it came
// from in a cone about kRetroSpread (rad) wide, kRetroGain (1/sr) at its
// middle per unit of irradiance across the face, some five hundred times a
// white diffuse surface's 1/pi (less than a real face's thousands, so that
// the tone mapping keeps their color): lit by headlamps, the faces glow
// for the driver behind them, and lit by the sun only seen from beside its
// line
const float kRetroTilt = 0.5236;   // 30 degrees
const float kRetroSpread = 0.04;
const float kRetroGain = 150.0;

// the normal of the face of a marker seen from v, on a road of normal up
// running along along: the face at the end toward the viewer
vec3 GroundRetroFace(vec3 up, vec3 along, vec3 v) {
  float toward = dot(v, along) >= 0.0 ? 1.0 : -1.0;
  return normalize(sin(kRetroTilt) * up + cos(kRetroTilt) * toward * along);
}

// the share of the irradiance from l that a face of normal face returns
// toward v, per steradian
float GroundRetroLobe(vec3 face, vec3 v, vec3 l) {
  float lit = dot(face, l);
  if(lit <= 0.0 || dot(face, v) <= 0.0) {
    return 0.0;
  }
  // 1 - cos(angle) ~ angle^2 / 2: a Gaussian of the angle between l and v
  float angle2 = 2.0 * max(1.0 - dot(l, v), 0.0);
  return kRetroGain * lit * exp(-angle2 / (kRetroSpread * kRetroSpread));
}

// a step up from the side c = half (none) to c = half - ramp (all) as a
// smoothstep, s(w) = 3 w^2 - 2 w^3 of the share w of the ramp climbed, as
// Road::MarkerHeight; its slope ds/dc in slope
float GroundRise(float c, float half_extent, float ramp, out float slope) {
  float w = (half_extent - abs(c)) / ramp;
  if(w <= 0.0 || w >= 1.0) {
    slope = 0.0;
    return w <= 0.0 ? 0.0 : 1.0;
  }
  slope = -sign(c) * 6.0 * w * (1.0 - w) / ramp;
  return w * w * (3.0 - 2.0 * w);
}

// the section of a berm (core::terrain::Road::BermSection): the height (m)
// c out from its toe of the dike height h, crest at crest, level for top,
// base at base, its corners rounded over r either side; its slope dh/dc in
// slope
const float kBermRound = 0.0254;
const float kBermTaper = 1.5;
float GroundBermSection(float c, float h, float crest, float top, float base,
                        float r, out float slope) {
  float rise = h / crest;
  float fall = h / (base - crest - top);
  vec4 corner = vec4(0.0, crest, crest + top, base);
  vec4 change = vec4(rise, -rise, -fall, fall);
  float height = 0.0;
  slope = 0.0;
  if(c <= -r || c >= base + r) {
    return 0.0;
  }
  for(int k = 0; k < 4; k++) {
    float x = c - corner[k];
    if(x <= -r) {
      continue;
    }
    if(x < r) {
      height += change[k] * (x + r) * (x + r) / (4.0 * r);
      slope += change[k] * (x + r) / (2.0 * r);
    } else {
      height += change[k] * x;
      slope += change[k];
    }
  }
  return height;
}

// the distress of the pavement at distance x (m) along a road, from 0
// where it is sound to 1 where it is badly cracked: stretches of one to a
// few hundred meters, some sound without a crack, some with a crack here
// and there, some broken into blocks, as along an old mountain road, and
// within the cracked ones patches of a few tens of meters, so that the
// cracks come in clusters with gaps between them
float GroundRoadDistress(float x) {
  float stretch =
    smoothstep(0.3, 0.55, Fbm(vec2(x * (1.0 / 300.0), 0.37), 471u));
  float cluster =
    smoothstep(0.25, 0.65, Fbm(vec2(x * (1.0 / 40.0), 1.91), 469u));
  return stretch * (0.5 + 0.5 * cluster);
}

// the line of a crack across the road at lateral position l (m), for the
// crack of stretch c: where it crosses the road along it (m), wandering at
// scales of meters, decimeters and centimeters so that it runs jagged
float GroundCrackAt(float l, float at, float skew, float c_seed) {
  return at + skew * l + 0.5 * (Fbm(vec2(l * 0.6, c_seed), 439u) - 0.5) +
         0.1 * (Fbm(vec2(l * 4.0, c_seed), 441u) - 0.5) +
         0.02 * (ValueNoise(vec2(l * 40.0, c_seed), 445u) - 0.5);
}

// the line of a crack along the road at distance x (m), about lateral
// position l0 (m): wandering at scales of ten meters, a meter and
// centimeters
float GroundCrackAlong(float x, float l0, float seed) {
  return l0 + 0.4 * (Fbm(vec2(x * 0.06, seed), 473u) - 0.5) +
         0.14 * (Fbm(vec2(x * 0.7, seed), 475u) - 0.5) +
         0.03 * (Fbm(vec2(x * 5.0, seed), 483u) - 0.5) +
         0.012 * (ValueNoise(vec2(x * 40.0, seed), 477u) - 0.5);
}

// whether the edge of a crack network between cells a and b is cracked,
// the same from either side: a random number from 0 to 1 for the pair
float GroundCrackEdge(ivec2 a, ivec2 b, uint seed) {
  return CellRandom(a + b, seed) * 0.5 +
         CellRandom(abs(a - b) + 3 * (a + b), seed + 1u) * 0.5;
}

// the distance (m) from point p (m along and across the road) to the
// nearest crack of a network of polygonal blocks about cell (m) across,
// stretched along the road by stretch: the edges between the cells of a
// Voronoi diagram (distances to the bisectors, Quilez, "Voronoi edges"),
// wavy at the block's scale and jagged at the centimeter's, each edge
// cracked where its random number is below the network's density at p, so
// that the network thins to lone cracks with loose ends at its borders
float GroundCrackNetwork(vec2 p, float cell, float stretch, float density,
                         uint seed) {
  vec2 scale = vec2(cell * stretch, cell);
  vec2 q = p / scale;
  q += 0.25 * (vec2(Fbm(q * 0.7, seed + 11u), Fbm(q * 0.7 + 5.2, seed + 17u)) -
               0.5);
  q += 0.05 / scale * (vec2(Fbm(p * 2.5, seed + 43u),
                            Fbm(p * 2.5 + 1.7, seed + 47u)) - 0.5);
  q += 0.012 / scale *
       (vec2(ValueNoise(p * 30.0, seed + 23u),
             ValueNoise(p * 30.0 + 3.1, seed + 29u)) * 2.0 - 1.0);
  ivec2 n = ivec2(floor(q));
  vec2 f = q - floor(q);
  // the cell of the nearest point
  float md = 8.0;
  vec2 mr = vec2(0.0);
  ivec2 mg = ivec2(0);
  for(int j = -1; j <= 1; j++) {
    for(int i = -1; i <= 1; i++) {
      ivec2 g = ivec2(i, j);
      vec2 o = vec2(CellRandom(n + g, seed + 31u), CellRandom(n + g, seed + 37u));
      vec2 r = vec2(g) + o - f;
      float d = dot(r, r);
      if(d < md) {
        md = d;
        mr = r;
        mg = g;
      }
    }
  }
  // the nearest cracked edge of that cell, in meters across it
  float edge = 8.0;
  for(int j = -2; j <= 2; j++) {
    for(int i = -2; i <= 2; i++) {
      ivec2 g = mg + ivec2(i, j);
      vec2 o = vec2(CellRandom(n + g, seed + 31u), CellRandom(n + g, seed + 37u));
      vec2 r = vec2(g) + o - f;
      vec2 dr = r - mr;
      if(dot(dr, dr) < 1e-5 ||
         GroundCrackEdge(n + mg, n + g, seed + 41u) > density) {
        continue;
      }
      vec2 dir = normalize(dr);
      float d = dot(0.5 * (mr + r), dir);
      // the bisector's distance in meters: its normal there dir / scale
      edge = min(edge, d / length(dir / scale));
    }
  }
  return edge;
}

// the distance from point p to the segment from a to b, and in t where
// along it the nearest point lies (0 at a, 1 at b)
float GroundSegmentDistance(vec2 p, vec2 a, vec2 b, out float t) {
  vec2 ab = b - a;
  t = clamp(dot(p - a, ab) / max(dot(ab, ab), 1e-8), 0.0, 1.0);
  return length(p - a - t * ab);
}

// the share of a pixel at p (m along and across the road), spanning f (m),
// covered by the crack of cell of the grid of side size (m), if the cell has
// one: a crack wandering from a point of the cell both ways in kSegments
// pieces each, turning a little at each, along the road, across it or at a
// slant, with up to three branches leaving it at a slant and wandering in
// turn, all of width w at the middle, narrowing toward their ends. The
// crack keeps within 0.85 size of its start, so that the cells about the
// pixel's own hold every crack that reaches it.
float GroundCrackTree(vec2 p, ivec2 cell, float size, float w, float f) {
  const int kSegments = 7;
  vec2 start = (vec2(cell) + 0.25 +
                0.5 * vec2(CellRandom(cell, 601u), CellRandom(cell, 603u))) *
               size;
  float half_length = size * (0.12 + 0.33 * CellRandom(cell, 611u));
  if(length(p - start) > 0.85 * size + w + f) {
    return 0.0;
  }
  // the direction: along the road, across it or at a slant
  float kind = CellRandom(cell, 605u);
  float sign = CellRandom(cell, 609u) < 0.5 ? -1.0 : 1.0;
  float heading = kind < 0.4   ? 0.3 * (CellRandom(cell, 607u) - 0.5)
                  : kind < 0.7 ? 1.5708 + 0.6 * (CellRandom(cell, 607u) - 0.5)
                               : sign * (0.45 + 0.6 * CellRandom(cell, 607u));
  // half the cracks run from the start one way only, and twice as far
  bool one_way = CellRandom(cell, 613u) < 0.35;
  float wide = w * (0.6 + 0.8 * CellRandom(cell, 615u));
  float cover = 0.0;
  // the main crack's points, from the end of the first way through the
  // start to the end of the second
  vec2 main_points[2 * kSegments + 1];
  main_points[kSegments] = start;
  for(int way = 0; way < 2; way++) {
    float h = heading + (way == 0 ? 3.14159 : 0.0);
    vec2 q = start;
    float step = (one_way ? 2.0 : 1.0) * half_length / float(kSegments);
    for(int k = 1; k <= kSegments; k++) {
      h += 0.9 * (CellRandom(cell + ivec2(k, way * 11), 617u) - 0.5);
      if(!(one_way && way == 0)) {
        q += step * vec2(cos(h), sin(h));
      }
      main_points[way == 0 ? kSegments - k : kSegments + k] = q;
    }
  }
  for(int k = 0; k < 2 * kSegments; k++) {
    float t;
    float d = GroundSegmentDistance(p, main_points[k], main_points[k + 1], t);
    float along = abs(float(k) + t - float(kSegments)) / float(kSegments);
    float wk = wide * (1.0 - 0.75 * along * along);
    cover = max(cover, GroundLineCover(d, -0.5 * wk, 0.5 * wk, f));
  }
  // the branches
  int branches = int(floor(4.0 * CellRandom(cell, 619u) * CellRandom(cell, 621u) *
                           1.9));
  for(int b = 0; b < 3; b++) {
    if(b >= branches) {
      break;
    }
    ivec2 bc = cell * 5 + ivec2(b, 3);
    int from = 1 + int(floor(float(2 * kSegments - 2) * CellRandom(bc, 623u)));
    vec2 q = main_points[from];
    vec2 dir = main_points[from + 1] - main_points[from - 1];
    float h = atan(dir.y, dir.x) +
              (CellRandom(bc, 625u) < 0.5 ? -1.0 : 1.0) *
                (0.5 + 0.8 * CellRandom(bc, 627u));
    float step = half_length * (0.25 + 0.5 * CellRandom(bc, 629u)) / 4.0;
    float wb = wide * (0.5 + 0.3 * CellRandom(bc, 631u));
    for(int k = 0; k < 4; k++) {
      h += 1.0 * (CellRandom(bc + ivec2(k, 0), 633u) - 0.5);
      vec2 next = q + step * vec2(cos(h), sin(h));
      float t;
      float d = GroundSegmentDistance(p, q, next, t);
      float wk = wb * (1.0 - 0.8 * (float(k) + t) / 4.0);
      cover = max(cover, GroundLineCover(d, -0.5 * wk, 0.5 * wk, f));
      q = next;
    }
  }
  return cover;
}

// the cracks of the asphalt at a point uv (m along and across the middle)
// of a road of half width h, for a pixel that spans fs (m) along the road
// and fl across it: the share of the pixel they darken, a crack wholly over
// it 1 where open and less where sealed with tar. After the cracking seen in
// Street View along Glendora Mountain Road: by stretches (GroundRoadDistress)
// sound, with a few cracks across and along the lanes, or broken into
// blocks a meter or two across and into finer map cracking in the wheel
// paths and along the edges; cracks along the middle and the wheel paths,
// across the road at irregular spacing, part or all of the way, with
// branches; open cracks 6 to 30 mm wide, those of sealed stretches under
// bands of tar about twice as wide.
float GroundRoadCracks(vec2 uv, float h, float fs, float fl) {
  float distress = GroundRoadDistress(uv.x);
  float f = max(max(fs, fl), 0.003);
  // the sealed stretches: their cracks under wide bands of tar
  float sealed =
    smoothstep(0.66, 0.72, Fbm(vec2(uv.x * (1.0 / 420.0), 2.3), 491u));
  float band = mix(1.0, 2.2, sealed);
  float strength = mix(1.0, 0.85, sealed);
  float open_width =
    (0.01 + 0.012 * distress) * (0.6 + 0.8 * ValueNoise(uv * 1.0, 493u));
  float width = open_width * band;
  float tar = 0.0;

  // cracks across the road, at irregular spacing (at most one in a stretch
  // of 5 m, anywhere in it), only where the pavement is cracked, more of
  // them where it is worse
  const float spacing = 5.0;
  int c0 = int(floor(uv.x / spacing));
  for(int c = c0 - 2; c <= c0 + 2; c++) {
    ivec2 cell = ivec2(c, 0);
    float at = (float(c) + CellRandom(cell, 409u)) * spacing;
    if(CellRandom(cell, 401u) > 0.35 * GroundRoadDistress(at)) {
      continue;
    }
    float reach = CellRandom(cell, 419u) < 0.25
                    ? 1.0
                    : 0.25 + 0.6 * CellRandom(cell, 421u);
    bool from_left = CellRandom(cell, 431u) < 0.5;
    float l0 = from_left ? h * (1.0 - 2.0 * reach) : -h;
    float l1 = from_left ? h : h * (2.0 * reach - 1.0);
    float c_seed = float(c) * 3.7;
    float skew = 1.2 * (CellRandom(cell, 433u) - 0.5);
    float gaps =
      smoothstep(0.15, 0.3, ValueNoise(vec2(uv.y * 1.3, c_seed), 437u));
    float ends = smoothstep(l0 - 0.05, l0 + 0.3, uv.y) *
                 (1.0 - smoothstep(l1 - 0.3, l1 + 0.05, uv.y));
    if(ends * gaps > 0.0) {
      float s = uv.x - GroundCrackAt(uv.y, at, skew, c_seed);
      tar = max(tar, ends * gaps *
                       GroundLineCover(s, -0.5 * width, 0.5 * width, f));
    }
    // branches: from a point of the crack at a slant for half a meter to
    // two meters, thinning toward their ends
    for(int k = 0; k < 2; k++) {
      ivec2 bc = ivec2(c, k + 1);
      if(CellRandom(bc, 451u) > 0.6) {
        continue;
      }
      float lb = mix(l0, l1, 0.15 + 0.7 * CellRandom(bc, 453u));
      float run = (0.5 + 1.5 * CellRandom(bc, 455u)) *
                  (CellRandom(bc, 457u) < 0.5 ? -1.0 : 1.0);
      float slope = (0.4 + 0.8 * CellRandom(bc, 459u)) *
                    (CellRandom(bc, 461u) < 0.5 ? -1.0 : 1.0);
      float t = (uv.y - lb) / run;
      if(t < 0.0 || t > 1.0) {
        continue;
      }
      float s = uv.x - GroundCrackAt(lb, at, skew, c_seed) -
                slope * (uv.y - lb) -
                0.04 * (Fbm(vec2(uv.y * 8.0, c_seed + 9.1 * float(k)),
                            463u) - 0.5);
      float wb = width * (1.0 - 0.7 * t);
      tar = max(tar, (1.0 - smoothstep(0.7, 1.0, t)) *
                       GroundLineCover(s, -0.5 * wb, 0.5 * wb, f));
    }
  }

  // wandering cracks in every direction, with branches, in cells of 7 m
  // of which more hold one where the pavement is worse; their jaggedness at
  // the decimeter's and centimeter's scales from a small shift of the point
  {
    const float size = 7.0;
    vec2 pj = uv +
              0.07 * (vec2(Fbm(uv * 1.2, 647u), Fbm(uv * 1.2 + 4.1, 649u)) -
                      0.5) +
              0.01 * (vec2(ValueNoise(uv * 25.0, 641u),
                           ValueNoise(uv * 25.0 + 7.3, 643u)) * 2.0 - 1.0);
    ivec2 n = ivec2(floor(uv / size));
    for(int j = -1; j <= 1; j++) {
      for(int i = -1; i <= 1; i++) {
        ivec2 cell = n + ivec2(i, j);
        vec2 middle = (vec2(cell) + 0.5) * size;
        if(abs(middle.y) > h + 0.5 * size ||
           CellRandom(cell, 645u) >
             0.9 * GroundRoadDistress(middle.x)) {
          continue;
        }
        tar = max(tar, GroundCrackTree(pj, cell, size, width, f));
      }
    }
  }

  // cracks along the road: the middle's seam and each lane's wheel paths
  // and edge, each in pieces of a few to tens of meters, longer where the
  // pavement is worse
  for(int k = 0; k < 6; k++) {
    float side = k < 3 ? -1.0 : 1.0;
    int kind = k % 3;
    float l0 = kind == 0 ? 0.0 : side * (kind == 1 ? 0.5 * h : h - 0.35);
    if(kind == 0 && side > 0.0) {
      continue; // one seam in the middle
    }
    float seed = 11.3 * float(k) + 1.7;
    float l = GroundCrackAlong(uv.x, l0, seed);
    float present =
      ValueNoise(vec2(uv.x * 0.1, seed), 479u) * 0.6 +
      ValueNoise(vec2(uv.x * 0.6, seed), 481u) * 0.4;
    float on = distress > 0.05
                 ? smoothstep(0.0, 0.05,
                              present - (1.0 - 0.5 * distress +
                                         (kind == 0 ? -0.05 : 0.1)))
                 : 0.0;
    if(on > 0.0) {
      tar = max(tar, on * GroundLineCover(uv.y - l, -0.5 * width, 0.5 * width,
                                          f));
    }
  }

  // block cracking, then map (alligator) cracking in the wheel paths and
  // along the edges, in patches where the pavement is worst
  if(distress > 0.0) {
    float a = abs(uv.y);
    float paths =
      max(max(exp(-pow((a - 0.5 * h + 0.75) / 0.45, 2.0)),
              exp(-pow((a - 0.5 * h - 0.75) / 0.45, 2.0))),
          smoothstep(h - 1.2, h - 0.3, a));
    float patches = Fbm(uv * vec2(1.0 / 12.0, 1.0 / 4.0), 487u);
    // few of the edges cracked, and those in pieces, so that the network
    // seldom closes about a block: cracks that run on, turn, branch and
    // stop, of blocks of two scales
    float blocks = clamp(distress * (0.5 + 0.5 * patches), 0.0, 0.62);
    float map = clamp((1.8 * distress * patches + 0.5 * paths) *
                        distress - 0.75, 0.0, 1.0);
    if(blocks > 0.0) {
      float pieces =
        smoothstep(0.12, 0.25, ValueNoise(uv * vec2(0.8, 1.1), 505u));
      float wn = width * (0.7 + 0.8 * ValueNoise(uv * 0.7, 503u));
      float d = GroundCrackNetwork(uv, 2.2, 1.3, blocks, 501u);
      tar = max(tar, pieces * GroundLineCover(d, -0.5 * wn, 0.5 * wn, f));
      d = GroundCrackNetwork(uv, 5.0, 1.6, 0.8 * blocks, 511u);
      tar = max(tar, pieces * GroundLineCover(d, -0.5 * wn, 0.5 * wn, f));
    }
    if(map > 0.0) {
      float d = GroundCrackNetwork(uv, 0.8, 1.0, map, 521u);
      float w = max(0.6 * open_width, 0.002);
      tar = max(tar, GroundLineCover(d, -0.5 * w, 0.5 * w, f));
    }
  }
  return strength * tar;
}

// the roads of map index at world position p, for a pixel whose screen
// derivatives of the position are dpx and dpy (world): the nearest road's
// asphalt, its paint and its sealed cracks there. The distance from the
// middle is that from the nearest of the straight pieces listed in the
// square of the grid about p, and the distance along it that of the piece's
// start plus the way along the piece. Each line is filtered over the
// pixel's extent across it (lines along the road by its extent across the
// road, cracks across it by its extent along it), so that seen from low
// over the road the lines stay sharp. The asphalt ends irregularly about the
// road's half width, as the edge of a worn road does, and the paint with it.
// color of coverage alpha laid over a marking (color and coverage)
vec4 GroundOver(vec4 marking, vec3 color, float alpha) {
  float a = alpha + marking.a * (1.0 - alpha);
  vec3 c = color * alpha + marking.rgb * marking.a * (1.0 - alpha);
  return vec4(c / max(a, 1e-6), a);
}

GroundRoadPoint GroundRoadAt(int index, vec3 p, vec3 dpx, vec3 dpy) {
  GroundRoadPoint r;
  r.cover = 0.0;
  r.uv = vec2(0.0);
  r.along = vec2(1.0, 0.0);
  r.material = -1;
  r.marking = vec4(0.0);
  r.tar = 0.0;
  r.slope = vec2(0.0);
  r.retro = 0.0;
  r.retro_color = vec3(0.0);
  GroundMap m = ground_maps[index];
  if(m.roads.w == 0) {
    return r;
  }
  vec2 xy = (m.world_to_map * vec4(p, 1.0)).xy;
  ivec2 c = ivec2(floor((xy - m.road_grid.xy) * m.road_grid.z));
  if(any(lessThan(c, ivec2(0))) || c.x >= m.roads.z || c.y >= m.roads.w) {
    return r;
  }
  int square = m.roads.y + c.y * m.roads.z + c.x;
  int first = int(ground_indices[square]);
  int last = int(ground_indices[square + 1]);
  float best = 1e30;
  int piece = -1;
  float t_best = 0.0;
  for(int e = first; e < last; e++) {
    int w = int(ground_indices[e]);
    vec2 a = vec2(uintBitsToFloat(ground_indices[w]),
                  uintBitsToFloat(ground_indices[w + 1]));
    vec2 b = vec2(uintBitsToFloat(ground_indices[w + 2]),
                  uintBitsToFloat(ground_indices[w + 3]));
    vec2 ab = b - a;
    vec2 ap = xy - a;
    float t = clamp(dot(ap, ab) / max(dot(ab, ab), 1e-12), 0.0, 1.0);
    vec2 off = ap - ab * t;
    float d2 = dot(off, off);
    if(d2 < best) {
      best = d2;
      piece = w;
      t_best = t;
    }
  }
  if(piece < 0) {
    return r;
  }
  vec2 a = vec2(uintBitsToFloat(ground_indices[piece]),
                uintBitsToFloat(ground_indices[piece + 1]));
  vec2 b = vec2(uintBitsToFloat(ground_indices[piece + 2]),
                uintBitsToFloat(ground_indices[piece + 3]));
  float length_ab = max(length(b - a), 1e-6);
  r.along = (b - a) / length_ab;
  vec2 across = vec2(-r.along.y, r.along.x);
  float station = uintBitsToFloat(ground_indices[piece + 4]) +
                  t_best * length_ab;
  int road = int(ground_indices[piece + 5]);
  r.uv = vec2(station, dot(xy - a, across));
  int t = m.roads.x + 35 * road;
  float values[11];
  for(int k = 0; k < 11; k++) {
    values[k] = uintBitsToFloat(ground_indices[t + k]);
  }
  r.material = int(ground_indices[t + 11]);
  // the pixel's extent across the road and along it (m)
  mat3 to_map = mat3(m.world_to_map);
  vec2 mx = (to_map * dpx).xy, my = (to_map * dpy).xy;
  float fl = max(length(vec2(dot(mx, across), dot(my, across))), 1e-4);
  float fs = max(length(vec2(dot(mx, r.along), dot(my, r.along))), 1e-4);
  float d = sqrt(best);
  // the edge of the asphalt, broken as that of a worn road: out from the
  // half width by up to 0.5 m and in by up to 0.3 m (0.1 m out on average,
  // about 0.3 m beyond the edge line), wandering over meters, bitten into
  // by patches a few decimeters across, ragged at centimeters
  float side = r.uv.y >= 0.0 ? 1.0 : -1.0;
  vec2 e = vec2(r.uv.x, side * 13.1);
  vec2 q = vec2(r.uv.x, d);
  float edge = values[0] + 0.1 +
               0.4 * (Fbm(e * vec2(0.3, 1.0), 461u) - 0.5) +
               0.35 * (Fbm(q * 2.2 + e.y, 463u) - 0.5) +
               0.08 * (ValueNoise(q * 25.0 + e.y, 469u) - 0.5);
  // the berm of this side about the point, if any: the last of the side's
  // stretches to start before it, and the share g of its height there (its
  // ends rising over kBermTaper), its slope along g_a; its asphalt laid out
  // to its back
  float berm_height = uintBitsToFloat(ground_indices[t + 26]);
  float berm_g = 0.0, berm_g_a = 0.0;
  if(berm_height > 0.0) {
    int list = int(ground_indices[t + (side > 0.0 ? 31 : 33)]);
    int lo = 0, hi = int(ground_indices[t + (side > 0.0 ? 32 : 34)]);
    while(lo < hi) {
      int mid = (lo + hi) / 2;
      if(uintBitsToFloat(ground_indices[list + 2 * mid]) <= r.uv.x) {
        lo = mid + 1;
      } else {
        hi = mid;
      }
    }
    if(lo > 0) {
      float start = uintBitsToFloat(ground_indices[list + 2 * lo - 2]);
      float end = uintBitsToFloat(ground_indices[list + 2 * lo - 1]);
      if(r.uv.x < end) {
        float from_start = r.uv.x - start, to_end = end - r.uv.x;
        float w = min(from_start, to_end) / kBermTaper;
        berm_g = 1.0;
        if(w < 1.0) {
          berm_g = w * w * (3.0 - 2.0 * w);
          berm_g_a = (from_start <= to_end ? 1.0 : -1.0) * 6.0 * w *
                     (1.0 - w) / kBermTaper;
        }
        edge = max(edge, values[0] +
                           uintBitsToFloat(ground_indices[t + 30]) +
                           uintBitsToFloat(ground_indices[t + 29]) + 0.03);
      }
    }
  }
  r.cover = GroundLineCover(d, -1.0, edge, max(fl, 0.03));
  if(r.cover <= 0.0) {
    return r;
  }
  float center = GroundLineCover(d, values[1] - 0.5 * values[2],
                                 values[1] + 0.5 * values[2], fl);
  float edge_line = GroundLineCover(d, values[3] - 0.5 * values[4],
                                    values[3] + 0.5 * values[4], fl);
  vec3 color = center >= edge_line ? vec3(values[5], values[6], values[7])
                                   : vec3(values[8], values[9], values[10]);
  float wear = mix(0.7, 1.0, smoothstep(0.3, 0.6, Fbm(xy * 1.5, 241u)));
  r.marking = vec4(color, max(center, edge_line) * wear * r.cover);
  // the pavement markers, half a spacing along and every spacing after,
  // squared with the road: one on the middle, or a pair, the right
  // (+uv.y, z down) there and the left a stagger further along; each in
  // its recess, the
  // freshly ground asphalt lighter, the shadows of its sawn walls dark where
  // it is deep; their faces catch the light, brighter than paint
  float spacing = uintBitsToFloat(ground_indices[t + 12]);
  if(spacing > 0.0) {
    float offset = uintBitsToFloat(ground_indices[t + 13]);
    float stagger = uintBitsToFloat(ground_indices[t + 14]);
    float half_length = 0.5 * uintBitsToFloat(ground_indices[t + 15]);
    float half_width = 0.5 * uintBitsToFloat(ground_indices[t + 16]);
    float recess_half = 0.5 * uintBitsToFloat(ground_indices[t + 20]);
    float flat_half = 0.5 * uintBitsToFloat(ground_indices[t + 21]);
    float recess_side = 0.5 * uintBitsToFloat(ground_indices[t + 22]);
    bool left = offset > 0.0 && r.uv.y < 0.0;
    float b = offset > 0.0 ? abs(r.uv.y) - offset : r.uv.y;
    float a = mod(r.uv.x - (left ? stagger : 0.0), spacing) - 0.5 * spacing;
    // the relief, for the normal: the slopes of the shape the terrain gives
    // the physics (Road::MarkerHeight; Road::kMarkerRamp 0.02 m,
    // Road::kRecessWall 0.01 m), each ramp at least the pixel's extent so
    // that a step far away shades as its average over the pixel
    float s_a, s_b, t_a, t_b;
    float height = uintBitsToFloat(ground_indices[t + 23]);
    float depth = uintBitsToFloat(ground_indices[t + 24]);
    bool dome = uintBitsToFloat(ground_indices[t + 25]) > 0.5;
    vec2 slope;
    if(dome) {
      // a dome marker_length across: h = H (1 - s^2)^(3/2), s = r / R,
      // its slopes faded as the pixel grows past its radius
      float radius = half_length;
      float q = 1.0 - dot(vec2(a, b), vec2(a, b)) / (radius * radius);
      slope = q > 0.0 ? -3.0 * height * sqrt(q) / (radius * radius) *
                          vec2(a, b) *
                          clamp(radius / max(fs, fl), 0.0, 1.0)
                      : vec2(0.0);
    } else {
      float m_a = GroundRise(a, half_length, max(0.02, fs), s_a);
      float m_b = GroundRise(b, half_width, max(0.02, fl), s_b);
      slope = height * vec2(s_a * m_b, m_a * s_b);
    }
    if(recess_half > 0.0) {
      float r_a = GroundRise(a, recess_half,
                             max(recess_half - flat_half, fs), t_a);
      float r_b = GroundRise(b, recess_side, max(0.01, fl), t_b);
      slope -= depth * vec2(t_a * r_b, r_a * t_b);
    }
    // across the road, as uv.y; the left of a pair is mirrored, b = -uv.y
    // - offset
    r.slope = vec2(slope.x, left ? -slope.y : slope.y);
    if(recess_half > 0.0) {
      float recess = GroundLineCover(a, -recess_half, recess_half, fs) *
                     GroundLineCover(b, -recess_side, recess_side, fl);
      if(recess > 0.0) {
        float deep = 1.0 - smoothstep(flat_half, recess_half, abs(a));
        float wall = 1.0 - smoothstep(0.0, 0.012,
                                      recess_side - abs(b));
        // the light the walls keep from the floor at their feet
        vec3 ground = mix(vec3(0.5, 0.49, 0.47), vec3(0.02),
                          0.6 * wall * deep);
        r.marking = GroundOver(r.marking, ground,
                               recess * (0.3 + 0.3 * wall * deep));
      }
    }
    float marker =
      dome ? GroundLineCover(length(vec2(a, b)), -half_length, half_length,
                             max(fs, fl))
           : GroundLineCover(a, -half_length, half_length, fs) *
               GroundLineCover(b, -half_width, half_width, fl);
    if(marker > 0.0) {
      vec3 marker_color = vec3(uintBitsToFloat(ground_indices[t + 17]),
                               uintBitsToFloat(ground_indices[t + 18]),
                               uintBitsToFloat(ground_indices[t + 19]));
      if(dome) {
        // glazed ceramic, its color all over; the relief shades it
        r.marking = GroundOver(r.marking, marker_color, marker);
      } else {
        // the faces at the ends, the top between them darker
        float face = smoothstep(0.35, 0.6, abs(a) / half_length);
        r.marking = GroundOver(r.marking,
                               marker_color * mix(0.45, 1.0, face), marker);
        // seen from along the road, a face covers about half the marker
        r.retro = 0.5 * marker * r.cover;
        r.retro_color = marker_color;
      }
    }
  }
  // the berm's relief, for the normal: the slopes of the section the
  // terrain gives the physics, its rounding at least half the pixel's
  // extent across the road so that a corner far away shades as its average
  if(berm_g > 0.0) {
    float h_c;
    float c = d - values[0] - uintBitsToFloat(ground_indices[t + 30]);
    float section = GroundBermSection(
      c, berm_height, uintBitsToFloat(ground_indices[t + 27]),
      uintBitsToFloat(ground_indices[t + 28]),
      uintBitsToFloat(ground_indices[t + 29]),
      max(kBermRound, 0.5 * fl), h_c);
    r.slope += vec2(section * berm_g_a, side * h_c * berm_g);
  }
  r.tar = r.cover * GroundRoadCracks(r.uv, values[0], fs, fl);
  return r;
}

// the weights of the materials of a map at a point beside a road there
// (road from GroundRoadAt): those of the road's asphalt (its texture) by the
// share of the pixel on the road, so that the asphalt of the map, which
// keeps the soil of the pavement for the physics out to its edge in samples
// of the map, shows only where the road is drawn; the others made up to 1.
// Unchanged where the asphalt is all there is.
vec4 GroundRoadWeights(int count, ivec4 material, vec4 weight,
                       GroundRoadPoint road) {
  if(road.material < 0 || road.cover >= 1.0) {
    return weight;
  }
  int layer = ground_materials[road.material].layers.x;
  vec4 kept = weight;
  float sum = 0.0;
  for(int e = 0; e < count; e++) {
    if(ground_materials[material[e]].layers.x == layer) {
      kept[e] *= road.cover;
    }
    sum += kept[e];
  }
  return sum > 1e-3 ? kept / sum : weight;
}

// the weights of materials where they meet, given their heights there (0
// to 1, of their height maps, 0.5 without): the higher shows, the lower
// only where its weight lifts it within a few hundredths of the higher, so
// that stones stand out of the sand instead of fading into it (height
// blending). Unchanged unless a material has a height map.
vec4 GroundHeightBlend(int count, ivec4 material, vec4 weight,
                       vec4 height) {
  bool any = false;
  for(int e = 0; e < count; e++) {
    any = any || ground_materials[material[e]].layers.w >= 0;
  }
  if(!any || count < 2) {
    return weight;
  }
  const float depth = 0.06;
  float top = -1e9;
  vec4 lifted = vec4(-1e9);
  for(int e = 0; e < count; e++) {
    // a weight near 0 sinks a material below any texture's highest point
    lifted[e] = height[e] + 1.2 * weight[e];
    top = max(top, lifted[e]);
  }
  vec4 blended = vec4(0.0);
  for(int e = 0; e < count; e++) {
    blended[e] = max(lifted[e] - top + depth, 0.0);
  }
  return blended / (blended.x + blended.y + blended.z + blended.w);
}

// ---------------------------------------------------------------------------
// the look of a material varied over the ground and the loose stones drawn
// over it (core::environment::GroundVariation and GroundStones), from fixed
// noise and hashes of the map frame's x, y (m), the same in mesh.frag and
// raytrace.comp

// the factor of a material's color at xy, and the share of fines there
struct GroundVaried {
  vec3 tint;
  float fines;
};

GroundVaried GroundVariationAt(GroundMaterial g, vec2 xy) {
  GroundVaried v;
  v.tint = vec3(1.0);
  v.fines = 0.0;
  if(g.variation.x > 0.0) {
    vec2 q = xy * g.variation.x;
    // Fbm is about 0.5 +- 0.25: about -1 to 1 here
    float b = clamp((Fbm(q, 41u) - 0.5) * 4.0, -1.0, 1.0);
    float h = clamp((Fbm(q * 1.7 + vec2(3.1, 7.7), 43u) - 0.5) * 4.0,
                    -1.0, 1.0);
    v.tint = vec3(1.0 + g.variation.y * b);
    // toward red-brown (h > 0) or toward gray (h < 0)
    v.tint *= max(vec3(1.0) + g.variation.z * h * vec3(0.5, 0.0, -0.7),
                  vec3(0.0));
  }
  if(g.variation.w > 0.0) {
    // the patches where the noise is above the level that about the fines
    // share of the ground is over
    float f = Fbm(xy * g.marks.z, 47u);
    float level = 0.5 + 0.25 * (1.0 - 2.0 * g.variation.w);
    v.fines = smoothstep(level - 0.04, level + 0.04, f);
  }
  return v;
}

// the dry fines over a material: lighter, grayer and smoother than the
// stones they lie between
vec3 GroundFinesColor(vec3 c) {
  float l = dot(c, vec3(0.2126, 0.7152, 0.0722));
  return mix(c, vec3(l), 0.35) * 1.35;
}

// a loose stone over the ground at xy: its cover of the point (0 to 1), the
// factor of the ground's color there and the slope of its dome (up, along
// the map's x and y)
struct GroundStone {
  float cover;
  vec3 shade;
  vec2 slope;
};

GroundStone GroundStonesAt(GroundMaterial g, vec2 xy, float footprint) {
  GroundStone s;
  s.cover = 0.0;
  s.shade = vec3(1.0);
  s.slope = vec2(0.0);
  if(g.stones.x <= 0.0) {
    return s;
  }
  // two sizes of cell: the median size and two and a half times it, the
  // larger stones fewer
  for(int o = 0; o < 2; o++) {
    float cell = (o == 0 ? 1.0 : 2.5) / g.stones.y;
    // too small to see: their average, the ground's own color
    float seen = 1.0 - smoothstep(0.25, 0.6, footprint / cell);
    if(seen <= 0.0) {
      continue;
    }
    vec2 q = xy / cell;
    ivec2 c0 = ivec2(floor(q));
    uint seed = 61u + 13u * uint(o);
    float coverage = g.stones.x * (o == 0 ? 1.0 : 0.5);
    for(int dj = -1; dj <= 1; dj++) {
      for(int di = -1; di <= 1; di++) {
        ivec2 c = c0 + ivec2(di, dj);
        if(CellRandom(c, seed) >= coverage) {
          continue;
        }
        vec2 center = vec2(c) + vec2(CellRandom(c, seed + 1u),
                                     CellRandom(c, seed + 2u));
        float r = 0.3 + 0.25 * CellRandom(c, seed + 3u); // cells
        float a = 6.2831853 * CellRandom(c, seed + 4u);
        float e = 0.6 + 0.4 * CellRandom(c, seed + 5u);
        vec2 d = q - center;
        vec2 local = vec2(cos(a) * d.x + sin(a) * d.y,
                          (-sin(a) * d.x + cos(a) * d.y) / e);
        float rho = length(local) / r;
        if(rho >= 1.0) {
          continue;
        }
        float edge = clamp(footprint / (cell * r), 0.02, 1.0);
        float cover = (1.0 - smoothstep(1.0 - edge, 1.0, rho)) * seen;
        if(cover <= s.cover) {
          continue;
        }
        s.cover = cover;
        float tone = (2.0 * CellRandom(c, seed + 6u) - 1.0) * g.stones.w;
        s.shade = vec3(1.0 + tone) *
                  mix(vec3(1.0), vec3(1.06, 1.0, 0.9),
                      CellRandom(c, seed + 7u));
        // the dome h = H sqrt(1 - rho^2), H the relief times the size
        float height = g.stones.z * (o == 0 ? 1.0 : 2.5);
        float dh = -height * rho / sqrt(max(1.0 - rho * rho, 0.04));
        vec2 dir = length(d) > 1e-6 ? normalize(d) : vec2(0.0);
        s.slope = dh / (r * cell) * dir * seen;
      }
    }
  }
  return s;
}

// a material's color c and roughness r at xy varied, its fines and loose
// stones over it: the color, the roughness, the share by which its normal
// map is flattened (under the fines) and the slope of the stones' domes
// (up, along the map's x and y) to tilt the normal by
struct GroundSurfaceLook {
  vec3 color;
  float roughness;
  float flatten;
  vec2 slope;
};

// the albedo of a ground of albedo c (per channel) under a film of water:
// light the ground reflects is reflected back to it by the water's surface,
// a share p = 0.475 of it for a Lambertian ground under water (n = 4/3),
// and absorbed again, the albedo 1 - A of A = (1 - R) a / (1 - p (1 - a))
// with a = 1 - c (Angstrom 1925, extended by Lekner and Dorf 1988, their
// eqs. 1 and 9), R = 0.02 the water's reflectance at normal incidence; a
// lower bound on the darkening, for the absorption of the ground unchanged
vec3 GroundWetAlbedo(vec3 c) {
  const float p = 0.475, reflectance = 0.02;
  vec3 a = vec3(1.0) - c;
  return vec3(1.0) - (1.0 - reflectance) * a / (vec3(1.0) - p * c);
}

GroundSurfaceLook GroundLookAt(GroundMaterial g, vec2 xy, float footprint,
                               vec3 c, float r, float mark) {
  GroundSurfaceLook l;
  GroundVaried v = GroundVariationAt(g, xy);
  // the tires' marks: the fines swept away, the stones pressed in, the
  // ground darker
  mark *= step(1e-6, g.marks.x); // none on a material without marks
  v.fines *= 1.0 - mark;
  c *= 1.0 - g.marks.x * mark;
  c *= v.tint;
  l.color = mix(c, GroundFinesColor(c), v.fines);
  l.roughness = mix(r, min(r + 0.08, 1.0), v.fines);
  l.flatten = 0.7 * v.fines;
  l.slope = vec2(0.0);
  GroundStone s = GroundStonesAt(g, xy, footprint);
  // fewer loose stones show on the fines and in the marks
  float cover = s.cover * (1.0 - 0.6 * v.fines) * (1.0 - g.marks.y * mark);
  l.color = mix(l.color, c * s.shade, cover);
  l.roughness = mix(l.roughness, max(r - 0.1, 0.3), cover);
  l.flatten = mix(l.flatten, 0.8, cover);
  l.slope = s.slope * (1.0 - 0.6 * v.fines) * (1.0 - g.marks.y * mark);
  l.flatten = mix(l.flatten, 0.5, g.marks.x * mark);
  if(g.marks.w > 0.0) {
    l.color = mix(l.color, GroundWetAlbedo(l.color), g.marks.w);
    l.roughness = mix(l.roughness, 0.35, g.marks.w);
  }
  return l;
}

// the share (0 to 1) the tires' marks laid by the time shown cover world
// point xy with (as shift::gui::TireMarks::At): the pieces over its square
// of the grid, laid in order, each darkening it by 0.7 of its strength
// across the middle of its width, fading to its edges
float GroundMarkAt(vec2 xy) {
  ivec4 info = ground_marks;
  if(info.x <= 0) {
    return 0.0;
  }
  ivec2 c = ivec2(floor((xy - ground_marks_grid.xy) * ground_marks_grid.z));
  if(c.x < 0 || c.y < 0 || c.x >= info.x || c.y >= info.y) {
    return 0.0;
  }
  uint starts = uint(info.z);
  uint lists = starts + uint(info.x * info.y) + 1u;
  uint cell = uint(c.y * info.x + c.x);
  uint first = ground_indices[starts + cell];
  uint end = min(ground_indices[starts + cell + 1u], first + 96u);
  float keep = 1.0;
  for(uint e = first; e < end; e++) {
    uint w = uint(info.w) + 8u * ground_indices[lists + e];
    if(uintBitsToFloat(ground_indices[w + 4u]) > ground_marks_grid.w) {
      break; // laid in order: the rest later
    }
    vec2 a = vec2(uintBitsToFloat(ground_indices[w]),
                  uintBitsToFloat(ground_indices[w + 1u]));
    vec2 b = vec2(uintBitsToFloat(ground_indices[w + 2u]),
                  uintBitsToFloat(ground_indices[w + 3u]));
    float half_width = uintBitsToFloat(ground_indices[w + 5u]);
    float strength = uintBitsToFloat(ground_indices[w + 6u]);
    vec2 ab = b - a, p = xy - a;
    float h = clamp(dot(p, ab) / max(dot(ab, ab), 1e-8), 0.0, 1.0);
    float d = length(p - h * ab);
    keep *= 1.0 - 0.7 * strength *
                    (1.0 - smoothstep(0.6 * half_width, half_width, d));
  }
  return 1.0 - keep;
}
