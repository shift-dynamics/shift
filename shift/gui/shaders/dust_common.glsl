// the parcels of the dust and their density at a point, for the shaders
// that fill the volumes (dust_light.comp, dust_view.comp)

#define DUST_WRITER
#define DUST_BINDING 0
#include "dust.glsl"

struct Parcel {
  vec3 position;
  float sigma;
  vec3 origin;
  float extinction;
  vec3 color;  // single-scattering albedo
  float unused;
  vec3 ground; // reflectance of the ground it rose from
  float unused_2;
};
layout(std430, binding = 1) readonly buffer Parcels {
  Parcel parcels[];
};
// first and count in parcel_indices of the parcels that reach each cluster
// of cells: those of the view first, then those toward the sun
layout(std430, binding = 2) readonly buffer Clusters {
  uvec2 clusters[];
};
layout(std430, binding = 3) readonly buffer ParcelIndices {
  uint parcel_indices[];
};

// cells and clusters of both volumes; keep in sync with dust_volume.cc
const int kClusterCells = 8;
const ivec3 kViewCells = ivec3(240, 136, 128);
const ivec3 kViewClusters = kViewCells / kClusterCells;
const ivec3 kLightCells = ivec3(128, 128, 64);
const ivec3 kLightClusters = kLightCells / kClusterCells;

uint Hash3(ivec3 c, uint seed) {
  uvec3 u = uvec3(c);
  uint h = u.x * 0x8da6b343u ^ u.y * 0xd8163841u ^ u.z * 0xcb1ab31fu ^
           seed * 0x9e3779b9u;
  h = (h ^ (h >> 15)) * 0x2c1b3c6du;
  h = (h ^ (h >> 12)) * 0x297a2d39u;
  return h ^ (h >> 15);
}

float Noise3(vec3 x, uint seed) {
  ivec3 c = ivec3(floor(x));
  vec3 f = x - vec3(c);
  f = f * f * (3.0 - 2.0 * f);
  float n[8];
  for(int k = 0; k < 8; k++) {
    n[k] = float(Hash3(c + ivec3(k & 1, (k >> 1) & 1, k >> 2), seed) >> 8) /
           16777216.0;
  }
  return mix(mix(mix(n[0], n[1], f.x), mix(n[2], n[3], f.x), f.y),
             mix(mix(n[4], n[5], f.x), mix(n[6], n[7], f.x), f.y), f.z);
}

// how far p is out of shell i (m), less than 0 within it; keep the axes in
// sync with DustShell in dust.cc
float OutOfShell(int i, vec3 p) {
  const vec3 kAxes[13] = vec3[13](
    vec3(1.0, 0.0, 0.0), vec3(0.0, 1.0, 0.0), vec3(0.0, 0.0, 1.0),
    vec3(0.70710678, 0.70710678, 0.0), vec3(0.70710678, -0.70710678, 0.0),
    vec3(0.70710678, 0.0, 0.70710678), vec3(0.70710678, 0.0, -0.70710678),
    vec3(0.0, 0.70710678, 0.70710678), vec3(0.0, 0.70710678, -0.70710678),
    vec3(0.57735027, 0.57735027, 0.57735027),
    vec3(0.57735027, 0.57735027, -0.57735027),
    vec3(0.57735027, -0.57735027, 0.57735027),
    vec3(0.57735027, -0.57735027, -0.57735027));
  vec4 q = vec4(p, 1.0);
  vec3 x = vec3(dot(dust.shells[i].rows[0], q), dot(dust.shells[i].rows[1], q),
                dot(dust.shells[i].rows[2], q));
  float outside = -1e30;
  for(int k = 0; k < 13; k++) {
    float c = dot(kAxes[k], x);
    vec4 planes = dust.shells[i].planes[k / 2];
    vec2 pair = (k & 1) == 0 ? planes.xy : planes.zw;
    outside = max(outside, max(pair.x - c, c - pair.y));
  }
  return outside;
}

// extinction (1/m, w) at p and the color of the dust there, from the
// parcels of a cluster, and the reflectance of the ground it rose from.
// Cells of the size cell (m) show no finer detail
vec4 Density(vec3 p, uvec2 cluster, float cell, out vec3 ground) {
  ground = vec3(0.0);
  float open = 1.0; // the share of the cell out of the shells
  for(int i = 0; i < min(dust.counts.y, kMostShells); i++) {
    open *= clamp(0.5 + OutOfShell(i, p) / max(cell, 0.02), 0.0, 1.0);
  }
  if(open <= 0.0) {
    return vec4(0.0);
  }
  float total = 0.0;
  vec3 color = vec3(0.0);
  vec3 material = vec3(0.0); // where the dust came from
  float size = 0.0;
  float shape = 0.0; // how far in the parcels p is: 1 at their middles
  for(uint k = 0u; k < cluster.y; k++) {
    Parcel q = parcels[parcel_indices[cluster.x + k]];
    vec3 d = p - q.position;
    float r = dot(d, d) / (q.sigma * q.sigma);
    if(r < 6.25) {
      // a Gaussian, to nothing at 2.5 sigma
      float e = q.extinction * max(exp(-0.5 * r) - 0.0439, 0.0) * 1.046;
      total += e;
      color += e * q.color;
      ground += e * q.ground;
      material += e * (p - q.position + q.origin);
      size += e * q.sigma;
      shape += exp(-0.5 * r);
    }
  }
  if(total < 1e-5) {
    return vec4(0.0);
  }
  color /= total;
  ground /= total;
  material /= total;
  size /= total;
  // the concentration within a turbulent cloud is uneven, about log-normal,
  // with detail up to the size of the parcels and, weaker, at each finer
  // scale; it goes with the dust
  float detail = 0.0;
  float length = 3.2;
  for(uint octave = 0u; octave < 5u; octave++) {
    float weight = clamp(3.0 * size / length - 0.4, 0.0, 1.0) *
                   clamp(length / cell - 1.0, 0.0, 1.0) *
                   pow(length / max(3.0 * size, length), 0.33);
    if(weight > 0.0) {
      detail += weight * (Noise3(material / length + 7.3 * float(octave),
                                 octave) - 0.5);
    }
    length *= 0.5;
  }
  // the edge of a turbulent cloud is sharp, between dusty and clear air:
  // where the parcels thin out, the detail decides which (as the edges of
  // clouds are eroded by noise, Schneider, 2015)
  float edge = 0.35 * clamp(0.5 + detail, 0.0, 1.0);
  float kept = smoothstep(edge, edge + 0.12, min(shape, 1.0));
  return vec4(color,
              open * total * kept * min(exp(2.6 * detail - 0.15), 4.0));
}

vec4 Density(vec3 p, uvec2 cluster, float cell) {
  vec3 ground;
  return Density(p, cluster, cell, ground);
}
