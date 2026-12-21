// Shared by the shaders of the particles' gravity
// (shift/core/dem/gpu_gravity.h): the constants, the Morton keys, the radix
// tree and the nodes' arithmetic, as SelfGravityAccelerations (gravity.cc)
// computes them.

layout(push_constant) uniform GravityConstants {
  uint particles;
  float cell;        // width of the cells of the anchors
  float constant;    // the gravitational constant
  float softening2;  // the square of the softening length
  float opening;     // the opening angle of the tree
  uint shift;        // of the radix sort's pass: the bits below its digit
  uint blocks;       // of the radix sort: workgroups of 128 keys
  float dt;          // of the kick
};

const uint kLeaf = 0x80000000u;
const uint kNone = 0xffffffffu;
const uint kMortonBits = 21u;
const uint kWalkGroup = 64u;     // kGravityGroup: particles walking together
const uint kBucket = 16u;        // kGravityBucket: a near node summed directly
const uint kGravityTooDeep = 32u; // of the DEM's flags[1]
const uint kOutOfRoom = 16u;      // dem_common.glsl

// the Morton key of cells c (each below 2^kMortonBits), x in the lowest
// bit: bit 3 k + a of the 63, a word of 32 at a time (low, high)
uvec2 Morton(uvec3 c) {
  uvec2 key = uvec2(0u);
  for(uint k = 0u; k < kMortonBits; k++) {
    for(uint a = 0u; a < 3u; a++) {
      const uint bit = (c[a] >> k) & 1u, at = 3u * k + a;
      if(at < 32u) {
        key.x |= bit << at;
      } else {
        key.y |= bit << (at - 32u);
      }
    }
  }
  return key;
}

// the bits to shift the cells from the least by, so that the widest range
// of the bounds (least x, y, z, greatest x, y, z) fits in kMortonBits
uint MortonShift(const int least[3], const int most[3]) {
  uint span = 0u;
  for(int k = 0; k < 3; k++) {
    span = max(span, uint(most[k] - least[k]));
  }
  uint s = 0u;
  while((span >> s) >= (1u << kMortonBits)) {
    s++;
  }
  return s;
}

// m (3 d d^T - d^2 I): xx, yy, zz, xy and yz, zx
void QuadrupoleOf(float m, vec3 d, out vec4 q0, out vec2 q1) {
  const float d2 = dot(d, d);
  q0 = vec4(m * (3.0 * d.x * d.x - d2), m * (3.0 * d.y * d.y - d2),
            m * (3.0 * d.z * d.z - d2), m * (3.0 * d.x * d.y));
  q1 = vec2(m * (3.0 * d.y * d.z), m * (3.0 * d.z * d.x));
}

// the acceleration over the gravitational constant of a far node of center
// of mass c and mass m, quadrupole q0, q1, at x
vec3 FarNode(vec3 x, vec3 c, float m, vec4 q0, vec4 q1, float r2) {
  const vec3 d = c - x;
  const float inverse = 1.0 / sqrt(r2 + softening2);
  vec3 sum = (m * inverse * inverse * inverse) * d;
  const float inverse2 = 1.0 / r2;
  const float inverse5 = inverse2 * inverse2 / sqrt(r2);
  const vec3 r = -d;
  const vec3 qr = vec3(q0.x * r.x + q0.w * r.y + q1.y * r.z,
                       q0.w * r.x + q0.y * r.y + q1.x * r.z,
                       q1.y * r.x + q1.x * r.y + q0.z * r.z);
  const float rqr = dot(r, qr);
  return sum + (inverse5 * qr + (-2.5 * rqr * inverse5 * inverse2) * r);
}

// the acceleration over the gravitational constant of particle j of mass m,
// anchored at b with offset y, on a particle anchored at a with offset x
vec3 Pair(ivec3 a, vec3 x, ivec3 b, vec3 y, float m) {
  const vec3 d = vec3(b - a) * cell + (y - x);
  const float r2 = dot(d, d) + softening2;
  if(!(r2 > 0.0)) {
    return vec3(0.0);
  }
  const float inverse = 1.0 / sqrt(r2);
  return (m * inverse * inverse * inverse) * d;
}

// the acceleration over the gravitational constant of a particle of mass m at
// y (a leaf) on one at x
vec3 LeafPair(vec3 x, vec3 y, float m) {
  const vec3 d = y - x;
  const float r2 = dot(d, d) + softening2;
  if(!(r2 > 0.0)) {
    return vec3(0.0);
  }
  const float inverse = 1.0 / sqrt(r2);
  return (m * inverse * inverse * inverse) * d;
}
