// the dust (shift::gui::DustVolume) as the shaders that draw surfaces see
// it: the light it lets through and scatters toward the camera, and the
// sunlight that reaches a point through it. The including shader defines
// DUST_BINDING, the first of three bindings: the uniforms, the dust along
// the view and the dust toward the sun. Keep in sync with Uniforms in
// dust_volume.cc.

// a flame of fuel burnt in an exhaust (shift::gui::Flame)
struct Flame {
  vec4 base;  // its end at the tailpipe, its largest radius (m)
  vec4 axis;  // the way the gas goes, its length (m)
  vec4 state; // brightness, age (s), seed
};
// a closed body (the shell of a car), which the dust does not enter: the
// solid between 13 pairs of planes in the body's coordinates
struct DustShell {
  vec4 rows[3];   // from the world to the body
  vec4 planes[7]; // the lower and the upper distance of each pair
};
const int kMostFlames = 8;
const int kMostShells = 4;

layout(std140, binding = DUST_BINDING) uniform Dust {
  vec4 camera;    // position, 1 if there is dust in view
  vec4 right;     // the camera's, tangent of half its width of view
  vec4 up;        // the same of its height
  vec4 forward;   // depth of the near end of the volume (m)
  vec4 depth;     // logarithm of the far end's over the near end's
  vec4 light_u;   // from the world to the volume toward the sun, each 0 to
  vec4 light_v;   // 1: dot(xyz, p) + w; w of it from the far side to the
  vec4 light_w;   // sun's
  vec4 sun;       // direction to the sun, depth of a cell toward it (m)
  vec4 sun_light; // its irradiance
  vec4 sky_light; // mean radiance of the sky
  vec4 ground_light; // radiance of level ground per its reflectance
  ivec4 counts;   // flames, shells
  Flame flames[kMostFlames];
  DustShell shells[kMostShells];
} dust;

#ifndef DUST_WRITER
layout(binding = DUST_BINDING + 1) uniform sampler3D dust_view;
layout(binding = DUST_BINDING + 2) uniform sampler3D dust_light;

// the light through the dust from a surface at p, color, with the light the
// dust scatters, as the camera sees it
vec4 DustAlone(vec3 p) {
  if(dust.camera.w < 0.5) {
    return vec4(0.0, 0.0, 0.0, 1.0);
  }
  vec3 to = p - dust.camera.xyz;
  float z = dot(to, dust.forward.xyz);
  if(z <= dust.forward.w) {
    return vec4(0.0, 0.0, 0.0, 1.0);
  }
  vec2 ndc = vec2(dot(to, dust.right.xyz) / dust.right.w,
                  dot(to, dust.up.xyz) / dust.up.w) / z;
  float slices = float(textureSize(dust_view, 0).z);
  // a cell holds the dust up to its far side
  float k = slices * log(z / dust.forward.w) / dust.depth.x;
  vec4 d = textureLod(dust_view, vec3(0.5 * ndc + 0.5, (k - 0.5) / slices),
                      0.0);
  return mix(vec4(0.0, 0.0, 0.0, 1.0), d, clamp(k, 0.0, 1.0));
}

float FlameNoise(vec3 x) {
  ivec3 c = ivec3(floor(x));
  vec3 f = x - vec3(c);
  f = f * f * (3.0 - 2.0 * f);
  float n[8];
  for(int k = 0; k < 8; k++) {
    uvec3 u = uvec3(c + ivec3(k & 1, (k >> 1) & 1, k >> 2));
    uint h = u.x * 0x8da6b343u ^ u.y * 0xd8163841u ^ u.z * 0xcb1ab31fu;
    h = (h ^ (h >> 15)) * 0x2c1b3c6du;
    h = (h ^ (h >> 12)) * 0x297a2d39u;
    n[k] = float((h ^ (h >> 15)) >> 8) / 16777216.0;
  }
  return mix(mix(mix(n[0], n[1], f.x), mix(n[2], n[3], f.x), f.y),
             mix(mix(n[4], n[5], f.x), mix(n[6], n[7], f.x), f.y), f.z);
}

// the flames between the camera and p put into d, the dust on the way there.
// Their soot glows and hides what is beyond, the dust there too, not the dust
// before them
vec4 FlamesBetween(vec3 p, vec4 dust_there) {
  vec3 eye = dust.camera.xyz;
  float farthest = distance(p, eye);
  vec3 d = (p - eye) / max(farthest, 1e-6);
  vec4 all = dust_there;
  for(int i = 0; i < min(dust.counts.x, kMostFlames); i++) {
    Flame f = dust.flames[i];
    float size = f.axis.w;
    // the stretch of the view within the sphere about the flame
    vec3 middle = f.base.xyz + 0.5 * size * f.axis.xyz - eye;
    float around = 0.5 * size + 1.3 * f.base.w;
    float along = dot(middle, d);
    float inside = around * around - dot(middle, middle) + along * along;
    if(inside <= 0.0) {
      continue;
    }
    float first = max(along - sqrt(inside), 0.0);
    float last = min(along + sqrt(inside), farthest);
    if(last <= first) {
      continue;
    }
    vec3 sum = vec3(0.0);
    float soot_depth = 0.0;
    const int kSteps = 28;
    float dt = (last - first) / float(kSteps);
    for(int k = 0; k < kSteps; k++) {
      vec3 x = eye + (first + (float(k) + 0.5) * dt) * d - f.base.xyz;
      float s = dot(x, f.axis.xyz) / size;
      if(s <= -0.05 || s >= 1.15) {
        continue;
      }
      float r = length(x - s * size * f.axis.xyz);
      // tongues that go with the gas, larger toward the tip
      vec3 q = (x - 9.0 * f.state.y * f.axis.xyz) / f.base.w +
               97.0 * f.state.z + 500.0;
      float tongues = 0.65 * FlameNoise(1.1 * q) + 0.35 * FlameNoise(2.7 * q);
      // narrow at the tailpipe, widest at two fifths, pointed at the tip
      float wide = (0.35 + 1.6 * clamp(s, 0.0, 1.0)) *
                   sqrt(max(1.0 - clamp(s, 0.0, 1.0), 0.0));
      float edge = r / (f.base.w * max(wide, 0.05)) +
                   (0.4 + 1.3 * max(s, 0.0)) * (tongues - 0.5) * 1.6;
      float heat = clamp(1.25 * (1.0 - edge), 0.0, 1.0);
      if(heat <= 0.0) {
        continue;
      }
      // soot from dark red at the edges to yellow white at the core, and
      // the blue of the burning gas at the root
      vec3 soot = mix(vec3(1.0, 0.13, 0.01),
                      mix(vec3(1.0, 0.30, 0.03), vec3(1.0, 0.62, 0.2),
                          smoothstep(0.5, 1.0, heat)),
                      smoothstep(0.1, 0.6, heat));
      float root = exp(-7.0 * max(s, 0.0));
      soot_depth += heat * heat * (1.0 - 0.7 * root);
      sum += heat * heat * mix(soot, vec3(0.25, 0.45, 1.0), 0.6 * root);
    }
    float through = exp(-2.2 * f.state.x * soot_depth * dt / f.base.w);
    vec3 glow = 7.0 * f.state.x * sum * dt / f.base.w;
    vec4 before = DustAlone(eye + 0.5 * (first + last) * d);
    all.rgb = before.rgb + before.a * glow +
              through * max(all.rgb - before.rgb, vec3(0.0));
    all.a *= through;
  }
  return all;
}

// the dust and the flames between the camera and p
vec4 DustBetween(vec3 p) {
  vec4 d = DustAlone(p);
  if(dust.counts.x > 0) {
    d = FlamesBetween(p, d);
  }
  return d;
}

// the share of the sunlight that reaches p through the dust
float DustSunlight(vec3 p) {
  if(dust.camera.w < 0.5) {
    return 1.0;
  }
  vec3 c = vec3(dot(dust.light_u.xyz, p) + dust.light_u.w,
                dot(dust.light_v.xyz, p) + dust.light_v.w,
                dot(dust.light_w.xyz, p) + dust.light_w.w);
  if(any(lessThan(c.xy, vec2(0.0))) || any(greaterThan(c.xy, vec2(1.0))) ||
     c.z > 1.0) {
    return 1.0;
  }
  // the light scattered nearly straight on still arrives: the optical depth
  // less that share, 1 - w g^2 (delta-Eddington: Joseph, Wiscombe and Weinman
  // 1976), for an albedo w of 0.95 and an asymmetry g of 0.68
  return exp(-0.56 * textureLod(dust_light, vec3(c.xy, max(c.z, 0.0)), 0.0).x);
}
#endif
