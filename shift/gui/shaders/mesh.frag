#version 450
#extension GL_GOOGLE_include_directive : require

#ifdef FLUID
// compiled as fluid.frag, over the whole view (fullscreen.vert): the soil
// surface of SPH soils at the smoothed depth of their particles
// (fluid_blur.frag), with the material of the particles; the surface's
// point and normal take the place of the inputs of mesh.vert
layout(location = 0) in vec2 screen_uv;
layout(binding = 10) uniform sampler2D fluid_depth;
#define FLUID_BINDING 11
#include "fluid_common.glsl"
#ifdef LIQUID
// compiled as liquid.frag: the surface is that of a clear liquid, which
// shows the opaque scene behind it (liquid_copy.frag) refracted and
// absorbed by its thickness (liquid_thickness.frag), and reflects the sky
// and the lights
layout(binding = 12) uniform sampler2D liquid_color;
layout(binding = 13) uniform sampler2D liquid_distance;
layout(binding = 14) uniform sampler2D liquid_thickness;
#define WAVES_BINDING 29
#define WAVE_GRID fluid.wave_grid
#define WAVE_DIMS fluid.wave_dims
#include "still_waves.glsl"
#endif
vec3 world_position;
vec3 world_normal;
vec3 body_position;
vec3 body_normal;
vec2 uv;
mat3 body_rotation;
#else
layout(location = 0) in vec3 world_position;
layout(location = 1) in vec3 world_normal;
layout(location = 2) in vec3 body_position;
layout(location = 3) in vec3 body_normal;
layout(location = 4) in vec2 uv;
layout(location = 5) flat in mat3 body_rotation; // body to world
#endif
#if !defined(CAD) && !defined(FLUID)
// the color (sRGB) and opacity drawn in place of the material's, w = 0 for
// none (mesh.vert)
layout(location = 10) flat in vec4 tint;
#else
const vec4 tint = vec4(0.0);
#endif

layout(location = 0) out vec4 out_color;

#ifdef CAD
// compiled as cad.frag for the faces of CAD geometry (cad.tese): uv are the
// parameters of the face's surface; fragments outside its trims are dropped
#define CAD_TRIM
#define CAD_TRIM_ONLY
#include "cad_common.glsl"
layout(location = 8) flat in ivec2 cad_face; // face, flags (1: test trims)
// a flexible body's stress drawn, mapped to [0, 1] (cad.tese)
layout(location = 9) in float cad_stress;
layout(std140, binding = 6) uniform Cad {
  vec4 tessellation;
  vec4 edges; // x = half width of edge lines (pixels), y = their darkening,
              // z = widening of the trims (pixels)
} cad;
#endif

layout(std140, binding = 0) uniform Frame {
  mat4 view_projection;
  mat4 inverse_view_projection;
  vec4 camera_position;
  vec4 sun_direction;
  vec4 sun_color;
  vec4 sky_zenith;
  vec4 sky_horizon;
  vec4 floor_params;
  mat4 floor_frame;
  vec4 fog_params;
  vec4 fog_color;
  vec4 water_params;     // height (up), wave height, wavelength, 1 if water
  vec4 water_wave;       // direction of travel (x, y), time
  vec4 water_color;
  vec4 water_extinction;
  // the colors of the stress drawn on flexible bodies, sRGB, at 16 even
  // steps from 0 to 1 (Viewport::set_color_map)
  vec4 color_map[16];
  // the section (Viewport::set_section): xyz = the unit normal of its
  // plane, towards the half cut away, w = the plane's distance from the
  // origin along it; xyz = 0 for none
  vec4 section;
} frame;

#ifdef TERRAIN
// of a terrain drawn by tessellation: its surface, to find what of the
// lights a crest hides
#include "terrain_common.glsl"

// the share of the light from l (unit, toward the light) that reaches p
// (world) past the terrain, the light distance away: 0 where the line to
// it passes under the surface (beyond a crest), marching out from 0.5 m in
// steps growing by a tenth, kTerrainShadowReach m at most. Within
// kTerrainShadowSlack of the surface counts as above it, for the facets
// drawn about the exact surface.
const float kTerrainShadowReach = 400.0;
const float kTerrainShadowSlack = 0.05;
float TerrainLightPassed(vec3 p, vec3 l, float distance) {
  mat3 to_terrain = transpose(mat3(terrain.pose));
  vec3 origin = to_terrain * (p - terrain.pose[3].xyz);
  vec3 d = to_terrain * l;
  float reach = min(distance, kTerrainShadowReach);
  float t = 0.5;
  for(int k = 0; k < 64 && t < reach; k++) {
    vec3 q = origin + d * t;
    vec2 slope;
    float z = LocalZ(q.xy, slope);
    if(z < kMissingZ && q.z > z + kTerrainShadowSlack) {
      return 0.0; // below the surface, z down
    }
    t = t * 1.1 + 0.1;
  }
  return 1.0;
}
#endif

#include "tonemap.glsl"

layout(std140, binding = 1) uniform Material {
  vec4 albedo;        // w = normal map scale
  vec4 material;      // x = metallic, y = roughness, z = triplanar (2:
                      // hex-tiled too),
                      // w = 1 / texture scale
  ivec4 layers;       // base color, metallic roughness, normal; -1: none;
                      // w = holes used
  vec4 variation;     // x = 1: vary the tiles of triplanar textures, y =
                      // material map (ground.glsl) + 1, 0 for none, z = alpha
                      // cutoff, w = opacity: below 1, blended over what is
                      // behind (viewport.cc: transparent_pipeline_)
  ivec4 surface_layers; // base color and normal of surfaces 0 and 1
  vec4 surface[2];    // x = 1 / texture scale, y = normal scale, z = noise
                      // level, w = 1 / patch size
  vec4 emission;      // rgb: factor of the base color emitted (a lamp's
                      // lens, lit); w = retroreflective share of a mesh's
                      // sheeting (signs, markers)
  vec4 holes[4];      // of a terrain, in its uv: x0, y0, x1, y1
  vec4 flex;          // x = 1: a flexible body's stress drawn, its color
                      // map at uv.x (a CAD's: at cad_stress)
} mesh;

// image based lighting of the sky, equirectangular; see environment.h
layout(binding = 2) uniform sampler2D environment_specular;   // per roughness
layout(binding = 3) uniform sampler2D environment_irradiance;
layout(binding = 4) uniform sampler2D environment_brdf;       // n.v, roughness
#define ENVIRONMENT_TABLES
#include "environment.glsl"
// the radiance of the sky, equirectangular, for the water's reflections
layout(binding = 18) uniform sampler2D sky_radiance;
#define WATER_SKY sky_radiance

// texture layers of all materials, and those larger than the others, from
// layer kLargeLayer on (scene.h: Scene::large_texture_layers)
layout(binding = 5) uniform sampler2DArray textures;
layout(binding = 21) uniform sampler2DArray large_textures;
const int kLargeLayer = 65536;

#define LIGHTS_BINDING 8
#define IES_BINDING 9
#define LAMP_SHADOWS_BINDING 40
#include "lights.glsl"
#include "surfaces.glsl"
#define GROUND_BINDING 17
#include "ground.glsl"
#define WATER_PARAMS frame.water_params
#define WATER_WAVE frame.water_wave
#define WATER_COLOR frame.water_color
#define WATER_EXTINCTION frame.water_extinction
#define SUN_DIRECTION frame.sun_direction
#define SUN_COLOR frame.sun_color
#define SKY_ZENITH frame.sky_zenith
vec3 WaterSky(vec3 d) {
  return textureLod(WATER_SKY, EquirectUv(d), 0.0).rgb;
}
#include "water.glsl"

const float PI = 3.14159265358979;

float DistributionGgx(float n_dot_h, float roughness) {
  float a2 = roughness * roughness * roughness * roughness;
  float d = n_dot_h * n_dot_h * (a2 - 1.0) + 1.0;
  return a2 / (PI * d * d);
}

float GeometrySmith(float n_dot_v, float n_dot_l, float roughness) {
  float k = (roughness + 1.0) * (roughness + 1.0) / 8.0;
  return n_dot_v / (n_dot_v * (1.0 - k) + k) *
         n_dot_l / (n_dot_l * (1.0 - k) + k);
}

// ---------------------------------------------------------------------------
// materials, keep in sync with raytrace.comp

vec3 SrgbToLinear(vec3 c) {
  return mix(c / 12.92, pow((c + 0.055) / 1.055, vec3(2.4)),
             step(vec3(0.04045), c));
}

vec4 SampleLayer(int layer, vec2 p) {
  if(layer >= kLargeLayer) {
    return texture(large_textures, vec3(p, float(layer - kLargeLayer)));
  }
  return texture(textures, vec3(p, float(layer)));
}

vec4 SampleLayerGrad(int layer, vec2 p, vec2 dx, vec2 dy) {
  if(layer >= kLargeLayer) {
    return textureGrad(large_textures, vec3(p, float(layer - kLargeLayer)),
                       dx, dy);
  }
  return textureGrad(textures, vec3(p, float(layer)), dx, dy);
}

// the level of detail of a layer at p
float LayerLod(int layer, vec2 p) {
  return layer >= kLargeLayer ? textureQueryLod(large_textures, p).y
                              : textureQueryLod(textures, p).y;
}

// one plane of a triplanar projection, q in texture tiles with its screen
// space derivatives (taken where control flow is uniform), its tiles shifted
// at random if vary
vec4 SamplePlane(int layer, vec2 q, vec2 dx, vec2 dy, bool vary) {
  if(!vary) {
    return SampleLayerGrad(layer, q, dx, dy);
  }
  TileShift t = TileVariation(q, true);
  return BlendTiles(SampleLayerGrad(layer, q + t.a, dx, dy),
                    SampleLayerGrad(layer, q + t.b, dx, dy), t.f);
}

// the weights of the three planes, without those too small to see
vec3 PlaneWeights(vec3 w) {
  w *= step(vec3(0.02), w);
  return w / max(w.x + w.y + w.z, 1e-6);
}

// triplanar projection along the body axes, p in texture tiles, dpx and dpy
// its screen space derivatives
vec4 SampleTriplanar(int layer, vec3 p, vec3 w, vec3 dpx, vec3 dpy,
                     bool vary) {
  w = PlaneWeights(w);
  vec4 s = vec4(0.0);
  if(w.x > 0.0) {
    s += SamplePlane(layer, p.zy, dpx.zy, dpy.zy, vary) * w.x;
  }
  if(w.y > 0.0) {
    s += SamplePlane(layer, p.xz, dpx.xz, dpy.xz, vary) * w.y;
  }
  if(w.z > 0.0) {
    s += SamplePlane(layer, p.xy, dpx.xy, dpy.xy, vary) * w.z;
  }
  return s;
}

vec4 HexLookup(int layer, vec2 st, vec2 dx, vec2 dy) {
  return SampleLayerGrad(layer, st, dx, dy);
}
#include "hex_tiling.glsl"

// triplanar normal mapping with the whiteout blend (B. Golus, "Normal
// Mapping for a Triplanar Shader"); n is the body space surface normal
vec3 TriplanarNormal(int layer, vec3 p, vec3 n, vec3 w, float scale,
                     vec3 dpx, vec3 dpy, bool vary) {
  w = PlaneWeights(w);
  vec3 sum = vec3(0.0);
  if(w.x > 0.0) {
    vec3 tx = SamplePlane(layer, p.zy, dpx.zy, dpy.zy, vary).xyz * 2.0 - 1.0;
    tx.xy *= scale;
    sum += vec3(tx.xy + n.zy, abs(tx.z) * n.x).zyx * w.x;
  }
  if(w.y > 0.0) {
    vec3 ty = SamplePlane(layer, p.xz, dpx.xz, dpy.xz, vary).xyz * 2.0 - 1.0;
    ty.xy *= scale;
    sum += vec3(ty.xy + n.xz, abs(ty.z) * n.y).xzy * w.y;
  }
  if(w.z > 0.0) {
    vec3 tz = SamplePlane(layer, p.xy, dpx.xy, dpy.xy, vary).xyz * 2.0 - 1.0;
    tz.xy *= scale;
    sum += vec3(tz.xy + n.xy, abs(tz.z) * n.z) * w.z;
  }
  return normalize(sum);
}

// tangent frame from screen space derivatives (C. Schueler, "Followup:
// Normal Mapping Without Precomputed Tangents")
mat3 CotangentFrame(vec3 n, vec3 p, vec2 t) {
  vec3 dp1 = dFdx(p);
  vec3 dp2 = dFdy(p);
  vec2 dt1 = dFdx(t);
  vec2 dt2 = dFdy(t);
  vec3 dp2_perp = cross(dp2, n);
  vec3 dp1_perp = cross(n, dp1);
  vec3 tangent = dp2_perp * dt1.x + dp1_perp * dt2.x;
  vec3 bitangent = dp2_perp * dt1.y + dp1_perp * dt2.y;
  float scale = inversesqrt(max(max(dot(tangent, tangent),
                                    dot(bitangent, bitangent)), 1e-20));
  return mat3(tangent * scale, bitangent * scale, n);
}

// light from direction l, with the colors of its diffuse and specular
// reflection (GGX, Smith-Schlick, Fresnel-Schlick)
vec3 DirectLight(vec3 n, vec3 v, vec3 l, vec3 albedo, float metallic,
                 float roughness, vec3 diffuse_light, vec3 specular_light) {
  float n_dot_l = dot(n, l);
  if(n_dot_l <= 0.0) {
    return vec3(0.0);
  }
  vec3 h = normalize(v + l);
  float n_dot_v = max(dot(n, v), 1e-4);
  vec3 f0 = mix(vec3(0.04), albedo, metallic);
  vec3 f = f0 + (1.0 - f0) * pow(clamp(1.0 - dot(h, v), 0.0, 1.0), 5.0);
  vec3 specular = DistributionGgx(max(dot(n, h), 0.0), roughness) *
                  GeometrySmith(n_dot_v, n_dot_l, roughness) * f /
                  (4.0 * n_dot_v * n_dot_l + 1e-4);
  vec3 diffuse = (1.0 - f) * (1.0 - metallic) * albedo / PI;
  return (diffuse * diffuse_light + specular * specular_light) * n_dot_l;
}

// the depth below the surface (m) of the relief of the ground materials k,
// of weights weight, at the body position b: each sunk by its height scale
// where its height map is dark
float GroundDepth(int count, ivec4 k, vec4 weight, vec3 b, vec3 w, vec3 dbx,
                  vec3 dby, bool vary) {
  float depth = 0.0;
  for(int e = 0; e < count; e++) {
    GroundMaterial g = ground_materials[k[e]];
    if(g.layers.w >= 0 && g.scale.z > 0.0) {
      float scale = g.scale.x;
      float h = SampleTriplanar(g.layers.w, b * scale, w, dbx * scale,
                                dby * scale, vary).r;
      depth += weight[e] * g.scale.z * (1.0 - h);
    }
  }
  return depth;
}

// parallax occlusion mapping (Tatarchuk, Practical Parallax Occlusion
// Mapping, 2006): the point of the relief of the ground materials that the
// view ray, toward view (a unit vector in the body frame) through the
// surface at b of normal nb (toward the camera), meets first, found by
// stepping down the ray and refining between the last steps above and below
// the relief. It fades out where a pixel spans more than the relief, which
// would only shimmer.
vec3 GroundParallax(int count, ivec4 k, vec4 weight, vec3 b, vec3 view,
                    vec3 nb, vec3 w, vec3 dbx, vec3 dby, bool vary) {
  float deepest = 0.0;
  for(int e = 0; e < count; e++) {
    GroundMaterial g = ground_materials[k[e]];
    if(g.layers.w >= 0) {
      deepest += weight[e] * g.scale.z;
    }
  }
  float pixel = max(length(dbx), length(dby));
  float fade = 1.0 - smoothstep(0.5 * deepest, 2.0 * deepest, pixel);
  if(deepest <= 0.0 || fade <= 0.0) {
    return b;
  }
  float c = max(-dot(view, nb), 0.15); // the cosine of the view to the normal
  int steps = int(mix(32.0, 8.0, c));
  float ds = deepest / c / float(steps);
  float s = 0.0;
  float gap = GroundDepth(count, k, weight, b, w, dbx, dby, vary);
  for(int i = 0; i < steps; i++) {
    float next = GroundDepth(count, k, weight, b + view * (s + ds), w, dbx,
                             dby, vary) -
                 (s + ds) * c;
    if(next <= 0.0) {
      // between the last step above the relief and this one below it
      s += ds * gap / max(gap - next, 1e-6);
      return b + fade * view * s;
    }
    gap = next;
    s += ds;
  }
  return b + fade * view * s;
}

#ifdef FLUID
// the surface's point at pixel p, with depth d; false where there is none
bool FluidPoint(ivec2 p, vec2 size, out vec3 point) {
  float d = texelFetch(fluid_depth, p, 0).r;
  point = FluidPosition(vec2(p) + 0.5, size, d);
  return d > 0.0;
}

// the difference to the nearer of the neighbours p - step and p + step
// from the point x at p; false if neither is on the surface
bool FluidDifference(ivec2 p, ivec2 step, vec2 size, vec3 x, out vec3 dx) {
  vec3 a, b;
  ivec2 last = ivec2(size) - 1;
  bool has_a = FluidPoint(clamp(p - step, ivec2(0), last), size, a);
  bool has_b = FluidPoint(clamp(p + step, ivec2(0), last), size, b);
  if(has_a && (!has_b || distance(x, a) < distance(x, b))) {
    dx = x - a;
  } else {
    dx = b - x;
  }
  return has_a || has_b;
}
#endif

#define DUST_BINDING 24
#include "dust.glsl"
#if !defined(CAD) && !defined(FLUID)
#define WET_GRIDS_BINDING 27
#define WET_CELLS_BINDING 28
#include "wet.glsl"
#endif

#ifdef LIQUID
// the reflectance of the surface of a medium of refractive index eta (to
// the medium the light comes from) to unpolarized light at an angle of
// incidence of cosine cos_i, from the Fresnel equations for the s and p
// polarizations (M. Born and E. Wolf, Principles of Optics, 7th ed.,
// section 1.5.2); cos_t returns the cosine of the angle of refraction
// (Snell's law: sin_t = sin_i / eta)
float LiquidFresnel(float cos_i, float eta, out float cos_t) {
  float sin2_t = (1.0 - cos_i * cos_i) / (eta * eta);
  if(sin2_t >= 1.0) {
    cos_t = 0.0;
    return 1.0; // total internal reflection
  }
  cos_t = sqrt(1.0 - sin2_t);
  float rs = (cos_i - eta * cos_t) / (cos_i + eta * cos_t);
  float rp = (eta * cos_i - cos_t) / (eta * cos_i + cos_t);
  return 0.5 * (rs * rs + rp * rp);
}

// the light of a source of radiance light from direction l reflected toward
// v by the liquid's surface of normal n and roughness: the microfacet model
// of DirectLight (GGX, Smith-Schlick) with the exact Fresnel reflectance of
// each channel at the angle between the half vector and v
vec3 LiquidSpecular(vec3 n, vec3 v, vec3 l, float roughness, vec3 light) {
  float n_dot_l = dot(n, l);
  if(n_dot_l <= 0.0) {
    return vec3(0.0);
  }
  vec3 h = normalize(v + l);
  float n_dot_v = max(dot(n, v), 1e-4);
  float h_dot_v = clamp(dot(h, v), 0.0, 1.0);
  vec3 f;
  float cos_t;
  for(int k = 0; k < 3; k++) {
    f[k] = LiquidFresnel(h_dot_v, fluid.indices[k], cos_t);
  }
  return DistributionGgx(max(dot(n, h), 0.0), roughness) *
         GeometrySmith(n_dot_v, n_dot_l, roughness) * f /
         (4.0 * n_dot_v * n_dot_l + 1e-4) * light * n_dot_l;
}

// the linear radiance of the opaque scene as drawn (liquid_copy.frag) at
// the point q of the target (pixels): the drawing's gamma and tone map
// undone (tonemap.glsl)
vec3 LiquidBackground(vec2 q, vec2 size) {
  vec3 c = textureLod(liquid_color, q / size, 0.0).rgb;
  return InverseToneMap(pow(c, vec3(2.2)), frame.sky_horizon.w) /
         exp2(frame.sky_zenith.w);
}
#endif

#ifdef LIQUID
// how far q (x, y) is inside the sides of the liquid's box (negative
// outside it)
float InsideBox(vec2 q) {
  return min(min(q.x - fluid.still_box.x, fluid.still_box.y - q.x),
             min(q.y - fluid.still_box.z, fluid.still_box.w - q.y));
}

// whether q is in the box deeper than its absorbing zone, where the
// liquid's own surface is drawn; across the absorbing zone the still
// water's, whose waves there run on from the liquid's (still_waves.glsl),
// as the ray tracer fades the liquid's field to the still water's
// (liquid_field.glsl)
bool InBoxInterior(vec2 q) {
  return fluid.still.y > 0.0 && InsideBox(q) >= fluid.still.z;
}

// the still water around the liquid seen at pixel p: where the line of sight
// crosses its surface (the level less the elevation of its waves,
// still_waves.glsl) within its extent and outside the box's interior, in
// front of the opaque scene (the scene under the level there is the bed
// under the water); the point, and the distance from it to the scene
bool StillPoint(ivec2 p, vec2 size, out vec3 point, out float inside) {
  point = vec3(0.0);
  inside = 0.0;
  if(fluid.still.y <= 0.0) {
    return false;
  }
  vec3 camera = fluid.camera_position.xyz;
  vec3 ray = normalize(FluidPosition(vec2(p) + 0.5, size, 1.0) - camera);
  float t;
  if(!WaveCrossing(camera, ray, fluid.still.x, 0.0, 1e6, true, t)) {
    return false;
  }
  point = camera + ray * t;
  vec2 q = point.xy;
  if(q.x < fluid.still_extent.x || q.x > fluid.still_extent.y ||
     q.y < fluid.still_extent.z || q.y > fluid.still_extent.w ||
     InBoxInterior(q)) {
    return false;
  }
  float behind = texelFetch(liquid_distance, p, 0).r;
  inside = behind - t;
  return inside > 0.0;
}
#endif

void main() {
#ifdef FLUID
#ifdef LIQUID
  bool still = false;
  float still_inside = 0.0;
#endif
  {
    vec2 size = vec2(textureSize(fluid_depth, 0));
    ivec2 p = ivec2(gl_FragCoord.xy);
    vec3 x;
    bool surface = FluidPoint(p, size, x);
#ifdef LIQUID
    // the liquid's own surface in the box's interior, and elsewhere only
    // where the line of sight meets no still water (the liquid's side at
    // the box's walls, seen past the still water's surface)
    bool own = surface;
    if(surface && fluid.still.y > 0.0 && !InBoxInterior(x.xy)) {
      surface = false;
    }
    // the still water, if it is nearer than the liquid's surface
    vec3 level;
    if(StillPoint(p, size, level, still_inside) &&
       (!surface || distance(fluid.camera_position.xyz, level) <
                      distance(fluid.camera_position.xyz, x))) {
      still = true;
      x = level;
      surface = true;
    }
    surface = surface || own;
#endif
    if(!surface) {
      discard;
    }
    vec3 dx, dy;
    vec3 n = -fluid.camera_forward.xyz;
#ifdef LIQUID
    if(still) {
      n = WaveNormal(x.xy);
    } else
#endif
    if(FluidDifference(p, ivec2(1, 0), size, x, dx) &&
       FluidDifference(p, ivec2(0, 1), size, x, dy)) {
      vec3 c = cross(dx, dy);
      if(dot(c, c) > 0.0) {
        n = normalize(c);
      }
    }
#ifdef LIQUID
    // over the generation zone of the waves, as wide as the absorbing zone
    // inside it, the liquid's normal turns to the waves', which there
    // follow the liquid's surface: the same at the absorbing zone's edge
    if(!still && fluid.still.y > 0.0 && fluid.still.z > 0.0 &&
       HasWaves()) {
      float s = clamp((InsideBox(x.xy) - fluid.still.z) / fluid.still.z,
                      0.0, 1.0);
      vec3 w = WaveNormal(x.xy);
      w = dot(w, n) < 0.0 ? -w : w;
      n = normalize(mix(w, n, s * s * (3.0 - 2.0 * s)));
    }
#endif
    world_position = x;
    world_normal = n;
    body_position = x;
    body_normal = n;
    uv = vec2(0.0);
    body_rotation = mat3(1.0);
    gl_FragDepth = FluidFragDepth(x);
    // the depth pass left out what the section cuts away, and where the
    // section cuts the particles the surface is on its plane (the cut
    // face), but for what the blur moves it, within a fraction of a radius
    float beyond = dot(frame.section.xyz, x) - frame.section.w;
    if(beyond > 0.25 * fluid.particles.x) {
      discard;
    }
    if(FluidSectioned() && beyond > -0.25 * fluid.particles.x) {
      world_normal = frame.section.xyz; // turned to the camera below
    }
  }
#else
  // the half cut away by the section
  if(dot(frame.section.xyz, world_position) > frame.section.w) {
    discard;
  }
#endif
#ifdef LIQUID
  {
    vec3 camera = frame.camera_position.xyz;
    vec3 v = normalize(camera - world_position);
    vec3 ray = -v;
    vec3 n = normalize(world_normal);
    n = dot(n, v) < 0.0 ? -n : n;
    float cos_i = clamp(dot(n, v), 1e-4, 1.0);
    vec2 size = vec2(textureSize(fluid_depth, 0));
    ivec2 p = ivec2(gl_FragCoord.xy);
    // the length of the line of sight in the liquid, and the distance to
    // the opaque scene behind it
    float inside = still ? still_inside
                         : textureLod(liquid_thickness,
                                      (vec2(p) + 0.5) / size, 0.0).r;
    float behind = texelFetch(liquid_distance, p, 0).r;
    float front = distance(camera, world_position);
    vec3 background = camera + ray * min(behind, 1e6);
    // the scene behind under the still water's level within its extent
    // (the bed under a liquid with still water around it) lies in the
    // liquid: the line of sight runs in it to the scene, as through the
    // still water, however thin the particles' splats make it
    if(!still && fluid.still.y > 0.0 && background.z > fluid.still.x &&
       background.x >= fluid.still_extent.x &&
       background.x <= fluid.still_extent.y &&
       background.y >= fluid.still_extent.z &&
       background.y <= fluid.still_extent.w) {
      inside = max(behind - front, 0.0);
    }
    // the light leaves the liquid through its far surface before it
    // reaches the scene (a particle's radius between them), or comes from
    // the scene in the liquid
    bool leaves = behind > front + inside + fluid.particles.x;
    vec3 transmitted;
    vec3 reflectance;
    for(int k = 0; k < 3; k++) {
      // each channel refracted with its own index (dispersion): the
      // liquid taken as a slab, its far surface parallel to the near one
      // at the depth inside * cos_i along the normal; the refracted ray
      // crosses it at path = inside cos_i / cos_t (Snell's law), displaced
      // from where the line of sight does by shift, and from there runs
      // parallel to the line of sight (out of a slab a ray leaves in the
      // direction it came in), so that the scene behind is seen displaced
      // by shift; the scene in the liquid is seen where the refracted ray
      // meets it, at about the same depth
      float eta = fluid.indices[k];
      float cos_t;
      float f = LiquidFresnel(cos_i, eta, cos_t);
      vec3 t = refract(ray, n, 1.0 / eta);
      float path = inside * cos_i / max(cos_t, 1e-4);
      vec3 shift = t * path - ray * inside;
      vec4 clip = fluid.view_projection * vec4(background + shift, 1.0);
      vec2 q = vec2(p) + 0.5;
      if(clip.w > 0.0) {
        // the copy of the scene holds nothing beyond the frame's edges:
        // toward them the displacement is scaled down to at most half the
        // room left between the pixel and the edge it goes toward, so that
        // the point read stays in the frame and moves smoothly with the
        // pixel (taking the displaced point as it is, or clamped to the
        // frame, repeats or folds the copy's rows into stripes)
        vec2 d = (clip.xy / clip.w * 0.5 + 0.5) * size - q;
        vec2 room = mix(size - q, q, lessThan(d, vec2(0.0)));
        vec2 limit = 0.5 * room / max(abs(d), vec2(1e-3));
        vec2 at = q + d * min(1.0, min(limit.x, limit.y));
        ivec2 a = clamp(ivec2(at), ivec2(0), ivec2(size) - 1);
        // what is nearer than the liquid is not seen through it
        if(texelFetch(liquid_distance, a, 0).r > front) {
          q = at;
        }
      }
      // through the near surface, and the far one if the light crosses
      // it, which reflects as much at the angle of refraction (Stokes'
      // relations), then absorbed along the path in the liquid
      // (Beer-Lambert law: exp(-a path))
      float through = (1.0 - f) * (leaves ? 1.0 - f : 1.0);
      transmitted[k] = through * exp(-fluid.absorption[k] * path) *
                       LiquidBackground(q, size)[k];
      reflectance[k] = f;
    }
    // reflected: the sky in the mirror direction, the sun and the lights
    float roughness = fluid.liquid.y;
    vec3 reflected = reflectance * WaterSky(reflect(ray, n));
    vec3 sun = frame.sun_color.rgb * frame.sun_direction.w *
               DustSunlight(world_position);
    reflected += LiquidSpecular(n, v, frame.sun_direction.xyz, roughness, sun);
    vec3 face_normal = normalize(cross(dFdx(world_position),
                                       dFdy(world_position)));
    for(int i = 0; i < min(lights.count.x, kMaxLights); i++) {
      vec3 l;
      float distance;
      float factor = LightAt(i, world_position, l, distance);
      if(factor > 0.0) {
        factor *= LampShadow(i, world_position, face_normal);
      }
      if(factor > 0.0) {
        reflected += factor * LiquidSpecular(n, v, l, roughness,
                                             lights.light[i].specular.rgb);
      }
    }
    // the air between the camera and the surface: over the reflected
    // light; the scene behind was drawn through it already
    reflected = Aerial(camera, world_position, reflected, frame.fog_params,
                       frame.fog_color,
                       WaterSky(HorizonDirection(world_position - camera)));
    vec4 dusty = DustBetween(world_position);
    reflected = reflected * dusty.a + dusty.rgb;
    vec3 color = ToneMap(reflected + transmitted, frame.sky_zenith.w,
                         frame.sky_horizon.w);
    out_color = vec4(pow(max(color, vec3(0.0)), vec3(1.0 / 2.2)), 1.0);
    return;
  }
#endif
#ifndef FLUID
  // a terrain's holes, where regions of it draw their own surfaces
  for(int k = 0; k < mesh.layers.w; k++) {
    vec4 h = mesh.holes[k];
    if(all(greaterThanEqual(uv, h.xy)) && all(lessThanEqual(uv, h.zw))) {
      discard;
    }
  }
#endif
#ifdef CAD
  // distance from the edges of the face, in pixels, where the patch
  // crosses them; a little outside still counts, so that adjacent faces
  // overlap instead of leaving cracks between their tessellations
  vec2 duv_dx = dFdx(uv);
  vec2 duv_dy = dFdy(uv);
  float trim_pixels = 1e30;
  float edge_pixels = 1e30; // from the edges drawn with lines
  if((cad_face.y & 1) != 0 &&
     !InsideTrims(cad_face.x, uv, duv_dx, duv_dy, trim_pixels,
                  edge_pixels) &&
     trim_pixels > cad.edges.z) {
    discard;
  }
#endif
  // a leaf or a blade of grass cut out of its card where the base color's
  // alpha is below the cutoff; the cutoff is lowered at coarser levels of
  // detail, whose texels average the leaves with the clear texels between
  // them, so that foliage does not thin out in the distance
  if(mesh.variation.z > 0.0 && mesh.layers.x >= 0) {
    float lod = LayerLod(mesh.layers.x, uv);
    float cutoff = mesh.variation.z * max(1.0 - 0.15 * lod, 0.4);
    if(SampleLayer(mesh.layers.x, uv).a < cutoff) {
      discard;
    }
  }
  vec3 v = normalize(frame.camera_position.xyz - world_position);
  vec3 n = normalize(world_normal);
  vec3 nb = normalize(body_normal);
  // two sided: seen from behind, the surface is lit as its back face
  float side = dot(n, v) < 0.0 ? -1.0 : 1.0;
#ifdef CAD
  // which side is seen, from the triangle drawn: near a silhouette the
  // surface's normal may turn a little away from the camera on its front
  vec3 g = cross(dFdx(world_position), dFdy(world_position));
  if(dot(g, g) > 0.0) {
    side = dot(n, g) * dot(v, g) < 0.0 ? -1.0 : 1.0;
  }
#endif
  n *= side;
  nb *= side;

  vec3 albedo = mesh.albedo.rgb;
#if !defined(CAD) && !defined(FLUID)
  if(mesh.flex.x > 0.5) {
    float t = clamp(uv.x, 0.0, 1.0) * 15.0;
    int k = min(int(t), 14);
    albedo = SrgbToLinear(mix(frame.color_map[k].rgb,
                              frame.color_map[k + 1].rgb, t - float(k)));
  }
#endif
#ifdef CAD
  vec4 face_color = faces[cad_face.x].color;
  if(mesh.flex.x > 0.5) {
    // a flexible body's stress drawn, over the faces' colors
    float t = clamp(cad_stress, 0.0, 1.0) * 15.0;
    int k = min(int(t), 14);
    albedo = SrgbToLinear(mix(frame.color_map[k].rgb,
                              frame.color_map[k + 1].rgb, t - float(k)));
  } else if(face_color.w > 0.5) {
    albedo = SrgbToLinear(face_color.rgb);
  }
#endif
  float metallic = mesh.material.x;
  float roughness = mesh.material.y;
  bool triplanar = mesh.material.z > 0.5;
  bool vary = mesh.variation.x > 0.5;
  // derivatives of the body position, here where control flow is uniform
  vec3 dbx = dFdx(body_position);
  vec3 dby = dFdy(body_position);
  // terrains without texture variation: triplanar and hex-tiled, so that
  // the texture shows no grid
  bool hex = mesh.material.z > 1.5;
  vec3 p = body_position * mesh.material.w;
  vec3 dpx = dbx * mesh.material.w;
  vec3 dpy = dby * mesh.material.w;
  vec3 w = pow(abs(nb), vec3(4.0));
  w /= w.x + w.y + w.z;
  HexPlanes hex_planes = HexPlanesSetup(p, w, dFdx(p), dFdy(p));

  float below_brightness = 0.5; // of the texture, for the surfaces' edges
  // the retroreflective faces of the pavement markers of a road
  float retro = 0.0;
  vec3 retro_color = vec3(0.0);
  vec3 retro_face = vec3(0.0, 0.0, 1.0);
  int ground_map = triplanar ? int(mesh.variation.y + 0.5) - 1 : -1;
  if(ground_map >= 0) {
    // the materials of the map in place of the mesh's own textures
    ivec4 k;
    vec4 weight;
    int count = GroundWeights(ground_map, world_position, k, weight);
    // a road of the map: its asphalt only on the road
    float footprint = max(length(dbx), length(dby));
    GroundRoadPoint road = GroundRoadAt(ground_map, world_position,
                                        body_rotation * dbx,
                                        body_rotation * dby);
    weight = GroundRoadWeights(count, k, weight, road);
    // the point of the relief seen, sunk into the surface
    vec3 relief = GroundParallax(
      count, k, weight, body_position,
      normalize(transpose(body_rotation) * -v), nb, w, dbx, dby, vary);
    vec4 height = vec4(0.5);
    for(int e = 0; e < count; e++) {
      GroundMaterial g = ground_materials[k[e]];
      if(g.layers.w >= 0) {
        float scale = g.scale.x;
        if(g.scale.w > 0.5) {
          HexPlanes hp = HexPlanesSetup(relief * scale, w, dbx * scale,
                                        dby * scale);
          height[e] = HexPlanesSample(hp, g.layers.w).r;
        } else {
          height[e] = SampleTriplanar(g.layers.w, relief * scale, w,
                                      dbx * scale, dby * scale, vary).r;
        }
      }
    }
    weight = GroundHeightBlend(count, k, weight, height);
    vec3 albedo_sum = vec3(0.0);
    vec3 normal_sum = vec3(0.0);
    float roughness_sum = 0.0;
    float brightness_sum = 0.0;
    vec3 seen = normalize(body_rotation * nb);
    // the map frame's x, y and its axes in world coordinates, for the
    // variation and the loose stones
    mat4 world_to_map = ground_maps[ground_map].world_to_map;
    vec2 map_xy = (world_to_map * vec4(world_position, 1.0)).xy;
    mat3 map_to_world = transpose(mat3(world_to_map));
    vec3 map_x = map_to_world[0], map_y = map_to_world[1];
    float mark = GroundMarkAt(world_position.xy);
    for(int e = 0; e < count; e++) {
      GroundMaterial g = ground_materials[k[e]];
      float scale = g.scale.x;
      vec3 q = relief * scale;
      bool hexed = g.scale.w > 0.5;
      HexPlanes hp;
      if(hexed) {
        hp = HexPlanesSetup(q, w, dbx * scale, dby * scale);
      }
      vec3 c = g.color.rgb;
      float brightness = 0.5;
      if(g.layers.x >= 0) {
        vec4 t = hexed ? HexPlanesColor(hp, g.layers.x)
                       : SampleTriplanar(g.layers.x, q, w, dbx * scale,
                                         dby * scale, vary);
        brightness = dot(t.rgb, vec3(0.333));
        c *= SrgbToLinear(t.rgb);
      }
      float r = g.color.w;
      if(g.layers.z >= 0) {
        r *= (hexed ? HexPlanesSample(hp, g.layers.z)
                    : SampleTriplanar(g.layers.z, q, w, dbx * scale,
                                      dby * scale, vary)).g;
      }
      vec3 ng = seen;
      if(g.layers.y >= 0) {
        ng = side * normalize(
          body_rotation *
          (hexed ? HexPlanesNormal(hp, g.layers.y, side * nb, g.scale.y)
                 : TriplanarNormal(g.layers.y, q, side * nb, w, g.scale.y,
                                   dbx * scale, dby * scale, vary)));
      }
      GroundSurfaceLook look =
        GroundLookAt(g, map_xy, footprint, c, r, mark);
      c = look.color;
      r = look.roughness;
      ng = normalize(mix(ng, seen, look.flatten) -
                     look.slope.x * map_x - look.slope.y * map_y);
      albedo_sum += weight[e] * c;
      roughness_sum += weight[e] * r;
      normal_sum += weight[e] * ng;
      brightness_sum += weight[e] * brightness;
    }
    albedo = albedo_sum;
    // the aerial image over the materials, by its share, where the line of
    // sight meets what it shows standing up
    vec3 relief_normal;
    vec3 seen_at = GroundImageRelief(
      ground_map, world_position, -v, n, footprint,
      length(frame.camera_position.xyz - world_position), relief_normal);
    vec4 image = GroundImage(ground_map, seen_at, footprint);
    albedo = mix(albedo, SrgbToLinear(image.rgb), image.w);
    roughness = roughness_sum;
    metallic = 0.0;
    n = normalize(mix(normalize(normal_sum), relief_normal, image.w));
    below_brightness = brightness_sum;
    if(vary) {
      albedo *= MacroBrightness(body_position.xy);
    }
    // on a road of the map, its asphalt laid along the road (its texture
    // turning with it), the paint of its lines and its cracks sealed with
    // tar, over the map's materials
    if(road.cover > 0.0 && road.material >= 0) {
      GroundMaterial g = ground_materials[road.material];
      mat3 to_world = transpose(mat3(ground_maps[ground_map].world_to_map));
      vec3 along = to_world * vec3(road.along, 0.0);
      vec3 across = to_world * vec3(-road.along.y, road.along.x, 0.0);
      vec3 dwx = body_rotation * dbx, dwy = body_rotation * dby;
      float scale = g.scale.x;
      vec2 q = road.uv * scale;
      vec2 dqx = vec2(dot(dwx, along), dot(dwx, across)) * scale;
      vec2 dqy = vec2(dot(dwy, along), dot(dwy, across)) * scale;
      vec3 c = g.color.rgb;
      if(g.layers.x >= 0) {
        c *= SrgbToLinear(SamplePlane(g.layers.x, q, dqx, dqy, vary).rgb);
      }
      float r = g.color.w;
      if(g.layers.z >= 0) {
        r *= SamplePlane(g.layers.z, q, dqx, dqy, vary).g;
      }
      vec3 nr = n;
      if(g.layers.y >= 0) {
        vec3 t = SamplePlane(g.layers.y, q, dqx, dqy, vary).xyz * 2.0 - 1.0;
        nr = normalize(n * abs(t.z) + g.scale.y * (t.x * along + t.y * across));
      }
      if(vary) {
        c *= MacroBrightness(body_position.xy);
      }
      albedo = mix(albedo, c, road.cover);
      roughness = mix(roughness, r, road.cover);
      n = normalize(mix(n, nr, road.cover));
      retro = road.retro;
      retro_color = road.retro_color;
      retro_face = GroundRetroFace(n, along, v);
      // the relief of the pavement markers and their recesses: the
      // surface h(along, across) up, its normal n - h_a along - h_b across
      n = normalize(n - road.slope.x * along - road.slope.y * across);
    }
    albedo = mix(albedo, road.marking.rgb, road.marking.w);
    // the sealant: the surface darkened, its texture showing through
    albedo *= 1.0 - 0.8 * road.tar;
    roughness = mix(roughness, 0.7, road.tar);
  }
  if(ground_map < 0 && mesh.layers.x >= 0) {
    vec4 s = hex ? HexPlanesColor(hex_planes, mesh.layers.x)
             : triplanar
               ? SampleTriplanar(mesh.layers.x, p, w, dpx, dpy, vary)
               : SampleLayer(mesh.layers.x, uv);
    below_brightness = dot(s.rgb, vec3(0.333));
    albedo *= SrgbToLinear(s.rgb);
  }
  if(ground_map < 0 && triplanar && vary) {
    albedo *= MacroBrightness(body_position.xy);
  }
  if(ground_map < 0 && mesh.layers.y >= 0) {
    vec4 s = hex ? HexPlanesSample(hex_planes, mesh.layers.y)
             : triplanar
               ? SampleTriplanar(mesh.layers.y, p, w, dpx, dpy, vary)
               : SampleLayer(mesh.layers.y, uv);
    roughness *= s.g;
    metallic *= s.b;
  }
  if(ground_map < 0 && mesh.layers.z >= 0) {
    if(triplanar) {
      // the bumps of the front face; the back face has the opposite normal
      n = side * normalize(
                   body_rotation *
                   (hex ? HexPlanesNormal(hex_planes, mesh.layers.z,
                                          side * nb, mesh.albedo.w)
                        : TriplanarNormal(mesh.layers.z, p, side * nb, w,
                                          mesh.albedo.w, dpx, dpy, vary)));
    } else {
      vec3 t = SampleLayer(mesh.layers.z, uv).xyz * 2.0 - 1.0;
      t.xy *= mesh.albedo.w;
      n = normalize(CotangentFrame(n, world_position, uv) * t);
    }
  }
  // the surfaces drawn over the texture in patches, each with its own
  // texture and normal map
  for(int i = 0; i < 2 && triplanar; i++) {
    int color_layer = i == 0 ? mesh.surface_layers.x : mesh.surface_layers.z;
    int normal_layer = i == 0 ? mesh.surface_layers.y : mesh.surface_layers.w;
    vec4 surface = mesh.surface[i];
    if(color_layer < 0) {
      continue;
    }
    float m = SurfaceMask(body_position.xy, i, surface.w, surface.z,
                          below_brightness);
    if(m <= 0.0) {
      continue;
    }
    vec3 q = body_position * surface.x;
    vec4 s = SampleTriplanar(color_layer, q, w, dbx * surface.x,
                             dby * surface.x, vary);
    vec3 color = SrgbToLinear(s.rgb);
    if(vary) {
      color *= MacroBrightness(body_position.xy);
    }
    albedo = mix(albedo, color, m);
    below_brightness = mix(below_brightness, dot(s.rgb, vec3(0.333)), m);
    vec3 surface_normal = normalize(body_rotation * nb); // seen side
    if(normal_layer >= 0) {
      surface_normal = side * normalize(body_rotation *
                                        TriplanarNormal(normal_layer, q,
                                                        side * nb, w, surface.y,
                                                        dbx * surface.x,
                                                        dby * surface.x, vary));
    }
    n = normalize(mix(n, surface_normal, m));
  }
  // inside a solid cut by the section, seen through the cut: its back faces
  // are lit as the face of the cut, whose normal is the section's
  if(side < 0.0 && dot(frame.section.xyz, frame.section.xyz) > 0.5) {
    n = dot(frame.section.xyz, v) < 0.0 ? -frame.section.xyz
                                         : frame.section.xyz;
  }
  if(tint.w > 0.0) {
    albedo = SrgbToLinear(tint.rgb);
  }
#if !defined(CAD) && !defined(FLUID)
  // wet where a liquid was, untinted instances carrying their body's grid
  // (+ 1) in x of the tint
  if(tint.w == 0.0 && tint.x > 0.5) {
    WetLook(int(tint.x + 0.5), world_position, frame.sun_direction.xyz,
            albedo, roughness, metallic, n);
  }
#endif
  roughness = clamp(roughness, 0.05, 1.0);
  metallic = clamp(metallic, 0.0, 1.0);
  float n_dot_v = max(dot(n, v), 1e-4);
  vec3 f0 = mix(vec3(0.04), albedo, metallic);

  vec3 sun = frame.sun_color.rgb * frame.sun_direction.w *
             DustSunlight(world_position);
  vec3 color = DirectLight(n, v, frame.sun_direction.xyz, albedo, metallic,
                           roughness, sun, sun);
  // the face's own normal, for the shadows of the lamps
  vec3 face_normal = normalize(cross(dFdx(world_position),
                                     dFdy(world_position)));
  for(int i = 0; i < min(lights.count.x, kMaxLights); i++) {
    vec3 l;
    float distance;
    float factor = LightAt(i, world_position, l, distance);
    if(factor > 0.0) {
      factor *= LampShadow(i, world_position, face_normal);
    }
    if(factor > 0.0) {
      color += factor * DirectLight(n, v, l, albedo, metallic, roughness,
                                    lights.light[i].diffuse.rgb,
                                    lights.light[i].specular.rgb);
    }
  }
  color += lights.ambient.rgb * (1.0 - metallic) * albedo;
  // a mesh's retroreflective sheeting (signs, markers): its faces return
  // the light toward where it came from, as the pavement markers do, in
  // their color
  if(mesh.emission.w > 0.0) {
    retro = mesh.emission.w;
    retro_color = albedo;
    retro_face = n;
  }
  // the faces of the road's pavement markers return the light of the sun
  // and of each light toward where it came from, where it reaches them:
  // past a crest of the terrain it does not (the meshes cast no shadows
  // here; the ray tracer's shadow rays find all that blocks the light)
  if(retro > 0.0) {
    vec3 returned = vec3(0.0);
    float lobe = GroundRetroLobe(retro_face, v, frame.sun_direction.xyz);
    if(lobe > 0.0) {
      float passed = 1.0;
#ifdef TERRAIN
      passed = TerrainLightPassed(world_position, frame.sun_direction.xyz,
                                  kTerrainShadowReach);
#endif
      returned += passed * lobe * sun;
    }
    for(int i = 0; i < min(lights.count.x, kMaxLights); i++) {
      vec3 l;
      float distance;
      float factor = LightAt(i, world_position, l, distance);
      lobe = factor > 0.0 ? GroundRetroLobe(retro_face, v, l) : 0.0;
      if(lobe > 0.0) {
#ifdef TERRAIN
        factor *= TerrainLightPassed(world_position, l, distance);
#endif
        factor *= LampShadow(i, world_position, face_normal);
        returned += factor * lobe * lights.light[i].diffuse.rgb;
      }
    }
    color += retro * retro_color * returned;
  }

  // sky light, split sum approximation
  vec3 r = reflect(-v, n);
  vec3 prefiltered = SpecularLight(environment_specular, r, roughness);
  vec2 brdf = texture(environment_brdf, vec2(n_dot_v, roughness)).rg;
  vec3 irradiance = DiffuseLight(environment_irradiance, n);
  vec3 f_ambient = f0 + (max(vec3(1.0 - roughness), f0) - f0) *
                   pow(clamp(1.0 - n_dot_v, 0.0, 1.0), 5.0);
  color += (1.0 - f_ambient) * (1.0 - metallic) * albedo * irradiance +
           prefiltered * (f0 * brdf.x + brdf.y);

#ifdef CAD
  // edge lines, half on each face of an edge
  color *= 1.0 - cad.edges.y *
                   (1.0 - smoothstep(cad.edges.x, cad.edges.x + 1.0,
                                     edge_pixels));
#endif
  color += mesh.emission.rgb * albedo;
  // seen through water: the size of a pixel here, scaled to the surface
  float pixel = length(fwidth(world_position));
  vec3 crossing;
  if(WaterCrossing(frame.camera_position.xyz, world_position, crossing)) {
    // the size of the pixel across the view at the crossing (the size of
    // the pixel on a surface it grazes is the size along the view)
    vec3 to_camera = normalize(frame.camera_position.xyz - crossing);
    float footprint =
      pixel * max(-to_camera.z, 0.02) *
      distance(frame.camera_position.xyz, crossing) /
      max(distance(frame.camera_position.xyz, world_position), 1e-6);
    color = WaterOver(frame.camera_position.xyz, crossing, world_position,
                      color, false, footprint);
  }
  color = Aerial(frame.camera_position.xyz, world_position, color,
                 frame.fog_params, frame.fog_color,
                 WaterSky(HorizonDirection(world_position -
                                           frame.camera_position.xyz)));
  vec4 dusty = DustBetween(world_position);
  color = color * dusty.a + dusty.rgb;
  color = ToneMap(color, frame.sky_zenith.w, frame.sky_horizon.w);
  out_color = vec4(pow(max(color, vec3(0.0)), vec3(1.0 / 2.2)),
                   tint.w > 0.0 ? tint.w : mesh.variation.w);
}
