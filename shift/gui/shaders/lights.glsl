// the lights of the model (shift::gui::SceneLight), shared by mesh.frag,
// floor.frag and raytrace.comp; keep in sync with LightUniforms in
// viewport.cc. The including shader defines LIGHTS_BINDING and IES_BINDING,
// and, in the raster view, LAMP_SHADOWS_BINDING for the shadows of the
// lamps (LampShadow).

const int kMaxLights = 32;
const int kLightPoint = 0;
const int kLightSpot = 1;
const int kLightDirectional = 2;
const int kLightIes = 3;

struct Light {
  vec4 position;    // xyz: world position, w: type
  vec4 direction;   // xyz: direction the light shines (-z of its frame),
                    // w: cosine of the spot cone angle
  vec4 axis_x;      // xyz: x axis of the light frame (IES horizontal angle
                    // 0), w: cosine of the spot inner cone angle
  vec4 diffuse;     // rgb: pi Kd intensity, w: IES profile, -1 if none
  vec4 specular;    // rgb: pi Ks intensity
  vec4 attenuation; // xyz: c, l, q of 1 / (c + l d + q d^2)
};

layout(std140, binding = LIGHTS_BINDING) uniform Lights {
  ivec4 count;   // x: number of lights, y: number of IES profiles
  vec4 ambient;  // rgb: sum of the Ka of the lights
  Light light[kMaxLights];
} lights;

// IES distributions, one block of kIesHorizontal rows per profile: column:
// vertical angle 0 (nadir) to pi, row: horizontal angle 0 to 2 pi
layout(binding = IES_BINDING) uniform sampler2D ies_profiles;
const float kIesVertical = 128.0;   // Scene::kIesVertical
const float kIesHorizontal = 65.0;  // Scene::kIesHorizontal

float IesDistribution(Light light, vec3 shine, float cos_axis) {
  const float PI_ = 3.14159265358979;
  vec3 z = -light.direction.xyz;
  vec3 x = light.axis_x.xyz;
  vec3 y = cross(z, x);
  float vertical = acos(clamp(cos_axis, -1.0, 1.0));
  float horizontal = atan(dot(shine, y), dot(shine, x));
  if(horizontal < 0.0) {
    horizontal += 2.0 * PI_;
  }
  // texel centers: the angles are sampled at both ends of their ranges
  vec2 size = vec2(textureSize(ies_profiles, 0));
  float u = (vertical / PI_ * (kIesVertical - 1.0) + 0.5) / size.x;
  float v = (light.diffuse.w * kIesHorizontal +
             horizontal / (2.0 * PI_) * (kIesHorizontal - 1.0) + 0.5) /
            size.y;
  return textureLod(ies_profiles, vec2(u, v), 0.0).r;
}

// light i at point p: l, the unit vector towards the light; distance to it
// (1e30 for a directional light); returns the factor of its colors there:
// attenuation, spot cone and IES distribution
float LightAt(int i, vec3 p, out vec3 l, out float distance) {
  Light light = lights.light[i];
  int type = int(light.position.w + 0.5);
  if(type == kLightDirectional) {
    l = -light.direction.xyz;
    distance = 1e30;
    return 1.0;
  }
  vec3 d = light.position.xyz - p;
  distance = length(d);
  l = d / max(distance, 1e-6);
  float factor = 1.0 / max(dot(light.attenuation.xyz,
                               vec3(1.0, distance, distance * distance)),
                           1e-6);
  vec3 shine = -l; // from the light to p
  float cos_axis = dot(shine, light.direction.xyz);
  if(type == kLightSpot) {
    factor *= smoothstep(light.direction.w, light.axis_x.w, cos_axis);
  } else if(type == kLightIes) {
    factor *= IesDistribution(light, shine, cos_axis);
  }
  return factor;
}

#ifdef LAMP_SHADOWS_BINDING
// the shadows of the lamps (shift::gui::LampShadow; LampShadowUniforms in
// viewport.cc): the depth around each lamp given one, on the faces of a cube
// about it, a row of six squares of an atlas for each
layout(std140, binding = LAMP_SHADOWS_BINDING) uniform LampShadows {
  // x: texels along a face's side, y: 1 if the atlas's rows count up the
  // framebuffer (OpenGL), z: rows of the atlas
  vec4 atlas;
  // of each light: x: its row of the atlas, -1 for none; y: near; z: far
  vec4 slot[kMaxLights];
} lamp_shadows;
layout(binding = LAMP_SHADOWS_BINDING + 1) uniform sampler2D lamp_shadow_atlas;

// whether the depth drawn at texel t of the atlas is no nearer to the lamp
// than w, the distance along the face's axis
float LampShadowTexel(ivec2 t, float w, float near, float far) {
  float depth = texelFetch(lamp_shadow_atlas, t, 0).r;
  float a = far / (far - near);
  float b = -far * near / (far - near);
  return w <= b / min(depth - a, -1e-12) ? 1.0 : 0.0;
}

// how much of light i reaches p, of geometric normal normal (either side):
// 1 where nothing drawn about the lamp stands between, 0 in its shadow,
// filtered over 2 x 2 texels. A face's own depth is not its shadow: p is
// moved off it toward the lamp by one and a half texels, and the depth
// compared allows one more
float LampShadow(int i, vec3 p, vec3 normal) {
  vec4 s = lamp_shadows.slot[i];
  if(s.x < 0.0) {
    return 1.0;
  }
  vec3 d = p - lights.light[i].position.xyz;
  vec3 a = abs(d);
  float w = max(a.x, max(a.y, a.z));
  if(w >= s.z || w <= s.y) {
    return 1.0;
  }
  float side = lamp_shadows.atlas.x;
  float texel = 2.0 * w / side;
  d += (dot(normal, d) > 0.0 ? -normal : normal) * (1.5 * texel);
  a = abs(d);
  int k = a.x >= a.y && a.x >= a.z ? 0 : (a.y >= a.z ? 1 : 2);
  w = a[k];
  int face = 2 * k + (d[k] < 0.0 ? 1 : 0);
  vec2 uv = vec2(d[(k + 1) % 3], d[(k + 2) % 3]) / w * 0.5 + 0.5;
  // the face's square: the row of the lamp, counted from the bottom of the
  // framebuffer as QRhiViewport counts it, whose first row in memory is its
  // top in Vulkan
  int n = int(side);
  int row = lamp_shadows.atlas.y > 0.5
              ? int(s.x) * n
              : (int(lamp_shadows.atlas.z) - 1 - int(s.x)) * n;
  ivec2 origin = ivec2(face * n, row);
  vec2 at = uv * side - 0.5;
  ivec2 t = ivec2(floor(at));
  vec2 f = at - vec2(t);
  ivec2 last = ivec2(n - 1);
  float shift_w = w - texel;
  float l00 = LampShadowTexel(origin + clamp(t, ivec2(0), last), shift_w, s.y, s.z);
  float l10 = LampShadowTexel(origin + clamp(t + ivec2(1, 0), ivec2(0), last), shift_w, s.y, s.z);
  float l01 = LampShadowTexel(origin + clamp(t + ivec2(0, 1), ivec2(0), last), shift_w, s.y, s.z);
  float l11 = LampShadowTexel(origin + clamp(t + ivec2(1, 1), ivec2(0), last), shift_w, s.y, s.z);
  return mix(mix(l00, l10, f.x), mix(l01, l11, f.x), f.y);
}
#else
float LampShadow(int i, vec3 p, vec3 normal) {
  return 1.0;
}
#endif
