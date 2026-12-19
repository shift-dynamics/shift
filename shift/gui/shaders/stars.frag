#version 450
#extension GL_GOOGLE_include_directive : require

layout(location = 0) in vec2 offset;
layout(location = 1) in vec3 peak;
layout(location = 2) in float sigma;
layout(location = 0) out vec4 out_color;

layout(std140, binding = 0) uniform Stars {
  mat4 view_projection;
  vec4 viewport;
  vec4 params;
} u;

// the ray tracer's positions (raytrace.comp): w is -1 where it saw the sky
layout(binding = 1) uniform sampler2D sky_mask;

#include "tonemap.glsl"

void main() {
  if(u.params.y > 0.5 &&
     texture(sky_mask, gl_FragCoord.xy / u.viewport.xy).w > -0.5) {
    discard;
  }
  // the spot of a star: a Gaussian, as a lens spreads a point of light
  float g = exp(-0.5 * dot(offset, offset) / (sigma * sigma));
  vec3 color = ToneMap(peak * g, u.viewport.z, u.viewport.w);
  // added to the sky (a dark one) after both are tone mapped
  out_color = vec4(pow(color, vec3(1.0 / 2.2)), 1.0);
}
