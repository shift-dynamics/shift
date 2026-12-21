#version 450
#extension GL_GOOGLE_include_directive : require

// the scene behind a liquid (mesh.frag compiled with LIQUID), drawn before
// it: the color of the opaque scene as drawn, and the distance from the
// camera to what each pixel shows (1e30 where the depth buffer is clear:
// the sky), which liquid_thickness.frag and the liquid's refraction read.
// The render target cannot be read while it is drawn into, so the liquid
// reads these copies.

layout(location = 0) in vec2 uv;
layout(location = 0) out vec4 out_color;
layout(location = 1) out vec4 out_distance;

layout(binding = 0) uniform sampler2D scene_color;
layout(binding = 1) uniform sampler2D scene_depth;
#define FLUID_BINDING 2
#include "fluid_common.glsl"

void main() {
  ivec2 p = ivec2(gl_FragCoord.xy);
  vec2 size = vec2(textureSize(scene_depth, 0));
  out_color = texelFetch(scene_color, p, 0);
  float depth = texelFetch(scene_depth, p, 0).r;
  if(depth >= 1.0) {
    out_distance = vec4(1e30, 0.0, 0.0, 0.0);
    return;
  }
  vec2 ndc = 2.0 * (vec2(p) + 0.5) / size - 1.0;
  float z = fluid.camera_position.w > 0.0 ? depth : 2.0 * depth - 1.0;
  vec4 world = fluid.inverse_view_projection * vec4(ndc, z, 1.0);
  out_distance = vec4(
    distance(world.xyz / world.w, fluid.camera_position.xyz), 0.0, 0.0, 0.0);
}
