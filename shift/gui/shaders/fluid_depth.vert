#version 450
#extension GL_GOOGLE_include_directive : require

// the depth of the soil surface drawn over the particles of an SPH soil,
// pass 1: each particle as a sphere, ray cast in a square that faces the
// camera (fluid_depth.frag)

// per instance: the centre of the particle in the world, w unused
layout(location = 0) in vec4 in_center;

layout(location = 0) out vec3 world_position; // on the square
layout(location = 1) flat out vec3 center;

#define FLUID_BINDING 0
#include "fluid_common.glsl"
#ifdef THICKNESS
// compiled as liquid_thickness.vert: the square covers the particle's
// Gaussian to 3 standard deviations (liquid_thickness.frag)
const float kThicknessReach = 3.0;
#endif

void main() {
  const vec2 corners[6] = vec2[](vec2(-1.0, -1.0), vec2(1.0, -1.0),
                                 vec2(-1.0, 1.0), vec2(-1.0, 1.0),
                                 vec2(1.0, -1.0), vec2(1.0, 1.0));
  vec2 corner = corners[gl_VertexIndex];
#ifdef THICKNESS
  // the reach of the particle's Gaussian (liquid_thickness.frag): 3 sigma
  float r = kThicknessReach * fluid.particles.x;
#else
  // where the section cuts the particles, the cut face reaches as far as
  // their cells (fluid_depth.frag)
  float r = (FluidSectioned() ? kFluidCellReach : 1.0) * fluid.particles.x;
#endif
  vec3 to = in_center.xyz - fluid.camera_position.xyz;
  float distance = length(to);
  center = in_center.xyz;
  // clipped: a sphere the camera is in, or one wholly beyond the section
  if(distance <= 1.01 * r ||
     dot(fluid.section.xyz, center) - fluid.section.w > r) {
    gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
    world_position = center;
    return;
  }
  vec3 f = to / distance;
  vec3 up = abs(f.z) < 0.99 ? vec3(0.0, 0.0, 1.0) : vec3(1.0, 0.0, 0.0);
  vec3 right = normalize(cross(f, up));
  up = cross(right, f);
  // the square through the centre that covers the sphere's silhouette
  float half_width = r * distance / sqrt(distance * distance - r * r);
  world_position = center + half_width * (corner.x * right + corner.y * up);
  gl_Position = fluid.view_projection * vec4(world_position, 1.0);
}
