#version 450
#extension GL_GOOGLE_include_directive : require

// pass 1 of the soil or liquid surface (fluid_depth.vert): the depth of the
// sphere of a particle along the camera's view direction, the nearest kept
// by the depth test; 0 where there is no particle. Of a sphere the section
// cuts, the part beyond its plane is left out

layout(location = 0) in vec3 world_position;
layout(location = 1) flat in vec3 center;

layout(location = 0) out vec4 out_depth;

#define FLUID_BINDING 0
#include "fluid_common.glsl"

void main() {
  vec3 o = fluid.camera_position.xyz;
  vec3 d = normalize(world_position - o);
  // the cut face: the point where the ray crosses the section's plane into
  // the half that is kept is in the liquid if it is within the particle's
  // cell (kFluidCellReach); the spheres alone leave gaps on the plane,
  // through which a ray along a row of particles would find one far behind
  float across = dot(fluid.section.xyz, d);
  float room = fluid.section.w - dot(fluid.section.xyz, o);
  if(FluidSectioned() && across < 0.0 && room < 0.0) {
    vec3 x = o + (room / across) * d;
    float reach = kFluidCellReach * fluid.particles.x;
    if(dot(x - center, x - center) < reach * reach) {
      out_depth = vec4(dot(x - o, fluid.camera_forward.xyz), 0.0, 0.0, 0.0);
      gl_FragDepth = FluidFragDepth(x);
      return;
    }
  }
  vec3 oc = o - center;
  float b = dot(oc, d);
  float c = dot(oc, oc) - fluid.particles.x * fluid.particles.x;
  float h = b * b - c;
  if(h < 0.0) {
    discard;
  }
  // the sphere's span along the ray, less what the section cuts away: where
  // it cuts the sphere the nearest point is on the section's plane, so that
  // the surface shows the flat cut face
  float t0 = -b - sqrt(h);
  float t1 = -b + sqrt(h);
  if(!FluidKeptSpan(o, d, t0, t1)) {
    discard;
  }
  vec3 p = o + t0 * d;
  out_depth = vec4(dot(p - o, fluid.camera_forward.xyz), 0.0, 0.0, 0.0);
  gl_FragDepth = FluidFragDepth(p);
}
