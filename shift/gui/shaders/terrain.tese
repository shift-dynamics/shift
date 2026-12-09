#version 450
#extension GL_GOOGLE_include_directive : require
// The vertices the tessellator generates in a terrain patch, placed on the
// surface evaluated from the control points (the cubic B-spline of the
// physics, terrain_common.glsl) with its normal from the spline's
// derivatives; the outputs are those of mesh.vert, for mesh.frag. The terrain
// is on the fixed body, so its body coordinates are world coordinates.

// equal spacing: an edge of level n has its vertices n equal steps apart,
// so that the edges of a large patch and of the smaller ones along it, of
// levels in the ratio of their lengths, meet vertex to vertex
layout(quads, equal_spacing, ccw) in;

layout(location = 0) in vec2 patch_xy[];

layout(location = 0) out vec3 world_position;
layout(location = 1) out vec3 world_normal;
layout(location = 2) out vec3 body_position;
layout(location = 3) out vec3 body_normal;
layout(location = 4) out vec2 uv;
layout(location = 5) flat out mat3 body_rotation;
layout(location = 10) flat out vec4 tint; // none (mesh.vert)

#include "terrain_common.glsl"

void main() {
  // from the corner along each side: of a sparse terrain the corners and
  // sides are dyadic, and the steps i / n of equal spacing too, so a vertex
  // that patches side by side share is the same float in each, wherever
  // the terrain reaches (a blend of the corners rounds differently in each,
  // and the gaps show as dots along the edges)
  vec2 u = gl_TessCoord.xy;
  vec2 xy = patch_xy[0] + u * vec2(patch_xy[1].x - patch_xy[0].x,
                                   patch_xy[2].y - patch_xy[0].y);
  vec2 slope;
  float z = LocalZ(xy, slope);
  vec3 world = (terrain.pose * vec4(xy, z, 1.0)).xyz;
  // outward (up, -z): (dz/dx, dz/dy, -1), from the derivatives of the spline
  vec3 normal = normalize(mat3(terrain.pose) * vec3(slope, -1.0));
  world_position = world;
  world_normal = normal;
  body_position = world;
  body_normal = normal;
  uv = xy;
  body_rotation = mat3(1.0);
  tint = vec4(0.0);
  gl_Position = frame.view_projection * vec4(world, 1.0);
}
