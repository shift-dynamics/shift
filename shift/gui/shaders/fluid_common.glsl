// the uniforms of the surface drawn over the particles of SPH soils and
// liquids (screen space surface: fluid_depth.vert/.frag, fluid_blur.frag,
// liquid_thickness.frag and mesh.frag compiled with FLUID, and LIQUID);
// keep in sync with FluidUniforms in
// viewport.cc. The including shader defines FLUID_BINDING.

layout(std140, binding = FLUID_BINDING) uniform Fluid {
  mat4 view_projection;
  mat4 inverse_view_projection;
  vec4 camera_position; // w: 1 if clip space depth runs 0 to 1, else -1 to 1
  vec4 camera_forward;  // the camera's view direction, a unit vector
  vec4 particles;       // x: radius of the spheres drawn, y: pixels per unit
                        // length at unit depth
  vec4 filter_params;   // x: radius of the blur (world), y: its range in
                        // depth beyond that of a slant (world), z: its
                        // largest radius (pixels)
  vec4 section;         // the section's plane (as mesh.frag's
                        // frame.section): the side of x with
                        // dot(xyz, x) > w is cut away
  vec4 liquid;          // x: 1 for a liquid (clear water: mesh.frag
                        // compiled with LIQUID), y: the roughness of its
                        // surface
  vec4 indices;         // of a liquid: the refractive indices of the red,
                        // green and blue channels (LiquidOptics)
  vec4 absorption;      // of a liquid: the absorption coefficients of the
                        // channels (1/m)
  vec4 still;           // of a liquid: still water around it (SphFluid's
                        // still_water): x: its level (z, down), y: 1 if any,
                        // z: the width of the absorbing zone inside the
                        // box's sides
  vec4 still_extent;    // x0, x1, y0, y1 of the still water
  vec4 still_box;       // x0, x1, y0, y1 of the liquid's box, which it is
                        // not in
  vec4 wave_grid;       // the waves on the still water (still_waves.glsl)
  vec4 wave_dims;
} fluid;

// the reach of a particle's cell, in radii of its sphere: the particles
// fill space at a spacing s (their spheres have the volume s^3, radius
// r = s (3 / (4 pi))^(1/3)), and no point among them is farther from the
// nearest centre than the corner of a cube of side s about it, s sqrt(3) / 2
// = 1.396 r. A point of the section's plane that near a particle is in the
// liquid (the cut face, fluid_depth.frag), where the spheres alone leave
// gaps between them.
const float kFluidCellReach = 1.396;

// whether the section cuts anything away (Viewport::SectionUniforms sets
// a zero normal otherwise)
bool FluidSectioned() {
  return dot(fluid.section.xyz, fluid.section.xyz) > 0.0;
}

// the stretch [t0, t1] of the ray o + t d (d a unit vector) on the side of
// the section that is kept; false if none of it is
bool FluidKeptSpan(vec3 o, vec3 d, inout float t0, inout float t1) {
  float across = dot(fluid.section.xyz, d);
  float room = fluid.section.w - dot(fluid.section.xyz, o);
  if(across > 0.0) {
    t1 = min(t1, room / across);
  } else if(across < 0.0) {
    t0 = max(t0, room / across);
  } else if(room < 0.0) {
    return false;
  }
  return t1 > t0;
}

// the depth buffer's value of a point in the world
float FluidFragDepth(vec3 p) {
  vec4 clip = fluid.view_projection * vec4(p, 1.0);
  float z = clip.z / clip.w;
  return fluid.camera_position.w > 0.0 ? z : 0.5 * z + 0.5;
}

// the point in the world seen at pixel coordinates frag (gl_FragCoord.xy)
// of a target of size size, at depth (along camera_forward)
vec3 FluidPosition(vec2 frag, vec2 size, float depth) {
  vec2 ndc = 2.0 * frag / size - 1.0;
  vec4 a = fluid.inverse_view_projection * vec4(ndc, 0.0, 1.0);
  vec4 b = fluid.inverse_view_projection * vec4(ndc, 0.5, 1.0);
  vec3 ray = normalize(b.xyz / b.w - a.xyz / a.w);
  return fluid.camera_position.xyz +
         ray * (depth / dot(ray, fluid.camera_forward.xyz));
}
