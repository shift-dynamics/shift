#version 450

// the particles of an SPH soil (SceneParticles): a sphere mesh, about its
// centre in world units, drawn once per particle at its centre; shaded by
// mesh.frag, with the outputs of mesh.vert

layout(location = 0) in vec3 in_position;
layout(location = 1) in vec3 in_normal;
layout(location = 2) in vec2 in_uv;
// per instance: the centre of the particle in the world; w 0, or the bits
// of a tint and a size (Simulation::PackTint): red, green and blue in the
// low three bytes, the factor of the sphere's radius times 32 in the high
// byte
layout(location = 3) in vec4 in_center;

layout(location = 0) out vec3 world_position;
layout(location = 1) out vec3 world_normal;
layout(location = 2) out vec3 body_position;
layout(location = 3) out vec3 body_normal;
layout(location = 4) out vec2 uv;
layout(location = 5) flat out mat3 body_rotation; // body to world
layout(location = 10) flat out vec4 tint; // none (mesh.vert)

layout(std140, binding = 0) uniform Frame {
  mat4 view_projection;
  mat4 inverse_view_projection;
  vec4 camera_position;
  vec4 sun_direction; // unit vector towards the sun, w = intensity
  vec4 sun_color;
  vec4 sky_zenith;
  vec4 sky_horizon;
  vec4 floor_params;  // x = floor z, y = grid spacing, z = enabled
} frame;

layout(std140, binding = 1) uniform Material {
  vec4 albedo;        // w = normal map scale
  vec4 material;      // x = metallic, y = roughness, z = triplanar,
                      // w = 1 / texture scale
  ivec4 layers;       // base color, metallic roughness, normal; -1: none;
                      // w = holes used
  vec4 variation;     // as in mesh.frag
  ivec4 surface_layers;
  vec4 surface[2];
  vec4 emission;      // as in mesh.frag
  vec4 holes[4];      // of a terrain, in its uv: x0, y0, x1, y1
  vec4 flex;          // as in mesh.frag
} mesh;

void main() {
  const uint bits = floatBitsToUint(in_center.w);
  float scale = 1.0;
  tint = vec4(0.0);
  if(bits != 0u) {
    scale = float(bits >> 24) / 32.0;
    tint = vec4(vec3(uvec3(bits, bits >> 8, bits >> 16) & 255u) / 255.0, 1.0);
  }
  vec3 world = in_center.xyz + scale * in_position;
  world_position = world;
  body_rotation = mat3(1.0);
  world_normal = in_normal;
  body_position = in_position;
  body_normal = in_normal;
  uv = in_uv;
  gl_Position = frame.view_projection * vec4(world, 1.0);
}
