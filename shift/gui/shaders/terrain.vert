#version 450
// Patches of a terrain: instance k is cell (k % patches_x, k / patches_x) of
// the grid of patches over the terrain, vertex i its corner (i & 1, i >> 1);
// of a sparse terrain, patch k of those listed in tiles (tessellation.w
// cells a side), those with the surface whole under them. The tessellation shaders place the
// surface on it (terrain.tesc, terrain.tese); mesh.frag shades it like any
// mesh.

layout(location = 0) out vec2 local_xy; // terrain frame

layout(std140, binding = 6) uniform Terrain {
  mat4 pose;
  vec4 extent; // x, y extent (m), patches along x, y
  vec4 tessellation; // w = cells along a side of a patch of a sparse terrain
  vec4 scale;
  ivec4 samples; // w = side of the tiles of a sparse terrain, 0 if not
} terrain;

layout(std430, binding = 10) readonly buffer TerrainTiles {
  ivec4 header;
  int data[];
} tiles;

void main() {
  vec2 corner = vec2(float(gl_VertexIndex & 1), float(gl_VertexIndex >> 1));
  int size = terrain.samples.w;
  if(size > 0) {
    float cells = terrain.tessellation.w;
    int packed = tiles.data[tiles.header.x * tiles.header.y + gl_InstanceIndex];
    vec2 patch_index = vec2(float(packed & 0xffff), float(packed >> 16));
    // the patches at the edge of the map are cut back to it
    local_xy = min((patch_index + corner) * cells * terrain.scale.xy,
                   terrain.extent.xy);
  } else {
    int patches_x = int(terrain.extent.z);
    ivec2 cell =
      ivec2(gl_InstanceIndex % patches_x, gl_InstanceIndex / patches_x);
    local_xy = (vec2(cell) + corner) / terrain.extent.zw * terrain.extent.xy;
  }
  gl_Position = vec4(local_xy, 0.0, 1.0);
}
