#version 450

// the stars of the environment (SceneEnvironment::stars), each a quad about
// its direction, drawn over the sky: in the raster passes after the sky and
// before the surfaces, which cover them; over the ray traced image after its
// denoiser, where the ray tracer saw the sky (stars.frag)

layout(location = 0) in vec4 direction; // unit, inertial frame; w unused
layout(location = 1) in vec4 light;     // linear RGB at the peak; w unused

layout(location = 0) out vec2 offset; // pixels from the star's center
layout(location = 1) out vec3 peak;   // linear RGB at the center
layout(location = 2) out float sigma; // pixels

layout(std140, binding = 0) uniform Stars {
  mat4 view_projection;
  vec4 viewport; // width, height (pixels), exposure (stops), tone curve
  vec4 params;   // sigma (pixels) of a faint star; 1: only where the ray
                 // tracer saw the sky
} u;

void main() {
  const vec2 corners[6] = vec2[](vec2(-1.0, -1.0), vec2(1.0, -1.0),
                                 vec2(-1.0, 1.0), vec2(-1.0, 1.0),
                                 vec2(1.0, -1.0), vec2(1.0, 1.0));
  // a point at infinity: the camera's position does not move it
  vec4 clip = u.view_projection * vec4(direction.xyz, 0.0);
  // a star brighter than the display's white spreads its light over a wider
  // spot instead of clipping in one pixel, its total kept: the peak falls as
  // the square root of its light, and the spot's area grows as much
  float l = max(max(light.r, light.g), light.b);
  float grow = max(1.0, sqrt(sqrt(l)));
  sigma = u.params.x * grow;
  peak = light.rgb / (grow * grow);
  offset = corners[gl_VertexIndex] * (3.0 * sigma);
  if(clip.w <= 0.0) {
    // behind the camera: outside the view
    gl_Position = vec4(2.0, 2.0, 0.0, 1.0);
    return;
  }
  gl_Position =
    vec4(clip.xy / clip.w + offset * 2.0 / u.viewport.xy, 0.0, 1.0);
}
