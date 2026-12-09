// The uniforms of the motion blur passes of the ray traced view
// (blur_motion.comp, blur_tile_max.comp, blur_neighbor_max.comp,
// motion_blur.comp); keep in sync with BlurUniforms in viewport.cc.
//
// The shutter is open from t - h to t + h about the time t shown, h half the
// exposure (Viewport::set_motion_blur), or half of a sub-frame's share of it
// when an image is the mean of sub-frames through the exposure
// (Viewport::RenderOffscreen).

layout(std140, binding = 0) uniform Blur {
  mat4 view_projection;       // at t
  mat4 open_view_projection;  // at t - h
  mat4 close_view_projection; // at t + h
  vec4 scale;    // xy = output pixels per ray traced pixel, z = the longest
                 // half motion (output pixels), w unused
  ivec4 control; // x = tile (ray traced pixels), y = this sub-frame,
                 // z = sub-frames averaged (0: none), w = 1 where the image
                 // blurred is linear radiance, 0 where it is tone mapped
                 // with gamma
  vec4 tone;     // x = tone curve (tonemap.glsl), y = frame number (noise)
} u;
