// The motion and depth of the primary hit that DLSS takes (dlss.h), shared by
// dlss_prepare.comp (Super Resolution) and rr_prepare.comp (Ray
// Reconstruction), which declare the uniforms u (Denoise, as svgf_*.comp)
// and the instances before including this.

// window coordinates (pixel centers at +0.5) of a point or, w = 0, direction
bool Project(mat4 m, vec4 p, ivec2 size, out vec2 window) {
  vec4 clip = m * p;
  window = (clip.xy / clip.w * 0.5 + 0.5) * vec2(size);
  return clip.w > 1e-6;
}

// the motion of the primary hit in pixels, from this frame to the previous
// one, of g, its G-buffer position (raytrace.comp), and body_motion, the
// motion of its point of its body (gbuffer_motion); and its depth, 0 at the
// near plane and 1 at the far plane (the sky at 1)
void PrimaryMotionDepth(vec4 g, vec3 body_motion, ivec2 size, out vec2 motion,
                        out float depth) {
  int id = int(round(g.w));
  vec4 point = id == -1 ? vec4(g.xyz, 0.0) : vec4(g.xyz, 1.0);
  vec4 previous_point = point;
  if(id >= 0) {
    vec4 body = instances[id].world_to_body * point;
    body.xyz -= body_motion;
    previous_point = instances[id].previous_body_to_world * body;
  }
  vec2 window, previous_window;
  bool visible = Project(u.view_projection, point, size, window) &&
                 Project(u.previous_view_projection, previous_point, size,
                         previous_window);
  motion = visible ? previous_window - window : vec2(0.0);

  depth = 1.0;
  if(id != -1) {
    vec4 clip = u.view_projection * point;
    depth = clip.w > 1e-6 ? clamp(clip.z / clip.w, 0.0, 1.0) : 1.0;
  }
}
