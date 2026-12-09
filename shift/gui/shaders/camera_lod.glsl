// The level of detail of an instance that camera rays see, whether it is
// beyond the distance its scenery is drawn to, from the camera's position,
// and whether it is drawn at all; shared by raytrace.comp and
// rt_instances.comp, which builds the instances of the top level
// acceleration structure from them: the two must agree to the bit, which
// precise keeps the compilers from changing. The includer declares
// camera_lods[] (struct CameraLod) and visibility[] before it.

// the entry of camera_lods of the level that camera rays see: the coarsest
// whose max_pixels the bounding sphere (center, radius) of the instance is
// smaller than on the screen, as the rasterizer chooses it (LodLevel in
// viewport.cc); camera: x = the instance's first entry, y = its levels;
// lod_scale: the pixels across the screen of a sphere of radius 1 at
// distance 1 over the looseness of the tolerance (infinite for none)
int CameraEntry(vec4 sphere, ivec4 camera, vec3 eye, float lod_scale) {
  precise float distance = length(sphere.xyz - eye);
  // from the nearest point of the sphere, as LodPixels in viewport.cc
  precise float pixels = lod_scale * sphere.w /
                         max(distance - sphere.w, 1e-3 * sphere.w);
  int level = 0;
  for(int k = 1; k < camera.y; k++) {
    if(pixels < camera_lods[camera.x + k].max_pixels) {
      level = k;
    }
  }
  return camera.x + level;
}

// whether the instance is no nearer the camera than reach.x (none if 0), as
// the rasterizer leaves placed scenery out beyond its draw distance
bool OutOfReach(vec4 sphere, vec4 reach, vec3 eye) {
  precise float gap = length(sphere.xyz - eye) - sphere.w;
  return reach.x > 0.0 && gap >= reach.x;
}

// the share of the instance drawn, from 1 where it is nearer the camera
// than reach.x - reach.y to 0 at reach.x, so that placed scenery fades out
// at its draw distance rather than vanishing all at once (1 without)
float ReachFade(vec4 sphere, vec4 reach, vec3 eye) {
  if(reach.x <= 0.0 || reach.y <= 0.0) {
    return 1.0;
  }
  precise float gap = length(sphere.xyz - eye) - sphere.w;
  return clamp((reach.x - gap) / reach.y, 0.0, 1.0);
}

// whether the instance is drawn (is_instance_drawn in viewport.cc): its body
// shown, and its mesh (not a hidden terrain's), and of a flexible body the
// surface chosen. visibility[] holds 1 for each body shown, + 2 where it
// shows its mesh's surface, then 1 for each mesh and CAD geometry shown;
// owner: x = the body, y = the entry of the mesh, z = 1: a flexible body's
// mesh, drawn with its surface, 2: its CAD geometry, drawn without
bool Drawn(ivec4 owner) {
  uint body = visibility[owner.x];
  if((body & 1u) == 0u || (visibility[owner.y] & 1u) == 0u) {
    return false;
  }
  bool surface = (body & 2u) != 0u;
  return owner.z == 0 || (owner.z == 1) == surface;
}
