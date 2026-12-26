#ifndef SHIFT_GUI_LAMP_SHADOW_H_
#define SHIFT_GUI_LAMP_SHADOW_H_

#include "ksl/vec3.h"

namespace shift {
namespace gui {

/*!
@brief The shadows of the lamps of a model in the raster view

The raster view has no shadow rays, so that a lamp lit every face turned
toward it, through whatever stands between: a stop lamp 5 cm under a spare
tyre lit the tread on the far side of the tyre. Each lamp given a shadow
draws the depth of what is around it on the six faces of a cube about it
(a cube shadow map, Gerasimov, Omnidirectional Shadow Mapping, GPU Gems,
2004), one square of side kLampShadowSide of an atlas for each face, a row
of six for each lamp; a fragment is lit by the lamp where it is no farther
from it than the depth drawn there (lights.glsl, LampShadow). The faces are
the cube's about the world axes: face 2 k + 0 looks along +e_k, 2 k + 1
along -e_k, its u along e_(k+1) and its v along e_(k+2) (indices modulo 3),
so that the shader finds a point's face and place without matrices.

The ray traced view finds the shadows of the lamps with its shadow rays and
uses none of these.
*/
class LampShadow {
public:
  /*! lamps given a shadow at a time, the brightest at the camera */
  static constexpr int kSlots = 4;
  /*! texels along the side of a face */
  static constexpr int kSide = 512;
  /*! m, the nearest depth drawn: what is nearer to a lamp than this (its
   * housing, its lens) casts no shadow */
  static constexpr float kNear = 0.03f;
  /*! m, the farthest depth drawn: past it a lamp lights unshadowed */
  static constexpr float kFarthest = 40.f;
  /*! m, how far from a lamp the scenery (placed instances) casts its
   * shadow; the bodies cast theirs as far as its depth is drawn. Cut-out
   * meshes (foliage) cast none, which would be the shadows of their whole
   * cards, nor do terrains, particles, CAD geometry and what lets light
   * through */
  static constexpr float kSceneryReach = 15.f;
  /*! m, how far the level of detail of a body's mesh that casts the
   * shadows may stray from the mesh (the scenery's casts them with its
   * coarsest) */
  static constexpr float kBodyError = 0.04f;
  /*! the light (as the shader's factor times pi Kd intensity) below which a
   * lamp's light is not shadowed: it reaches as far as it is above it */
  static constexpr float kLevel = 0.01f;

  /*! \brief the face of the cube about a lamp that the offset d from the
   * lamp falls in */
  static int Face(const ksl_vec3f_t& d);

  /*! \brief the matrix, column major as GLSL takes it, from world
   * coordinates to the clip coordinates of face face of the cube about
   * light, its depth near to far: in [0, 1] if zero_to_one (Vulkan), else in
   * [-1, 1] (OpenGL) */
  static void Clip(int face, const ksl_vec3f_t& light, float near, float far,
                   bool zero_to_one, float out[16]);

  /*! \brief where the offset d from a lamp falls: its face, u and v across
   * the face in [0, 1] and the depth drawn for it, in [0, 1], as the shader
   * finds them */
  static void Project(const ksl_vec3f_t& d, float near, float far, int& face,
                      float& u, float& v, float& depth);

  /*! \brief the distance along a face's axis of a depth drawn */
  static float Distance(float depth, float near, float far);

  /*! \brief how far a light of peak pi Kd intensity, attenuated by
   * attenuation (c, l, q), lights more than kLevel, at most kFarthest */
  static float Reach(float peak, const float attenuation[3]);
};

} // namespace gui
} // namespace shift

#endif // SHIFT_GUI_LAMP_SHADOW_H_
