#version 450
#extension GL_GOOGLE_include_directive : require

// the length of each line of sight in a liquid, at half the resolution of
// the scene, summed over its particles by additive blending (liquid_thickness.vert, fluid_depth.vert compiled
// with THICKNESS, draws the square of each particle). The liquid is the
// SPH estimate of the field that is 1 in the liquid and 0 outside,
//   c(x) = sum_j V_j W(x - x_j),
// with the volume V_j of each particle and a Gaussian kernel W of standard
// deviation sigma (normalised: its integral over space is 1); the length of
// a line in the liquid is the integral of c along it, of which particle j's
// share is
//   V_j / (2 pi sigma^2) exp(-d^2 / (2 sigma^2)) [Phi(b) - Phi(a)],
// d the distance of the line from x_j, Phi the standard normal
// distribution and a, b the ends of the line, in sigma, from the point
// nearest x_j. The volume of a particle is that of its sphere of radius
// r (Simulation's AddParticles: r = s (3 / (4 pi))^(1/3) of the spacing
// s), and sigma = r, at which the sum varies across a lattice of spacing s
// by about exp(-2 pi^2 sigma^2 / s^2) = 5e-4 of its mean (the Fourier
// coefficient of the lattice's frequency), where the chords of the
// spheres themselves (W. J. van der Laan, S. Green and M. Sainz, Screen
// space fluid rendering with curvature flow, I3D 2009) vary by their
// length. Each line ends where the opaque scene does (liquid_copy.frag)
// and on the section's plane.

layout(location = 0) in vec3 world_position;
layout(location = 1) flat in vec3 center;

layout(location = 0) out vec4 out_thickness;

layout(binding = 1) uniform sampler2D scene_distance;
#define FLUID_BINDING 0
#include "fluid_common.glsl"

// the error function, to 1.5e-7 (M. Abramowitz and I. A. Stegun, Handbook
// of Mathematical Functions, 1964, equation 7.1.26)
float Erf(float x) {
  float t = 1.0 / (1.0 + 0.3275911 * abs(x));
  float y = 1.0 - t * (0.254829592 + t * (-0.284496736 + t * (1.421413741 +
                   t * (-1.453152027 + t * 1.061405429)))) * exp(-x * x);
  return x < 0.0 ? -y : y;
}

void main() {
  vec3 o = fluid.camera_position.xyz;
  vec3 d = normalize(world_position - o);
  float r = fluid.particles.x;
  float sigma = r;
  // the point of the line nearest the particle, and the distance
  float tc = dot(center - o, d);
  float d2 = max(dot(center - o, center - o) - tc * tc, 0.0);
  if(d2 > 9.0 * sigma * sigma) {
    discard;
  }
  float t0 = 0.0;
  // drawn at half the resolution of the scene: the distance at the middle
  // of the pixel's four
  ivec2 full = textureSize(scene_distance, 0);
  ivec2 at = min(ivec2(gl_FragCoord.xy * 2.0), full - 1);
  float t1 = texelFetch(scene_distance, at, 0).r;
  if(!FluidKeptSpan(o, d, t0, t1)) {
    discard;
  }
  float volume = 4.0 / 3.0 * 3.14159265 * r * r * r;
  float across = volume / (2.0 * 3.14159265 * sigma * sigma) *
                 exp(-d2 / (2.0 * sigma * sigma));
  // Phi(b) - Phi(a) = (erf(b / sqrt 2) - erf(a / sqrt 2)) / 2
  float scale = 1.0 / (sqrt(2.0) * sigma);
  float along = 0.5 * (Erf((t1 - tc) * scale) - Erf((t0 - tc) * scale));
  out_thickness = vec4(across * along, 0.0, 0.0, 0.0);
}
