#include "shift/core/force_module/tire/conform.h"

#include "shift/core/exception.h"

void shift::core::force_module::tire::Conform::DeclareParameters() {
  DeclareParameter("geometry", &geometry,
                   "the name of the wheel body's mesh geometry drawn "
                   "conforming to the ground (default: all its meshes)",
                   false);
  DeclareParameter("rim_radius", &rim_radius,
                   "the radius (m) inside which the mesh does not deform: "
                   "the rim's; the sidewall blends from it to the tread "
                   "(default 0: 0.6 of the unloaded radius, a typical "
                   "aspect for car and light truck tires)",
                   false);
  DeclareParameter("bead_margin", &bead_margin,
                   "the margin (m) past rim_radius that does not deform "
                   "either, the rim's flange and the tire's bead: the "
                   "sidewall blends from rim_radius + bead_margin (default "
                   "0)",
                   false);
  DeclareParameter("bulge", &bulge,
                   "the sidewalls' bulge, of the tread's radial deflection "
                   "(default 0.25)",
                   false);
  DeclareParameter("nodes", &nodes,
                   "the nodes around the wheel that carry the deformation "
                   "(default 96)",
                   false);
}

void shift::core::force_module::tire::Conform::Prepare(
  const std::string& owner) const {
  if(rim_radius < 0.0 || bead_margin < 0.0 || bulge < 0.0 || nodes < 8) {
    throw shift::core::Exception(
      owner + ": conform needs rim_radius >= 0, bead_margin >= 0, bulge >= 0 "
              "and nodes >= 8");
  }
}
