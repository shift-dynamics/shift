#include "shift/core/environment/surface_material.h"

#include "shift/core/exception.h"

void shift::core::environment::SurfaceMaterial::DeclareParameters() {
  DeclareParameter("name", &name_,
                   "name of the material, by which material maps refer to it",
                   true);
  DeclareParameter("label", &label_,
                   "what the ground is, e.g. \"sand\", \"road\" or "
                   "\"grass\": the label cameras give its pixels; defaults to "
                   "the name",
                   false);
  DeclareParameter("texture_filename", &texture_filename_,
                   "image of the ground: a file next to the model or in an "
                   "include directory, or a built-in texture, e.g. "
                   "qrc:/textures/dry_sand.jpg; optional",
                   false);
  DeclareParameter("normal_map_filename", &normal_map_filename_,
                   "tangent space normal map of the texture, tiled like it; "
                   "optional",
                   false);
  DeclareParameter("roughness_map_filename", &roughness_map_filename_,
                   "roughness of the texture (its green channel, 0 to 1), "
                   "tiled like it; optional",
                   false);
  DeclareParameter("height_map_filename", &height_map_filename_,
                   "height of the texture (gray, light high), tiled like it: "
                   "where materials meet, the higher shows, as stones above "
                   "sand; optional",
                   false);
  DeclareParameter("height_scale", &height_scale_,
                   "depth of the relief of the height map (m), from its "
                   "lightest to its darkest: the viewer and the ray tracer "
                   "draw the texture sunk into the surface by up to this "
                   "much (parallax occlusion mapping), so that stones stand "
                   "out of the ground and hide what is behind them; defaults "
                   "to 0, flat",
                   false);
  DeclareParameter("texture_scale", &texture_scale_,
                   "size of one tile of the texture (m), defaults to 1",
                   false);
  DeclareParameter("normal_scale", &normal_scale_,
                   "strength of the normal map: its slopes are multiplied by "
                   "this factor; defaults to 1",
                   false);
  DeclareParameter("color", &color_,
                   "linear RGB factor of the texture (the color itself "
                   "without one); defaults to [1, 1, 1]",
                   false);
  DeclareParameter("roughness", &roughness_,
                   "factor of the roughness map, or the roughness without "
                   "one; defaults to 0.9",
                   false);
  DeclareParameter("soil", &soil_,
                   "the soil where the material lies (see force_module::Soil) "
                   "for the models that act on soil; optional, else the "
                   "terrain's",
                   false);
  DeclareParameter("silt", &silt_,
                   "silt content of the surface layer: the mass fraction "
                   "finer than 75 micrometres (0 to 1), the s of the U.S. "
                   "EPA's unpaved road dust (AP-42, 13.2.2), of which the "
                   "viewer's dust is made; defaults to 0, no dust",
                   false);
  DeclareParameter("clay", &clay_,
                   "clay content of the surface layer, mass fraction (0 to "
                   "1): the water its clay holds before the threshold of "
                   "the wind that lifts dust rises (Fecan et al. 1999); "
                   "defaults to 0",
                   false);
  DeclareParameter("bulk_density", &bulk_density_,
                   "density of the loose surface layer as it lies (kg/m^3), "
                   "of the soil and stones a tread throws; defaults to 1600",
                   false);
  DeclareParameter("loose_depth", &loose_depth_,
                   "depth of the loose layer on top that a tread throws (m); "
                   "defaults to 0, none",
                   false);
  DeclareParameter("particle_diameter", &particle_diameter_,
                   "median diameter of the erodible particles of the "
                   "surface layer (m), for the threshold friction velocity "
                   "of the wind that lifts them (Shao and Lu 2000); "
                   "defaults to 150e-6",
                   false);
  DeclareParameter("stones", &stones_,
                   "share of the surface covered by loose stones (0 to 1), "
                   "whose crunch the sound of the tires plays in place of "
                   "their rolling noise and squeal (sensor::TireSound); "
                   "defaults to 0",
                   false);
  DeclareParameter("moisture", &moisture_,
                   "water content of the ground by mass, kg of water per kg "
                   "of dry soil (gravimetric, 0 to 1): above what its clay "
                   "holds it binds the fine dust, which the air no longer "
                   "lifts, wets the treads that roll over it and darkens "
                   "the ground as the viewer draws it, over the share of "
                   "its pores the water beyond fills; defaults to 0, dry",
                   false);
  DeclareParameter("friction", &friction_,
                   "the tires' friction coefficient on this ground, in place "
                   "of their own: Iowa's friction_coefficient, Fiala's u_max "
                   "(u_min by the same ratio) and PAC2002's lateral peak "
                   "|PDY1| LMUY (LMUX and LMUY by the same ratio); blended "
                   "between the samples of a material map, so that it has "
                   "no step at the edge of a zone; defaults to 0, the "
                   "tires' own",
                   false);
  DeclareParameter("hex_tiling", &hex_tiling_,
                   "draw the textures hex-tiled, each hexagon of tiles turned "
                   "and shifted at random and blended preserving the "
                   "texture's contrast (Mikkelsen 2022, after Heitz and "
                   "Neyret 2018), so that no grid of repeats shows; defaults "
                   "to false",
                   false);
  DeclareParameter("variation", &variation_,
                   "the brightness, hue and fines varied over the ground "
                   "(see environment::GroundVariation); optional",
                   false);
  DeclareParameter("stones_layer", &stones_layer_,
                   "loose stones drawn over the texture (see "
                   "environment::GroundStones); optional",
                   false);
  DeclareParameter("marks", &marks_,
                   "the marks the tires leave (see environment::GroundMarks); "
                   "optional",
                   false);
  DeclareParameter("thrown_stones", &thrown_stones_,
                   "the stones the tires throw (see "
                   "environment::ThrownStones); optional",
                   false);
}

void shift::core::environment::SurfaceMaterial::Check() const {
  const std::string prefix = "surface material " + name_ + ": ";
  if(!(texture_scale_ > 0.0)) {
    throw shift::core::Exception(prefix + "texture_scale must be positive");
  }
  if(!(height_scale_ >= 0.0)) {
    throw shift::core::Exception(prefix + "height_scale must not be "
                                 "negative");
  }
  if(!(roughness_ >= 0.0 && roughness_ <= 1.0)) {
    throw shift::core::Exception(prefix + "roughness must be from 0 to 1");
  }
  if(!(friction_ >= 0.0)) {
    throw shift::core::Exception(prefix + "friction must not be negative");
  }
  if(!(moisture_ >= 0.0 && moisture_ <= 1.0)) {
    throw shift::core::Exception(prefix + "moisture must be from 0 to 1");
  }
  if(!(silt_ >= 0.0 && silt_ <= 1.0) || !(clay_ >= 0.0 && clay_ <= 1.0)) {
    throw shift::core::Exception(prefix + "silt and clay must be from 0 to 1");
  }
  if(!(bulk_density_ > 0.0) || !(particle_diameter_ > 0.0)) {
    throw shift::core::Exception(prefix + "bulk_density and "
                                 "particle_diameter must be positive");
  }
  if(!(stones_ >= 0.0 && stones_ <= 1.0)) {
    throw shift::core::Exception(prefix + "stones must be from 0 to 1");
  }
  if(!(loose_depth_ >= 0.0)) {
    throw shift::core::Exception(prefix + "loose_depth must not be "
                                 "negative");
  }
  variation_.Check("surface material " + name_);
  stones_layer_.Check("surface material " + name_);
  marks_.Check("surface material " + name_);
  thrown_stones_.Check("surface material " + name_);
  if(!(color_.x >= 0.0 && color_.y >= 0.0 && color_.z >= 0.0)) {
    throw shift::core::Exception(prefix + "color must not be negative");
  }
}
