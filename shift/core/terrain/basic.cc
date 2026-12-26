#include "shift/core/terrain/basic.h"

#include <algorithm>
#include <cmath>
#include <functional>

#include "ksl/vec3.h"
#include "shift/core/body/base.h"
#include "shift/core/context.h"
#include "shift/core/exception.h"
#include "shift/core/factory.h"
#include "shift/core/frame.h"
#include "shift/core/log.h"
#include "shift/core/terrain/tiff.h"
#include "shift/core/utility.h"

bool shift::core::terrain::Basic::registered_ =
  shift::core::Factory<shift::core::terrain::Base>::get()->RegisterModule(
    "basic", shift::core::terrain::Basic::Create);

std::unique_ptr<shift::core::terrain::Basic> shift::core::terrain::Basic::Create() {
  return std::make_unique<shift::core::terrain::Basic>();
}

void shift::core::terrain::Basic::DeclareParameters() {
  shift::core::terrain::Base::DeclareParameters();
  DeclareParameter("texture_filename", &texture_filename_,
               "image drawn on the terrain: a file next to the model or in "
               "an include directory, or a texture built into the viewer, "
               "e.g. qrc:/textures/asphalt.jpg; optional",
               false);
  DeclareParameter("x_scale", &x_scale_,
               "spacing of the elevation map samples along x (m), defaults "
               "to 1 m if not specified",
               false);
  DeclareParameter("y_scale", &y_scale_,
               "spacing of the elevation map samples along y (m), defaults "
               "to 1 m if not specified",
               false);
  DeclareParameter("z_scale", &z_scale_,
               "factor of the elevation map samples (m), after integer "
               "samples are normalized to 0..1; defaults to 1",
               false);
  DeclareParameter("texture_scale", &texture_scale_,
               "size of one tile of the texture image (m), defaults to 1",
               false);
  DeclareParameter("normal_map_filename", &normal_map_filename_,
               "path to a tangent space normal map of the texture (as a "
               "bump map: it changes how light falls on the surface, not "
               "its shape), tiled like the texture: a file, or a built-in "
               "texture such as qrc:/textures/asphalt_normal.jpg; optional",
               false);
  DeclareParameter("normal_scale", &normal_scale_,
               "strength of the normal map: its slopes are multiplied by "
               "this factor; defaults to 1",
               false);
  DeclareParameter("texture_variation", &texture_variation_,
               "break up the repetition of the texture in the viewer: tiles "
               "shifted by random amounts in patches, and the brightness "
               "varied over tens of meters; defaults to false",
               false);
  DeclareParameter("surfaces", &surfaces_,
               "other textures drawn over the terrain's in patches, at most "
               "2, each with \"texture_filename\", \"coverage\" and "
               "\"patch_size\" (see terrain::SurfaceTexture); optional",
               false);
  DeclareParameter(
    "coordinate_type", &coordinate_type_,
    "specify coordinate convention to be used in model: acceptable values are "
    "\"sae\" and \"iso\". The \"sae\" coordinate convention has positive z "
    "pointing down, which is commonly used for space craft, robotics and "
    "vehicle dynamics applications. The \"iso\" coordinate convention has "
    "positive z pointing up; defaults to \"sae\" if not specified", false,
                   {"sae", "iso"});
  DeclareParameter(
    "interpolation_type", &interpolation_type_,
    "specify method to interpolate between control points: acceptable values "
    "are \"bilinear\" and \"bicubic\"; \"bilinear\" sampling is faster, but is "
    "only C0 continuous. \"bicubic\" sampling is C2 continuous but slower to "
    "compute. defaults to \"bicubic\" if not specified.", false,
                   {"bilinear", "bicubic"});
  DeclareParameter("soil", &soil_,
                   "the soil of the terrain (see force_module::Soil), for the "
                   "models that act on soil; optional",
                   false);
  DeclareParameter("soil_map", &soil_map_,
                   "soils by area from an integer TIFF: \"filename\", "
                   "\"x_scale\", \"y_scale\" and \"soils\", each a soil "
                   "with the \"value\" of the samples that select it "
                   "(see terrain::SoilMap); optional",
                   false);
  DeclareParameter("material_map", &material_map_,
                   "surface materials by area from an integer TIFF: "
                   "\"filename\", \"x_scale\", \"y_scale\", "
                   "\"blend_width\" and \"materials\", each the name of a "
                   "surface material with the \"value\" of the samples that "
                   "select it, and an aerial \"image\" (see "
                   "terrain::MaterialMap); in place of a soil_map; optional",
                   false);
  DeclareParameter("surface_material", &surface_material_name_,
                   "the name of a surface material (\"surface_materials\" at "
                   "the root of the model file) that covers the terrain "
                   "where its material_map gives none, or the whole terrain "
                   "without one: the ground the dust and the sound of the "
                   "tires take; the terrain keeps its own texture and soil; "
                   "optional",
                   false);
}

void shift::core::terrain::Base::Load() {}

void shift::core::terrain::Base::Connect() {}

std::string shift::core::terrain::Basic::FindFile(const std::string& name) const {
  if(shift::core::utility::IsResourcePath(name)) {
    return name;
  }
  const std::string file = context_->FindFile(name, get_source());
  if(!file.empty()) {
    return file;
  }
  throw shift::core::Exception("Terrain " + get_name() + ": file " + name +
                               " not found");
}

void shift::core::terrain::Basic::Load() {
  const std::string prefix = "Terrain " + get_name() + ": ";
  if(coordinate_type_ != "sae" && coordinate_type_ != "iso") {
    throw shift::core::Exception(prefix + "coordinate_type must be \"sae\" "
                                 "or \"iso\", not \"" + coordinate_type_ + "\"");
  }
  if(interpolation_type_ != "bilinear" && interpolation_type_ != "bicubic") {
    throw shift::core::Exception(prefix + "interpolation_type must be "
                                 "\"bilinear\" or \"bicubic\", not \"" +
                                 interpolation_type_ + "\"");
  }
  if(!(x_scale_ > 0.0) || !(y_scale_ > 0.0)) {
    throw shift::core::Exception(prefix + "x_scale and y_scale must be positive");
  }
  bicubic_ = interpolation_type_ == "bicubic";
  const bool sae = coordinate_type_ == "sae";
  /* a region: the terrain that holds it, loaded first; its surface and
  soils are the region's, which an Scm caches as it loads */
  parent_basic_ = dynamic_cast<const Basic*>(get_parent_terrain());
  levels_.assign(1, TileGrid<double>());
  nx_ = ny_ = 0;
  if(filename_.empty()) {
    if(requires_elevation_map() && !parent_basic_) {
      throw shift::core::Exception(prefix + "needs filename, the elevation "
                                            "map");
    }
  } else {
    const std::string path = FindFile(filename_);
    TiffReader reader;
    std::string error;
    if(!reader.Open(path, error)) {
      throw shift::core::Exception(prefix + path + ": " + error);
    }
    /* integer samples normalized to 0..1, then to z (down) on the x, y
    grid of the terrain frame; only the tiles with samples are stored */
    auto read_level = [&](TileGrid<double>& grid) {
      const double range =
        reader.is_float() ? 1.0 : std::ldexp(1.0, reader.get_bits()) - 1.0;
      grid.Reset(sae ? reader.get_width() : reader.get_height(),
                 sae ? reader.get_height() : reader.get_width());
      const bool read = reader.ForEachBlock(
        [&](long column0, long row0, long width, long height,
            const std::vector<double>& samples) {
          for(long r = 0; r < height; r++) {
            for(long c = 0; c < width; c++) {
              const double sample = samples[size_t(r) * size_t(width) + c];
              if(std::isnan(sample)) {
                continue; // missing
              }
              const double value = z_scale_ * sample / range;
              const long row = row0 + r, column = column0 + c;
              const long i = sae ? column : row; // along x
              const long j = sae ? row : column; // along y
              grid.Set(i, j, sae ? value : -value);
            }
          }
        },
        error);
      if(!read) {
        throw shift::core::Exception(prefix + path + ": " + error);
      }
    };
    read_level(levels_[0]);
    nx_ = levels_[0].get_nx();
    ny_ = levels_[0].get_ny();
    if(levels_[0].StoredTiles() == 0) {
      throw shift::core::Exception(prefix + path + " has no samples");
    }
    /* the coarser levels: the reduced resolution images that follow */
    while(reader.NextReducedImage(error)) {
      levels_.emplace_back();
      read_level(levels_.back());
    }
    if(!error.empty()) {
      throw shift::core::Exception(prefix + path + ": level " +
                                   std::to_string(levels_.size()) + ": " +
                                   error);
    }
    /* empty coarsest levels add nothing */
    while(levels_.size() > 1 && levels_.back().StoredTiles() == 0) {
      levels_.pop_back();
    }
    if(bicubic_) {
      for(TileGrid<double>& level : levels_) {
        SolveControlPoints(level);
      }
    }
    for(int l = int(levels_.size()) - 2; l >= 0; l--) {
      FillFromCoarser(l);
    }
  }
  /* the soils: the terrain's own first, then those of the map; a region's are
  those of the terrain that holds it, changed by its own soil */
  soils_.clear();
  base_soil_ = -1;
  if(parent_basic_ && parent_basic_->soils_.empty()) {
    /* a region of ground without soil, e.g. rigid ground: its own */
    if(soil_map_.is_given() || material_map_.is_given()) {
      throw shift::core::Exception(prefix + "a region takes the soil and "
                                            "material maps of the terrain "
                                            "that holds it");
    }
    if(soil_.is_given()) {
      soils_.push_back(
        soil_.Resolve("Terrain " + get_name(), requires_bekker()));
      base_soil_ = 0;
    }
  } else if(parent_basic_) {
    if(soil_map_.is_given() || material_map_.is_given()) {
      throw shift::core::Exception(prefix + "a region takes the soil and "
                                            "material maps of the terrain "
                                            "that holds it");
    }
    soils_ = parent_basic_->soils_;
    base_soil_ = parent_basic_->base_soil_;
    if(soil_.is_given()) {
      for(auto& soil : soils_) {
        soil_.Override(soil, "Terrain " + get_name());
      }
    }
  } else if(soil_.is_given()) {
    soils_.push_back(soil_.Resolve("Terrain " + get_name(), requires_bekker()));
    base_soil_ = 0;
  }
  if(soil_map_.is_given() && material_map_.is_given()) {
    throw shift::core::Exception(prefix + "give a soil_map or a material_map, "
                                          "not both");
  }
  surface_material_ = nullptr;
  if(!surface_material_name_.empty()) {
    std::string names;
    for(const environment::SurfaceMaterial* m :
        context_->get_surface_materials()) {
      if(m->get_name() == surface_material_name_) {
        surface_material_ = m;
      }
      names += (names.empty() ? "" : ", ") + m->get_name();
    }
    if(!surface_material_) {
      throw shift::core::Exception(
        prefix + "surface_material: no surface material named '" +
        surface_material_name_ + "' (the surface materials: " +
        (names.empty() ? std::string("none") : names) + ")");
    }
  }
  if(material_map_.is_given() && !parent_basic_) {
    material_map_.Load(FindFile(material_map_.get_filename()), sae,
                       context_->get_surface_materials(), base_soil_,
                       requires_bekker(), "Terrain " + get_name(), soils_);
    const MapImage& image = material_map_.get_image();
    if(image.is_given()) {
      if(!(image.get_x_scale() > 0.0) || !(image.get_y_scale() > 0.0)) {
        throw shift::core::Exception(prefix + "material_map: image: x_scale "
                                              "and y_scale must be positive");
      }
      material_map_.set_image_path(FindFile(image.get_filename()), sae);
      if(image.has_heights()) {
        if(!(image.get_height_scale() > 0.0)) {
          throw shift::core::Exception(prefix + "material_map: image: "
                                                "height_scale must be "
                                                "positive");
        }
        material_map_.set_image_height_path(
          FindFile(image.get_height_filename()));
      }
    }
  }
  if(soil_map_.is_given() && !parent_basic_) {
    soil_map_.Load(FindFile(soil_map_.get_filename()), sae, base_soil_,
                   "Terrain " + get_name(), soils_);
  }
  /* the texture only changes the look: draw without it if it is missing */
  texture_path_.clear();
  if(!texture_filename_.empty()) {
    try {
      texture_path_ = FindFile(texture_filename_);
    } catch(const shift::core::Exception& e) {
      SHIFT_WARNING(std::string(e.what()) + "; drawn without a texture");
    }
  }
  normal_map_path_.clear();
  if(!normal_map_filename_.empty()) {
    try {
      normal_map_path_ = FindFile(normal_map_filename_);
    } catch(const shift::core::Exception& e) {
      SHIFT_WARNING(std::string(e.what()) + "; drawn without a normal map");
    }
  }
  /* the surfaces, like the texture, only change the look */
  const std::string owner = "Terrain " + get_name();
  if(int(surfaces_.get_data().size()) > kMaxSurfaces) {
    throw shift::core::Exception(owner + ": at most " +
                                 std::to_string(kMaxSurfaces) +
                                 " surfaces can be drawn");
  }
  surface_list_.clear();
  for(auto& surface : surfaces_.get_data()) {
    surface->Check(owner);
    std::string texture, normal_map;
    try {
      texture = FindFile(surface->get_texture_filename());
      if(!surface->get_normal_map_filename().empty()) {
        normal_map = FindFile(surface->get_normal_map_filename());
      }
    } catch(const shift::core::Exception& e) {
      SHIFT_WARNING(std::string(e.what()) + "; drawn without it");
    }
    surface->set_paths(texture, normal_map);
    surface_list_.push_back(surface.get());
  }
}

void shift::core::terrain::Basic::Connect() {
  const std::string prefix = "Terrain " + get_name() + ": ";
  parent_basic_ = nullptr;
  if(get_parent_terrain()) {
    /* a region: the frame of the terrain that holds it, connected first */
    parent_basic_ = dynamic_cast<const Basic*>(get_parent_terrain());
    if(!parent_basic_) {
      throw shift::core::Exception(prefix + "a region of a terrain of type "
                                            "\"basic\", \"scm\" or \"sph\" "
                                            "only");
    }
    if(!parent_.empty()) {
      throw shift::core::Exception(prefix + "a region takes the frame of the "
                                            "terrain that holds it: no parent");
    }
    frame_ = parent_basic_->frame_;
    return;
  }
  /* parent: [["fixed"], "frame"] or [["fixed"], ["frame"]] */
  std::string frame_name = "origin";
  if(parent_.size() >= 2 && !parent_[1].empty()) {
    frame_name = parent_[1][0];
  }
  frame_ = nullptr;
  for(auto& frame : context_->get_fixed_body()->get_frames()) {
    if(frame->get_name() == frame_name || (frame_name == "origin" && frame->is_origin())) {
      frame_ = frame.get();
    }
  }
  if(!frame_) {
    throw shift::core::Exception(prefix + "frame " + frame_name +
                                 " not found on the fixed body");
  }
}

const ksl_SE3_t& shift::core::terrain::Basic::get_pose() const {
  return context_->get_dhva().d[frame_->get_index()];
}

double shift::core::terrain::Basic::get_x_extent() const {
  double extent = 0.0;
  for(size_t l = 0; l < levels_.size() && nx_ > 0; l++) {
    extent = std::max(extent, double(levels_[l].get_nx() - 1) *
                                std::ldexp(x_scale_, int(l)));
  }
  return extent;
}

double shift::core::terrain::Basic::get_y_extent() const {
  double extent = 0.0;
  for(size_t l = 0; l < levels_.size() && nx_ > 0; l++) {
    extent = std::max(extent, double(levels_[l].get_ny() - 1) *
                                std::ldexp(y_scale_, int(l)));
  }
  return extent;
}

void shift::core::terrain::Basic::GetSampleBounds(double& x0, double& y0,
                                                  double& x1,
                                                  double& y1) const {
  x0 = y0 = x1 = y1 = 0.0;
  if(nx_ == 0) {
    return;
  }
  const TileGrid<double>& grid = levels_[0];
  long tx0 = grid.get_tiles_x(), ty0 = grid.get_tiles_y(), tx1 = -1, ty1 = -1;
  for(long ty = 0; ty < grid.get_tiles_y(); ty++) {
    for(long tx = 0; tx < grid.get_tiles_x(); tx++) {
      if(!grid.Tile(tx, ty).empty()) {
        tx0 = std::min(tx0, tx);
        ty0 = std::min(ty0, ty);
        tx1 = std::max(tx1, tx);
        ty1 = std::max(ty1, ty);
      }
    }
  }
  if(tx1 < 0) {
    return;
  }
  const long size = TileGrid<double>::kSize;
  x0 = double(tx0 * size) * x_scale_;
  y0 = double(ty0 * size) * y_scale_;
  x1 = double(std::min((tx1 + 1) * size, nx_) - 1) * x_scale_;
  y1 = double(std::min((ty1 + 1) * size, ny_) - 1) * y_scale_;
}

/*!
The bicubic surface at sample k of a row is (c[k - 1] + 4 c[k] + c[k + 1]) / 6,
from the basis of LocalZ at s = 0. Beyond the map the control points are
extrapolated linearly, c[-1] = 2 c[0] - c[1] and c[n] = 2 c[n - 1] - c[n - 2]
(see ControlZ): the natural end condition, a second derivative of zero at the
edges, under which the surface at the first and last samples is c[0] and
c[n - 1]. Setting the surface to the samples z[k] gives the tridiagonal system

  c[0] = z[0],  (c[k - 1] + 4 c[k] + c[k + 1]) / 6 = z[k],  c[n - 1] = z[n - 1]

diagonally dominant, solved by the Thomas algorithm along each row and then
along each column, since the surface is a tensor product. Samples on a plane
give control points on the same plane, so a plane is reproduced exactly.
*/
void shift::core::terrain::Basic::SolveControlPoints(TileGrid<double>& grid) {
  const long nx = grid.get_nx(), ny = grid.get_ny();
  /* c holds the samples of a run, and is solved for its control points */
  std::vector<double> c, upper, right;
  auto solve = [&]() {
    const long n = long(c.size());
    if(n < 3) {
      return; // c = z
    }
    /* the interior rows times 6, [1 4 1], with c[0] and c[n - 1] known:
    forward elimination of k = 1 .. n - 2, then back substitution */
    upper.assign(size_t(n), 0.0);
    right.assign(size_t(n), 0.0);
    right[0] = c[0];
    for(long k = 1; k <= n - 2; k++) {
      const double denominator = 4.0 - upper[k - 1];
      upper[k] = 1.0 / denominator;
      right[k] = (6.0 * c[k] - right[k - 1]) / denominator;
    }
    /* the last interior row also has c[n - 1] on its right */
    for(long k = n - 2; k >= 1; k--) {
      const double next = c[k + 1];
      c[k] = right[k] - upper[k] * next;
    }
  };
  /* each run of samples along the line of n points at(k), k = 0 .. n - 1,
  solved and stored; tiles that are not stored are skipped whole */
  auto lines = [&](long n, const std::function<bool(long)>& stored,
                   const std::function<double&(long)>& at) {
    long k = 0;
    while(k < n) {
      if(!stored(k)) {
        k = ((k >> TileGrid<double>::kBits) + 1) << TileGrid<double>::kBits;
        continue;
      }
      if(std::isnan(at(k))) {
        k++;
        continue;
      }
      const long start = k;
      c.clear();
      while(k < n && stored(k) && !std::isnan(at(k))) {
        c.push_back(at(k));
        k++;
      }
      solve();
      for(long m = 0; m < long(c.size()); m++) {
        at(start + m) = c[size_t(m)];
      }
    }
  };
  auto ref = [&grid](long i, long j) -> double& {
    return grid.Tile(i >> TileGrid<double>::kBits,
                     j >> TileGrid<double>::kBits)
      [size_t(((j & TileGrid<double>::kMask) << TileGrid<double>::kBits) |
              (i & TileGrid<double>::kMask))];
  };
  for(long j = 0; j < ny; j++) {
    lines(
      nx,
      [&](long i) {
        return !grid.Tile(i >> TileGrid<double>::kBits,
                          j >> TileGrid<double>::kBits)
                  .empty();
      },
      [&](long i) -> double& { return ref(i, j); });
  }
  for(long i = 0; i < nx; i++) {
    lines(
      ny,
      [&](long j) {
        return !grid.Tile(i >> TileGrid<double>::kBits,
                          j >> TileGrid<double>::kBits)
                  .empty();
      },
      [&](long j) -> double& { return ref(i, j); });
  }
}

/*!
Bilinear: the sample, clamped to the map. Bicubic: the control point, and
beyond the map one control point more along each axis, extrapolated linearly
from the two at the edge, which is held further out, so that beyond the map the
surface continues along its slope at the edge for about a cell and then levels
off.
*/
double shift::core::terrain::Basic::ControlZ(int l, long i, long j) const {
  const TileGrid<double>& c = levels_[size_t(l)];
  const long nx = c.get_nx(), ny = c.get_ny();
  if(!bicubic_) {
    i = std::clamp(i, 0L, nx - 1);
    j = std::clamp(j, 0L, ny - 1);
    return c.At(i, j);
  }
  /* the indices and weights of the control points of the map that give
  index k along an axis of n */
  auto along = [](long k, long n, long index[2], double weight[2]) {
    if(n < 2 || (k >= 0 && k < n)) {
      index[0] = index[1] = std::clamp(k, 0L, n - 1);
      weight[0] = 1.0;
      weight[1] = 0.0;
    } else if(k < 0) {
      index[0] = 0;
      index[1] = 1;
      weight[0] = 2.0;
      weight[1] = -1.0;
    } else {
      index[0] = n - 1;
      index[1] = n - 2;
      weight[0] = 2.0;
      weight[1] = -1.0;
    }
  };
  long ii[2], jj[2];
  double wi[2], wj[2];
  along(i, nx, ii, wi);
  along(j, ny, jj, wj);
  double z = 0.0;
  for(int b = 0; b < 2; b++) {
    for(int a = 0; a < 2; a++) {
      if(wi[a] != 0.0 && wj[b] != 0.0) {
        z += wi[a] * wj[b] * c.At(ii[a], jj[b]);
      }
    }
  }
  return z;
}

/*!
Control point k of the finer level is at control point k / 2 of the coarser,
or where that has none, of the subdivided points of the next coarser still.
The uniform cubic B-spline over control points c[a] at spacing h is the one
over c'[k] at spacing h / 2 with c'[2a] = (c[a - 1] + 6 c[a] + c[a + 1]) / 8
and c'[2a + 1] = (c[a] + c[a + 1]) / 2, along each axis of the tensor
product; the bilinear surface over samples c[a] is that over c'[2a] = c[a]
and c'[2a + 1] = (c[a] + c[a + 1]) / 2.
*/
double shift::core::terrain::Basic::Subdivided(int l, long i, long j) const {
  /* the control points of level l + 1 along an axis and their weights */
  auto taps = [this](long k, long index[3], double weight[3]) {
    const long a = k >> 1; // floor, k >= 0
    if((k & 1) == 0 && bicubic_) {
      index[0] = a - 1;
      index[1] = a;
      index[2] = a + 1;
      weight[0] = 0.125;
      weight[1] = 0.75;
      weight[2] = 0.125;
      return 3;
    }
    if((k & 1) == 0) {
      index[0] = a;
      weight[0] = 1.0;
      return 1;
    }
    index[0] = a;
    index[1] = a + 1;
    weight[0] = weight[1] = 0.5;
    return 2;
  };
  long ii[3], jj[3];
  double wi[3], wj[3];
  const int ni = taps(i, ii, wi), nj = taps(j, jj, wj);
  double z = 0.0;
  for(int b = 0; b < nj; b++) {
    for(int a = 0; a < ni; a++) {
      /* of level l + 1, or where it has none (a level left empty there)
      subdivided from the next */
      double c = ControlZ(l + 1, ii[a], jj[b]);
      if(std::isnan(c) && l + 2 < int(levels_.size())) {
        c = Subdivided(l + 1, ii[a], jj[b]);
      }
      if(std::isnan(c)) {
        return NAN;
      }
      z += wi[a] * wj[b] * c;
    }
  }
  return z;
}

void shift::core::terrain::Basic::FillFromCoarser(int l) {
  TileGrid<double>& grid = levels_[size_t(l)];
  const long nx = grid.get_nx(), ny = grid.get_ny();
  const long reach = bicubic_ ? 3 : 1;
  const long size = TileGrid<double>::kSize;
  /* the control points missing within reach of one there is, about each
  tile stored: found first, then filled, so that those filled do not reach
  further */
  std::vector<std::pair<long, long>> missing;
  std::vector<uint8_t> have, near;
  for(long ty = 0; ty < grid.get_tiles_y(); ty++) {
    for(long tx = 0; tx < grid.get_tiles_x(); tx++) {
      if(grid.Tile(tx, ty).empty()) {
        continue;
      }
      /* the window of the tile and reach about it, and of reach more,
      whose control points there are */
      const long i0 = tx * size - reach, j0 = ty * size - reach;
      const long w = size + 2 * reach;
      const long outer = w + 2 * reach;
      have.assign(size_t(outer * outer), 0);
      for(long b = 0; b < outer; b++) {
        const long j = j0 - reach + b;
        for(long a = 0; a < outer; a++) {
          const long i = i0 - reach + a;
          if(i >= 0 && j >= 0 && i < nx && j < ny && grid.Has(i, j)) {
            have[size_t(b * outer + a)] = 1;
          }
        }
      }
      /* within reach of one, along rows and then columns */
      std::vector<uint8_t> rows(size_t(outer * w), 0);
      for(long b = 0; b < outer; b++) {
        for(long a = 0; a < w; a++) {
          uint8_t any = 0;
          for(long d = 0; d <= 2 * reach && !any; d++) {
            any = have[size_t(b * outer + a + d)];
          }
          rows[size_t(b * w + a)] = any;
        }
      }
      near.assign(size_t(w * w), 0);
      for(long b = 0; b < w; b++) {
        for(long a = 0; a < w; a++) {
          uint8_t any = 0;
          for(long d = 0; d <= 2 * reach && !any; d++) {
            any = rows[size_t((b + d) * w + a)];
          }
          near[size_t(b * w + a)] = any;
        }
      }
      for(long b = 0; b < w; b++) {
        const long j = j0 + b;
        for(long a = 0; a < w; a++) {
          const long i = i0 + a;
          if(near[size_t(b * w + a)] && i >= 0 && j >= 0 && i < nx &&
             j < ny && !have[size_t((b + reach) * outer + a + reach)]) {
            missing.emplace_back(i, j);
          }
        }
      }
    }
  }
  for(const auto& [i, j] : missing) {
    if(grid.Has(i, j)) {
      continue; // found from two tiles
    }
    const double z = Subdivided(l, i, j);
    if(!std::isnan(z)) {
      grid.Set(i, j, z);
    }
  }
}

double shift::core::terrain::Basic::LevelZ(int l, double x, double y,
                                           double& z_x, double& z_y) const {
  const TileGrid<double>& grid = levels_[size_t(l)];
  const double sx = std::ldexp(x_scale_, l), sy = std::ldexp(y_scale_, l);
  const double u = x / sx;
  const double v = y / sy;
  if(l + 1 < int(levels_.size()) &&
     !(u >= 0.0 && v >= 0.0 && u <= double(grid.get_nx() - 1) &&
       v <= double(grid.get_ny() - 1))) {
    return NAN; // beyond its image: a coarser level's
  }
  const long i = static_cast<long>(std::floor(u));
  const long j = static_cast<long>(std::floor(v));
  double z = CellZ(l, i, j, u - i, v - j, z_x, z_y);
  /* on the side of a cell that lacks control points: the end of the cell
  before it, the same where both have them */
  if(std::isnan(z) && u == double(i)) {
    z = CellZ(l, i - 1, j, 1.0, v - j, z_x, z_y);
  }
  if(std::isnan(z) && v == double(j)) {
    z = CellZ(l, i, j - 1, u - i, 1.0, z_x, z_y);
    if(std::isnan(z) && u == double(i)) {
      z = CellZ(l, i - 1, j - 1, 1.0, 1.0, z_x, z_y);
    }
  }
  return z;
}

double shift::core::terrain::Basic::CellZ(int l, long i, long j, double s,
                                          double t, double& z_x,
                                          double& z_y) const {
  const double sx = std::ldexp(x_scale_, l), sy = std::ldexp(y_scale_, l);
  if(!bicubic_) {
    const double z00 = ControlZ(l, i, j), z10 = ControlZ(l, i + 1, j);
    const double z01 = ControlZ(l, i, j + 1), z11 = ControlZ(l, i + 1, j + 1);
    z_x = ((z10 - z00) * (1.0 - t) + (z11 - z01) * t) / sx;
    z_y = ((z01 - z00) * (1.0 - s) + (z11 - z10) * s) / sy;
    return (z00 * (1.0 - s) + z10 * s) * (1.0 - t) +
           (z01 * (1.0 - s) + z11 * s) * t;
  }
  /* uniform cubic B-spline basis over control points i - 1 .. i + 2, and its
  derivative */
  auto basis = [](double a, double b[4], double db[4]) {
    const double a2 = a * a, a3 = a2 * a;
    b[0] = (1.0 - 3.0 * a + 3.0 * a2 - a3) / 6.0;
    b[1] = (4.0 - 6.0 * a2 + 3.0 * a3) / 6.0;
    b[2] = (1.0 + 3.0 * a + 3.0 * a2 - 3.0 * a3) / 6.0;
    b[3] = a3 / 6.0;
    db[0] = (-3.0 + 6.0 * a - 3.0 * a2) / 6.0;
    db[1] = (-12.0 * a + 9.0 * a2) / 6.0;
    db[2] = (3.0 + 6.0 * a - 9.0 * a2) / 6.0;
    db[3] = 3.0 * a2 / 6.0;
  };
  double bs[4], dbs[4], bt[4], dbt[4];
  basis(s, bs, dbs);
  basis(t, bt, dbt);
  double z = 0.0;
  z_x = z_y = 0.0;
  for(int b = 0; b < 4; b++) {
    for(int a = 0; a < 4; a++) {
      const double c = ControlZ(l, i - 1 + a, j - 1 + b);
      z += bs[a] * bt[b] * c;
      z_x += dbs[a] * bt[b] * c;
      z_y += bs[a] * dbt[b] * c;
    }
  }
  z_x /= sx;
  z_y /= sy;
  return z;
}

double shift::core::terrain::Basic::LocalZ(double x, double y, double& z_x,
                                           double& z_y) const {
  if(nx_ == 0) {
    if(parent_basic_) {
      return parent_basic_->LocalZ(x, y, z_x, z_y);
    }
    z_x = z_y = 0.0;
    return 0.0;
  }
  /* the finest level with the control points about x, y */
  double z = NAN;
  for(int l = 0; l < int(levels_.size()) && std::isnan(z); l++) {
    z = LevelZ(l, x, y, z_x, z_y);
  }
  return z;
}

bool shift::core::terrain::Basic::Query(const ksl_vec3_t& point,
                                        ksl_vec3_t& surface,
                                        ksl_vec3_t& normal) const {
  return QuerySurface(point, true, surface, normal);
}

bool shift::core::terrain::Basic::QueryUndisturbed(const ksl_vec3_t& point,
                                                   ksl_vec3_t& surface,
                                                   ksl_vec3_t& normal) const {
  return QuerySurface(point, false, surface, normal);
}

bool shift::core::terrain::Basic::QuerySurface(const ksl_vec3_t& point,
                                               bool deformed,
                                               ksl_vec3_t& surface,
                                               ksl_vec3_t& normal) const {
  if(!frame_ ||
     (nx_ == 0 && requires_elevation_map() && !parent_basic_)) {
    return false;
  }
  double x, y, z_point;
  ToLocal(point, x, y, z_point);
  if(const Base* region = RegionAt(x, y)) {
    const Basic* basic = dynamic_cast<const Basic*>(region);
    return basic ? basic->QuerySurface(point, deformed, surface, normal)
                 : region->Query(point, surface, normal);
  }
  const ksl_SE3_t& d = get_pose();
  double z_x, z_y;
  const double z_map =
    deformed ? SurfaceZ(x, y, z_x, z_y) : LocalZ(x, y, z_x, z_y);
  if(std::isnan(z_map)) {
    return false; // missing from the map
  }
  /* the pavement markers of the roads on it and their recesses, and their
  berms, up (-z) */
  double z = z_map;
  if(const MaterialMap* map = get_material_map(); map && map->has_markers()) {
    double h_x, h_y;
    const double h = map->MarkerHeight(x, y, h_x, h_y);
    if(h != 0.0) {
      z -= h;
      z_x -= h_x;
      z_y -= h_y;
    }
  }
  /* the solid is at z > z(x, y) (z down); into it, (-z_x, -z_y, 1) */
  const double length = std::sqrt(z_x * z_x + z_y * z_y + 1.0);
  const double local_normal[3] = {-z_x / length, -z_y / length, 1.0 / length};
  const double local_surface[3] = {x, y, z};
  for(int k = 0; k < 3; k++) {
    normal.at[k] = d.R.v0.at[k] * local_normal[0] +
                   d.R.v1.at[k] * local_normal[1] +
                   d.R.v2.at[k] * local_normal[2];
    surface.at[k] = d.t.at[k] + d.R.v0.at[k] * local_surface[0] +
                    d.R.v1.at[k] * local_surface[1] +
                    d.R.v2.at[k] * local_surface[2];
  }
  return true;
}

void shift::core::terrain::Basic::ToLocal(const ksl_vec3_t& point, double& x,
                                          double& y, double& z) const {
  /* R^T (p - t) */
  const ksl_SE3_t& d = get_pose();
  const ksl_vec3_t r = {{point.x - d.t.x, point.y - d.t.y, point.z - d.t.z}};
  x = ksl_dot_vv(&d.R.v0, &r);
  y = ksl_dot_vv(&d.R.v1, &r);
  z = ksl_dot_vv(&d.R.v2, &r);
}

int shift::core::terrain::Basic::LocalSoilIndex(double x, double y) const {
  /* a region's soils are its parent's, unless the parent has none */
  if(parent_basic_ && !parent_basic_->soils_.empty()) {
    return parent_basic_->LocalSoilIndex(x, y);
  }
  if(material_map_.is_given()) {
    return material_map_.SoilIndex(x, y);
  }
  return soil_map_.is_given() ? soil_map_.Index(x, y) : base_soil_;
}

const shift::core::force_module::SoilProperties*
shift::core::terrain::Basic::LocalSoil(double x, double y) const {
  const int index = LocalSoilIndex(x, y);
  return index >= 0 ? &soils_[index] : nullptr;
}

const shift::core::environment::SurfaceMaterial*
shift::core::terrain::Basic::SurfaceMaterialAt(const ksl_vec3_t& point) const {
  const environment::SurfaceMaterial* fallback =
    surface_material_
      ? surface_material_
      : (parent_basic_ ? parent_basic_->surface_material_ : nullptr);
  const MaterialMap* map = get_material_map();
  if(!frame_ || !map) {
    return frame_ ? fallback : nullptr;
  }
  double x, y, z;
  ToLocal(point, x, y, z);
  const int index = map->MaterialIndex(x, y);
  return index >= 0 ? map->get_materials()[size_t(index)] : fallback;
}

bool shift::core::terrain::Basic::FrictionAt(const ksl_vec3_t& point,
                                            double* sum,
                                            double* share) const {
  *sum = *share = 0.0;
  if(!frame_) {
    return false;
  }
  double x, y, z;
  ToLocal(point, x, y, z);
  if(const MaterialMap* map = get_material_map()) {
    if(map->MaterialIndex(x, y) >= 0) {
      return map->Friction(x, y, sum, share);
    }
  }
  const environment::SurfaceMaterial* material =
    surface_material_
      ? surface_material_
      : (parent_basic_ ? parent_basic_->surface_material_ : nullptr);
  if(material && material->get_friction() > 0.0) {
    *sum = material->get_friction();
    *share = 1.0;
    return true;
  }
  return false;
}

const std::string&
shift::core::terrain::Basic::SoilNameAt(const ksl_vec3_t& point) const {
  if(frame_) {
    double x, y, z;
    ToLocal(point, x, y, z);
    if(auto region = dynamic_cast<const Basic*>(RegionAt(x, y))) {
      const std::string& name = region->SoilNameAt(point);
      if(!name.empty()) {
        return name;
      }
    }
  }
  return get_soil_name();
}

const shift::core::force_module::SoilProperties*
shift::core::terrain::Basic::SoilAt(const ksl_vec3_t& point) const {
  if(!frame_) {
    return nullptr;
  }
  double x, y, z;
  ToLocal(point, x, y, z);
  if(const Base* region = RegionAt(x, y)) {
    return region->SoilAt(point);
  }
  return LocalSoil(x, y);
}
