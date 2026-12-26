#include "shift/core/terrain/material_map.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>

#include "shift/core/environment/surface_material.h"
#include "shift/core/exception.h"
#include "shift/core/terrain/tiff.h"

void shift::core::terrain::MappedMaterial::DeclareParameters() {
  DeclareParameter("value", &value_,
                   "the value of the samples of the material map that select "
                   "this material",
                   true);
  DeclareParameter("material", &material_,
                   "the name of a surface material (\"surface_materials\" at "
                   "the root of the model file)",
                   true);
}

void shift::core::terrain::MapImage::DeclareParameters() {
  DeclareParameter("filename", &filename_,
                   "8 bit RGB or RGBA TIFF of the land, its reduced "
                   "resolution images its coarser levels: a file next to the "
                   "model or in an include directory",
                   true);
  DeclareParameter("x_scale", &x_scale_,
                   "spacing of the samples of its first image along x (m), "
                   "defaults to 1 m",
                   false);
  DeclareParameter("y_scale", &y_scale_,
                   "spacing of the samples of its first image along y (m), "
                   "defaults to 1 m",
                   false);
  DeclareParameter("height_filename", &height_filename_,
                   "8 bit single channel TIFF of the height of what the image "
                   "shows above the ground, laid out as the image and with its "
                   "levels, which the viewer draws in depth: a file next to "
                   "the model or in an include directory; optional",
                   false);
  DeclareParameter("height_scale", &height_scale_,
                   "the height (m) of a unit of height_filename, defaults to "
                   "0.1 m",
                   false);
}

void shift::core::terrain::MaterialMap::DeclareParameters() {
  DeclareParameter("filename", &filename_,
                   "single channel 8 or 16 bit integer TIFF whose samples "
                   "select the surface material of each area: a file next to "
                   "the model or in an include directory",
                   true);
  DeclareParameter("x_scale", &x_scale_,
                   "spacing of the samples along x (m), defaults to 1 m",
                   false);
  DeclareParameter("y_scale", &y_scale_,
                   "spacing of the samples along y (m), defaults to 1 m",
                   false);
  DeclareParameter("blend_width", &blend_width_,
                   "width (m) over which the viewer blends neighboring "
                   "materials, on either side of a boundary; defaults to 0.5",
                   false);
  DeclareParameter("materials", &materials_,
                   "the surface material of each value of the map, as "
                   "{\"value\": 1, \"material\": \"wet_sand\"}",
                   true);
  DeclareParameter("image", &image_,
                   "an aerial image the viewer draws over the materials, its "
                   "alpha the image's share: \"filename\", \"x_scale\", "
                   "\"y_scale\", and optionally \"height_filename\" and "
                   "\"height_scale\" (see terrain::MapImage); optional",
                   false);
  DeclareParameter("roads", &roads_,
                   "roads whose lane markings the viewer paints on the "
                   "terrain, each {\"points\": [x0, y0, x1, y1, ...], "
                   "\"width\": 6.8, \"center_color\": [r, g, b], "
                   "\"edge_color\": [r, g, b], \"center_line\": true, "
                   "\"marker_spacing\": 7.3, ...} (see terrain::Road); "
                   "optional",
                   false);
}

void shift::core::terrain::MaterialMap::Load(
  const std::string& path, bool sae,
  const std::vector<const environment::SurfaceMaterial*>& materials,
  int base_soil, bool bekker, const std::string& owner,
  std::vector<force_module::SoilProperties>& soils) {
  const std::string prefix = owner + ": material_map: ";
  if(!(x_scale_ > 0.0) || !(y_scale_ > 0.0) || !(blend_width_ >= 0.0)) {
    throw shift::core::Exception(prefix + "x_scale and y_scale must be "
                                          "positive, blend_width not negative");
  }
  TiffReader reader;
  std::string error;
  if(!reader.Open(path, error)) {
    throw shift::core::Exception(prefix + path + ": " + error);
  }
  if(reader.is_float() || reader.get_bits() > 16) {
    throw shift::core::Exception(prefix + path + ": the map must be 8 or 16 "
                                 "bit integer samples, each a material's "
                                 "value");
  }
  road_list_.clear();
  has_markers_ = false;
  for(auto& road : roads_.get_data()) {
    road->Validate(owner);
    road->PlaceMarkers();
    has_markers_ =
      has_markers_ || road->get_marker_count() > 0 || road->has_berms();
    road_list_.push_back(road.get());
  }
  /* the materials by value, each once in used_ with its soil */
  used_.clear();
  soil_.clear();
  has_friction_ = false;
  std::map<long, int> by_value;
  std::map<const environment::SurfaceMaterial*, int> index_of;
  for(auto& mapped : materials_.get_data()) {
    const long value = mapped->get_value();
    if(by_value.count(value)) {
      throw shift::core::Exception(prefix + "two materials have the value " +
                                   std::to_string(value));
    }
    const environment::SurfaceMaterial* material = nullptr;
    for(auto m : materials) {
      if(m->get_name() == mapped->get_material()) {
        material = m;
      }
    }
    if(!material) {
      throw shift::core::Exception(prefix + "no surface material named '" +
                                   mapped->get_material() + "'");
    }
    if(!index_of.count(material)) {
      if(int(used_.size()) == kMaxMaterials) {
        throw shift::core::Exception(prefix + "at most " +
                                     std::to_string(kMaxMaterials) +
                                     " materials");
      }
      index_of[material] = int(used_.size());
      used_.push_back(material);
      has_friction_ = has_friction_ || material->get_friction() > 0.0;
      int soil = base_soil;
      if(material->get_soil().is_given()) {
        soils.push_back(material->get_soil().Resolve(
          prefix + "material " + material->get_name(), bekker));
        soil = int(soils.size()) - 1;
      }
      soil_.push_back(soil);
    }
    by_value[value] = index_of[material];
  }
  /* the material of each sample, of the tiles of the map with samples */
  nx_ = sae ? reader.get_width() : reader.get_height();
  ny_ = sae ? reader.get_height() : reader.get_width();
  material_.Reset(nx_, ny_, kMissing);
  std::set<long> missing;
  const bool read = reader.ForEachBlock(
    [&](long column0, long row0, long width, long height,
        const std::vector<double>& samples) {
      for(long r = 0; r < height; r++) {
        for(long c = 0; c < width; c++) {
          const double sample = samples[size_t(r) * size_t(width) + c];
          if(std::isnan(sample)) {
            continue; // missing
          }
          const long value = std::lround(sample);
          const auto it = by_value.find(value);
          if(it == by_value.end()) {
            missing.insert(value);
            continue;
          }
          const long row = row0 + r, column = column0 + c;
          const long i = sae ? column : row; // along x
          const long j = sae ? row : column; // along y
          material_.Set(i, j, uint8_t(it->second));
        }
      }
    },
    error);
  if(!read) {
    throw shift::core::Exception(prefix + path + ": " + error);
  }
  if(!missing.empty()) {
    std::string values;
    for(long value : missing) {
      values += (values.empty() ? "" : ", ") + std::to_string(value);
    }
    throw shift::core::Exception(prefix + path +
                                 " has samples of values with no material: " +
                                 values);
  }
}

int shift::core::terrain::MaterialMap::MaterialIndex(double x,
                                                     double y) const {
  if(material_.empty()) {
    return -1;
  }
  /* clamped before rounding, so that a far point cannot overflow a long */
  const long i = std::lround(std::clamp(x / x_scale_, 0.0, double(nx_ - 1)));
  const long j = std::lround(std::clamp(y / y_scale_, 0.0, double(ny_ - 1)));
  const uint8_t index = material_.At(i, j);
  return index == kMissing ? -1 : int(index);
}

int shift::core::terrain::MaterialMap::SoilIndex(double x, double y) const {
  const int material = MaterialIndex(x, y);
  return material < 0 ? -1 : soil_[material];
}

bool shift::core::terrain::MaterialMap::Friction(double x, double y,
                                                double* sum,
                                                double* share) const {
  *sum = *share = 0.0;
  if(material_.empty() || !has_friction_) {
    return false;
  }
  const double u = std::clamp(x / x_scale_, 0.0, double(nx_ - 1));
  const double v = std::clamp(y / y_scale_, 0.0, double(ny_ - 1));
  const long i = std::min(long(u), std::max(long(nx_) - 2, 0L));
  const long j = std::min(long(v), std::max(long(ny_) - 2, 0L));
  const double f_u = u - double(i), f_v = v - double(j);
  for(int k = 0; k < 4; k++) {
    const long a = std::min(i + (k & 1), long(nx_) - 1);
    const long b = std::min(j + (k >> 1), long(ny_) - 1);
    const uint8_t index = material_.At(a, b);
    if(index == kMissing) {
      continue;
    }
    const double friction = used_[index]->get_friction();
    if(!(friction > 0.0)) {
      continue;
    }
    const double w = ((k & 1) ? f_u : 1.0 - f_u) * ((k >> 1) ? f_v : 1.0 - f_v);
    *sum += w * friction;
    *share += w;
  }
  return *share > 0.0;
}

double shift::core::terrain::MaterialMap::MarkerHeight(double x, double y,
                                                       double& h_x,
                                                       double& h_y) const {
  h_x = h_y = 0.0;
  if(!has_markers_) {
    return 0.0;
  }
  for(const Road* road : road_list_) {
    const double h = road->MarkerHeight(x, y, h_x, h_y);
    if(h != 0.0) {
      return h;
    }
  }
  return 0.0;
}
