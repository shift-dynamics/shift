#ifndef SHIFT_TERRAIN_MATERIAL_MAP_H_
#define SHIFT_TERRAIN_MATERIAL_MAP_H_

#include <cstdint>
#include <string>
#include <vector>

#include "shift/core/force_module/soil.h"
#include "shift/core/parameter/array.h"
#include "shift/core/parameter/list.h"
#include "shift/core/terrain/road.h"
#include "shift/core/terrain/tile_grid.h"

namespace shift {
namespace core {
namespace environment {
class SurfaceMaterial;
}
namespace terrain {

/*!
@brief a material of a material map: the surface material (by name) and the
value of the samples of the map that select it

JSON:
\code
{"value": 1, "material": "wet_sand"}
\endcode
*/
class MappedMaterial : public parameter::List {
public:
  MappedMaterial() {
    DeclareParameters();
  }
  virtual ~MappedMaterial() override {}

  static const std::string get_array_key() {
    return "materials";
  }

  int get_value() const {
    return value_;
  }
  const std::string& get_material() const {
    return material_;
  }

protected:
  void DeclareParameters() override;

private:
  int value_ = 0;
  std::string material_;
};

/*!
@brief an aerial image of the land over a material map, which the viewer
draws over the looks of the map's materials; the physics does not read it

An 8 bit RGB or RGBA TIFF (sRGB), laid out as the material map: its first
sample at the origin of the terrain frame and the samples x_scale by y_scale
apart. Its reduced resolution images, as GDAL writes the overviews of an
image, are its coarser levels: level l, the l-th of them, has its samples
2^l x_scale by 2^l y_scale apart, sample (i, j) where sample (2^l i, 2^l j)
of the first is, as the levels of an elevation map (terrain::Basic). Its
alpha is the share of the image over the materials, 0 for the materials
alone, 255 for the image alone (255 for an RGB image). Where a level has no
samples (beyond it, its tiles left out of a sparse TIFF, or samples of
transparent black, 0 in each channel, as GDAL fills the tiles at the edge of
its data) the next coarser shows, and where none has, the materials alone;
farther off, the viewer draws a level whose samples are no smaller than a
pixel.

Its optional height_filename is an 8 bit, single channel TIFF of the height
of what the image shows above the ground (trees, hedges, walls), in units of
height_scale (m), laid out as the image and with its levels. The viewer and
the ray tracer find where the line of sight meets those heights and draw the
image there, so that what stands up shows depth: it rises in front of what
lies behind it, and moves against it as the camera moves. It does not
change the outline of the terrain, its shadows or the physics.

JSON (SI units):
\code
"image": {"filename": "beach_image.tiff", "x_scale": 2.0, "y_scale": 2.0,
          "height_filename": "beach_heights.tiff", "height_scale": 0.2}
\endcode
*/
class MapImage : public parameter::List {
public:
  MapImage() {
    DeclareParameters();
  }
  virtual ~MapImage() override {}

  /*! \brief whether an image was given */
  bool is_given() const {
    return !filename_.empty();
  }
  const std::string& get_filename() const {
    return filename_;
  }
  double get_x_scale() const {
    return x_scale_;
  }
  double get_y_scale() const {
    return y_scale_;
  }
  /*! \brief the file found for filename, by MaterialMap::Load */
  const std::string& get_path() const {
    return path_;
  }
  /*! \brief whether its columns are along x (the terrain's coordinate_type
   * is "sae"), else its rows */
  bool is_sae() const {
    return sae_;
  }
  void set_path(const std::string& path, bool sae) {
    path_ = path;
    sae_ = sae;
  }
  /*! \brief whether heights were given */
  bool has_heights() const {
    return !height_filename_.empty();
  }
  const std::string& get_height_filename() const {
    return height_filename_;
  }
  double get_height_scale() const {
    return height_scale_;
  }
  /*! \brief the file found for height_filename, by Basic::Load */
  const std::string& get_height_path() const {
    return height_path_;
  }
  void set_height_path(const std::string& path) {
    height_path_ = path;
  }

protected:
  void DeclareParameters() override;

private:
  std::string filename_;
  double x_scale_ = 1.0;
  double y_scale_ = 1.0;
  std::string height_filename_;
  double height_scale_ = 0.1;
  std::string path_;
  std::string height_path_;
  bool sae_ = true;
};

/*!
@brief the surface materials of a terrain by area (see
environment::SurfaceMaterial), from an integer TIFF image

Each sample of the map is an integer that selects the surface material of
materials with that value. The map is laid out as a soil map (SoilMap): a
single channel 8 or 16 bit integer TIFF, its first sample at the origin of
the terrain frame and the samples x_scale by y_scale apart, as those of the
elevation map; beyond the map, the material is that of the nearest sample of
its edge. A tiled TIFF may leave tiles out, and samples of its GDAL_NODATA
value are missing too, as with the elevation map: there the map has no
material (MaterialIndex is -1), and the terrain no soil.

The soil at a point is the soil of the material of the nearest sample, or
the terrain's own where that material has none: so a material map takes the
place of a soil map, and a terrain has one or the other. The viewer blends
the looks of the materials between samples, over blend_width (m) on either
side of a boundary, broken up by noise so that it does not follow the grid,
and draws an aerial image over them where the map has one (image, see
MapImage), and paints the lane markings of its roads (roads, see Road).

Loading throws if a value of the map has no material (listing every such
value), if two materials have the same value, or if a material is not among
the surface materials.

JSON (SI units):
\code
"material_map": {"filename": "beach_materials.tiff",
                 "x_scale": 0.5, "y_scale": 0.5, "blend_width": 0.6,
                 "materials": [{"value": 0, "material": "dry_sand"},
                               {"value": 1, "material": "wet_sand"}],
                 "roads": [{"points": [0.0, 0.0, 20.0, 1.5, 40.0, 6.0],
                            "width": 6.8}]}
\endcode
*/
class MaterialMap : public parameter::List {
public:
  MaterialMap() {
    DeclareParameters();
  }
  virtual ~MaterialMap() {}

  /*! \brief whether a map was given */
  bool is_given() const {
    return !filename_.empty();
  }
  const std::string& get_filename() const {
    return filename_;
  }

  /*!
  @brief read the map at path and resolve its materials and their soils
  @param [in] path the image file
  @param [in] sae the terrain's coordinate_type is "sae" (image columns
  along x), else "iso" (image rows along x)
  @param [in] materials the surface materials of the model
  @param [in] base_soil index in soils of the terrain's soil, -1 if it has
  none
  @param [in] bekker whether the soils need Bekker's moduli
  @param [in] owner name of the terrain, for errors
  @param [in,out] soils the soils of the terrain; those of the materials
  are appended
  */
  void Load(const std::string& path, bool sae,
            const std::vector<const environment::SurfaceMaterial*>& materials,
            int base_soil, bool bekker, const std::string& owner,
            std::vector<force_module::SoilProperties>& soils);

  /*! \brief index in get_materials() of the material at x, y of the
   * terrain frame (that of the nearest sample), -1 if the map is not loaded */
  int MaterialIndex(double x, double y) const;

  /*! \brief index in the terrain's soils of the soil at x, y of the terrain
   * frame (that of the nearest sample), -1 if none */
  int SoilIndex(double x, double y) const;

  /*! \brief the tires' friction coefficient at x, y of the terrain frame,
   * blended bilinearly between the four samples about it so that it has no
   * step at the edge of a zone: sum, that of the samples whose materials
   * give friction (environment::SurfaceMaterial::get_friction), each by its
   * weight, and share, the sum of their weights (0 to 1; the rest is the
   * tires' own); false, with both 0, if no sample about it gives one */
  bool Friction(double x, double y, double* sum, double* share) const;

  /*! \brief the materials in use, in the order of the indices of samples */
  const std::vector<const environment::SurfaceMaterial*>& get_materials()
    const {
    return used_;
  }
  /*! \brief index in get_materials of each sample, kMissing where the
   * map has none */
  const TileGrid<uint8_t>& get_indices() const {
    return material_;
  }
  /*! \brief the index of a sample with no material */
  static constexpr uint8_t kMissing = 0xff;
  long get_x_samples() const {
    return nx_;
  }
  long get_y_samples() const {
    return ny_;
  }
  double get_x_scale() const {
    return x_scale_;
  }
  double get_y_scale() const {
    return y_scale_;
  }
  double get_blend_width() const {
    return blend_width_;
  }
  /*! \brief the aerial image over the map; is_given() false if none */
  const MapImage& get_image() const {
    return image_;
  }
  /*! \brief the image's file, found by the terrain, and the terrain's
   * coordinate_type (sae) */
  void set_image_path(const std::string& path, bool sae) {
    image_.set_path(path, sae);
  }
  void set_image_height_path(const std::string& path) {
    image_.set_height_path(path);
  }
  /*!
  @brief the height (m, up) of the pavement markers of the roads and their
  recesses, and of their berms, at x, y (m, terrain frame), negative in a
  recess, and its slopes dh/dx and dh/dy: 0 off them (see
  Road::MarkerHeight)
  */
  double MarkerHeight(double x, double y, double& h_x, double& h_y) const;

  /*! \brief whether any road has markers or berms, after Load */
  bool has_markers() const {
    return has_markers_;
  }

  /*! \brief the roads whose lane markings the viewer paints, after Load */
  const std::vector<const Road*>& get_roads() const {
    return road_list_;
  }

  /*! \brief the most materials a map can hold: as many as the viewer
   * draws on the ground of a scene (gui::Scene::kMaxGroundMaterials), so
   * that a map can shade its materials by the colors of aerial images */
  static constexpr int kMaxMaterials = 64;

protected:
  void DeclareParameters() override;

private:
  std::string filename_;
  double x_scale_ = 1.0;
  double y_scale_ = 1.0;
  double blend_width_ = 0.5;
  parameter::Array<MappedMaterial> materials_;
  MapImage image_;
  parameter::Array<Road> roads_;
  std::vector<const Road*> road_list_;
  bool has_markers_ = false;
  bool has_friction_ = false; //!< a material in use gives friction

  long nx_ = 0;
  long ny_ = 0;
  std::vector<const environment::SurfaceMaterial*> used_;
  TileGrid<uint8_t> material_; //!< index in used_ of each sample
  std::vector<int> soil_;         //!< soil of each material in used_
};

} // namespace terrain
} // namespace core
} // namespace shift

#endif
