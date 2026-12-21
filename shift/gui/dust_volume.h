#ifndef SHIFT_GUI_DUST_VOLUME_H_
#define SHIFT_GUI_DUST_VOLUME_H_

#include <array>
#include <cstdint>
#include <memory>
#include <utility>
#include <vector>

#include <rhi/qrhi.h>

#include "ksl/vec3.h"
#include "shift/gui/camera.h"
#include "shift/gui/dust.h"
#include "shift/gui/flames.h"

namespace shift {
namespace gui {

/*!
@brief the dust (Dust) as the viewport draws it: a volume along the view
that the surfaces, the sky and the ray tracer look up, as they do the fog

In each frame two compute passes fill two volumes of cells with the dust of
the parcels: the optical depth toward the sun (dust_light.comp), so that the
dust shades itself and the ground below it, and the light scattered toward
the camera up to each depth, with the share of the light from beyond that
passes (dust_view.comp). A surface at any depth, opaque or not, is then
drawn behind as much dust as there is ahead of it (dust.glsl), without edges
where the dust meets it. Each cell adds up only the parcels that reach its
cluster of cells, listed here.

Nothing else shades the dust: not the bodies, and not the terrain. No dust
is drawn within the shells of closed bodies (DustShell).

The flames at tailpipes (Flames) come with the dust: each surface adds the
light of those ahead of it (FlamesBetween in dust.glsl).
*/
class DustVolume {
public:
  /*! \brief what the dust is seen and lit by */
  struct View {
    const Camera* camera = nullptr;
    float aspect = 1.f;
    ksl_vec3f_t sun_direction = {};  /*!< toward the sun, a unit vector */
    ksl_vec3f_t sun_light = {};      /*!< its irradiance */
    ksl_vec3f_t sky_light = {};      /*!< mean radiance of the sky */
    /*! radiance of level ground per its reflectance, lit by the sun and the
     * sky */
    ksl_vec3f_t ground_light = {};
    std::vector<Flame> flames;
    /*! the closed bodies, and their poses */
    std::vector<std::pair<DustShell, ksl_SE3f_t>> shells;
  };

  /*! \brief the resources, which the bindings of the surfaces need without
   * dust too; the volumes are made full size with the first dust */
  void Create(QRhi* rhi);
  void Release();

  /*! \brief the dust of a frame: its uniforms and lists, in \p batch; none
   * without parcels */
  void Update(QRhiResourceUpdateBatch* batch, const View& view,
              const std::vector<DustParcel>& parcels);
  /*! \brief fill the volumes with the dust of Update, before the pass that
   * draws; commits \p batch if there is dust, and returns the batch to go
   * on with */
  QRhiResourceUpdateBatch* Fill(QRhiCommandBuffer* cb,
                                QRhiResourceUpdateBatch* batch);

  /*! \brief the bindings of dust.glsl, from \p first (DUST_BINDING) on */
  std::array<QRhiShaderResourceBinding, 3>
  Bindings(int first, QRhiShaderResourceBinding::StageFlags stages) const;

  /*! \brief the clusters (first, count) of both volumes and the lists of
   * parcels, from the uniforms of a view; apart, for the test */
  struct Lists {
    std::vector<uint32_t> clusters;
    std::vector<uint32_t> indices;
  };

private:
  static constexpr int kMostShells = 4; /*!< as in dust.glsl */
  struct Uniforms {
    float camera[4];
    float right[4];
    float up[4];
    float forward[4];
    float depth[4];
    float light_u[4];
    float light_v[4];
    float light_w[4];
    float sun[4];
    float sun_light[4];
    float sky_light[4];
    float ground_light[4];
    int32_t counts[4]; /*!< flames, shells */
    Flame flames[Flames::kMost];
    struct Shell {
      float rows[3][4];
      float planes[7][4];
    } shells[kMostShells];
  };
  /*! \brief the ranges of the clusters a parcel reaches in a volume, first
   * and last of each axis; false if none */
  static bool ViewRange(const Uniforms& u, const DustParcel& parcel,
                        int range[6]);
  static bool LightRange(const Uniforms& u, const DustParcel& parcel,
                         int range[6]);
  static void MakeLists(const Uniforms& u,
                        const std::vector<DustParcel>& parcels, Lists& lists);
  void CreatePasses();

  QRhi* rhi_ = nullptr;
  bool supported_ = false;
  bool full_size_ = false;
  bool filling_ = false; /*!< the frame has dust */
  Lists lists_;
  std::unique_ptr<QRhiBuffer> uniforms_;
  std::unique_ptr<QRhiBuffer> parcels_;
  std::unique_ptr<QRhiBuffer> clusters_;
  std::unique_ptr<QRhiBuffer> indices_;
  std::unique_ptr<QRhiTexture> view_cells_;
  std::unique_ptr<QRhiTexture> light_cells_;
  std::unique_ptr<QRhiSampler> sampler_;
  std::unique_ptr<QRhiShaderResourceBindings> light_bindings_;
  std::unique_ptr<QRhiShaderResourceBindings> view_bindings_;
  std::unique_ptr<QRhiComputePipeline> light_pipeline_;
  std::unique_ptr<QRhiComputePipeline> view_pipeline_;
};

} // namespace gui
} // namespace shift

#endif
