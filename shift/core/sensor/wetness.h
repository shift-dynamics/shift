#ifndef SHIFT_SENSOR_WETNESS_H_
#define SHIFT_SENSOR_WETNESS_H_

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "ksl/SE3.h"
#include "shift/core/checkpoint.h"
#include "shift/core/sensor/base.h"
#include "shift/core/sph/sph.h"

namespace shift {
namespace core {
namespace body {
class Base;
}
namespace force_module {
class SphFluid;
}
namespace sensor {

/*!
@brief tracks where an SPH liquid wets the surfaces of bodies, and how they
dry off

Each body named in bodies gets a grid of cubic cells of side cell_size over
the box of its meshes (the active geometry of type mesh), in the body's
coordinates, so that the cells move with it. Only the cells that the meshes'
surfaces pass through are tracked: the surface cells, each holding the
surface's mean normal through it. At each output time the particles of the
liquid (the force module named liquid, of type sph_fluid) mark the surface
cells whose centres are within one particle spacing of a particle fully,
and those within two in part, so that a body under the liquid is soaked and
the particles that fly off it, the spray, wet what they reach; the still
water around the liquid (its still_water, beyond the box of its first
terrain) soaks the cells under its level.

A cell holds its soak s (0 to 1: 1 where it was under the liquid) and the
drying time at which it was last wet. Each body has its own drying clock,
which runs faster than the simulation as the body moves through the air:
by 1 + v / v_a at the speed v of its origin, v_a = 5 m/s. At the age a, the
clock less the cell's time, the water dries in two stages:

- the film runs off: f = s exp(-a / t_r), with t_r = runoff_time (0.3 +
  0.7 u), u the share of the cell's normal facing up (-z), so that a
  vertical face drains in 0.3 of the time of a level top;
- the damp layer left evaporates: it is gone once a / t_e passes a threshold
  between 0.55 and 1.45 that varies over the surface (noise in the body's
  coordinates), so that a surface dries in patches; t_e = evaporation_time
  (1 + d), d the share of the normal facing down, so that undersides dry
  last. (The viewer also dries faces toward the sun faster, up to twice.)

The water w of a cell is the larger of the film and the damp layer.

Outputs, for each body \<body\> of bodies:
- \<body\>_wet_area: the share of the body's surface cells whose water w is
  over 1/2
- \<body\>_film: the mean thickness of the film over the body's surface
  cells, film_thickness f (m)
- \<body\>_tread_wetness, for a body that is the wheel of a tire (its
  wheel_body): the mean water w over the cells of its tread, the outermost
  surface cells about its y axis, about which a wheel spins

The cells' states are logged by the HDF5 logger as their changes
(/wetness/\<assembly\>__\<name\>, see logger::HDF5), so that a viewer
shows the wetness at any time of a recorded run, playing back or forward.

JSON:
\code
{"type": "wetness", "name": "wetness", "liquid": "water",
 "bodies": ["chassis", "front_left_wheel"],
 "cell_size": 0.03, "film_thickness": 0.001,
 "runoff_time": 20.0, "evaporation_time": 900.0}
\endcode

A flexible body's meshes deform with it; its cells are those of its meshes
undeformed.
*/
class Wetness : public shift::core::sensor::Base {
public:
  /*! the speed through the air (m/s) at which a body dries twice as fast
   * as standing */
  static constexpr double kAirSpeed = 5.0;
  /*! the drying time of a cell that is wet now */
  static constexpr float kWetNow = 1e30f;
  /*! the most cells of a body's grid */
  static constexpr int64_t kMaxGridCells = int64_t(1) << 26;

  /*! \brief a body's grid: cell (i, j, k) spans origin + [i, i + 1)
   * cell_size along x, and so on, in the body's coordinates */
  struct Grid {
    shift::core::body::Base* body = nullptr;
    std::string name;      /*!< as bodies names it */
    ksl_vec3_t origin;     /*!< body coordinates (m) */
    std::array<int, 3> dims = {0, 0, 0};
    int first = 0;         /*!< its first surface cell */
    int count = 0;         /*!< its surface cells */
    int64_t first_slot = 0; /*!< its first entry of get_slots */
    bool wheel = false;    /*!< the wheel of a tire */
    std::vector<int> tread; /*!< its tread's surface cells, if a wheel */
  };
  /*! \brief a change of a cell at the last output time */
  struct Change {
    int32_t cell;
    float soak;
    float wet_time; /*!< drying time it was last wet, kWetNow if it is */
  };

  Wetness()
    : shift::core::sensor::Base() {
    DeclareParameters();
  }
  Wetness(std::string name)
    : shift::core::sensor::Base(name) {
    DeclareParameters();
  }
  virtual ~Wetness() override {}

  static std::unique_ptr<shift::core::sensor::Wetness> Create();
  static bool is_registered() {
    return registered_;
  }

  /*! \brief the bodies and the liquid, and the outputs */
  void Connect() override;
  /*! \brief the grids over the bodies' meshes, loaded by now */
  void Load() override;
  void Update(const double*) override {}
  /*! \brief the cells at time t: wet where the liquid reaches, their drying
   * clocks advanced since the last output time; all dry at the first time,
   * and at a time before the last (a simulation started again) */
  void UpdateOutputs(double t, const double* y) override;

  /*! \brief the water w (0 to 1) of a cell of soak s at age a (drying time
   * since it was last wet) with the normal's shares up and down, its
   * threshold th (0.55 to 1.45) */
  static double Water(double soak, double age, double up, double down,
                      double threshold, double runoff_time,
                      double evaporation_time);
  /*! \brief the film f (0 to 1) of the same */
  static double Film(double soak, double age, double up,
                     double runoff_time);
  /*! \brief value noise (0 to 1) at p, of unit cells */
  static double Noise(const ksl_vec3_t& p);
  /*! \brief the threshold of evaporation at p (body coordinates, m), 0.55
   * to 1.45 */
  static double Threshold(const ksl_vec3_t& p);

  const std::vector<Grid>& get_grids() const {
    return grids_;
  }
  double get_cell_size() const {
    return cell_size_;
  }
  double get_runoff_time() const {
    return runoff_time_;
  }
  double get_evaporation_time() const {
    return evaporation_time_;
  }
  double get_film_thickness() const {
    return film_thickness_;
  }
  /*! \brief the surface cells of all grids, in grid order */
  int get_cell_count() const {
    return int(soak_.size());
  }
  /*! \brief the surface cell of each cell of each grid, -1 for one the
   * surfaces do not pass through: grid g's from Grid::first_slot, (i, j, k)
   * at i + dims[0] (j + dims[1] k) */
  const std::vector<int32_t>& get_slots() const {
    return slots_;
  }
  /*! \brief the soak s and the drying time last wet of each surface cell */
  const std::vector<float>& get_soak() const {
    return soak_;
  }
  const std::vector<float>& get_wet_time() const {
    return wet_time_;
  }
  /*! \brief the drying clock of each grid's body now (s) */
  const std::vector<double>& get_clocks() const {
    return clocks_;
  }
  /*! \brief the cells changed at the last output time */
  const std::vector<Change>& get_output_changes() const {
    return changes_;
  }
  /*! \brief the soak and the drying time of the cells (a recorded run
   * played back, or a test): the drying clocks are clocks, one per grid */
  void SetCells(const std::vector<float>& soak,
                const std::vector<float>& wet_time,
                const std::vector<double>& clocks);
  /*! \brief the cells' soaks and drying times, the grids' clocks and
   * the bodies' poses at the last output time, the changes and outputs
   * of it */
  void Checkpoint(shift::core::checkpoint::Archive& archive) override;

protected:
  void DeclareParameters() override;

private:
  /*! \brief the grid and surface cells of body over its meshes */
  void BuildGrid(Grid& grid);
  /*! \brief the liquid's marks on the surface cells now */
  void Mark();
  /*! \brief the outputs from the cells */
  void Measure();
  /*! \brief all cells dry and the clocks at 0 */
  void Dry();

  std::vector<std::string> body_names_;
  std::string liquid_name_;
  double cell_size_ = 0.03;
  double film_thickness_ = 0.001;
  double runoff_time_ = 20.0;
  double evaporation_time_ = 900.0;

  shift::core::force_module::SphFluid* liquid_ = nullptr;
  std::vector<Grid> grids_;
  std::vector<int32_t> slots_;
  /* of each surface cell */
  std::vector<float> soak_;
  std::vector<float> wet_time_;
  std::vector<float> marks_;
  std::vector<std::array<float, 3>> normals_; /* body coordinates */
  std::vector<float> thresholds_;
  std::vector<int32_t> cell_index_; /* in its grid */
  /* of each grid */
  std::vector<double> clocks_;
  std::vector<ksl_SE3_t> last_poses_;
  bool started_ = false;
  double last_time_ = 0.0;
  std::vector<Change> changes_;
  /* wet_area, film and tread_wetness of each grid, as declared */
  std::vector<double> outputs_;
  std::vector<int> output_of_grid_; /* first output of each grid */

  static bool registered_;
};

} // namespace sensor
} // namespace core
} // namespace shift

template <>
struct shift::core::checkpoint::Layout<shift::core::sensor::Wetness::Change> {
  using T = shift::core::sensor::Wetness::Change;
  static void Describe(shift::core::checkpoint::Fields<T>& f) {
    f.Add("cell", &T::cell);
    f.Add("soak", &T::soak);
    f.Add("wet_time", &T::wet_time);
  }
};

#endif
