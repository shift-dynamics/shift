#ifndef SHIFT_SPH_SPH_H_
#define SHIFT_SPH_SPH_H_

#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

#include "shift/core/checkpoint.h"

namespace shift {
namespace core {
namespace checkpoint {
class Archive;
}
namespace sph {

/*!
@brief soil as an elastoplastic continuum carried by particles (smoothed
particle hydrodynamics, SPH), after Bui et al. (2008) and Chrono's CRM
terrain

Each particle carries its position, velocity, density, the six components of
its stress (tension positive) and its material. The density follows the
continuity equation. The stress follows the Jaumann rate of Hooke's law,

\f[
\dot{\boldsymbol\sigma} = \boldsymbol\sigma \boldsymbol\omega^T +
  \boldsymbol\omega \boldsymbol\sigma + 2 G \dot{\mathbf e} +
  K \, \mathrm{tr}(\dot{\boldsymbol\epsilon}) \mathbf I
\f]

with the strain rate \f$\dot{\boldsymbol\epsilon}\f$ (deviatoric part
\f$\dot{\mathbf e}\f$) and spin \f$\boldsymbol\omega\f$ of the velocity
gradient, and then is returned to the Drucker-Prager cone

\f[
f = \alpha_\phi I_1 + \sqrt{J_2} - k_c \le 0, \quad
\alpha_\phi = \frac{2 \sin\phi}{\sqrt{3} (3 - \sin\phi)}, \quad
k_c = \frac{6 c \cos\phi}{\sqrt{3} (3 - \sin\phi)}
\f]

the cone through the corners of Mohr and Coulomb's hexagon in triaxial
compression. (Bui et al. match the cone in plane strain, \f$\alpha_\phi =
\tan\phi / \sqrt{9 + 12 \tan^2\phi}\f$, for their 2D problems; in 3D that
cone is nearly the inner one, and a heap of 30 degree sand slumps to about
22 degrees on it, but to 30 on this one.)

with a plastic potential of the dilatancy angle \f$\psi\f$ in place of
\f$\phi\f$ (non-associated flow): a stress outside the cone takes
\f$\Delta\lambda = f / (G + 9 K \alpha_\phi \alpha_\psi)\f$, so that
\f$\sqrt{J_2}\f$ drops by \f$G \Delta\lambda\f$ and \f$I_1\f$ by
\f$9 K \alpha_\psi \Delta\lambda\f$; where that would pass the apex of the
cone, the stress goes to the apex, \f$I_1 = k_c / \alpha_\phi\f$ and no
deviatoric stress (soil in tension falls apart).

The acceleration is that of the stress, with Monaghan's artificial
viscosity, and gravity. The kernel is Wendland's C2, of support 2 h, with
h = smoothing_ratio spacing. Walls are fixed boundary markers, whose stress
is extrapolated from the particles around them (Adami et al. 2012) and whose
velocity is zero (the soil does not slip on them).

Bodies are markers too, fixed in each body (State::AddBodyMarker), moved with
it along its path (SetBodyPaths) at the start of each substep, with its
velocity. The force on a body's marker is the opposite of the forces it puts
on the particles around it; the impulses of the markers over the substeps,
force and moment about the origin of the positions, sum to each body's
(GetImpulses) in a fixed order, the same on every run.

Each substep: sort the particles and markers by the cell of a hashed grid
(cells 2 h wide), then by id, so that every sum runs in the same order on
every run; the density and stress rates and the return to the cone; the
markers' stresses, from the particles' new stresses (so that a marker pushes
on a particle as hard leaving as coming in); the acceleration; then the
velocity and position (symplectic Euler). The substep is cfl h / c, with c
the speed of compression waves of the stiffest material,
\f$\sqrt{(K + 4 G / 3) / \rho}\f$, or sound_speed if given, and no longer
than the stable step of the particles of the last substep (get_stable_step,
Monaghan 1994): cfl times the smaller of
\f$h / (c_i + |\underline{v}_i|)\f$, with \f$c_i = c (\rho_i / \rho_0)^3\f$
a liquid's speed of sound at its density (\f$c_i^2 = dp / d\rho\f$ of Tait's
equation), and \f$\sqrt{h / |\underline{a}_i|}\f$, over the particles.
Water squeezed between a body and a wall, or a body and the ground, is
compressed and accelerated far past the rest of the liquid; at the fixed
substep its pressure would grow faster than one substep resolves and throw
it off at hundreds of m/s, while shorter substeps let it flow out of the gap.

Positions are float32, relative to an origin chosen by the caller near the
particles; the GPU (GpuSolver) and the CPU (CpuSolver, a reference for
small problems and tests) do the same arithmetic in the same order.
*/

/*!
@brief a material of the particles: soil, or a liquid if fluid

A liquid is weakly compressible (Monaghan 1994): its pressure follows the
density by Tait's equation,

\f[
p = B \left[ \left( \frac{\rho}{\rho_0} \right)^\gamma - 1 \right], \quad
B = \frac{\rho_0 c^2}{\gamma}, \quad \gamma = 7
\f]

with the sound speed c of the settings, which must be given: some ten times
the fastest flow keeps the density within about one percent of
\f$\rho_0\f$. Its stress is \f$-p \mathbf I + 2 \mu \dot{\mathbf e}\f$,
with the dynamic viscosity \f$\mu\f$ and the deviatoric strain rate. The
density is no less than \f$\rho_0\f$, so the pressure is never negative
(a free surface does not pull particles to it), and the continuity equation
has the diffusive term of delta-SPH (Molteni and Colagrossi 2009), less the
difference of the hydrostatic densities (Fourtakas et al. 2019),

\f[
\delta h c \sum_j 2 \left( \rho_j - \rho_i - \rho^H_{ji} \right)
\frac{\underline{r}_{ji} \cdot \nabla_i W_{ij}}{r_{ij}^2} \frac{m_j}{\rho_j},
\quad
\rho^H_{ji} = \rho_0 \left[ \left( 1 + \frac{\rho_0 \underline{g} \cdot
\underline{r}_{ji}}{B} \right)^{1/\gamma} - 1 \right]
\f]

over the particles of the liquid, with \f$\underline{r}_{ji} = \underline{x}_j
- \underline{x}_i\f$: it smooths the noise of the pressure and leaves water at
rest at rest.
A liquid's youngs_modulus, poisson_ratio, friction_angle, dilatancy_angle
and cohesion are not used.
*/
struct Material {
  float density = 1700.0f;       //!< kg/m^3, at rest
  float youngs_modulus = 1.0e6f; //!< Pa
  float poisson_ratio = 0.3f;
  float friction_angle = 0.6f;  //!< radians
  float dilatancy_angle = 0.0f; //!< radians
  float cohesion = 0.0f;        //!< Pa
  bool fluid = false;           //!< a liquid, see above
  float viscosity = 0.0f;       //!< of a liquid, \f$\mu\f$, Pa s
  float density_diffusion = 0.1f; //!< of a liquid, \f$\delta\f$
};

struct Settings {
  float spacing = 0.02f;         //!< of the particles at rest, m
  float smoothing_ratio = 1.3f;  //!< h / spacing
  float artificial_viscosity = 0.5f; //!< Monaghan's alpha
  /*! Monaghan's alpha between a liquid's spray particle and any other
   * (spray_kernel_sum): its impact on a surface is inelastic */
  float spray_viscosity = 0.0f;
  /*! a liquid's particle is spray when its kernel sum, sum_j V_j W_ij over
   * its liquid's particles (itself included), is below this: 0.19 alone,
   * 0.5 at a level free surface, 1 inside */
  float spray_kernel_sum = 0.0f;
  float cfl = 0.25f;             //!< substep over h / c
  float sound_speed = 0.0f;      //!< c, m/s; 0 for that of the materials
  std::array<float, 3> gravity = {0.0f, 0.0f, 9.81f}; //!< m/s^2
  /*! an absorbing zone (see Absorbing): the box x[0], x[1], y[0], y[1] whose
   * sides it lines, absorbing_width wide (m, 0 for none), and its greatest
   * rate (1/s) */
  std::array<float, 4> absorbing_box = {0.0f, 0.0f, 0.0f, 0.0f};
  float absorbing_width = 0.0f;
  float absorbing_rate = 0.0f;
};

/*! \brief the particles and markers, one array per field, in the order the
 * solver keeps them (which changes as it sorts them; id is the order they
 * were given in) */
/*!
@brief columns of a lattice whose surface rose, such as the rim of a rut in
soil under a liquid (sph::AddSurfaceMarkers' columns): the particles in a
column under its surface, deeper than half a spacing above it (z down:
\f$z > z_s - s / 2\f$, as RemoveUnderSurface leaves them out), are lifted
to that height, their speed into the surface stopped, as the soil rising
under them would lift them
*/
struct RaisedColumns {
  std::array<double, 2> origin = {0.0, 0.0}; //!< x, y of the first corner
  double spacing = 0.0;
  long nx = 0; //!< the lattice's columns along x
  long ny = 0; //!< and along y
  /*! the columns, j nx + i, in increasing order, and the surface z_s of
   * each */
  std::vector<long> columns;
  std::vector<float> surface;
  /*! with under_only, the z of the deepest marker of each column */
  std::vector<float> bottom;
  /*! lift only the particles that went through all the markers under the
   * surface, deeper than the deepest of its own column and the eight around
   * it (bottom), rather than those deeper than half a spacing above z_s: to
   * keep the particles out of a surface that does not let them through,
   * without moving those that rest on it, that the liquid's pressure
   * presses into its markers or that the flow throws into them, as over
   * any markers, or those beside a rut's wall, above the markers of the rut
   * next to it */
  bool under_only = false;
};

/*!
@brief a height map of the surface of a terrain under the liquid, which no
particle crosses (Sweep)

The levels z of a grid of nodes, nx along x by ny along y from (x0, y0) at
a spacing, in the frame of the positions, z down; between the nodes the
surface is bilinear in each cell. Each node has two levels, at the start and
the end of an interval of time (Solver::MoveHeights), and the surface in
between is their linear blend, alpha = 0 at the start and 1 at the end.
Outside the grid there is no surface.
*/
struct HeightGrid {
  float x0 = 0.0f, y0 = 0.0f; //!< x, y of node (0, 0)
  float spacing = 0.0f;
  /*! 1 / spacing, rounded once (SetHeightGrids): the grid coordinates of x,
   * y are (x - x0) inverse, as both solvers compute them, rounded alike */
  float inverse = 0.0f;
  uint32_t nx = 0, ny = 0;
  /*! of node (0, 0) in the levels of all the grids: two floats per node,
   * the level at the start and at the end of the interval, node j nx + i */
  uint32_t offset = 0;
};

/*!
@brief the walls of a box of the liquid, which no particle crosses below
their top (WallStop): the planes x = x0, x = x1, y = y0 and y = y1, from z =
top down, z down
*/
struct WallBox {
  float x0 = 0.0f, x1 = 0.0f, y0 = 0.0f, y1 = 0.0f;
  float top = 0.0f;
};

/*! \brief the way of a fixed marker travelling to its place (Travel): its
 * id, where it started and its target (m), the time it started and the
 * duration of the way (s); a duration of 0 for a marker placed at once,
 * which travels no more. Both solvers keep their travelling markers as
 * these in a checkpoint (Solver::Checkpoint) */
struct MarkerWay {
  uint32_t id = 0;
  std::array<float, 3> start = {0.0f, 0.0f, 0.0f};
  std::array<float, 3> target = {0.0f, 0.0f, 0.0f};
  float t0 = 0.0f;
  float duration = 0.0f;
};

/*! \brief keep a particle that was inside a box at start from crossing its
 * walls below their top in a substep: where end is beyond a wall, it is put
 * on the wall and its velocity out through it removed, the rest kept (the
 * wall a plane, the rest of its way along it). Returns whether it met a
 * wall */
bool WallStop(const WallBox& box, const std::array<float, 4>& start,
              std::array<float, 4>& end, std::array<float, 4>& v);

/*! \brief the level of a height grid's surface at x, y and the blend alpha,
 * and its slopes dz/dx and dz/dy, and its rate dz/dalpha; false off the
 * grid */
bool HeightAt(const HeightGrid& grid, const float* levels, float x, float y,
              float alpha, float& z, float& z_x, float& z_y, float& z_alpha);

/*! \brief keep a particle from crossing the surface of a height grid in a
 * substep: sweep it from start, where it was, to end, where the substep's
 * velocity v takes it in dt, while the surface blends from alpha0 to alpha1
 * (continuous collision detection). If it would cross, it stops on the
 * surface where it first meets it, its velocity into the surface relative
 * to the surface's own is removed, and it goes the rest of the substep
 * with the velocity left, swept again, up to four times; at the end it is
 * on or above the surface as the substep leaves it, carried by a surface
 * that rises. end and v are updated; returns whether it met the surface */
bool Sweep(const HeightGrid& grid, const float* levels, float alpha0,
           float alpha1, float dt, const std::array<float, 4>& start,
           std::array<float, 4>& end, std::array<float, 4>& v);

struct State {
  /*! x, y, z (m, from the origin) and mass (kg) */
  std::vector<std::array<float, 4>> position;
  /*! m/s; the fourth component is unused */
  std::vector<std::array<float, 4>> velocity;
  std::vector<float> density;
  /*! xx, yy, zz, xy, yz, zx (Pa, tension positive), then two unused */
  std::vector<std::array<float, 8>> stress;
  std::vector<uint32_t> id;
  /*! the index of the material; for a marker kMarker, plus 1 + the index
   * of its body for a body's */
  std::vector<uint32_t> kind;
  /*! the positions of the bodies' markers in their bodies (m), in the order
   * of their ids from first_body_marker */
  std::vector<std::array<float, 4>> body_local;
  /*! the id of the first body marker; the bodies' markers come last */
  uint32_t first_body_marker = 0;
  /*! body b's markers are body_local[body_offsets[b]] to
   * body_local[body_offsets[b + 1] - 1]; empty without bodies */
  std::vector<uint32_t> body_offsets;

  static const uint32_t kMarker = 0x80000000u;

  /*! \brief the number of bodies */
  size_t body_count() const {
    return body_offsets.empty() ? 0 : body_offsets.size() - 1;
  }

  size_t size() const {
    return position.size();
  }
  void resize(size_t n);
  /*! \brief add a particle of material at x (at rest, with the density of
   * the material and the mass of a cube of spacing) */
  void AddParticle(const std::array<float, 3>& x, uint32_t material,
                   const Material& properties, float spacing);
  /*! \brief add particles of the liquid material (settings' sound speed
   * and gravity, Material) on a lattice of the settings' spacing, at the
   * centres of the cells of the box from min to max, at rest at the
   * hydrostatic pressure from its top: p = rho0 |g| d at a depth d along
   * gravity below half a spacing above the top particles, of density
   * rho0 (1 + p / B)^(1/7) by Tait's equation and mass rho spacing^3.
   * Returns the number of particles; throws if the box is thinner than the
   * spacing */
  size_t AddLiquidBox(const std::array<double, 3>& min,
                      const std::array<double, 3>& max, uint32_t material,
                      const Material& properties, const Settings& settings);
  /*! \brief add a fixed wall marker at x */
  void AddMarker(const std::array<float, 3>& x, const Material& properties,
                 float spacing);
  /*! \brief add a marker of body (0, 1, ... in order) at local, in the
   * body; after every particle and wall marker. Its position is the body's
   * from the first substep (see Solver::SetBodyPaths) */
  void AddBodyMarker(const std::array<float, 3>& local, uint32_t body,
                     const Material& properties, float spacing);
  /*! \brief the index of the particle or marker of id, or -1 */
  long Find(uint32_t id) const;
  /*! \brief remove the particles of ids (in any order), keeping the order
   * of the rest; throws if one is a marker or not there */
  void RemoveParticles(const std::vector<uint32_t>& ids);
  /*! \brief place the fixed markers of ids (in any order) at positions,
   * one each, and lift the particles of the raised columns out of them;
   * throws if an id is not a fixed marker's or not there */
  void MoveMarkers(const std::vector<uint32_t>& ids,
                   const std::vector<std::array<float, 3>>& positions,
                   const std::vector<RaisedColumns>& raised);
  /*! \brief lift the particles in the columns of raised out of them: a
   * particle deeper than half a spacing above the surface z_s of its
   * column (z down), or with RaisedColumns::under_only deeper than the
   * deepest markers around (RaisedColumns::bottom), to
   * half a spacing above it, its speed into the surface stopped */
  /*! \return the number of particles lifted */
  size_t LiftParticles(const std::vector<RaisedColumns>& raised);
};

/*! \brief the pose and velocity of a body in the frame of the positions:
 * the rotation R of the body (columns, R[3 c + r]), the position t and
 * velocity v of its origin and its angular velocity w */
struct BodyPose {
  std::array<double, 9> R = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  std::array<double, 3> t = {0.0, 0.0, 0.0};
  std::array<double, 3> v = {0.0, 0.0, 0.0};
  std::array<double, 3> w = {0.0, 0.0, 0.0};
  /*! the acceleration of the origin and the angular acceleration, of a pose
   * on a path (Interpolate); the markers' pressure takes them (Adami et al.
   * 2012) */
  std::array<double, 3> a = {0.0, 0.0, 0.0};
  std::array<double, 3> alpha = {0.0, 0.0, 0.0};
};

/*! \brief the pose of a body at s from 0 to 1 of an interval of duration
 * from a to b: cubic Hermite in the position and in the rotation vector of
 * R_b R_a^T, from their values and rates at the ends, with the accelerations
 * of the cubics; s outside 0 to 1 extrapolates */
BodyPose Interpolate(const BodyPose& a, const BodyPose& b, double duration,
                     double s);

/*!
@brief the share of a particle's velocity left after a substep dt at x, y in
the absorbing zone of settings, 1 outside it

The zone lines the sides of absorbing_box inside it, absorbing_width wide.
At the depth \f$d\f$ into it from its inner edge, a particle's velocity
decays at the rate \f$k = k_{max} (d / w)^2\f$, with the zone's width
\f$w\f$ and greatest rate \f$k_{max}\f$, absorbing_rate: the quadratic
ramp of a sponge layer, which takes up waves running into it with little
reflection from its inner edge (Israeli and Orszag 1981). The share is
\f$e^{-k\,dt}\f$. Outside the box the rate is \f$k_{max}\f$.
*/
float Absorbing(const Settings& settings, float x, float y, float dt);

/*! \brief Wendland's C2 kernel in 3D and its derivative over r, of support
 * 2 h */
float Kernel(float r, float h);
float KernelDerivative(float r, float h);

/*!
@brief the place and velocity of a fixed marker travelling from start, at
time t0, to target, duration later (Solver::MoveMarkers), over the substep
from t_begin to t_end: at the fraction \f$s = (t_{end} - t_0) / T\f$ (no
more than 1) of the way, so that it reaches the target at the end of the
last substep, with the velocity \f$(\underline{x}_{target} -
\underline{x}_{start}) / T\f$ while the substep begins more than half of
itself before t0 + T (the rounding of the times adds no substep to the
way), 0 after; as both solvers compute it
*/
void Travel(const std::array<float, 3>& start,
            const std::array<float, 3>& target, float t0, float duration,
            float t_begin, float t_end, std::array<float, 4>& position,
            std::array<float, 4>& velocity);

/*! \brief throw unless the bodies' markers of state are laid out as
 * State::AddBodyMarker lays them out */
void CheckBodyMarkers(const State& state);

/*! \brief the substep of the settings and materials */
float StableStep(const Settings& settings,
                 const std::vector<Material>& materials);

/*! \brief the size of the hash table of the grid: a power of 2, at least
 * twice the number of particles and markers */
uint32_t HashTableSize(size_t count);

/*! \brief the constants of each material as the solvers use them: density,
 * shear modulus G, bulk modulus K, sound speed c, then alpha_phi, k_c,
 * alpha_psi of the Drucker-Prager cone and 0; of a liquid, density, 0, Tait's
 * B, c, then 0, delta, the viscosity mu and 1 */
std::vector<std::array<float, 8>> MaterialTable(
  const Settings& settings, const std::vector<Material>& materials);

/*! \brief max((c_i + |v|) / h, sqrt(|a| / h), 0.8 cfl alpha c_i / h) (1/s)
 * of a particle of material (a row of MaterialTable) at density with
 * velocity v and acceleration a, and spray, the alpha of the spray's
 * viscosity on it (0 if it is not spray), as both solvers compute it
 * (Solver::get_stable_step): a liquid's speed of sound at its density is
 * \f$c_i = c (\rho / \rho_0)^3\f$, a soil's is c. The last is the bound
 * \f$\Delta t \le 0.125 h^2 / \nu\f$ of a viscosity \f$\nu = \alpha c_i h
 * / 10\f$ (Morris et al. 1997, Monaghan 2005) */
float StableRate(const std::array<float, 8>& material, float density,
                 const float v[3], const float a[3], float h, float spray,
                 float cfl);

/*! \brief the cell of the grid a point is in, and its hash, as both solvers
 * compute them */
std::array<int32_t, 3> Cell(const std::array<float, 4>& x, float cell);
uint32_t CellHash(const std::array<int32_t, 3>& c, uint32_t mask);

/*! \brief every array of the particles and markers of state, and the
 * bodies' markers, as datasets of archive (see checkpoint::Archive): saving
 * writes state, loading replaces it. A solver is made again from the state
 * loaded, with the table count of its Checkpoint, to continue a run from a
 * checkpoint (see Solver::Checkpoint) */
void CheckpointState(shift::core::checkpoint::Archive& archive, State& state);

/*!
@brief the solver's interface: CpuSolver and GpuSolver
*/
class Solver {
public:
  virtual ~Solver() {}
  /*! \brief advance by one substep of dt */
  virtual void Step(float dt) = 0;
  /*! \brief advance by n substeps of dt; the stable rate is then the
   * largest over them (get_stable_step) */
  virtual void Steps(float dt, long n) {
    float most = 0.0f;
    for(long k = 0; k < n; k++) {
      Step(dt);
      if(std::isnan(stable_rate_) ||
         (!std::isnan(most) && stable_rate_ > most)) {
        most = stable_rate_;
      }
    }
    if(n > 0) {
      stable_rate_ = most;
    }
  }
  /*! \brief advance by duration in equal substeps no longer than
   * StableStep or get_stable_step; returns the number of substeps */
  long Advance(double duration);
  /*! \brief the longest substep (s) that keeps the particles of the last
   * substeps (the last call of Steps) stable: cfl times the smaller of h /
   * (c_i + |v_i|) and sqrt(h / |a_i|) over them, with c_i a liquid's sound
   * speed at its density (see the notes of the class); infinity before the
   * first substep. Throws if a particle's acceleration or density is not
   * finite */
  double get_stable_step() const;
  /*! \brief the particles and markers now */
  virtual void GetState(State& state) = 0;
  /*! \brief the positions, ids and kinds of the particles and markers now;
   * the other arrays are of their size, with nothing set (all of the state
   * unless a solver reads less, as the GPU's does) */
  virtual void GetPositions(State& state) {
    GetState(state);
  }

  /*! \brief the bodies' path from time t0, at start, to t1, at end (one
   * pose per body): the substeps from t0 on place the markers on it.
   * Without one, the markers stay where they are */
  void SetBodyPaths(const std::vector<BodyPose>& start,
                    const std::vector<BodyPose>& end, double t0, double t1);
  /*! \brief the time of the particles, from 0 or set_time */
  double get_time() const {
    return time_;
  }
  void set_time(double time) {
    time_ = time;
  }
  /*! \brief remove the particles of ids (State::RemoveParticles), such as
   * those that left the soil; the ids of the rest stay */
  virtual void RemoveParticles(const std::vector<uint32_t>& ids) = 0;
  /*! \brief move the fixed markers of ids to positions (one each, in the
   * frame of the positions), such as those under a terrain whose surface a
   * body deforms, and lift the particles out of the columns that rose
   * (State::MoveMarkers); throws if an id is not a fixed marker's. With a
   * duration of 0 the markers are placed there at once, at rest; with a
   * duration, each travels there from where it is at a constant velocity
   * over the substeps from now to duration later, the velocity of its wall
   * in the liquid's equations, and stays (Travel) */
  virtual void MoveMarkers(const std::vector<uint32_t>& ids,
                           const std::vector<std::array<float, 3>>& positions,
                           const std::vector<RaisedColumns>& raised,
                           double duration) = 0;
  /*! \brief lift the particles out of the columns of raised
   * (State::LiftParticles), such as those that the liquid's pressure pushed
   * under the surface of a soil */
  /*! \return the number of particles lifted */
  virtual size_t LiftParticles(const std::vector<RaisedColumns>& raised) = 0;
  /*! \brief the height grids of the terrains under the liquid, which no
   * particle crosses (Sweep), and the levels of their nodes (two per node,
   * HeightGrid::offset), level now at both ends of the interval */
  void SetHeightGrids(const std::vector<HeightGrid>& grids,
                      const std::vector<float>& levels);
  /*! \brief the nodes (index into the levels / 2, as HeightGrid::offset /
   * 2 + j nx + i) whose levels change to levels from t_begin, now, to
   * t_end: the surface blends from its levels now to these over the
   * substeps in between, and stays there after. Called before the substeps
   * of each interval, with no nodes when none change, so that the nodes of
   * the last interval stay at its end */
  void MoveHeights(const std::vector<uint32_t>& nodes,
                   const std::vector<float>& levels, double t_begin,
                   double t_end);
  /*! \brief the walls of the boxes of the liquid (WallStop) */
  void SetWalls(const std::vector<WallBox>& walls);
  const std::vector<WallBox>& get_walls() const {
    return walls_;
  }
  const std::vector<HeightGrid>& get_height_grids() const {
    return height_grids_;
  }
  /*! \brief the levels of the height grids, two per node */
  const std::vector<float>& get_height_levels() const {
    return height_levels_;
  }
  /*! \brief the blend of the height grids' levels at time (HeightGrid) */
  float HeightBlend(double time) const;
  /*! \brief the number of particles and markers */
  virtual size_t size() const = 0;
  /*! \brief set the bodies' impulses to zero */
  virtual void ClearImpulses() = 0;
  /*! \brief each body's impulse since ClearImpulses: force (N s) and
   * moment about the origin of the positions (N m s), in the frame of the
   * positions */
  virtual void GetImpulses(std::vector<std::array<double, 6>>& impulses) = 0;

  const Settings& get_settings() const {
    return settings_;
  }
  /*! \brief the number of particles and markers the hash table of the grid
   * is sized for (HashTableSize): those the solver was first made with */
  size_t get_table_count() const {
    return table_count_;
  }

  /*!
  \brief the state of the solver besides its particles and markers: the
  time, the bodies' paths, the height grids and their levels at both ends
  of the interval (MoveHeights), the walls, and the table count, which
  loading checks

  The particles and markers are saved with CheckpointState (of GetState).
  To continue from a checkpoint, the owner of the solver loads them and
  makes the solver again from them, with the table count saved here (the
  constructors' table_count), so that the grid hashes the cells as before
  and every sum runs in the same order however many particles were removed
  since; then it calls Checkpoint. The order of the particles is kept, and
  each substep starts from the particles and markers alone (the sort, the
  markers' stresses and the rates are made again), so the run continues as
  it would have, bit for bit. terrain::Sph::Checkpoint does so; another
  owner of a solver follows it, and a solver with state that one substep
  carries to the next (other than the particles' arrays) saves it in its
  own Checkpoint, after this one's.
  */
  virtual void Checkpoint(shift::core::checkpoint::Archive& archive);

protected:
  /*! \brief table_count: of the particles and markers the grid is sized
   * for, see get_table_count */
  Solver(const Settings& settings, const std::vector<Material>& materials,
         size_t bodies, size_t table_count)
    : settings_(settings), materials_(materials), bodies_(bodies),
      table_count_(table_count) {}

  /*! \brief the poses of the bodies at time, on their paths */
  void PosesAt(double time, std::vector<BodyPose>& poses) const;
  /*! \brief the levels of the height grids' nodes changed, each node's
   * at both ends of the interval (index into the levels / 2): for a solver
   * that keeps a copy of them */
  virtual void UploadHeights(const std::vector<uint32_t>& nodes) {
    (void)nodes;
  }
  /*! \brief the walls changed: for a solver that keeps a copy */
  virtual void UploadWalls() {}
  /*! \brief the particles that would cross the height grids in the substep
   * from time to time + dt swept (Sweep) from start to end */
  void SweepAll(double time, float dt,
                const std::vector<std::array<float, 4>>& start,
                std::vector<std::array<float, 4>>& end,
                std::vector<std::array<float, 4>>& v,
                const std::vector<uint32_t>& kind) const;

  Settings settings_;
  std::vector<Material> materials_;
  double time_ = 0.0;
  size_t bodies_ = 0;
  std::vector<BodyPose> path_start_, path_end_;
  double path_t0_ = 0.0, path_t1_ = 0.0;
  std::vector<HeightGrid> height_grids_;
  std::vector<float> height_levels_;
  std::vector<WallBox> walls_;
  /*! the nodes whose levels differ at the two ends of the interval */
  std::vector<uint32_t> height_moving_;
  double height_t0_ = 0.0, height_t1_ = 0.0;
  size_t table_count_ = 0;
  /*! the largest over the particles and the substeps of the last call of
   * Steps (or the last Step) of max((c_i + |v_i|) / h, sqrt(|a_i| / h))
   * (1/s), 0 before the first (get_stable_step) */
  float stable_rate_ = 0.0f;
};

} // namespace sph
} // namespace core
} // namespace shift

/* the ends of the bodies' paths (Solver::SetBodyPaths) are poses with no
accelerations, which only the poses Interpolate makes on a path have: a and
alpha are not part of a checkpoint */
template <>
struct shift::core::checkpoint::Layout<shift::core::sph::BodyPose> {
  using T = shift::core::sph::BodyPose;
  static void Describe(shift::core::checkpoint::Fields<T>& f) {
    f.Add("R", &T::R);
    f.Add("t", &T::t);
    f.Add("v", &T::v);
    f.Add("w", &T::w);
  }
};

template <>
struct shift::core::checkpoint::Layout<shift::core::sph::HeightGrid> {
  using T = shift::core::sph::HeightGrid;
  static void Describe(shift::core::checkpoint::Fields<T>& f) {
    f.Add("x0", &T::x0);
    f.Add("y0", &T::y0);
    f.Add("spacing", &T::spacing);
    f.Add("nx", &T::nx);
    f.Add("ny", &T::ny);
    f.Add("offset", &T::offset);
  }
};

template <>
struct shift::core::checkpoint::Layout<shift::core::sph::WallBox> {
  using T = shift::core::sph::WallBox;
  static void Describe(shift::core::checkpoint::Fields<T>& f) {
    f.Add("x0", &T::x0);
    f.Add("x1", &T::x1);
    f.Add("y0", &T::y0);
    f.Add("y1", &T::y1);
    f.Add("top", &T::top);
  }
};

template <>
struct shift::core::checkpoint::Layout<shift::core::sph::MarkerWay> {
  using T = shift::core::sph::MarkerWay;
  static void Describe(shift::core::checkpoint::Fields<T>& f) {
    f.Add("id", &T::id);
    f.Add("start", &T::start);
    f.Add("target", &T::target);
    f.Add("t0", &T::t0);
    f.Add("duration", &T::duration);
  }
};

#endif
