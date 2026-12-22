.. title:: Liquids (SPH)

Liquids (SPH)
=============

``"type": "sph_fluid"`` models a liquid, such as water in a tank, as particles
of smoothed particle hydrodynamics (SPH), and couples the liquid to bodies of
the model: a body holds or meets the liquid by markers under the surface of its
collision geometry, and the pressure of the liquid on them pushes on the body.
The particles run on the GPU, or on the CPU for a few thousand of them.

.. code:: javascript

   {"type": "sph_fluid", "name": "water", "device": "gpu", "spacing": 0.005,
    "sound_speed": 20,
    "materials": [{"name": "water", "density": 1000, "viscosity": 0.001}],
    "fill": [{"material": "water", "min": [-0.25, -0.1, -0.1],
              "max": [0.25, 0.1, 0]}],
    "bodies": [{"body": "tank"}]}

Positions are in the inertial frame, and gravity is the model's.

The liquid
----------

The liquid is weakly compressible :cite:`monaghan1994`: its pressure follows its
density :math:`\rho` by Tait's equation,

.. math::

   p = B \left[ \left( \frac{\rho}{\rho_0} \right)^\gamma - 1 \right], \quad
   B = \frac{\rho_0 c^2}{\gamma}, \quad \gamma = 7,

with the density at rest :math:`\rho_0` and the speed of sound :math:`c`,
``sound_speed``. A real liquid's speed of sound would make the steps very
short; a speed some ten times the fastest flow keeps the density within about
one percent of :math:`\rho_0`, which is as good as incompressible for the
motion of the liquid. For sloshing in a tank of depth :math:`d`, the speed of
a shallow-water wave, :math:`\sqrt{g d}`, is a measure of the fastest flow.

The stress of a particle is :math:`-p \mathbf{I} + 2 \mu \dot{\mathbf{e}}'`,
with the dynamic viscosity :math:`\mu`, ``viscosity``, and the deviatoric
strain rate :math:`\dot{\mathbf{e}}'`. The density is no less than
:math:`\rho_0`: the pressure is never negative, and a free surface does not
pull particles to it. The density changes by the continuity equation with the
diffusive term of delta-SPH :cite:`molteni2009`, less the difference of the
hydrostatic densities :cite:`fourtakas2019`,

.. math::

   \frac{d \rho_i}{d t} = \sum_j m_j \left( \underline{v}_i - \underline{v}_j
   \right) \cdot \nabla_i W_{ij} + \delta h c \sum_j 2 \left( \rho_j - \rho_i -
   \rho^H_{ji} \right) \frac{\underline{r}_{ji} \cdot \nabla_i W_{ij}}{r_{ij}^2}
   \frac{m_j}{\rho_j},

   \rho^H_{ji} = \rho_0 \left[ \left( 1 + \frac{\rho_0 \underline{g} \cdot
   \underline{r}_{ji}}{B} \right)^{1/\gamma} - 1 \right],

over the particles of the liquid, with :math:`\underline{r}_{ji} =
\underline{x}_j - \underline{x}_i`, the Wendland kernel :math:`W` of
smoothing length :math:`h` (``smoothing_ratio`` times ``spacing``), and
:math:`\delta`, ``density_diffusion``. The diffusion smooths the noise of the
pressure; without its hydrostatic part, it would also smooth the increase of
the density with depth and move water at rest.

Monaghan's artificial viscosity, ``artificial_viscosity``, adds a kinematic
viscosity of about :math:`\alpha h c / 10`, which for water is hundreds of
times its own: it damps sloshing and raises its frequency (by 1.4 % at
:math:`\alpha = 0.01` in the test below). The default is 0, the
delta-SPH diffusion alone keeping the pressure smooth.

Each of ``fill`` places particles on a lattice of ``spacing``, at the centres
of the cells of a box, at rest and at the hydrostatic pressure of the liquid
above them, from half a spacing above the top particles.

Tanks and bodies
----------------

Each of ``bodies`` holds or meets the liquid with markers: points of the body
on a lattice of ``spacing``, ``marker_layers`` spacings deep under the surface
of its collision geometry (all of it, or that of the names in ``geometry``).
A tank is a body whose collision geometry is boxes, its floor and walls, at
least ``marker_layers`` spacings thick, with the ``fill`` inside them. Give
the boxes ``"contact": false`` unless they also touch other bodies.

The markers take the pressure of the liquid around them, extrapolated with
gravity less their own acceleration :cite:`adami2012`, so that the liquid
meets a wall that accelerates, such as that of a tank driven back and forth,
as it meets a wall at rest. The force of the liquid on the markers is the
load on the body. The coupling is explicit, as that of :doc:`dem`: after each
accepted step of the integrator, the liquid advances to the time of the step
in substeps, the markers following their bodies from the step before (cubic
Hermite interpolation of the poses), and the mean force of the liquid over
those substeps acts on each body over the next step. Keep the integrator's
steps short (``hmax``) next to the periods of the bodies' motion that the
liquid feels.

The substep is ``cfl`` :math:`h / c`; the particles of 5 mm in the example,
at 20 m/s, take 81 μs substeps.

Drawing
-------

The viewer draws the liquid as clear water, of refractive index 1.333 at the
d line (587.6 nm) and Abbe number 55.7, which bends red, green and blue
light by slightly different angles (dispersion), and of the absorption of
pure water :cite:`pope1997`, which tints deep water blue. Its
surface reflects by the Fresnel equations. The rasterizer finds the surface
and the thickness of the water in screen space and refracts the scene behind
it as through a slab of that thickness. The ray tracer finds the surface in
a grid of the smoothed density of the particles, follows each ray through
it by Snell's law, one of red, green or blue at a time, and traces light
from the sun through the water onto the surfaces under it, where it focuses
into caustics. The grid's field is the sum of the particles' kernels with the
smoothing length of the simulation widened by ``--liquid-smoothing FACTOR``
(default 1.5), which smooths the jitter of the particles at the free surface;
the markers on the walls add their kernels where the water wets them, so
that the surface reaches the walls and the corners between them. The *Section* box (see :doc:`../getting-started/getting-started`)
cuts the liquid as it cuts solids. A pattern behind the water, such as the
grid on the tank of the example, shows the refraction.

.. code:: bash

   # the tank of the example after 6 s, cut along its length, ray traced
   build/shift/main/shift examples/fluid/tank_slosh.json --image slosh.png \
     --time 6 --samples 256 --view 90,15 --frame 0,0,-0.08,0.12 \
     --section z-x,+,0

Parameters
----------

.. shift-parameters:: shift/core/force_module/sph_fluid.cc
   :function: force_module::SphFluid::DeclareParameters
   :exclude: name, type, active

Each of ``materials``, ``fill`` and ``bodies``:

.. shift-parameters:: shift/core/force_module/sph_fluid.cc
   :function: SphFluidMaterial::DeclareParameters

.. shift-parameters:: shift/core/force_module/sph_fluid.cc
   :function: SphFluidFill::DeclareParameters

.. shift-parameters:: shift/core/force_module/sph_fluid.cc
   :function: SphFluidBody::DeclareParameters

Examples and tests
------------------

* :source:`examples/fluid/tank_slosh.json`: water 10 cm deep in a tank 50 by
  20 cm, about 80,000 particles, driven along its length on a prismatic joint,
  its position held by a PID controller to a sine of 1 cm at 0.93 Hz, near
  the first sloshing mode of the water.
* :source:`test/fluid/test_sph_fluid.cc`: water at rest in a tank carries its
  weight onto the tank (within 0.3 %); the GPU solver does the CPU's
  arithmetic in a tank that accelerates; water in a tank 20 cm long and 10 cm
  deep, nudged, sloshes at 1.882 Hz, the frequency of the first mode of linear
  theory being 1.892 Hz, :math:`\omega^2 = g k \tanh(k d)`, :math:`k = \pi /
  L` :cite:`ibrahim2005`.

Water at rest keeps a little motion near its free surface, as its particles
settle from their lattice (a root mean square speed of about 3 % of
:math:`\sqrt{g d}`), which nothing damps without artificial viscosity.
