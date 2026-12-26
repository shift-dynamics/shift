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

A drop of one particle thrown off the water, as a wheel or a hull throws
spray, would bounce off the surface and skip along it: the liquid's
pressure has no tension, so the surface only pushes, and the drop's
compression as it meets the surface is given back as it leaves. A drop of
a particle's size merges into the water by flow finer than the particles,
which they do not resolve; its surface tension does nothing at that size
(a 6.5 cm drop at 5 m/s has a Weber number :math:`\rho v^2 d / \sigma`
of about 20 000). ``spray_viscosity`` stands for that flow: Monaghan's
viscosity of its :math:`\alpha` between a spray particle and any other,
approaching or receding, a viscosity :math:`\nu = \alpha h c / 10`
:cite:`monaghan2005`, which takes up the drop's speed into the surface and
along it as it meets it. A particle is spray when its kernel sum

.. math::

   \lambda_i = \sum_j \frac{m_j}{\rho_j} W(r_{ij}, h)

over the particles and markers around it, itself included, is below
``spray_kernel_sum``: :math:`\lambda_i` is 0.19 for a particle alone, two
or three together sum to 0.26 to 0.33, a level free surface to about 0.5,
and the inside of the liquid or a wall's side to 1, so that a value of 0.3
takes in drops of one or two particles and leaves the free surface, the
sloshing and the waves as they are (the slosh test gives the same frequency
with ``spray_viscosity`` 5). A spray particle's substep is also no longer
than :math:`0.125 h^2 / \nu` :cite:`morris1997`, which at ``cfl`` 0.25 and
:math:`\alpha = 5` is the sound's. Both default to 0, no spray; give them
together. In the test below a drop fired at 5 m/s onto a pool rises no
more than 3 cm above it with ``spray_viscosity`` 5, where it bounced 0.17
m without, and keeps a tenth of its speed along the surface, where it kept
nine tenths.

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
as it meets a wall at rest. In each substep the markers take the pressure
the liquid has after that substep's density update, as the particles do; a
marker that took the pressure of the substep before pushed less on water
coming at it than on water leaving it, and a lone drop left a wall faster
than it came. The force of the liquid on the markers is the
load on the body. The coupling is explicit, as that of :doc:`dem`: after each
accepted step of the integrator, the liquid advances to the time of the step
in substeps, the markers following their bodies from the step before (cubic
Hermite interpolation of the poses), and the mean force of the liquid over
those substeps acts on each body over the next step. Keep the integrator's
steps short (``hmax``) next to the periods of the bodies' motion that the
liquid feels.

The liquid advances by whole substeps: an accepted step of the integrator
shorter than a substep leaves the liquid and its loads as they are until the
steps since add up to a substep, so that the integrator's short steps cost
no more of the liquid than its long ones. The mean force of the particles
over a few substeps is noisy, and a load that jumps from step to step
shortens the steps of a variable step integrator. ``load_time_constant``
:math:`\tau` (s, default 0, none) passes each body's load through a first
order filter,

.. math::

   \tau \dot{f} = \bar{f} - f,
   \qquad
   f \leftarrow f + \left(1 - e^{-\Delta t / \tau}\right) (\bar{f} - f),

with :math:`\bar{f}` the mean load over a step :math:`\Delta t` and the
second form the exact solution over the step with :math:`\bar{f}` held.
The filter delays the load by about :math:`\tau`; keep it short next to the
periods of the bodies' motion, such as 10 ms for a vehicle wading.

Terrains
--------

Each of ``terrain`` bounds the liquid by the surface of a terrain (the ``terrain`` of the model file, see
:doc:`../model-file/model-file`) over a box ``x``, ``y`` of the inertial frame, such
as the bed and banks of a river:

.. code:: javascript

   "terrain": [{"terrain": "river", "x": [-6, 6], "y": [-15, 15],
                "top": -0.5}]

Under the surface, on the columns of the lattice of ``spacing`` over the
box, fixed wall markers lie from half a spacing under the surface
:math:`z_s` of a column, a spacing apart, down to ``marker_layers``
:math:`l` spacings under the deepest surface of the columns within
:math:`l` of it,

.. math::

   z_k = z_s + \left( k + \tfrac{1}{2} \right) s, \quad
   k = 0, 1, \ldots, \left\lceil \frac{\max_{|i' - i|, |j' - j| \le l}
   z_s(i', j') - z_s}{s} \right\rceil + l - 1,

with :math:`z` down and :math:`s` the spacing, so that a steep bank is a
wall :math:`l` layers thick with no gaps between its columns, as the bed
under the liquid is. The liquid meets these markers as it meets the walls
of a tank :cite:`adami2012`. Only the columns whose surface is at or under
``top`` (:math:`z_s \ge` ``top``) have markers: give ``top`` above the
highest the liquid reaches, and the dry ground above it costs nothing.
The particles of ``fill`` inside the box less than half a spacing above the
surface are left out, so a fill box over a whole river holds water only in
its channel. The surface is the terrain's along the inertial :math:`z`
axis, the terrain level or nearly so.

Where an SCM terrain lies in the box, such as an ``scm`` region of the
terrain (see :doc:`../model-file/model-file`), the markers follow its
surface as bodies deform it, so that the liquid flows into their ruts and
over the rims and none leaks under them. After each accepted step, the columns whose centres lie
within a node spacing of the nodes that changed are found; before the
particles next move, each column's markers are placed under its surface
again by the change :math:`\Delta z_s` at its centre, keeping their number,

.. math::

   z_k \leftarrow z_k + \Delta z_s .

The markers do not jump to their new places. Each travels there from where
it is at a steady speed over the substeps of the next step, of duration
:math:`\Delta t`, at the fraction of the way that the end of each substep
reaches,

.. math::

   \underline{x}(t) = \underline{x}_0 + \min\left(1,
   \frac{t - t_0}{\Delta t}\right) (\underline{x}_1 - \underline{x}_0),
   \quad \underline{v} = \frac{\underline{x}_1 - \underline{x}_0}{\Delta t},

and that velocity is the wall's in the liquid's equations, as a body's
markers have their body's: the liquid feels the soil move as it feels a body
move, rather than finding markers at rest in new places. They are at rest
from the substep after the way's end. Markers that jumped to their places at rest let much
more water through the soil behind the wheels of a vehicle fording a river
than travelling markers do, but travelling markers do not stop it: under a
wheel rolling or digging through the soil the markers still let water
through, in the rut behind the wheel. The markers give the liquid its
pressure on the soil and the soil's load from the liquid; the sweep below
keeps every particle above the soil.

``soil_tracking_time`` :math:`\tau` (s, default 0) makes the markers follow
the surface as a first order lag: over a step they close the share

.. math::

   1 - e^{-\Delta t / \tau}

of the distance to their places under it, and the columns still short of
them keep following over the steps after. With 0 they reach them in the
step. Keep it small next to the time a wheel takes to cross a column (the
spacing over its speed): a larger one lets the markers lag behind the soil
under a tyre, and opens the gap between the tyre's markers and the soil's
that the markers of a pressed column close (below).

Where the surface rose (:math:`\Delta z_s < 0`, :math:`z` down), the rim
of a rut, a particle of the column less than half a spacing above the new
surface is lifted to half a spacing above it at once, its speed into the
surface stopped, as the soil rising under it would lift it; the rising
markers alone, at the speed of a step's way, do not push all of them out.
On the GPU, only the markers that move and the columns that rose go to the
device: one pass writes the new positions, the time of the move and its
duration into a table of the fixed markers by id, a pass over the particles
starts each marker whose entry was written for this move on its way, a pass
at the start of each substep moves those on their way, and a pass lifts the
particles in the columns that rose. The
particles stay on the device, and the CPU's work grows with the number of
changed columns, not with the number of particles. A viewer playing a log back draws the markers where they
were at the start.

A body on an SCM terrain stands on its surface, its own markers half a
spacing inside its geometry, so half a spacing or more above the soil's top
markers: water caught in that gap under a wheel that sinks into the soil,
between the rims it bulldozes up, would be pushed through the soil's
markers and fall under the terrain. A wheel on a rigid terrain presses into
the terrain's markers, and leaves no water under it. So the markers of a
column a body presses (one within half a node's and half a lattice's spacing
of a node of the SCM terrain in contact) rise half a spacing, the top one
at the surface, and the body's markers meet them as they meet a rigid
terrain's; they go back down when the body leaves. The water rests a
spacing above the top marker, as everywhere.

No particle crosses a terrain's surface
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The markers hold the liquid by its pressure, which a particle can overcome.
The surface of each terrain under the liquid is therefore also a hard
boundary that no particle crosses at any instant: in each substep, after
the particles move, each particle's way is swept against the surface
(continuous collision detection). The surface is a height map, the level
:math:`z_{ij}` of the terrain at the nodes of a grid a spacing beyond the
box, bilinear in each cell: the nodes of the SCM terrain in the box where
it has one and lies level in the inertial frame, else nodes at half the
liquid's spacing. An SCM terrain's surface moves: after each accepted step
the nodes within a node spacing of the SCM nodes that changed are sampled
again, and over the step's substeps, from :math:`t_0` to :math:`t_1`, the
surface blends from the levels before to those after,

.. math::

   z_s(x, y, t) = (1 - \alpha)\, z_s^0(x, y) + \alpha\, z_s^1(x, y),
   \qquad \alpha = \frac{t - t_0}{t_1 - t_0}.

On the GPU the grid stays on the device: only the changed nodes go to it,
with their levels at both ends of the step, and a pass after the momentum
pass sweeps the particles. Both solvers find a point's place in the grid as
:math:`(x - x_0)\, h^{-1}`, with :math:`h^{-1}` rounded once, and interpolate
without fused operations, so that they round the surface alike: the GPU's
division is not correctly rounded, and some 600 cells into a grid its
rounding moved the surface by a micrometre on a slope.

A particle moves in a substep of duration :math:`\Delta t` from
:math:`\underline{x}_0` along a straight way to :math:`\underline{x}_1 =
\underline{x}_0 + \Delta t\, \underline{v}`, at the fraction
:math:`\tau \in [0, 1]` of the substep at :math:`\underline{x}(\tau) =
\underline{x}_0 + \tau (\underline{x}_1 - \underline{x}_0)`. With
:math:`z` down, the liquid lies where the gap

.. math::

   g(\tau) = z_s\big(x(\tau), y(\tau), t_0 + \tau \Delta t\big) - z(\tau)

is not negative. In each cell of the grid that the way crosses, :math:`g`
is a cubic in :math:`\tau`: the bilinear surface along a straight line is
a quadratic, blended linearly in time. The particle meets the surface at the
first root of :math:`g`, the time of impact of a point and a moving surface
found as a root of a cubic, as for cloth :cite:`provot1997,bridson2002`.
The cubic is fitted through four of its values in the cell, cut where its
derivative vanishes into pieces on which it is monotone, and the first
piece whose ends change sign from :math:`g \ge 0` to :math:`g < 0` is
bisected to the rounding of floats, keeping the end on the liquid's side.
At the root :math:`\tau^*` the particle is put on the surface, and the part
of its velocity into the surface relative to the surface's own velocity
:math:`\underline{w} = (0, 0, \partial z_s / \partial t)` is removed,
the tangential part kept: an inelastic contact without friction
:cite:`becker2009,ihmsen2010`,

.. math::

   \underline{n} = \frac{(z_{s,x},\, z_{s,y},\, -1)}{\sqrt{1 + z_{s,x}^2
   + z_{s,y}^2}}, \qquad
   v_n = (\underline{v} - \underline{w}) \cdot \underline{n}, \qquad
   \underline{v} \leftarrow \underline{v} - \min(v_n, 0)\,
   \underline{n},

with :math:`\underline{n}` the normal out of the soil into the liquid. The
particle goes the rest of the substep, :math:`(1 - \tau^*) \Delta t`, with
the velocity left, swept again, up to four times, and stops at the fourth
contact. Where the surface rises past a particle in the rest of the
substep, as soil pushed up under a tyre, the particle ends the substep on
the surface, its velocity into the surface removed in the same way: the
surface carries it. Removing a velocity's part along :math:`\underline{n}`
takes kinetic energy away relative to the surface and adds none. Off the
grid there is no surface.

A box with ``walls`` is closed in the same way below ``top``: a particle
inside the box at the start of a substep that would leave it through a
wall's plane is put on the plane and its velocity out through the wall is
removed. A particle on a wall that a leg along the surface took past one is
put back on the wall, and on or above the surface there.

The output ``particles_below_terrain`` counts the particles below a
terrain's surface, beyond the rounding of floats, each time the particles
are read: 0, a check of the sweep.

The liquid's domain is the terrains' boxes (``x`` by ``y``) and the box of
their fixed markers, a spacing beyond them, with no bound above. Over the
ground of a box that stands above ``top``, with no markers under it, a
particle stays in the domain, held above the ground by its surface: water a
vehicle carries out of a ford up a track is not lost until it leaves the
box. A particle out of the domain, one that went over the top of a wall or
off an open side of a box without walls, is lost to the liquid:
``get_lost_particles`` counts them each time the particles are read, as
at each output, with a warning the first time. They stay in the solver and
in the log, which keeps its number of particles; they are left out of the
liquid's centre and out of the liquid the viewer draws, so that a few of
them falling under the terrain do not stretch the grid of its field and
coarsen its voxels.

A stretch of a river is simulated in a box whose bed runs on past it, up
and down stream. ``walls`` (with ``top``) closes the box: fixed markers on
the columns of the lattice continued ``marker_layers`` rows outside each
side, from half a spacing under ``top`` down to ``marker_layers`` spacings
under the surface of the column, where that surface is under ``top`` (a
bank higher than the water has none). The walls would reflect the waves
that reach them, such as the bow wave of a vehicle wading, back into the
stretch. ``absorbing`` (m) lines the inside of the box's sides with a zone
of that width :math:`w` in which the velocity of each particle decays, over
a substep :math:`\Delta t`, by

.. math::

   \underline{v} \leftarrow e^{-k \Delta t} \underline{v}, \qquad
   k = k_{max} \left( \frac{d}{w} \right)^2, \qquad
   k_{max} = 4 \sqrt{\frac{|\underline{g}|}{w}},

with :math:`d` the depth into the zone from its inner edge: a sponge layer,
whose quadratic ramp takes up the waves with little reflection from its
inner edge :cite:`israeli1981`. One terrain at most has an absorbing zone.

.. code:: javascript

   "terrain": [{"terrain": "river", "x": [-15.5, 15.5], "y": [-19, 19],
                "top": -1.2, "walls": true, "absorbing": 3}],
   "still_water": {"level": 0, "x": [-60, 60], "y": [-180, 180]}

``still_water`` is the water of the river beyond the box, as the viewer
draws it: still, at the level ``level`` (:math:`z`, down), within ``x`` and
``y`` and outside the box of the first terrain, wherever the ground is under
the level. Nothing in the dynamics acts on it. The viewer draws it with the
liquid's optics, raster and ray traced, and in the ray tracer's field fades
the liquid's surface to the level across the absorbing zone (the field
:math:`\phi` of the particles becomes :math:`(1 - \sigma) \phi + \sigma
\phi_s`, with :math:`\sigma = 1 - d' / w` at the distance :math:`d'` from
the nearest side and :math:`\phi_s` the still water's), so that the two
surfaces meet without a seam. The sunlight reaches the bed under the still
water through its surface, by the Fresnel equations and absorbed along the
refracted path; the photons that make the caustics are traced through the
still water too, within ``caustic_reach`` of the box.

Waves on the still water
~~~~~~~~~~~~~~~~~~~~~~~~

The waves of the liquid's surface run on across the still water, which
carries the linear waves of an ideal fluid over the depth :math:`h(x, y)`
of the ground under its level. Its elevation :math:`\eta(x, y, t)` above
the level (up) advances by

.. math::
   :label: still-waves

   \frac{\partial^2 \eta}{\partial t^2} = -g\, G_h\, \eta,

with :math:`g = |\underline{g}|` and :math:`G_h` the operator that takes
the elevation to the vertical velocity of the water at its surface, whose
symbol for a wave of wavenumber :math:`k = |\underline{k}|` over a level
bed at the depth :math:`h` is :math:`k \tanh(k h)`
:cite:`craig1993,zakharov1968`; each wave then travels at the frequency of
linear theory,

.. math::
   :label: still-waves-dispersion

   \omega^2 = g k \tanh(k h),

in deep water and shallow :cite:`dean1991`, as in the iWave method of
:cite:`tessendorf2004`, of which :eq:`still-waves` is the form for any
depth. The elevation is held on a grid of cells of side :math:`\Delta x`
(``resolution``), zero padded to a power of two in each direction, and
:math:`G_h \eta` is computed by the fast Fourier transform
:cite:`cooley1965` for depths :math:`h_m` a factor of :math:`\sqrt{2}`
apart, between the least and the greatest depth of the cells, and
interpolated linearly in :math:`h` between the two that bracket the depth
of each cell. With the velocity :math:`\dot\eta`, a step :math:`\delta t`
is

.. math::

   \dot\eta \leftarrow \dot\eta - g\, \delta t\, G_h \eta, \qquad
   \eta \leftarrow \eta + \delta t\, \dot\eta,

which is stable for :math:`\omega_{max} \delta t < 2`, :math:`\omega_{max}`
the frequency :eq:`still-waves-dispersion` of the shortest wave of the
grid, :math:`k = \pi \sqrt{2} / \Delta x`, at the greatest depth;
:math:`\delta t = 0.5 / \omega_{max}`. The waves advance after each step
the integrator accepts, once the step has reached :math:`\delta t`, in
equal steps of at most :math:`\delta t` that end on its time; the
integrator's steps are not changed. Nothing in the dynamics feels them.

The waves are made by the liquid. Its surface is taken at the cells of the
grid in the absorbing zone of the box and a little deeper in, as the
highest point where the smoothed fraction of liquid,

.. math::

   \phi(\underline{x}) = \sum_j s^3\, W(|\underline{x} - \underline{x}_j|,
   h_s), \qquad h_s = \text{smoothing}\; h,

reaches :math:`1/2`, :math:`s` the spacing and :math:`h` the particles'
smoothing length; ``smoothing`` (1 by default) averages out the jitter of
the particles at the surface. The cells are as wide as the spacing by
default: the short waves the liquid makes then run on across the still
water, where cells of the smoothing length end them at the generation
zone in a visible edge. Its mean elevation at the first
step is taken as the liquid's rest and subtracted from it after. The waves
are drawn to the surface :math:`\eta_s` over a generation zone inside the
inner edge of the absorbing zone, and to the level at the sides of the
still water's extent, by relaxation :cite:`mayer1998,jacobsen2012`: after
each step

.. math::
   :label: still-waves-relaxation

   \eta \leftarrow (1 - \gamma)\, \eta + \gamma\, \eta_t, \qquad
   \dot\eta \leftarrow (1 - \gamma)\, \dot\eta + \gamma\, \dot\eta_t,
   \qquad \gamma = 1 - (1 - r(\chi))^{\delta t / \delta t_0}, \qquad
   r(\chi) = \frac{e^{\chi^{3.5}} - 1}{e - 1},

with :math:`\eta_t` the target (:math:`\eta_s`, interpolated in time
between the liquid's samples, and its rate, in the generation zone; zero
in the damping zone), :math:`\chi` from 0 at the side of the zone towards
the open water to 1 at its far side, and :math:`\delta t_0` the nominal
step, so that the blend does not depend on the step. In the generation
zone :math:`\chi = (w + w_g - d) / w_g`, :math:`d` the distance in from
the box's side, :math:`w` the absorbing zone's width and :math:`w_g`
``generation_width``; in the damping zone :math:`\chi = 1 - d_e /
w_d`, :math:`d_e` the distance in from the nearest side of the extent and
:math:`w_d` ``damping_width``. Cells deeper in the box, and those where the
ground is above the level, are held at the level (:math:`r = 1`).

The waves then meet the liquid at the box. The viewer fades the liquid's
surface to the still water's across the absorbing zone (:math:`\sigma`
above), and in the zone the still water's surface is the liquid's own up to
:math:`1 - r(\chi)` of the waves it has not yet followed: at the inner edge
of the absorbing zone (:math:`d = w`, :math:`\chi = 1`) the two are the
same, and across the zone the liquid's waves, which the absorbing zone
damps, fade while the still water's grow, the field

.. math::

   \phi = (1 - \sigma)\, \phi_l + \sigma\, \phi_s, \qquad
   \phi_s = \tfrac{1}{2} + \frac{z - (z_0 - \eta)}{2 \Delta z},

being continuous in :math:`d`, with :math:`\phi_l` the liquid's,
:math:`z_0` the level and :math:`\Delta z` the side of a voxel.
Waves that reach the sides of the extent leave through the damping zone
with a small reflection: a wave of 0.5 m in water 1 m deep, through a
damping zone 1 m wide, comes back with less than 3 % of its amplitude
(:source:`test/fluid/test_still_waves.cc`). The shore is held at the
level: waves reflect from the banks inside the extent, as from a wall.

.. code:: javascript

   "still_water": {"level": 0, "x": [-60, 60], "y": [-180, 180],
                   "waves": {"resolution": 0.1, "caustic_reach": 10}}

``waves`` is on by default with its defaults derived from the liquid: an
existing ``still_water`` gets waves with no change to the file, and
``"waves": {"enabled": false}`` keeps it level. The grid covers the cells
under the level within the extent, outside the box's interior deeper than
the generation zone; it holds at most :math:`2^{24}` cells, and a large
extent takes a coarser ``resolution``. The HDF5 logger records the waves
at each row (``wave_elevation``, see :doc:`../logging/logging`), and the
viewer draws the still water from the log, live and in playback.

The substep is ``cfl`` :math:`h / c`; the particles of 5 mm in the example,
at 20 m/s, take 81 μs substeps. No substep is longer than the particles of
the substep before allow :cite:`monaghan1994`,

.. math::

   \Delta t \le \mathrm{cfl} \, \min_i \left( \frac{h}{c_i + |\underline{v}_i|},
   \sqrt{\frac{h}{|\underline{a}_i|}} \right),
   \qquad
   c_i = c \left( \frac{\rho_i}{\rho_0} \right)^3,

with :math:`\underline{v}_i` and :math:`\underline{a}_i` the velocity and
acceleration of particle :math:`i` and :math:`c_i` the speed of sound of a
liquid at its density, :math:`c_i^2 = dp / d\rho` of Tait's equation (a
soil's is its own). In still and flowing water the bound is the
substep of the sound speed, a few percent shorter; where a body squeezes
water against a wall or the ground, such as a tyre driving out of the
liquid's box over its wall, the water is compressed and accelerated far past
the rest, and the substeps shorten until it has flowed out of the gap. At the
substep of the sound speed alone its pressure grew faster than one substep
resolves, and threw it off at hundreds of metres per second.

Drawing
-------

The viewer draws the liquid as clear water, of refractive index 1.333 at the
d line (587.6 nm) and Abbe number 55.7, which bends red, green and blue
light by slightly different angles (dispersion), and of the absorption of
pure water :cite:`pope1997`, which tints deep water blue; a liquid's ``absorption`` gives other
coefficients of red, green and blue light (1/m), such as those of a river,
whose dissolved organic matter absorbs blue light most, tinting it brown
and green :cite:`kirk2011`. Its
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

A tire whose contact is in the liquid (within two spacings of a particle,
or under the still water's level) raises no dust (``--dust``), nor does
soil a body presses down there. Leaving the liquid, a tire whose wheel a
wetness sensor tracks raises the share :math:`1 - w` of its dust,
:math:`w` the water on its tread (``<wheel>_tread_wetness``); any other
raises none for the next 10 m it rolls, its dust then rising to the full
over another 10 m as the tread dries.

On dry ground the air lofts the fine dust a wheel loosens only where the
friction velocity of the air the vehicle drags over the ground exceeds the
threshold of the soil :cite:`shao2000`; the soil the tread throws knocks
more dust loose where it lands, in proportion to its kinetic energy
:cite:`shao1993,kok2012`. Moist ground raises less: its surface material's
``moisture`` :math:`w` (percent by mass of the dry soil) beyond what its
clay holds, :math:`w' = 0.0014\,c^2 + 0.17\,c` of the clay :math:`c`
percent, raises the threshold :math:`u_{*t}` by the factor
:math:`\sqrt{1 + 1.21 (w - w')^{0.68}}` :cite:`fecan1999`, and the dust the
impacts free falls as :math:`(u_{*t,\mathrm{dry}} / u_{*t})^2`, the energy
to free a particle growing as the force that binds it, of which the
threshold's square is the measure :cite:`shao2000`. Both are continuous in
the moisture: the dust falls smoothly as the ground gets wetter. A vehicle crawling out of the water at walking
pace raises no cloud, only low clods, and its dust rises with its speed, as
measured on unpaved roads :cite:`gillies2005`.

A wetness sensor (:ref:`sensors`) tracks where the liquid and its spray
wet the surfaces of bodies and how they dry off; the viewer draws those
surfaces wet, live and in playback.

An HDF5 logger records the liquid's particles at each output time
(``/sph_fluid`` of the log, see :doc:`../logging/logging`), and the viewer
opens the log and draws the liquid from it without simulating it again, so
that a long run is rendered from different views, raster and ray traced,
from one simulation.

.. code:: bash

   # the tank of the example after 6 s, cut along its length, ray traced
   build/shift/main/shift examples/fluid/tank_slosh.json --image slosh.png \
     --time 6 --samples 256 --view 90,15 --frame 0,0,-0.08,0.12 \
     --section z-x,+,0

``--liquid-leaks X0,X1,Y0,Y1[,TRAIL]``, with ``--particle-spheres``, draws
a liquid's particles in the box :math:`x_0 \le x \le x_1`,
:math:`y_0 \le y \le y_1` of the inertial frame from an HDF5 log, to show
where water reaches the soil. It reads the log's marker record
(``marker_xy``, ``marker_index``, ``marker_z``, ``marker_row_start``; see
:doc:`../logging/logging`) for the markers' depths at each output time, and
colours each particle by where it is against the markers of its column:

.. list-table::
   :header-rows: 1

   * - Drawn
     - Meaning
   * - pale and small
     - free liquid, above the column's top marker
   * - orange
     - among the markers, between the top and the deepest marker
   * - red
     - under the column's deepest marker, in the soil
   * - red and large, with a trail
     - a particle that is under the deepest marker at some time of the log,
       drawn so throughout, with where it was over the ``TRAIL`` seconds
       before (0.5 s if not given)
   * - small grey points
     - the markers in the box; the top marker of a column a body presses
       is cyan
   * - dotted lines, yellow points
     - the grid of an SCM terrain in the box, and the centres of the
       columns on its surface

.. code:: bash

   # where the water goes under the soil behind the left front wheel
   build/shift/main/shift jltv_ford.h5 --image leaks.png --time 5.3 \
     --particle-spheres --liquid-leaks -11,-8,0,2,0.5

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

Each of ``terrain``, and ``still_water``:

.. shift-parameters:: shift/core/force_module/sph_fluid.cc
   :function: SphFluidTerrain::DeclareParameters

.. shift-parameters:: shift/core/force_module/sph_fluid.cc
   :function: SphFluidStillWater::DeclareParameters

``waves`` of ``still_water``:

.. shift-parameters:: shift/core/sph/still_waves.cc
   :function: sph::StillWaves::DeclareParameters

Examples and tests
------------------

* :source:`examples/fluid/tank_slosh.json`: water 10 cm deep in a tank 50 by
  20 cm, about 80,000 particles, driven along its length on a prismatic joint,
  its position held by a PID controller to a sine of 1 cm at 0.93 Hz, near
  the first sloshing mode of the water.
* :source:`test/fluid/test_sph_fluid_load_filter.cc`: the filtered load on
  a tank, after ten time constants, is the mean load of the water's impulse
  over them; with the integrator's steps a third of a substep, the water
  waits them out, ends within a substep of the integrator and puts about
  the same impulse on the tank as with long steps.
* :source:`test/fluid/test_sph_fluid_walls.cc`: the absorbing zone's ramp;
  the walls close a box on a bed that runs on past it, two layers of
  columns from ``top`` to under the bed, none on a bank above ``top``.
* :source:`test/test_liquid_field.cc` (``StillWaterBeyondTheBox``): past the
  box the field is the still water's, 1 under the level and 1/2 on it, and
  joins the liquid's on the box's side; deeper in than the absorbing zone it
  is the liquid's own.
* :source:`test/fluid/test_still_waves.cc`: a train of waves driven over
  the generation zone runs across the still water at the wavenumber of
  :eq:`still-waves-dispersion` (within 1 % in deep water and at a depth
  between two of the :math:`h_m`, within 2 % in shallow water), with the
  amplitude of the drive (within 10 %), less than 3 % of it reflected from
  the damping zone and the inner edge of the generation zone at the drive;
  two runs give the same waves.
* :source:`test/fluid/test_still_waves_playback.cc`: the waves made by SPH
  water in a pond are logged at each row, the same in two runs, and the
  viewer shows the row of the time it shows, going back and forth.
* :source:`test/test_liquid_field.cc` (``StillWaterWavesBeyondTheBox``):
  past the box the field is 1/2 on the waves' surface.
* :source:`test/fluid/test_sph_fluid_scm.cc`: water over an SCM terrain a
  plate presses: the markers follow the rut and no water goes under it; the
  GPU moves the markers as the CPU does, in any order, twice in a step, and
  on their way over two substeps; a stream at no pressure, stretched as one
  falling into a tyre's wake, stays over moved columns; a patch of the soil
  lowered under water at rest travels down at the speed of its way, the
  water following it with no void and none under it; with
  ``soil_tracking_time`` the markers lag the surface by
  :math:`e^{-t / \tau}`; particles fired at 10 m/s into a height grid, at
  rest or rising and sinking under them, are never below it after a
  substep and leave it no faster than it moves, and on the grid at rest
  none gains energy; a wheel rolling or digging in at 30 % slip through the
  soil under water leaves no particle below the soil and none lost, at
  every millisecond.
* :source:`test/fluid/test_sph_fluid_terrain.cc`: the markers under a cliff
  reach under its foot; the fill under a slope is left out; water in a pool
  of a basic terrain, filled from a box over all of it, stays in the pool at
  rest; the liquid's domain is the terrain's box over its rim, ground with
  no markers under it.
* :source:`test/fluid/test_sph_fluid.cc`: water at rest in a tank carries its
  weight onto the tank (within 0.3 %); the GPU solver does the CPU's
  arithmetic in a tank that accelerates; water in a tank 20 cm long and 10 cm
  deep, nudged, sloshes at 1.882 Hz, the frequency of the first mode of linear
  theory being 1.892 Hz, :math:`\omega^2 = g k \tanh(k d)`, :math:`k = \pi /
  L` :cite:`ibrahim2005`; a drop thrown at a wall at 5 and 10 m/s leaves it
  no more than 4 % faster than it came; a drop fired at 5 m/s onto a pool,
  straight down and at a slant, merges into it with ``spray_viscosity`` 5,
  on the CPU and the GPU alike.

Water at rest keeps a little motion near its free surface, as its particles
settle from their lattice (a root mean square speed of about 3 % of
:math:`\sqrt{g d}`), which nothing damps without artificial viscosity.
