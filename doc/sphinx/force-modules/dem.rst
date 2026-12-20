.. title:: Particles (DEM)

Particles (DEM)
===============

``"type": "dem"`` models a granular material, such as gravel, ore or seeds,
as rigid particles that touch and rub on each other (the discrete element
method), and couples the particles to bodies of the model: the particles touch a
body on the triangles of its geometry and push back on it. The particles run on
the GPU, or on the CPU for a few thousand of them. The contact law, the
integration of the particles, the search for contacts and the coupling are
described on the theory page :doc:`../contact/dem`.

.. code:: javascript

   {"type": "dem", "name": "gravel", "device": "gpu",
    "materials": [{"name": "rock", "youngs_modulus": 1e8,
                   "poisson_ratio": 0.3, "restitution": 0.4,
                   "friction": 0.6, "rolling_resistance": 0.05}],
    "particles": [{"name": "pebble", "radius": 0.01, "material": "rock",
                "mass": 0.011}],
    "fill": [{"particle": "pebble", "min": [-0.5, -0.5, -0.5],
              "max": [0.5, 0.5, -0.02], "spacing": 0.025, "jitter": 0.1}],
    "walls": [{"normal": [0, 0, -1], "offset": 0, "material": "rock"}],
    "bodies": [{"body": "bucket", "geometry": ["bucket_mesh"],
                "material": "rock"}]}

Positions and directions are in the inertial frame, and gravity is the
model's.

.. _dem_particle_shapes:

Particle shapes
---------------

.. figure:: ../images/examples/dem_particle_shapes.jpg
   :width: 100%

   The three kinds of particle, from left to right: a sphere, a clump of 12
   spheres and a convex hull, resting on a floor
   (:source:`examples/dem/particle_shapes.json`). The clump's spheres fill the
   hull of the same rock and have its mass and inertia.

Each of ``particles`` names a shape of particle, which ``fill`` places many
times. A shape is one of three kinds; one model can mix all three, and each
kind touches the others.

**A sphere** has a ``radius``, a ``material``, and a ``mass`` (or a
``density`` for it). It is the cheapest particle: one contact per pair, the
contact law of :ref:`dem_contact`, and no orientation to keep. Round particles
roll freely, so give them ``rolling_resistance`` in their material to stand
in for the interlocking of angular particles.

.. code:: javascript

    {"name": "bead", "radius": 0.005, "material": "glass", "mass": 0.0013}

**A clump** is a set of ``spheres``, rigid together, each with its own
``center`` (in the clump's principal axes, from its center of mass),
``radius`` and ``material``. The clump has a ``mass`` and the principal
moments of ``inertia`` about its center of mass, stated as for a body,
because the spheres overlap and their own masses do not add up to the
clump's. Each sphere touches as a sphere, so a clump takes both contact
methods, SMC and NSC, and approximates any shape, convex or not, with
enough spheres. Its surface is lumpy, and its smallest spheres set the
substep. ``mesh`` names a mesh file that the viewer draws in place of the
spheres, in the same coordinates (see :ref:`dem_particles`).

.. code:: javascript

    {"name": "pair", "mass": 0.0018, "inertia": [1.6e-8, 3.4e-8, 3.4e-8],
     "spheres": [{"center": [-0.003, 0, 0], "radius": 0.004, "material": "glass"},
                 {"center": [0.003, 0, 0], "radius": 0.004, "material": "glass"}]}

**A convex hull** is the hull of the vertices of the mesh file ``hull``,
given in the particle's principal axes from its center of mass, with its
``material``, ``mass`` and ``inertia``. Its flat faces and sharp edges touch
as they are: hulls touch each other, spheres and walls where their shapes
overlap (see :ref:`dem_hulls`), and the triangles of bodies (see
:ref:`dem_hull_triangle`). A hull has at most 32 vertices, 64 faces and 12
vertices on a face. Hulls take SMC only.

.. code:: javascript

    {"name": "rock_00", "hull": "rock_00.obj", "material": "granite",
     "mass": 0.000781, "inertia": [5.44e-09, 5.01e-09, 6.43e-09]}

Choose the kind by what the particles' shape must do:

* Spheres, for round particles (glass beads, seeds, shot), or wherever the
  bulk behavior can be calibrated with friction and rolling resistance
  alone. They are the fastest, and the only kind tested at a million
  particles.
* Hulls, for angular particles (gravel, ore, crushed rock) with SMC. A hull
  touches with one contact per pair, at the substep a sphere of its size
  would take: 100,000 rocks settled for 1.5 s in 173 s on an NVIDIA RTX
  5060 Ti, where clumps of the same rocks, each 12 spheres of about 1 mm
  that need a substep some six times shorter, took 3981 s.
* Clumps, for elongated or non-convex particles, and for angular particles that
  need NSC.

The mass and inertia in the model file are the particle's own, as for a body
(see :ref:`dem_particles`); *Shift* does not compute them from a density for a
clump or a hull. To make them, ``shift::core::dem::Template::OfHull`` in C++
takes the points of a hull and a density and returns the hull in its
principal axes with its mass and inertia; ``Template::ClumpOfHull`` fills
such a hull with spheres; ``RockPoints`` generates the points of a
random rock from a seed, either of a mean size or on an ellipsoid of given
semi-axes, each point moved radially by up to a given fraction; and
``RockPointsOfAspect`` those of a rock of unit volume whose hull has given
aspect ratios b/a and c/a (``Hull::Aspect``), since the hull of a few
points differs from its ellipsoid. ``PlaceParticles`` places particles, turned
as given, apart from each other in a box, to fill from (see
:source:`shift/core/dem/dem.h`). The benchmark
``dem_rocks`` (:source:`test/dem/test_dem_model.cc`) uses them to write a
model of 16 rocks, and :source:`examples/asteroid/make_bed.cc` the models
of a bed of 93,742 rocks of 22 sizes.

Bodies
------

Each of ``bodies`` names a body of the model and the ``geometry`` the particles
touch. A body's ``geometry`` names its mesh geometry (type ``mesh``), whose
triangles the particles touch as they are, or its collision geometry of type
``convex_hull`` or ``box``, whose hull they touch: a box's from its half
extents, a convex hull's from its half extents or else from the body's mesh.
Set ``"contact": false`` on collision geometry that only the particles should
touch. A sphere lists at most ``max_triangles`` triangles near it (24, at
most 32): a hull fitted to a fine mesh, its triangles thin or many meeting at
a vertex, can bring more within reach of one sphere, which stops the
simulation with an error; fit the hull to a coarser mesh.

The particles advance after each accepted step of the integrator, in substeps,
and their mean load on each body over those substeps acts on the body over
the next step. The load is therefore a step behind the body: keep the
integrator's steps no longer than a few of the particles' substeps with its
``hmax`` (see :ref:`dem_bodies`), or a light body rattles on stiff particles.
The substep is printed when the simulation starts.

Contact method: SMC or NSC
--------------------------

``contact_method`` chooses how the particles touch, for the whole module:

* ``"smc"``, the default (smooth contact): particles overlap slightly, and a
  spring and damper on the overlap give the force (Hertz–Mindlin, see
  :ref:`dem_contact`). The substep resolves each collision: it is
  ``step_fraction`` (default 0.2) of the shorter of the Rayleigh time and
  the time of a collision at ``max_speed``, both of the least mass a
  contact meets, which for a slender hull is a small part of its mass, or
  ``step`` if given.
* ``"nsc"`` (non-smooth contact): the particles are rigid, and each step
  finds the impulses that keep them from overlapping, with Coulomb friction
  and rolling resistance as limits on them, as Chrono's ``ChSystemNSC``
  does (see :ref:`dem_nsc`). It needs no stiffness: the step (``step``, by
  default a tenth of the smallest radius at ``max_speed``) is set by how far
  a particle moves in it, not by the duration of a collision. Each step is an
  iterative solve over all the contacts, set by ``nsc_solver``,
  ``nsc_iterations`` (default 100) and ``nsc_relaxation``;
  ``recovery_speed`` and ``min_bounce_speed`` set how fast overlaps are
  undone and which collisions bounce.

.. code:: javascript

   {"type": "dem", "name": "gravel", "device": "gpu",
    "contact_method": "nsc", "nsc_solver": "apgd", "nsc_iterations": 100,
    ...}

``nsc_solver`` is one of:

* ``"apgd"``, the default (accelerated projected gradient descent), on the
  CPU or the GPU. It converges in far fewer iterations than the others
  where a body rests on particles or particles stand in a tall column; 100 are
  enough in the tests.
* ``"jacobi"`` (projected Jacobi, with mass splitting), on the CPU or the
  GPU. An iteration is the cheapest on the GPU, but it needs some four
  times APGD's iterations.
* ``"gauss_seidel"`` (projected Gauss–Seidel, one contact after another),
  on the CPU only, for small problems; it needs thousands of iterations
  where masses differ much.

A body on the particles takes part in each step's solve with its mass and
inertia, and its impulse is applied to it in full over the integrator's
steps; keep the same ``hmax`` as with SMC. On an NVIDIA RTX 5060 Ti a step
of 100 iterations of APGD takes 16 ms for 1000 particles, against 53 ms on one
core of the CPU, and 89 ms for 64 000 particles; below about ten thousand
particles the GPU's time is mostly the cost of starting its passes.

.. list-table:: The two methods on the tests (CPU, release build for the bed and column)
    :header-rows: 1

    * - test
      - SMC
      - NSC (APGD)
    * - plate on particles: plate above the top particle
      - a radius less the overlap, 8.4 mm/s at the end, 4.1 s (debug)
      - a radius, 4.3 mm/s at the end, 28.8 s (debug)
    * - wedge: edge below the bed top
      - 20.6 mm, 2.3 s (debug)
      - 23.1 mm, 51.9 s (debug)
    * - bed of 1000 beads, :math:`\mu_r` 0.05: height, time
      - 91.6 mm, 2.25 s
      - 97.5 mm, 21.4 s
    * - column collapse, :math:`\mu_r` 0.05: runout, time
      - 455 mm, 2.2 s
      - 334 mm, 19.6 s
    * - column collapse, no rolling resistance: runout, time
      - 484 mm, 2.0 s
      - 485 mm, 22.4 s

In these tests NSC takes 8 to 22 times as long as SMC on the CPU, rests a
plate on the particles without overlap, packs a bed a few percent looser, and
holds particles more firmly with rolling resistance; without rolling
resistance the two agree on the collapse of a column. The recommendations
that follow from them:

* **Use SMC by default.** It is an order of magnitude faster, runs to a
  million particles on the GPU, is the only method for convex hulls, and its
  parameters (Young's modulus, restitution) are measurable properties of the
  material.
* **Use NSC** where the particles must not overlap (a body resting on particles
  sits exactly on them), where a stiff material would force an SMC substep
  far shorter than the motion needs, or to check an SMC result with a
  second method. Use spheres or clumps, with ``"nsc_solver": "apgd"``; try
  ``"jacobi"`` on the GPU for many particles, with more iterations.
* **Calibrate rolling resistance per method.** The two methods resist
  rolling differently: SMC applies a moment of :math:`\mu_r |f_n| r^*`
  against the rolling, which waits a collision's duration and lets a particle
  rock, while NSC finds a moment impulse up to :math:`\mu_r r^* \gamma_n`
  that holds a particle still at once, as static friction does (see
  :ref:`dem_nsc`). The same :math:`\mu_r` therefore holds particles more
  firmly with NSC.

Particles of many sizes
-----------------------

Particles of a wide range of sizes need room for more neighbors: a sphere lists
every particle within the margin of it, so a large particle among small ones
lists as many as fit around it, some 200 for a particle 20 mm in radius among
particles of 3 mm, where a particle among others of its own size lists 12 to 16.
Raise ``max_neighbors`` (at most 8192) to the most the largest particle needs; a
sphere with more than ``max_neighbors`` stops the simulation with an error
that gives the number. On the GPU the room for neighbors follows the
neighbors found, 40 bytes each, and grows as they need, so that
``max_neighbors`` costs no memory: 100,000 particles with 40 neighbors each
take 160 MB of the GPU's memory, whatever ``max_neighbors``. The CPU gives
each sphere room for ``max_neighbors``, 20 bytes a neighbor.

Frozen particles
----------------

``frozen`` lists boxes, each a ``min`` and a ``max`` corner in the inertial
frame. Particles whose centers are in a box at the start are frozen: they stay
where they are, at rest, and the particles that touch them meet a particle of
infinite mass, as at a wall. A layer of frozen particles is a rough floor or
wall, of the particles' own shapes and material. A file written by ``save``
names the frozen particles in a last column, ``frozen``, and a ``fill`` from
the file freezes them again, so the boxes need not be repeated. Frozen
particles take ``"contact_method": "smc"`` only.

.. code:: javascript

   "frozen": [{"min": [-0.15, -0.25, -0.01], "max": [0.15, 0.25, 0.0]}]

.. _dem_self_gravity:

Gravity between the particles
-----------------------------

``"self_gravity": true`` adds the gravity of the particles on each other, for
clouds of rocks and rubble piles in space, where the model's ``gravity`` is
usually zero. It is off unless asked for. Each step, before the particles
move, particle :math:`i` gains the velocity

.. math::

   \Delta\underline{v}_i = h \sum_{j \ne i}
   \frac{g\, m_j\, \underline{d}_{ij}}{\left(d_{ij}^2 + \epsilon^2\right)^{3/2}},
   \qquad \underline{d}_{ij} = \underline{x}_j - \underline{x}_i,

of the substep :math:`h`, the ``gravitational_constant`` :math:`g`
(6.674e-11 m³/(kg s²) unless given), the mass :math:`m_j` and center of mass
:math:`\underline{x}_j` of every other particle, and the ``softening`` length
:math:`\epsilon` (0 unless given) :cite:`aarseth2003`. Each particle is a
point mass at its center of mass, which is exact for uniform spheres that
do not overlap: contact keeps the centers apart, so the softening, which
bounds the force as two centers meet, is rarely needed. Frozen particles
attract the others and do not move.

By default the sum is taken over a Barnes-Hut tree :cite:`barnes1986`, in
:math:`N \log N` time, so that clouds of a million particles are practical.
The particles are sorted along a Morton curve and built into a binary radix
tree :cite:`karras2012`. Each node keeps the mass, center of mass,
quadrupole and bounding box of its particles. A node far enough from a particle
acts as its monopole and quadrupole; a near one is opened, down to groups
of 16 particles, which are summed pair by pair. ``opening_angle``
:math:`\theta` (0.5 unless given) sets what is far: the node's center of
mass is farther than :math:`l/\theta + \delta` from the particles, of the
longest side :math:`l` of its box and the distance :math:`\delta` of the
center of mass from the box's center. The error of the force falls about
as :math:`\theta^4`: on a Plummer sphere of 6000 particles its root mean
square is 1.8e-3 at 1, 2.1e-4 at 0.5 and 2.6e-5 at 0.3. On the GPU, the
particles of each node of at most 64 walk the tree together, judging each node against
their common box, 64 nodes at a time :cite:`bedorf2012`. On an RTX 5060 Ti
an evaluation takes 7.6 ms for 10⁵ particles and 87 ms for 10⁶ at an opening
angle of 0.5, and 4.3 and 52 ms at 0.7; every pair of 10⁵ particles takes
39 ms. ``"opening_angle": 0`` sums
every pair instead, exactly, in :math:`N^2` time :cite:`nyland2007`. Up to
about 5000 particles it is the faster of the two: building the tree has a
cost of its own, about 0.2 ms an evaluation however few the particles.

Gravity changes far more slowly than the contacts, so ``gravity_interval``
:math:`k` (1 unless given) evaluates it every :math:`k` substeps and
applies the same accelerations in between. The sums are in a fixed order
without atomic additions of floats, so a run on the GPU gives the same
result every time, and the CPU solver does the same arithmetic. The tree's
forces between two particles are not exactly equal and opposite, so momentum
is kept to the error of the tree.

:source:`examples/dem/gravity_cloud/gravity_cloud.json` is a cloud of 100
convex hull rocks, 5 to 11 m across, turning slowly in space, that falls
together into a spinning rubble pile over about three hours. The program
``build-release/examples/dem/dem-gravity-cloud`` writes it, its rocks and
its particles, from a seed; ``--help`` lists the cloud's options.

.. _dem_aggregates:

Aggregates and checks against theory
------------------------------------

``build-release/examples/dem/dem-aggregates MODEL.json RECORDING.h5`` reads
the HDF5 log of a run and reports its aggregates, the groups of particles that
hang together. Two particles are linked when their centers are no farther
apart than the sum of their bounding radii (times ``--link``), and an
aggregate is all the particles linked to one another through others. Each is
described as a rigid body: its angular velocity is
:math:`\bar{I}^{-1} \underline{h}`, of its angular momentum
:math:`\underline{h}` and inertia :math:`\bar{I}` about its center of mass,
and its semi-axes :math:`a \ge b \ge c` are those of the uniform ellipsoid of
its mass :math:`m` and principal moments of inertia
:math:`I_1 \le I_2 \le I_3`,

.. math::

   a^2 = \frac{5}{2m}\left(I_2 + I_3 - I_1\right), \quad
   b^2 = \frac{5}{2m}\left(I_1 + I_3 - I_2\right), \quad
   c^2 = \frac{5}{2m}\left(I_1 + I_2 - I_3\right).

The orbit of each pair is that of two point masses through their present
positions and velocities. The energy is the kinetic energy of the particles and
the gravitational energy of every pair; the energy stored in contacts pressed
together is not counted. ``--csv`` writes the energy, the angular momentum and
the heaviest aggregates over time.

``build-release/examples/dem/dem-gravity-check`` compares the simulation with
results known from theory:

* ``orbit``: two spheres on an orbit of eccentricity 0.5, against Kepler's.
* ``collapse``: particles spread evenly over a sphere, falling together from
  rest. Every shell of dust comes to the share :math:`\cos^2 \eta` of its
  radius at the time :math:`t = \frac{2}{\pi}\left(\eta + \frac{1}{2} \sin 2\eta
  \right) t_f`, with the free-fall time
  :math:`t_f = \sqrt{3\pi / (32\, g \rho)}` of the density :math:`\rho`.
* ``plummer``: a star cluster in equilibrium (Plummer's model), which keeps
  its energy and its half-mass radius.
* ``spin``: piles of spheres set turning at once at fractions of the rate
  :math:`\Omega_0 = \sqrt{4\pi g \rho / 3}` at which the equator of a sphere
  is weightless.

The limit for ``spin`` follows from the mean stress in a uniform sphere of
radius :math:`R`. The virial theorem gives the mean pressure along the axis,
:math:`p_z`, and across it, :math:`p_x`:

.. math::

   p_z = \frac{\rho R^2}{5} \Omega_0^2, \qquad
   p_x = \frac{\rho R^2}{5} \left(\Omega_0^2 - \Omega^2\right).

A material without cohesion, of friction angle :math:`\phi`, yields where the
ratio of the least to the greatest principal pressure falls to
:math:`(1 - \sin\phi) / (1 + \sin\phi)` (Mohr-Coulomb), so that the sphere
keeps its shape up to

.. math::

   \frac{\Omega}{\Omega_0} = \sqrt{\frac{2 \sin\phi}{1 + \sin\phi}},

0.71 at a friction angle of 20°, 0.82 at 30° and 0.88 at 40°. Spheres without
friction flatten instead until they turn at about the rate of a liquid
spheroid of their shape (Maclaurin's), which the program prints beside theirs.
The friction angle of a pile is not the coefficient of friction of its
particles: the packing sets it as well.

Settling and filling
--------------------

Particles placed on a lattice are loosely packed and fall into place when the
simulation starts. To start from a settled bed, run a model that only lets
the particles settle, with ``"save": "settled.csv"``: at its end (or at
``save_time``) it writes every particle to that file, in the model's
directory: its shape, position, orientation and velocities, as comma
separated values. A ``fill`` of another model then names the file in place
of a lattice, ``{"file": "settled.csv"}``, and its particles start exactly as
they were saved. The history of their contacts is not saved, so particles that
friction held on a slope may slip a little at the start. Keep bodies out of
reach of the settling particles (for example, start them high on their joint
with ``initial_displacement``), or the particles settle under their load.

Viewing the particles
---------------------

The viewer (``build-release/shift/main/shift``) draws the particles while the
model runs and when you play it back: its spheres as they are, or its hull
or ``mesh``, flat shaded, covered with a photograph of rock projected along
the particle's axes, about one tile across the particle, each shape of particle
in its own tint of the rock (pale, buff, gray, tan, dark gray, brown, in turn).
At each output time it records every particle's position, orientation and
velocities, 64 bytes a particle, so 10 000 particles over 1 000 output times
take 640 MB; lengthen ``time_step`` for long runs of many particles. Playback
interpolates the particles between output times. **Run** continues from the
particles shown, without the history of their contacts (the tangential spring of
each contact starts again from zero), and **Reset** returns them to where the
``fill`` placed them. An HDF5 log holds the particles of each row (see
:doc:`../logging/logging`), which the viewer plays back; a log without them
shows the particles where they were placed. The walls are not drawn; give the
fixed body mesh geometry to show a container.

Parameters
----------

.. shift-parameters:: shift/core/force_module/dem.cc
   :function: force_module::Dem::DeclareParameters
   :exclude: name, type, active

Each of ``materials``:

.. shift-parameters:: shift/core/force_module/dem.cc
   :function: DemMaterial::DeclareParameters

Each of ``pairs``:

.. shift-parameters:: shift/core/force_module/dem.cc
   :function: DemMaterialPair::DeclareParameters

Each of ``particles``, a sphere, a clump of ``spheres`` or a ``hull``:

.. shift-parameters:: shift/core/force_module/dem.cc
   :function: DemParticle::DeclareParameters

.. shift-parameters:: shift/core/force_module/dem.cc
   :function: DemSphere::DeclareParameters

Each of ``fill``, ``frozen``, ``walls`` and ``bodies``:

.. shift-parameters:: shift/core/force_module/dem.cc
   :function: DemFill::DeclareParameters

.. shift-parameters:: shift/core/force_module/dem.cc
   :function: DemFrozen::DeclareParameters

.. shift-parameters:: shift/core/force_module/dem.cc
   :function: DemWall::DeclareParameters

.. shift-parameters:: shift/core/force_module/dem.cc
   :function: DemBody::DeclareParameters

Examples and tests
------------------

* :source:`examples/dem/plate_on_particles.json`: a plate on a vertical slide
  drops onto a bed of beads and clumps and comes to rest on it.
* :source:`examples/dem/particle_shapes.json`: a sphere, a clump and a convex
  hull side by side on a floor (the figure above).
* :source:`test/dem/test_dem.cc` (the particles alone and against bodies whose
  motion is given: restitution, Hertz's overlap, rolling, momentum, a sphere
  resting on a body's triangles, a moving body pushing a sphere, the GPU
  against the CPU; with NSC, a rebound with restitution, rolling down a
  slope and held by rolling resistance, sliding with Coulomb friction,
  momentum in a collision; and on the GPU, APGD and Jacobi against the CPU,
  alone and with a body of mass, and particles settling the same twice; convex
  hulls: a cube's mass properties, a rock's hull and its clump, a cube
  resting flat on the floor and on another cube, momentum in collisions of
  rocks and a sphere, a cube resting on a body's triangles as on a wall and
  pushed by a moving body, and the GPU against the CPU, alone and with a
  body), :source:`test/dem/test_dem_model.cc` (a plate in a model resting
  on a layer of particles for 0.05 s, its weight carried by them; saving the
  particles and filling from the file; particles of a hull and a clump drawn as
  a mesh, read from a file), :source:`test/dem/test_dem_aggregates.cc`
  (aggregates, their shapes, spins and orbits, and the energy of particles
  under their own gravity) and :source:`test/dem/test_dem_playback.cc` (the
  particles in the viewer: played back forward and back, Reset repeating the
  run, Run from the particles shown).
  These check behavior and take a few
  seconds in all.
* The long simulations in these files run with the benchmark ``dem_heavy``
  instead (``meson test -C build --benchmark dem_heavy``): particles settling
  in a box, with SMC and NSC on the CPU and with NSC on the GPU; a stack at
  rest without overlap under each NSC solver; rocks settling in a box; the
  plate dropped onto the particles and coming to rest on them, with SMC and
  with NSC on the CPU and the GPU, and the GPU against the CPU with it;
  settled particles staying at rest; and a wedge, the convex hull of its mesh,
  splitting a bed of beads, with SMC and NSC.
* Benchmarks, not run with the tests, each run with
  ``meson test -C build --benchmark <name>``: ``dem_heavy`` (above),
  ``dem_speed`` (the GPU solver
  alone on up to 885,000 particles), ``dem_rock`` (a rock of 41 kg, the convex
  hull of a lumpy ellipsoid's mesh, thrown into 186,000 beads, 0.3 s),
  ``dem_million`` (a million beads falling into place, 0.05 s) and
  ``dem_rocks`` (100,000 convex hull rocks of 16 shapes about 1 cm across
  settling for 1.5 s from a lattice, then a block of 20 kg dropped on them
  from 0.1 m, making a crater, 0.5 s). On an
  NVIDIA RTX 5060 Ti in the debug build, a substep takes 2.8 ms with the rock
  and 3.8 ms with a million beads. In the release build ``dem_rocks`` takes
  about 5 minutes: 3.4 ms a substep of 29 µs while the rocks settle, and
  7 ms with the block, whose integrator steps of at most 40 µs each bring
  the GPU's results back (the block sinks 32 mm below the top of the bed
  and still creeps at 1.4 cm/s at the end). ``dem_nsc`` runs the bed and the column
  of the table above with each method and solver, on the CPU, and
  ``dem_nsc_gpu`` times APGD and Jacobi on the GPU against the CPU for up
  to 64 000 particles.
