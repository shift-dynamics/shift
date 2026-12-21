Regolith of an asteroid
=======================

A bed of regolith like the surface of the asteroid Bennu, for the impact of
a probe at low speed: 93,742 rocks of 3 to 25 mm, convex hulls, in a bed
30 cm wide, 50 cm long and 15 cm deep, in Bennu's gravity of
7e-5 m/s² (the ``dem`` force module). The models are too large to keep in
the repository, so ``asteroid-bed`` (``make_bed.cc``, built with *Shift*)
writes them::

  build/examples/asteroid/asteroid-bed --output ../bed
  cd ../bed
  ../shift/build-release/shift/main/shift-cli settle.json
  ../shift/build-release/shift/main/shift-cli relax.json
  ../shift/build-release/examples/asteroid/asteroid-rest settle.json relaxed.csv relaxed_rest.csv
  ../shift/build-release/shift/main/shift-cli bennu.json
  ../shift/build-release/examples/asteroid/asteroid-rest settle.json bennu.csv bennu_rest.csv
  ../shift/build-release/shift/main/shift-cli hold.json
  ../shift/build-release/shift/main/shift-cli impact.json

Write them outside ``examples``: every model in it is run by the tests.

The rocks
---------

The sizes are 22 bins 1 mm wide, by the diameter of the sphere of a rock's
volume, from 3 to 25 mm. Their numbers follow a power law of the volume,
dN/dD ∝ D^-3.6, converted from the slope of Bennu's rocks counted on its
surface, -2.6, and fill 11,700 cm³ of solid, 0.52 of the bed (a porosity of
0.48). Each rock is one of ``--prototypes`` (18) shapes at its bin's mean
size: the convex hull of 14 to 18 points on an ellipsoid, each moved
radially by up to 15 %, of the aspect ratios of rubble-pile rocks,
b/a ~ N(0.71, 0.13) in [0.45, 0.98] and c/a ~ N(0.48, 0.11) in
[0.25, b/a]. The hull of so few points is not its ellipsoid, so the
ellipsoid is corrected until the hull itself has the ratios drawn
(``shift::core::dem::RockPointsOfAspect``). The rocks are of 2200 kg/m³,
Young's modulus 5 MPa, Poisson's ratio 0.35, restitution 0.6 and friction
0.5, without rolling resistance or cohesion; the walls and floor have
restitution 0.3.

The models
----------

``asteroid-bed`` turns each rock at random and places the rocks apart, the
largest first, in a column over the bed's floor (``particles.csv``,
``shift::core::dem::PlaceParticles``). Then four models, each filled from
the particles the one before saved:

* ``settle.json``: the rocks fall and settle in 1 m/s² for 3 s, and are
  saved to ``settled.csv``;
* ``relax.json``: in 0.01 m/s² for 0.1 s, with the rocks within 1 cm of the
  floor frozen, a rough floor; saved to ``relaxed.csv``;
* ``bennu.json``: in Bennu's gravity for 0.1 s, from ``relaxed_rest.csv``;
  saved to ``bennu.csv``;
* ``hold.json``: in Bennu's gravity for 1 s, from ``bennu_rest.csv``;
  saved to ``bed.csv``, the bed for the probe.

Settling in Bennu's gravity itself would take some 65 s of simulated time.
In 1 m/s² the bed's weight compresses it, and the elastic energy of the
compression is let go within 0.1 s of a drop in gravity. In 0.01 m/s² the
rocks it throws up seldom meet, so the energy lasts: in a tenth of the bed,
the kinetic energy rises from 5e-7 J to 1e-4 J in the first 0.1 s, and
falls by only a fifth in each 0.1 s after, while the bed loosens. The
rocks are therefore stopped after each step of gravity:
``asteroid-rest`` (``rest_bed.cc``) writes a saved bed again with every
rock at rest, for the next model to start from. The energy of the
compression goes as gravity to the power 5/3, so the second step, to
Bennu's gravity, lets go of a small part of it, and ``hold.json`` shows
the bed staying at rest.

The impact
----------

``impact.json`` starts from ``bed.csv``: the probe, a cube 5 cm on a side
of 200 g, of the rocks' stiffness, on a float joint, which the rocks touch
on the triangles of its box (see the ``bodies`` of the ``dem`` module). It
is turned at random and spins at 2π rad/s about a random axis, of a
generator of its own, so that the bed is the same whatever the probe. Its
center heads down along x at 45° from the vertical at 10 cm/s, and its
lowest corner starts 1 cm above the bed's nominal surface, over the middle
of the floor. The bed keeps its floor but not its side walls, which would
hold the rocks thrown up over the bed in the column above it: the rocks
within the largest bounding radius of each side, all those that touch it,
are frozen instead, a wall of the bed's own rocks no higher than the bed,
and the rocks thrown up fly out over its edges. The integrator's steps are at most two of the rocks'
substeps, so that the rocks' load on the probe is little behind it. The
probe's motion is logged to ``impact_probe.csv`` every 0.01 s, the whole
run, the rocks too, to ``impact.h5``, and the rocks at the end saved to
``impact.csv``. The viewer plays the impact back from the log without
simulating it again::

  ../shift/build-release/shift/main/shift impact.h5

``--probe-speed``, ``--probe-angle``,
``--probe-spin``, ``--probe-restitution`` (0.6, between the probe and the
rocks) and ``--impact-time`` (2 s) set the impact.

``asteroid-report`` (``report_bed.cc``) tells how a bed lies: the height
of its surface, its solid fraction by depth and how fast its rocks still
move. It loads a model for the rocks' shapes and reports on the particles the
model starts from, or on a file saved by another::

  ../shift/build-release/examples/asteroid/asteroid-report relax.json
  ../shift/build-release/examples/asteroid/asteroid-report bennu.json --particles bed.csv

``--fraction`` writes a smaller bed, of a fraction of the rocks on that
fraction of the floor, as deep, to try the models quickly: 0.1 is about
9,400 rocks on 15.8 by 9.5 cm. ``asteroid-bed --help`` lists the options.
