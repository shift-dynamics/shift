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
  ../shift/build-release/shift/main/shift-cli bennu.json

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
largest first, in a column over the bed's floor (``grains.csv``,
``shift::core::dem::PlaceGrains``). Then three models, each filled from
the grains the one before saved:

* ``settle.json``: the rocks fall and settle in 1 m/s², and are saved to
  ``settled.csv``;
* ``relax.json``: in 0.01 m/s², with the rocks within 1 cm of the floor
  frozen, a rough floor; saved to ``relaxed.csv``;
* ``bennu.json``: in Bennu's gravity; saved to ``bed.csv``, the bed for the
  probe.

Settling in Bennu's gravity itself would take some 65 s of simulated time.
In 1 m/s² the bed's weight compresses it, and the elastic energy of that
compression, let go at once in Bennu's gravity, would throw rocks up at
some 3 mm/s, centimeters there; gravity is therefore lowered in two steps,
each of which lets the rocks come to rest.

``asteroid-report`` (``report_bed.cc``) tells how a bed lies: the height
of its surface, its solid fraction by depth and how fast its rocks still
move. It loads a model for the rocks' shapes and reports on the grains the
model starts from, or on a file saved by another::

  ../shift/build-release/examples/asteroid/asteroid-report relax.json
  ../shift/build-release/examples/asteroid/asteroid-report bennu.json --grains bed.csv

``--fraction`` writes a smaller bed, of a fraction of the rocks on that
fraction of the floor, as deep, to try the models quickly: 0.1 is about
9,400 rocks on 15.8 by 9.5 cm. ``asteroid-bed --help`` lists the options.
