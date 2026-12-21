.. _examples:
.. title:: Examples

Examples
========

The :tree:`examples` directory holds runnable models. Every one of them is
also a test: ``meson test -C build`` loads each model in ``examples/`` and
simulates its first 0.1 s (a few large collision models are kept as
benchmarks, run in full with ``meson test -C build --benchmark``). Run any of them from the top of
the repository, without changing to its folder:

.. code:: bash

   build/shift/main/shift-cli examples/force_modules/belt.json

or open it in the viewer:

.. code:: bash

   build/shift/main/shift examples/force_modules/belt.json

The vehicles made from downloaded 3D models, and the environments (terrain,
scenery and sky) to drive them in, are in repositories of their own,
`vehicles <https://github.com/shift-dynamics/vehicles>`__ and
`environments <https://github.com/shift-dynamics/environments>`__, and
larger mechanisms, the Strandbeest and a ratchet with STEP parts, in
`mechanisms <https://github.com/shift-dynamics/mechanisms>`__. Each
vehicle model holds the vehicle alone; a model file includes it beside an
environment (see :ref:`model-file`).
`demo <https://github.com/shift-dynamics/demo>`__ holds the scenes that
combine them, such as the rows below that link to it, and
`shift-pkg <https://github.com/shift-dynamics/shift-pkg>`__ holds Shift and
all of these repositories as meson subprojects.

Force modules, sensors and controllers
--------------------------------------

.. list-table::
   :header-rows: 1
   :widths: 30 25 45

   * -
     - model
     - shows
   * - .. image:: ../images/examples/bushing.jpg
          :width: 220px
          :alt: bushing
     - :source:`examples/force_modules/bushing.json`
     - :doc:`../force-modules/bushing`: the front left suspension of the
       vehicle model, with its control arm on two bushings
   * - .. image:: ../images/examples/rubber_mount.jpg
          :width: 220px
          :alt: rubber_mount
     - :source:`examples/force_modules/rubber_mount.json`
     - :doc:`../force-modules/rubber-mount`: an engine on two rubber mounts,
       with hardening and two Maxwell elements per coordinate
   * - .. image:: ../images/examples/beam.jpg
          :width: 220px
          :alt: beam
     - :source:`examples/force_modules/beam.json`
     - :doc:`../force-modules/beam`: a cantilevered steel tube as a chain
       of four beam elements, with a mass at its tip
   * - .. image:: ../images/examples/belt.jpg
          :width: 220px
          :alt: belt
     - :source:`examples/force_modules/belt.json`
     - :doc:`../force-modules/belt`, :ref:`sensors`, :ref:`controllers`:
       an accessory drive with a backside tensioner, belt slip, and PID
       speed control of the crankshaft
   * - .. image:: ../images/examples/excavator.jpg
          :width: 220px
          :alt: excavator
     - :source:`examples/excavator/excavator.json`
     - :doc:`../force-modules/hydraulic-cylinder`: a 30 t excavator with
       four cylinders, starting held, through a dig cycle; CSV and HDF5
       logs of the cylinders' pressures and forces
   * - .. image:: ../images/examples/excavator_drive.jpg
          :width: 220px
          :alt: excavator_drive
     - :source:`examples/excavator/excavator_drive.json`
     - :doc:`../force-modules/soil`, :ref:`controllers`: the excavator on
       tracks of 46 STEP links each, driven forward, turned on the spot and
       stopped over dry sand by PID speed control of the sprockets (a
       benchmark: it is not run in the regular tests)
   * - .. image:: ../images/examples/vehicle_control.jpg
          :width: 220px
          :alt: vehicle_control
     - :tree:`examples/vehicle`
     - :doc:`../force-modules/tire`, sensors and PID controllers: a
       passenger car with Fiala, PAC2002 or Iowa tires, on flat ground or a
       rally stage (``vehicle_control.json``, ``vehicle_control_magic.json``,
       ``vehicle_control_iowa.json``, ``vehicle_terrain.json``,
       ``vehicle_terrain_iowa.json``), and single tires (``tire_fiala.json``,
       ``tire_pac2002.json``, ``tire_iowa.json``)
   * - .. image:: ../images/examples/raptor.jpg
          :width: 220px
          :alt: raptor
     - `vehicles: offroad/raptor/raptor.json <https://github.com/shift-dynamics/vehicles/blob/master/offroad/raptor/raptor.json>`__
     - a full-size pickup truck, 55 bodies and 70 joints: double wishbone
       front suspension, a live rear axle and Fiala tires, driven by a
       powertrain around a route of schedules for the throttle, gears,
       brakes and steering (model by VTX, CC-BY-NC-SA-4.0, see its
       `readme <https://github.com/shift-dynamics/vehicles/blob/master/offroad/raptor/readme.rst>`__)
   * - .. image:: ../images/examples/polo_r_wrc.jpg
          :width: 220px
          :alt: polo_r_wrc
     - `vehicles: offroad/polo_r_wrc/polo_r_wrc.json <https://github.com/shift-dynamics/vehicles/blob/master/offroad/polo_r_wrc/polo_r_wrc.json>`__
     - a World Rally Car, 43 bodies and 55 joints: McPherson struts at all four
       corners, added to a body-only source model, Iowa tires and a four wheel
       drive powertrain after the published figures (six speed sequential,
       fixed drive to front and rear limited slip differentials);
       ``polo_r_wrc_suspension.json`` leaves off the body shell to show
       the suspension at work (model by amogusstrikesback2, CC-BY-4.0, see its
       `readme <https://github.com/shift-dynamics/vehicles/blob/master/offroad/polo_r_wrc/readme.rst>`__)
   * - .. image:: ../images/examples/polo_r_wrc_suspension.jpg
          :width: 220px
          :alt: polo_r_wrc_suspension
     - `vehicles: offroad/polo_r_wrc/polo_r_wrc_suspension.json <https://github.com/shift-dynamics/vehicles/blob/master/offroad/polo_r_wrc/polo_r_wrc_suspension.json>`__
     - the Polo R WRC without its body shell at 8 s: the struts, lower arms,
       tie rods and halfshafts follow the wheels over the stage
   * - .. image:: ../images/examples/m1a2.jpg
          :width: 220px
          :alt: m1a2
     - `vehicles: military/m1a2 <https://github.com/shift-dynamics/vehicles/tree/master/military/m1a2>`__
     - :doc:`../force-modules/track` and :doc:`../force-modules/contact`: a
       62 t tank on two tracks of 78 links, seven road wheels a side on
       torsion bar road arms, driven by its sprockets away from rest and into
       a right turn; contact on primitive shapes (``m1a2.json``) or on STEP
       surfaces (``m1a2_step.json``). The masses, springs and track are
       estimates (model by coderslava402, CC-BY-4.0, see its
       `readme <https://github.com/shift-dynamics/vehicles/blob/master/military/m1a2/readme.rst>`__)
   * - .. image:: ../images/examples/collision_50.jpg
          :width: 220px
          :alt: collision_50
     - :tree:`examples/collision`
     - :doc:`../force-modules/contact`: pairs of spheres, ellipsoids,
       planes and convex hulls, and piles of 5 to 5000 bodies

Mechanisms
----------

.. list-table::
   :header-rows: 1
   :widths: 30 25 45

   * -
     - model
     - shows
   * - .. image:: ../images/examples/double_pendulum.jpg
          :width: 220px
          :alt: double_pendulum
     - :source:`examples/pendulum/pendulum.json`,
       :source:`examples/pendulum/double_pendulum.json`
     - the smallest models; the starting point of :ref:`getting-started`
   * - .. image:: ../images/examples/slider_crank.jpg
          :width: 220px
          :alt: slider_crank
     - :tree:`examples/slider_crank`
     - a slider-crank, and variants split into two or three kinematic
       substructures
   * - .. image:: ../images/examples/flex_slider_crank.jpg
          :width: 220px
          :alt: flex_slider_crank
     - :tree:`examples/flex`
     - a slider-crank whose steel connecting rod is a flexible body
       (``modal``) made from its STEP solid; its bending drawn 300 times
       as large
   * - .. image:: ../images/examples/delta_robot.jpg
          :width: 220px
          :alt: delta_robot
     - :source:`examples/flex/delta_robot.json`
     - a delta robot picking and placing, its three titanium upper arms
       and six lower rods nodal flexible bodies that bend as the effector
       accelerates
   * - .. image:: ../images/examples/bricard.jpg
          :width: 220px
          :alt: bricard
     - :tree:`examples/bricard`
     - Bricard's paradoxical linkage, which no single joint can drive
       through its whole range: *Shift* repartitions its coordinates as it
       moves
   * - .. image:: ../images/examples/klann_linkage.jpg
          :width: 220px
          :alt: klann_linkage
     - :source:`examples/klann_linkage/klann_linkage.json`
     - Klann's walking linkage, a planar multiloop mechanism
   * - .. image:: ../images/examples/klann_walker.jpg
          :width: 220px
          :alt: klann_walker
     - :source:`examples/klann_linkage/klann_walker.json`
     - a walker on eight Klann legs, generated by
       :source:`examples/klann_linkage/make_klann_walker.py`: five meshing
       gears on each side (gear joints, with idlers) tie the front, center
       and rear crank shafts together, so one PID controller on the center
       shaft drives all eight legs; the feet walk on a ground plane through
       the :doc:`../force-modules/contact` model, with contact only on the
       foot cylinders
   * - .. image:: ../images/examples/screw_and_gear.jpg
          :width: 220px
          :alt: screw_and_gear
     - :source:`examples/joints/screw_and_gear.json`
     - the screw and gear joints (see :ref:`model-file`): a train of four
       gears with involute teeth, each pair meshed by a gear joint that
       closes a loop, and a right-handed and a left-handed threaded rod
       turning through nuts on screw joints
   * - .. image:: ../images/examples/sarrus.jpg
          :width: 220px
          :alt: sarrus
     - :source:`examples/sarrus/sarrus.json`
     - the Sarrus linkage, a spatial multiloop mechanism
   * - .. image:: ../images/examples/brake.jpg
          :width: 220px
          :alt: brake
     - :tree:`examples/brake`
     - a bicycle caliper brake, with three loops and one degree of freedom
   * - .. image:: ../images/examples/abiflexx_d4_1300.jpg
          :width: 220px
          :alt: abiflexx_d4_1300
     - :source:`examples/abiflexx_d4_1300/abiflexx_d4_1300.json`
     - a delta robot: 3 revolute and 12 spherical joints, 39 degrees of
       freedom
   * - .. image:: ../images/examples/kuka_iiwa.jpg
          :width: 220px
          :alt: kuka_iiwa
     - :source:`examples/kuka_lbr_iiwa_14_r820/kuka_iiwa.json`
     - a 7-axis collaborative robot arm
   * - .. image:: ../images/examples/kuka_iiwa_gripper.jpg
          :width: 220px
          :alt: kuka_iiwa_gripper
     - :source:`examples/kuka_lbr_iiwa_14_r820/kuka_iiwa_gripper.json`
     - the arm with a Franka Hand gripper: a branched tree, solved by the
       articulated-body algorithm
   * - .. image:: ../images/examples/excavator_simple.jpg
          :width: 220px
          :alt: excavator_simple
     - :source:`examples/excavator/excavator_simple.json`
     - the excavator linkage alone: five loops in three substructures

Geometry and terrain
--------------------

.. list-table::
   :header-rows: 1
   :widths: 30 25 45

   * -
     - model
     - shows
   * - .. image:: ../images/examples/terrain.jpg
          :width: 220px
          :alt: terrain
     - :tree:`examples/terrain`
     - Bricard's linkage over an elevation map, with asphalt, concrete and
       sand textures
   * - .. image:: ../images/examples/cad_parts.jpg
          :width: 220px
          :alt: cad_parts
     - :source:`examples/cad/cad_parts.json`
     - the exact geometry of STEP parts and an assembly, drawn from their
       surfaces
   * - .. image:: ../images/examples/track_loop.jpg
          :width: 220px
          :alt: track_loop
     - :source:`examples/cad/track_loop.json`
     - a track of 44 links around a drive sprocket and an idler, resting on
       soft, damped ground, with the sprocket driven at 1 rad/s by a PID controller:
       contact between the exact STEP surfaces of the links and wheels (a
       benchmark: it is not run in the regular tests)
   * - .. image:: ../images/examples/track_frame.jpg
          :width: 220px
          :alt: track_frame
     - :source:`examples/cad/track_frame.json`
     - the same track on the track frame of half of a 20 t excavator, with
       five track rollers and a carrier roller, on a float joint and held up
       only by the track on soft, damped ground, so the sprocket drives it
       along (a benchmark)
   * - .. image:: ../images/examples/ratchet.jpg
          :width: 220px
          :alt: ratchet
     - `mechanisms: ratchet/ratchet.json <https://github.com/shift-dynamics/mechanisms/blob/master/ratchet/ratchet.json>`__
     - a ratchet that winds a torsion spring one tooth at a time, its pawls
       in contact with the wheel on the exact surfaces of the STEP parts (see
       its `readme <https://github.com/shift-dynamics/mechanisms/blob/master/ratchet/readme.rst>`__)
   * - .. image:: ../images/examples/dem_particle_shapes.jpg
          :width: 220px
          :alt: dem_particle_shapes
     - :source:`examples/dem/particle_shapes.json`
     - :doc:`../force-modules/dem`: the three kinds of particle, a sphere, a
       clump of spheres and a convex hull, settling on a floor
   * - .. image:: ../images/examples/cube.jpg
          :width: 220px
          :alt: cube
     - :tree:`examples/scripting`
     - building a model file from Python (``cube.py``, ``shift.py``)

Regolith of an asteroid
-----------------------

.. raw:: html

    <video src="../_static/asteroid_impact_section.webm" width="640" controls>
    </video>

.. raw:: html

    <video src="../_static/asteroid_impact_speed.webm" width="640" controls>
    </video>

:tree:`examples/asteroid` builds a bed of regolith like the surface of the
asteroid Bennu and drops a probe into it at low speed, with the
:doc:`../force-modules/dem` force module. The bed holds 93,742 rocks,
convex hulls of 3 to 25 mm, in a box 30 cm wide, 50 cm long and 15 cm
deep, in Bennu's gravity of 7e-5 m/s². Their sizes follow a power law,
dN/dD ∝ D\ :sup:`-3.6`, converted from the slope of the rocks counted on
Bennu's surface, and their shapes have the aspect ratios of the rocks of
rubble-pile asteroids. The rocks are of 2200 kg/m³, Young's modulus 5 MPa,
Poisson's ratio 0.35, restitution 0.6 and friction 0.5.

The models are too large to keep in the repository, so the program
``asteroid-bed`` (``make_bed.cc``, built with *Shift*) writes them, here to
``../bed``. The rocks are placed apart in a column over the floor and
settle in a sequence of models: in 1 m/s² for 3 s (``settle.json``), in 0.01 m/s² for 0.1 s
with the rocks nearest the floor frozen into a rough floor
(``relax.json``), and in Bennu's gravity (``bennu.json``, ``hold.json``).
Settling in Bennu's gravity alone would take some 65 s of simulated time.
Between the steps of gravity, ``asteroid-rest`` (``rest_bed.cc``) writes
the saved bed again with every rock at rest, since the elastic energy of
the compressed bed is otherwise released as the rocks' motion.
``asteroid-report`` (``report_bed.cc``) reports the height of a bed's
surface, its solid fraction by depth and the speeds of its rocks.

In ``impact.json`` the probe, a cube 5 cm on a side of 200 g on a float
joint, turned at random and spinning at 2π rad/s, heads into the bed at
10 cm/s, 45° from the vertical, from 1 cm above its surface. The rocks
touch the triangles of the probe's box. In place of side walls, which
would hold the ejected rocks above the bed, the rocks along each side are
frozen, so that the ejected rocks fly out over the edges. The run logs the
probe and the rocks to ``impact.h5``, which the viewer plays back without
simulating again:

.. code:: bash

   build-release/shift/main/shift ../bed/impact.h5

The first video is cut by a section plane along the probe's path; the
second colors the rocks by their speed through the stress color map,
translucent at rest and opaque in motion, so that the disturbance spreading
from the probe can be seen. Both are set in the viewer's Simulation tab,
or with ``--section`` and ``--particle-speed`` (see :ref:`getting-started`).
In 3 s of simulated time, 84 minutes on an NVIDIA RTX 5060 Ti, the probe
loses 72 % of its kinetic energy and leaves the bed after about 2 s.
:source:`examples/asteroid/readme.rst` gives the commands and the details
of each model.

Environments
------------

.. list-table::
   :header-rows: 1
   :widths: 30 25 45

   * -
     - model
     - shows
   * - .. image:: ../images/examples/strandbeest_beach.jpg
          :width: 220px
          :alt: strandbeest_beach
     - `demo: scenes/beach/strandbeest_beach.json <https://github.com/shift-dynamics/demo/blob/master/scenes/beach/strandbeest_beach.json>`__
     - the sand beach by the sea of
       `environments: beach <https://github.com/shift-dynamics/environments/tree/master/beach>`__ (generated by its
       ``make_beach.py``), with the Strandbeest walking on it: dunes and dry, damp and wet sand laid out by a material map,
       boulders, rocks and stones strewn as scenery, a deformable SCM strip
       where the feet leave their prints, the sea as the environment's water
       with a swell breaking on the shore, under a physical sky (see
       :ref:`model-file`)
   * - .. image:: ../images/examples/polo_r_wrc_forest.jpg
          :width: 220px
          :alt: polo_r_wrc_forest
     - `demo: scenes/forest/polo_r_wrc_forest.json <https://github.com/shift-dynamics/demo/blob/master/scenes/forest/polo_r_wrc_forest.json>`__
     - the gravel rally stage through a conifer forest of
       `environments: forest <https://github.com/shift-dynamics/environments/tree/master/forest>`__ (generated by its
       ``make_forest.py``), with the Polo R WRC driven
       along it by a driver controller (pure pursuit steering, and the
       throttle, brakes and gears for the bends; see :ref:`driver`): a road
       cut into wooded hills, gravel, wheel lines, verges and rock laid out
       by a material map, and trees, shrubs, grass and rocks strewn over it
       as scenery (see :ref:`model-file`)
