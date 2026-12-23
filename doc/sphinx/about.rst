.. _about:
.. title:: About

About
=====

*Shift* is a general-purpose multibody dynamics engine and visualization
tool for robotics, automation and vehicle dynamics. The input to the tool 
is a file with a model definition specified in a YAML or JSON format. The
file contains a list of bodies and joints connecting them, arranged in assemblies and
subassemblies much as a machine is represented in CAD software. *Shift* automatically
finds the kinematic structure of the model, including the spanning tree, closed
loops, and clusters of overlapping loops. It then sets up and integrates the
equations of motion, with force modules (contact, tires, bushings,
hydraulic cylinders, belts, etc.), sensors and controllers acting on the
model as it runs.

*Shift* is written in C++ on top of the Kinematics Subroutine Library
(`KSL <https://shift-dynamics.github.io/ksl/>`_), a C library of spatial
algebra. It is created and maintained by Kristopher Wehage, PhD.

Overview
--------

A model with closed kinematic loops has more joint coordinates than degrees
of freedom; the loops constrain them. *Shift* keeps every joint coordinate
and splits them into an *independent* set and a *dependent* set, chosen so
that the loop closure equations can be solved for the dependent coordinates
in terms of the independent ones (*generalized coordinate partitioning*,
GCP). The integrator advances all of the coordinates and velocities, of both
sets; at each evaluation the accelerations of both sets are found by solving
the equations of motion in this split form,

.. math::

   \begin{bmatrix} M^{\ell}_{ii} & M^{\ell}_{id} & B_{di}^T \\
   M^{\ell}_{di} & M^{\ell}_{dd} & I \\
   B_{di} & I & 0 \end{bmatrix}
   \begin{Bmatrix} \underline{\ddot{q}}_i \\ \underline{\ddot{q}}_d \\
   \underline{\lambda}^d \end{Bmatrix} =
   \begin{Bmatrix} \underline{f}^{\ell}_i \\ \underline{f}^{\ell}_d \\
   \underline{\gamma}^d \end{Bmatrix}

by the run-time optimized natural constraint algorithm (RNCA).

Loops that share bodies are grouped into *kinematic substructures*; loops
in different substructures do not affect each other, so the Jacobian of the
loop equations is block diagonal, with one block per substructure, and each
block is factored on its own. The work is split into three stages:

* **Preprocessing**, once: the bodies and joints are read into a linked
  list, the substructures are found, the bodies and joints of each are
  sorted from the base outward, and their data is copied into contiguous
  arrays in that order, so that the run-time loops walk through memory in
  sequence.
* **Run-time optimization**, as-needed periodically during a simulation: 
  the partition of independent and dependent variables for each
  substructure is chosen by LU decomposition with complete pivoting, and
  lists of source and destination addresses are set up for evaluating the
  Jacobian and the constraints, mapping the mass matrix and solving the
  equations of motion in the partitioned order.
* **Run-time algorithm**, every step: the address lists are followed with a
  few simple operations. The size of each substructure's *B* matrix (its
  infinity norm) is monitored; when it has grown by a set factor from its
  value at the last partition (``infinity_norm_multiplier`` of the
  ``rnca`` solver), the partition has become poorly conditioned and the
  run-time optimization is repeated.

See :ref:`topology` and :ref:`generalized_coordinate_partitioning` for the
theory, and
:cite:`wehage2015generalized,wehage2017` for the
published algorithms.

Features
---------

Vehicle dynamics
****************

.. raw:: html

    <video src="_static/polo_r_wrc.webm" width="640" controls>
    </video>


This Volkswagen Polo R World Rally Car has 55 bodies and 71 joints: McPherson
struts with bump and rebound stops at each corner, anti-roll bars front and
rear, rack and pinion steering, and a powertrain with the published engine
torque and power, a sequential gearbox with a dog engagement, and permanent
four wheel drive through limited slip differentials. A driver controller
steers it along Glendora Mountain Road in the San Gabriel Mountains, a
terrain built from USGS elevation data, choosing the speed, gear, throttle
and brakes for each bend. The sound track is synthesized from the
simulation: the engine's note follows its speed, load and ignition cuts at
each shift, and the tires' sound follows their slip and the roughness of
the road.

The car is based on "volkswagen polo r wrc"
(https://sketchfab.com/3d-models/volkswagen-polo-r-wrc-41278d76f7184a0c9639ba62a41ff2e3)
by amogusstrikesback2 (https://sketchfab.com/amogusstrikesback2), licensed
under CC-BY-4.0 (http://creativecommons.org/licenses/by/4.0/), with the license
plate changed to read SHIFT. The source has only the body, the wheels and the
brake calipers; the suspension, steering and driveline are added.

.. raw:: html

    <video src="_static/rally_stage_dust.webm" width="640" controls>
    </video>


A rally driver controller drives the Polo along a gravel forest stage,
sliding the car through each bend with its heading turned into the bend past
its direction of travel. For each bend it finds the steady drift of the car
at the bend's curvature, then steers about that equilibrium to hold the
target sideslip angle and damp the yaw rate, after the autonomous drifting
controller of Hindiyeh and Gerdes :cite:`hindiyeh2014`. The dust raised by
the wheels, the flames from the exhaust on upshifts and the sound of the
engine and of the tires on loose stones all follow from the simulation.

.. raw:: html

    <video src="_static/raptor.webm" width="640" controls>
    </video>


A Ford F-150 Raptor R climbs the slickrock of Lion's Back near Moab, Utah,
on terrain built from USGS 3D Elevation Program lidar (1 m elevation model)
and USDA National Agriculture Imagery Program aerial images, both public
domain.
The truck has 55 bodies and 70 joints and a full drivetrain: engine,
torque converter, ten-speed transmission and limited slip differential.
The simulation runs many times faster than real time. Kinematic
substructuring finds the overlapping clusters of chord loops in its
suspension and steering automatically and simplifies the equations of
motion.

The truck is based on "2024 Ford F-150 Raptor R"
(https://sketchfab.com/3d-models/2024-ford-f-150-raptor-r-9fbd01c5acfb45e7a7bbdf4c8e2c4aa8)
by VTX (https://sketchfab.com/VTX_car), licensed under CC-BY-NC-SA-4.0
(http://creativecommons.org/licenses/by-nc-sa/4.0/).


Automatic assembly of complex mechanisms
****************************************

.. raw:: html

    <video src="_static/klann_walker.webm" width="640" controls>
    </video>

.. raw:: html

    <video src="_static/strandbeest.webm" width="640" controls>
    </video>

.. raw:: html

    <video src="_static/bricard.webm" width="640" controls>
    </video>


A user describes a mechanism in an input file in JSON or YAML format as a
simple list of bodies and joints. The spanning tree and the overlapping
clusters of chord loops (*kinematic substructures*) are found when the model
is loaded. The Klann walker has eight legs, driven through gears by a single
controller on its center crank shaft; the Strandbeest walks along a beach on
twelve Jansen legs, driven by one crankshaft.

Bricard's linkage, a single loop of six revolute joints, is a paradoxical
mechanism. The standard method for computing the internal mobility of a
mechanism, the Grübler–Kutzbach criterion, yields zero mobility for the
linkage; yet the way its joints line up gives it one internal degree of
freedom. *Shift* handles paradoxical mechanisms like Bricard's linkage
automatically: at each time step it checks its choice of independent
coordinate and switches to the best one when the current choice becomes
poorly conditioned. Solvers that choose the split between independent and
dependent coordinates only once, at startup, fail for this linkage.


Exact CAD geometry from STEP files
**********************************

.. raw:: html

    <video src="_static/ratchet.webm" width="640" controls>
    </video>


*Shift* reads parts and assemblies from STEP files and keeps their surfaces
in the exact form the file gives them: planes, cylinders, cones, spheres,
tori and NURBS surfaces, bounded by their trimming curves. No triangle mesh
has to be prepared, and the viewer draws the parts by evaluating the
surfaces on the graphics card.

Contact between the teeth of the ratchet wheel and the pawls is found on
these exact surfaces, not on the facets of a mesh. Contact is compliant:
each contact point has its own depth and normal, and where two curved
surfaces touch, the normal force follows the Hertz contact law with the
true curvatures of both surfaces at the point. Damping follows from the
materials' coefficient of restitution, and friction is regularized Coulomb
friction. Reading STEP files needs the optional STEPcode library.


Flexible bodies
***************

.. raw:: html

    <video src="_static/slider_crank_flexible_rod.webm" width="640" controls>
    </video>


**Modal bodies.** The connecting rod of the slider-crank is a flexible body
made from its STEP solid when the model loads: *Shift* meshes the solid with
tetrahedra and reduces the mesh to a few modes (component mode synthesis).
The viewer colors the rod by its von Mises stress, computed on the graphics
card from the rod's modal coordinates.

.. raw:: html

    <video src="_static/delta_robot.webm" width="640" controls>
    </video>


**Nodal bodies.** The arms and rods of the delta robot are flexible bodies
made from their STEP solids and reduced by Guyan reduction, so that their
elastic coordinates are the motions of points of the parts. The robot runs
a fast pick and place cycle; the viewer draws the bending many times as
large, colored by the von Mises stress. The video runs at half speed.

.. raw:: html

    <video src="_static/rope_over_pipe.webm" width="640" controls>
    </video>


**ANCF bodies.** Cables, hoses and belts bend far more than a small
deformation in a moving frame can describe. Bodies of the absolute nodal
coordinate formulation (ANCF) take any large rotation and bending, and
make contact with friction along their length.

.. raw:: html

    <video src="_static/raptor_ancf_tire.webm" width="640" controls>
    </video>


**ANCF tires.** The tire model uses ANCF shell elements. The carcass of each
tire is a mesh of layered shell elements, with the plies of cord and rubber
of each part of the tire, under inflation pressure and in contact with the
ground with friction. The viewer colors the tires by the von Mises stress at
their surface.

The truck is the Ford F-150 Raptor R by VTX credited above (CC-BY-NC-SA-4.0),
modified: its body is removed and its suspension parts are recolored.


Tracked vehicles
****************

.. raw:: html

    <video src="_static/m1a2.webm" width="640" controls>
    </video>


This M1A2 Abrams model has 193 bodies. Each of its two tracks is a loop of
78 links on revolute joints, carried by road wheels on torsion bars and
driven by a sprocket in contact with the links.

The tank is based on "abrams m1a2"
(https://sketchfab.com/3d-models/abrams-m1a2-0e98541f6f684311ac7a8abe08c9449e)
by coderslava402 (https://sketchfab.com/coderslava402), licensed under
CC-BY-4.0 (http://creativecommons.org/licenses/by/4.0/).

.. raw:: html

    <video src="_static/excavator_drive.webm" width="640" controls>
    </video>


This 24.1 t excavator drives on two tracks of 46 links each over dry sand.
Each track runs around a drive sprocket, an idler, seven track rollers and
two carrier rollers, all from STEP files, and each idler is pushed out by a
preloaded recoil spring that keeps its track tensioned. The sand is a
deformable soil model that sinks and shears under the shoes, so the tracks
leave ruts.


Terrain
*******

.. raw:: html

    <video src="_static/boulder_impact.webm" width="640" controls>
    </video>


Terrain is built from elevation maps, such as survey data of real places, as a
smooth surface that tires, tracks and other bodies act on. A map of materials
gives each area of the ground its look and its soil:

* **Appearance.** Each material has a texture, with optional normal,
  roughness and height maps. The height map drives parallax occlusion mapping,
  which gives stones and ruts visible depth, and decides which material shows
  where two meet. Aerial images can be laid over the materials.
* **Soil and contact properties.** Each soil has its own resistance to
  sinkage (Bekker), cohesion, internal friction and shear stiffness (Janosi
  and Hanamoto), which set the support and traction of tires, tracks and tools
  in contact with the ground. Soils are chosen by name from a table or given
  by their measured properties.
* **Deformable soil (SCM).** The soil contact model lowers and raises a grid
  of nodes under the bodies that press on it. The soil sinks, compacts, shears
  and is pushed aside into rims, leaving ruts and craters.
* **Soil as a continuum (SPH).** Smoothed particle hydrodynamics models soil
  that flows, piles up and is carried by a tool, on the GPU. An SPH soil can
  fill a region of an SCM terrain, so that its higher cost is spent only where
  the soil is worked.

In the video, a 320 kg basalt boulder strikes a bed of dry sand at 20 m/s,
30 degrees below the horizontal, skips off it and comes to rest, leaving a
crater in the SCM soil at each strike. The viewer draws the sand thrown out
and the dust raised from the speed and direction of each strike; neither
affects the motion. The video runs at half speed. See :ref:`soil` and
:ref:`model-file` for the soils and the terrain types.


Granular materials on the GPU
*****************************

.. raw:: html

    <video src="_static/asteroid_impact_section.webm" width="640" controls>
    </video>

.. raw:: html

    <video src="_static/asteroid_impact_speed.webm" width="640" controls>
    </video>


A probe strikes a bed of 93,742 rocks like the regolith of the asteroid
Bennu, in Bennu's low gravity. The first video shows a section along the
probe's path; the second colors the rocks by their speed. The discrete
element method computes the contacts between the rocks with Vulkan compute
shaders on the GPU, and couples the rocks to the bodies of the model: the
forces of the DEM particles in contact with the probe are transmitted to the
probe. See :ref:`examples` for the models.

.. raw:: html

    <video src="_static/gravity_cloud.webm" width="640" controls>
    </video>


A cloud of 100,000 rocks modeled as convex hulls collapses under its own
gravity over about 24 hours of simulated time. Gravity and contact dynamics
are computed on the GPU.


Mobility analysis and interactive positioning
**********************************************

.. raw:: html

    <video src="_static/brake.webm" width="640" controls>
    </video>


*Shift* can also analyze each joint's contribution to the mobility of a
mechanism, compute mechanical advantages, and position models
interactively in its 3D viewer.


Programs
--------

``shift-cli``
    Loads a model, simulates it over the time span of its integrator and
    writes the loggers' files. It traps floating point division by zero, so
    a model that divides by zero stops with an error rather than producing
    NaN.

``shift``
    The 3D viewer (Qt 6), which opens a model, runs it and shows the bodies,
    their geometry, terrain, lights and shadows.

Both are thin front ends of the core library ``shift_core``, which holds all
of the modeling and numerics, so other programs can embed it directly
(see :ref:`api`).
