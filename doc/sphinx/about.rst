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

    <video src="_static/raptor.webm" width="640" controls>
    </video>


A Ford F-150 Raptor R climbs the slickrock of Lion's Back near Moab, Utah,
on terrain built from USGS 3D Elevation Program lidar (1 m elevation model)
and USDA National Agriculture Imagery Program aerial images, both public
domain.
The truck has 55 bodies and 70 joints and a full drivetrain: engine,
torque converter, ten-speed transmission and limited slip differential.
The simulation runs many times faster than real time. Kinematic
substructuring finds the overlapping clusters of chord loops in its suspension and steering
automatically and simplifies the equations of motion.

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

    <video src="_static/bricard.webm" width="640" controls>
    </video>


The model file is a simple list of bodies and joints. The spanning tree and
the overlapping clusters of chord loops (*kinematic substructures*) are
found when the model is loaded. The walker above has eight Klann legs,
driven through gears by a single controller on its center crank shaft.

Bricard's linkage, a single loop of six revolute joints, is a paradoxical
mechanism: the Grübler–Kutzbach count gives it no degrees of freedom, yet
its geometry lets it move with one. Its loop closure equations are
redundant, so the Jacobian of the constraints is rank deficient, and the
rank deficiency is not known before the mechanism moves. Formulations that
append every constraint equation to the equations of motion with a Lagrange
multiplier meet a singular system of equations and must remove redundant
constraints by hand, or replace them with penalty forces whose stiffness
must be tuned. Formulations that fix one set of independent coordinates
fail where the chosen joints can no longer describe the motion: no single
joint of Bricard's linkage can drive it through its whole range.

*Shift* treats the linkage as any other loop. The run-time optimization
factors the Jacobian by Gaussian elimination with complete pivoting, which
finds its rank at the current configuration, keeps only the independent
constraint equations, and partitions the coordinates into independent and
dependent sets (generalized coordinate partitioning). As the mechanism
moves, the norm of each substructure's *B* matrix is monitored, and when the
partition becomes poorly conditioned a new one is chosen. The linkage passes
through configurations that would stop a fixed partition, and redundant,
overconstrained and singular mechanisms need no special treatment in the
model file.


Exact CAD geometry from STEP files
**********************************

.. raw:: html

    <video src="_static/ratchet.webm" width="640" controls>
    </video>


*Shift* reads parts and assemblies from STEP files and keeps their surfaces in the
exact form the file gives them: planes, cylinders, cones, spheres, tori and NURBS
surfaces (the free-form surfaces of CAD), bounded by their trimming curves. No
triangle mesh has to be prepared. The viewer draws the parts by evaluating these
surfaces on the graphics card, so curved faces look smooth at any distance.

Contact uses the same surfaces. Between two STEP parts, or a STEP part and any of
the other collision shapes, the points of contact, their depths and their normals are
solved on the surfaces themselves, so the normals and curvatures are those of the part and not of the
facets of a mesh, and the Hertz contact law uses the true curvature at each point.
In this ratchet, a lever swings back and forth about the axis of a wheel of
twelve saw teeth, and the drive pawl pinned to it pushes the radial face of
a tooth on each stroke and slides back over the next tooth on the return.
The holding pawl, pinned to the base, slides over the teeth as the wheel
turns and catches a face as the lever returns, so that the wheel winds a
torsion spring one tooth at a time. The rounded tips of the pawls touch the
flat faces and the rounded tips and roots of the teeth, all found on the
surfaces of the STEP files. Reading STEP files needs the optional STEPcode
library.


Flexible bodies
***************

.. raw:: html

    <video src="_static/slider_crank_flexible_rod.webm" width="640" controls>
    </video>


**Modal bodies.** The steel connecting rod of this slider-crank is a
flexible body made from its STEP solid when the model loads: *Shift* meshes
it with 10-node tetrahedra, ties each bore to the revolute joint through it,
and reduces the mesh to the static modes of its small end and its four
lowest fixed-interface modes. The crank starts at 20 rad/s and turns
freely; the inertia of the rod and the piston bends the rod in the plane of
the mechanism. The viewer colors the rod by its von Mises stress, computed
on the graphics card from the rod's modal coordinates at every frame; the
stress peaks at the outer fibres of the shank and vanishes along its
neutral axis.

.. raw:: html

    <video src="_static/delta_robot.webm" width="640" controls>
    </video>


**Nodal bodies.** The three upper arms of this delta robot are titanium
tubes, 398 mm long, 60 mm across and 3 mm thick, and its six lower rods
titanium tubes 950 mm long and 18 mm across: the proportions of a pick and
place robot with a working range 1300 mm across. Each arm and each rod is
a flexible body made from its STEP solid, reduced by Guyan reduction to the
static modes of its two ends, tied to the motor's hub and to the elbow that
carries the rods, or to the centres of the rod's balls, and the
displacements of two points on its wall: twelve elastic coordinates, each
the motion of a point of the part, 108 for the robot. Three motors follow the standard pick and place cycle, up
25 mm, 305 mm across and down 25 mm, in 0.3 s each way with a part of
0.8 kg, the effector reaching 3 m/s and 6 g. The arms bend by a fifth of a
millimeter in the plane of their swing, and the rods under their own
inertia; the viewer draws the bending 300
times as large, colored by the von Mises stress, which is greatest at the
hub. The video runs at half speed.

.. raw:: html

    <video src="_static/rope_over_pipe.webm" width="640" controls>
    </video>


**ANCF bodies.** Cables, hoses and belts bend by far more than a small
deformation in a moving frame can describe. Bodies of the absolute nodal
coordinate formulation have the positions and slopes of their nodes as
their coordinates, so their elements can take any large rotation and
bending. This rubber rope, 1.6 m long, of 32 cable elements, falls
across a fixed pipe; a cable contact module touches the rope to the pipe
and the ground along its length, with friction, and the rope drapes over
the pipe as its ends come to rest on the ground.


Tracked vehicles
****************

.. raw:: html

    <video src="_static/m1a2.webm" width="640" controls>
    </video>


This M1A2 Abrams model has 193 bodies. Each of its two tracks is a loop of 78
links, each link on a revolute joint to the next, carried by seven road wheels
on torsion bar road arms, an idler and two return rollers, and driven by a
sprocket in contact with the link end connectors. A controller holds the speed
of each sprocket; the 62 t tank settles on its suspension, drives away and
turns right by slowing its right track.

The tank is based on "abrams m1a2"
(https://sketchfab.com/3d-models/abrams-m1a2-0e98541f6f684311ac7a8abe08c9449e)
by coderslava402 (https://sketchfab.com/coderslava402), licensed under
CC-BY-4.0 (http://creativecommons.org/licenses/by/4.0/).

.. raw:: html

    <video src="_static/excavator_drive.webm" width="640" controls>
    </video>


This 24.1 t excavator drives on two tracks of 46 links each over dry
sand. Each track runs around a drive
sprocket, an idler, seven track rollers and two carrier rollers, all from STEP
files, and each idler is pushed out by a preloaded recoil spring that keeps
its track tensioned. The sand is a deformable soil model that sinks and
shears under the shoes, so the tracks leave ruts. A speed controller at each
sprocket follows a schedule: the machine settles, drives forward, turns on the
spot to the left, drives on and stops.


Granular materials on the GPU
*****************************

.. raw:: html

    <video src="_static/asteroid_impact_section.webm" width="640" controls>
    </video>

.. raw:: html

    <video src="_static/asteroid_impact_speed.webm" width="640" controls>
    </video>


A probe, a cube 5 cm on a side of 200 g, strikes a bed of 93,742 rocks like
the regolith of the asteroid Bennu at 10 cm/s, 45° from the vertical, in
Bennu's gravity of 7e-5 m/s². The rocks, convex hulls 3 to 25 mm across,
follow the size distribution of the rocks counted on Bennu's surface. The
first video cuts the bed with a section plane along the probe's path; the
second colors the rocks by their speed, translucent at rest and opaque in
motion, so that the disturbance spreading from the probe can be seen. The
probe loses 72 % of its kinetic energy in the bed and leaves it after about
2 s. The discrete element method computes the contacts between the rocks
with Vulkan compute shaders on the GPU, and couples the rocks to the bodies
of the model, so the probe feels the force of every rock it touches. See
:ref:`examples` for the models.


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
