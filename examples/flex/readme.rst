Slider-crank with a flexible connecting rod
===========================================

``slider_crank_flexible_rod.json`` is a slider-crank in the horizontal x-y
plane whose steel connecting rod is a flexible body (``"type": "modal"``).
The crank starts at 20 rad/s and turns freely; the inertia of the rod and
of the slider bends the rod in the plane of the mechanism.

The rod is made from its STEP solid when the model loads: it is meshed with
10-node tetrahedra, each bore is tied to the revolute joint through it, and
the mesh is reduced to the six static modes of the small end and the four
lowest fixed-interface modes (about 885, 987, 2410 and 2680 Hz). The analysis
is kept in ``slider_crank_flexible_rod.slider_crank__connecting_rod.fe.h5``
next to the model, so it runs again only when the rod changes.

The slider is a piston: a cylindrical crown along the slide, clear of the
rod's small end, which turns on the wrist pin between two pin bosses.

In the viewer, View > Deformation scale magnifies the bending (try 15000;
the rod's slight stretch is magnified too, so at such a scale its small end
is drawn off the wrist pin);
View > Flexible bodies draws the surface of the mesh in place of the CAD, or
the edges of its elements over it, the nodes tied to the joints in its
bores as points, or its stress (the quantity, color map and range of Edit >
Settings: von Mises, principal, a component, or the safety factor against
the rod's ``yield_strength`` of 250 MPa, now or the greatest so far), for
every flexible body (the wrist pin hides the small
end's; hide the slider to see them), and the rod's body panel does so for
the rod alone and opens its mode window. To render an
image::

  build/shift/main/shift examples/flex/slider_crank_flexible_rod.json \
    --image rod.png --time 0.1 --deformation-scale 15000 --view 270,60 \
    --mesh-edges

``scripts/make_flex_step.py`` writes the STEP files of the rod, the crank
and the slider (in millimeters).

Delta robot
===========

``delta_robot.json`` is a delta robot picking and placing, the base and
effector the meshes of ``examples/abiflexx_d4_1300``. Its three upper arms
are titanium tubes, 398 mm long, 60 mm across and 3 mm thick, each clamped
in a hub on its motor, and its six lower rods titanium tubes 950 mm long,
18 mm across and 1.5 mm thick. All nine are flexible bodies of type
``nodal``: each mesh is reduced by Guyan reduction to the static modes of
the tube's ends, tied rigidly to the hub and to the elbow (a rigid bar
carrying the balls of two lower rods), or to the centres of the rod's
balls, and the displacements of two points on the tube's wall. A PID
controller at each motor follows a schedule of its arm's angle, from the
robot's inverse kinematics at the waypoints of the standard pick and place
cycle (up 25 mm, 305 mm across, down 25 mm), four times over, in 0.3 s
each way with a part of 0.8 kg.

The first run meshes the arms (about 70,000 tetrahedra each) and the rods
(about 48,000) in about six minutes, and keeps them beside the model
(``delta_robot.delta_robot__*.fe.h5``, 100 to 140 MB each); the cycle then
takes about five minutes. To render the video, at half speed::

  build/shift/main/shift examples/flex/delta_robot.json \
    --video delta60.webm --fps 60 --time 3.08 --view 50,25 \
    --frame=0,0,-1.5,0.5 --stresses --mesh-surface --deformation-scale 300
  ffmpeg -i delta60.webm -vf setpts=2*PTS -r 30 delta_robot.webm

``scripts/make_delta_robot.py`` writes the STEP files of the arm and the
elbow, and the model.

Joints on flexible bodies
=========================

``attachments.json`` shows how the frames of flexible bodies are tied to
their meshes, each body made from a triangle mesh
(``scripts/make_flex_attachment_meshes.py``): a steel link hanging from a
fixed ball by the spherical socket at its root, a weight on the ball at its
tip (another spherical joint), and a puck on a float joint from a frame
inside its shank; and a steel tube, mounted by a frame in its wall, with a
plunger sliding in its bore (a prismatic joint, tied by a sliding
attachment). View > Flexible bodies: constrained nodes shows the nodes of
each attachment. See "Flexible Bodies" in the documentation.

A hose (ANCF cable)
===================

``hose.json`` is a rubber hose, 0.6 m long with a radius of 6 mm
(``"type": "ancf"``, twelve cable elements), clamped level in a bracket
0.4 m above the ground, with a 50 g nozzle welded to its free end
(``"attachments"`` ties the nozzle's frame to the last node). Released, it
falls under its weight, swings under the bracket and curls past it,
bending far beyond the small deformations of a ``modal`` or ``nodal``
body. It is undamped: Kelvin–Voigt damping (``damping_ratio``) overdamps
the cable's highest modes and slows the explicit integrator by a factor
of about 75. The viewer draws the hose as a tube; View > Flexible bodies
draws the ends of its elements and its root and tip nodes. To render an
image::

  build/shift/main/shift examples/flex/hose.json --image hose.png \
    --time 0.25 --view 90,10 --mesh-edges --constrained-nodes --no-floor

See "Cables (ANCF)" under "Flexible Bodies" in the documentation.

A rope over a pipe (ANCF cable contact)
======================================

``rope_over_pipe.json`` is a rubber rope, 1.6 m long with a radius of
8 mm (32 cable elements on a ``float`` joint), dropped across a fixed pipe
of radius 50 mm. A ``cable_contact`` module touches the rope to the pipe's
collision geometry (a cylinder) and to the ground, with friction. The
rope's ``damping_ratio`` of 0.05 (Kelvin-Voigt damping of its strains)
lets it settle as rubber does; the implicit ``hht`` integrator keeps the
damped rope fast to run. The rope drapes over the pipe, and its ends come
to rest on the ground. The run takes about 3 s (release build). To render
an image::

  build/shift/main/shift examples/flex/rope_over_pipe.json --image rope.png \
    --time 2 --view 55,20

``pipe.obj`` draws the pipe, in the orange paint of ``pipe.mtl``; the
rope's ``color`` draws it blue.

A strip (ANCF beam)
===================

``strip.json`` is a rubber strip, 0.5 m long, 30 mm wide and 3 mm thick
(``"type": "ancf"`` with ``"element": "beam"``, ten elements), clamped
level in a bracket 0.4 m above the ground, with a 20 g weight hung from a
frame 30 mm to the side of its free end. Released, it falls under its
weight, and the weight, off its line, twists it as it swings. Its
``section_up`` lies along the strip's width (``y``), so that the strip
sags and swings toward its thin direction without turning onto its
director, where the section's orientation is not defined. The viewer
draws the strip with its rectangular section turned with it. To render an
image::

  build/shift/main/shift examples/flex/strip.json --image strip.png \
    --time 0.3 --view 60,20 --mesh-edges --constrained-nodes --no-floor

See "Beams (ANCF)" under "Flexible Bodies" in the documentation.

A sheet (ANCF shell)
====================

``sheet.json`` is a rubber sheet, 0.3 m by 0.2 m and 3 mm thick
(``"type": "ancf"`` with ``"element": "shell"``, six by four elements),
clamped level along its edge at ``x = 0`` in a bracket 0.4 m above the
ground (``"clamped_edge": "x0"``). Released, it falls under its weight and
curls under itself. It uses the ``aba`` solver, which factors the
sheet's constant mass matrix once and runs it about twice as fast as
``rnca``. The viewer draws the sheet's two faces with its
thickness between them. To render an image::

  build/shift/main/shift examples/flex/sheet.json --image sheet.png \
    --time 0.4 --view 60,25 --mesh-edges --constrained-nodes --no-floor

See "Shells (ANCF)" under "Flexible Bodies" in the documentation.

Beam benchmarks (shear-deformable ANCF beam)
============================================

``benchmarks/`` holds the four beam benchmarks of Bauchau et al. (2016) with
the shear-deformable beam (``"element": "shear_beam"``): the Princeton beam,
the four-bar mechanism, the lateral buckling of a thin beam and the rotating
shaft. See ``benchmarks/readme.rst`` for the results against the paper.

