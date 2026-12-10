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
