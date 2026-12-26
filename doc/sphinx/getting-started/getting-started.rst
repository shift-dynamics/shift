.. _getting-started:
.. title:: Getting Started

Getting Started
===============

.. figure:: ../images/examples/pendulum.jpg
    :align: center
    :width: 600px

    The pendulum of ``examples/pendulum/pendulum.json`` in the viewer

This page builds a model from nothing, runs it, and reads its results. The
model is :source:`examples/pendulum/pendulum.json`: one link, hinged to the
fixed frame, swinging under gravity. :ref:`model-file` describes every part
of the file in full.

The model file
--------------

A model is one JSON file. *Shift* reads it with comments allowed: ``//``
starts a comment that runs to the end of the line. The file has two
sections:

``model_parameters``
    How to simulate: the units, gravity, the solver of the equations of
    motion, the integrator and its time span, and the loggers that write
    the results.

``assemblies``
    What to simulate: bodies, the joints between them, and the force
    modules, sensors and controllers that act on them. Assemblies can hold
    subassemblies, nested as deeply as needed.

Fixed frames, coordinate systems on the fixed body (the ground), go in a
``frames`` array at the top level; every body, the fixed one included, has
a frame named ``origin``.

.. literalinclude:: ../../../examples/pendulum/pendulum.json
   :language: javascript
   :caption: examples/pendulum/pendulum.json

Step by step:

#. ``units`` names the units of the numbers in the file. The example models
   all use SI units (kilograms, meters, seconds, radians), and the
   defaults of the force modules assume them.
#. ``gravity`` is the acceleration of gravity in the fixed frame. The
   models in ``examples/`` put the z axis down, as vehicle models
   conventionally do (SAE axes), so gravity is ``[0, 0, 9.81]``.
#. ``solvers`` chooses how the equations of motion are set up and solved.
   ``rnca`` is the solver; ``infinity_norm_multiplier`` sets how far the
   partition of the coordinates may degrade before it is chosen again (see
   :ref:`about`). ``refactor_criterion`` can instead check the mobility
   numbers (``"mobility_epsilon"``, see
   :doc:`../software_design/mobility_numbers/mobility_numbers`).
#. ``integrators`` chooses the time integration. ``ode113`` is a variable
   step, variable order Adams–Bashforth–Moulton method that keeps the error
   of each step within ``relative_error`` and ``absolute_error``.
   ``time_span`` is the simulated time and ``time_step`` the interval at
   which results are written; the steps the integrator takes are chosen by
   its error control.
#. ``loggers`` writes the results: here a CSV file of every joint's
   coordinates, velocities and accelerations at every ``time_step``.
#. The body ``link1`` is drawn with the mesh ``link.obj``, whose
   ``scale`` stretches it to the 3 m length of the link (the negative factor
   along z turns the mesh, drawn along -z, to point along +z). The body has
   a frame ``distal`` at its far end, 3 m along its z axis, and its center
   of mass halfway along it, 1.5 m along z from its origin. ``inertia`` holds
   the mass and the moments of inertia about the center of mass, in the
   body's axes.
#. The joint ``fixed_to_link1`` is a revolute joint (a hinge) about the x
   axis, from the fixed body's ``origin`` frame (the *parent*) to the
   origin of ``link1`` (the *child*). It starts at 1 rad, turning at
   -1 rad/s.

*Shift* finds the structure of the model from the joints: which bodies are
connected to which, the loops they close, and the order in which to
evaluate them. A model lists bodies and joints in any order, and a closed
loop needs no special treatment: list the joint that closes it like any
other.

Running it
----------

From the top of the repository:

.. code:: bash

   build/shift/main/shift-cli examples/pendulum/pendulum.json

You do not need to change to the folder of the model: *Shift* runs from any
directory, given the path to the model file.

``shift-cli`` simulates the 100 s time span (in a few hundredths of a
second), printing its progress, and, as the model declares a ``csv`` logger,
writes ``pendulum.csv`` to the current directory. ``shift-cli -d examples/pendulum/pendulum.json`` instead draws the graph of bodies and joints
that *Shift* found, and exits. Its first columns are the time and the joint's
coordinate, velocity and acceleration:

.. code:: text

   time, pendulum__fixed_to_link1__q_0, pendulum__fixed_to_link1__dq_0, ...

followed by the root mean square error of the loop closure equations and
the potential, kinetic and total energy. The total energy stays at
-6.32555 J from the first row to the last, as it should for a pendulum
without friction. Any force module with outputs adds its own columns (see
:ref:`logging`).

``shift-cli --linearize <time>`` lists the fastest motions of the model at
that time, which set how short the integrator's steps must be (see
:ref:`fast-modes`).

To watch the model, open it in the viewer:

.. code:: bash

   build/shift/main/shift examples/pendulum/pendulum.json

The tree in the *Scene* tab is laid out as the model file is: a folder for
each list in the file (``assemblies``, ``bodies``, ``joints``,
``constraints``, ``force_modules``, ``sensors``, ``controllers``, ``frames``,
``geometry`` and so on) holds an item for each object in it, down through the
nested assemblies. The top item is the model file itself, whose top level is
the fixed body. Objects that are inactive are greyed out. A new kind of object
appears in the tree as soon as its class declares its parameters; the viewer
needs no change for it.

Some items in the tree have an eye beside their icon, which shows or hides
them in the view:

* a coordinate frame, the ``origin`` of every body included: its axes, drawn
  as arrows, x red, y green and z blue;
* a revolute, prismatic or screw joint: its axis, drawn as an arrow through
  the joint that points in its positive sense, along the ``axis`` the model
  file gives in the joint's parent frame; a gear joint: the axes of both of
  its gears, two arrows along the z axes of its parent and child frames;
* a body: its geometry.

The eye of a folder of them (``frames``, ``joints``, ``bodies``) shows or
hides all of the items in it; it is grey when only some of them are shown.
A model opens with its bodies shown and no frames or joint axes. Frames and
joint axes are drawn over the model, so that those inside a body still show.
What is shown stays shown when an edit loads the model again.

The eye beside a terrain shows or hides it in the same way, and the eye
beside an SPH soil its particles.

*Edit > Settings* lists its settings by category down its left side:
*Interface*, *Rendering* and *Flexible Bodies*. Under *Interface* it sets the
length of the arrows (*Coordinate frame scale*, 0.25 m at first); the arrow
of a joint axis is twice as long, from minus to plus that length along the
axis. It also sets the color of the joint axes (*Joint color*, purple at
first), picked from a color dialog, and the diameter of their shafts
(*Joint axis thickness*, 7.5 mm at first; the heads are three times as
wide). The view shows each change at once, and *Cancel* restores the
settings of before. The settings are saved in ``~/.shift/settings.json``,
grouped as the dialog's categories (``"interface"``, ``"rendering"`` and
``"flexible_bodies"``), and read each time the viewer starts.

Selecting an object lists all of its parameters below the tree, read from the
object as it is. Parameters that the file leaves at their defaults are greyed
out, and hovering over a parameter shows its description. A list or matrix
too long for one line opens to show its rows. Keys that are other names for
the same value are one row: the orientation of a frame, which the file may
give as ``R``, ``rotation``, ``quaternion``, ``q``, ``Q`` or
``euler_angles``, is one row under the key the file uses, and shows the
orientation as roll, pitch and yaw.

Selecting a parameter opens an editor below the list:

* a true/false value, or a string with a fixed set of choices, is picked
  from a list;
* a number, and each number of a vector, a matrix or an inertia, has a field
  of its own that takes only a number; its arrows step it by a tenth of the
  place of its leading digit (9.81 by 0.1). A list of numbers of any length
  has buttons that add a number at its end (+) and remove its last
  (−). Numbers the file gives as whole numbers stay whole;
* a string is typed in;
* an orientation is given as roll, pitch and yaw in degrees: turn the axes
  about z by the yaw, then about the new y by the pitch, then about the
  newest x by the roll, :math:`R = R_z(\psi)\, R_y(\theta)\, R_x(\phi)`
  (the convention of the jog sliders and of the floor). It is written back
  in the form the file gives it in: a matrix for ``R`` or ``rotation`` (and
  for a frame whose file gives no orientation), ``[x, y, z, w]`` for a
  quaternion, and Euler angles about the file's own ``axes`` for
  ``euler_angles``;
* any other value (a list of strings, a table) is typed as in the model
  file, e.g. ``["front", "rear"]``.

An axis of no length is not applied. The extent ``x`` and ``y`` of a
heightmap is shown in grey and cannot be edited when it has no effect:
when the heightmap is not a region of another terrain, has no regions, and
has no scenery strewn over it. The size of a heightmap is that of its map,
times ``x_scale`` and ``y_scale``.

*Apply*, or Enter in a text field, sets the value. A parameter that may change while the
model runs, such as the throttle of a powertrain, is set at once, also during
a run. Any other parameter is read when the model loads, so applying it loads
the model again, dropping the computed results (the viewer asks first). The
camera, the selection and the time span and time step of the *Simulation*
tab stay as they were. If the model rejects the value, the message below the
editor says why, and the model is left as it was. Objects made when the
model loads, such as the default floor, are not in the file and cannot be
edited, apart from parameters that may change while the model runs.

The title of the window marks a model with edits. *File > Save* writes the
edits to the files they belong to, in place: an edit to an object that comes
from a file an assembly includes (see :ref:`model-file`) goes to that file,
any other edit, the model parameters among them, to the model file. Only the
files edited are written, each in its own language, and they keep their
includes. A JSON file keeps its comments and the order of the objects of each
list (bodies, joints, frames, ...); only the keys within each object come out
in alphabetical order. A YAML file keeps its order throughout, its lists
written in flow (``[1, 0, 0]``) or block style as they were, and its anchors
and aliases; an edit inside an aliased node is made only where it is, and an
edit to an entry that a merge key ``<<`` adds becomes an entry of its own. A
YAML file keeps the comments at its top, but not the others, which the YAML
library does not read.

With an HDF5 log open, *File > Save* does not write the log: the edits go to
the model file the log was written from, which the log names (its path, or,
for an older log, a file of its name beside the log), and to the files it
includes, as they would with that model file open. If that file is no longer
there or cannot be written, the viewer says so and writes nothing; *File >
Save and flatten* writes the model of the log, with the edits, to a new file.

*File > Save and flatten* writes the model with its edits to one new file
without includes, in YAML if its name ends in ``.yaml`` or ``.yml`` and
otherwise in JSON, the included assemblies written in place as the
subassemblies they are. The files the model names, such as meshes, textures
and elevation maps, are copied into a folder ``<name>_files`` beside it, as
they lay relative to one another, so that files of the same name from
different directories stay apart, and the saved file names the copies; it
can be moved with its folder. *File > Revert model* drops the edits and loads
the files again.

The viewer can also render a model to an image without user input, which
is how the pictures in these documents are made
(:source:`scripts/render_doc_images.sh`):

.. code:: bash

   # simulate to 1 s, then save a ray traced image, viewed from 30 degrees
   # around the z axis and 20 degrees above the floor
   build/shift/main/shift examples/pendulum/double_pendulum.json \
     --image pendulum.png --time 1 --size 1200x800 --view 30,20 --samples 256

``--video FILE`` renders a run from ``--start`` to ``--time`` to a video, at
``--fps`` frames per second, with ``--samples`` ray traced frames for each
frame of the video (1 shows the run as the viewer plays it); a ``.png``
file writes numbered images instead:

.. code:: bash

   # 2 s of the vehicle on the rally stage, following its chassis, level
   # with the ground
   build/shift/main/shift examples/vehicle/vehicle_terrain.json \
     --video polo.mp4 --time 2 --size 1920x1080 --samples 1 \
     --follow chassis --follow-ground

A model with sound sensors (``engine_sound``, ``tire_sound``; see
:ref:`sensors`) makes a sound track too, as heard from the camera as it
moves: each source fainter with its distance, its sound late by the time
the sound takes to reach the camera, so its pitch changes as it passes, and
duller with the air's absorption. It is stereo at 48 kHz, in the container's
audio format: AAC in an MP4 or MOV file, Opus in WebM or Matroska. The
viewer plays the same sound as it plays a run at real time (*View >
Sound*). A video of a run slowed or sped up has its sound slowed or sped up
with it, its pitch lowered or raised. ``--no-audio``, or *View > Sound* off
for a video exported from the viewer, leaves the sound track out.

Images and videos are rendered with finer levels of detail and farther
scenery than the viewer draws in its window, so that plants and grass
neither change their detail nor appear close to the camera as it moves:
a level of detail tolerance of 2 pixels in place of the viewer's 8, and the
scenery out to three times its ``draw_distance``. *Settings > Rendering >
Export level of detail tolerance* and *Export draw distance* set them, and
``--lod-tolerance`` and ``--draw-distance-scale`` set them for a render from
the command line. Farther scenery takes longer to render.

``shift --help`` lists the options. ``--frame X,Y,Z,RADIUS`` aims the view at a
sphere instead of the whole model, for a close up.

A mesh whose material has an opacity below 1 (``d`` in an OBJ's ``.mtl`` file) lets
light through in the ray traced view: it shows what is behind it and casts a lighter
shadow, with no refraction. The other render modes draw it solid.

The viewer maps the light of the scene to the colors of the screen with a
tone curve, chosen in *Edit > Settings > Rendering > Tone mapping*.
*Reinhard*, the default, maps a light :math:`x` to :math:`x / (1 + x)`.
*ACES filmic* gives more contrast in the mid tones, deepens the shadows and
rolls off the highlights without clipping them. *Exposure* brightens or
darkens the image in stops: each stop doubles or halves the light before the
curve is applied. Images and videos rendered from the command line use the
saved settings; ``--tone-map reinhard|aces`` and ``--exposure STOPS`` set
other values for one render.

A camera's shutter is open for part of each frame, and what moves while it
is open is blurred in the image. *Edit > Settings > Rendering > Motion blur*
gives the ray traced view that blur; the exposure is the *Shutter angle*'s
share of 360 degrees of a frame at the *Video* panel's frame rate and speed,
so that the window shows the blur a video exported with them has. At the
default 180 degrees and 30 frames per second the shutter is open for
1/60 s.

- *Off*, the default, shows every frame as at an instant.
- *Fast* blurs each frame along the motion of its pixels, in real time,
  with the reconstruction filter of McGuire et al. (*A reconstruction
  filter for plausible motion blur*, I3D 2012). The motion is that of the
  bodies between the opening and the closing of the shutter, from their
  recorded poses, and that of the camera, which follows its body the same
  way or else moves as it did since the frame before. A spinning wheel's
  pixels blur over its own disc, the pixels of other bodies only by the
  motion of the wheel as a whole.
- *Shutter* renders each image and each frame of a video as the mean of its
  ray traced samples (``--samples``, or the *Video* panel's *Ray Traced
  Samples*), taken at the middles of equal shares of the exposure: the
  bodies, the wheels and the camera move through the exposure, and the
  light of the samples is averaged before the tone curve, as a sensor
  gathers it. Each sample is blurred over its share of the exposure, which
  joins the copies the samples would leave of a fast body. The window
  shows *Fast*.

A model's ``follow_camera`` ``shutter_angle`` sets the shutter angle for
that model. ``--motion-blur off|fast|shutter`` and ``--shutter-angle
DEGREES`` set them for one render, over the model's, and ``--fps`` gives an image's frame rate. The exposure
reaches past the computed results only as far as their ends: an image at the
last time computed is blurred over the first half of its exposure only.

.. code:: bash

   # 2 s of the vehicle at a 180 degree shutter, 16 samples a frame
   build/shift/main/shift examples/vehicle/vehicle_terrain.json \
     --video polo.mp4 --time 2 --size 1920x1080 --samples 16 \
     --follow chassis --follow-ground --motion-blur shutter

.. _following-a-body:

To keep a moving body in view, tick *follow* in the *Camera* box of the
*Simulation* tab and pick the body. The camera then keeps its place relative to
that body, moving and turning with it, and you can still orbit, pan and zoom.
With ``--image``, ``--follow`` does the same: the view is set at the start and
follows the body to ``--time``.

A model can open following a body: ``follow_camera`` in its
``model_parameters`` (see the model file's *Follow camera*) names the body,
the mode below, where the camera starts relative to the body and the
drone's distances. The *Camera* box shows them and changes them at once;
*Start here* takes the camera's present place and direction relative to
the body as the start, and *File > Save* writes the changes to the model
file. Images and videos start the same way. On the command line,
``--follow`` (with ``--follow-ground`` or ``--follow-drone``) takes the place
of the model's body and mode, and ``--view`` or ``--frame`` the place of its
start.

In *body* mode the body looks still, because the camera moves with all of its
motion. To see a vehicle bounce and tilt, choose *ground* mode
(``--follow-ground``): the camera stays level, at the height of the ground under
the body, and turns only with the body's heading.

In *drone* mode (``--follow-drone``) the camera is that of a camera drone,
which takes off from where the camera is and keeps that place relative to the
body: its distance, its height and its bearing from the direction in which the
body moves. It starts no nearer the body than 15 m and no farther than 80 m,
the ``nearest`` and ``farthest`` of the model's ``follow_camera`` ``drone``;
a nearer ``nearest`` with ``--frame`` of a small radius, or zooming in,
brings it close enough to show the wheels and the ground under them. The
*Camera* box shows these distances and those of the pull back below in drone
mode. Behind is therefore where the body has come from, whichever way the
body faces; until the body has moved 1 m, its heading stands in for the
direction of motion. That direction turns the place followed slowly, with a
lag of 2 s and at most 0.5 rad/s, so that a hairpin does not swing the place
around the body faster than the drone can fly. The camera looks ahead of the
body by 0.6 times the distance the drone is behind it, so that the road coming
up is in view with the body. The drone flies as a quadcopter does, its
acceleration and speed limited, so it falls behind in tight turns and catches
up after them. It keeps clear of what is in its way, by the distances below
for a drone that starts 15 m or more from the body (the ``follow_camera``
``drone`` ``ground_clearance``, ``least_height``, ``tree_clearance`` and
``body_clearance``). For a nearer ``nearest`` those not given shrink in
proportion, so that a drone asked to be 1 m from a vehicle flies at the
height of its wheels:

- the ground, from the height map of the terrain and the level of the
  still water of a liquid (it flies over the water, and over a body in the
  water holds its height over the water): it stays at least 3 m above
  the ground under it, climbs over a hill between it and where it is going,
  and never comes within 1.2 m of the ground; its camera, under the drone,
  never comes within 5 cm of it;
- what the model fixes in place, the meshes of its fixed body other than
  the terrain and the scenery: as the ground, at least 3 m over their tops and 1 m out from
  their sides. It looks 3 s ahead along the way it is going, over a band
  2 m wide, and climbs early enough to pass at least 2 m (two thirds of the
  height kept over the ground) over what stands
  there at its speed, however thin, braking as it climbs
  where it cannot climb in time; it stops at a wall rather than flying
  through it;
- the trees and other upright scenery: it keeps 2.5 m from them, going round
  them or over them, and its camera never comes within 1 m (0.4 times as
  far) of one. Its camera keeps out of lower scenery too, a bush or a rock
  as tall as the camera can come down to;
- the moving bodies, the one it follows among them: its camera never comes
  within 0.3 m of the box of a body's meshes. Asked for a place inside the
  box, it stays over the box or at its side, the nearer, never under the
  body. The distances of the drone are from the body's origin: to follow a
  vehicle 1 m behind, its start is 1 m behind the vehicle's back;
- the line to the body: it climbs until the body is hidden neither behind the
  ground nor behind a tree, the line passing at least 1 m (a third of the
  height kept over the ground) over the top of each tree it crosses.

On a mountain road the drone keeps to the side of the body that faces down
the mountain, so that the hill does not stand between it and the body: the
place it flies after is mirrored across the body to that side. It crosses
to the other side when the ground there is at least 2 m lower, comparing the
ground out to 24 m on each side, and stays on a side for at least 4 s. It
flies across; it is never moved across at once.

The drone does not hold still where it is asked to be. It rises and sinks
by 4.5 % of its distance from the body over 17 s, and now and then, at uneven
times for a few seconds to some tens of seconds, it pulls back to up to two
and a half times its distance from the body and climbs by up to 22 % of it,
showing more of the road (the ``pull_back``, ``pull_rise`` and
``pull_periods`` of the model's ``follow_camera`` ``drone``, the periods of
the two slow waves that time the pulls). With ``establishing_shot`` it
pulls back once instead: it opens the run pulled back, holds there that
many seconds, flies in over 10 s and stays close; ``greatest_height`` keeps
it from climbing far over the body to see it past overhanging trees. The
same moment of the run always puts it at the same place, so a replay or a
rendered video repeats it.

Orbiting, panning and zooming set where the drone flies. While the run is
paused the drone moves there at once; while the run plays it flies there.

The *Section* box of the *Simulation* tab cuts the models with a plane, to
show their insides: a bed of particles, the parts of an assembly. Ticking the
box turns the section on. *Plane* picks the plane of the inertial frame,
*x-y*, *y-z* or *z-x*, whose normal is :math:`z`, :math:`x` or :math:`y`.
*Rotation* turns the plane about the :math:`x`, :math:`y` or :math:`z` axis
through the origin, by the angle in degrees, and *Offset* moves it from the
origin along its turned normal :math:`\underline{n}`, in the model's units
of length; the plane holds the points :math:`\underline{p}` with
:math:`\underline{n} \cdot \underline{p} = \mathit{offset}`. *Seen from*
picks the side of the plane the model is looked at from: with *+*, the
half on the side :math:`\underline{n}` points to is cut away, and with
*-*, the other half. A solid cut shows a flat face along the plane, lit as
a face of the plane would be. A liquid (see :doc:`../force-modules/sph-fluid`)
is cut too: its cut face, a face of clear water, shows the height of its
surface along the plane and, refracted, what lies behind it. The floor, the sky and the water are not
cut, and the ray traced view traces its rays only through the half kept,
so its shadows and reflections are those of the cut models.
``--section PLANE,SIDE,OFFSET[,AXIS,ANGLE]`` sets the same for an image or a
video:

.. code:: bash

   # the bed of the asteroid example, cut through the impact along the z-x
   # plane, seen from +y
   build/shift/main/shift impact.h5 --image section.png --time 1 \
     --view 90,15 --frame 0.02,0,-0.165,0.12 --section z-x,+,0

For a model with the particles of a DEM, the *Particles colored by speed* box of
the *Simulation* tab colors each particle by the speed :math:`v` of its center
of mass, to show a wave moving through a bed. With *At rest below*
:math:`v_r` and *Full at* :math:`v_f`, a particle is drawn at

.. math::

   s = \min\left(\max\left(\frac{v - v_r}{v_f - v_r}, 0\right), 1\right)

along the color map of the stresses (*Edit > Settings > Flexible Bodies*),
with opacity :math:`o_r + (1 - o_r)\, s`, where :math:`o_r` is *Opacity at
rest*. Particles at rest are seen through, and the particles that move hide what
is behind them. *At rest below* keeps particles that settle or creep from
clouding the bed. The rasterizer draws the moving particles (opacity of at
least one half) in depth order and blends the others over them; the ray
tracer passes each particle with the probability of the light it lets
through. ``--particle-speed FULL[,OPACITY[,REST]]`` sets the same for an image
or a video; with ``--section``, the inside of the bed is seen:

.. code:: bash

   # particles moving faster than 3 mm/s opaque, those slower than 0.5 mm/s
   # at rest, 3 % opaque
   build/shift/main/shift impact.h5 --image wave.png --time 0.5 \
     --view 90,15 --frame 0.02,0,-0.165,0.14 --section z-x,+,0 \
     --particle-speed 0.003,0.03,0.0005

To export part of a run, use the film strip in the *Video* box of the
*Simulation* tab. Drag its two handles, or type in *Start* and *End*, to choose
the part to keep. The view shows the frame under a handle as you drag, and
hovering over the strip shows a larger preview. *Refresh Preview* redraws the
strip from the current camera.

Adding to the model
-------------------

.. figure:: ../images/examples/double_pendulum.jpg
   :width: 50%
   :alt: double_pendulum.json at 1 s

   double_pendulum.json at 1 s

:source:`examples/pendulum/double_pendulum.json` adds a second link on a
joint at the ``distal`` frame of the first. Beyond bodies and joints, a
model can include:

* force modules, which apply forces between bodies or on joints:
  contact, tires, bushings and rubber mounts, beams, belts, hydraulic
  cylinders (:ref:`force-modules`);
* sensors, which measure signals of the model as it runs
  (:ref:`sensors`);
* controllers, which read sensors and drive joints (:ref:`controllers`);
* geometry for display and collision geometry for contact
  (:ref:`model-file`).

Each of these has a short runnable example in ``examples/``; the
:ref:`examples` page lists them all.
