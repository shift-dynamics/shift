.. _model-file:
.. title:: Model File

Model File
==========

A *Shift* model is a JSON file whose structure follows the objects it
creates: each object in the file becomes an object of the same name in the
program, and each key a parameter of it. The tables on this page list
every key, and are generated from the source code, where each object
declares its keys, so they show what this version of *Shift* reads.

A model may be written in JSON or in YAML: a file ending in ``.json`` is read
as JSON, and one ending in ``.yaml`` or ``.yml`` as YAML. The organization of
the file is the same in both, with the same keys and values, so everything on
this page applies to either. ``examples/pendulum/pendulum.json`` and
``examples/pendulum/pendulum.yaml`` are the same model. In YAML, mappings are
the objects and sequences the arrays; an unquoted ``true``, ``false``,
``null``, number (``12``, ``1.5``, ``1e-3``) is read as that type, and a
quoted value is always text. Anchors, aliases and the merge key ``<<`` can
share values between objects, and comments start with ``#``.

Comments are allowed: ``//`` starts a comment that runs to the end of the
line. A key that is not required may be left out; its default is given in
its description. Arrays of objects (bodies, joints, force modules, ...)
create one object per entry, and the ``type`` of each entry selects which
kind of object it is.

.. contents:: On this page
   :local:
   :depth: 1

Layout
------

.. code:: javascript

   {
     "model_parameters": {...},   // units, gravity, solver, integrator, loggers
     "frames": [...],             // frames on the fixed body (the ground)
     "lights": [...],             // lights of the 3D view
     "terrain": [...],            // elevation maps
     "surface_materials": [...],  // the materials of the ground
     "scenery": [...],            // trees, bushes, grass and rocks on the ground
     "environment": {...},        // sky, sun, fog, water and stars
     "contact": {...},            // contact model of the environment
     "collision_geometry": [...], // collision geometry of the fixed body
     "overlay": [...],            // readouts drawn over the 3D view
     "assemblies": [              // the model itself
       {
         "name": "machine",
         "bodies": [...],
         "joints": [...],
         "force_modules": [...],
         "sensors": [...],
         "controllers": [...],
         "assemblies": [...]      // subassemblies, nested to any depth
       }
     ]
   }

The top level of the file is the fixed body. It has a frame named
``origin`` without being given one, and its frames, lights, terrain and
collision geometry are fixed in space.

.. shift-parameters:: shift/core/context.cc

.. shift-parameters:: shift/core/body/fixed.cc
   :function: Fixed::DeclareParameters

Names
-----

Every body, joint, frame and module has a ``name``. A name may be used only
once at one level: among the assemblies, bodies, joints, force modules,
sensors, controllers or constraints of an assembly, or among the frames,
lights, geometry or collision geometry of a body. A model that repeats one does
not load, even if the objects are not active. The same name is allowed in a
different assembly or body, and objects of different kinds, such as a body and
a force module, may share a name, as each object is identified by its fully
qualified name, ``<assembly>__<subassembly>__<name>``. A joint names the
bodies it connects as ``[[body], frame]``: ``[["fixed"], "origin"]`` is the
origin of the fixed body, ``[["boom"], "pivot"]`` the frame ``pivot`` of
the body ``boom``. Force modules and lights name frames as ``[body, frame]``.
The body is looked for in their own assembly first, then anywhere in the
model. If several bodies elsewhere have that name, the model does not load:
give the fully qualified name, such as ``machine__left__load``, to choose one.
Sensors, controllers and force
modules that name a joint or a sensor look for it in their own assembly.
Each body has a frame ``origin`` at its origin, which needs no entry.

Including other files
---------------------

A model file may include other model files, so that a vehicle, a robot or an
environment is written once and used by many models. ``include`` is allowed
only in an assembly. It is a file name, an object that names a file with
``"file"`` and may give an ``"override"`` (see `Overrides`_), or an array of
either. A relative name is
taken from the directory of the file the ``include`` is written in, and an
included file, JSON or YAML, may include others in the same way.

Each file included is a model file. The assemblies at its top level become
subassemblies of the assembly that includes it, after the subassemblies it
lists itself; their bodies and joints stay in their own assembly. Its
``model_parameters`` are folded into the model's, so a model needs only the
one ``include``, and the other keys at its top level (``terrain``,
``surface_materials``, ``scenery``, ``environment``, ``frames``, ``lights``,
...) are merged into the top level of the model:

.. code:: javascript

   // rally.json
   {
     "model_parameters": {...},
     "assemblies": [
       {"name": "rally",
        "bodies": [...],
        "joints": [...],
        "include": ["../vehicles/polo.json",
                    "../environments/forest/forest.json"]}
     ]
   }

   // as read: polo.json's assembly "polo" is a subassembly of "rally", and
   // the forest's terrain, scenery and environment are the model's
   {
     "model_parameters": {...},   // rally.json's, then polo.json's, then the forest's
     "terrain": [...], "surface_materials": [...], "scenery": [...],
     "environment": {...},
     "assemblies": [
       {"name": "rally", "bodies": [...], "joints": [...],
        "assemblies": [{"name": "polo", ...}]}
     ]
   }

When merging, the including file comes first: objects are merged key by key;
two arrays of objects (``terrain``, ``loggers``, ...) are joined, the
including file's elements first, and an element that the same place of the
same file gives twice alike (a file included twice) is kept once; anything else (a
number, a string, a vector such as ``gravity`` or a frame's ``T``, a list of
names) is the including file's when it gives one, so the model file's own
value wins where both give one. ``solvers`` and ``integrators`` are settings,
not collections: every solver listed runs, so each is taken whole, the model
file's if it gives them, else those of the first included file that does. A
warning names each value of an included file's ``model_parameters`` that the
model's replaces. Names must still be unique at each level (see Names_): two
included files that give frames or terrain of the same name do not load.

The files that an included file names, such as meshes, textures and elevation
maps, are found next to it, then in its own ``include_directories`` (in the
``model_parameters`` at its top level), taken from its directory. They are not
added to the model's include directories: each file finds what it names from
where it is, so two included files may each name a ``textures/sand.jpg`` of
their own. The program keeps, beside the model, the file and the place in it
that each included part comes from; the model as printed, logged or saved
holds only what its files hold. The viewer's *File > Save* writes each edit to
the file, and the place in it, that the edited value comes from.

Overrides
*********

``"override"`` in an include gives values that replace the included file's in
the model that includes it, leaving the file as it is. The override is laid
out as the file is: its keys are the file's keys, and an array of objects in
the override (``assemblies``, ``bodies``, ``joints``, ``lights``, ...) gives
the file's elements in order, by position. An empty object ``{}`` leaves an
element as it is, and an array shorter than the file's leaves the elements
after it as they are. Any other value, a vector such as ``T`` or ``axis``
among them, replaces the file's whole:

.. code:: javascript

   {"name": "left",
    "include": {
      "file": "../arm/arm.json",
      "override": {
        "assemblies": [{                     // the file's first assembly
          "bodies": [{}, {"inertia": {"mass": 2.0}}],   // its second body
          "joints": [{"initial_displacement": 0.5}]}],  // its first joint
        "lights": [{"name": "headlamp", "intensity": 200}]}}}

Two rules let an override add and replace whole objects:

* An element past the end of the file's array is added: an override of
  ``controllers`` with one more element than the file has gives the model one
  more controller. An added element is a whole object, so ``{}`` past the end
  is an error.
* An object given another ``"type"`` than the file's is replaced whole: none
  of the file's keys are kept, so the override gives every key that the new
  type needs, its ``name`` among them. A key the new type requires and the
  override leaves out is an error that names the object and the key.

.. code:: javascript

   "override": {"assemblies": [{
     "force_modules": [{"name": "left_front_tire", "type": "tire", ...}],
     "controllers": [
       {"name": "throttle", "type": "map", ...},   // replaces a schedule
       {}, {},
       {"name": "driver", "type": "driver", ...}]}]}   // added past the file's three

An override is applied after the included file's own includes are expanded,
so it reaches into the files that the file includes through their
subassemblies, and before the file's ``model_parameters`` are folded into the
model's, whose own values still win. An object or an array where the file has
something else, and ``include_directories`` (which are the file's own), are
errors. The file names that an override gives are found as the included
file's are.

Elements are matched by position, so an override follows the file it is
written for: when that file gains, loses or reorders elements of an array the
override reaches into, the override applies to whichever elements are then in
those positions, without an error. An override is best kept with the file it
overrides in view, and checked when that file changes.

An edit in the viewer to a value that an override gives is saved to the
override; an edit to any other value of the included file is saved to that
file, and so changes every model that includes it.

Including a file more than once
*******************************

An included model is attached to the fixed body through the frames at the
top level of its file (``[["fixed"], "pivot"]``). Overriding those frames
places it, so one file can be included several times at different places.
Names are unique on the fixed body, so each copy also overrides the names of
its frames and lights, and the names that refer to them:

.. code:: javascript

   // arm.json: an arm hung from the frame "pivot", lit by the lamp "lamp"
   {"frames": [{"name": "pivot", "T": [0.0, 0.0, -2.0]}],
    "lights": [{"name": "lamp", "type": "point", "parent": ["fixed", "pivot"]}],
    "assemblies": [{"name": "arm", "bodies": [...],
                    "joints": [{"name": "hinge", "parent": [["fixed"], "pivot"], ...}]}]}

   // the arm twice, three meters apart
   "assemblies": [
     {"name": "left", "include": {"file": "../arm/arm.json", "override": {
        "frames": [{"name": "left_pivot", "T": [0.0, -3.0, -2.0]}],
        "lights": [{"name": "left_lamp", "parent": ["fixed", "left_pivot"]}],
        "assemblies": [{"joints": [{"parent": [["fixed"], "left_pivot"]}]}]}}},
     {"name": "right", "include": {"file": "../arm/arm.json", "override": {
        "frames": [{"name": "right_pivot", "T": [0.0, 3.0, -2.0]}],
        "lights": [{"name": "right_lamp", "parent": ["fixed", "right_pivot"]}],
        "assemblies": [{"joints": [{"parent": [["fixed"], "right_pivot"]}]}]}}}
   ]

A copy whose names are not overridden gives frames and lights of the same
name as the other copy, which do not load (see Names_), unless they are
alike, in which case both copies share them. A model that is to be placed
attaches to frames of its own, not to ``[["fixed"], "origin"]``, which no
override moves. The expanded model holds only the keys of its files, so
*File > Save and flatten* writes each copy with its frames as overridden.

Model parameters
----------------

.. shift-parameters:: shift/core/model_parameters.cc

``units``:

.. shift-parameters:: shift/core/units.cc

The units name the units of the numbers in the file; the force modules'
defaults (and the descriptions on these pages) assume SI units.

Follow camera
*************

``follow_camera`` names the body the viewer's camera follows when the model
or its log opens, where the camera starts relative to that body, and how it
follows: ``mode`` ``"body"`` moves and turns the camera with the body,
``"ground"`` keeps it level at the height of the ground under the body,
turning with its heading, and ``"drone"`` flies a camera drone after the
body (see :ref:`following-a-body`). ``body`` is the name the viewer's
*Camera* box lists. Without ``follow_camera`` the viewer opens with the view
that frames the model and follows nothing. ``shutter_angle`` is the share of
each frame's time, of 360 degrees, that the camera's shutter is open in the
viewer's shutter motion blur (``--motion-blur shutter``): a camera in
daylight without a neutral density filter shoots at a short shutter, as
60 degrees, which shows small fast things such as thrown stones as short
streaks; film's 180 degrees smears them. Not given, the viewer's own setting
holds (180 degrees unless changed in its settings), and ``--shutter-angle``
takes the place of either. The *Camera* box shows and sets it, written to
the file with File > Save. None of it acts on the dynamics.

.. code-block:: json

   "model_parameters": {
     "follow_camera": {
       "body": "chassis",
       "mode": "drone",
       "start": {"T": [-9.0, 0.0, -4.0]},
       "drone": {"nearest": 8.0},
       "shutter_angle": 60.0
     }
   }

.. shift-parameters:: shift/core/follow_camera.cc
   :function: FollowCamera::DeclareParameters

``start`` is the camera's pose in the body's frame, in the form of the
model's other poses, with +z down. The camera looks along the x axis of
``R`` (its y is the camera's right); a camera has no roll, so only that
direction counts. Without ``R`` the camera looks at the body's origin. In
ground mode the start is in the level frame through the body's origin,
turned with its heading only, so that the camera starts at the same place
however the body pitches or rolls when the model opens or the video starts.
In
drone mode the drone takes the start's bearing from the body, within its
``nearest`` and ``farthest`` distances.

.. shift-parameters:: shift/core/follow_camera.cc
   :function: FollowCameraStart::DeclareParameters

``drone`` sets how the camera drone keeps its distance from the body. The
defaults suit a car on a road through hills, as the Glendora Mountain Road
run, which pulls back now and then to show the land; a vehicle fording a
river, seen close enough to show its wheels and the ruts under them, might
take ``"nearest": 8.0``. ``establishing_shot`` makes the pull back once,
at the start, in place of the periodic pulls of ``pull_periods``: the drone
opens the run pulled back all the way (``pull_back`` times its distance,
raised by ``pull_rise`` times it), holds there for ``establishing_shot``
seconds to show the land about the body, flies in to its distance over the
next 10 s and stays there for the rest of the run, as close as ``nearest``
for a view of the wheels and the ground. ``ground_clearance``,
``least_height`` and ``tree_clearance`` set how near the ground and the
trees the drone comes; not given, they are 3 m, 1.2 m and 2.5 m times ``nearest`` / 15 m for a
``nearest`` under 15 m, so that ``"nearest": 1.0`` follows a vehicle 1 m
behind at the height of its wheels. ``body_clearance`` keeps the camera out
of the box of each moving body's meshes, the body followed among them: a
camera asked to be nearer the body than its box stays over the box or at its
side; not given, it is 0.3 m for a ``nearest`` under 15 m. With ``nearest``
15 m or more and none of the clearances given, the drone flies exactly as it
did before the keys: its camera is not kept from the bodies, and of the
scenery it keeps clear of only what stands as high as a tree, 1.5 m, not the
lower bushes. The distances are from the body's origin, which may be deep in a
vehicle: a start 1 m behind its back follows it that close.

The drone climbs to keep the body in sight over the ground and the trees
between them; under trees whose crowns hang over a track, that takes it far
over the body. ``greatest_height`` limits the climb: the drone rises no more
than ``greatest_height`` over the point it looks at on the body (and no
higher than where it is asked to be, which may be higher, as in the
establishing shot) and looks through the crowns from there. It still climbs
over the ground and the trees on its way. Not given, the climb is not
limited. The drone takes each tree as a cylinder as wide as its crown from
the ground up; ``"tree_profile": true`` takes it as wide as its mesh is at
each height instead, its crown up there and its trunk under it, so that the
drone flies under crowns that hang over a track rather than round or over
them. ``least_distance`` is the least the drone comes to the body, level:
flying after a body that slows, as a vehicle entering water, or flying in
from the establishing shot, it brakes and stops short of that distance. Not
given, it comes as near as its flight takes it. The camera looks ahead of
the body by ``look_ahead`` times the drone's distance behind it (0.6 not
given), so that the body stands low in the view and the way ahead above
it; less shows more of the ground behind and beside the body, as the ruts
a vehicle leaves. ``pull_out_time`` and ``pull_out`` pull the drone out
once late in the run: from ``pull_out_time`` it eases out over 10 s to
``pull_out`` times its distance, higher in proportion, and stays there.

A ``"ground"`` camera follows the body at a fixed place in the level frame
under it, turned with the body's heading, as for a view from above and
ahead of a vehicle looking back at it. ``frame_lag`` (s) takes the frame's
heading and height over that time, so that the camera does not sway with
the body's yaw or the ground under it; not given, the frame follows at
once. ``frame_jump`` (s, 5 not given): a jump of the playback that long or
longer takes the frame at once.

.. shift-parameters:: shift/core/follow_camera.cc
   :function: FollowCameraDrone::DeclareParameters

The drone's flight is set by groups of keys inside ``drone``, each key
defaulting to how the drone flew before it, so that a model without them
flies as before: ``flight`` (its spring, acceleration, speed, integration
and smoothing), ``clearances`` (the ground and hillsides beside it, and
what the model fixes in place), ``preview`` (the way ahead it climbs
for), ``sight`` (the line to the body), ``trees``, ``framing`` (the frame
it flies in, the side it keeps to, the bob, the pulls and their easing)
and ``water`` (the frame on the water and the drone over it). A key "in
proportion" is not a value of its own until given; the drone then takes
it in proportion to another key, as the description says. A value out of
its range stops the model from loading.

.. code-block:: json

   {"drone": {"nearest": 9.0,
              "flight": {"natural_frequency": 0.8, "max_speed": 30.0},
              "water": {"follow": true, "lag": 2.0}}}

.. list-table:: ``drone`` ``flight``
   :header-rows: 1
   :widths: 18 12 8 12 50

   * - Key
     - Default
     - Unit
     - Range
     - What it does
   * - ``natural_frequency``
     - 1.2
     - rad/s
     - (0.0, 100.0]
     - the natural frequency of the critically damped spring that flies the drone to where it is asked to be: higher follows more tightly
   * - ``max_acceleration``
     - 20.0
     - m/s^2
     - (0.0, 1000.0]
     - the most the drone accelerates
   * - ``max_speed``
     - 70.0
     - m/s
     - (0.0, 1000.0]
     - the most the drone flies at
   * - ``step``
     - 1/120
     - s
     - (0.0, 1.0]
     - the longest step of the drone's integration
   * - ``longest_flight``
     - 5.0
     - s
     - (0.0, 1e6]
     - the longest the playback may move on between two frames for the drone to fly the time; a longer jump (the playback sought) puts it where it is asked to be
   * - ``look_at_lag``
     - 0.3
     - s
     - (0.0, 100.0]
     - the smoothing of the velocity of the point the drone looks at, which least_distance holds the drone's speed to
   * - ``goal_velocity_lag``
     - 0.3
     - s
     - (0.0, 100.0]
     - the smoothing of the velocity of where the drone is asked to be, which is fed forward
   * - ``goal_acceleration_lag``
     - 0.4
     - s
     - (0.0, 100.0]
     - the smoothing of the acceleration of where the drone is asked to be, which is fed forward
   * - ``max_turn_rate``
     - 1.5
     - rad/s
     - [0.0, 100.0]
     - the fastest turn of where the drone is asked to be that it carries on when it previews its way
   * - ``gimbal``
     - 0.09
     - m
     - [0.0, 10.0]
     - how far below the drone's middle its camera hangs
   * - ``start_elevation``
     - 0.44
     - rad
     - [0.0, π/2]
     - the most the drone starts above the level of the body, however high the camera starts
   * - ``keep_braking``
     - 5.0
     - m/s^2
     - (0.0, 1000.0]
     - least_distance: the braking the drone allows for as it closes in, so that it stops short of the distance
   * - ``keep_gain``
     - 20.0
     - 1/s
     - [0.0, 1e4]
     - least_distance: how hard the drone's speed toward the body is held to what it can shed before the distance
   * - ``keep_frequency``
     - 3.0
     - rad/s
     - [0.0, 100.0]
     - least_distance: the spring that pushes the drone back out where it is nearer

.. list-table:: ``drone`` ``clearances``
   :header-rows: 1
   :widths: 18 12 8 12 50

   * - Key
     - Default
     - Unit
     - Range
     - What it does
   * - ``camera_floor``
     - 0.05
     - m
     - [0.0, 100.0]
     - the least the camera comes over the ground, however low the drone is asked to fly
   * - ``step_up``
     - 1.0
     - m
     - (0.0, 1000.0]
     - the rise of the ground from one step to the next that the drone takes as a wall and stops at, rather than jumping up it
   * - ``floor_frequency``
     - 4.0
     - rad/s
     - [0.0, 100.0]
     - how hard the drone is pushed up where it is lower over the ground under it than ground_clearance
   * - ``wall_gain``
     - 8.0
     - 1/s^2
     - [0.0, 1000.0]
     - how hard the drone is pushed away from and up off a hillside beside it, for each metre the ground there stands over its floor
   * - ``wall_reach``
     - [3.0, 6.0]
     - m
     - each (0.0, 1000.0]
     - the distances out from the drone at which it looks for a hillside beside it, in eight directions; the push of each falls off as the first over it
   * - ``structure_grid``
     - 1.0
     - m
     - (0.0, 100.0]
     - the squares of the grid of the tops of what the model fixes in place, which the drone flies over as over the ground
   * - ``structure_margin``
     - 1.0
     - m
     - [0.0, 100.0]
     - how much wider than what stands each square counts it

.. list-table:: ``drone`` ``preview``
   :header-rows: 1
   :widths: 18 12 8 12 50

   * - Key
     - Default
     - Unit
     - Range
     - What it does
   * - ``time``
     - 3.0
     - s
     - [0.0, 100.0]
     - how far ahead the drone previews the way it will fly, for what it must climb over
   * - ``spacing``
     - 0.75
     - m
     - (0.0, 100.0]
     - how far apart the points of the preview are along the way
   * - ``samples``
     - 320
     - —
     - 1 to 100000
     - the most points of the preview
   * - ``corridor``
     - 1.0
     - m
     - [0.0, 100.0]
     - how far to each side of the way the preview looks
   * - ``pass_clearance``
     - in proportion
     - m
     - ≥ 0
     - how high the drone passes over what it previews; not given, 2 m times ground_clearance / 3 m
   * - ``brake_share``
     - 0.6
     - —
     - [0.0, 1.0]
     - the share of max_acceleration the drone brakes with where it cannot climb over what it previews in time
   * - ``ground_time``
     - 2.0
     - s
     - [0.0, 100.0]
     - how far ahead along the preview the drone is raised to ground_clearance over the ground
   * - ``least_speed``
     - 0.5
     - m/s
     - [0.0, 1000.0]
     - the least speed, of the drone or of where it is asked to be, at which it previews its way
   * - ``path_spacing``
     - 2.0
     - m
     - (0.0, 1000.0]
     - how far apart the ground is sampled along the straight way to where the drone is asked to be
   * - ``path_samples``
     - 40
     - —
     - 1 to 100000
     - the most samples of the straight way to where the drone is asked to be

.. list-table:: ``drone`` ``sight``
   :header-rows: 1
   :widths: 18 12 8 12 50

   * - Key
     - Default
     - Unit
     - Range
     - What it does
   * - ``clearance``
     - in proportion
     - m
     - ≥ 0
     - how high over the ground and the trees the line from the drone to the point it looks at is kept; not given, 1 m times ground_clearance / 3 m
   * - ``share``
     - 0.8
     - —
     - (0.0, 1.0)
     - how much of the line to the point looked at, from the drone, is kept clear
   * - ``samples``
     - 8
     - —
     - 1 to 10000
     - the points along the line at which the ground is tested

.. list-table:: ``drone`` ``trees``
   :header-rows: 1
   :widths: 18 12 8 12 50

   * - Key
     - Default
     - Unit
     - Range
     - What it does
   * - ``camera_margin``
     - in proportion
     - m
     - ≥ 0
     - the least the camera keeps from a tree, to its side or over its top; not given, 1 m times tree_clearance / 2.5 m
   * - ``height``
     - in proportion
     - m
     - ≥ 0
     - the least height of the scenery that counts as a tree to keep clear of; not given, 1.5 m times least_height / 1.2 m
   * - ``push``
     - 25.0
     - m/s^2
     - [0.0, 1000.0]
     - how hard the drone is pushed away from a tree it is within tree_clearance of, at the most
   * - ``climb``
     - 15.0
     - m/s^2
     - [0.0, 1000.0]
     - how hard the drone is pushed up over such a tree, at the most
   * - ``times``
     - [0.0, 0.25, 0.5, 1.0]
     - s
     - each [0.0, 100.0]
     - the times ahead, along its velocity, at which the drone looks for the trees about it

.. list-table:: ``drone`` ``framing``
   :header-rows: 1
   :widths: 18 12 8 12 50

   * - Key
     - Default
     - Unit
     - Range
     - What it does
   * - ``heading_lag``
     - 1.0
     - s
     - (0.0, 100.0]
     - the time constant with which the frame the drone flies in turns after the body's heading
   * - ``turn_rate``
     - 0.8
     - rad/s
     - (0.0, 100.0]
     - the fastest the frame turns
   * - ``swing_speed``
     - 30.0
     - m/s
     - (0.0, 1000.0]
     - the fastest the place asked for swings around the body as the frame turns
   * - ``motion_step``
     - 1.0
     - m
     - (0.0, 100.0]
     - how far the body moves between the samples of the direction it moves in, which heads the frame: behind is where it has come from
   * - ``side_reach``
     - [8.0, 16.0, 24.0]
     - m
     - each (0.0, 1e4]
     - the distances out to each side of the body at which the ground is compared, to keep the drone on the side that faces down a hill
   * - ``side_along``
     - 10.0
     - m
     - [0.0, 1e4]
     - how far ahead and behind the body the ground to each side is compared too
   * - ``side_drop``
     - 2.0
     - m
     - [0.0, 1e4]
     - how much lower the ground on the other side must be for the drone to cross to it
   * - ``side_dwell``
     - 4.0
     - s
     - [0.0, 1e4]
     - the least time the drone stays on a side
   * - ``bob_period``
     - 17.0
     - s
     - (0.0, 1e4]
     - the period of the slow wave that bobs the drone up and down
   * - ``bob_height``
     - 0.045
     - —
     - [0.0, 10.0]
     - how far the drone bobs, times its distance from the body; 0 for not at all
   * - ``pull_threshold``
     - 0.55
     - —
     - [0.0, 1.0)
     - the level of the two pull waves (0 to 1) above which the drone pulls back
   * - ``pull_width``
     - 0.35
     - —
     - (0.0, 1.0]
     - over how much more of the waves' level the pull back grows to pull_back
   * - ``establishing_ease``
     - 10.0
     - s
     - (0.0, 1e4]
     - how long the drone takes to fly in after the establishing shot
   * - ``pull_out_ease``
     - 10.0
     - s
     - (0.0, 1e4]
     - how long the drone takes to pull out from pull_out_time

.. list-table:: ``drone`` ``water``
   :header-rows: 1
   :widths: 18 12 8 12 50

   * - Key
     - Default
     - Unit
     - Range
     - What it does
   * - ``follow``
     - true
     - —
     - true, false
     - the frame the drone flies in is raised to the surface of the water under the body, so that the drone keeps its height over the water; false: over the ground under the water
   * - ``lag``
     - 1.0
     - s
     - [0.0, 1e4]
     - the time constant over which the frame rises and falls with the water, which the body stirs; 0 for at once
   * - ``over``
     - true
     - —
     - true, false
     - the drone flies over the water as over the ground; false: through it, kept only over the ground under it
   * - ``cell``
     - 0.5
     - m
     - (0.0, 100.0]
     - the cells of the water's free surface the drone flies over
   * - ``particles``
     - 4
     - —
     - 1 to 1000
     - the particles a cell holds for its surface to count, so that fewer drops flying over the water do not raise it


The *Camera* box shows the body, the mode and the drone's distances, and
changes them at once. Under its *Advanced* fold it shows every other key of
``drone``: the shot's (``establishing_shot``, ``greatest_height``,
``least_distance``, ``look_ahead``, ``pull_out_time``, ``pull_out``,
``tree_profile``) and each group's in a box of its own; in ground mode it
shows ``frame_lag`` and ``frame_jump``; *Start here* takes the camera's present pose relative
to the body as the start. *File > Save* writes what the box changed to
``follow_camera`` (a ``follow_camera`` it makes holds the box's ``body`` and
``mode``), in the file the model parameters came from. Images and videos
(``--image``, ``--video``) start with ``follow_camera`` too. ``--follow``,
with ``--follow-ground`` or ``--follow-drone``, takes the place of its body
and mode, and ``--view`` or ``--frame`` the place of its start; the drone's
distances are always the model's.

Solvers
*******

``"type": "rnca"``, the run-time optimized natural constraint algorithm,
sets up and solves the equations of motion (see :ref:`about`).

.. shift-parameters:: shift/core/solver/rnca.cc

Models without closed loops can instead use an articulated-body solver (see
:ref:`articulated_body_algorithms`), which needs no constraint Jacobian or
generalized mass matrix:

* ``"type": "aba"``, the articulated-body algorithm, for serial chains and
  branched trees;
* ``"type": "dca"``, the divide-and-conquer algorithm, for serial chains and
  branched trees with mass and inertia in every body. It is slower than
  ``"aba"`` on one processor; its assemblies are organized for parallel
  evaluation.

Both take only the ``type`` parameter and stop with an error, at
initialization, on a model they cannot solve.

``"type": "auto"`` chooses for each tree of the model: the trees without closed
loops are solved by ``"aba"`` (or ``"dca"``, see ``tree_solver``) and the trees
with closed loops by RNCA, whose parameters it also takes. The tree solver adds
no work to the RNCA solve, so a model of several robots, one of which has a
closed loop, pays the cost of the constraint Jacobian for that one only.

.. shift-parameters:: shift/core/solver/auto.cc

Integrators
***********

Every integrator advances the coordinates over ``time_span`` and reports
the state, to the loggers and the viewer, every ``time_step``. The loop
closure equations of a model with closed loops are kept satisfied by
Baumgarte stabilization, which pulls the coordinates back onto the
constraints at the rate ``omega_n``.

.. shift-parameters:: shift/core/integrator/base.cc

``"type": "ode113"``: variable step, variable order Adams–Bashforth–Moulton
predictor–corrector, which chooses its steps to keep the error of each
within ``relative_error`` and ``absolute_error``. Its steps are not limited
by ``time_step``, which only sets how often results are reported.

.. shift-parameters:: shift/core/integrator/ode113.cc

.. _fast-modes:

Why the steps are small: the fast modes
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

ODE113 is an explicit method: it stays stable only while each step is short
compared with the fastest motion of the model. Near a state, the model
behaves like the linear equations
:math:`\dot{\underline{x}} = \mathbf{A}\,\underline{x}`, and each
eigenvalue :math:`\lambda = \sigma \pm i\omega` of :math:`\mathbf{A}` is a
mode, a motion that oscillates at :math:`\omega` (rad/s) and grows or
decays at the rate :math:`\sigma` (1/s). The steps stay stable roughly while

.. math::

   h\,|\lambda| \lesssim 1

for every mode, so a stiff spring, a heavily damped joint or a friction law
that changes steeply with slip speed (a clutch, a limited-slip differential)
can force steps far shorter than the motion that matters needs. Raising
``relative_error`` then barely helps: the steps are limited by stability,
not by accuracy.

``shift-cli --linearize <time>`` simulates the model to that time, computes
:math:`\mathbf{A}` there by finite differences of the equations of motion
(the forces of the force modules and controllers and the rates of their
internal states included), and prints the fastest modes, ten by default
(``--modes <n>`` for more). For each mode it lists the eigenvalue, the
frequency and damping ratio, the step :math:`h = 1/|\lambda|` it allows, and
the coordinates and internal states that take part in it most:

.. code:: bash

   build/shift/main/shift-cli --linearize 8 --modes 5 examples/vehicle/vehicle_terrain.json

A model with closed loops is linearized without Baumgarte stabilization, so
the motions that would break a loop show up as eigenvalues of 0 and do not
hide the modes of the mechanism.

``"type": "rk4"``: the classical fixed step Runge–Kutta method, with steps
of ``step_size``.

.. shift-parameters:: shift/core/integrator/rk4.cc

``"type": "generalized_alpha"`` and ``"type": "hht"``: implicit methods,
which evaluate the forces at the end of each step and solve for the
accelerations there by Newton's method. Their steps are not limited by the
stability bound above, so a stiff model takes steps set by
``absolute_error`` and ``relative_error`` alone; each step costs more than
an explicit step. The fastest modes are damped rather than followed: with
``generalized_alpha``, ``rho_infinity`` sets how much (1 keeps them, 0 damps
them most), with ``hht``, ``alpha`` (0 keeps them, -1/3 damps them most).
All the generalized coordinates are integrated. The velocity constraints of
closed loops are solved with the equations of motion, and the position
constraints hold at the end of every step by a correction of the dependent
coordinates, without Baumgarte stabilization, so ``omega_n`` is not used;
the methods are second order with ``alpha`` 0 or ``rho_infinity`` 1 as
well. They work with the ``rnca``, ``aba``, ``dca`` and ``auto`` solvers,
for flexible bodies of thousands of elastic coordinates as well (see
:ref:`flexible-bodies`, Implicit integration of ANCF bodies), except with
``auto`` on a model with closed loops, whose trees' part of the iteration
matrix is then dense.

When Newton's method fails within a step (it diverges, converges slowly or
runs out of iterations), the iteration matrix is formed again from the
forces' tangents at the current iterate, and Newton's method continues from
there. If it fails again, a model with at most 200 generalized velocities and
internal states forms the matrix by finite differences, one evaluation of the
equations of motion per column; a larger model rejects the step and repeats
it with a quarter of its size, which costs far less. The last line of the
log counts the matrices formed each way.

.. shift-parameters:: shift/core/integrator/alpha.cc

.. shift-parameters:: shift/core/integrator/generalized_alpha.cc

.. shift-parameters:: shift/core/integrator/hht.cc

.. code:: javascript

   "integrators": [{"type": "generalized_alpha", "time_span": 10,
                    "time_step": 0.01, "rho_infinity": 0.8,
                    "absolute_error": 1e-6, "relative_error": 1e-4}]

Which models benefit from an implicit integrator
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The choice depends on what limits the steps of ``ode113``, and on the
tolerance.

*Stiff models take fewer, longer steps with an implicit integrator.* When
the steps of ``ode113`` are held down by the stability bound
:math:`h\,|\lambda| \lesssim 1` of a fast mode that the motion of interest
does not need (a stiff bushing, a torsionally stiff shaft, a clutch, the
high elastic modes of a flexible body, stiff contact closing a loop of track
links), ``hht`` and ``generalized_alpha`` take steps set by the tolerance
instead and damp the fast mode. A step costs more: Newton's method
evaluates the equations of motion two to six times a step and factors an
iteration matrix from time to time. The longer steps more than repay the
cost when the fast mode is far faster than the motion. ``shift-cli
--linearize`` (above) shows the fast modes of a model and the steps they
allow; when those steps are much shorter than the reporting interval, an
implicit integrator is likely to be faster.

*Non-stiff models at tight tolerances are faster with ode113.* ``ode113``
raises its order (up to 12) as the tolerance is tightened, so its steps
shrink slowly. The implicit methods are second order: their local error
grows as the cube of the step, so a tolerance 100 times tighter takes about
:math:`100^{1/3} \approx 4.6` times as many steps. At absolute tolerances
of :math:`10^{-8}` and below on a model without stiff modes (a pendulum, a
robot arm, a rigid linkage, a quarter car), ``ode113`` is three to fifty
times faster.

*Models near the balance run at about the same speed.* The vehicles, at
tolerances of :math:`10^{-4}`, have fast modes that limit the steps of
``ode113`` only part of the time (tires, suspension stops, drivelines).
Both integrators take a few hundred steps over a few seconds, within 30% of
each other in time. The steps of ``hht`` follow the internal states of the
force modules as well as the displacements: the hydraulic pressures of the
excavator take more than twice as many steps as its motion alone (444
against 188), and ``ode113`` is twice as fast there. A model whose steps are short
for reasons other than a stiff mode gains nothing from the implicit
integrator, which then pays for its iterations without taking longer
steps: on the tracked frame on deformable soil (``track_frame_scm``),
``hht`` takes 341 steps in 0.1 s, as fast as ``ode113``. Its shoes have 353
internal states, which the integrator eliminates before the motion, and
the soil modules give the derivatives of their forces and of the rates of
the states, so the iteration matrix is formed without differences.

*The same tolerance does not give the same accuracy.* Against a reference
at :math:`10^{-10}`, at the models' own tolerances, ``hht`` ended 10 to 100 times further off than ``ode113``: the
vehicle's velocities by 1.4% against 0.015%, the excavator's pressures by
0.4% against 0.06%. A comparison at equal accuracy tightens the tolerance
of the implicit integrator.

The steps of the implicit integrators are no longer than ``hmax``, which
defaults to ``time_step``: a model reported often takes at least one step
per report.

The release build (``-Dcpu=native``) gives the following simulation times,
each model with its own tolerances and ``hht`` with ``alpha`` -0.1, over the
time span shown:

.. list-table::
   :header-rows: 1
   :widths: 36 10 14 14 14 12

   * - Model
     - Span (s)
     - Tolerance (absolute, relative)
     - ``ode113`` (s)
     - ``hht`` (s)
     - Speed-up
   * - ``force_modules/powertrain``
     - 1
     - 1e-9, 1e-6
     - 0.141
     - 0.02
     - 7.0
   * - ``force_modules/bushing``
     - 1
     - 1e-8, 1e-6
     - 0.09
     - 0.013
     - 6.9
   * - ``cad/track_loop``
     - 0.2
     - 1e-4, 1e-4
     - 12.2
     - 5.1
     - 2.4
   * - ``klann_linkage/klann_walker``
     - 2
     - 1e-5, 1e-5
     - 0.249
     - 0.11
     - 2.3
   * - ``strandbeest/strandbeest``
     - 2
     - 1e-5, 1e-5
     - 0.602
     - 0.314
     - 1.9
   * - ``flex/slider_crank_flexible_rod``
     - 1
     - 1e-8, 1e-6
     - 0.271
     - 0.149
     - 1.8
   * - ``beach/strandbeest_beach``
     - 0.1
     - 1e-5, 1e-5
     - 0.046
     - 0.03
     - 1.5
   * - ``raptor/raptor``
     - 1
     - 1e-4, 1e-4
     - 0.047
     - 0.044
     - 1.1
   * - ``m1a2/m1a2``
     - 0.5
     - 1e-4, 1e-4
     - 3.84
     - 3.92
     - 1.0
   * - ``terramechanics/track_frame_scm``
     - 0.1
     - 1e-6, 1e-4
     - 0.833
     - 0.834
     - 1.0
   * - ``vehicle/vehicle``
     - 2
     - 1e-4, 1e-4
     - 0.023
     - 0.027
     - 0.85
   * - ``slider_crank/slider_crank``
     - 2
     - 1e-4, 1e-4
     - 0.0009
     - 0.0011
     - 0.82
   * - ``polo_r_wrc/polo_r_wrc``
     - 2
     - 1e-4, 1e-4
     - 0.057
     - 0.075
     - 0.76
   * - ``excavator/excavator``
     - 2
     - 1e-4, 1e-4
     - 0.006
     - 0.011
     - 0.55
   * - ``force_modules/quarter_car``
     - 1
     - 1e-8, 1e-6
     - 0.0019
     - 0.0048
     - 0.40
   * - ``force_modules/gear_mesh``
     - 1
     - 1e-10, 1e-7
     - 0.096
     - 0.319
     - 0.30
   * - ``force_modules/rubber_mount``
     - 1
     - 1e-8, 1e-6
     - 0.0043
     - 0.0158
     - 0.27
   * - ``kuka_lbr_iiwa_14_r820/kuka_iiwa``
     - 2
     - 1e-9, 1e-9
     - 0.0014
     - 0.0116
     - 0.12
   * - ``bricard/bricard``
     - 2
     - 1e-11, 1e-11
     - 0.0013
     - 0.041
     - 0.03
   * - ``pendulum/double_pendulum``
     - 2
     - 1e-9, 1e-9
     - 0.06
     - 3.26
     - 0.02

The double pendulum starts both joints at 1000 rad/s, so the second-order
method needs steps of about :math:`2 \times 10^{-6}` s at its tolerance.

.. _loggers:

Loggers
*******

See :ref:`logging`.

Frames
------

A frame is a coordinate system fixed in a body: an origin ``T`` and axes
``R`` relative to the body's origin. The rotation may be given in several
forms; give only one.

.. shift-parameters:: shift/core/frame.cc

.. code:: javascript

   "frames": [
     {"name": "distal", "T": [0, 0, 3]},
     {"name": "pin", "T": [0.5, 0, 0],
      "R": [[0, 0, -1], [0, 1, 0], [1, 0, 0]]}  // row by row
   ]

Assemblies
----------

.. shift-parameters:: shift/core/assembly.cc

An assembly that is not ``active`` is read but left out of the
simulation, with everything in it, which makes it easy to keep variants of
a model in one file.

Bodies
------

The default type, ``rigid``, is a rigid body. Its ``inertia`` gives the
mass and the moments and products of inertia about the center of mass, in
the body's axes; ``center_of_mass`` places the center of mass relative to
the body's origin.

.. shift-parameters:: shift/core/body/base.cc

.. code:: javascript

   {
     "name": "link1",
     "frames": [{"name": "distal", "T": [0, 0, 3]}],
     "geometry": [{"type": "mesh", "filename": ["link.obj", "link.mtl"]}],
     "center_of_mass": [0.0, 1.5, 0.0],
     "inertia": {"mass": 1.0, "Ixx": 1.0, "Iyy": 1.0, "Izz": 1.0,
                 "Ixy": 0.0, "Iyz": 0.0, "Izx": 0.0}
   }

``density`` computes the mass properties from the body's geometry as a
uniform solid. It is a convenience: state the mass, center of mass and
inertia of a body explicitly when they are known, since a solid model of a
hollow part, such as a fabricated boom, overstates its mass.

Geometry and materials
**********************

A body is drawn with the meshes in its ``geometry`` list: OBJ files (with
their MTL material files) or glTF files, placed in the body's axes. These
meshes draw the body (and give ``density`` its volume); contact uses the
body's collision geometry instead (see :doc:`../force-modules/contact`). ``scale`` sizes a mesh, so one mesh of a
unit box or cylinder can draw parts of any size, and a negative factor
mirrors it (``[1, 1, -1]`` is the mirror image of a part across its x-y
plane, as for the right hand part of a left hand one):

.. code:: javascript

   "geometry": [{"type": "mesh", "filename": ["meshes/cylinder_z_black.obj"],
                 "scale": [0.08, 0.08, 0.025],
                 "texture_mapping": "triplanar", "texture_scale": 0.05}]

.. shift-parameters:: shift/core/geometry/mesh.cc

The viewer shades meshes with metallic-roughness materials, read from the
MTL file of an OBJ mesh:

.. code:: text

   newmtl paint
   Kd 0.72 0.40 0.045                            # base color, linear
   Pm 0.0                                        # metalness, 0 to 1
   Pr 0.4                                        # roughness, 0 to 1
   map_Kd qrc:/textures/steel_base_color.png     # color image
   map_Pr qrc:/textures/steel_roughness.png      # roughness image
   norm -bm 0.2 qrc:/textures/steel_normal.png   # normal map and its strength

Image paths are relative to the MTL file, or name a texture built into the
viewer as ``qrc:/textures/<file>``, which needs no file next to the model.
The built-in textures are the images in :tree:`assets/textures`: brushed
steel (``steel_base_color.png``, ``steel_roughness.png``,
``steel_normal.png``), and ground surfaces (``asphalt``, ``asphalt2``,
``concrete``, ``concrete_wall``, ``cracked_sand``, ``grass`` and
``pebbles``, each a ``.jpg`` color image with ``_normal`` and
``_specular`` maps), and rock (``rock.jpg`` and ``rock_normal.jpg``, Poly
Haven's *Rock Boulder Dry*, CC0), which the viewer draws the particles of a DEM
with. Terrains name them the same way, e.g.
``"texture_filename": "qrc:/textures/asphalt.jpg"``. A mesh without
texture coordinates, as many OBJ files are, takes images with
``"texture_mapping": "triplanar"``.

``"type": "free_body"`` is a body moving freely in space without a joint,
placed by its own initial pose and velocity:

.. shift-parameters:: shift/core/body/free.cc

.. _model-file-flexible-bodies:

Flexible bodies
***************

:ref:`flexible-bodies` explains the elements, the meshing, the attachments
and the viewer's displays with pictures; this section lists the keys.

``"type": "modal"`` and ``"type": "nodal"`` are flexible bodies made from a
finite element model of one of their geometries (``fe_geometry``): a solid
of a STEP file (a ``cad`` geometry of the body), or a solid closed by the
triangles of a mesh file (a ``mesh`` geometry, e.g. an OBJ or STL file, whose
triangles meet edge to edge, every edge shared by two). When the model
loads, *Shift* meshes the solid with 10-node tetrahedra (Netgen; for a STEP
solid, the mid-side nodes on the boundary are moved onto the exact surfaces;
a mesh's triangles are remade at about ``element_size``, finer where the
surface curves, the new points on the given triangles), assembles the stiffness
and lumped mass matrices from ``density``, ``youngs_modulus`` and
``poisson_ratio``, and reduces them to a few elastic coordinates:

- each frame used by a joint or a chord, and each frame listed in
  ``attachments``, is tied to the mesh. A revolute joint's frame is tied to
  the cylindrical faces coaxial with the joint's axis (its bores, or its pin
  if it has no bore); a spherical joint's frame to the spherical faces
  centred on it. A mesh has no such faces: its bores, pins, sockets and
  balls are found from its triangles, those facing the joint's axis (or
  centre) at one distance from it that wrap at least about a quarter of the
  way round it (``faces`` cannot be given). Any other frame inside the material
  is made a node of the
  mesh, exactly where it lies, and is tied to that node and the nodes of the
  elements around it; a frame outside the material (or one given a
  ``radius``) is tied to the nodes within ``radius`` of it
  (``element_size`` by default). Points of ``retained_points`` inside the
  material are mesh nodes too. By
  default the frame moves with the mean motion of those nodes (``"spider":
  "rbe3"``); ``"rbe2"`` moves the nodes rigidly with the frame;
- a frame that holds the parent side of a ``prismatic`` joint (a frame on
  the axis of a bore of the body, whose child slides along the bore) is a
  *sliding attachment*: rays cast from it at right angles to the joint's
  axis find the bore's wall, which is cut along the axis into equal
  lengths, each tied to a station on the axis at its middle. The stations'
  motions are interpolated along the axis by a natural cubic spline,
  continued in a straight line beyond the first and last stations. The
  joint's child bears on the bore over its *bearing*: ``bearing_length``
  centred on the child's frame if given, else where the surface of the
  child's mesh or STEP geometry lies on the bore (within 5 % of its radius,
  facing across the axis: two lands of a piston give two parts), else the
  bore's diameter centred on the child's frame. The child moves with the
  mean motion of the bore's wall under the part of its bearing within the
  bore, as if those nodes were averaged into it: the mean of the
  interpolated translation, and the rotation that best fits the motion of
  the wall (from the change of the translation along the bearing and the
  turn of the sections). The joint's influence coefficients and
  accelerations include this motion through the deforming body. The
  stations are the fewest (two or more, each at least ``element_size``
  long) whose compliance at the child is within 1 % of the full finite
  element model's at positions along its travel, or beyond which more
  stations no longer lower that error by a tenth (then the mesh limits
  it); the log gives the bearing, its source, the stations and that error.
  Where some rays find no wall, or a face across the axis, the wall is an
  open guide (a slot or a rail), its radius the mean distance of the walls
  found. A frame's entry in ``attachments`` may give ``fixed_bearing``,
  ``[from, to]`` along the axis from the frame: a part of the body that
  also carries the child at a place fixed in the body, as the gland of a
  hydraulic cylinder's barrel carries the rod while the piston slides in
  the bore. That part's wall (found by rays from the axis at its middle,
  and a wall other than the one the child slides along) is tied as an
  attachment of its own, and the child moves with the mean motion of both
  walls under it, each weighted by its circumference. A child that slides
  out of its bore, less than a tenth of its bearing (or of the bore, if
  shorter) left within it, stops the simulation with a message naming the
  body, the frame and the joint coordinate;
- the frame of the body's parent joint holds the body (its reference frame),
  and each other tied frame gives six static modes: the deflection of the
  body when that frame alone moves;
- ``modal`` adds fixed-interface vibration modes (Craig–Bampton), the lowest
  ``mode_count`` of them (10 by default), those below
  ``maximum_frequency``, or those listed in ``modes_kept`` (counted from 0,
  the lowest); ``nodal`` adds instead the three translations of the mesh node
  nearest each of ``retained_points`` (Guyan).

The mass properties come from the mesh and the density, so ``inertia`` and
``center_of_mass`` are not used. A force module or sensor that acts on a
frame of a flexible body moves with the deformation only if that frame is
listed in ``attachments``.

.. code:: javascript

   {
     "name": "connecting_rod",
     "type": "modal",
     "density": 7850, "youngs_modulus": 2.1e11, "poisson_ratio": 0.3,
     "fe_geometry": "rod", "element_size": 0.006,
     "mode_count": 4, "damping_ratio": 0.02,
     "geometry": [{"name": "rod", "type": "cad",
                   "filename": "connecting_rod.step"}],
     "frames": [{"name": "big_end"},
                {"name": "small_end", "T": [0.25, 0.0, 0.0]}]
   }

The analysis is kept in a file beside the model (``fe_cache``, by default
``<model>.<assembly>__<body>.fe.h5``) and runs again only when something it
depends on changes: the STEP file, the material, the mesh sizes, the
attachments or the retained points, or a choice of modes beyond those
computed. Choosing other modes among those computed reads the file again.

.. shift-parameters:: shift/core/body/flex_build.cc
   :function: Flex::DeclareFiniteElementParameters

``modal`` also takes:

.. shift-parameters:: shift/core/body/modal.cc

``nodal`` also takes:

.. shift-parameters:: shift/core/body/nodal.cc

Each entry of ``attachments``:

.. shift-parameters:: shift/core/body/flex_build.cc
   :function: FlexAttachment::DeclareParameters

In the viewer, a flexible body is drawn deformed as the model runs: its
``fe_geometry`` CAD, the exact surface displaced as the surface of its mesh
around it, where the graphics device has tessellation and compute shaders
(Vulkan), and otherwise (and for a ``mesh`` geometry, in the color of its
material) the surface of its mesh. *Edit > Settings > Flexible Bodies >
Deformation scale* magnifies the deformation (but not the part of it that moves the body as a
whole). The body's panel can draw the surface of its mesh in place of the
CAD, the edges of its elements over either surface and, as points, the nodes
the joints' attachments tie to the body's frames (both in raster mode only),
and the stress on the surface drawn, the CAD's or the mesh's, which the
*Flexible Bodies* settings and the viewer's
``--image`` options ``--mesh-surface``, ``--mesh-edges``,
``--constrained-nodes`` and ``--stresses`` do for every flexible body. The
stress of each surface node in each shape is computed with the modes (at
the node in each element around it, averaged by the elements' volumes) and
kept in ``fe_cache``; as the body deforms, the GPU sums them with the
elastic coordinates (not magnified by the deformation scale). On the CAD
surface, each point takes the stress of the mesh's surface nearest it,
interpolated over the element face it follows as it deforms. Edit >
Settings chooses what is drawn: the von Mises or Tresca stress, a principal
stress, a component in the body's coordinates, or the safety factor, the
body's ``yield_strength`` over its von Mises stress (a body without one is
not colored); and, for each, either the stress now or the greatest (in
magnitude) at each point over the states recorded up to the time shown. It
also chooses the color map and its range: from 0 (minus the largest, for a
principal stress or a component) to the largest on each body as it is drawn,
or a fixed range, in the model's units of stress; the safety factor is drawn
over its own range, the smallest factors at the map's end. The status bar
shows the range, and the smallest safety factor. ``yield_strength`` can be
changed in the body's panel as the model runs. The panel also opens
the mode window, which lists the static modes and every vibration mode
computed with its frequency and draws the one selected on the body; the
panel's mesh sizes and the modes checked there are written to the model
(as ``element_size``, ``minimum_element_size`` and ``modes_kept``) by the
panel's Apply, which loads it again. Meshing the solid and
computing its modes, when they are not read from ``fe_cache``, can take a
while; the viewer loads the model in the background, showing what it is
doing, and its Cancel stops the load.

``"type": "ancf"`` is a cable, or with ``"element": "beam"`` a slender
beam that also twists, or with ``"element": "shear_beam"`` a beam that
also shears, made of a chain of absolute nodal coordinate elements along a
path, or with ``"element": "shell"`` a thin shell made of
a grid of such elements over a rectangle, flat or wrapped around a
cylinder (or a layered shell's, over a profile revolved about an axis), or
with ``"element": "layered_shell"`` a shell of the same grid
that also shears across its thickness, made of orthotropic layers, without
a finite element mesh, bilinear between its nodes or, with
``"interpolation": "bicubic"``, smooth across them (see
:ref:`flexible-bodies`). It takes, besides
``density`` (a layered shell's ``layers`` give their own):

.. shift-parameters:: shift/core/body/ancf.cc
   :function: Ancf::DeclareParameters

``section``:

.. shift-parameters:: shift/core/body/ancf.cc
   :function: AncfSection::DeclareParameters

``surface``:

.. shift-parameters:: shift/core/body/ancf.cc
   :function: AncfSurface::DeclareParameters

its ``revolved``:

.. shift-parameters:: shift/core/body/ancf.cc
   :function: AncfRevolved::DeclareParameters

Each entry of a layered shell's ``regions``, from the edge :math:`x = 0`:

.. shift-parameters:: shift/core/body/ancf.cc
   :function: AncfRegion::DeclareParameters

Each entry of a layered shell's ``layers``, listed from the side opposite
its normal to the side of it:

.. shift-parameters:: shift/core/body/ancf.cc
   :function: AncfLayer::DeclareParameters

Each entry of an ``ancf`` body's ``attachments``:

.. shift-parameters:: shift/core/body/ancf.cc
   :function: AncfAttachment::DeclareParameters

For example, a hose clamped at its root with a frame at its free end:

.. code:: javascript

   {"name": "hose", "type": "ancf", "element": "cable",
    "density": 1150.0, "youngs_modulus": 5.0e6,
    "section": {"radius": 0.006},
    "path": [[0.0, 0.0, 0.0], [0.6, 0.0, 0.0]], "element_count": 12,
    "damping_ratio": 0.0, "clamped_root": true,
    "attachments": [{"frame": "tip", "node": 12}],
    "frames": [{"name": "tip", "T": [0.6, 0.0, 0.0]}],
    "geometry": []}

and a flat strip, its width along the section's :math:`\underline{e}_2`
and its height along ``section_up`` (here :math:`y`), so that it is thin
in :math:`z`:

.. code:: javascript

   {"name": "strip", "type": "ancf", "element": "beam",
    "density": 1150.0, "youngs_modulus": 5.0e6, "poisson_ratio": 0.49,
    "section": {"width": 0.003, "height": 0.03},
    "section_up": [0.0, 1.0, 0.0],
    "path": [[0.0, 0.0, 0.0], [0.5, 0.0, 0.0]], "element_count": 10,
    "attachments": [{"frame": "tip", "node": 10}],
    "frames": [{"name": "tip", "T": [0.5, 0.03, 0.0]}],
    "geometry": []}

a rubber sheet clamped along its edge at :math:`x = 0`:

.. code:: javascript

   {"name": "sheet", "type": "ancf", "element": "shell",
    "density": 1150.0, "youngs_modulus": 5.0e6, "poisson_ratio": 0.45,
    "thickness": 0.003, "size": [0.3, 0.2], "element_counts": [6, 4],
    "clamped_edge": "x0", "geometry": []}

and a closed tube of radius 0.05 m, 0.4 m long, with a frame at node
:math:`(4, 0)` of its free end:

.. code:: javascript

   {"name": "tube", "type": "ancf", "element": "shell",
    "density": 1150.0, "youngs_modulus": 5.0e6, "poisson_ratio": 0.45,
    "thickness": 0.002, "size": [0.4, 0.3141592653589793],
    "element_counts": [4, 8], "surface": {"cylinder": 0.05},
    "clamped_edge": "x0",
    "attachments": [{"frame": "end", "node": 32}],
    "frames": [{"name": "end", "T": [0.4, 0.0, 0.0]}],
    "geometry": []}

and a cylindrical panel of a cord ply in rubber, its cords at 30° to the
axis, between two rubber layers:

.. code:: javascript

   {"name": "panel", "type": "ancf", "element": "layered_shell",
    "size": [0.2, 0.3], "element_counts": [4, 6],
    "surface": {"cylinder": 0.3}, "clamped_edge": "x0",
    "layers": [
     {"thickness": 0.002, "density": 1100,
      "youngs_moduli": [1e7, 1e7, 1e7], "poisson_ratios": [0.45, 0.45, 0.45],
      "shear_moduli": [3.4e6, 3.4e6, 3.4e6]},
     {"thickness": 0.001, "density": 1300,
      "youngs_moduli": [2e9, 1.5e7, 1.5e7],
      "poisson_ratios": [0.3, 0.3, 0.45],
      "shear_moduli": [5e6, 5e6, 5e6], "angle": 0.5235987755982988},
     {"thickness": 0.002, "density": 1100,
      "youngs_moduli": [1e7, 1e7, 1e7], "poisson_ratios": [0.45, 0.45, 0.45],
      "shear_moduli": [3.4e6, 3.4e6, 3.4e6]}],
    "geometry": []}

and a tire's carcass, a half torus of radius 0.1 m on a rim of radius
0.25 m (the profile and the layers abridged here), both beads held, in bands of bead,
sidewall and tread, inflated and pressed on the ground by a tire module
of ``"tire_type": "ancf"`` (see :doc:`../force-modules/tire`):

.. code:: javascript

   {"name": "carcass", "type": "ancf", "element": "layered_shell",
    "surface": {"revolved": {"rim_radius": 0.25,
      "profile": [[0.0, -0.1], [0.0707, -0.0707], [0.1, 0.0],
                  [0.0707, 0.0707], [0.0, 0.1]]}},
    "element_counts": [6, 32], "clamped_edge": "x",
    "regions": [
     {"elements": 1, "layers": [<bead>]},
     {"elements": 1, "layers": [<sidewall>]},
     {"elements": 2, "layers": [<tread>]},
     {"elements": 1, "layers": [<sidewall>]},
     {"elements": 1, "layers": [<bead>]}],
    "geometry": []}

Joints
------

A joint connects the frame of a parent body to the frame of a child body
and lets the child move relative to the parent in the ways of its type.
The coordinates of every joint are the generalized coordinates of the
model.

.. shift-parameters:: shift/core/joint/base.cc

``"type": "revolute"``: a hinge about ``axis`` of the parent frame; one
coordinate, the angle.

.. shift-parameters:: shift/core/joint/revolute.cc

``"type": "prismatic"``: a slider along ``axis``; one coordinate, the
displacement.

.. shift-parameters:: shift/core/joint/prismatic.cc

The polynomial stiffness and damping of revolute and prismatic joints act
on the joint as the force (or torque)
:math:`-(a_0 + a_1 q + a_2 q^2 + \dots) - (b_0 + b_1 \dot q + \dots)`,
e.g. ``"stiffness_coefficients": [-50, 2e4]`` is a spring of 20 kN/m
preloaded to push with 50 N where the coordinate is zero.

``"type": "spherical"``: a ball joint; three rotations, represented by a
quaternion.

.. shift-parameters:: shift/core/joint/spherical.cc

``"type": "screw"``: a screw, one coordinate: the angle :math:`q` turned about
``axis`` (in the parent frame), with the child advancing along the axis by
``pitch`` :math:`\cdot q`. The pitch is the advance per radian, so a thread
that advances :math:`l` per turn has a pitch of :math:`l / 2\pi`; a positive
pitch is a right-handed screw, and a pitch of zero is a revolute joint. The
joint's force acts on the angle :math:`q`; a force :math:`f` along the axis
on the child does the work of a torque :math:`f \cdot` ``pitch`` on the
coordinate.

.. shift-parameters:: shift/core/joint/screw.cc

``"type": "gear"``: a gear rolling on a gear of the parent, without
slipping. The parent frame is at the center of the parent gear, with its z
axis along the gear axis. The child frame is at the center of the child gear,
``separation`` away from it in the x-y plane of the parent frame. The
coordinate :math:`q` is the angle of the line of centers from the x axis of
the parent frame. As it grows, the child gear rolls around the parent gear
and turns about its own axis, relative to the parent frame, by
:math:`(1 + n) q`, where the ``gear_ratio`` :math:`n` is the radius of the
parent gear over the radius of the child gear, which is also the ratio of
their numbers of teeth. The ``separation`` of a pair of external gears is the
sum of their pitch radii. A gear inside a ring has a negative ratio and a
separation equal to the difference of the radii. For a parent gear that is
fixed, the joint is a planetary gear (the carrier is the line of centers).

.. shift-parameters:: shift/core/joint/gear.cc

:source:`examples/joints/screw_and_gear.json` shows both: four gears
with involute teeth in a train, each meshed pair joined by a gear joint that
closes a loop (the teeth mesh at every instant), and a right-handed and a
left-handed threaded rod turning through nuts on screw joints, which advance
in opposite directions. It is written by
:source:`examples/joints/make_screw_and_gear.py`, which makes the meshes.

Both coordinates are angles; give the two joints as for a revolute joint
(``initial_displacement`` and ``initial_velocity`` are in radians and radians
per second). A joint that closes a loop may be a screw or a gear joint like
any other.

``"type": "float"``: six degrees of freedom, three translations and three
rotations, for a body that is not otherwise joined, or is held only by
force modules.

A part of a model that no path of joints joins to ``fixed`` does not need
one: *Shift* adds a floating joint named ``_float_joint[k]`` from the origin
of ``fixed`` to the origin of the body of that part with the most joints (the
first in the file among equals), with the identity as its initial
displacement and zero initial velocity, and says so in an information
message. Write the floating joint yourself to choose the body, its initial
pose or its initial velocity.

.. shift-parameters:: shift/core/joint/float.cc

``"type": "rigid"``: no motion; the child is fixed to the parent at
``initial_displacement``. *Shift* merges rigidly joined bodies, so a rigid
joint costs nothing at run time.

.. shift-parameters:: shift/core/joint/rigid.cc

Closed loops need no special treatment: list every joint, including the one
that closes a loop. *Shift* finds a spanning tree, makes each remaining
joint a *chord* whose closure equations constrain the tree's coordinates,
and groups loops that share bodies into substructures.

Geometry
--------

Geometry is what the viewer draws, and what collision geometry is fitted
to. Files are found next to the model file or in its
``include_directories``; a relative include directory is taken from the
directory of the model file. The files named in an included file are also
found next to it and in its own include directories (see `Including other
files`_).

.. shift-parameters:: shift/core/geometry/base.cc

``"type": "mesh"``: a mesh file (OBJ with its MTL, glTF, ... anything
assimp reads). A material of a glTF file may be retroreflective, as the
sheeting of road signs and markers is: its ``extras`` give
``retroreflective``, the share (0 to 1) of the light falling on the surface
that is returned toward the light, in the color of the surface. The viewer
and the ray tracer draw it as the road's pavement markers are drawn
(see the roads of a terrain, below).

.. code-block:: javascript

   "materials": [
     {"name": "postmile", "extras": {"retroreflective": 0.05},
      "pbrMetallicRoughness": {"baseColorTexture": {"index": 0}}}]

A material of a glTF file may also give off its own light, as the lit
lenses of a traffic signal do: its ``emissiveFactor`` (linear RGB), scaled
by the ``emissiveStrength`` of the ``KHR_materials_emissive_strength``
extension when it is given, is added to the light the surface reflects, in
the viewer and in the ray tracer. The surface glows; it does not light
the surfaces about it.

.. code-block:: javascript

   "materials": [
     {"name": "lens_green_on", "emissiveFactor": [0.02, 0.8, 0.35],
      "extensions": {"KHR_materials_emissive_strength":
                       {"emissiveStrength": 1.0}},
      "pbrMetallicRoughness": {"baseColorFactor": [0.02, 0.8, 0.35, 1]}}]

.. shift-parameters:: shift/core/geometry/mesh.cc

``"type": "cad"``: the exact geometry of a STEP file (with the ``step``
option), tessellated for display and usable for exact contact.

.. shift-parameters:: shift/core/geometry/cad.cc

Collision geometry
------------------

Collision geometry is what the contact force module (see
:doc:`../force-modules/contact`) tests for contact. Without dimensions, a
collision geometry is fitted to the body's meshes (``fit_to``).

.. shift-parameters:: shift/core/collision_geometry/base.cc

========================= ===============================================
``type``                  shape
========================= ===============================================
``sphere``                a sphere of ``radius``, or the smallest sphere
                          around the meshes
``ellipsoid``             an ellipsoid of ``semi_axes``, or the smallest
                          ellipsoid around the meshes
``convex_hull``           the convex hull of the meshes, or a box of
                          ``half_extents``
``box``                   a box of ``half_extents``, or the smallest box
                          around the meshes along their principal axes
``cylinder``              a cylinder of ``radius`` and ``half_length`` along
                          the z axis of its ``pose``, or the smallest around
                          the meshes
``capsule``               a cylinder with a hemisphere on each end: the
                          points within ``radius`` of a segment of
                          ``half_length`` along the z axis of its ``pose``,
                          or the smallest around the meshes
``plane``                 a half space, for floors and walls
``cad``                   the exact surfaces of the body's CAD geometry
========================= ===============================================

.. shift-parameters:: shift/core/collision_geometry/sphere.cc shift/core/collision_geometry/ellipsoid.cc shift/core/collision_geometry/convex_hull.cc shift/core/collision_geometry/cylinder.cc shift/core/collision_geometry/capsule.cc shift/core/collision_geometry/plane.cc shift/core/collision_geometry/cad.cc

Terrain
-------

Terrains lie on frames of the fixed body. Tires drive on terrain (see
:doc:`../force-modules/tire`).

``"type": "basic"``: an elevation map from a TIFF image.

.. shift-parameters:: shift/core/terrain/base.cc shift/core/terrain/basic.cc

The image may be tiled, and may leave out the tiles that hold no samples, as
GDAL writes a GeoTIFF with the options ``TILED=YES`` and ``SPARSE_OK=TRUE``.
Only the tiles with samples are kept in memory, so that an elevation map of
the ground along a winding road takes the memory of that ground, not of the
rectangle around it. The samples left out, the samples equal to the image's
no-data value (its ``GDAL_NODATA`` tag) and NaN samples are missing: the
terrain has no surface over a cell that needs one of them, and a tire there
finds no ground. The bilinear surface over a cell needs its four corners,
the bicubic surface the 4 by 4 samples around it. The viewer draws only the
tiles with samples. From a map with no-data samples, GDAL writes such an
image as

.. code-block:: bash

   gdal_translate -co TILED=YES -co SPARSE_OK=TRUE -co COMPRESS=DEFLATE \
     -co PREDICTOR=3 -a_nodata nan road_dense.tif road.tif

An elevation map may hold coarser levels of samples, so that a road
surveyed at 0.5 m lies in mountains of 30 m samples within one surface. The
reduced resolution images of the TIFF, as GDAL writes the overviews of an
image, are its levels: level :math:`l`, the :math:`l`-th of them, has its
samples :math:`2^l` ``x_scale`` by :math:`2^l` ``y_scale`` apart, and its
sample :math:`(i, j)` lies where sample :math:`(2^l i, 2^l j)` of the first
image does. A level may be empty, or leave out tiles as the first image may.
Each place takes its surface from the finest level that has the samples
around it. Where a finer level ends, the control points it lacks within the
reach of its own are those of the coarser surface, subdivided to its
spacing, so that the surfaces of the two meet without a step or a kink
(the bicubic surface keeps its curvature across the edge). The levels need
not agree where they overlap: a map blends each level into the coarser one
over a band at its edge, else the surface changes there over a few samples
of the finer level. Tires, the soil models and the viewer see the same
surface. GDAL writes the levels from a VRT of the finest level that lists
the coarser ones as the ``<Overview>`` of its band, with
``-co COPY_SRC_OVERVIEWS=YES``.

A texture tiled over a large terrain repeats, and the eye picks out the
pattern. With ``texture_variation`` the viewer shifts the tiles by random
amounts in small patches, blending between them, and varies the brightness
slowly over tens of meters, so that the tiles no longer show.

``surfaces`` lay up to two other textures over the terrain's in patches, such
as dirt and grass among gravel. Each covers about the fraction ``coverage``
of the ground, in patches about ``patch_size`` across, placed by a noise of
the position on the terrain; the second lies over the first. The edges of a
patch follow the texture below it, so that bright stones show through the
edge of dirt laid over gravel. Surfaces change only the look, not the shape
of the terrain or its soil.

.. code-block:: json

   "texture_filename": "qrc:/textures/pebbles.jpg", "texture_scale": 0.5,
   "texture_variation": true,
   "surfaces": [{"texture_filename": "qrc:/textures/dry_sand.jpg",
                 "texture_scale": 2.0, "coverage": 0.35, "patch_size": 8.0},
                {"texture_filename": "qrc:/textures/grass.jpg",
                 "texture_scale": 2.0, "coverage": 0.15, "patch_size": 25.0}]

.. shift-parameters:: shift/core/terrain/surface_texture.cc

``"type": "scm"``: deformable soil (the Soil Contact Model), a grid of nodes
``spacing`` apart over the ranges ``x`` and ``y`` of the terrain frame. The
nodes start on the elevation map, or without ``filename`` on the xy plane of
the terrain frame. The soil models lower and raise them, and the terrain's
surface, as tires and other models see it, follows. It takes the keys of
``basic`` and needs a ``soil`` or a ``soil_map``. The soil contact force module
(see :doc:`../force-modules/soil`) puts bodies on it and leaves their ruts; the
nodes change only when the integrator accepts a step.

.. code-block:: json

   "terrain": [{"type": "scm", "name": "site", "parent": [["fixed"], "terrain"],
                "x": [-10, 10], "y": [-10, 10], "spacing": 0.05,
                "soil": {"name": "sandy_loam", "shear_modulus": 0.015}}]

.. shift-parameters:: shift/core/terrain/scm.cc
   :function: Scm::DeclareParameters

``bulldozing`` pushes the soil bodies press down to the rims of their ruts and
erodes it to the angle of repose (see :doc:`../force-modules/soil`):

.. code-block:: json

   "bulldozing": {"enable": true, "flow_factor": 1.0, "erosion_angle": 0.6,
                  "erosion_iterations": 30, "interval": 0.001}

.. shift-parameters:: shift/core/terrain/scm.cc
   :function: Bulldozing::DeclareParameters

``"type": "sph"``: soil as an elastoplastic continuum carried by particles
(smoothed particle hydrodynamics, SPH). The particles fill the ranges ``x``
and ``y`` of the terrain frame, ``spacing`` apart, from the surface (the
elevation map, or the xy plane of the terrain frame without one) down to
``depth``. Fixed markers under them and around them are the floor and walls
of a box. The particles flow, pile up and carry loads as a soil does, at a
far higher cost than the SCM terrain's nodes, so an SPH soil is usually a
region of an SCM terrain (see Regions below). The particles run on the GPU
(``"device": "gpu"``, see :doc:`../installation`) or, for small soils, on
the CPU (``"cpu"``). After each step the integrator accepts, the particles
advance to that step's time, in substeps no longer than their stable step
(set by the spacing and the soil's stiffness). The surface that tires and
other models see is the top of the particles. It is updated at each output
time.

The bodies of the soil contact force module (see :doc:`../force-modules/soil`)
press on the particles directly. Each body's collision geometry is filled
with markers, a spacing apart and half a spacing inside its surface. Over each
accepted step they follow the body, and the force the particles put on them
acts on the body over the next step. A body that starts inside the soil
pushes its particles out of the way first: those particles are removed.

That force is a step behind the body, which puts energy into a light body
resting on the soil when the steps are long. So an SPH soil limits the
integrator's longest step to ``substeps_per_step`` of its stable substeps
(by default 1: the bodies and the particles advance together). The
integrator keeps its own control of the step and order below that limit.
A larger ``substeps_per_step`` runs faster, and suits heavy bodies or bodies
driven along a set path, such as a blade on a prismatic joint.

Its soil needs, besides the friction angle, cohesion and unit weight, the
properties of the soil as a continuum: ``youngs_modulus`` and
``poisson_ratio``, and optionally ``dilatancy_angle`` (see
:doc:`../force-modules/soil`). Bekker's sinkage properties are not needed.

.. code-block:: json

   "terrain": [{"type": "sph", "name": "pit", "parent": [["fixed"], "terrain"],
                "x": [0, 1], "y": [0, 0.5], "depth": 0.2, "spacing": 0.02,
                "soil": {"cohesion": 0, "friction_angle": 0.52,
                         "unit_weight": 15700, "youngs_modulus": 2e6,
                         "poisson_ratio": 0.3}}]

.. shift-parameters:: shift/core/terrain/sph.cc
   :function: Sph::DeclareParameters

Regions
*******

A terrain can hold other terrains in its ``regions``, each over its own
``x`` and ``y``. Where a region lies, it is the terrain: tires and the soil
models see its surface and its soil. A region uses the frame of the terrain
that holds it, so it has no ``parent``. It starts from that terrain's
surface and soils. A region's ``soil`` changes the properties it names in
each of those soils, and keeps the rest. Regions must lie inside the terrain
that holds them, and must not overlap.

An SPH region in an SCM terrain gives SPH soil where a tool digs, and the
cheaper SCM nodes everywhere else. The region's soil adds the properties of
a continuum to the SCM terrain's soil. Under a region, the soil contact force
module leaves the SCM nodes alone, and the SCM surface is drawn at the
region's floor.

Soil a tool carries or throws out of an SPH region lands on the SCM terrain
around it. Every ``landing_interval`` (by default 10 ms), each particle
outside the region's ``x`` and ``y`` that has come down to the SCM surface
is removed, and its volume (its mass over the soil's density) is added to the
level of the nearest SCM node. With the SCM terrain's ``bulldozing`` enabled,
the soil that lands settles at the angle of repose. A particle that lands off
the SCM grid is lost: its volume is counted, with a warning, but goes
nowhere.

.. code-block:: json

   "terrain": [{"type": "scm", "name": "ground", "parent": [["fixed"], "terrain"],
                "x": [0, 20], "y": [0, 10], "spacing": 0.05,
                "soil": {"name": "lete_sand"},
                "regions": [{"type": "sph", "name": "pit", "x": [8, 10],
                             "y": [4, 6], "depth": 0.3, "spacing": 0.02,
                             "soil": {"youngs_modulus": 2e6,
                                      "poisson_ratio": 0.3}}]}]

Soil map
********

``soil`` gives a terrain one soil (see :doc:`../force-modules/soil`).
``soil_map`` gives soils by area: each sample of an 8 or 16 bit integer TIFF
is a value that selects a soil from ``soils``, and samples of 0 with no soil
of their own take the terrain's ``soil``. The soil at a point is that of the
nearest sample, so boundaries between soils stay sharp. The samples are
``x_scale`` by ``y_scale`` apart from the origin of the terrain frame, laid
out as the elevation map's (``coordinate_type``). A value with no soil, two
soils of one value or a float map stops the model from loading.

.. code-block:: json

   "soil": {"name": "dry_sand"},
   "soil_map": {"filename": "soils.tiff", "x_scale": 0.25, "y_scale": 0.25,
                "soils": [{"value": 1, "name": "sandy_loam"},
                          {"value": 2, "name": "clayey_soil_wet",
                           "shear_modulus": 0.02}]}

.. shift-parameters:: shift/core/terrain/soil_map.cc
   :function: SoilMap::DeclareParameters

Each soil of ``soils`` has the keys of a soil and its ``value``:

.. shift-parameters:: shift/core/terrain/soil_map.cc
   :function: MappedSoil::DeclareParameters

.. _surface-materials:

Surface materials and material maps
************************************

``surface_materials``, at the root of the model file, are the materials of
the ground: what each looks like, what the cameras will label it, and its
soil. A terrain's ``material_map`` lays them out by area: each sample of an
8 or 16 bit integer TIFF is a value that selects a material from
``materials``, by name. The materials replace the terrain's own texture. A
material map takes the place of a soil map: the soil at a point is that of
the material of the nearest sample, or the terrain's ``soil`` where the
material has none. The samples are ``x_scale`` by ``y_scale`` apart from the
origin of the terrain frame, laid out as the elevation map's
(``coordinate_type``), and a region takes the map of the terrain that holds
it. A material map may be tiled and leave out tiles as an elevation map may;
where it has no sample, the ground has no material and no soil.

The viewer and the ray tracer blend neighboring materials over
``blend_width`` on either side of a boundary. Where a material has a
``height_map_filename`` (a displacement map, light where the surface stands
up, as the stones of a gravel), the blend follows the heights: the
material's stones stand out of its neighbor near the boundary and its
hollows fill with it, instead of the two fading into each other. Each material's share of the
nearby samples is smoothed, so that boundaries do not follow the grid in
steps, and moved about by noise; the line where the share is one half is
where the soil changes. A value with no material, two materials of one value
or a material that is not among the surface materials stops the model from
loading.

.. code-block:: javascript

   "surface_materials": [
     {"name": "dry_sand", "label": "sand",
      "texture_filename": "qrc:/textures/dry_sand.jpg",
      "normal_map_filename": "qrc:/textures/dry_sand_normal.jpg",
      "texture_scale": 1.5, "soil": {"name": "dry_sand"}, "silt": 0.025,
      "clay": 0.03, "loose_depth": 0.001, "stones": 0.2},
     {"name": "wet_sand", "label": "sand",
      "texture_filename": "qrc:/textures/dry_sand.jpg",
      "texture_scale": 1.5, "color": [0.6, 0.55, 0.48], "roughness": 0.35,
      "soil": {"name": "lete_sand"}, "silt": 0.025, "clay": 0.03,
      "loose_depth": 0.001, "stones": 0.2, "moisture": 0.15}],
   "terrain": [{"type": "basic", "name": "beach", ...,
                "material_map": {"filename": "beach_materials.tiff",
                                 "x_scale": 0.25, "y_scale": 0.25,
                                 "blend_width": 0.3,
                                 "materials": [{"value": 0, "material": "dry_sand"},
                                               {"value": 1, "material": "wet_sand"}]}}]

.. shift-parameters:: shift/core/environment/surface_material.cc
   :function: SurfaceMaterial::DeclareParameters

What the tires feel of a material comes from three things. Its ``soil``
sets the sinkage, the compaction resistance (rolling resistance beyond the
tire's own) and, for the Iowa tire with ``"saturation": "soil"`` or a
``loose_shape``, the shape of the force against the slip: on soil it rises
to the friction with no peak. Its ``friction`` sets the size of the force,
the friction coefficient; without it, the tire's own applies on every
ground, so that grass and gravel differ only in shape and sinkage. Unlike the
soil, which is that of the nearest sample, the friction is blended between
samples.

The ground's properties for the dust the viewer raises and the sound of the
tires are the material's keys, set explicitly; nothing is taken from the
material's name, label, texture or soil. A material that sets none of them
raises no dust and makes no sound of stones.

.. list-table:: Surface material keys of the ground
   :header-rows: 1
   :widths: 20 16 12 52

   * - Key
     - Unit
     - Default
     - Meaning
   * - ``silt``
     - mass fraction, 0 to 1
     - 0
     - finer than 75 micrometres, the :math:`s` of the U.S. EPA's unpaved
       road dust (AP-42, 13.2.2): 0.083 for gravel and 0.085 for loam and
       dirt, the means of its samples of quarries' haul roads and of
       construction sites (AP-42, table 13.2.2-1); 0 raises no dust
   * - ``clay``
     - mass fraction, 0 to 1
     - 0
     - the water the clay holds before capillary bridges bind the dust,
       :math:`w' = 0.0014\,c^2 + 0.17\,c` (percent, of :math:`c` percent
       clay) :cite:`fecan1999`
   * - ``bulk_density``
     - kg/m³
     - 1600
     - of the loose surface layer as it lies
   * - ``loose_depth``
     - m
     - 0
     - of the loose layer of soil and stones a tread throws
   * - ``particle_diameter``
     - m
     - 150e-6
     - median diameter of the erodible particles, of the threshold friction
       velocity of the wind that lifts them :cite:`shao2000`
   * - ``moisture``
     - kg/kg, 0 to 1
     - 0
     - water per dry soil by mass (gravimetric): beyond :math:`w'` it raises
       the threshold :cite:`fecan1999` and the binding of the dust, which
       falls continuously as the ground gets wetter
   * - ``stones``
     - share, 0 to 1
     - 0
     - of the surface covered by loose stones, whose crunch the sound of the
       tires plays (``tire_sound``)
   * - ``color``
     - linear RGB
     - [1, 1, 1]
     - times the mean of the material's texture, or without one of the
       terrain's, the reflectance of the ground, which colors its dust
   * - ``friction``
     - coefficient
     - 0
     - the tires' friction coefficient on this ground, in place of their own
       (Iowa ``friction_coefficient``, Fiala ``u_max``, PAC2002 its lateral
       peak; see :doc:`../force-modules/tire`), blended bilinearly between the
       samples of a material map; 0, the tires' own

The look of a long gravel road needs more than one tiled texture. Five
keys of a surface material change only how the viewer and the ray tracer
draw it; the dynamics do not read them. ``hex_tiling`` draws its textures
hex-tiled, each hexagon of tiles turned and moved at random and blended so
that the texture keeps its contrast :cite:`heitz2018,mikkelsen2022`: no grid
of repeats shows. ``variation`` varies its brightness and hue over patches
``scale`` across (four octaves of value noise) and lays patches of lighter,
smoother dry fines ``fines_scale`` across over a share ``fines`` of it.
``stones_layer`` draws loose stones over the texture, at most one in each
cell of a jittered grid :cite:`worley1996` of the median ``size`` and of two
and a half times it, each an ellipse of random size, turn and shade raised
as a low dome of height ``relief``. ``marks`` darkens the ground where the
tires have rolled by up to ``darkening`` and smooths its stones away by up
to ``smoothing``, the more the load and slip of the tire, from the tires'
path in the results: the marks shown are those laid by the time shown, also
after a seek. ``thrown_stones`` draws stones the tires throw, of diameters
from ``smallest`` to ``largest`` whose shares by mass follow the
distribution of Rosin and Rammler :cite:`rosin1933`, of median ``median`` and
exponent ``spread``, truncated at ``largest``, the top size, which all of the
material passes: they fly with drag, bounce with the ``restitution``,
lie on the ground a few seconds and sink into it. Their mass is the share of
the loose layer between those sizes; the finer rest is the dust's grit. They
are drawn one for one, as many of each size as that mass holds, at four
diameters, 6, 10, 16 and 25 mm, each standing for the sizes nearest it by
ratio. The forest stage's gravel follows the gravel surfacing of South
Dakota's standard specifications :cite:`skorseth2000` (table 1: all of it
passing 19 mm, 50 to 78 % 4.75 mm, 37 to 67 % 2.36 mm, 13 to 35 % 0.425 mm and
4 to 15 % 0.075 mm): a distribution of median 3.8 mm and exponent 0.545,
truncated at its top size ``largest`` of 19 mm, passes 67, 51, 23 and 9.7 %
at those sieves, near the middle of each band, and of it the stones from 6 to
19 mm are drawn, none larger. Its berms are coarser: the traffic loosens the
surface, its fines are lost to dust and the stone and sand left loose are
whipped off to the edges :cite:`skorseth2000`, the gravel moved from the
wheel paths into ridges at the roadway edges :cite:`walker2002paser`. With
no gradation of such ridges found, they take the coarse limit of the same
bands (median 9.6 mm, exponent 0.665: 53, 36, 12.6 and 4.1 % passing), of the
same top size, 4 % fines (``silt``), and a loose layer of 3 mm, the depth a
wheel sinks into the heap; the wheel paths a loose layer of half the
gravel's, an estimate. The grit under the smallest stone is its sand
and fine gravel from 75 µm, in three classes by the sieves: fine sand to
0.425 mm, coarse sand to 2 mm and gravel above, each thrown with the share of
the distribution between its bounds and flying with the settling speed of
Ferguson and Church :cite:`ferguson2004` at the geometric mean of its
bounds. Thrown, it falls within a few metres, a short, low spray; it lofts
no dust of its own. The fines under 75 µm (the specification's 4 to 15 %
passing 0.075 mm) are the dust's, given by the material's ``silt`` (8.3 %
for the stage, at the middle of that range), ``clay`` and ``moisture``,
loosened at the rate of AP-42's unpaved roads :cite:`epa2006ap42unpaved`,
of which the vehicle's wake lofts a share, whatever the stones. Without ``thrown_stones`` all of the loose layer thrown
is grit of 2 mm.

A material wetter than its clay holds (``moisture`` beyond :math:`w'`)
shows darker: the share of its pores filled by the water beyond :math:`w'`
is wet, and a wet surface of albedo :math:`a_d` dry has the albedo

.. math::

   a_w = 1 - \frac{(1 - R)(1 - a_d)}{1 - p\, a_d}

of the light the ground reflects back up through the water, a share
:math:`p = 0.475` of it reflected back down at the water's surface for a
Lambertian ground under water and absorbed again, :math:`R = 0.02` the
water's reflectance at normal incidence :cite:`angstrom1925,lekner1988`.

.. code-block:: javascript

   {"name": "gravel", "texture_filename": "./textures/rocky_trail_diff.jpg",
    "texture_scale": 2.0, "hex_tiling": true,
    "variation": {"scale": 40.0, "brightness": 0.15, "hue": 0.06,
                  "fines": 0.3, "fines_scale": 5.0},
    "stones_layer": {"coverage": 0.35, "size": 0.025, "relief": 0.006,
                     "shade": 0.35},
    "marks": {"darkening": 0.25, "smoothing": 0.6},
    "thrown_stones": {"median": 0.0038, "spread": 0.545, "smallest": 0.006,
                      "largest": 0.019, "restitution": 0.3}}

.. shift-parameters:: shift/core/environment/ground_look.cc
   :function: GroundVariation::DeclareParameters

.. shift-parameters:: shift/core/environment/ground_look.cc
   :function: GroundStones::DeclareParameters

.. shift-parameters:: shift/core/environment/ground_look.cc
   :function: GroundMarks::DeclareParameters

.. shift-parameters:: shift/core/environment/ground_look.cc
   :function: ThrownStones::DeclareParameters

A terrain without a ``material_map``, or where its map has no sample, takes
the surface material its ``surface_material`` names, if any; where the map
has a sample, the map's material counts. The terrain keeps its own texture
and soil: ``surface_material`` gives only the ground's properties above.

.. shift-parameters:: shift/core/terrain/material_map.cc
   :function: MaterialMap::DeclareParameters

A material map's ``image`` is an aerial image of the land, which the viewer
and the ray tracer draw over the materials; the physics does not read it.
It is an 8 bit RGB or RGBA TIFF of sRGB colors, laid out as the material
map, with levels as an elevation map has: its reduced resolution images,
level :math:`l` spaced :math:`2^l` ``x_scale`` by :math:`2^l` ``y_scale``.
Its alpha is the share of the image over the materials, 0 for the materials
alone and 255 for the image alone, so that the materials of a surveyed
corridor fade into the image of the land around it. Where a level has no
samples (beyond it, its tiles left out, or samples of transparent black, 0
in every channel) the next coarser level shows, and where none has, the
materials alone. Farther off, the viewer reads the level whose samples are
about the size of a pixel, and blends the two nearest.

The image's ``height_filename`` gives what it shows depth: an 8 bit, single
channel TIFF of the height above the ground of what stands up in it (trees,
hedges, walls), in units of ``height_scale`` (m), laid out as the image and
with its levels. The viewer and the ray tracer follow the line of sight
from where it meets the terrain back toward the eye, up to 40 m along the
ground, find where it first passes below those heights, and draw the image
and its slope there. What stands up then rises in front of what lies behind
it and moves against it as the camera moves. The heights change neither the
outline of the terrain against the sky, nor its shadows, nor the physics.

.. code-block:: javascript

   "material_map": {"filename": "road_materials.tiff",
                    "x_scale": 0.5, "y_scale": 0.5, "materials": [...],
                    "image": {"filename": "road_image.tiff",
                              "x_scale": 2.0, "y_scale": 2.0,
                              "height_filename": "road_heights.tiff",
                              "height_scale": 0.2}}

.. shift-parameters:: shift/core/terrain/material_map.cc
   :function: MapImage::DeclareParameters

Each material of ``materials``:

.. shift-parameters:: shift/core/terrain/material_map.cc
   :function: MappedMaterial::DeclareParameters

The ``roads`` of a material map are paved roads whose lane markings the
viewer and the ray tracer paint on the terrain; the physics does not read
them. Each gives only the middle of the road, as control points ``points``
(:math:`x`, :math:`y` of the terrain frame), its ``width`` from edge to
edge, and the linear RGB colors of its lines. The middle is the centripetal
Catmull-Rom spline through the control points: the curve passes through
each point, and at the ends it leaves along the line to the next point. A
double solid line runs along the middle, two lines 0.10 m wide with a gap of
0.10 m between them, of ``center_color`` (left out where ``center_line``
is false, as on the streets of a town), and a solid line 0.12 m wide runs
0.15 m inside each edge, of ``edge_color``. The road's asphalt, the
material of the map found most under its middle, is laid along the road: its
texture is read at the distance along the road and across it, so that it
turns with the road, and it ends about the road's width at an irregular,
worn edge, out to 0.5 m beyond the width and in to 0.3 m inside it. Beyond
that edge the viewer draws the map's other materials in its place, while the
physics keeps the map as it is.

Where ``marker_spacing`` is given (m), pavement markers are placed along
the road, the first half a spacing along and one every spacing after, of
``marker_color`` (yellow, [0.75, 0.5, 0.04]). With ``marker_shape``
``"block"`` (the default) they are retroreflective markers, each a block
``marker_length`` along the road (0.10 m if not given), ``marker_width``
across it (0.10 m) and ``marker_height`` high (0.018 m), whose faces return
the light of the sun and of the model's lights toward where it came from:
lit by headlamps, they glow for the driver behind them, unless something
between them and the lamp blocks its light (the ray tracer finds all that
blocks it; the other view, only a crest of the terrain). With
``"dome"`` they are non-reflective ceramic domes (Botts' dots, Caltrans
Types A and AY), ``marker_length`` across and ``marker_height`` high, of
height :math:`h = h_0 (1 - s^2)^{3/2}` at the share :math:`s` of the
radius out from the middle. The yellow domes of a centre line in pairs
every 3 ft, as on the streets of a town:

.. code-block:: json

   "marker_spacing": 0.9144, "marker_shape": "dome", "marker_offset": 0.065,
   "marker_length": 0.102, "marker_height": 0.018

With ``marker_offset`` 0 (the default) each marker sits on the middle of the
road. With ``marker_offset`` more than 0 they come in pairs, one on each
side of the double line at that distance from the middle: the right one at
the station and the left one ``marker_stagger`` further along (0 m). With
``recess_depth`` more than 0, each marker sits in a recess ground into the
pavement, so that snowplow blades pass over it, as in Caltrans Standard Plan
A20D (Type 2 recess). The recess is ``recess_width`` wide (0.146 m) and
``recess_length`` long (1.524 m). Its floor lies ``recess_depth`` below the
surface over ``recess_flat`` (0.305 m) about the marker, and from there the
floor rises to the surface at each end; the top of the marker lies
``recess_depth`` − ``marker_height`` below the surface. For the
recessed yellow markers beside a double line of Caltrans Standard Plan
A20A, Detail 22, with the stagger seen on Glendora Mountain Road:

.. code-block:: json

   "marker_spacing": 7.3152, "marker_offset": 0.30, "marker_stagger": 0.55,
   "marker_length": 0.057, "marker_width": 0.119, "marker_height": 0.0103,
   "recess_length": 1.524, "recess_flat": 0.305, "recess_width": 0.146,
   "recess_depth": 0.0127

Unlike the lines, the markers and their recesses are part of the surface:
the terrain adds them where tires and contact points query it, so that a
wheel running over one feels it. The sides of a marker rise over 0.02 m,
the walls of a recess over 0.01 m, and its ends as smooth steps over the
length between its floor and its ends.

Asphalt berms (dikes) can run along the edges, to keep water off the slope
below the road. ``berms`` lists their stretches as triples, side, start and
end: side 1 on the right of the middle and −1 on the left, start and end
the distance along the road from its first point (m). Stretches on the same
side may not overlap. Each berm has the section of a hot mix asphalt dike of
Caltrans Standard Plan A87B, its toe ``berm_offset`` beyond the edge of the
road (0 m). The section rises from the toe to ``berm_height`` (0.1524 m) at
``berm_crest`` (0.508 m), stays level for ``berm_top`` (0 m), and falls
back to the ground at ``berm_base`` (0.6604 m) from the toe. Its corners are
rounded over 0.0254 m either side, about the 1 in. radius of the standard
plan, and its ends rise over 1.5 m. The defaults are those of Type D, the
mountable dike 6 in. high; for Type E, 4 in. high:

.. code-block:: json

   "berms": [1, 120.0, 180.0, -1, 300.0, 342.5],
   "berm_height": 0.1016, "berm_crest": 0.3048, "berm_base": 0.4064

Like the markers, berms are part of the surface that tires and contact
points query. The viewer lays the road's asphalt over them and shades them
with the slopes of their section.

Thin, jagged cracks sealed with tar run
across the asphalt every 8 m or so, some all the way across and some from one
edge part of the way, with branches splitting off at a slant, and a sealed
seam wanders along the middle in places. Each line is filtered over the
pixel's extent across it, so that the lines stay sharp when seen from low
over the road.

The viewer divides the spline into straight pieces within 2 mm of it and
lists those near each square of an 8 m grid. For each point of the ground it
shades, the graphics processor finds the distance from the nearest piece and
paints the lines at their distances from the middle, as wide as they cover of
the pixel. The lines are therefore drawn from the curve itself, sharp at any
distance of the camera, rather than from samples of a map.

.. code-block:: javascript

   "material_map": {"filename": "road_materials.tiff",
                    "x_scale": 0.5, "y_scale": 0.5, "materials": [...],
                    "roads": [{"points": [0.0, 0.0, 20.0, 1.5, 40.0, 6.0],
                               "width": 6.8,
                               "center_color": [0.76, 0.43, 0.024],
                               "edge_color": [0.8, 0.8, 0.76]}]}

.. shift-parameters:: shift/core/terrain/road.cc
   :function: Road::DeclareParameters

Scenery
*******

``scenery``, at the root of the model file, strews objects over a terrain:
trees, bushes, grass, rocks. Each scenery is one kind of object, with one or
more meshes in ``geometry``, each in its own coordinates with z down and the
origin where it meets the ground. The items are tried at random over the
terrain, ``density`` per square meter, and kept where the terrain's material
map has one of ``materials`` (anywhere if none are given), with no other
material within ``margin``, and no other item of the scenery, or of the
sceneries named in ``avoid`` (given before it), nearer than ``spacing``.
Each item is one of the meshes, chosen at random, turned at random about
the vertical and scaled by a random factor in ``scale``; it stands on the
surface with its origin ``depth`` below it, so that it does not stand clear
of a slope, upright (``tilt`` 0, trees) or on the slope (``tilt`` 1, grass
and stones). The same ``seed`` gives the same items every time.

The scenery is drawn and seen by cameras, by the viewer and the ray tracer;
it does not collide. A mesh is loaded once for all its items. The viewer
leaves out the items beyond ``draw_distance`` from the camera, such as grass
that would cover too few pixels to matter, in the rasterized and the ray
traced view alike. Images and videos draw the scenery farther, three times
``draw_distance`` by default (*Settings > Rendering > Export draw distance*,
or ``--draw-distance-scale``), so that items appear where they cover fewer
pixels. Meshes of foliage are cut out by the alpha of their textures
(glTF's ``"alphaMode": "MASK"``).

.. code-block:: javascript

   "scenery": [
     {"name": "trees", "terrain": "forest_stage",
      "materials": ["forest_floor"], "margin": 2.0,
      "density": 0.06, "spacing": 3.5, "scale": [0.75, 1.15], "depth": 0.25,
      "seed": 1, "draw_distance": 250.0,
      "geometry": [
        {"type": "mesh", "filename": ["../scenery/fir_a.glb"]},
        {"type": "mesh", "filename": ["../scenery/pine_a.glb"]}]},
     {"name": "verge_grass", "terrain": "forest_stage",
      "materials": ["verge"], "density": 6.0, "spacing": 0.3,
      "scale": [1.4, 2.4], "tilt": 1.0, "seed": 4, "draw_distance": 45.0,
      "geometry": [
        {"type": "mesh", "filename": ["../scenery/grass_a.glb"]}]}]

.. shift-parameters:: shift/core/environment/scenery.cc
   :function: Scenery::DeclareParameters

The `environments <https://github.com/shift-dynamics/environments>`__
repository holds trees, saplings, shrubs, ferns, grass and rocks to strew
(CC0, from Poly Haven, in ``scenery/``), and a beach and a forest rally stage
built with them, to include in any model. Tests:
:source:`test/test_scenery.cc`.

Environment
-----------

``environment``, at the root of the model file, is what surrounds the model
as the viewer and the cameras see it: the sky, the sun, haze and a body of
water. None of it acts on the dynamics. Without it the viewer draws its own
gradient sky and sun, and the sun gives way to the model's lights; with it,
the sun shines along with them.

.. code-block:: json

   "environment": {
     "sky": {"type": "physical", "turbidity": 2.5},
     "sun": {"azimuth": 125.0, "elevation": 32.0},
     "water": {"height": 0.0, "wave_height": 0.25, "wave_direction": 265.0,
               "wind_speed": 5.0}
   }

The sky is a gradient (``"type": "gradient"``, the default), a clear sky
computed for the sun and the haze (``"physical"``, the model of Preetham,
Shirley and Smits, 1999), or an image of the whole sky (``"hdri"``, an
OpenEXR file in the equirectangular projection; the viewer reads it when
built with OpenEXR). The sky lights the scene too: the viewer and the ray
tracer take their ambient light and reflections from it. Under a physical
sky, sunlight reddens as the sun sets, and distant surfaces fade into the
air: the light from a surface at distance :math:`s` is dimmed, in red,
green and blue, by :math:`e^{-(\beta_R + \beta_A) s}`, with
:math:`\beta_R` the Rayleigh scattering of the air and :math:`\beta_A`
that of the aerosols of the haze, from the same optical depths as the sky
and the sunlight (the turbidity :math:`T` gives Ångström's coefficient
:math:`0.0461 T - 0.0459`, the aerosols' optical depth at 1 µm), the air
thinning with height over 8 km and the aerosols over 1.2 km; and the air
adds the light it scatters toward the camera, that of the sky at the
horizon in the direction of view, which is the light a long level path
through the air scatters (as the aerial perspective of Preetham, Shirley
and Smits). Distant land and sea turn the color of the horizon under them,
bluish away from the sun and brighter toward it: under a sky of turbidity
2.5 a surface 3.6 km away, the horizon of the sea seen from 1 m up, keeps
60 % of its light. Fog adds to the haze of the air.

.. shift-parameters:: shift/core/environment/environment.cc
   :function: Sky::DeclareParameters

.. _environment-white-lux:

``white_lux`` is the illuminance, in lux, that shows a white, matte surface
as white at the viewer's exposure 0: the adaptation of the eyes or of the
camera. The lights given in photometric units (``luminous_intensity`` and
``glow_luminance``, see `Lights`_), the sky and the sun are all shown in its
units. It defaults to a third of the 100,000 lux of a high sun in a clear
sky, about 33,000 lux, since the sun's ``intensity`` defaults to 3 in those
units: a stop lamp of 80 cd lights gravel 2 m behind it with a few lux,
under a thousandth of daylight. A scene at dusk or at night gives the
illuminance of its sky, or a little more: the sky, the sun and the lamps
are then brighter together by the ratio of the default to it, as eyes
adapted to the dark see them. Under a physical sky the light of the sky
falls through the twilight as the sun sets (below 1.15°, where the model
of Preetham, Shirley and Smits holds no longer), as the illuminance
measured on a horizontal surface under a clear sky at Sacramento Peak
(Koomen, Lock, Packer, Scolnik, Tousey and Hulburt, *J. Opt. Soc. Am.*
42:353, 1952, table III):
430 lux at sunset, 43 lux with the sun 3° below the horizon, 1.3 lux at 6°,
0.27 lux at 9°, and on at the same rate to the 0.002 lux of a moonless
night at 18°; the glow about the sun fades into the even light of the
twilight by the time the sun is 6° below the horizon. The two low beams of the example cars (about 28,000 cd below
the cutoff, 0.65 m above the road) light it with about 30 lux 10 m ahead,
5 lux at 20 m and 1.3 lux at 30 m, a few percent of the light at sunset, so
their light shows on the road in the late twilight and at night, as it
does on a real road. For a scene lit by headlamps, ``"white_lux"`` of 5
to 10 shows the road in their light about as eyes adapted to them see it:
the sky of the late twilight (the sun 6° below the horizon) dim, and that of
the night dark. The viewer's ``--exposure`` (in stops)
brightens or darkens the image on top of it. The stars keep their own
brightness (see Stars).

.. shift-parameters:: shift/core/environment/environment.cc
   :function: Environment::DeclareParameters

The sun's ``azimuth`` is measured from +x toward +y, its ``elevation`` above
the horizon (the xy plane, +z down).

.. shift-parameters:: shift/core/environment/environment.cc
   :function: Sun::DeclareParameters

The fog dims surfaces with distance toward its color, and thins with height:
its density is :math:`\sigma(h) = \sigma_0 e^{-a (h - h_0)}` at height
:math:`h` (upward) for ``density`` :math:`\sigma_0`, ``height_falloff``
:math:`a` and ``height`` :math:`h_0`.

.. shift-parameters:: shift/core/environment/environment.cc
   :function: Fog::DeclareParameters

The water is a level surface at ``height`` with waves, everywhere: the
terrain stands out of it where it is higher. Light enters the water through
the waves, by Fresnel's law, and is absorbed along its path below the
surface at the rates of ``extinction``, red the fastest, so shallow water
shows the ground below it, tinted, and deep water is the water's ``color``.
The ray tracer refracts its rays into the water. The waves are a random
sea of the spectrum of a sea grown by the wind (JONSWAP, Hasselmann et al.,
1973) whose peak is at ``wavelength`` and whose significant height (the
mean crest to trough height of the highest third of the waves) is
``wave_height``, the longest close to ``wave_direction`` and the shorter
spread wider about it, each moving at the speed of deep water waves of its
length. A wind of ``wind_speed`` (10 m above the water) blowing toward
``wave_direction`` raises a sea of shorter waves on top of this swell, of
the same spectrum, its height and peak those that the wind grows over a
fetch of 10 km (Hasselmann et al., 1973, as in the *Shore Protection
Manual*, 1984), at most those of a sea fully grown (Pierson and Moskowitz,
1964): 5 m/s raises a chop 0.25 m high of waves 8 m long. The viewer sums them by fast Fourier transforms over three square
tiles of different sizes, from six peak wavelengths down to 1.6 m, which
holds the ripples a few centimeters long whatever the swell (Tessendorf, *Simulating Ocean Water*, 2001), each tile with levels of
detail that hold the mean height and slopes of the waves a pixel covers and
the spread of those slopes. Near the camera the ray tracer finds where its rays meet the waves
themselves, so that crests hide the troughs behind them and stand against
the horizon; the viewer and the ray tracer beyond tilt the level surface by
their slopes. A face of a wave turned away from a low camera is hidden by
the crest in front of it, which is seen in its place. Waves too short for
the pixels average out, and their slopes widen the reflection of the sky and
the sun instead (as in Bruneton, Neyret and Holzschuch, *Real-time Realistic
Ocean Lighting using Seamless Transitions from Geometry to BRDF*, 2010), so
that the distant water blends into the horizon. Where the water is shallow
over the terrain, the waves break, at a depth of their height over 0.78
(McCowan, 1894), so that no wave is higher there than 0.78 of the depth,
into bores of foam that run toward the shore once a wave
period at the speed of shallow water waves, :math:`\sqrt{g d}` at depth
:math:`d`, over the equilibrium profile of a sandy beach (Dean, 1977). The
period is that of deep water waves of ``wavelength``,
:math:`T = \sqrt{2 \pi \lambda / g}`: 2.1 s for waves 7 m long, 6.2 s for a
swell 60 m long. Each bore that reaches the shore runs up the beach and back
as a thrown body rises and falls, with a line of foam at its front, to a
height of :math:`0.06 \sqrt{H \lambda}` (Stockdon et al., 2006) for the wave
height :math:`H`, varying from wave to wave; the water thins out over the
sand at its edge. The water is only seen:
nothing in the dynamics acts on it yet.

.. shift-parameters:: shift/core/environment/environment.cc
   :function: Water::DeclareParameters

Stars
*****

``stars`` draws the stars of a catalog over the sky, as seen from an
observer anywhere in the neighborhood of the Sun at a date. The position of
the observer is given as space mission tools give it (the orbit ephemeris
messages of CCSDS, NASA's SPICE and GMAT): a ``center``, a ``frame`` of the
sky, a ``position`` relative to the center in that frame, with its
``units``, and an ``epoch``.

.. code-block:: json

   "environment": {
     "sky": {"zenith_color": [0, 0, 0], "horizon_color": [0, 0, 0],
             "ground_color": [0, 0, 0]},
     "stars": {"epoch": "2026-12-18",
               "observer": {"center": "Sun", "frame": "ECLIPJ2000",
                            "position": [1.1, 0.0, 0.0], "units": "au"},
               "magnitude_limit": 8.0}
   }

The stars are those of the HYG database v4.0 (about 120 000 stars: the
Hipparcos, Yale Bright Star and Gliese catalogs, by Astronexus, at
https://www.astronexus.com/hyg, under the Creative Commons
Attribution-ShareAlike 4.0 license). The catalog is not part of Shift's
sources: the build downloads it once, at configure time, into
``subprojects/packagecache`` (where the downloads of the subprojects are
kept), checks its SHA-256 hash and unzips it into the build tree; ``meson
install`` installs it in ``share/shift``. The meson option ``stars``
(``auto`` by default) turns the download off (``disabled``) or makes a
failed download an error (``enabled``). ``catalog`` gives a catalog of the
model's own instead, a table of the HYG database or of AT-HYG (2.5 million
stars, adding Tycho-2 and Gaia DR3), unzipped, next to the model or in an
include directory. Without a catalog, the sky is drawn without stars.

Each star is placed at its position in space at J2000, moved along its
velocity through space to the epoch, and seen from the observer: in the
direction from the observer to the star, at the apparent magnitude

.. math::

   m' = m + 5 \log_{10} \frac{d'}{d}

of its magnitude :math:`m` from the Sun at its distance :math:`d'` from the
observer instead of its distance :math:`d` from the Sun. Its color is that
of a black body at the temperature of its color index :math:`B - V`,

.. math::

   T = 4600 \left( \frac{1}{0.92 (B - V) + 1.7} + \frac{1}{0.92 (B - V)
   + 0.62} \right) \mathrm{K}

(Ballesteros, *New insights into black bodies*, 2012), its chromaticity on
the Planckian locus of Kim et al. (2002), in linear sRGB. From the solar
system the sky is the one seen from Earth; 50 parsecs away the nearby stars
have moved among the others, and some bright ones have faded while others
have brightened. The stars whose distances the catalogs do not give are
placed 100 kpc away, so their directions and magnitudes hardly change. The
catalogs list few stars more than a few hundred parsecs away, so the sky of
an observer far from the Sun is sparser than the real one. Stars within
0.01 pc of the observer, such as the Sun seen from the solar system or the
star at the ``center``, are left out: the environment's sun lights the
scene in their place.

``frame`` is the ICRS (the equator and equinox of J2000), ``ECLIPJ2000``
(the ecliptic and equinox of J2000) or ``GALACTIC`` (the galactic frame of
the Hipparcos catalog, x toward the galactic center), the frames of SPICE.
``orientation`` turns the sky relative to the inertial frame of the model:
the quaternion :math:`[x, y, z, w]` of the rotation that takes the
coordinates of a direction in the inertial frame to its coordinates in
``frame``. With the identity, the default, the axes of the inertial frame
are those of ``frame``, so with +z down the north pole of ``frame`` is
straight down.

The viewer draws each star as a small round spot whose light is
:math:`4 \cdot 10^{-0.4 m'}` times ``brightness`` at its center: a star of
magnitude 0 a little brighter than the display's white, one of magnitude
6.5 about a twentieth of it. A star brighter than white spreads into a
larger spot, its total light kept. The stars are added to the sky after the
ray tracer's denoiser, so that they stay sharp and do not flicker, and are
not reflected by the surfaces. Their light is not in proportion to that of
the sunlit scene: a camera exposed for a sunlit surface would not show
them, as in the pictures of spacecraft.

.. shift-parameters:: shift/core/environment/stars.cc
   :function: Stars::DeclareParameters

.. shift-parameters:: shift/core/environment/stars.cc
   :function: Observer::DeclareParameters

Contact of the environment
--------------------------

``contact``, at the root of the model file, is the contact model of the
environment, with the keys of a contact force module (see
:doc:`../force-modules/contact`): the materials of the ground and of the
objects around the model, and their pairs. It acts on its own when no
assembly has a contact force module. A contact force module of an assembly
overrides it: the materials and pairs it gives replace the environment's of
the same names, the environment's others stay in use, and the settings it
does not give (``damping_depth``, the combine rules, ...) are the
environment's. So a model of a robot or a vehicle carries the materials of
its own parts, and the environment those of the ground.

.. code-block:: json

   "contact": {"damping_depth": 1e-4,
               "materials": [{"name": "sand", "youngs_modulus": 5e7,
                              "poisson_ratio": 0.3, "restitution": 0.1,
                              "friction": 0.8}]}

Lights
------

Lights illuminate the 3D view. ``type`` is ``directional``, ``point``,
``spot`` or ``ies`` (a measured luminaire, from an IES file). A light on a
frame of a moving body moves with it.

A light's ``intensity`` can change while the model runs, set by a
controller (see :ref:`map`), to switch a lamp on and off. ``glow`` names
geometries of the light's body that light up with it, as the lens of a lamp:
the viewer adds to their shading their own color times the light's ``Kd``
and intensity, so that a stop lamp's lens turns bright red as the brake is
pressed. A mesh file that several bodies load is drawn once for all of
them, and glows on all of them.

*Photometric units.* A light that gives ``luminous_intensity``, its peak
luminous intensity :math:`I` in candela, is as bright against the sky and
the sun as the real lamp. Its ``intensity`` is then a dimmer from 0 (off) to
1 (full), no longer a brightness: a map from the brake pedal sets it from 0
to 1. The light casts :math:`I \, k \, K_d / E_w` in the viewer's units of
light, :math:`k` the dimmer and :math:`E_w` the environment's ``white_lux``,
the illuminance that shows a white, matte surface as white (see
:ref:`environment-white-lux`); give it ``attenuation`` [0, 0, 1], the
inverse square law, and for an IES light :math:`I` the peak of its file.
``glow_luminance`` sets the glow of its lenses apart from the light it
casts, as the luminance :math:`L` of the lit lens in cd/m²: its geometries
glow with :math:`\pi L k \, K_d / E_w`, the share of the luminance
:math:`E_w / \pi` of a white, matte surface under :math:`E_w`. A lens lit
evenly over its area :math:`A` by a lamp of luminous intensity :math:`I` has
:math:`L = I / A`: a 100 cd signal lamp of 100 cm² shows 10⁴ cd/m² (the
example of a paper on the visibility of stop lamps of IPPT PAN,
https://oldwww.ippt.pan.pl/Repository/o1830.pdf). The example vehicles'
stop lamps, 80 cd over 90 cm² of lens, glow at about 8,900 cd/m² (UN ECE
regulation 7 allows 60 to 185 cd for a stop lamp of one level). Without
``luminous_intensity`` the light's ``intensity`` and ``Kd`` are in the
viewer's units, and without ``glow_luminance`` the lenses glow with ``Kd``
times ``intensity``.

.. code-block:: json

   {"name": "right_brake_lamp", "type": "ies",
    "parent": ["chassis", "right_brake_lamp"],
    "filename": "polo_r_wrc_stop_lamp.ies", "Kd": [1.0, 0.02, 0.01],
    "luminous_intensity": 80.0, "intensity": 0.0,
    "attenuation": [0.0, 0.0, 1.0],
    "glow": ["right_stop_lamp_lens"], "glow_luminance": 8876.4}

The ray traced view finds the shadows of every light with its shadow rays.
The raster view gives shadows to the four point, spot and IES lights that
are brightest at the camera, a lamp switched off taking no place among them:
it draws the depth of what stands around each on the six faces of a cube
(512 by 512 texels a face), out to the distance at which its light has fallen
to 1/300 of that of a light of ``Kd`` 1 at 1 m (at most 40 m, and on each
face by the most the light sends into it), and lights a surface only where nothing nearer stands
between. The bodies cast the shadows; the scenery within 15 m of the lamp
casts them too, at its coarsest level of detail; cut-out meshes such as
foliage, terrains, particles, CAD geometry and what lets light through cast
none. Directional lights and the flames' light have no shadows in the raster
view.

.. shift-parameters:: shift/core/light/base.cc shift/core/light/spot.cc shift/core/light/ies.cc

.. _overlay:

Overlay
-------

The overlay lists quantities of the model that the viewer draws over the 3D
view and over the images and video it exports, as the speed of a vehicle and
the gear it is in. Each element of ``overlay`` is created from its ``type``;
``readout``, the default and the one type at present, writes a number with a
label before it and units after it:

.. code:: javascript

   "overlay": [
     {"type": "readout", "name": "speed",
      "source": ["sensors", "polo__ground_speed", "value"],
      "scale": 2.2369363, "format": "%.0f", "units": " mph",
      "position": [0.96, 0.92], "anchor": "bottom_right", "size": 0.06},
     {"type": "readout", "name": "gear",
      "source": ["force_modules", "polo__powertrain", "gear"],
      "format": "%d", "label": "GEAR ",
      "labels": [{"value": 0, "text": "N"}, {"value": -1, "text": "R"}],
      "position": [0.96, 0.80], "anchor": "bottom_right", "size": 0.04,
      "interpolation": "hold"}
   ]

``source`` names the value shown as a logger names the outputs it records
(see :ref:`loggers`): the kind of the component (``force_modules``,
``sensors`` or ``controllers``), its name, or its fully qualified name where
the name is not unique, and the key of the output; or ``["time"]``, the
simulated time. A component's description lists its outputs. A model with a
source that does not exist is not loaded.

Shift computes in SI units and has no unit system for display. The value
:math:`v` of the source is shown as

.. math::

   w = s \, v + o

with the ``scale`` :math:`s` and ``offset`` :math:`o`, the magnitude
:math:`|v|` in place of :math:`v` where ``absolute`` is true. ``units`` is
text written after the number, exactly as given, and ``label`` text written
before it:

========================== ================ ================
Conversion                 ``scale``        ``offset``
========================== ================ ================
m/s to mph                 2.2369363        0
m/s to km/h                3.6              0
rad/s to rpm               9.5492966        0
rad to degrees             57.295780        0
K to degrees Celsius       1                -273.15
K to degrees Fahrenheit    1.8              -459.67
Pa to bar                  1e-5             0
N m to lb ft               0.73756215       0
========================== ================ ================

``format`` is a printf conversion of :math:`w`: one of ``%f``, ``%e``,
``%g`` or ``%d``, with flags, width and precision (``%.0f``, ``%+5.1f``),
and ``%%`` for a percent sign. Where :math:`w`, rounded, equals the
``value`` of one of ``labels``, its ``text`` is written in place of the
number. A value that is not finite is written as an em dash.

The viewer records the sources at every output time of a run (see
``time_step`` of the integrator) and shows them at the time shown:
interpolated linearly between output times, or, with ``interpolation``
``hold``, as they were at the last output time before it, for a value that
steps, as a gear. With ``update_rate``, the number shown changes at most
that often, as on a real display: it is the value at the last multiple of
:math:`1 / \mathrm{update\_rate}` before the time shown, so that playback
and the video show the same. An HDF5 log gives the outputs it recorded; a
readout of an output that the log does not hold shows an em dash.

A readout is placed at ``position``, fractions of the width and height of
the frame from its top left, by its ``anchor``, the point of the readout at
that position (``top_left``, ``top``, ``top_right``, ``left``, ``center``,
``right``, ``bottom_left``, ``bottom`` or ``bottom_right``). ``size`` is the
height of the number as a fraction of the height of the frame, so that a
readout looks the same in the window and in a video of any size; the label
and the units are ``label_size`` and ``units_size`` of it. The text is set
in Inter (SIL Open Font License 1.1), which the viewer holds, unless
``font`` names another family, with tabular figures, so that a number keeps
its width as its digits change; the number in ``weight``, the label in
capitals. A readout stands on a rounded panel of color ``background``, or,
where the background is transparent, over a shadow of the text, of color
``shadow``.

The viewer draws the overlay after tone mapping, so its colors are those
given, unaffected by exposure, and its edges are sharp in both render
modes. View > Overlay hides it, and the command-line option
``--no-overlay`` renders images and video without it.

.. shift-parameters:: shift/core/overlay/base.cc shift/core/overlay/readout.cc
