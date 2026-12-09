.. _sensors:
.. title:: Sensors

Sensors
=======

A sensor reports information about the model as it runs; unlike a force
module it puts nothing back into the model. Sensors are listed in the
``sensors`` array of an assembly and come in two kinds:

* Signal sensors (``joint``, ``frame``) measure one scalar, such as a
  joint's angle or the speed of a frame, for controllers to read by name.
  They are updated each time the equations of motion are set up, after the
  kinematics and before the controllers and force modules. A signal sensor
  may also provide the time derivative of its signal, which the derivative
  term of a PID controller uses. Its outputs are the signal, ``value``, and
  the derivative, ``rate``, if it has one.
* Logging sensors (``body_load``, ``marker``) report several values at each
  output time, as their outputs. Their bodies are found by name anywhere in
  the model, so they can sit in an assembly of their own: a body of the
  sensor's own assembly first, then the body of that fully qualified name,
  then the one body of that name.

The loggers record the sensors' outputs (every one, or those of the sensors
a logger names; see :ref:`logging`): the CSV logger as columns named
``<sensor>__<output>`` and the HDF5 logger as datasets
``/sensors/<sensor>/<output>``, where ``<sensor>`` is the sensor's fully
qualified name (``<assembly>__<name>``).

Keys of every sensor:

.. shift-parameters:: shift/core/sensor/base.cc

Joint
-----

``"type": "joint"`` measures a generalized coordinate (``"quantity":
"position"``, with its velocity as the rate) or a generalized velocity
(``"velocity"``) of a joint. ``index`` selects the degree of freedom of a
joint with several. Positions are available for joints whose coordinates
are not quaternions (not for the rotations of spherical and float joints).

.. code:: javascript

   {"type": "joint", "name": "crank_speed", "joint": "crank_bearing",
    "quantity": "velocity"}

.. shift-parameters:: shift/core/sensor/joint.cc

Frame
-----

``"type": "frame"`` measures one component of the position or the velocity
of a frame on a body. ``dof`` is ``Tx``, ``Ty`` or ``Tz`` (the linear
velocity, or the position, of the frame's origin) or ``Rx``, ``Ry`` or
``Rz`` (the angular velocity). ``coordinate_system`` gives the components in
the fixed axes (``global``) or in the axes of the measured frame
(``local``); positions are in the fixed axes only, with the linear velocity
as their rate.

.. code:: javascript

   {"type": "frame", "name": "chassis_speed",
    "body_frame_pair": ["chassis", "origin"], "quantity": "velocity",
    "coordinate_system": "local", "dof": "Tx"}

``"quantity": "speed"`` measures the magnitude :math:`|\underline{v}|` of
the linear velocity of the frame's origin, the same in either coordinate
system, and takes no ``dof``. On a vehicle it is the speed over the ground,
which the velocity along the vehicle's own axis understates by the factor
:math:`\cos\beta` of its slip angle :math:`\beta` while it slides:

.. code:: javascript

   {"type": "frame", "name": "ground_speed",
    "body_frame_pair": ["chassis", "origin"], "quantity": "speed"}

.. shift-parameters:: shift/core/sensor/frame.cc

Body load
---------

``"type": "body_load"`` reports the load that the force modules put on each
body in ``bodies``: contact, soil, springs and the rest, but not gravity or
the joints' forces. For a track it gives the load the links put on each
roller, idler and sprocket.

At each output time it reports ``<body>_fx``, ``_fy`` and ``_fz`` in N and
``<body>_mx``, ``_my`` and ``_mz`` in N m, the moment about the body's
origin, all in the fixed axes. The load is the one summed in the last
evaluation of the forces, which belongs to the integrator's last step and may
be a little past the output time. Bodies joined rigidly move as one group,
and the load is that of the whole group.

.. code:: javascript

   {"type": "body_load", "name": "roller_loads",
    "bodies": ["roller1", "roller2", "roller3", "roller4", "roller5"]}

.. shift-parameters:: shift/core/sensor/body_load.cc

Marker
------

``"type": "marker"`` reports the pose and velocity of frames on bodies, as
the markers of a motion-capture system would. ``frames`` lists ``[body,
frame]`` pairs. For each frame it reports, with ``<body>_<frame>`` as the
prefix:

* ``_x``, ``_y``, ``_z``: the position of the frame's origin (m), in the
  fixed axes;
* ``_qw``, ``_qx``, ``_qy``, ``_qz``: the frame's orientation as a unit
  quaternion, with ``qw`` kept positive;
* ``_roll``, ``_pitch``, ``_yaw``: the same orientation as angles (rad):
  turn the fixed axes about z by the yaw, then about the new y by the pitch,
  then about the newest x by the roll, :math:`R = R_z(\psi)\, R_y(\theta)\,
  R_x(\phi)`. With x forward and z down this is the usual vehicle
  convention: pitch is nose up;
* ``_vx``, ``_vy``, ``_vz``: the velocity of the frame's origin (m/s);
* ``_wx``, ``_wy``, ``_wz``: the angular velocity of the frame (rad/s).

``coordinate_system`` gives the velocities in the fixed axes (``global``,
the default) or in the axes of each frame (``local``).

.. code:: javascript

   {"type": "marker", "name": "shoes",
    "frames": [["link10", "origin"], ["link11", "origin"]],
    "coordinate_system": "local"}

.. shift-parameters:: shift/core/sensor/marker.cc

Sound
-----

A sound sensor gives the sound a part of the model makes, as the sound
pressure it would have 1 m from its source, together with where the source
is. At each output time it computes the samples since the last output,
``sample_rate`` of them a second, from the model's state at both output
times. The samples are written to a WAV file (``file``, 32-bit floats in
Pa) and, in the viewer, played as heard from the camera (View > Sound). The
viewer hears each source at the time its sound left it, the distance
:math:`r` before at the speed of sound :math:`c = 343` m/s, so a passing car
drops in pitch, and with the pressure

.. math::

   p_{\mathrm{heard}}(t) = \frac{p_{1\,\mathrm{m}}(t - r/c)}{\max(r, 1\ \mathrm{m})}

low-pass filtered as the air absorbs the high frequencies over the distance,
and panned between the left and right by the side of the camera the source
is on. The viewer plays the sound while the playback runs at real time
(1×).

Its outputs are the source's position, ``x``, ``y`` and ``z`` (m, fixed
axes), and the rms pressure at 1 m over the last output interval, ``rms``
(Pa). Keys of every sound sensor:

.. shift-parameters:: shift/core/sensor/sound.cc
   :function: Sound::DeclareParameters

Engine sound
^^^^^^^^^^^^

``"type": "engine_sound"`` synthesizes the exhaust of a piston engine at
the frame ``frame`` (the tailpipe). It reads the engine's speed (rad/s)
from the output that ``speed`` names, as ``[component, output]``, and its
load (0 to 1) from the one ``load`` names, if any: for the vehicle
powertrain, ``["drive", "engine_speed"]`` and ``["drive", "fuel"]``. The
sound is the train of exhaust pulses at the firing frequency

.. math::

   f = \frac{\omega}{2 \pi} \, \frac{2 n_{\mathrm{cylinders}}}{n_{\mathrm{strokes}}}

each pulse's strength rising with the load, through the resonance of the
exhaust pipe (a delay line of the pipe's length and reflection) and a
muffler (a low pass), with intake and valve noise, the whine of a turbo
and the hiss of its blow-off valve, and, with ``anti_lag``, the pops of the
fuel that burns in the exhaust as the throttle closes. With an ignition cut,
the share of the cylinders that fire is ``ignition`` (an output from 0 to 1)
or, for cuts shorter than the interval between outputs, a cut as long as the
rise of ``ignition_cut_time`` (the time cut since the start) over the
interval, in its middle: the powertrain's outputs of a dog box. A cylinder
whose ignition is cut does not fire, and its fuel may burn in the exhaust as
a bang (``misfire_pop``), the crackle of a rally car's flat shift.

.. code:: javascript

   {"type": "engine_sound", "name": "engine_sound",
    "frame": ["chassis", "tailpipe"],
    "speed": ["drive", "engine_speed"], "load": ["drive", "fuel"],
    "ignition_cut_time": ["drive", "ignition_cut_time"],
    "turbo_frequency": 6500, "anti_lag": true}

.. shift-parameters:: shift/core/sensor/sound.cc
   :function: EngineSound::DeclareParameters

Tire sound
^^^^^^^^^^

``"type": "tire_sound"`` gives the sound of a tire, the force module that
``tire`` names (any ``tire_type``), at its contact patch: rolling noise,
which rises with the speed of the contact and its load (scaled by
``reference_load``); squeal, as the tread slides (the slip velocity of the
contact past ``squeal_slip``); and impacts. For the impacts the sensor
follows the contact's path between two output times and asks the terrain
for the height of its surface every ``profile_spacing`` along it, as the
tire meets it, pavement markers, their recesses and the joints of the
elevation map included. The tread follows that profile averaged over the
patch's length, ``patch_length``, and its vertical acceleration,

.. math::

   a = v^2 \, \frac{h(s) - 2 h(s - \Delta) + h(s - 2 \Delta)}{\Delta^2},
   \qquad \Delta = \tfrac{1}{4} \, l_{\mathrm{patch}}

drives a click and the ring of the tire's air cavity. The sensor needs
nothing of what is on the surface: the tick of a tire crossing the
reflectors of a center line comes from the profile alone.

.. code:: javascript

   {"type": "tire_sound", "name": "right_front_tire_sound",
    "tire": "right_front_tire", "reference_load": 3600}

.. shift-parameters:: shift/core/sensor/tire_sound.cc

Examples
--------

* :source:`examples/force_modules/belt.json`: a joint sensor measures the
  crankshaft's speed for its speed controller.
* :source:`examples/vehicle/vehicle_control_5mps.json`: a frame sensor
  measures the car's forward speed in its own axes, and a joint sensor the
  position of the steering rack.
