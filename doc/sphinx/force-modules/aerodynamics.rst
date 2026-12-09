.. title:: Aerodynamic drag and downforce

Aerodynamic drag and downforce
==============================

Two force modules give the loads of the air on a vehicle: its drag, and the
downforce of its wings and body. Each acts at the origin of ``frame`` on
``body``. The velocity :math:`\underline{v}` of that point is taken relative
to the air, :math:`\underline{u} = \underline{v} - \underline{w}`, of the
velocity of the wind :math:`\underline{w}` (``wind``, in the fixed frame,
still air by default). Each force is multiplied by ``scale``, which a
:doc:`schedule </controllers/controllers>` can change as the model runs.

Drag
----

``"type": "aerodynamic_drag"`` acts against the velocity through the air:

.. math::

   \underline{f} = -\tfrac{1}{2} \rho \, c_d a \, |\underline{u}| \, \underline{u}

of the density of the air :math:`\rho` (``air_density``, 1.225 kg/m³ by
default, at sea level and 15 °C) and the drag area :math:`c_d a`
(``drag_area``: the drag coefficient times the frontal area). The drag area
is the same in every direction, that of the frontal area of a vehicle moving
mostly forward. A frame at the center of pressure, above the ground, pitches
the vehicle forward under drag, as the real drag does.

Downforce
---------

``"type": "aerodynamic_downforce"`` acts along the z axis of ``frame`` (down,
for a frame with x forward and z down), turning with the body as it pitches
and rolls. It is a function of the forward airspeed
:math:`u_x = \underline{x} \cdot \underline{u}` along the frame's x axis
:math:`\underline{x}`:

.. math::

   f = \tfrac{1}{2} \rho \, c_l a \, u_x^2

of the downforce area :math:`c_l a` (``lift_area``: the downforce
coefficient times the reference area), or :math:`f = f(u_x)` of
``force_curve``, pairs ``[u0, f0, u1, f1, ...]`` of forward airspeed and
downforce from a wind tunnel or a track test, linear between its points and
held past its ends. Give one of the two. There is no downforce going
backward, :math:`u_x \le 0`. Two modules, at the front and at the rear, set
the balance between the axles: a wing behind the rear axle loads the rear
wheels by more than its own downforce and lifts the front.

More downforce raises the grip of the tires in fast bends. The
:doc:`driver </controllers/controllers>` takes it into its speed profile
with ``lateral_acceleration_aero``, about the tires' friction coefficient
times the downforce per (m/s)² over the vehicle's mass.

.. code:: javascript

   {"type": "aerodynamic_drag", "name": "drag", "body": "chassis",
    "frame": "center_of_pressure", "drag_area": 0.9},
   {"type": "aerodynamic_downforce", "name": "splitter", "body": "chassis",
    "frame": "splitter", "lift_area": 0.25},
   {"type": "aerodynamic_downforce", "name": "rear_wing", "body": "chassis",
    "frame": "rear_wing", "force_curve": [0, 0, 20, 110, 40, 440, 60, 990]}

Keys of ``aerodynamic_drag``:

.. shift-parameters:: shift/core/force_module/aerodynamic_drag.cc
   :function: force_module::AerodynamicDrag::DeclareParameters

Outputs: ``airspeed``, :math:`|\underline{u}|` (m/s), and ``drag``, the
magnitude of the force (N).

Keys of ``aerodynamic_downforce``:

.. shift-parameters:: shift/core/force_module/aerodynamic_downforce.cc
   :function: force_module::AerodynamicDownforce::DeclareParameters

Outputs: ``airspeed``, :math:`u_x` (m/s), and ``downforce``, :math:`f` (N).
