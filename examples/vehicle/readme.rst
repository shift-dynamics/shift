Vehicle Chassis
===============

This directory contains model files for a generic passenger vehicle chassis with McPherson front suspension and semi-trailing link rear suspension.

.. image:: vehicle_chassis.png

The vehicle chassis contains six independent kinematic chord loops and three *kinematic substructures* that are identified automatically by the *Shift* software.

.. image:: vehicle_graph.png

Models
------

* ``vehicle.json``: the chassis with its suspension, on its own: it hangs
  from the frame ``vehicle`` at the origin and gives no lights or ground, so
  that a model can include it (see *Including other files* in the model file
  documentation).
* ``vehicle_control.json``, ``vehicle_control_magic.json``,
  ``vehicle_control_iowa.json``: the car driven by sensors and PID controllers
  on Fiala, PAC2002 and Iowa tires; ``vehicle_control_5mps.json`` and
  ``vehicle_control_15mps.json`` hold other speeds.
* ``vehicle_terrain.json``, ``vehicle_terrain_iowa.json``: the car on the
  rally stage of ``../environments/rally_stage``, on Fiala and Iowa tires.
* ``vehicle_no_front_steering.json``, ``vehicle_no_write.json``: the car
  without its steering linkage, and without a logger.
* ``two_vehicles.json``: two of the car, side by side, each in an assembly of
  its own; the second names its frame apart and drives slower.
* ``tire_fiala.json``, ``tire_pac2002.json``, ``tire_iowa.json``: single
  tires.

Each model but ``vehicle.json`` and the single tires includes the car and an
environment (``../environments/studio``, lights only, or
``../environments/rally_stage``), and gives what it changes as an override
of the car: its controllers and sensors, its tires, its speed.

For further information, refer to `<https://search.proquest.com/openview/2b96ee91ebc96f840bdada69a21b7cbe>`_
