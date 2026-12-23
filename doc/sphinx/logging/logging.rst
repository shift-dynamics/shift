.. _logging:
.. title:: Logging

Logging
=======

Loggers write the results of a simulation to files, one row every
``time_step`` of the integrator. They are listed in ``loggers`` in
``model_parameters``; a model may have several, for example a CSV file to
look at and an HDF5 file to analyze.

.. code:: javascript

   "loggers": [
     {"type": "csv", "csv_logfile": "excavator.csv",
      "timestamp_logfile": false},
     {"type": "hdf5", "logfile": "excavator.h5", "timestamp_logfile": true}
   ]

With ``timestamp_logfile`` the date and time are added to the file name
(``excavator-2026-11-03_20-40-24.h5``), so that runs do not overwrite each
other.

Keys of every logger:

.. shift-parameters:: shift/core/logger/base.cc

Choosing the outputs
--------------------

Besides the states, which every logger records, the force modules, sensors
and controllers publish *outputs*: the pressures of a hydraulic cylinder,
the torque of an electric motor, the signal of a sensor, the error of a PID
controller (each component's page lists its outputs). Without
``force_modules``, ``sensors`` or ``controllers``, a logger records all of
them. With any of the three, it records only the outputs of the components
it names, in their order, force modules first:

.. code:: javascript

   "loggers": [
     {"type": "csv", "csv_logfile": "spindle.csv",
      "force_modules": [{"name": "motor", "outputs": ["torque", "speed"]},
                        {"name": "left_drive__motor"}],
      "sensors": [{"name": "spindle_speed"}],
      "controllers": [{"name": "speed_control", "outputs": ["effort"]}]}
   ]

An entry without ``outputs`` records all of the component's outputs. A
component is named as a joint names a body: by its name, or, where the name
alone is not unique (the same name in two assemblies), by its fully
qualified name, ``<assembly>__<name>``. A model whose logger names a
component that does not exist, a name that is not unique, or an output the
component does not have, does not load, and the message says why.
``"force_modules": []`` records no outputs.

CSV
---

``"type": "csv"`` writes a text table with a header row. A joint or force
module is named by its fully qualified name, the names of the assemblies around
it and its own, separated by double underscores:
``<assembly>__<subassembly>__<name>``. A name
may be used only once at one level of the model, and a model that repeats one
does not load (see :ref:`model-file`), so two hydraulic cylinders of the same name in different assemblies have different
columns. Its columns are:

* ``time``;
* the generalized coordinates, velocities and accelerations, in the order
  of the state, each named by the joint or flexible body it belongs to and
  its index there: ``<assembly>__<joint>__q_<i>``,
  ``<assembly>__<joint>__dq_<i>`` and ``<assembly>__<joint>__ddq_<i>``, and
  for the elastic coordinates of a flexible body
  ``<assembly>__<body>__q_<i>`` and so on;
* ``rms_constraint_error``, the root mean square error of the loop closure
  equations, and ``gravitational_potential_energy``, ``kinetic_energy`` and
  ``total_energy``;
* the outputs it records (see `Choosing the outputs`_), each as
  ``<assembly>__<component>__<output>``, such as
  ``excavator__boom_cylinder_1__head_pressure`` or
  ``accessory_drive__belt__span_0_tension``: by default those of the force
  modules, then of the sensors, then of the controllers.

.. shift-parameters:: shift/core/logger/csv.cc

HDF5
----

``"type": "hdf5"`` writes an HDF5 file with the datasets

.. list-table::
   :header-rows: 1

   * - dataset
     - contents
   * - ``/time``
     - the time, one value per row
   * - ``/states/q``, ``/states/dq``
     - the coordinates and velocities, one row per output step
   * - ``/state_meta_data/generalized_variables``
     - each joint's offsets into them
   * - ``/force_modules/<assembly>__<module>/<output>``
     - each output of a force module that the logger records (see
       `Choosing the outputs`_), one value per row
   * - ``/sensors/<assembly>__<sensor>/<output>``,
       ``/controllers/<assembly>__<controller>/<output>``
     - the same, of the sensors and controllers
   * - ``/terrain/<name>``
     - for each deformable terrain (``"type": "scm"``), the nodes whose level
       changed at each output step (see below)
   * - ``/dem/<assembly>__<module>``
     - for each ``dem`` force module, its particles at each output step (see
       below)
   * - ``/wetness/<assembly>__<sensor>``
     - for each ``wetness`` sensor, the surface cells whose state changed at
       each output step, as ``/terrain/<name>`` holds its nodes: ``index``,
       ``soak`` and ``wet_time`` (the drying time at which the cell was
       last wet, 1e30 while it is) list the changes, ``row_start`` the
       first of each row, and ``clock`` (rows x bodies) the drying clock of
       each body (see :ref:`sensors`)

The datasets grow as the simulation runs, and the file is flushed after
every row, so it can be read while the simulation is still running.

A deformable terrain's grid can have millions of nodes, but only the few
under the bodies change at each step. So ``/terrain/<name>`` stores only the
nodes that changed, not the whole grid at every row:

.. list-table::
   :header-rows: 1

   * - entry
     - contents
   * - attributes ``node_count``, ``x0``, ``y0``, ``spacing``
     - ``[nx, ny]``. Node ``(i, j)`` is at ``x0 + i spacing``,
       ``y0 + j spacing`` in the terrain frame.
   * - attribute ``pose``
     - the terrain frame in the inertial frame, a 4 x 4 matrix
   * - ``undisturbed_z``
     - ``ny`` x ``nx``: z (down) of the undisturbed surface at each node,
       written once
   * - ``index``, ``level``
     - the changes of every row, one after another: the node ``j nx + i``
       (int32) and its new level (float32), the depth of the surface below
       the undisturbed one (negative where soil is piled)
   * - ``row_start``
     - one per row of ``/time``: the first change of that row. The changes
       of row ``r`` run from ``row_start[r]`` up to ``row_start[r + 1]``, or
       to the end for the last row.

The first row lists every node whose level is not 0. To get the surface at
row ``r``, start from a grid of zeros and apply the changes of rows 0 to
``r`` in order:

.. code:: python

   import h5py, numpy as np

   with h5py.File("track.h5") as f:
       g = f["/terrain/sand"]
       nx, ny = g.attrs["node_count"]
       start, index, level = g["row_start"][:], g["index"][:], g["level"][:]
       r = len(start) - 1  # the last row
       levels = np.zeros(nx * ny, np.float32)
       end = start[r + 1] if r + 1 < len(start) else len(index)
       # the last change of each node up to row r
       nodes, last = np.unique(index[:end][::-1], return_index=True)
       levels[nodes] = level[:end][::-1][last]
       z = g["undisturbed_z"][:] + levels.reshape(ny, nx)

The particles of a ``dem`` force module are logged whole at every row, in the
order of the module's particles, so that the viewer plays them back from the log
without simulating them again. Each particle takes 64 bytes a row, so 100,000
particles logged every 0.01 s for 2 s take some 1.3 GB.

.. list-table::
   :header-rows: 1

   * - entry
     - contents
   * - attribute ``particle_count``
     - the number of particles ``n``
   * - ``template_index``
     - ``n`` (uint32): the shape of each particle, its index among the module's
       ``particles``, written once
   * - ``position``
     - rows x ``n`` x 3 (float64): the center of mass (m)
   * - ``orientation``
     - rows x ``n`` x 4 (float32): a unit quaternion, scalar last
   * - ``velocity``
     - rows x ``n`` x 3 (float32): the velocity of the center of mass (m/s)
   * - ``angular_velocity``
     - rows x ``n`` x 3 (float32): the angular velocity in the particle's
       principal axes (rad/s)

These are the columns of a file the module's ``save`` writes, so the particles
of any row can be written as one to start another model from:

.. code:: python

   import h5py

   with h5py.File("impact.h5") as f:
       g = f["/dem/impact__regolith"]
       r = -1  # the last row
       position, orientation = g["position"][r], g["orientation"][r]

The particles of an ``sph_fluid`` force module are logged whole at every row
in ``/sph_fluid/<assembly>__<name>``, in the order of their ids, so that the
``k``-th of a row is the same particle in every row; the fixed markers under
its terrains, which move where a body deforms an SCM terrain, are logged as
their changes, as the terrain's nodes are.

.. list-table::
   :header-rows: 1

   * - entry
     - contents
   * - attribute ``particle_count``
     - the number of particles ``n``
   * - ``position``
     - rows x ``n`` x 3 (float32): the centre of each particle (m)
   * - attribute ``body_marker_count``, ``body_marker_position``
     - rows x the markers on the bodies x 3 (float32), from the first row
       that has them
   * - ``marker_xy``
     - the fixed markers ``m`` x 2 (float32): their x and y (m), which do not
       change, written on the first row the liquid has them
   * - ``marker_index``, ``marker_z``
     - (int32, float32) the index of each fixed marker that moved since the
       last row and its z (m); all of them on the first row that has them
   * - ``marker_row_start``
     - one per row (int64): the first change of the row in ``marker_index``
   * - attributes ``wave_dims``, ``wave_origin``, ``wave_spacing``,
       ``wave_level``
     - with waves on its ``still_water``: the cells of their grid
       ``nx``, ``ny`` (int64), the corner of the grid of least x and y (m),
       the side of a cell (m) and the still water's level (z, m)
   * - ``wave_elevation``
     - rows x ``nx`` ``ny`` x 1 (float32): the elevation of the still
       water's surface above its level (m, up, against z) at the centre of
       each cell, x fastest

.. shift-parameters:: shift/core/logger/hdf5.cc

Reading the results
-------------------

The CSV file opens in any spreadsheet or plotting program. In Python, for
example:

.. code:: python

   import csv, h5py

   with open("excavator.csv") as f:
       rows = list(csv.DictReader(f, skipinitialspace=True))
   pressure = [float(r["excavator__boom_cylinder_1__head_pressure"]) for r in rows]

   with h5py.File("excavator.h5") as f:
       t = f["/time"][:]
       force = f["/force_modules/excavator__boom_cylinder_1/force"][:]

Outputs
-------

Some of the outputs; each component's page lists its own.

.. list-table::
   :header-rows: 1

   * - module
     - outputs
   * - :doc:`../force-modules/bushing`, :doc:`../force-modules/rubber-mount`,
       :doc:`../force-modules/beam`
     - ``pair_<k>_fx``, ``_fy``, ``_fz``, ``_mx``, ``_my``, ``_mz``
   * - :doc:`../force-modules/belt`
     - ``span_<k>_tension``; with friction, ``pulley_<k>_slip``
   * - :doc:`../force-modules/hydraulic-cylinder`
     - ``head_pressure``, ``rod_pressure``, ``force``, ``extension``,
       ``opening``, ``head_flow``, ``rod_flow``
   * - :doc:`../force-modules/electric-motor`
     - ``winding_current``, ``terminal_voltage``, ``back_voltage``,
       ``torque``, ``speed``, ``electrical_power``, ``mechanical_power``
   * - :doc:`joint and frame sensors <../sensors/sensors>`
     - ``value``; of a position, ``rate``
   * - :doc:`PID controller <../controllers/controllers>`
     - ``error``, ``effort``
   * - :ref:`schedule <schedule>`
     - ``value``
