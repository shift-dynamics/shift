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
   * - ``/vegetation/<assembly>__<module>``
     - for each ``vegetation`` module, the bends of its members: ``members``
       (members x 3: scenery, item and index among the members of its
       mesh), and, as ``/wetness`` lists its cells, ``index``, ``bend_side``
       and ``bend_other`` (rad) of the members bent at each output step and
       of those that came to rest since the step before (with bend 0), and
       ``row_start`` the first of each row (see :doc:`../force-modules/vegetation`)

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

Checkpoints and restarts
------------------------

A long simulation that stops midway, for example when the computer is
switched off, can be continued from where it stopped, with no loss of
information, if its HDF5 logger saves *checkpoints*. A checkpoint is the
whole state of the simulation at one instant: the coordinates, velocities
and internal states, the history the integrator keeps of its last steps
(for ``ode113``, the differences of the past derivatives, the step size and
the order), the partition of the coordinates chosen by the solver, and
every quantity a force module, controller, sensor or terrain carries from
one step to the next, such as the tangential displacements of contacts, the
relaxation states of tires, the sinkage of a deformable terrain, the
particles of a DEM and the integrators of controllers. A simulation
restarted from a checkpoint continues exactly as it would have without the
interruption: its results agree with those of the uninterrupted run to the
last digit.

An ``sph_fluid`` liquid saves its particles and markers in the solver's
order, the markers of its bodies in the bodies, the paths of the bodies over
the step, the loads and impulses on them, and what follows an SCM terrain
under it: the surface each column of markers lies under, the columns a body
presses, the columns and the nodes of the height grids whose moves are still
pending (with a ``soil_tracking_time``, those short of the surface), the
levels of the height grids at both ends of the step, and the fixed markers
still on their way to their places (``marker_ways``: the id, the start, the
target, the time the way began and its duration). On the GPU, the ways are
read from the table on the device and written back to it. When it loads, the
liquid is bounded by its terrains again, as at the start of the run, which
leaves out the same particles of the fill and lays the same columns of
markers; a checkpoint whose columns have other numbers of markers than the
model lays is refused. A ``wetness`` sensor saves the soak and drying time
of each cell, the drying clock of each grid and the poses of the bodies at
the last output time. The logs of both, ``/sph_fluid`` and ``/wetness``, are
continued like those of the terrains: the rows and changes after the
checkpoint are removed.

Checkpoints are off by default and exist only in HDF5 logs. Two keys of the
``hdf5`` logger control them:

.. list-table::
   :header-rows: 1

   * - key
     - meaning
   * - ``checkpoint``
     - ``true`` to save checkpoints; ``false`` by default
   * - ``checkpoint_rate``
     - checkpoints per second of simulated time; 1 by default

.. code:: javascript

   "loggers": [
     {"type": "hdf5", "logfile": "excavator.h5",
      "checkpoint": true, "checkpoint_rate": 0.5}
   ]

A checkpoint is taken at the first step the integrator accepts at or after
each multiple of ``1 / checkpoint_rate``, and records the time of that step
exactly. It is not taken at the multiple itself: landing a step there would
change the steps the integrator chooses, and so the results. Each checkpoint
is a group ``/checkpoints/<k>``, k = 0, 1, ..., with the attributes ``time``,
``row`` (the number of rows of the log up to and including that time) and
``complete``, which is written last, so that a checkpoint interrupted while
it was written is never used. Programs that read the other datasets of the
log, such as the viewer, ignore the group.

To restart, give ``shift-cli`` the same model file and the log:

.. code:: bash

   build/shift/main/shift-cli --restart excavator.h5 examples/excavator/excavator.json

``--restart`` continues from the last complete checkpoint of the log;
``--restart-time <t>`` chooses the latest one at or before time ``t``. The
model is loaded as usual, its state is then set from the checkpoint, and the
simulation runs to the end of its ``time_span``. The log is continued: its
rows and checkpoints after the time of the checkpoint are removed, and the
continued run appends to it, so that the restarted log holds the same rows as
that of a run never interrupted, and plays back without a seam. When the
logger's ``logfile`` is the log restarted from, it is continued in place;
otherwise (another name, or ``timestamp_logfile``) the log restarted from is
copied to the logger's file, and the copy is continued, leaving the original
as it was. The model must be the one the checkpoint was taken of: a
checkpoint of another model, or one whose values do not match the model, is
refused with a message. A CSV logger starts a new file at the time of the
checkpoint.

Resuming an interrupted run
~~~~~~~~~~~~~~~~~~~~~~~~~~~

An interrupted run is resumed in the same way from the command line and in
the viewer; both use the same restart of the simulation core, and both
continue the log in place.

From the command line, ``shift-cli --restart <log.h5>`` with the model file
continues the run from the last complete checkpoint of the log, as described
above.

In the viewer, the log is opened like any other (``build/shift/main/shift
log.h5``, or File > Open). The viewer builds the model from the copy of the
model and of its files that the log holds, so the model file need not be at
hand. The rows of the log play back as usual: they can be scrubbed, reviewed
and plotted. When the log holds a complete checkpoint and its last row is
before the end of the time span, the status bar notes that the run is
unfinished, and a tick on the time slider marks the checkpoint it continues
from. Playing up to the last row, or pressing Play there, continues the run:
the rows and checkpoints of the log after the checkpoint are removed at that
moment, never when the log is merely opened, the simulation is restored
from the checkpoint and computes on, and its rows are appended to the log.
The rows removed are computed again, identically, so that the drawn motion
continues without a jump at the hand-over; until the run passes the last row
that was read, the viewer shows the rows as they were read. Once the run
continues, the viewer behaves as during any run it computes: pausing pauses
the playback while the computation goes on, scrubbing back plays back the
part already logged, and Stop ends the computation, after which Play at the
end continues again from the last checkpoint. ``--image`` and ``--video``
with a ``--time`` past the last row of an unfinished log continue it in the
same way.

The viewer does not continue a log that is read-only, or one that another
program has open for writing, such as a ``shift-cli`` still running; the
status bar gives the reason, and the log still plays back.

A run of a model with flexible bodies integrated by an implicit integrator
(``hht``, ``generalized_alpha``) is a known exception to an exact restart:
the factors of the elastic blocks of its iteration matrix are not saved, and
are computed again at the first step after the restart, so that the
continued results agree with those of the uninterrupted run only to within
the integrator's tolerances. A warning is printed when such a checkpoint is
taken.

The size of a checkpoint grows with the parts of the model that carry
history. The values of a large terrain or of many particles are compressed,
and a terrain stores only the nodes that differ from its undisturbed
surface.

The format of a checkpoint
~~~~~~~~~~~~~~~~~~~~~~~~~~

A checkpoint is written in a portable form that any HDF5 tool (``h5dump``,
``h5ls``, h5py, HDFView) reads, and that does not depend on the computer or
the build of Shift that wrote it:

- ``/checkpoints`` carries the attributes ``format_version`` (an integer,
  currently 1), ``shift_version`` and ``git_commit``, the release and the
  commit of the Shift that wrote the first checkpoint.
- Each checkpoint ``/checkpoints/<k>`` holds a group per part of the
  simulation: ``context`` (the coordinates and the contact pairs),
  ``jacobian``, and ``integrators``, ``solvers``, ``force_modules``,
  ``controllers``, ``sensors`` and ``terrain``, with a group per object named
  by its fully qualified name, or ``#<i> <name>`` where the name is empty or
  repeated, ``i`` being its position among the active objects of its kind.
- Each value is a dataset of its own name. Floating point numbers are
  little-endian IEEE 754 numbers of 64 or 32 bits, integers are little-endian
  integers of a fixed width, booleans are an HDF5 enumeration of one byte
  with the values ``FALSE`` = 0 and ``TRUE`` = 1, and strings are UTF-8.
  An enumeration of the code is stored by the names of its values.
- A struct is stored as an HDF5 compound type whose members carry the names
  of its fields: a KSL vector as ``x``, ``y``, ``z``; a rotation matrix as
  its columns ``column0`` to ``column2``; a transform as ``R`` and ``t``; a
  screw or coscrew as ``lin`` and ``ang``; a quaternion as ``x``, ``y``,
  ``z``, ``w``. Nothing is stored as the bytes of a struct in memory.
- An object refers to another by its position in a list that the model
  fixes, such as the contact geometry of the model in the order it is
  loaded, never by an address.

Each object states the version of what it saves as an attribute
``version:<class>`` of its group, for example ``version:integrator::ODE113``,
one for each class of its hierarchy that saves values. A class increases its
version whenever it changes what it saves: a value added, removed or
renamed, or a change of units. When it loads, it reads the version the
checkpoint holds and may read an older layout, in which case it fills what
the older version lacks with a default stated in its code. Loading is by
name, and strict: a value that is missing, of another type or of another
size, and a value of the checkpoint that the class does not read, are
errors whose message names the value and both versions, that of the
checkpoint and that of the running Shift. A checkpoint of a newer version
than the running Shift reads is refused.

A checkpoint of an older version is brought up to date by a *migration*,
which edits the file: it renames datasets, adds datasets with their default
values, removes datasets or scales values for a change of units, and sets
the versions it reaches. ``shift-cli`` applies every migration the running
Shift knows:

.. code:: bash

   build/shift/main/shift-cli --migrate-checkpoint excavator.h5
   build/shift/main/shift-cli --migrate-checkpoint excavator.h5 --migrate-output excavator-migrated.h5

The first form edits the log in place; the second writes the migrated log to
another file and leaves the original as it was. A migration is a step from
one version of one class to the next, registered in the C++ code of Shift
(``shift::core::checkpoint::Migration::Register``); since the checkpoint is
an ordinary HDF5 file, the same edits can also be made with any HDF5 tool.

A restart with a later release of Shift restores the state of the
simulation exactly. The continued results match those of the release that
wrote the checkpoint only if the physics of the model did not change between
the two releases: a correction of a force law, for example, changes the
results from the restart on, as it would change those of a new run.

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
