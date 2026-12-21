Discrete element method
=======================

Particles as rigid spheres, clumps of spheres and convex hulls (the ``dem`` force module), coupled to the bodies of a model.

* ``plate_on_particles.json``: a steel plate of 0.2 kg on a vertical slide drops onto a bed of glass beads and two-sphere clumps in a box of walls, and comes to rest on it. The particles touch the plate on the triangles of its box. The integrator's steps are no longer than the particles' substep (``hmax``), as the particles' load on the plate is a step behind it. It runs on the CPU; for many particles, set ``"device": "gpu"``.
* ``particle_shapes.json``: the three kinds of particle side by side on a floor, a sphere, a clump of 12 spheres and the convex hull of a rock (``rock_00.obj``), placed from ``particle_shapes.csv`` and settling for 0.2 s. The clump's spheres fill the rock's hull, and both have its mass and inertia.
* ``gravity_cloud/gravity_cloud.json``: 100 convex hull rocks, 5 to 11 m across, scattered in clumps, with one in ten floating alone between and beyond them (``--scattered``), in a slowly turning cloud without an edge in space (no gravity of the model) that falls together under the rocks' own gravity (``"self_gravity": true``) into a spinning rubble pile, over 12 hours; play it back at 1000×. ``--rocks`` sets the number of rocks (100 000 run in about 6 hours on an RTX 5060 Ti) and ``--distribution sphere`` spreads them evenly over a sphere instead of in clumps. The sky is black with the stars of the HYG database as seen from 1.1 au from the Sun. ``build-release/examples/dem/dem-gravity-cloud --output DIRECTORY`` writes it, its rocks and its particles from a seed (``--help`` for the options).

Two programs go with the cloud, neither of which changes a model:

* ``build-release/examples/dem/dem-aggregates MODEL.json RECORDING.h5`` reports the aggregates of the particles of a recording (the HDF5 log of a run of the model): the mass, shape and spin of each, the orbits of each pair, and the energy and angular momentum of all the particles. ``--time`` chooses the output, and ``--csv`` writes the same over time.
* ``build-release/examples/dem/dem-gravity-check`` compares the simulation with theory: an eccentric orbit (``orbit``), a sphere of dust falling together (``collapse``), a star cluster in equilibrium (``plummer``), and piles of spheres turning ever faster (``spin``), against the limit of a material with friction and no cohesion and against the shape of a turning liquid. It runs on the CPU in about two minutes (``--device gpu`` for the GPU).

See the `Discrete Element Method <https://shift-dynamics.github.io/shift/contact/dem.html>`_ theory page of the documentation. The viewer draws the particles, recorded at each output step, and plays them back with the model.
