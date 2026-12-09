Shift examples
==============

*Shift* is open to the public at https://github.com/shift-dynamics/shift. For more information, refer to https://shift-dynamics.github.io/shift/.

This directory contains models defined using the *Shift* `JSON <https://shift-dynamics.github.io/shift/model-file/model-file.html>`_ syntax that demonstrate some capabilities of the software. Refer to the *readme.rst* file within each directory for more information, and to the `examples page <https://shift-dynamics.github.io/shift/examples/examples.html>`_ of the documentation for pictures of them.

Run a model from the top of the repository with the command line program, or open it in the viewer::

  build/shift/main/shift-cli examples/pendulum/pendulum.json
  build/shift/main/shift examples/pendulum/pendulum.json

Every model is also a test: ``meson test -C build`` loads and simulates each one, except for a few large models that are kept as benchmarks (``meson test -C build --benchmark``) and models that wait for an implicit integrator, which it only loads.

Mechanisms and robots
---------------------

* `Pendulum <pendulum>`_
* `Slider crank <slider_crank>`_
* `Slider crank with a flexible connecting rod <flex>`_
* `Bricard's mechanism <bricard>`_
* `Klann linkage and walker <klann_linkage>`_
* `Sarrus linkage <sarrus>`_
* `Bicycle caliper brake <brake>`_
* `Screw and gear joints <joints>`_
* `Abiflexx D4 delta robot <abiflexx_d4_1300>`_
* `Kuka LBR IIWA 14 R820 7R industrial robot <kuka_lbr_iiwa_14_r820>`_

Vehicles and machines
---------------------

* `Vehicle chassis and tires <vehicle>`_
* `HMMWV tire of ANCF shell elements <ancf_tire>`_
* `Hydraulic excavator <excavator>`_
* `Wheels on soft soil <terramechanics>`_

Forces, contact and geometry
----------------------------

* `Force modules <force_modules>`_
* `Collision modeling <collision>`_
* `CAD parts, cam and track <cad>`_
* `Terrain modeling <terrain>`_
* `Discrete element method <dem>`_
* `Regolith of an asteroid, for a probe's impact <asteroid>`_

Vehicles, environments and scenes
---------------------------------

* `A rally stage and a studio to include beside a model <environments>`_

The vehicles made from downloaded 3D models (among them the Ford F-150
Raptor R, the Volkswagen Polo R WRC, the Wulf Revo and the M1A2 Abrams) are
in the `vehicles <https://github.com/shift-dynamics/vehicles>`_ repository,
and the environments (a sand beach, a forest rally stage, a proving ground
and others, with the trees, shrubs, grass and rocks strewn over them) in
`environments <https://github.com/shift-dynamics/environments>`_.
Larger mechanisms, the Strandbeest and a ratchet with STEP parts, are in
`mechanisms <https://github.com/shift-dynamics/mechanisms>`_.
`demo <https://github.com/shift-dynamics/demo>`_ holds the scenes that
combine them, such as the Strandbeest on the beach, the Polo R WRC on the
forest stage and on Glendora Mountain Road, and the Raptor up Lion's Back
at Moab.

Building models
---------------

* `Generating models with Python <scripting>`_
