.. _vegetation:
.. title:: Vegetation

Vegetation
==========

A ``vegetation`` module makes the stems and branches of the scenery bend
aside as a body drives through them, and spring back once it has passed:
the branches of a tree that reach over a track, or the stems of a shrub
beside it. The trunks stay where they are. Only the members near a body are
simulated; the rest of the scenery costs nothing.

Model
-----

Each mesh of a scenery's geometry can be given *members*, in the mesh's own
coordinates (z down, the origin where it meets the ground). Every item of
the scenery that shows the mesh gets them, placed and scaled with the item.

A member is a rod of length :math:`l`, diameter :math:`d`, Young's modulus
:math:`e` and density :math:`\rho`, pinned at its base. It bends by the
rotation :math:`\underline{\theta}` (two coordinates, about two axes normal
to it) that carries its axis to its chord, against a spring linear in the
angle:

.. math::
   :label: vegetation-member

   i \, \ddot{\underline{\theta}} + c \, \dot{\underline{\theta}} + k \,
   \underline{\theta} = \underline{m}_\perp, \qquad
   k = \frac{3 e \bar{\imath}_a}{l}, \qquad
   \bar{\imath}_a = \frac{\pi d^4}{64}, \qquad
   i = \frac{m l^2}{3}, \qquad
   c = 2 \zeta \sqrt{k i}

Here :math:`k` is the tip stiffness of a cantilever with an end load,
:math:`3 e \bar{\imath}_a / l^3` (Gere and Goodno, *Mechanics of Materials*),
times :math:`l^2`; :math:`m = \rho (1 + f) \pi d^2 l / 4` is the mass of the
wood and of the foliage it carries, :math:`f` times its own; :math:`\zeta`
is the damping ratio; and :math:`\underline{m}_\perp` is the moment of the
contact forces about the base, normal to the member. The angle is exact
however far the member bends (up to ``max_bend``).

The member's center line turns along its length as

.. math::
   :label: vegetation-curve

   \phi(u) = \psi \, (3u^2 - 2u^3), \qquad u = s / l

about the axis of the bend, where :math:`\psi`, the slope of the tip, is the
one whose chord makes the angle :math:`|\underline{\theta}|`. The line has
no slope at the base and no curvature at either end, so the bent mesh is
smooth through the base and the tip. Contact and drawing use the same line.

Contact
-------

The foliage of a member is four capsules of its ``radius`` along its center
line, or, for a member given ``lobes``, those spheres: foliage seldom lies
evenly about its branch, and capsules about the center line wide enough to
hold it stand clear of it on the side it does not grow to, where a body
would bend the member before it reaches the leaves. The bend carries each
lobe's center with the member's cross section where it lies, as it carries
the drawn mesh there. A body pushes on members with its collision geometry named in
``bodies``, boxes and cylinders (as their boxes), whether or not the
geometry takes part in contact: a box with ``"contact": false`` can stand
for a cab that nothing else touches. A capsule or lobe a depth :math:`\delta`
into a box presses on it with

.. math::
   :label: vegetation-contact

   p = \tfrac{1}{4} \left( k_c \min(\delta, r) - c_c \, \dot{\delta}
   \right)

(``contact_stiffness`` :math:`k_c`, ``contact_damping`` :math:`c_c`, and
:math:`r` the member's ``radius``, the foliage giving way once pressed
through), each lobe as one of the capsules, with Coulomb friction of
``friction``, regularized over 0.05 m/s. The body takes the opposite
force at the same point.

The bodies' loads follow their poses in each evaluation of the equations of
motion, against the members as they were at the last accepted step. After
each accepted step the members touched advance to its time by semi-implicit
Euler substeps of a twentieth of their period (or less, for a stiff
contact). A member becomes active when a body comes within ``reach`` of the
sphere about its base that holds it, and goes inactive once it is at rest
with no body near.

In the model file
-----------------

.. code:: javascript

   "force_modules": [
     {"type": "vegetation", "name": "plants",
      "bodies": [{"body": "chassis", "geometry": ["hood", "cab"]}],
      "plants": [{"scenery": "riverine_trees",
                  "variants": [{"members": [
                    {"base": [-0.2, -0.5, -1.3],
                     "direction": [0.62, 0.28, -0.74],
                     "length": 3.8, "radius": 0.7, "diameter": 0.05}]}]}]}
   ]

``variants`` lists the members of each mesh of the scenery's geometry, by
its index; a mesh with no entry, or none, is not touched.

.. list-table::
   :header-rows: 1

   * - key
     - meaning
   * - ``bodies``
     - the bodies that push the plants, each ``body`` and the names of its
       collision ``geometry``
   * - ``plants``
     - each ``scenery`` and its ``variants``
   * - ``contact_stiffness``
     - :math:`k_c` (N/m), default 2000, about ten times the tip stiffness
       of a 4 cm branch 2.5 m long
   * - ``contact_damping``
     - :math:`c_c` (N s/m), default 40
   * - ``friction``
     - coefficient of friction, default 0.3
   * - ``reach``
     - distance beyond its sphere at which a body makes a member active
       (m), default 1
   * - ``max_bend``
     - the largest angle a member bends to (rad), default 1.2, at most 1.5

The keys of a member:

.. list-table::
   :header-rows: 1

   * - key
     - meaning
   * - ``base``, ``direction``
     - where the member leaves the plant and its direction (mesh
       coordinates)
   * - ``length``, ``radius``
     - its length, and the reach of its foliage from its center line (m):
       bodies touch the foliage within it, and the drawn foliage within it
       moves with the member as a whole, so it should hold the member's
       leaves
   * - ``blend_radius``
     - the reach of the drawn mesh that bends with it at all (m); default
       twice ``radius``. Between ``radius`` and it, the mesh follows the
       member less and less
   * - ``diameter``
     - its diameter at the base (m)
   * - ``youngs_modulus``
     - :math:`e` of the green wood (Pa), default 8e9: the modulus of
       elasticity of green hardwoods is 7 to 12 GPa (Ross, *Wood Handbook*,
       FPL-GTR-282, USDA Forest Products Laboratory, 2021, table 5-3a)
   * - ``density``
     - :math:`\rho` of the green wood (kg/m³), default 1000: specific
       gravity 0.5 to 0.7 dry, with as much water again when green (*Wood
       Handbook*, 2021, chapter 4)
   * - ``foliage``
     - :math:`f`, the mass of its twigs and leaves as a share of its wood's,
       default 1, an assumption of the model rather than a measured value
   * - ``lobes``
     - spheres that hold its foliage, each of ``center`` (mesh coordinates)
       and ``radius`` (m), which bodies touch in place of the capsules of
       ``radius``; none by default. The drawn foliage within them moves
       with the member as a whole, in place of that within ``radius``;
       ``radius`` still sets the depth at which the foliage gives way, and
       ``blend_radius`` less ``radius`` the width over which the drawn
       mesh beyond the lobes follows less and less
   * - ``damping_ratio``
     - :math:`\zeta`, default 0.1: about 0.05 to 0.15 for most trees with
       foliage (Moore and Maguire, "Natural sway frequencies and damping
       ratios of trees: concepts, review and synthesis of previous
       studies", *Trees* 18:195–203, 2004)

Fitting lobes
-------------

``vegetation-fit-lobes`` (``examples/vegetation/fit_lobes.cc``, built with
shift as ``build/examples/vegetation/vegetation-fit-lobes``) fits the lobes
of the members of a model's ``vegetation`` module to the meshes of its
scenery. Each vertex of a mesh is foliage of the member whose segment is
nearest it, of those it lies past the base of. A member's foliage is split
into clusters by Lloyd's iterations of k-means (Lloyd, "Least squares
quantization in PCM", *IEEE Transactions on Information Theory*
28(2):129–137, 1982) from seeds chosen by farthest-point sampling, the
first the vertex farthest from the base, so the same mesh always gives the
same lobes. Each lobe is centered on its cluster's mean, with the radius
that holds ``--share`` of its vertices. The program reads the members from
a file of members by mesh file name, ``{"bush_a.glb": [members]}``, and
writes it again with their ``lobes``::

  build/examples/vegetation/vegetation-fit-lobes model.json members.json \
      members_with_lobes.json --lobes 16 --share 0.9

.. list-table::
   :header-rows: 1

   * - option
     - meaning
   * - ``--lobes``
     - the most lobes of a member, default 16
   * - ``--points-per-lobe``
     - the fewest vertices a lobe takes, default 200: fewer lobes for a
       member of little foliage
   * - ``--share``
     - the share of its cluster's vertices a lobe holds, default 0.9
   * - ``--min-radius``
     - the least radius of a lobe (m), default 0.05

Log and viewer
--------------

The HDF5 log holds the bends at each output step, sparsely, in
``/vegetation/<assembly>__<module>`` (see :ref:`logging`), and checkpoints
hold the active members' bends and rates. The viewer draws each item of
scenery whose members the log lists as a mesh of its own, moved by the bends
interpolated between output steps: a smooth field that falls off with
distance from each member's center line: the whole bend within
``radius``, falling off by a quintic smoothstep to none at
``blend_radius``; for a member with ``lobes``, the whole bend within them,
falling off by the same smoothstep over the width ``blend_radius`` less
``radius`` beyond each, the lobes' weights :math:`w_k` combined as
:math:`1 - \prod_k (1 - w_k)`, so that the foliage near one member's
center line that is another's follows that other alone; with normals from the field's Jacobian, in the raster and
the ray traced views alike. In a run in the viewer, every item with members
is drawn so.
