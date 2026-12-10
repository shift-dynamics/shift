.. title:: Cable contact

Cable contact
=============

``"type": "cable_contact"`` is the contact along an ANCF cable or beam (an
``ancf`` body of element ``cable``, ``beam`` or ``shear_beam``, see
:doc:`flexible bodies <../flexible-bodies/flexible-bodies>`) with the
terrain and with the collision geometry of rigid bodies: a hose on the
ground, a rope over a pipe or a sheave, a belt on a pulley.

Each element carries ``samples`` points on its axis, at
:math:`\xi = (s + \frac{1}{2})/n` for :math:`s = 0, \dots, n - 1`. Each
point is the centre of a sphere of the ``radius``, by default the
section's (or that of a circle of the section's area). A point carries
:math:`l/n` of the cable's length, :math:`l` the length of an element, so
the ``stiffness`` :math:`k` and ``damping`` :math:`c` are per length of
cable, and the contact does not change with the number of elements.

A sphere is tested against the terrain, the plane tangent to the surface
under it (the ground :math:`z = 0` without terrains), unless ``terrain`` is
false, and against each collision geometry of the ``bodies``. Where it
reaches into an obstacle by the depth :math:`\delta`, along the unit normal
:math:`\underline{u}` out of the obstacle, with the velocity
:math:`\underline{v}` of the point relative to the obstacle's material
point there, the normal force is

.. math::

   f_n = \frac{l}{n} \left(k \delta + c \dot\delta\right), \quad
   \dot\delta = -\underline{u} \cdot \underline{v},

not less than zero, as for an :doc:`ANCF tire <tire>`. The friction
opposes the sliding velocity :math:`\underline{v}_t`, the part of
:math:`\underline{v}` across :math:`\underline{u}`:
:math:`-\mu f_n \tanh(|\underline{v}_t| / v_s)\, \underline{v}_t /
|\underline{v}_t|`, with the ``friction`` :math:`\mu` and the
``slip_speed`` :math:`v_s`.

The force :math:`\underline{f} = f_n \underline{u} + \underline{f}_t` acts
on the cable at the point of its axis: on its elastic coordinates and on
its reference frame. The force :math:`-\underline{f}` acts on the body
along the same line, so the pair carries no moment. The moment of the
friction about the cable's axis, which a cable cannot carry, is left out.

.. code:: javascript

   {"type": "cable_contact", "name": "rope_contact", "body": "rope",
    "bodies": ["pipe"], "samples": 3,
    "stiffness": 2e5, "damping": 200, "friction": 0.5}

The module gives the implicit integrators its stiffness and damping: of
the cable's elastic coordinates, of its reference frame and of the bodies,
and between them. The normal is taken as it is. The turn of the normal
as the point moves over a curved surface, or as a flat face tilts, is left
out, which slows Newton's convergence but does not change the solution.

Each sphere touches what is under it. On a body whose features are
smaller than the spacing of the points, use more samples. The cable does
not touch itself or another cable.

.. shift-parameters:: shift/core/force_module/cable_contact.cc
   :function: force_module::CableContact::DeclareParameters

Outputs: ``normal_force`` (the total), ``contacts`` (the points in
contact) and ``depth`` (the deepest).
