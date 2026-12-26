.. title:: Tire

Tire
====

``"type": "tire"`` puts a tire on a wheel body. Each time the forces are
evaluated, the module finds where the wheel disc touches the ground, builds
the contact frame and the slip velocities of the contact point, evaluates
the tire model chosen by ``tire_type``, and applies its force and moment to
the wheel. Each tire model declares its own parameters, which are read from a block
named after it: ``"fiala"``, ``"pac2002"``, ``"bekker_wong"`` or ``"iowa"``.
``"tire_type": "ancf"`` is a tire of another kind, a deformable body of
its own inflated on the wheel (see `ANCF`_), and ``"tire_type": "ring"``
a flexible ring of tread nodes that the module advances itself (see
`Ring`_).

The wheel spins about the y axis of the wheel body's origin frame. It rolls
on the active terrains of the model (see :ref:`model-file`, Terrain),
taken as the plane tangent to the terrain under the wheel; without terrain,
the ground is the plane z = 0. Forces are reported in SAE axes: x along the
heading, y to the right, z down.

Fiala
-----

``"tire_type": "fiala"``: the normal force is a spring and damper on the
penetration of the wheel disc into the ground. The longitudinal slip
:math:`\kappa` and the slip angle :math:`\alpha` are internal states that
follow the slip velocities with first order relaxation,

.. math::

   \sigma_x \dot\kappa = -(|v_x| \kappa + v_{sx}), \qquad
   \sigma_y \dot\alpha = v_{sy} - |v_x| \tan\alpha

so the forces build up over a rolling distance (the relaxation lengths
``x_relaxation_length`` and ``y_relaxation_length``) and stay smooth as the
wheel comes to rest. The friction coefficient falls from ``u_max`` to
``u_min`` with the combined slip; the longitudinal force is linear in
:math:`\kappa` up to the critical slip and saturates beyond it, and the
lateral force and aligning moment follow Fiala's expressions up to the
critical slip angle. All parameters have defaults for a passenger car tire.
Outputs: ``deflection`` (the depth of the contact), ``slip`` (:math:`\kappa`),
``slip_angle`` (:math:`\alpha`, both states), ``normal_force``,
``longitudinal_force``, ``lateral_force`` and ``aligning_moment``, in the
contact frame, as the Iowa tire's (below).

.. code:: javascript

   {"type": "tire", "name": "left_front", "tire_type": "fiala",
    "wheel_body": "left_front_wheel",
    "fiala": {"unloaded_radius": 0.344, "vertical_stiffness": 310000}}

PAC2002
-------

``"tire_type": "pac2002"``: the Magic Formula 5.2 of Pacejka
:cite:`pacejka2012`, with its coefficients read from a ``.tir`` property
file (TNO/Adams format; its values are converted from the units of its
``[UNITS]`` section). Below 1 m/s the forces blend into a Dahl friction
model, whose bristle deflections are internal states, so that a vehicle
can stand still on a slope. With ``use_transient_slip`` the slips relax
over the relaxation lengths of the property file (two more states). The
slip velocities are those of the contact center moving with the wheel
carrier, as MF-Tyre defines them. ``mounted_side`` mirrors a tire mounted
on the side opposite to the property file's ``TYRESIDE``.
Outputs: ``deflection`` (the depth of the contact), ``slip`` (:math:`\kappa`),
``slip_angle`` (:math:`\alpha`, the relaxed ones with
``use_transient_slip``), ``normal_force``, ``longitudinal_force``,
``lateral_force`` and ``aligning_moment``, in the contact frame, as the Iowa
tire's (below).

.. code:: javascript

   {"type": "tire", "name": "left_front", "tire_type": "pac2002",
    "wheel_body": "left_front_wheel",
    "pac2002": {"definition": "pac2002_235_60R15.tir",
                "use_transient_slip": true}}

Bekker-Wong
-----------

``"tire_type": "bekker_wong"``: a rigid wheel on soft soil such as sand, clay
or snow, from the pressure and shear of the soil under the tread. The soil is
given by ``soil``, either a name from the table of :ref:`soil` or its
properties. The wheel's radius and width are ``unloaded_radius`` and
``width``, as for Fiala.

The wheel presses into the soil by the depth of the lowest point of its rim
below the terrain. The tread touches the soil from the *entry angle*
:math:`\theta_1`, where it first meets it in front of the lowest point,
:math:`\cos\theta_1 = 1 - h/r` for the sinkage :math:`h`, to the exit
angle behind it (the soil springs back by the fraction ``rebound`` of the
sinkage; none by default). Bekker's pressure-sinkage law gives the pressure
at a point of the tread that is :math:`z` below the terrain, with the wheel's
width :math:`b` and the soil's moduli :math:`k_c`, :math:`k_\phi` and
exponent :math:`n` :cite:`wong1967,wong2001`,

.. math::

   \sigma = \left(\frac{k_c}{b} + k_\phi\right) z^n

It is greatest at the angle :math:`\theta_m = (c_1 + c_2 s)\,\theta_1`
(``max_stress_angle`` and ``max_stress_slip``; the slip :math:`s`) and falls
off to the exit angle behind it. The pressure acts along the radius.

The soil also shears the tread. Mohr and Coulomb's law gives the greatest
shear stress, :math:`c + \sigma\tan\phi`, with the cohesion :math:`c` and
the friction angle :math:`\phi`, and Janosi and Hanamoto's curve how much of
it the soil gives after the tread has slid by :math:`j` over it,

.. math::

   \tau = (c + \sigma\tan\phi)\left(1 - e^{-j/k_j}\right)

with the shear modulus :math:`k_j` of the soil. The shear acts opposite to the
sliding velocity of the tread over the soil, and :math:`j` is the distance the
tread has slid since it entered the soil. Both come from the full velocity of
the hub and the angular velocity of the wheel, so the model covers any slip,
braking, skidding and sliding sideways (the slip angle). At rest the shear
displacement goes to zero with the velocities, so that the force stays smooth.
Lugs of height ``grouser_height`` start the shear at the entry angle of their
tips.

*Camber.* If the axle is tilted out of the terrain plane, one side of the
wheel is deeper in the soil than the other, so the sinkage changes across the
width. The model divides the width into ``strips``, each with its own
sinkage, entry angle and shear, and adds up the forces. The pressure still
acts along the radius, which now leans out of the vertical: the soil pushes
the wheel towards the side its top leans to, with a force of the load times
:math:`\tan\gamma` for the camber :math:`\gamma`. A wheel on its edge,
with the middle of its rim above the terrain, is in contact by the lower edge
of its tread.

*Bulldozing.* A wheel that slips sideways, or is cambered, pushes the soil
with the sides of its tread. Where a side moves into the soil, the model adds
the earth pressure of the soil on it, at depth :math:`d` below the terrain
:cite:`jia2012`,

.. math::

   p = 2c\sqrt{\kappa_p} + w\,d\,\kappa_p, \qquad \kappa_p = \tan^2(45^\circ + \phi/2)

with the soil's unit weight :math:`w`, over the part of the side that is below
the terrain. It is fully applied above a sliding speed of ``slip_speed``, and
grows smoothly from zero below it, so there is no jump as a side starts to
push. ``"bulldozing": false`` leaves it out. The soil piled up in front of the
wheel, the shear on the sides, and the rut left for the next wheel are not
modelled.

The force is integrated over the tread with Gauss-Legendre quadrature of
``stations`` points on each side of the angle :math:`\theta_m`.

.. code:: javascript

   {"type": "tire", "name": "wheel", "tire_type": "bekker_wong",
    "wheel_body": "wheel",
    "bekker_wong": {"unloaded_radius": 0.08, "width": 0.032,
                    "soil": {"name": "tri1_lunar_simulant"}}}

Outputs, logged as ``<assembly>__<name>__<output>``: ``sinkage``, ``slip``,
``drawbar_pull`` (the force along the heading), ``load``, ``shear_torque``
(the torque the soil's shear puts on the wheel, which its driving torque has
to overcome), ``camber`` and ``side_force``.

Iowa
----

``"tire_type": "iowa"`` is a simple, fast tire for driving simulators and long runs over
rough ground, after the real-time tire of the National Advanced Driving Simulator of the
University of Iowa. It takes a few parameters, and what it adds is its contact with uneven
ground: Fiala and PAC2002 describe the forces of a tire in more detail, this one the
ground under it.

*The contact.* The wheel is a disc in its plane, and the module samples the terrain under
the lower half of it at ``segments`` + 1 points equally spaced along the heading. Each
slice between two points adds the area of the disc below the terrain, a trapezoid or, where
the rim crosses the terrain, a triangle. From the area :math:`a_s` follow the point of action
(the centroid of the area), the terrain normal (the mean of the normals over the area) and
the deflection :math:`\delta`, that of a wheel on flat ground with the same area:

.. math::

   r^2\bigl(\theta - \tfrac12\sin 2\theta\bigr) = a_s, \qquad \delta = r(1 - \cos\theta)

so the force, its point of action and the normal follow bumps, steps and slopes smaller
than the contact patch. Use an even number of ``segments``, so that a point is under the
hub; ``"segments": 0`` is the plane tangent to the terrain, as for the other models.

With ``lateral_segments`` :math:`n > 1` the slices lie on :math:`n` lines across the
tread, each in the middle of an equal strip of the ``width`` :math:`w`, at
:math:`y_k = w\bigl(\tfrac{2k+1}{2n} - \tfrac12\bigr)` along the axle from the hub,
:math:`k = 0 \ldots n-1`. The areas of every line are summed: the point of action is the
centroid of all of them, the normal their mean, and the deflection that of the mean area of
a line, :math:`a_s = \frac{1}{n}\sum_k a_k`. A rut's edge or a stone under part of the
tread moves the point of action toward it, so that the load makes a moment about the
heading, and tilts the normal away from it, which pushes the tire sideways. Each line's
area changes continuously as the wheel moves, so the contact has no switch as a line
crosses an edge. With the default 1 the lines are the wheel's plane alone, as before. Each
line costs about as much as the single line: on a bicubic map, for 20 segments, about
2.0, 5.8, 9.6 and 13.3 microseconds per contact for 1, 3, 5 and 7 lines on one core of
an Intel Core i9-14900K (release build, ``-march=native``).

Fiala and PAC2002 take the same contact with the same keys, ``segments`` and
``lateral_segments``, in their own objects (``"fiala"`` and ``"pac2002"``), across the
Fiala ``width`` or the ``WIDTH`` of the PAC2002 property file. By default ``segments`` is 0
for both, the plane tangent to the terrain under the wheel, as before the keys; the
deflection :math:`\delta` of the slices takes the place of the depth of that plane in their
normal force.

*The ground's friction.* Where the surface material under the contact gives ``friction``
(see :ref:`the surface materials <surface-materials>`), it takes the place of the tire's
own ``friction_coefficient``: the load sensitivity scales it as it scales
``friction_coefficient``, and the loose shape and the peak follow it, the shape of the
force against the slip unchanged. Between the samples of a material map it is the bilinear
blend of theirs, a material without ``friction`` taking the tire's own, so it has no step
at the edge of a zone. The Fiala tire scales ``u_max`` and ``u_min`` by the ratio of the
ground's friction to ``u_max``, and PAC2002 its ``LMUX`` and ``LMUY`` by the ratio to its
lateral peak at the nominal load, :math:`|p_{Dy1}|\,\lambda_{\mu y}`.

The rally driver and its minimum-time plan take the same friction. The plan's tires, at
the station :math:`s` and the lateral position :math:`e` of each step, have their forces
scaled by the ground's friction over the tire's own, :math:`\gamma(s, e) = \mu_g(s, e) / \mu`,
sampled every 0.25 m across the road; the driver's bounds take :math:`\gamma \mu` under the
car, among them the yaw rate on grip, :math:`|r_d| \le \gamma \mu g / v`, and its slides,
of the tire's own friction, at :math:`\sqrt{\gamma}` times their speed and :math:`\gamma` times
their drive torque, as on a circle the speed scales by the root of the friction.

*The forces.* In SAE axes, with the hub's velocity :math:`(v_x, v_y, v_z)` in the contact
frame and the spin :math:`\omega` about the hub's y axis (negative rolling forward), the
load is a spring and a damper that do not pull, :math:`f_n = \max(k\delta + c\,v_z, 0)`.
The tread moves over the ground at :math:`v_p = v_x + \omega(r - \delta)`, which gives
the slip ratio and the slip angle, both fading out below ``low_speed`` :math:`v_\epsilon`,
so that the forces stay smooth as the vehicle comes to rest:

.. math::

   \kappa = -\frac{v_p}{\max(|\omega|(r - \delta), |v_x|, v_\epsilon)}\,
            \frac{|v_p|}{v_\epsilon + |v_p|}, \qquad
   \alpha = \arctan\frac{|v_y|}{\max(|v_x|, v_\epsilon)}\,
            \frac{v_y}{v_\epsilon + |v_y|}

The longitudinal force is :math:`\mathrm{sign}(\kappa)\,\mu_x(|\kappa|)\,f_n`, where the
friction rises in proportion to the slip to a peak of :math:`1.05\,\mu` at a slip of 0.2,
holds to 0.25, and falls to ``friction_coefficient`` :math:`\mu` at 0.5. The lateral force,
with the limit :math:`f_m = \mu f_n` and :math:`x = c_\alpha|\alpha|/f_m` for the cornering stiffness
:math:`c_\alpha` (``cornering_stiffness``), is

.. math::

   f_y = -\mathrm{sign}(\alpha)\,f_m\,(x - 0.32x^2 + 0.032x^3)

up to :math:`x = 2.5`, where it reaches :math:`f_m` with no slope, and
:math:`-\mathrm{sign}(\alpha)f_m` beyond. If the two together exceed :math:`f_m`, both are scaled
down to it (the friction ellipse). The rolling resistance is the force
:math:`-c_r f_n v_x/(v_\epsilon + |v_x|)` at the hub. The lateral force acts behind the
point of action by the trail ``aligning_coefficient``, which gives the aligning moment,
and the component of the load across a cambered wheel acts behind it likewise.

*Transient slip.* With a ``relaxation_length`` :math:`l > 0`, the tire is the second
variant of the NADS tire. The slip ratio becomes a state :math:`\kappa'` that lags the
slip of the tread,

.. math::

   l\,\dot\kappa' = -v_p - (|v_x| + v_\epsilon)\,\kappa'

It settles to :math:`-v_p/(|v_x| + v_\epsilon)` and is held within :math:`|\kappa'| \le 1`;
out of contact it relaxes to zero. The longitudinal force then takes the friction first,
:math:`|f_x| \le f_m`, and the lateral force gets what is left,
:math:`|f_y| \le \sqrt{f_m^2 - f_x^2}`. At low speed the tread deflects like a bristle
instead of the slip becoming stiff, so a braked wheel holds the car on a slope (it creeps
at :math:`v_\epsilon\kappa'`). The original solves this equation together with the spin
of the wheel, in closed form over each fixed step, and keeps flags for a locked or
stopped wheel from one step to the next. In Shift the spin is the wheel's joint, the
integrator solves both, a brake's friction on the joint locks the wheel, and the bristle
stops it. Typical relaxation lengths are 0.1 to 0.5 m.

*Soft soil.* With a ``soil`` (see :doc:`soil`), the wheel is rigid and the deflection
:math:`\delta` is its sinkage :math:`z`. Bekker's pressure-sinkage law under a rigid wheel
of diameter :math:`d = 2r` and ``width`` :math:`b` gives the load and the compaction
resistance (Bekker, 1969; Wong, *Theory of Ground Vehicles*):

.. math::

   f_n = \max\Bigl(\tfrac{3 - n}{3}\,b\,\bigl(\tfrac{k_c}{b} + k_\phi\bigr)
         \sqrt{d}\,z^{n + 1/2} + c\,v_z,\; 0\Bigr), \qquad
   r_c = b\,\bigl(\tfrac{k_c}{b} + k_\phi\bigr)\,\frac{z^{n + 1}}{n + 1}

:math:`r_c` takes the place of the rolling resistance, :math:`-r_c v_x/(v_\epsilon + |v_x|)`.
The original's soft soil branch called a soil force routine that is not in its source,
so this is a reconstruction from that call, which takes these inputs and returns the
load and the motion resistance. The rut is the terrain's (an SCM terrain), not the tire's.
For the shear of the soil, slip sinkage and bulldozing, use Bekker-Wong (above).

It has no lateral relaxation length (neither had the original) and no camber thrust.
Outputs: ``deflection`` (the sinkage on soft soil), ``slip`` (:math:`\kappa'` with a
relaxation length), ``slip_angle``, ``normal_force``, ``longitudinal_force``,
``lateral_force`` and ``aligning_moment``.

.. code:: javascript

   {"type": "tire", "name": "left_front", "tire_type": "iowa",
    "wheel_body": "left_front_wheel",
    "iowa": {"friction_coefficient": 0.8, "aligning_coefficient": 0.03,
             "relaxation_length": 0.3, "segments": 20}}

   {"type": "tire", "name": "left_front", "tire_type": "iowa",
    "wheel_body": "left_front_wheel",
    "iowa": {"width": 0.235, "soil": {"name": "sandy_loam"}}}

Its parameters, in ``"iowa"``:

.. shift-parameters:: shift/core/force_module/tire/iowa.cc
   :function: Iowa::DeclareParameters

ANCF
----

``"tire_type": "ancf"`` is a tire whose carcass is a body of the model: an
``ancf`` body of ``"element": "layered_shell"`` (``tire_body``), usually a
revolved profile with both beads held on the wheel body, its rim
(``"surface": {"revolved": ...}`` and ``"clamped_edge": "x"``; see
:ref:`flexible-bodies`, ANCF tires). The module finds no contact of a disc
and evaluates no tire model. It inflates the carcass and presses its nodes
on the ground:

* the ``pressure`` :math:`p` acts on the mid-surface along
  :math:`\underline{r}_x \times \underline{r}_y`, the normal out of the
  tire, as the surface deforms (a follower load), as generalized forces of
  the carcass's elastic coordinates. The air also presses on the rim,
  between the beads; the two together close the air's volume, so the
  pressure's net wrench on them is zero, and as the rim carries the
  carcass's reference frame rigidly, neither wrench is applied;
* each node's outer point :math:`\underline{p} = \underline{r} +
  \frac{t}{2}\underline{r}_z`, with :math:`t` the thickness of the thickest
  element at the node, touches the terrain under it (the plane tangent to it
  there, the plane z = 0 without terrain): at a depth :math:`\delta` along
  the normal :math:`\underline{n}` into the terrain, the force on the tire
  is

  .. math::

     \underline{f} = -f_n \underline{n} - \mu f_n \tanh\left(
         \frac{|\underline{v}_t|}{v_s} \right)
         \frac{\underline{v}_t}{|\underline{v}_t|}, \qquad
     f_n = \max(k\delta + c\dot{\delta}, 0),

  with :math:`\underline{v}_t` the point's velocity across the normal and
  ``stiffness`` :math:`k`, ``damping`` :math:`c`, ``friction`` :math:`\mu`
  and ``slip_speed`` :math:`v_s` of ``contact``. The point is a material
  point of the shell, linear in its coordinates, so the force reaches its
  elastic coordinates as the virtual work of the point, and its reference
  frame as the wrench :math:`(\underline{f}, \underline{p} \times
  \underline{f})`;
* with ``samples`` :math:`n` greater than 1 in ``contact``, the points are
  those of a grid :math:`n` times as fine as the nodes' on the elements'
  outer face, :math:`\underline{r} + \frac{t}{2}\underline{r}_z` (or
  :math:`\underline{r} + \frac{t}{2}\underline{d}` on a bicubic carcass)
  at their places in the elements, with :math:`t` the thickest element at
  the point, each with :math:`k / n^2` and :math:`c / n^2`, so that the
  stiffness per area is that of the nodes. On a bicubic carcass the points
  lie on its smooth surface; on either, the contact patch is resolved
  more finely than the nodes, at the cost of :math:`n^2` points per
  element.

For the implicit integrators the module gives the derivatives of its
forces. Those of the pressure's forces in the carcass's coordinates are
formed element by element by differences. Those of a contact point are
exact, with the terrain taken as its tangent plane under the point: with
:math:`\underline{u} = \underline{v}_t / |\underline{v}_t|`, :math:`s =
|\underline{v}_t| / v_s` and :math:`P = I - \underline{n}\,
\underline{n}^T`,

.. math::

   \frac{\partial \underline{f}}{\partial \underline{p}} =
   \frac{\underline{f}}{f_n} k\, \underline{n}^T, \qquad
   \frac{\partial \underline{f}}{\partial \underline{v}} =
   \frac{\underline{f}}{f_n} c\, \underline{n}^T - \mu f_n \left(
   \frac{\tanh s}{|\underline{v}_t|} (I - \underline{u}\,
   \underline{u}^T) + \frac{1 - \tanh^2 s}{v_s} \underline{u}\,
   \underline{u}^T \right) P

while the point is in contact (:math:`f_n > 0`). The point moves with the
elastic coordinates by its shape functions and with the reference frame as
a point of it, so the derivatives map to the carcass's coordinates, to its
frame (with the moment arm of the force) and between the two.

The outputs are ``contact_force_x``, ``contact_force_y`` and
``contact_force_z``, the sum of the contact forces on the tire in the fixed
frame, and ``contact_nodes``, the number of nodes (or, with ``samples``,
points) in contact.

.. code:: javascript

   {"type": "tire", "name": "tire", "tire_type": "ancf", "wheel_body": "rim",
    "ancf": {"tire_body": "carcass", "pressure": 200000.0,
             "contact": {"stiffness": 2.0e6, "damping": 50.0,
                         "friction": 0.9, "slip_speed": 0.01}}}

Ring
----

``"tire_type": "ring"`` is a flexible ring tire evaluated by the module
itself: a rigid rim and a tread of point masses, ``nodes_around`` around it
at ``nodes_across`` places across its width (default 32 and 3), carried by
the sidewalls (springs and dampers to each node's rest point on the rim,
radial, lateral and tangential), inflated by the ``pressure`` on the
tread's panels, held together by the tread's membrane and bending
stiffness, and each node in contact with the ground on its own. The tread
wraps the terrain under it: a bump or a step deforms the tread where it
touches, and the patch follows the ground, the slip and the load. The
sidewalls are fitted to ``vertical_stiffness`` at ``reference_load``, with
``structural_stiffness`` the part the structure carries at zero pressure
(Rhyne's correlation of the vertical stiffness :cite:`gent2006`). At zero
pressure the tread rests on the rim's cylinder
(``contact.tread_rim_stiffness``) and the rim meets the ground
(``contact.rim_stiffness``). Nodes that start under the terrain are placed
on its surface, so that a run does not open with the ground flinging the
tread at the rim.

The pressure acts on each node's panel of the tread, of area vector
:math:`\underline{a}_k = \underline{c}_k \times \underline{t}_k` (half the
differences to the neighbours across, :math:`\underline{c}_k`, and along,
:math:`\underline{t}_k`), less its part along the axle
:math:`\underline{e}_y`:

.. math::

   \underline{f}_k = p \left(I - \underline{e}_y\,\underline{e}_y^T\right)
   \underline{a}_k

The air's push along the axle on a tilted panel belongs to the sidewalls
and the rim, which close the volume; the ring has no sidewall membranes,
and its tread is an open band. Taken on the band alone, that part is a
follower load that does work no potential gives: a wheel spinning free in
space with an undamped tread rocked its tread on the rim, gained energy and
tumbled within 0.3 s, and on the Polo's crest jumps the front treads
rocked in the air and the landing failed with ``damping_ratio`` below 0.03
(test ``RingTire.AFreeSpinningWheelKeepsItsAxle``).

The tread advances between the evaluations of the forces in substeps of
the two-stage, L-stable singly diagonally implicit Runge-Kutta method of
Alexander :cite:`alexander1977`, with
:math:`\gamma = 1 - 1/\sqrt{2}`. Each stage solves

.. math::

   \left(\bar{M} + \sigma\,C + \sigma\,d\,K\right) \Delta\underline{v}
   = \sigma\,\underline{f}, \qquad \sigma = \gamma h

for the nodes' change of velocity :math:`\Delta\underline{v}`, with
:math:`\bar{M}` the nodes' masses, :math:`\underline{f}` their forces and
:math:`d` the stage's step of the places, and :math:`C` and :math:`K` the
damping and stiffness taken implicitly: the sidewalls, the tread's springs,
and the ground's, the stiffness :math:`k_n\,\underline{n}\,\underline{n}^T`
along its normal :math:`\underline{n}`, the friction's damping
:math:`(\mu f_n / v_s)(I - \underline{n}\,\underline{n}^T)` across it and the
friction's change with the depth, :math:`\mu \tanh(|v_t|/v_s)\, k_n\,
\underline{u}\,\underline{n}^T` (not symmetric). The system is cyclic block
tridiagonal around the wheel and is solved exactly; the rest (bending,
what is left of the springs) enters through a bound of each node's
stiffness. A place around whose nodes touch the ground blends into a
backward Euler step from the first stage's end as the largest contact force
on its nodes grows to 20 N, so that the contact keeps backward Euler's
stability while the free tread keeps its energy. By default (``"substep":
0``) the substep is the longest at which those bounds are 3 % of a node's
mass, at most 5e-4 s: for the tire of tire_ring.json, 4.75e-4 s at 32
nodes around and 1.19e-4 s at 64.
The tread's modes then keep their frequencies within 1 % up to 150 Hz, and
the substeps add next to no damping of their own.

**Damping.** ``damping_ratio`` (default 0.023) is the sidewalls' damping as a
fraction of the critical damping of a node on them. Simon et al. measured
the unloaded modes of a 225/55R17 tire :cite:`simon2021` (Table 3). At
2.2 bar the ring's modes and their damping ratios are:

.. list-table::
   :header-rows: 1

   * - Mode
     - Measured (Hz)
     - Ring, 32 nodes (Hz)
     - Measured :math:`\zeta`
     - Ring :math:`\zeta`, ``damping_ratio`` 0.023
   * - 1
     - 78.7
     - 83.7
     - 0.039
     - 0.023
   * - 2
     - 100.3
     - 97.1
     - 0.033
     - 0.051
   * - 3
     - 121.4
     - 108.5
     - 0.024
     - 0.035
   * - 4
     - 145.5
     - 132.1
     - 0.022
     - 0.012

The default, 0.023, is the single ratio that matches the measured damping
best; the Polo's 10 s forest run, with its crest jumps, completes with it
and with no sidewall damping at all. Open item: the ring's damping is
proportional to each node's mass and stiffness, so it cannot give the
measured damping of every mode; the n = 2 and 3 modes keep more damping
than measured, the n = 1 and 4 modes less.

Cost, the wall time per simulated second of one wheel rolled over a step
(release build, ``-march=native``): 0.20 s at 32 nodes around and 0.88 to
1.03 s at 64. The Polo's 10 s forest run on four ring tires at 32 nodes
takes 8.2 to 8.5 s on four threads (``--tire-threads``, real-time factor
1.2), with 21878 integrator steps against Iowa tires' 5910.

Its outputs, ``<assembly>__<name>__<output>``: those of the Iowa tire
(``deflection``, ``slip``, ``slip_angle``, ``normal_force``,
``longitudinal_force``, ``lateral_force``, ``aligning_moment``,
``contact_nodes``) and ``pressure``.

Parameters
----------

.. shift-parameters:: shift/core/force_module/tire/base.cc
   :function: tire::Base::DeclareParameters
   :exclude: name, type, active

``fiala``:

.. shift-parameters:: shift/core/force_module/tire/fiala.cc
   :function: Fiala::DeclareParameters

``pac2002``:

.. shift-parameters:: shift/core/force_module/tire/pac2002.cc
   :function: Pac2002::DeclareParameters

``bekker_wong``:

.. shift-parameters:: shift/core/force_module/tire/bekker_wong.cc
   :function: BekkerWong::DeclareParameters

``ancf``:

.. shift-parameters:: shift/core/force_module/tire/ancf.cc
   :function: AncfTire::DeclareParameters

its ``contact``:

.. shift-parameters:: shift/core/force_module/tire/ancf.cc
   :function: AncfContact::DeclareParameters

``ring``:

.. shift-parameters:: shift/core/force_module/tire/ring.cc
   :function: RingTire::DeclareParameters

its ``contact``:

.. shift-parameters:: shift/core/force_module/tire/ring.cc
   :function: RingContact::DeclareParameters

Examples
--------

.. figure:: ../images/examples/tire_fiala.jpg
   :width: 50%
   :alt: tire_fiala.json: a single wheel with the Fiala tire

   tire_fiala.json: a single wheel with the Fiala tire

.. figure:: ../images/examples/vehicle_terrain.jpg
   :width: 80%
   :alt: vehicle_terrain.json at 3 s: the passenger car on an elevation map

   vehicle_terrain.json at 3 s: the passenger car on an elevation map

* :source:`examples/vehicle/tire_fiala.json`,
  :source:`examples/vehicle/tire_pac2002.json` and
  :source:`examples/vehicle/tire_iowa.json`: a single wheel with each
  tire model; :source:`examples/vehicle/tire_fiala_rig.json` holds the
  wheel on a test rig.
* :source:`examples/vehicle/vehicle_control.json`: a passenger car with
  Fiala tires, driven by PID speed control; ``vehicle_control_5mps.json``,
  ``vehicle_control_15mps.json``, ``vehicle_control_magic.json`` (PAC2002
  tires) and :source:`examples/vehicle/vehicle_control_iowa.json` (Iowa tires
  with a relaxation length) vary it, and
  :source:`examples/vehicle/vehicle_terrain.json` drives it over a rally stage
  elevation map, as does
  :source:`examples/vehicle/vehicle_terrain_iowa.json` on Iowa tires, whose
  slices follow the stage's bumps under the contact patch.
* :tree:`examples/vehicle/fiala`: steady state slip sweeps of the Fiala
  tire, with scripts to run and plot them.
* :source:`examples/terramechanics/wheel_test_bed.json`: a single-wheel test
  bed with a Bekker-Wong wheel on soil, as in the tests of rovers' wheels: the
  carriage is held at a constant speed and the wheel at a constant spin, by
  PID controllers, so the wheel slips by 20%, and the drawbar pull, load and
  torque are logged. The wheel and soil are those of Kumar and
  Jayalekshmi :cite:`kumar2019`.
  :source:`examples/terramechanics/wheel_test_bed_camber.json` tilts the
  wheel by 10 degrees, and the side force is the camber thrust.
* :source:`examples/ancf_tire/ancf_tire.json`: the HMMWV's tire as an
  ANCF carcass on its rim, rolling onto flat ground under a quarter of the
  vehicle (see :ref:`flexible-bodies`, ANCF tires).
* :source:`examples/vehicle/tire_ring.json`: a single wheel on the ring
  tire.
* Tests: :source:`test/test_tire_pac2002.cc`,
  :source:`test/test_tire_ring.cc`,
  :source:`test/test_ancf_tire.cc` and
  :source:`test/terramechanics/test_terramechanics.cc`.
