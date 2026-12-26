.. _flexible-bodies:

Flexible Bodies
===============

A flexible body bends, stretches and twists as the model runs, so the
loads and motion of a machine include the elasticity of its parts: a
connecting rod whipped by its crank, a boom under its load, a long shaft.
This page explains what *Shift* does with such a body: the finite elements
it is made of, how its mesh is made from a STEP or mesh file, how its
joints are tied to the mesh, and how to look at all of this in the viewer.
The keys of each body type are listed in :ref:`the model file reference
<model-file-flexible-bodies>`.

.. figure:: ../images/flex/flex_attachments.jpg
   :width: 100%
   :alt: two flexible bodies drawn by their finite element meshes, with the
         nodes tied to their joints

   ``examples/flex/attachments.json``: a link with a spherical socket at
   its root, a ball at its tip and a float joint at its middle, and a tube
   with a plunger sliding in its bore. Each is drawn by the surface of its
   finite element mesh, with the edges of its elements, and the nodes tied
   to its joints as points, each attachment in its own color with its
   spider: red the link's socket, which holds it (its reference), blue
   the float joint's frame at its middle, orange its ball; along the
   tube's bore, the stations of the sliding attachment, each in its own
   color (the tube's mount, red, is under it: see `Float and rigid joints,
   chords, and other frames`_).

Body types
----------

``"type": "modal"``
   The body's motion is that of a *reference frame* that follows it
   through large rotations and translations, plus a small deformation in
   that frame (the floating frame of reference). The deformation is a sum
   of a few *shapes*, each times an elastic coordinate. The shapes are the
   static modes of its attachments and the lowest vibration modes of the
   body with its attachments held (Craig–Bampton), computed by *Shift*
   from a finite element mesh. This is the type to use for most parts.

``"type": "nodal"``
   The same floating frame, with the shapes of a Guyan reduction: the
   static modes of the attachments and the three translations of each
   chosen point (``retained_points``). Each elastic coordinate is then
   the displacement of a point of the part, which is easy to read, but
   without vibration modes it misses the dynamics of the parts between the
   points.

``"type": "ancf"``
   A cable, hose or rope that bends and swings by large amounts, by the
   absolute nodal coordinate formulation (ANCF): the position and the
   slope of the line of the cable at each node of a chain of elements,
   with no finite element mesh. See `Cables (ANCF)`_. With
   ``"element": "beam"``, a slender beam that also twists, its section
   turning about the line: a strip, a leaf spring or a long link. See
   `Beams (ANCF)`_. With ``"element": "shear_beam"``, a beam that also
   shears, for beams short or thick compared with their sections. See
   `Shear-deformable beams (ANCF)`_. With ``"element": "shell"``, a thin
   sheet or panel,
   flat or curved, that bends by large amounts: a membrane, a flap or a
   thin-walled tube. See `Shells (ANCF)`_. With ``"element":
   "layered_shell"``, a shell that also shears across its thickness, made
   of orthotropic layers: a laminate, a ply of cords in rubber, the
   carcass of a tire. See `Layered shells (ANCF)`_.

Every flexible body works with every solver (``rnca``, ``aba`` and
``dca``), in trees and in closed loops, and with any joint before or after
it: revolute, prismatic, spherical, float or rigid (an ``ancf`` body: not
prismatic).

Large flexible bodies
---------------------

An ``ancf`` body of a fine mesh has thousands of elastic coordinates, each
coupled only with those of the elements around its node. *Shift* stores
the body's mass matrix :math:`M_{ee}`, stiffness and damping by those
entries alone, and factors a constant :math:`M_{ee}` once, at the start:
the coordinates are put in reverse Cuthill–McKee order, which keeps the
entries of each row near the diagonal, and the Cholesky factor
:math:`M_{ee} = L L^T` is stored from the first entry of each row to the
diagonal (its envelope), where it has all its entries. For a shell of
:math:`n_x \times n_y` elements the envelope is about :math:`6\min(n_x,
n_y)` entries wide, so a body of :math:`n` coordinates and envelope width
:math:`b` costs :math:`n b^2/2` operations to factor and :math:`2 n b` to
solve with.

``aba`` and ``dca`` eliminate the elastic coordinates of each flexible body
from the equations of its reference frame, with the envelope factor when
:math:`M_{ee}` is constant and nothing with mass or other bodies hangs at
the body's nodes, and otherwise with a dense factor formed at each
evaluation. ``rnca`` does
the same (it condenses the body) when the body's elastic coordinates are
in no closed loop, nothing with mass or other bodies hangs at its nodes,
and it hangs from no node of another body: with :math:`B = M_{be}`, the
frame then carries the inertia :math:`M_{bb} - B M_{ee}^{-1} B^T` and the
wrench :math:`-B M_{ee}^{-1} \underline{r}`, the elastic coordinates leave
the joint-space mass matrix, and their accelerations follow from the
frame's after the solve,

.. math::

   \ddot{\underline{\eta}} = M_{ee}^{-1}(\underline{r} - B^T
   (\mathbf{a}_b - \mathbf{a}^q_b))

where :math:`\underline{r}` holds the elastic, damping and applied forces
of the coordinates less :math:`B^T \mathbf{a}^q_b`, :math:`\mathbf{a}_b`
is the frame's acceleration and :math:`\mathbf{a}^q_b` its part
quadratic in the velocities. Other flexible bodies stay in ``rnca``'s mass
matrix, of which it factors only the entries that can be other than zero.

The finite elements
-------------------

*Shift* makes one kind of finite element model, a solid one, and reduces
it to the few elastic coordinates of the body.

.. list-table::
   :header-rows: 1
   :widths: 25 75

   * - Element
     - What it is and where it is used
   * - 10-node tetrahedron
     - The solid element of every mesh: a tetrahedron with a node at each
       corner and at the middle of each edge, so its displacement varies
       quadratically and its edges can curve to follow the part's surface.
       Its stiffness is integrated by a 4-point rule from the body's
       ``youngs_modulus`` and ``poisson_ratio`` (isotropic, linear
       elastic). Its mass is lumped at its nodes from ``density``:
       :math:`\rho V/36` at each corner and :math:`4\rho V/27` at each
       mid-side node (Hinton, Rock and Zienkiewicz 1976; adding up the
       rows of the consistent mass matrix would give the corners negative
       mass).
   * - 6-node triangle
     - The faces of the tetrahedra on the boundary of the solid. They are
       not elements of their own, but they carry the drawing of the
       deformed surface, the stress on it, and the search for the faces a
       joint bears on.
   * - RBE3 attachment (averaging)
     - Ties a frame to a set of nodes so that the frame moves with their
       mean motion: its translation is the mean of their translations and
       its rotation the one that best fits their motion about their
       centre. It adds no stiffness, so a bore tied this way can still
       ovalize under load. This is the default.
   * - RBE2 attachment (rigid)
     - Ties a set of nodes rigidly to a frame: they move as one rigid body
       with it. This stiffens the part where it is tied, as a press-fitted
       bush would; ``"spider": "rbe2"`` chooses it.
   * - Sliding attachment
     - The wall of a bore along which a ``prismatic`` joint's child slides,
       cut into lengths along the axis, each tied by an RBE3 attachment to a
       station on the axis. See `Prismatic joints`_.

.. figure:: ../images/flex/flex_bc_spiders.svg
   :width: 100%
   :alt: an RBE3 and an RBE2 attachment on a bore under load

   The two ways a frame is tied to its nodes. In the drawings on this page
   the frame is the black target and its *spider*, the lines to the nodes it
   ties, is drawn in the attachment's color.

The mesh has thousands of nodes; the body has a few tens of elastic
coordinates. The reduction keeps the motion of the attachments exactly,
and the rest of the body's motion through its shapes. The displacements of
the nodes are

.. math::

   \underline{u} = \sum_{a} \Upsilon_a \underline{x}_a
                 + \sum_{k} \underline{\upsilon}_k \, \eta_k

where :math:`\underline{x}_a` holds the six displacements of attachment
:math:`a` (relative to the reference frame), :math:`\Upsilon_a` its six
static modes (the deflection of the body when that attachment alone moves
by a unit amount and the others are held), and :math:`\eta_k` the
coordinate of fixed-interface vibration mode :math:`\underline{\upsilon}_k`
(``modal``) or of a retained point's displacement (``nodal``). The
elastic coordinates of the body are the :math:`\underline{x}_a` and the
:math:`\eta_k`, the static modes first.

Boundary conditions of the reduction
------------------------------------

.. figure:: ../images/flex/flex_bc_reduction.svg
   :width: 100%
   :alt: a link held at A: a static mode of B and a fixed-interface mode

   A link with attachments A (the reference, red) and B. A is held in every
   shape. A static mode of B is the link's deflection when B alone moves
   by a unit amount; a fixed-interface mode is a vibration with A and B
   both held.

The body is analysed free, not fixed to the ground, but with its
attachments as its boundary:

- the attachment of the frame of the body's *parent joint* (the joint that
  places the body in the tree) is held. It carries the reference frame, so
  every shape is a deformation relative to it, and the body's rigid
  motion comes from its joints;
- every other attachment gives six static modes: the body's deflection
  when that attachment alone translates or rotates by a unit amount, the
  reference and the other attachments held;
- the vibration modes of a ``modal`` body are those of the body with every
  attachment held (fixed-interface modes), the lowest ``mode_count`` of
  them (10 by default), those below ``maximum_frequency``, or those chosen
  in ``modes_kept``.

A frame that no joint, chord or listed attachment uses is not tied, and
moves with the reference frame as if the body were rigid there.

Making the mesh
---------------

``fe_geometry`` names one of the body's geometries, which *Shift* fills
with tetrahedra when the model loads.

From a STEP file
   1. *Shift* reads the solid with its own STEP reader, keeping the exact
      surfaces: planes, cylinders, cones, spheres, tori and NURBS.
   2. It triangulates the closed surface of the solid. Each edge of the
      solid is divided once, into segments no longer than
      ``element_size``, within ``element_size``/20 of the exact curve and
      turning by at most 0.5 rad, and both faces that meet at the edge use
      the same points, so the surface has no cracks. Each face is then
      filled with triangles in its own surface coordinates and refined
      until every triangle is shorter than ``element_size``, within
      ``element_size``/20 of the exact surface, and not too thin. Small
      features (fillets, small holes) get smaller triangles, down to
      ``minimum_element_size``.
   3. Netgen fills the closed surface with tetrahedra, grading their size
      from the surface inwards. Frames inside the material, and
      ``retained_points``, are made nodes exactly where they lie.
   4. A node is added at the middle of each edge, and each mid-side node
      on the boundary is moved onto the exact curve or surface, so the
      elements follow the curve of a bore rather than its chords. A move
      that would distort an element too much (its Jacobian falling to 0.2
      of the straight element's) is undone.

From a mesh file (OBJ, STL, ...)
   The triangles must close a solid: every edge shared by two triangles.
   The split corners of the file are joined, the surface is remade by
   Netgen's surface mesher at about ``element_size`` (finer where it
   curves; edges where the surface turns by more than 0.5 rad are kept
   sharp), and then filled as above. A mesh has no exact surfaces, so the
   mid-side nodes stay straight, and the faces a joint bears on are found
   from the triangles (see below).

Then the stiffness and mass matrices are assembled, and the body is
reduced (Eigen's sparse Cholesky factorization for the static modes,
Spectra for the vibration modes). The log reports the result, for
example::

  Flexible body 'link': 4358 tetrahedra, 8175 nodes, volume 4.55055e-05,
  mass 0.357218; 12 static and 4 fixed-interface modes of 4 computed;
  'socket' rbe3 to 402 nodes; 'ball' rbe3 to 721 nodes; 'middle' rbe3 to
  265 nodes; frequencies (Hz) 6835 6905.36 8651.47 8742.59

The mass, centre of mass and inertia of the body come from the mesh and
the density, so ``inertia`` and ``center_of_mass`` are not used.

Mesh size
---------

Two keys of the body set the mesh:

``element_size`` (required)
   The longest element edge, in the model's units of length. It also sets
   how closely the surface follows the exact geometry (within
   ``element_size``/20). Smaller is more accurate and slower: the number of
   elements grows as the cube of 1/``element_size``. Two or three elements
   through the thinnest wall that bends is a good start.

``minimum_element_size`` (optional)
   The shortest edge that refinement at small features may make; by
   default ``element_size``/20.

.. code:: javascript

   {
     "name": "link",
     "type": "modal",
     "density": 7850, "youngs_modulus": 2.1e11, "poisson_ratio": 0.3,
     "fe_geometry": "link",
     "element_size": 0.004,
     "minimum_element_size": 0.001,
     "mode_count": 4,
     "geometry": [{"name": "link", "type": "mesh", "filename": ["link.obj"]}],
     "frames": [{"name": "socket"},
                {"name": "ball", "T": [0.2, 0.0, 0.0]}]
   }

The other tolerances (the deviation from the exact surface, the turn of a
curve per segment, the feature angle of a mesh file) follow from these and
are not keys of their own.

Regenerating the mesh
---------------------

The mesh and its reduction are kept in a file beside the model
(``<model>.<assembly>__<body>.fe.h5``, or ``fe_cache``), labelled by a
fingerprint of everything they depend on: the geometry file, its placement
and scale, the material, ``element_size`` and ``minimum_element_size``,
the attachments and the retained points. When the model is opened, the
file is used if the fingerprint matches, and the body is meshed and
analysed again if it does not.

In the viewer, the panel of a flexible body built from a mesh shows its
*Element size* and *Minimum size* (empty for the default,
``element_size``/20). Its *Modes...* button opens the mode window, which
lists the static modes and every vibration mode computed, with its
frequency, and draws the one selected on the body; the vibration modes of
a ``modal`` body can be checked there to choose those kept. The panel's
*Apply* button, enabled once something differs from the model, writes
every change to the body at once (``element_size``,
``minimum_element_size``, and the modes checked as ``modes_kept``) and
loads the model again: a new mesh size meshes and analyses the body again,
while other modes among those already computed are read from the
``.fe.h5`` file. The changes are in the model the viewer holds, marked
"(edited)" in the title; File > Save writes them to the model file.
The same keys can also be edited in the parameters panel.

Outside the viewer, change ``element_size`` (or anything else above) in
the model file and run it again. Deleting the ``.fe.h5`` file forces a new
analysis with the same settings.

Meshing a large part can take a while; the viewer loads the model in the
background, showing each stage (solid, meshing, assembly, modes), and its
Cancel button stops the load.

Seeing the mesh and the attachments
-----------------------------------

Select a flexible body in the viewer to open its panel:

- *Draw the mesh's surface*: the surface of the finite element mesh in
  place of the CAD solid;
- *Draw the elements' edges*: the edges of the elements over the surface,
  through their mid-side nodes;
- *Draw the constrained nodes*: each attachment's frame and the nodes it
  ties, as points in the attachment's color (the reference attachment, which
  is held, in red), joined by its spider, drawn over the body;
- *Attachments*: a list of the attachments in those colors: the frame,
  the joint or chord that uses it, RBE3 or RBE2, the number of nodes, and
  whether it is the held reference or gives six static modes (a sliding
  attachment on one line, with its stations);
- *Draw the stresses*: the stress on the surface drawn, the CAD solid's
  or the mesh's (the quantity, color map and range of *Edit > Settings >
  Flexible Bodies*). A bicubic layered ANCF shell, such as the carcass of an
  ANCF tire, is colored on each face by the stress in the outermost layer
  there, without the damping's stress and without the option of the greatest
  stress over the run; the other ANCF bodies have no stress display;
- *Modes...*: the mode window;
- *Element size*, *Minimum size* and *Apply*: see `Regenerating the
  mesh`_.

*Edit > Settings > Flexible Bodies* does each of these for every flexible
body when a model opens, and its *Deformation scale* magnifies the
deformation. To render an image
from the command line::

  build/shift/main/shift examples/flex/attachments.json --image link.png \
    --time 0 --mesh-surface --mesh-edges --constrained-nodes --no-floor

The edges and the nodes are drawn in raster mode only (not when ray
tracing). The images on this page were made this way.

How the nodes of each joint are chosen
--------------------------------------

Each frame of the body that a joint or chord uses is tied to the mesh by
an attachment; so is each frame listed in ``attachments``. The nodes are
chosen by the type of the joint.

Revolute joints
~~~~~~~~~~~~~~~

.. figure:: ../images/flex/flex_bc_revolute.svg
   :width: 100%
   :alt: the nodes of a bore and of a clevis tied to a revolute joint's frame

   A revolute joint's frame is tied to the bore round its axis; between
   the lugs of a clevis, to both bores.

.. figure:: ../images/flex/flex_attach_revolute.jpg
   :width: 60%
   :alt: the nodes on the bore of a connecting rod

   The big end of ``examples/flex/slider_crank_flexible_rod.json``: the
   nodes on the bore, tied to the crank pin's revolute joint; red, as the
   joint that places the rod holds it.

The frame is tied to the cylindrical faces whose axis is the joint's axis
through the frame (within 2 % of the radius). Bores (the material outside
the cylinder) are preferred to pins (the material inside); among them, the
faces of the smallest radius are taken, all of them, so a frame between
the two lugs of a clevis takes both bores.

Spherical joints
~~~~~~~~~~~~~~~~

.. figure:: ../images/flex/flex_bc_spherical.svg
   :width: 100%
   :alt: the nodes of a socket and of a ball tied to spherical joints' frames

   The link of ``examples/flex/attachments.json``: its root a socket, held
   as the reference (red), its tip a ball.

.. list-table::
   :widths: 50 50

   * - .. figure:: ../images/flex/flex_attach_socket.jpg
          :width: 100%
          :alt: the nodes in a spherical socket

          A socket: the concave spherical face round the frame, red as
          the link's reference attachment, held.
     - .. figure:: ../images/flex/flex_attach_ball.jpg
          :width: 100%
          :alt: the nodes on a ball

          A ball: the convex spherical face round the frame, with six
          static modes.

The frame is tied to the spherical faces centred on it (within 2 % of
the radius), concave or convex: a socket (the material outside the sphere)
is preferred to a ball, and among them the faces of the smallest radius
are taken. A ball and a socket on the same body at the same centre would
take the socket.

Float and rigid joints, chords, and other frames
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

.. figure:: ../images/flex/flex_bc_patch.svg
   :width: 100%
   :alt: a frame inside the material tied to its elements; a frame outside tied to the nodes within a radius

   With no face to bear on, a frame inside the material is tied to the
   elements round it, and one outside to the nodes within ``radius``.

.. figure:: ../images/flex/flex_attach_interior.jpg
   :width: 60%
   :alt: the nodes round a frame inside the link's shank

   The frame at the middle of the link, inside its shank (blue): its node
   and the nodes of the elements round it.

.. figure:: ../images/flex/flex_attach_radius.jpg
   :width: 60%
   :alt: the nodes within a radius of the tube's mount, on its underside

   The tube seen from below: its rigid joint to the ground at frame
   ``base``, on the outer surface, listed in ``attachments`` with a
   ``radius`` of 5 mm (red, the tube's reference, held), clear of the
   bore's first station (orange).

A float or rigid joint, a chord, and a revolute or spherical joint for
which no such face is found have no surface to bear on. A frame inside
the material is made a node of the mesh, and is tied to that node and the
nodes of the elements that meet there. A frame outside the material (or
one given a ``radius``) is tied to the nodes within ``radius`` of it,
``element_size`` by default.

A float joint transmits no force, but its frame is tied all the same: the
frame of the parent joint must sit on the deformed body, and a frame from
which a float joint hangs moves with the deformation so that the child's
coordinates are measured from the deformed body. A float joint from a
node costs the body six static modes that its joint never loads.

Prismatic joints
~~~~~~~~~~~~~~~~

.. figure:: ../images/flex/flex_bc_prismatic.svg
   :width: 100%
   :alt: the wall of a bore cut into stations, each tied to a point on the axis

   A sliding attachment: each station (its own color) ties a length of the
   bore's wall to a point on the axis; the plunger moves with the wall
   under its two lands.

.. figure:: ../images/flex/flex_attach_bore.jpg
   :width: 60%
   :alt: the nodes on the wall of the tube's bore

   The wall of the tube's bore, tied to the plunger's prismatic joint: a
   station at its mouth (orange), the next (blue) beyond.

A body that holds the parent side of a ``prismatic`` joint (a frame on
the axis of a bore, whose child slides along it) gets a *sliding
attachment*. Sixteen rays cast from the frame at right angles to the axis
find the bore's wall; the wall is cut along the axis into equal lengths,
each tied (RBE3) to a station on the axis at its middle. As the child
slides, it moves with the mean motion of the wall under its *bearing*, the
stations' motion interpolated along the axis by a cubic spline:

- the bearing is ``bearing_length`` centred on the child's frame if
  given, else the part of the child's surface that lies on the bore
  (within 5 % of its radius: the two lands of a piston give two parts),
  else the bore's diameter;
- the number of stations is the fewest (two or more, each at least
  ``element_size`` long) whose compliance at the child is within 1 % of
  the full finite element model's, or beyond which more stations no
  longer lower that error by a tenth. The log reports the stations and the
  error.

A slot or a rail is an *open guide*: the rays toward its open side find
no wall (or a face across the axis), and the guide is the walls the
others find, its radius their mean distance from the axis; the log
reports in how many of the sixteen directions a wall was found.

A hydraulic cylinder carries its rod at two places: the piston slides in
the barrel's bore, and the gland, fixed at the barrel's end, carries the
rod as it passes through. For a flexible barrel, the slide frame's entry
in ``attachments`` gives the gland as a ``fixed_bearing``, its extent
along the axis from the frame:

.. code:: javascript

   "attachments": [{"frame": "slide", "fixed_bearing": [0.35, 0.42]}]

The gland's wall, found by rays from the axis at its middle, is tied as
one more attachment (six static modes), and the child moves with the mean
motion of the walls under both supports: the bore's under the moving
bearing and the gland's, a section moving rigidly with its attachment,
each weighted by its circumference (as an averaging attachment weights the
wall's nodes by the area round them). The gland must be a wall other than
the bore the child slides along.

The child must stay in the bore: once less than a tenth of its bearing
(or of the bore, if that is shorter) lies within the bore, the mean motion
of the wall under it changes without bound as it slides, and the
simulation stops with a message that names the body, the frame and the
joint coordinate.

Overrides
~~~~~~~~~

Each entry of the body's ``attachments`` changes the choice for one
frame:

.. code:: javascript

   "attachments": [
     {"frame": "small_end", "spider": "rbe2"},
     {"frame": "base", "radius": 0.0025},
     {"frame": "pin", "faces": [12, 13]},
     {"frame": "sensor"}
   ]

``spider`` chooses RBE2 or RBE3; ``radius`` ties the nodes within that
distance of the frame; ``faces`` names the faces of the STEP solid by
their index (not for a mesh file); and a frame that only a force module
or sensor uses is tied only if it is listed, so that the load or reading
follows the deformation.

Two attachments may not share nodes: the log names the two frames, and a
smaller ``radius`` or explicit ``faces`` separates them.

Cables (ANCF)
-------------

.. figure:: ../images/flex/flex_hose.jpg
   :width: 100%
   :alt: a hose clamped at one end, falling under its weight with a nozzle
         at its free end

   ``examples/flex/hose.json``: a rubber hose, 0.6 m long with a radius of
   6 mm, clamped level at its root (red, at the top left) and falling
   under its weight and that of the nozzle at its free end (orange), drawn
   at 0.25 s with the ends of its twelve elements.

An ``ancf`` body is a line of material along a ``path``, cut into
``element_count`` elements of equal length. Its elastic coordinates are
the position :math:`\underline{r}` and the slope
:math:`\underline{r}_x = \partial \underline{r} / \partial x` of the line
at each node, in the body's reference frame, less their undeformed values;
:math:`x` is the length along the undeformed path. Within an element of
length :math:`\ell`, with :math:`\xi = x / \ell` from its first node
:math:`a` to its second :math:`b`, the line is the cubic

.. math::

   \underline{r}(\xi) = s_1(\xi)\, \underline{r}_a
       + \ell\, s_2(\xi)\, \underline{r}_{x,a}
       + s_3(\xi)\, \underline{r}_b + \ell\, s_4(\xi)\,
         \underline{r}_{x,b},

with :math:`s_1 = 1 - 3\xi^2 + 2\xi^3`, :math:`s_2 = \xi - 2\xi^2 + \xi^3`,
:math:`s_3 = 3\xi^2 - 2\xi^3` and :math:`s_4 = \xi^3 - \xi^2` (J. Gerstmayr
and A. A. Shabana, "Analysis of thin beams and cables using the absolute
nodal co-ordinate formulation", *Nonlinear Dynamics* 45:109–130, 2006).
The cable is a *gradient-deficient* element: the line carries no section
orientation, so the cable does not twist. It stretches and bends:

.. math::

   u = \frac{1}{2} \int_0^L \left( EA\, (\varepsilon - \varepsilon_0)^2
       + EI\, (\kappa - \kappa_0)^2 \right) dx, \qquad
   \varepsilon = \tfrac{1}{2} \left( \underline{r}_x \cdot
       \underline{r}_x - 1 \right), \qquad
   \kappa = \frac{|\underline{r}_x \times \underline{r}_{xx}|}
       {|\underline{r}_x|^3},

where :math:`\varepsilon_0` and :math:`\kappa_0` are the strain and the
curvature of the undeformed path, so that a curved path is free of stress
as given. The elastic forces are the gradient of :math:`u`, integrated by
five-point Gauss quadrature in each element; the mass is consistent,
integrated exactly by four points per element.

The body's reference frame is the child frame of its parent joint, at the
*root*: the node nearest that frame. By default the root is clamped
(``"clamped_root": true``): its position and slope are fixed in the
reference frame, and the parent joint moves the end of the cable as a
whole. ``"clamped_root": false`` lets the root's slope stretch along its
direction, so that the axial stiffness of the first element is that of
the material. The cable also turns about its own line with the root
joint, as a torsionally rigid line; the polar moment of its section,
times the density, is its rotary inertia about the line.

A frame of the body that a joint, chord or force module uses is carried
by a node: the one given in ``attachments`` or else the node nearest the
frame. The frame moves with the node's position, and turns with the line
from the root: the frame of node :math:`n` is turned from its undeformed
orientation by :math:`P(\underline{e})\, P(\underline{e}_0)^T`, where
:math:`\underline{e}` holds the nodal coordinates and
:math:`\underline{e}_0` their undeformed values, :math:`P = R_m \cdots
R_1` for the :math:`m` steps from the root to the frame's node, and
:math:`R_k` is the smallest rotation from the unit tangent
:math:`\underline{u} = \underline{r}_x / |\underline{r}_x|` of the node
before step :math:`k` to the unit tangent :math:`\underline{w}` of the
node after it,

.. math::

   R_k = c\, I + \tilde{\underline{v}} +
       \frac{\underline{v}\, \underline{v}^T}{1 + c}, \qquad
   \underline{v} = \underline{u} \times \underline{w}, \quad
   c = \underline{u} \cdot \underline{w}.

The frame is therefore defined however far the cable turns along its
length; the run stops with a message only if the cable folds back on
itself between two neighbouring nodes. A prismatic joint cannot slide
along a cable.

``damping_ratio`` gives Kelvin–Voigt damping of the strains: the axial
force is :math:`EA\, (\varepsilon - \varepsilon_0 + \beta
\dot{\varepsilon})` and the bending moment gains :math:`\beta\, EI` times
the rate of the curvature vector, with :math:`\beta = 2 \zeta /
\omega_1` from the lowest frequency :math:`\omega_1` of the cable at rest
with its root held. A mode of frequency :math:`\omega` then has the
damping ratio :math:`\zeta \omega / \omega_1`. The material damping
vanishes for motion without strain, but the highest modes of a fine cable
are overdamped by it, and their fast decay makes the explicit
integrators take very small steps: in the hose example, a damping ratio
of 0.02 makes the run 75 times slower. The example is therefore
undamped.

The mass, centre of mass and inertia of the body follow from the path,
the section and ``density``, so ``inertia`` and ``center_of_mass`` are
not used. The viewer draws the cable as a tube of the section's radius
around its line, with the ends of its elements as rings
(*Draw the elements' edges*) and the nodes of its root and of its frames
as points in their colors (*Draw the constrained nodes*)::

  build/shift/main/shift examples/flex/hose.json --image hose.png \
    --time 0.25 --view 90,10 --mesh-edges --constrained-nodes --no-floor

The deformation scale does not apply to a cable, whose deformation is
drawn as it is.

Beams (ANCF)
------------

.. figure:: ../images/flex/flex_strip.jpg
   :width: 60%
   :alt: a thin rubber strip clamped at one end, bent and twisted by a
         weight hung to one side of its free end

   ``examples/flex/strip.json``: a rubber strip, 0.5 m long, 30 mm wide
   and 3 mm thick, clamped level at its root (red, at the top) and falling
   under its weight and that of a weight hung 30 mm to the side of its
   free end (orange), which twists it; drawn at 0.3 s with the ends of its
   ten elements.

With ``"element": "beam"``, an ``ancf`` body is the thin (Bernoulli–Euler)
beam of P. G. Gruber, K. Nachbagauer, Y. Vetyukov and J. Gerstmayr ("A
novel director-based Bernoulli–Euler beam finite element in absolute nodal
coordinate formulation free of geometric singularities", *Mechanical
Sciences* 4:279–289, 2013). Each node has, besides the position and slope
of the cable, the angle :math:`\theta` of its section about the line, so
seven elastic coordinates; the line is the cubic of the cable, and the
angle varies linearly along each element. The beam stretches, bends about
both axes of its section and twists; its sections stay plane, rigid and
normal to the line, so it does not shear, which suits beams long compared
with their sections.

The section's axes :math:`(\underline{e}_1, \underline{e}_2,
\underline{e}_3)` at a point follow from the line and from a *director*
:math:`\underline{d}`, a direction across the line. With
:math:`\underline{e}_1 = \underline{r}_x / |\underline{r}_x|`,

.. math::

   \underline{b}_3 = \frac{\underline{d} - (\underline{d} \cdot
       \underline{e}_1)\, \underline{e}_1}{m}, \qquad
   \underline{b}_2 = \underline{b}_3 \times \underline{e}_1, \qquad
   \underline{e}_2 = \cos\theta\, \underline{b}_2 + \sin\theta\,
       \underline{b}_3, \qquad
   \underline{e}_3 = \cos\theta\, \underline{b}_3 - \sin\theta\,
       \underline{b}_2,

where :math:`m = |\underline{d} - (\underline{d} \cdot
\underline{e}_1)\, \underline{e}_1|`. The director of each node is fixed in
the body's reference frame: at the root it is ``section_up`` (by default
the reference frame's :math:`z`, or its :math:`y` where the path runs
along :math:`z`), made normal to the path, and at the other nodes it is
carried along the undeformed path by the smallest rotations between the
nodes' tangents; between nodes it is interpolated linearly. The width of
a rectangular section lies along :math:`\underline{e}_2` and its height
along :math:`\underline{e}_3`, which is the director's direction at rest.

The strains are the axial strain and the twist and curvatures, the
components of the Darboux vector :math:`\underline{k}`
(:math:`\underline{e}_i' = \underline{k} \times \underline{e}_i`) in the
section's axes, each less its undeformed value and per undeformed length
:math:`S`:

.. math::

   u = \frac{1}{2} \int_0^L \left( EA\, \varepsilon^2 + GJ\, \kappa_1^2
       + EI_2\, \kappa_2^2 + EI_3\, \kappa_3^2 \right) dS, \qquad
   \varepsilon = \frac{|\underline{r}_x| - |\underline{r}_{x0}|}
       {|\underline{r}_{x0}|},

with :math:`G = E / (2 (1 + \nu))` from ``poisson_ratio``, :math:`J` the
torsion constant of the section and :math:`I_2`, :math:`I_3` its second
moments of area about :math:`\underline{e}_2` and :math:`\underline{e}_3`.
In terms of the line, with :math:`\beta_i = \underline{r}_{xx} \cdot
\underline{b}_i / |\underline{r}_x|` and :math:`g = \underline{d} \cdot
\underline{e}_1`,

.. math::

   \kappa_1 = \theta_x - \frac{\underline{d}_x \cdot \underline{b}_2
       - g\, \beta_2}{m}, \qquad
   \kappa_2 = \sin\theta\, \beta_2 - \cos\theta\, \beta_3, \qquad
   \kappa_3 = \cos\theta\, \beta_2 + \sin\theta\, \beta_3,

each divided by :math:`|\underline{r}_{x0}|` and less its undeformed value
(the paper's equations 23 to 27). ``section`` gives ``radius`` (a solid
circle), or ``width`` and ``height`` (a solid rectangle, with
Saint-Venant's torsion constant :math:`J = \frac{a b^3}{3} (1 -
\frac{192}{\pi^5} \frac{b}{a} \sum_{n\ \mathrm{odd}} \tanh(n \pi a / 2b) /
n^5)`, :math:`a \ge b` its sides), or ``area``, ``second_moments``
:math:`[I_2, I_3]` and ``torsion_constant``.

The sections are rigid bodies that turn with the line, with the rotary
inertia :math:`\rho\, \mathrm{diag}(I_2 + I_3, I_2, I_3)` per length in
their own axes. A section turns relative to the reference frame at

.. math::

   \underline{\omega} = \Phi\, \dot{\underline{r}}_x + \dot{\theta}\,
       \underline{e}_1, \qquad
   \Phi\, \underline{x} = \frac{1}{|\underline{r}_x|} \left(
       \frac{g}{m} (\underline{b}_2 \cdot \underline{x})\,
       \underline{e}_1 - (\underline{b}_3 \cdot \underline{x})\,
       \underline{b}_2 + (\underline{b}_2 \cdot \underline{x})\,
       \underline{b}_3 \right),

which is not linear in the elastic coordinates, so the mass matrix of the
elastic coordinates changes with the deformation, and the solvers factor
it at every evaluation. A frame carried by a node turns with the node's
section. A clamped root fixes the root's slope and angle in the reference
frame.

The section's axes are not defined where the line turns onto the
director (:math:`m = 0`). Since the directors are fixed in the reference
frame, the beam reaches that state only by bending a quarter turn toward
the director relative to its root; the run then stops with a message
naming the element. ``section_up`` should therefore point where the beam
bends least: in the strip example it lies along the strip's width, so the
strip sags and swings toward its thin direction without reaching it.

The fastest motion of a beam is its stretching, as for a cable: the strip
example's highest frequency is 8655 rad/s, close to the hose's, and it runs
at about half the hose's speed, for the work of its turning sections. The
viewer draws the beam with its section (a rectangle or a circle) turned
with the section's axes, so the twist shows::

  build/shift/main/shift examples/flex/strip.json --image strip.png \
    --time 0.3 --view 60,20 --mesh-edges --constrained-nodes --no-floor

Shear-deformable beams (ANCF)
-----------------------------

With ``"element": "shear_beam"``, an ``ancf`` body is the shear-deformable
beam of K. Nachbagauer, P. Gruber and J. Gerstmayr ("Structural and
continuum mechanics approaches for a 3D shear deformable ANCF beam finite
element: application to static and linearized dynamic examples", *Journal
of Computational and Nonlinear Dynamics* 8:021004, 2013), with the strain
energy of O. A. Bauchau, S. Han, A. Mikkola, M. K. Matikainen and P.
Gruber ("Experimental validation of flexible multibody dynamics beam
formulations", *Multibody System Dynamics* 34:373–389, 2015, sect.
2.3.3). Each of the ``element_count`` elements has three nodes, at its
ends and in its middle, and each node has the position
:math:`\underline{r}` and the two slopes across the section,
:math:`\underline{r}_2` and :math:`\underline{r}_3`, so nine elastic
coordinates. All three are interpolated along the element by the
quadratic Lagrange polynomials of its nodes: with :math:`s = 2 \xi - 1`
and :math:`\xi` from 0 to 1 along the element,

.. math::

   \underline{r}(\xi) = \sum_{c=1}^{3} n_c(\xi)\, \underline{r}_c, \qquad
   n_1 = \frac{s (s - 1)}{2}, \qquad n_2 = 1 - s^2, \qquad
   n_3 = \frac{s (s + 1)}{2},

and alike :math:`\underline{r}_2(\xi)` and :math:`\underline{r}_3(\xi)`.
The sections stay plane but are not held normal to the line, so the beam
stretches, shears in both directions across its section, bends about
both axes and twists, which suits beams short or thick compared with
their sections; the thin beam of `Beams (ANCF)`_ is the cheaper choice
for slender ones.

The section's axes follow from its two slopes:

.. math::

   \underline{e}_1 = \frac{\underline{r}_2 \times \underline{r}_3}
       {|\underline{r}_2 \times \underline{r}_3|}, \qquad
   \underline{e}_2 = \frac{\underline{r}_2}{|\underline{r}_2|}, \qquad
   \underline{e}_3 = \underline{e}_1 \times \underline{e}_2.

The paper gives :math:`\underline{e}_3 = \underline{r}_3 \times
\underline{e}_1`, which is :math:`-\underline{e}_2` scaled; the
expression above is the right-handed third axis. The strains are
Simo's: the components of the line's slope :math:`\underline{r}_x` and
of the Darboux vector in the section's axes,

.. math::

   \gamma_i = \underline{e}_i \cdot \underline{r}_x, \qquad
   \kappa_1 = \underline{e}_3 \cdot \underline{e}_2', \qquad
   \kappa_2 = \underline{e}_1 \cdot \underline{e}_3', \qquad
   \kappa_3 = \underline{e}_2 \cdot \underline{e}_1',

each less its undeformed value and per undeformed length
(:math:`|\underline{r}_{x0}|`), with the energy

.. math::

   u = \frac{1}{2} \int_0^L \left( EA\, \gamma_1^2 + k_2 GA\, \gamma_2^2
       + k_3 GA\, \gamma_3^2 + GJ\, \kappa_1^2 + EI_2\, \kappa_2^2
       + EI_3\, \kappa_3^2 \right) dS
     + \frac{1}{2} \int_0^L \left( EA\, (\varepsilon_{22}^2 +
       \varepsilon_{33}^2) + 2 GA\, \varepsilon_{23}^2 \right) dS,
   \qquad
   \varepsilon_{ab} = \frac{\underline{r}_a \cdot \underline{r}_b -
       \underline{r}_{a0} \cdot \underline{r}_{b0}}{2}.

The second integral, the energy of the section's own deformation, keeps
:math:`\underline{r}_2` and :math:`\underline{r}_3` of their undeformed
lengths and normal to each other (the paper's equations 22 to 25). The
first integral is taken at two Gauss points per element and the second at
the three nodes (Lobatto's rule), which keeps the quadratic element free
of shear locking: the tip of a cantilever under a load :math:`P` deflects
by Timoshenko's :math:`P L^3 / 3 EI + P L / k GA` with one element.
``section`` gives the section as for the beam, and ``shear_coefficients``
:math:`[k_2, k_3]` the shear stiffnesses along :math:`\underline{e}_2` and
:math:`\underline{e}_3`; by default they are G. R. Cowper's ("The shear
coefficient in Timoshenko's beam theory", *Journal of Applied Mechanics*
33:335–340, 1966), :math:`6 (1 + \nu) / (7 + 6 \nu)` for the circle and
:math:`10 (1 + \nu) / (12 + 11 \nu)` for the rectangle. A section given
by its ``area`` needs them.

At rest :math:`\underline{r}_3` is the director of `Beams (ANCF)`_ (from
``section_up``) and :math:`\underline{r}_2 = \underline{r}_3 \times
\underline{e}_1`, both of unit length, so the width of a rectangular
section lies along :math:`\underline{e}_2` and its height along
:math:`\underline{e}_3`. The beam's points are the axis and four points
across each section at :math:`(\pm \sqrt{I_3 / A}, \pm \sqrt{I_2 / A})`,
at three Gauss points per element, which carry its mass and the second
moments of its sections exactly. Every point moves linearly with the
elastic coordinates, so the mass matrix of the elastic coordinates is
constant, as for the cable. A frame carried by a node turns with the
node's section axes. A clamped root fixes the root's two slopes; an
unclamped one lets them stretch along their directions.

The fastest motions of the shear-deformable beam are its stretching and
the deformation of its sections, which limit the steps of an explicit
integrator; ``hht`` (see `Implicit integration of ANCF bodies`_) is not
limited by them. The viewer draws it with its section, as for the beam.

.. figure:: ../images/flex/flex_lateral_buckling.jpg
   :width: 60%
   :alt: a thin aluminium beam pushed up at its tip by a crank and link,
         buckled sideways and twisted

   ``examples/flex/benchmarks/lateral_buckling.json``: an aluminium beam,
   1 m long, 10 mm wide and 100 mm high, clamped at its root and pushed up
   at its tip through a link by a crank (below); drawn at 0.17 s, buckled
   sideways and twisted, with the ends of its eight elements.

``examples/flex/benchmarks`` holds the four benchmark problems of O. A.
Bauchau, P. Betsch, A. Cardona, J. Gerstmayr, B. Jonker, P. Masarati and
V. Sonneville ("Validation of flexible multibody dynamics beam formulations
using benchmark problems", *Multibody System Dynamics* 37:29–48, 2016),
with the shear-deformable beam. Against the means of the paper's eight
codes:

.. list-table::
   :header-rows: 1

   * - Problem
     - Quantity
     - Shift
     - Paper
   * - Princeton beam
     - largest tip twist at :math:`P_3` (rad)
     - 0.06185
     - 0.06177
   * - Four-bar mechanism
     - largest rotation at D (rad)
     - 1.5797
     - 1.579
   * - Four-bar mechanism
     - least axial force in bar 1 (N)
     - -5945
     - -5966
   * - Lateral buckling
     - peak angular velocity near 0.25 s (rad/s)
     - 32.95
     - -27.11
   * - Rotating shaft
     - first bending frequency (rad/s)
     - 56.72
     - 56.7

The four-bar's force is with four times the model's elements (-5885 N with
the model's). The buckling peak lasts about 5 ms and depends on the
sampling and numerical damping of the integrators (the codes vary by
6.6 %); Shift's is the same with 16 elements and with a hundredth of the
integration tolerances, and its sign follows Shift's axes (:math:`z`
down). ``examples/flex/benchmarks/readme.rst`` gives the details, and
``test/test_beam_benchmarks.cc`` runs them. Shift has no prescribed joint
motion, so a ``pid`` controller on a ``schedule`` drives the prescribed
joints.

Contact along cables and beams (ANCF)
-------------------------------------

A cable, a beam or a shear-deformable beam touches the terrain and the
collision geometry of rigid bodies through the force module
:doc:`cable_contact <../force-modules/cable-contact>`: a hose on the
ground, a rope over a pipe or a sheave, a belt on a pulley. Points on the
axis of each element (``samples`` of them, 4 by default) are the centres of
spheres of the section's radius. Each sphere is tested against the terrain
under it and against the geometry of the bodies listed in ``bodies``, and
its force follows the same law as an ANCF tire's contact, with the
stiffness and damping given per length of cable, so that the contact does
not change with the number of elements:

.. math::

   f_n = \frac{l}{n} \left(k \delta + c \dot\delta\right) \ge 0,

with :math:`l` the length of an element, :math:`n` the samples and
:math:`\delta` the depth of the sphere. The force acts on the cable at the
point of its axis, through the cable's elastic coordinates and its
reference frame, and the opposite force acts on the body along the same
line.

.. figure:: ../images/flex/flex_rope.jpg
   :width: 60%
   :alt: a rope draped over a horizontal pipe, its ends resting on the
         ground

   ``examples/flex/rope_over_pipe.json``: a damped rubber rope in contact
   with a pipe and the ground, with friction.

Shells (ANCF)
-------------

.. figure:: ../images/flex/flex_sheet.jpg
   :width: 60%
   :alt: a thin rubber sheet clamped along one edge, curled under its
         weight

   ``examples/flex/sheet.json``: a rubber sheet, 0.3 m by 0.2 m and 3 mm
   thick, clamped level along its edge at :math:`x = 0` (red) and falling
   under its weight; drawn at 0.4 s, curled under itself, with the edges of
   its six by four elements.

With ``"element": "shell"``, an ``ancf`` body is a thin (Kirchhoff–Love)
shell of thickness :math:`t` (``thickness``), after O. Dmitrochenko and
D. Pogorelov ("Generalization of plate finite elements for absolute nodal
coordinate formulation", *Multibody System Dynamics* 10:17–43, 2003). Its
mid-surface is a grid of ``element_counts`` :math:`[n_x, n_y]` elements
over the material coordinates :math:`(x, y)` of a rectangle of ``size``
:math:`[a, b]`. Each node of the grid has the position
:math:`\underline{r}`, the two slopes :math:`\underline{r}_x` and
:math:`\underline{r}_y`, and their cross derivative
:math:`\underline{r}_{xy}`, twelve coordinates, interpolated in each
element by the products of the cable's cubic Hermite polynomials in
:math:`x` and in :math:`y` (the rectangle of Bogner, Fox and Schmit), so
that the surface and its slopes are continuous across the elements. The
elastic coordinates are lengths: the changes of :math:`\underline{r}`,
:math:`h_x \underline{r}_x`, :math:`h_y \underline{r}_y` and
:math:`h_x h_y \underline{r}_{xy}`, with :math:`h_x = a / n_x` and
:math:`h_y = b / n_y` the sides of an element, so that they are of one
scale.

The shell stretches, shears in its plane and bends; its normals stay
straight and normal to the mid-surface, so it does not shear across its
thickness, which suits shells thin compared with their extent. With
:math:`\underline{a}_1 = \underline{r}_x`, :math:`\underline{a}_2 =
\underline{r}_y` and the normal :math:`\underline{n} = \underline{a}_1
\times \underline{a}_2 / |\underline{a}_1 \times \underline{a}_2|`, the
membrane strains and the changes of curvature are

.. math::

   \varepsilon_{\alpha\beta} = \frac{1}{2} \left( \underline{a}_\alpha
       \cdot \underline{a}_\beta - A_{\alpha\beta} \right), \qquad
   \kappa_{\alpha\beta} = \underline{n} \cdot
       \underline{r}_{\alpha\beta} - B_{\alpha\beta},

with :math:`A_{\alpha\beta}` and :math:`B_{\alpha\beta}` their values at
rest, and the strain energy is that of plane stress,

.. math::

   u = \frac{1}{2} \int_A \left( \frac{E t}{1 - \nu^2}\,
       \Psi(\varepsilon) + \frac{E t^3}{12 (1 - \nu^2)}\, \Psi(\kappa)
       \right) dA, \qquad
   \Psi(X) = \nu\, (\mathrm{tr}\, \hat{X})^2 + (1 - \nu)\,
       \mathrm{tr}(\hat{X} \hat{X}), \qquad \hat{X} = A^{-1} X,

integrated by five by five Gauss points in each element. The inverse of
the metric :math:`A` refers the strains to the undeformed surface, so that
a curved surface at rest is free of stress. The strains are exact for any
rotation; the energy is that of a linear material and holds for small
strains, as for the cable.

The mass is consistent (four by four Gauss points per element) and
constant, and the rotary inertia of the thickness, :math:`\rho t^3 / 12`
per area about the axes in the surface, is fixed in the reference frame.
A frame carried by a node turns with the node's axes,
:math:`\underline{e}_1 = \underline{a}_1 / |\underline{a}_1|`,
:math:`\underline{e}_3 = \underline{n}` and :math:`\underline{e}_2 =
\underline{e}_3 \times \underline{e}_1`. Node :math:`(i, j)`, :math:`i`
along :math:`x` and :math:`j` along :math:`y`, is node :math:`i (n_y + 1)
+ j` of ``attachments`` (:math:`i n_y + j` on a closed cylinder).

The reference frame is at the *root*, the node nearest the body's
origin. A clamped root (``clamped_root``, the default) fixes its position
and its two slopes in the reference frame; otherwise :math:`\underline{r}_x`
stretches along its direction and :math:`\underline{r}_y` moves in the
undeformed tangent plane. ``clamped_edge`` (``x0``, ``x1``, ``y0`` or
``y1``) fixes every coordinate of the nodes along an edge, which must hold
the root: a plate clamped along a side.

The undeformed mid-surface is the rectangle from the body's origin in its
:math:`x`-:math:`y` plane or, with ``"surface": {"cylinder": R}``, the
rectangle wrapped around a cylinder of radius :math:`R` about the body's
:math:`x` axis through :math:`(0, 0, -R)`, its :math:`y` along the
circumference:

.. math::

   \underline{r}(x, y) = \left( x,\ R \sin\frac{y}{R},\
       -R \left( 1 - \cos\frac{y}{R} \right) \right).

A ``size`` whose :math:`b` is the circumference :math:`2 \pi R` closes the
cylinder into a tube: its last row of nodes is its first.

*Shift* tests the shell against the thin plate: a plate clamped along one
side bends under edge loads as the beam of its width does, and its lowest
frequency is the beam's to :math:`10^{-4}`; a moment
:math:`M = 2 \pi D b / a` (:math:`D = E t^3 / 12` without the Poisson
effect) on its free edge rolls it into a cylinder whose free edge meets
the exact position to :math:`2 \cdot 10^{-3}\, a` with eight elements and
:math:`10^{-4}\, a` with sixteen; and the three solvers agree, with the
energy of an undamped swinging shell conserved.

The fastest motion of a shell is the stretching of its elements in their
plane: the sheet example's highest frequency is 17,940 rad/s. Kelvin–Voigt
damping (``damping_ratio``) is that of the cable. Each elastic
coordinate of a shell couples in the mass matrix only with those of the
elements around its node; see `Large flexible bodies`_ for how the solvers
store and factor so few entries. The viewer draws the shell's two faces, half its thickness either side of the
mid-surface, with the edges of its elements and its held and frame nodes::

  build/shift/main/shift examples/flex/sheet.json --image sheet.png \
    --time 0.4 --view 60,25 --mesh-edges --constrained-nodes --no-floor

Layered shells (ANCF)
---------------------

With ``"element": "layered_shell"``, an ``ancf`` body is a shell that
shears across its thickness, made of layers of orthotropic material, after
H. Yamashita, A. I. Valkeapää, P. Jayakumar and H. Sugiyama ("Continuum
mechanics based bilinear shear deformable shell element using absolute
nodal coordinate formulation", *Journal of Computational and Nonlinear
Dynamics* 10(5):051012, 2015), the element of the published ANCF tires.
Its grid, ``size``, ``element_counts``, ``surface``, ``clamped_edge`` and
node numbering are those of the thin shell (`Shells (ANCF)`_). Each node
has the position :math:`\underline{r}` of the mid-surface and the
transverse slope :math:`\underline{r}_z`, six coordinates, at rest the unit
normal :math:`\underline{r}_x \times \underline{r}_y`. Element :math:`k`
interpolates them bilinearly, with :math:`z` the distance from the
mid-surface through the thickness:

.. math::

   \underline{r}(\xi, \eta, z) = \sum_{c=1}^{4} S_c(\xi, \eta) \left(
       \underline{r}_c + z\, \underline{r}_{z,c} \right), \qquad
   S_c = \tfrac{1}{4} (1 + \xi_c \xi)(1 + \eta_c \eta),

:math:`\xi = 2x / h_x - 1` and :math:`\eta = 2y / h_y - 1` across the
element. The elastic coordinates are the changes of :math:`\underline{r}`
and of :math:`t\, \underline{r}_z`, lengths of one scale.

The strains are those of the solid the field describes: the Green strains
of its gradient :math:`J = [\underline{r}_x\ \underline{r}_y\
\underline{r}_z]` in the coordinates :math:`(x, y, z)`,
:math:`\tilde{\varepsilon}_{xx} = \frac{1}{2}(\underline{r}_x \cdot
\underline{r}_x - \underline{R}_x \cdot \underline{R}_x)` and the like
(capitals at rest), transformed to the axes of the layer,

.. math::

   \underline{\varepsilon} = T\, \tilde{\underline{\varepsilon}} +
       G\, \underline{\alpha}, \qquad
   \varepsilon_{ij} = \sum_{a, b} \tilde{E}_{ab}\, (\underline{A}_i \cdot
       \underline{G}^a)(\underline{A}_j \cdot \underline{G}^b),

with :math:`\underline{G}^a` the rows of :math:`J_0^{-1}` at rest and
:math:`\underline{A}_1`, :math:`\underline{A}_2` the layer's fibre and
cross-fibre directions in the surface, turned by the layer's ``angle`` from
:math:`\underline{R}_x`, and :math:`\underline{A}_3` its normal. Two
devices keep the low-order element from locking. The assumed natural
strains (ANS) take the transverse normal strain :math:`\tilde{\varepsilon}_{zz}`
from its values at the four corners, interpolated bilinearly, and the
transverse shears :math:`\tilde{\varepsilon}_{xz}` and
:math:`\tilde{\varepsilon}_{yz}` from their values at the middles of the
edges :math:`\eta = \pm 1` and :math:`\xi = \pm 1`, interpolated linearly
across, so that the element bends without shear. The enhanced assumed
strains (EAS) add five internal parameters :math:`\underline{\alpha}` per
layer, :math:`G = T_0 M(\xi, \eta, \zeta) \det J_{0C} / \det J_0` with
:math:`M` putting :math:`\xi` on :math:`\varepsilon_{xx}`, :math:`\eta` on
:math:`\varepsilon_{yy}`, :math:`\xi` and :math:`\eta` on
:math:`\varepsilon_{xy}` and :math:`\zeta = 2z / t` on
:math:`\varepsilon_{zz}` (:math:`T_0` and :math:`J_{0C}` at the element's
centre). The parameters minimize the strain energy, which is quadratic in
them,

.. math::

   u = \sum_\text{layers} \left( \frac{1}{2} \int \underline{\varepsilon}^T
       C\, \underline{\varepsilon}\, dV \right), \qquad
   \underline{\alpha} = -K_\alpha^{-1} \underline{h}, \quad
   K_\alpha = \int G^T C G\, dV, \quad
   \underline{h} = \int G^T C\, T \tilde{\underline{\varepsilon}}\, dV,

so *Shift* solves for them directly at every evaluation, with
:math:`K_\alpha^{-1}` computed once per element and layer, rather than
iterating; the elastic forces are the gradient of the energy so condensed.
:math:`C` is the elasticity of the layer's orthotropic material in its
axes, from ``youngs_moduli`` :math:`[E_1, E_2, E_3]`, ``poisson_ratios``
:math:`[\nu_{12}, \nu_{13}, \nu_{23}]` and ``shear_moduli``
:math:`[G_{12}, G_{13}, G_{23}]`. Each layer is integrated by two by two
Gauss points over the element and two through its thickness.

``layers`` lists the layers from the side opposite the normal
:math:`\underline{r}_x \times \underline{r}_y` to the side of it (on a
cylinder, from the inside out), each with its ``thickness``,
``density``, moduli and ``angle``; the shell's thickness is their sum.
Without ``layers``, the shell is one isotropic layer of ``thickness``,
``density``, ``youngs_modulus`` and ``poisson_ratio``. The mass is
consistent and constant, integrated exactly by the same points, which
include the inertia of the thickness; a node frame turns with
:math:`\underline{e}_3 = \underline{r}_z / |\underline{r}_z|` and
:math:`\underline{e}_1` along the edge to the next node along :math:`x`
(the previous one on the edge :math:`x = a`), made normal to
:math:`\underline{e}_3`. A clamped root fixes :math:`\underline{r}` and
:math:`\underline{r}_z` of the root, or with ``"clamped_root": false``
lets :math:`\underline{r}_z` stretch along its direction. A node has no
rotation about the normal of its own, so without a ``clamped_edge`` the
root's neighbour along :math:`x` keeps the edge between the two in the
plane of the edge and the root's normal, which holds the shell's turn
about that normal.

*Shift* tests the layered shell as it does the thin one: the elastic
forces are the gradient of the condensed energy for flat and curved, open
and closed shells of one and two layers; a plate clamped along a side
bends under a moment on its free edge exactly as the beam does, for any
number of elements, and so does a sandwich of stiff faces on a soft core,
with :math:`EI = \sum E_l I_l`; under a load on its free edge it deflects
by the beam's :math:`P a^3 / 3EI + P a / G b t` less :math:`P a^3 / 12 EI
n_x^2` exactly (no shear correction: the transverse shear is constant
through the thickness); a layer whose fibres are turned a quarter turn has
the stiffness of the layer with :math:`E_1` and :math:`E_2` exchanged; the
rest inertia is the plate's, the thickness included; and the three solvers
agree, with the energy of an undamped swinging shell conserved.

The thickness and the transverse shear give the layered shell modes far
faster than the thin shell's. The fastest is the stretch of
:math:`\underline{r}_z`, of mass :math:`\rho t^3 / 12` and stiffness
:math:`C_{33} t` per area, at :math:`\sqrt{12}\, c / t`, with :math:`c =
\sqrt{C_{33} / \rho}` and :math:`C_{33}` the elasticity across the
thickness (:math:`E (1 - \nu) / ((1 + \nu)(1 - 2\nu))` for one material):
the rubber sheet above as a layered shell, 3 mm thick, has its fastest mode
at :math:`1.48 \cdot 10^5` rad/s, 8.2 times the thin shell's. The
variable-step explicit integrators take steps to suit, so the layered shell
runs slowly with them; for a thin sheet of one material the thin shell is
the faster model. The viewer draws its two faces at
:math:`\pm t / 2` along the interpolated :math:`\underline{r}_z`.

Bicubic layered shells (ANCF)
-----------------------------

With ``"interpolation": "bicubic"``, a layered shell's mid-surface is the
thin shell's bicubic Hermite surface (`Shells (ANCF)`_), smooth across the
elements, and the shear and the stretch through the thickness come from a
director of its own. Each node has :math:`\underline{r}`,
:math:`\underline{r}_x`, :math:`\underline{r}_y`, :math:`\underline{r}_{xy}`
and the director :math:`\underline{d}`, at rest the unit normal, fifteen
coordinates; a material point is at

.. math::

   \underline{p}(x, y, z) = \underline{r}(x, y) + z\, \underline{d}(x, y),
   \qquad \underline{d}(x, y) = \sum_{c=1}^{4} S_c(\xi, \eta)\,
       \underline{d}_c,

:math:`\underline{r}` bicubic and :math:`\underline{d}` bilinear. The point
is linear in the coordinates, so the mass matrix is constant, integrated by
four by four by two Gauss points per element and layer. The strains are
those of a first-order shear-deformable shell in hierarchic form, after B.
Oesterle, R. Sachse, E. Ramm and M. Bischoff ("Hierarchic isogeometric
large rotation shell elements including linearized transverse shear
parametrization", *Computer Methods in Applied Mechanics and Engineering*
321:383–405, 2017) and R. Echter, B. Oesterle and M. Bischoff ("A
hierarchic family of isogeometric shell finite elements", *Computer
Methods in Applied Mechanics and Engineering* 254:170–180, 2013). With
:math:`\underline{n}` the unit normal of the bicubic surface,
:math:`\underline{n}_c` that of node :math:`c`, and the shear difference

.. math::

   \underline{w} = \sum_{c=1}^{4} S_c \left( \underline{d}_c -
       \underline{n}_c \right),

the in-plane Green strain at :math:`z` is
:math:`E_{\alpha\beta}(z) = \varepsilon_{\alpha\beta} + z\,
\chi_{\alpha\beta}`, with

.. math::

   \varepsilon_{\alpha\beta} = \tfrac{1}{2} \left( \underline{a}_\alpha
       \cdot \underline{a}_\beta - A_{\alpha\beta} \right), \qquad
   \chi_{\alpha\beta} = -\left( \underline{n} \cdot
       \underline{r}_{,\alpha\beta} - B_{\alpha\beta} \right) +
       \tfrac{1}{2} \left( \underline{a}_\alpha \cdot
       \underline{w}_{,\beta} + \underline{a}_\beta \cdot
       \underline{w}_{,\alpha} \right),

:math:`\underline{a}_\alpha = \underline{r}_{,\alpha}` and capitals at
rest: the bending is the curvature of the bicubic surface, which a bending
without shear (:math:`\underline{d}_c = \underline{n}_c`) leaves as it is.
The transverse shears and the stretch through the thickness are
interpolated bilinearly from their values at the nodes (assumed strains),

.. math::

   \gamma_\alpha = \sum_{c=1}^{4} S_c \left( \underline{r}_{,\alpha c}
       \cdot \underline{d}_c - \underline{R}_{,\alpha c} \cdot
       \underline{D}_c \right), \qquad
   \varepsilon_{33} = \sum_{c=1}^{4} S_c\, \tfrac{1}{2} \left(
       \underline{d}_c \cdot \underline{d}_c - 1 \right),

so that a bending without shear has no shear energy and the element does
not lock in shear. The membrane strains are assumed strains after the
MITC16 element of M. L. Bucalem and K. J. Bathe ("Higher-order MITC
general shell elements", *International Journal for Numerical Methods in
Engineering* 36:3729–3754, 1993): :math:`\varepsilon_{11}` is evaluated at
the three by four Gauss points of the element (three along :math:`x`),
:math:`\varepsilon_{22}` at the four by three, :math:`\varepsilon_{12}` at
the three by three, and each is interpolated by the Lagrange polynomials
through its points,

.. math::

   \bar{\varepsilon}_{11}(\xi, \eta) = \sum_{i=1}^{3} \sum_{j=1}^{4}
       l^{(3)}_i(\xi)\, l^{(4)}_j(\eta)\, \varepsilon_{11}(\xi_i, \eta_j),

and the like, which relaxes the membrane locking of curved elements with
no deformation that escapes the strains. Each layer is in plane stress,
:math:`\bar{Q} = C_{pp} - C_{p3} C_{3p} / C_{33}` (in-plane rows
:math:`p`), which spares the Poisson thickness locking; the shears take its
transverse shear moduli and the stretch :math:`1 / (C^{-1})_{33}`. The
layers are integrated through the thickness at each of the four by four
in-plane Gauss points into the stiffnesses of the membrane, the coupling
and the bending,

.. math::

   A = \sum_l \int \bar{Q}_l\, dz, \qquad B = \sum_l \int z\, \bar{Q}_l\,
       dz, \qquad D = \sum_l \int z^2\, \bar{Q}_l\, dz,

and those of the shear and the stretch, each layer's axes transformed to
the natural strains by the basis :math:`\underline{a}_\alpha + z\,
\underline{n}_{,\alpha}` at two Gauss points through it, so that the cost
per point does not grow with the layers. The elastic forces are the
gradient of the energy, and the damping is Kelvin–Voigt, as for the
bilinear element.

A clamped edge holds its nodes' :math:`\underline{r}`, the slope along the
edge, :math:`\underline{r}_{xy}` and :math:`\underline{d}`, and leaves the
slope across it free: the shear holds the turn of the edge, as on the
bilinear element. With :math:`\underline{r}_{xy}` free, the slope between
the nodes could turn where the nodal shear does not see it. A clamped root
holds all but :math:`\underline{r}_{xy}`. The outer surface, the mass and
the contact use :math:`\underline{d}`, which inside an element is shorter
than unit length (by up to :math:`1 - \cos(\Delta\theta / 2)` between
normals :math:`\Delta\theta` apart) and so thins the shell slightly; the
strains use :math:`\underline{n}`. The viewer draws the bicubic surface
itself.

*Shift* tests the bicubic element as it does the bilinear one
(:source:`test/test_ancf_bicubic_shell.cc`): the elastic forces are the
gradient of the energy and the stiffness at rest its Hessian, for flat and
curved, open and closed shells of one and two layers; the rest inertia is
the plate's; a plate clamped along a side deflects under a load on its
free edge by exactly :math:`P a^3 / 3EI + P a / \sum_l G_l b t_l` for any
number of elements (the cubic mid-surface bends exactly and the shear is
constant), and a sandwich of stiff faces and a soft core by its own
:math:`EI` and shear stiffness; the node frames' kinematics match their
differences; and the three solvers agree. A thin ring (:math:`t / R =
0.01`) pinched across a diameter closes by 0.83, 0.95 and 0.996 of the
thin ring's :math:`(P R^3 / EI)(\pi / 4 - 2 / \pi)` on 8, 16 and 32
elements around (0.70 on 8 with the membrane strains integrated in full).
The bilinear element closes the same ring by 0.957, 0.989 and 0.997 on
20, 40 and 80 elements, about as many coordinates: per coordinate, on a
problem of pure bending, the bicubic element is not the more accurate.
Its gains are the smooth surface, the bending of the surface's curvature
and, on a tire, the convergence across the profile (`ANCF tires`_).

ANCF tires
----------

A layered shell makes the carcass of a tire, as in the ANCF tires of H.
Yamashita, H. Sugiyama, P. Jayakumar and co-authors (University of Iowa,
2015 to 2018, in the *Journal of Computational and Nonlinear Dynamics* and
the ASME IDETC) and in Project Chrono's ``ChANCFTire``. Three keys of
the ``ancf`` body shape it:

* ``"surface": {"revolved": {"rim_radius": R, "profile": [[r, y], ...]}}``
  revolves a profile from one bead to the other about the body's
  :math:`y` axis, the axis of the wheel: :math:`r` is the radial offset
  from :math:`R` and :math:`y` the axial position. The profile is
  interpolated by a natural cubic spline in its chord length; the grid's
  :math:`x` runs along it, its nodes at equal arc lengths, and its
  :math:`y` around the axis, closed. Node :math:`(i, j)` is at

  .. math::

     \underline{r}_{ij} = \left( -s\rho_i \sin\phi_j,\ y_i,\
         \rho_i \cos\phi_j \right), \qquad
     \phi_j = \frac{2\pi j}{n_y},

  with :math:`\rho_i = R + r` and :math:`y_i` the spline at arc length
  :math:`i\, \ell / n_x` (:math:`\ell` the profile's length), and
  :math:`s = \pm 1` the sense around the axis that puts
  :math:`\underline{r}_x \times \underline{r}_y` out of the tire: the
  sign of the last point's :math:`y` less the first's. A revolved surface
  has no ``size``.
* ``"regions": [{"elements": n, "layers": [...]}, ...]`` divides the grid
  into bands across :math:`x`, from the first bead, each of ``elements``
  elements and its own ``layers`` (in place of the body's ``layers``),
  centred on the mid-surface: the bead, the sidewall and the tread, with
  their plies. The elements of a band take its layers and thickness.
* ``"clamped_edge": "x"`` holds both edges :math:`x = 0` and :math:`x =
  a`, the beads on the rim, in :math:`\underline{r}` and
  :math:`\underline{r}_z`; the body's reference frame, which the rim
  carries, is at the root, the node of a bead nearest it.

The bilinear layered shell's element surfaces meet at a crease, and on a
coarse mesh they show as facets. By default, the viewer draws a smooth surface through the nodes instead: the bicubic
surface of the uniform Catmull-Rom spline in :math:`x` and :math:`y`
through the deformed nodes' :math:`\underline{r}` (around a closed surface
the nodes wrap; past an open edge they are extended by the parabola
through the last three), with each
element's faces at :math:`\pm t / 2` along :math:`\underline{r}_z`,
interpolated in the same way. The surface is :math:`C^1` and passes
through the nodes; between them it differs from the elements by at most
the sag of their chords. It changes the drawing only, not the model. View >
Flexible bodies: shell facets, or the ``--image`` option
``--shell-facets``, draws the elements as they are. A bicubic carcass
(``"interpolation": "bicubic"``) is smooth in the model itself, and the
viewer draws its surface.

The tire module of ``"tire_type": "ancf"`` (see
:doc:`../force-modules/tire`) inflates the carcass by a follower pressure on
its mid-surface and presses its nodes on the ground. The pressure's
generalized forces are those of :math:`p` along :math:`\underline{r}_x
\times \underline{r}_y`,

.. math::

   \underline{Q} = p \sum_k \int_{-1}^{1}\!\int_{-1}^{1} S_c\,
       \left( \underline{r}_\xi \times \underline{r}_\eta \right) d\xi\,
       d\eta \quad \text{at the position of each corner } c,

integrated exactly by two by two Gauss points, the integrand being of
degree two in each of :math:`\xi` and :math:`\eta`. With the beads held,
they are the gradient of :math:`p\,V`, with

.. math::

   V(\underline{\eta}) = \frac{1}{3} \sum_k \int_{-1}^{1}\!\int_{-1}^{1}
       \underline{r} \cdot \left( \underline{r}_\xi \times
       \underline{r}_\eta \right) d\xi\, d\eta

the volume of the air between the carcass and the rim, less the constant
:math:`\frac{4}{3}\pi R^2 w` of the rim's cylinder between beads
:math:`w` apart (``body::Ancf::PressureVolume``), so that the pressure does
the work :math:`p\, \Delta V`.

:source:`examples/ancf_tire/ancf_tire.json` is the HMMWV's tire on its
rim, after Chrono's ``HMMWV_ANCFTire`` (BSD-3 licence): its 71-point
profile on a rim of radius 0.2683 m, the carcass 0.199 m deep and 0.30 m
wide; 16 elements across, in bands of 1 (bead), 3 (sidewall) and 4
(tread) a side, and 60 around, 5400 elastic coordinates. The plies, from
the inside out:

.. list-table::
   :header-rows: 1

   * - Band
     - Layers (thickness, mm)
   * - bead
     - cord 0.5, rubber 5, cord 0.5
   * - sidewall
     - cord 0.5, rubber 0.1, cord 0.5
   * - tread
     - cord 0.5, steel belts 0.3 at :math:`\mp 70°` and :math:`\pm 70°`,
       rubber 12

Cord is :math:`E = (7.56\ \text{GPa}, 47.4\ \text{MPa}, 47.4\ \text{MPa})`,
:math:`\rho = 1000` kg/m³; steel :math:`(180\ \text{GPa}, 47.4\
\text{MPa}, 47.4\ \text{MPa})`, 2639 kg/m³; rubber 47.4 MPa, 1100 kg/m³;
all with :math:`\nu = 0.45` and :math:`G = 16.3` MPa. The cords run along
the profile (``angle`` 0: Chrono's 90°, which it measures from the
circumference) and the belts at 20° to the circumference. The tread's 12
mm of rubber is the depth of a new light-truck tread (8 to 9.5 mm) and an
undertread of 2 to 3 mm, as one solid layer, so it is stiffer in bending
than a grooved tread. The carcass weighs 15.3 kg; its lowest mode at rest,
uninflated, is at 98 rad/s. It is inflated to 200 kPa and, with a load of 560 kg on its
axle and a rim of 30 kg, dropped from 5 mm onto flat ground at 5 m/s,
rolling.

.. figure:: ../images/flex/flex_tire.jpg
   :width: 60%
   :alt: the HMMWV tire's carcass of layered shell elements on its
         revolved profile

   ``examples/ancf_tire/ancf_tire.json``: the HMMWV's carcass, 16 by 60
   layered shell elements on its revolved profile

The example runs with ``hht`` and ``rnca`` (see `Implicit integration of
ANCF bodies`_). With the real moduli, the steel belts' membrane modes are
near :math:`4 \cdot 10^5` rad/s, and the Kelvin–Voigt damping of the
lowest mode (:math:`\beta = 10^{-3}` s) overdamps them to rates near
:math:`10^8` per second, which the explicit integrators follow with steps
near :math:`10^{-8}` s; ``hht`` takes steps of 20 to 60 µs in the fall
and of about 100 µs in contact. The test suite loads it and evaluates its state
derivatives once (at rest above the ground, inflated, the wheel falls at
:math:`g`). *Shift* tests the tire
on a soft half torus: the nodes lie on the revolved profile at equal arc
lengths with the normal out of the tire; each band has the mass of its
layers; the pressure's forces are the gradient of :math:`p\,V` and
:math:`V` is the volume of the half torus to the facets; a node's force
does the virtual work of its point; and pressed onto the ground, spinning,
the tire is pushed up and dragged against the spin, with the same state
derivatives from RNCA, ABA and DCA (:source:`test/test_ancf_tire.cc`).

Implicit integration of ANCF bodies
-----------------------------------

The Kelvin–Voigt damping and the fast modes of the elements (the thickness
stretch of the layered shell, the membrane modes of steel plies) make
explicit runs of ANCF bodies slow, and the implicit integrators ``hht`` and
``generalized_alpha`` (:ref:`model-file`) are made for them. Newton's method
needs the derivatives of the forces of the elastic coordinates
:math:`\underline{\eta}`, which every ANCF element provides: the
stiffness and damping

.. math::

   K_{ee} = -\frac{\partial \underline{f}_e}{\partial
   \underline{\eta}}, \qquad C_{ee} = -\frac{\partial
   \underline{f}_e}{\partial \dot{\underline{\eta}}}

of the elastic forces :math:`\underline{f}_e` are formed element by
element, by forward differences of the element's forces in each of its own
coordinates and rates, with steps :math:`h_j = \sqrt{\epsilon}\,
\max(1, |\eta_j|)` (:math:`\epsilon` the machine precision). An element
of :math:`m` coordinates costs :math:`2m` evaluations of its forces, and
the matrices have the sparse pattern of the mass matrix. The ANCF tire
(``"tire_type": "ancf"``) adds the derivatives of the pressure's forces
(by differences, element by element as well) and of the contact's forces
in closed form (see :doc:`../force-modules/tire`), so the iteration matrix of the tire has
no column formed by differences of the whole model.

``rnca`` condenses an ANCF body (see `Large flexible bodies`_) under the
implicit integrators too. The iteration matrix of the body's own
coordinates,

.. math::

   S_{ee} = M_{ee} + c\, C_{ee} + k\, K_{ee},

with :math:`c` and :math:`k` the integrator's factors of the velocity and
displacement derivatives, is factored in its envelope (as :math:`M_{ee}`,
but by an :math:`LU` factorization without pivoting, since the tangents of
the pressure and of friction are not symmetric and those of a body in
compression not positive definite). The body's coordinates are eliminated
from the iteration matrix by its Schur complement: the frame of the body,
and every body whose motion its forces depend on, takes the block
:math:`-V^T S_{ee}^{-1} W` from the couplings :math:`W` (the rows of
:math:`M_{be}` and of the tangents between the elastic coordinates and the
bodies) and :math:`V` (the columns), so the matrix factored with the rest
of the model keeps its size, and :math:`\Delta \ddot{\underline{\eta}}`
follows from the frame's correction after the solve.

``aba`` and ``dca`` solve for the accelerations without forming the mass
matrix :math:`M`, and their iteration matrix is that of the accelerations,
:math:`I + M^{-1}(c\, C + k\, K)`, which is dense: :math:`M^{-1}` has no
zero entries in the elastic coordinates of a body even where :math:`M` has
many. For a flexible body with nothing with mass and no body at its nodes,
they factor instead the same equations multiplied by :math:`M`,

.. math::

   (M + c\, C + k\, K)\, \Delta \ddot{\underline{q}} =
   M \underline{\rho},

with :math:`\underline{\rho}` the residual of the accelerations: the
body's block is :math:`S_{ee}`, factored as for ``rnca``, and the Schur
complement of the blocks, over the joints' coordinates and those of the
other flexible bodies, is dense. Its entries of :math:`M` and the product
:math:`M \underline{\rho}` follow from the equations of motion of the
bodies with the velocities zero, in one pass from the root of the tree to
its tips and one back. For the HMMWV tire, the three solvers take the same
steps with about the same time per step.

*Shift* tests the tangents of the cable, the beam, the thin shell and the
layered shells, bilinear and bicubic, against central differences of their
forces; the hose, strip and sheet examples run by ``hht`` with each solver
against ``ode113`` (:source:`test/test_ancf_implicit.cc`); the tire's
module tangents against differences of its generalized forces, the
condensed tire against the full system of ``rnca`` (the same residual and
the same solution of the iteration matrix), the iteration matrix of
``aba`` and ``dca`` by the carcass's block against their dense one and
against ``rnca``'s, and a short ``hht`` run of a tire pressed onto the
ground (:source:`test/test_ancf_tire.cc`); and, on a tree of two flexible
bodies, one with bodies at its nodes, the product with :math:`M` against
:math:`M^{-1}` (:source:`test/test_flex_body.cc`).
