An ANCF tire
============

``ancf_tire.json`` is the HMMWV's tire as a deformable body: its carcass is
an ``ancf`` body of layered shell elements (``"element": "layered_shell"``)
on a profile revolved about the wheel's axis
(``"surface": {"revolved": ...}``), both beads held on the rim
(``"clamped_edge": "x"``), in bands of bead, sidewall and tread with their
own plies (``"regions"``). A tire module of ``"tire_type": "ancf"`` inflates
it to 200 kPa and presses its nodes on the ground, with friction.

The profile, the plies' materials and the bands follow Project Chrono's
``HMMWV_ANCFTire`` (BSD-3 licence, Radu Serban), on a coarser mesh: 16
elements across (bead 1, sidewall 3 and tread 4 a side) and 60 around,
5400 elastic coordinates. The tread is 12 mm of rubber outside a cord ply
and two steel belts at 20° to the circumference, either way.

The wheel carries a load of 560 kg on its axle, which slides on a vertical
prismatic joint; a horizontal one moves it along at 5 m/s, and the rim
starts spinning at the rate of the unloaded tire rolling. It starts 5 mm
above flat ground.

With the real moduli the model is stiff: its fastest modes need explicit
steps near 1e-8 s, so it runs with the implicit integrator ``hht`` and the
``rnca`` solver, which condenses the carcass. The tire reaches the ground
after 32 ms of free fall; over the first 20 ms the bilinear carcass takes
408 steps (87 s in the release build) and the bicubic 196 (75 s), every
iteration matrix from the tangents. Started 0.5 mm above the ground, the
bicubic tire touches down at 8 ms and takes 399 steps over 40 ms, its load
on the ground rising to 5.2 kN. Most of a step is spent evaluating the
equations: the shell elements' forces and the solves of the carcass's
condensation. The test suite runs it for
its first three output intervals, 3 ms of the free fall, and
``AncfTire.HmmwvExample`` and ``AncfTire.HmmwvBicubicExample`` evaluate the
state derivatives once.
To render the carcass::

  build/shift/main/shift examples/ancf_tire/ancf_tire.json --image tire.png \
    --view 30,20 --mesh-edges

``ancf_tire_bicubic.json`` is the same tire with a bicubic carcass
(``"interpolation": "bicubic"``) on 16 by 30 elements, 6930 elastic
coordinates, its contact points sampled on a grid twice as fine as the
nodes (``"samples": 2``). The two meshes and finer ones compare, at rest
and linearly (the stiffness at rest, without the pressure's), as follows:

=================  ======  =========  ==========  ========  ======  =========
mesh               coords  mass (kg)  air (m^3)   lowest    growth  1 kN
                                                  (rad/s)   (mm)    (mm)
=================  ======  =========  ==========  ========  ======  =========
bilinear 16 x 60   5400    15.338     0.156218    98.29     0.404   1.911
bilinear 32 x 60   11160   15.650     0.157199    87.28     0.478   2.286
bilinear 64 x 60   22680   15.737     0.157442    85.39     0.486   2.364
bicubic 16 x 30    6930    15.537     0.157755    89.34     0.499   2.228
bicubic 16 x 60    13860   15.569     0.157755    89.23     0.499   2.254
bicubic 32 x 30    14130   15.694     0.157805    86.89     0.495   2.389
=================  ======  =========  ==========  ========  ======  =========

"growth" is the crown's outward displacement under the 200 kPa pressure's
forces at rest, "1 kN" the mean deflection of a patch a tenth of the
profile wide and a twentieth of the circumference long at the crown under
a 1 kN load. Refining the bilinear mesh around the axis (16 by 120) changes
none of them by more than 4 %; across the profile they converge slowly,
the 16 elements across stiffer by 15 % in the lowest frequency and 19 % in
the patch's deflection. The bicubic carcass on half as many elements
around is within 5 % of the finest meshes in all but the patch, and its
air volume within 0.04 %; its mass is short of the finest by 1.3 %, the
bilinear director thinning the shell inside the elements.

See "ANCF tires" in the flexible bodies documentation and "ANCF" in the
tire documentation.
