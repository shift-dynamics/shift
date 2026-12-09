Beam benchmarks (shear-deformable ANCF beam)
============================================

The four benchmark problems of O. A. Bauchau, P. Betsch, A. Cardona,
J. Gerstmayr, B. Jonker, P. Masarati and V. Sonneville ("Validation of
flexible multibody dynamics beam formulations using benchmark problems",
*Multibody System Dynamics* 37:29–48, 2016), each beam an ``ancf`` body
with ``"element": "shear_beam"``. The sections are those of the paper:
``width`` and ``height`` (or ``radius``, or ``area``, ``second_moments``
and ``torsion_constant`` for the shaft's tube) with the paper's shear
stiffnesses given by ``shear_coefficients`` (:math:`k = K / GA`). The
models use Shift's axes (:math:`z` down), so signs differ from the paper's
where its :math:`\bar{\imath}_3` is up.

Shift has no prescribed joint motion: a ``pid`` controller on a
``schedule`` drives each prescribed joint, and the tracking errors below
are its. The test file ``test/test_beam_benchmarks.cc`` runs each model
briefly; its ``DISABLED_`` tests run them in full and print the results::

  build-release/test/shift-test --gtest_also_run_disabled_tests \
    --gtest_filter='BeamBenchmarks.DISABLED_*'

``princeton_beam.json``
   The Princeton beam experiment: an aluminium strip 0.508 m long,
   3.2024 mm by 12.377 mm, clamped, eight elements, under a dead load at
   its tip at loading angles from 0 to 90 degrees. Solved statically by
   Newton's method with the tangent stiffness of the body. At
   :math:`P_1 = 4.448` N the tip deflects by 5.360 mm chordwise at 0 degrees
   (experiment 5.3594 mm) and 78.08 mm flapwise at 90 degrees (experiment
   77.635 mm). At :math:`P_3 = 13.345` N the largest tip twist is 0.06185
   rad, at 40 degrees; the mean of the paper's eight codes is 0.06177 rad
   (coefficient of variation 0.0076).

``four_bar.json``
   The four-bar mechanism: steel bars of 16 mm (bars 1 and 2) and 8 mm (bar
   3) square sections, of 2, 4 and 2 elements, the axis of the joint at C
   tilted by 5 degrees, the crank turned at 0.6 rad/s for 12 s, run with
   ``hht``. The largest rotation at D is 1.5797 rad (paper 1.579, coefficient
   of variation 0.0032). The least axial force at the middle of bar 1 is
   -5885 N, and -5932 N and -5945 N with twice and four times as many
   elements (paper -5966 N, coefficient of variation 0.0043). The crank
   follows its motion within 1.2e-4 rad.

``lateral_buckling.json``
   The lateral buckling of a thin beam: an aluminium beam 1 m long, 10 mm
   by 100 mm, clamped, eight elements, its tip pushed in its stiff plane
   through a link by a crank turned half a turn in 0.4 s, the link's plane
   and the ball joint at the tip 0.1 mm to the side. The beam buckles at
   about 0.14 s; the middle moves 45 mm sideways, as in the paper's figure
   13. The largest angular velocity of the middle about the beam's axis,
   at 0.246 s, is 32.95 rad/s in magnitude (32.84 with 16 elements, 31.75
   with the thin ``beam`` element, 33.44 with a hundredth of the
   integration tolerances); the paper's codes give -27.11 rad/s on average
   near 0.25 s (coefficient of variation 0.066). The peak lasts about
   5 ms, so the sampling and the numerical damping of an integrator change
   it; the time of the peak and the motion around it agree with the
   paper's figure 14.

``rotating_shaft.json``
   The stability of a rotating shaft: a steel tube 6 m long, eight
   elements, clamped by the driven revolute joint at one end and by a
   cylindrical joint (a prismatic and a revolute joint) at the other, with
   an unbalanced disk at its middle, run up through its first bending
   frequency. The test starts it from its sag under gravity (3.3 mm), held
   at rest and damped first. Its first bending frequency is 56.72 rad/s
   (paper 56.7). The middle reaches 0.270 m from the axis (paper about
   0.27, figure 17); seen turning with the shaft above the critical speed
   it moves on a circle of half-widths 0.170 and 0.172 m centred 0.097 m
   from the axis, opposite the disk's centre of mass (paper about 0.16 and
   0.1, figure 18). With 16 elements the results agree to four digits.

The lateral buckling model in the viewer::

  build/shift/main/shift examples/flex/benchmarks/lateral_buckling.json \
    --image buckling.png --time 0.17 --view 30,35 --mesh-edges --no-floor
