#!/usr/bin/env python3
"""Write the STEP files of the upper arm and the elbow of a delta robot,
and the model of a delta robot picking and placing with three flexible
upper arms, examples/flex/delta_robot.json:

examples/flex/delta_arm.step: a titanium upper arm, a tube 60 mm across
with a 3 mm wall. In the arm's frame (its revolute joint's), y runs along
the arm and z along the motor's axis. The tube runs from the hub, at the
origin, to the elbow, ELBOW (397.8 mm along the arm and 42 mm below it).

examples/flex/delta_hub.step: the hub that clamps the tube to the motor, an
aluminium cylinder 70 mm across about the motor's axis, from beyond the
tube to the gearbox's flange.

examples/flex/delta_rod.step: a lower rod, a titanium tube 18 mm across
with a 1.5 mm wall, 950 mm long, between the centres of its balls.

examples/flex/delta_elbow.step: the elbow, a titanium bar 24 mm across and
135 mm long across the end of the tube, along z, carrying the balls of the
two lower rods 105 mm apart.

The proportions are those of the ABIflexx D4-1100 delta robot (an upper
arm of 350 mm and lower rods of 800 mm, ABI's brochure), scaled to a
working range 1300 mm across: an upper arm of 398 mm and rods of 950 mm.
ABI makes the arms and rods of titanium.

In the model, z is down. The base and the end effector are the meshes of
examples/abiflexx_d4_1300. The three motors, 120 degrees
apart, turn the upper arms; each pair of lower rods hangs from an arm's
elbow on spherical joints and carries the end effector on two more, so the
rods form parallelograms and the effector keeps its orientation. The upper
arms and the lower rods are flexible bodies of type nodal: a Guyan
reduction of their mesh to the static modes of the tube's ends, tied
rigidly to the hub and the elbow, or to the centres of the rod's balls, and
the displacements of two points on its wall. Each motor is a PID
controller that follows a schedule of its arm's angle, from the inverse
kinematics of the robot (inverse_kinematics()) at the waypoints of the
standard pick and place cycle: up 25 mm, 305 mm across and down 25 mm, in
about 0.3 s each way with a part of 0.8 kg (ABI give 0.27 s). The
effector's accelerations bend the arms in the plane of their swing by a
fraction of a millimeter.

Usage: make_delta_robot.py [output directory] (default examples/flex)
"""

import json
import math
import os
import sys

from make_track_step import circle_loop, cross, extrude, write

# the arm, in millimeters, in the arm's frame
ELBOW = (397.8, -42.0)       # mm, (y, x) of the end of the tube
TUBE_RADIUS = 30.0
TUBE_WALL = 3.0
ELBOW_RADIUS = 12.0          # of the elbow's bar
ELBOW_LENGTH = 135.0
RETAINED = (0.35, 0.7)       # of the tube's length, the retained points
HUB_RADIUS = 35.0            # the hub, about the motor's axis (z)
HUB_Z = (-35.0, 38.0)        # from beyond the tube to the gearbox's flange
ROD_RADIUS = 9.0             # the lower rods, titanium tubes
ROD_WALL = 1.5
ROD_RETAINED = (1.0 / 3.0, 2.0 / 3.0)

# the robot, in meters, in the base's frame
MOTOR_RADIUS = 0.25          # of the motors' axes
MOTOR_Z = 0.09
ROD = 0.95                   # between the centres of a rod's balls
EFFECTOR_RADIUS = 0.05       # of the centre of each pair of balls
EFFECTOR_BALLS = -0.06045543  # their height above the effector's origin
BALL_SPACING = 0.105
ARMS = (90.0, 210.0, 330.0)  # degrees, the directions of the arms
BASE_HEIGHT = 2.0            # m, of the base above the ground

# masses of the rigid bodies
BASE_MASS = 40.0
HUB_MASS = 0.6               # aluminium
EFFECTOR_MASS = 1.8          # the effector, 1 kg, with a part of 0.8 kg
TITANIUM = 4430.0            # kg/m^3, Ti-6Al-4V

# the pick and place cycle: the effector's waypoints in the base's frame
# (x, y, z), and the times between them
PICK = (-0.1525, 0.0)
PLACE = (0.1525, 0.0)
UP = 1.025                   # m below the base
DOWN = 1.05
LEG = 0.15                   # s across
DIP = 0.06                   # s down or up
DWELL = 0.04                 # s at the part
CYCLES = 4

KP, KI, KD = 20000.0, 0.0, 120.0


def frame(phi):
    """the rotation matrix (rows) of the arm's frame at zero angle in the
    base's frame, and its origin, the centre of the hub"""
    c, s = math.cos(phi), math.sin(phi)
    x = (0.0, 0.0, -1.0)
    y = (c, s, 0.0)
    z = (x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2],
         x[0] * y[1] - x[1] * y[0])          # x cross y
    rows = [[x[i], y[i], z[i]] for i in range(3)]
    origin = (MOTOR_RADIUS * c, MOTOR_RADIUS * s, MOTOR_Z)
    return rows, origin


def apply(rows, p):
    return tuple(sum(rows[i][j] * p[j] for j in range(3)) for i in range(3))


def rz(t):
    c, s = math.cos(t), math.sin(t)
    return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)]
            for i in range(3)]


def transpose(a):
    return [[a[j][i] for j in range(3)] for i in range(3)]


def elbow_point(k):
    """a ball of the elbow (k 0 or 1, None for their middle) in the arm's
    frame, in meters"""
    z = 0.0 if k is None else (0.5 if k == 0 else -0.5) * BALL_SPACING
    return (ELBOW[1] / 1000.0, ELBOW[0] / 1000.0, z)


def effector_point(i, k, p):
    """a ball of the effector for arm i (k 0 or 1, None for their middle),
    the effector's origin at p, in the base's frame"""
    rows, _ = frame(math.radians(ARMS[i]))
    radial = (math.cos(math.radians(ARMS[i])),
              math.sin(math.radians(ARMS[i])), 0.0)
    axis = (rows[0][2], rows[1][2], rows[2][2])
    t = 0.0 if k is None else (0.5 if k == 0 else -0.5) * BALL_SPACING
    return tuple(p[j] + EFFECTOR_RADIUS * radial[j] + t * axis[j] +
                 (EFFECTOR_BALLS if j == 2 else 0.0) for j in range(3))


def elbow_in_base(i, theta, k=None):
    rows, origin = frame(math.radians(ARMS[i]))
    q = apply(matmul(rows, rz(theta)), elbow_point(k))
    return tuple(origin[j] + q[j] for j in range(3))


def inverse_kinematics(p):
    """the angles of the three arms that put the effector's origin at p:
    the root of |elbow - effector ball| = ROD with the elbow outward"""
    angles = []
    for i in range(3):
        b = effector_point(i, None, p)

        def f(t):
            e = elbow_in_base(i, t)
            return math.dist(e, b) - ROD
        # from the arm raised, the distance falls through ROD as the arm
        # comes down towards the effector
        lo, hi = -1.2, 1.5
        if f(lo) * f(hi) > 0.0:
            raise ValueError('effector out of reach at %s' % (p,))
        for _ in range(80):
            mid = 0.5 * (lo + hi)
            if f(lo) * f(mid) <= 0.0:
                hi = mid
            else:
                lo = mid
        angles.append(0.5 * (lo + hi))
    return angles


def rod_rotation(top, bottom):
    """a rotation (rows) whose y axis runs from top to bottom"""
    y = [bottom[j] - top[j] for j in range(3)]
    n = math.sqrt(sum(v * v for v in y))
    y = [v / n for v in y]
    a = (0.0, 0.0, 1.0) if abs(y[2]) < 0.9 else (1.0, 0.0, 0.0)
    x = (a[1] * y[2] - a[2] * y[1], a[2] * y[0] - a[0] * y[2],
         a[0] * y[1] - a[1] * y[0])
    n = math.sqrt(sum(v * v for v in x))
    x = [v / n for v in x]
    z = (x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2],
         x[0] * y[1] - x[1] * y[0])
    return [[x[i], y[i], z[i]] for i in range(3)]


def rounded(a, digits=9):
    if isinstance(a, (list, tuple)):
        return [rounded(v, digits) for v in a]
    return round(a, digits)


def tube_axis():
    """the unit vector along the tube, in the arm's frame"""
    length = math.hypot(*ELBOW)
    return (ELBOW[1] / length, ELBOW[0] / length, 0.0)


def retained_points():
    """on the middle of the tube's wall, on its upper side, in meters"""
    d = tube_axis()
    up = cross((0.0, 0.0, 1.0), d)       # in the plane of the swing
    length = math.hypot(*ELBOW)
    r = TUBE_RADIUS - TUBE_WALL / 2.0
    return [rounded(tuple((f * length * d[j] + r * up[j]) / 1000.0
                          for j in range(3))) for f in RETAINED]


def schedule():
    """the effector's waypoints (t, p) of the cycles"""
    up_pick = (PICK[0], PICK[1], UP)
    down_pick = (PICK[0], PICK[1], DOWN)
    up_place = (PLACE[0], PLACE[1], UP)
    down_place = (PLACE[0], PLACE[1], DOWN)
    t = 0.2
    points = [(0.0, up_pick), (t, up_pick)]
    for _ in range(CYCLES):
        for dt, p in ((DIP, down_pick), (DWELL, down_pick), (DIP, up_pick),
                      (LEG, up_place), (DIP, down_place),
                      (DWELL, down_place), (DIP, up_place),
                      (LEG, up_pick)):
            t += dt
            points.append((t, p))
    t += 0.4
    points.append((t, up_pick))
    return points


def model(path):
    points = schedule()
    angles = [inverse_kinematics(p) for _, p in points]
    start = points[0][1]
    theta0 = angles[0]
    bodies = [{
        'name': 'base',
        'geometry': [{'type': 'mesh',
                      'filename': ['abiflexx_d4_1300_base.obj',
                                   'abiflexx_d4_1300_base.mtl']}],
        'frames': [],
        'center_of_mass': [0.0, 0.0, 0.1],
        'inertia': {'mass': BASE_MASS, 'Ixx': 2.0, 'Iyy': 2.0, 'Izz': 3.5,
                    'Ixy': 0.0, 'Iyz': 0.0, 'Izx': 0.0}}]
    joints = [{'name': 'base_mount', 'type': 'rigid',
               'parent': [['fixed'], 'origin'], 'child': [['base'], 'origin'],
               'initial_displacement': {'T': [0.0, 0.0, -BASE_HEIGHT]}}]
    sensors, controllers = [], []
    effector_frames = []
    for i in range(3):
        n = i + 1
        rows, origin = frame(math.radians(ARMS[i]))
        bodies[0]['frames'].append({'name': 'motor_%d' % n,
                                    'R': rounded(rows),
                                    'T': rounded(origin)})
        # the ends of the tube are tied rigidly to the hub's and the
        # elbow's frames at their centres, by the nodes of the tube within
        # a little more than its radius
        tie = (TUBE_RADIUS + 5.0) / 1000.0
        bodies.append({
            'name': 'upper_arm_%d' % n, 'type': 'nodal',
            'density': TITANIUM, 'youngs_modulus': 1.14e11,
            'poisson_ratio': 0.34, 'yield_strength': 8.8e8,
            'fe_geometry': 'arm', 'element_size': 0.004,
            'damping_ratio': 0.02,
            'retained_points': retained_points(),
            'attachments': [{'frame': 'hub', 'radius': tie,
                             'spider': 'rbe2'},
                            {'frame': 'elbow', 'radius': tie,
                             'spider': 'rbe2'}],
            'geometry': [{'name': 'arm', 'type': 'cad',
                          'filename': 'delta_arm.step'}],
            'frames': [{'name': 'hub'},
                       {'name': 'elbow', 'T': rounded(elbow_point(None))}]})
        bar = math.pi * (ELBOW_RADIUS / 1000.0) ** 2 * ELBOW_LENGTH / 1000.0
        mass = TITANIUM * bar
        ixx = mass * (3.0 * (ELBOW_RADIUS / 1000.0) ** 2 +
                      (ELBOW_LENGTH / 1000.0) ** 2) / 12.0
        bodies.append({
            'name': 'elbow_%d' % n,
            'geometry': [{'name': 'elbow', 'type': 'cad',
                          'filename': 'delta_elbow.step'}],
            'frames': [{'name': 'ball_%d' % (k + 1),
                        'T': [0.0, 0.0, rounded(elbow_point(k)[2])]}
                       for k in range(2)],
            'center_of_mass': [0.0, 0.0, 0.0],
            'inertia': {'mass': round(mass, 6), 'Ixx': round(ixx, 9),
                        'Iyy': round(ixx, 9),
                        'Izz': round(mass * (ELBOW_RADIUS / 1000.0) ** 2
                                     / 2.0, 9),
                        'Ixy': 0.0, 'Iyz': 0.0, 'Izx': 0.0}})
        joints.append({'name': 'elbow_%d' % n, 'type': 'rigid',
                       'parent': [['upper_arm_%d' % n], 'elbow'],
                       'child': [['elbow_%d' % n], 'origin']})
        hub_r = HUB_RADIUS / 1000.0
        hub_l = (HUB_Z[1] - HUB_Z[0]) / 1000.0
        hub_c = (HUB_Z[1] + HUB_Z[0]) / 2000.0
        hub_ixx = HUB_MASS * (3.0 * hub_r ** 2 + hub_l ** 2) / 12.0
        bodies.append({
            'name': 'hub_%d' % n,
            'geometry': [{'name': 'hub', 'type': 'cad',
                          'filename': 'delta_hub.step'}],
            'center_of_mass': [0.0, 0.0, round(hub_c, 6)],
            'inertia': {'mass': HUB_MASS, 'Ixx': round(hub_ixx, 9),
                        'Iyy': round(hub_ixx, 9),
                        'Izz': round(HUB_MASS * hub_r ** 2 / 2.0, 9),
                        'Ixy': 0.0, 'Iyz': 0.0, 'Izx': 0.0}})
        joints.append({'name': 'motor_%d' % n, 'type': 'revolute',
                       'parent': [['base'], 'motor_%d' % n],
                       'child': [['hub_%d' % n], 'origin'],
                       'axis': [0, 0, 1],
                       'initial_displacement': round(theta0[i], 9)})
        joints.append({'name': 'clamp_%d' % n, 'type': 'rigid',
                       'parent': [['hub_%d' % n], 'origin'],
                       'child': [['upper_arm_%d' % n], 'hub']})
        sensors.append({'type': 'joint', 'name': 'motor_%d_angle' % n,
                        'joint': 'motor_%d' % n, 'quantity': 'position'})
        flat = []
        for (t, _), a in zip(points, angles):
            flat += [round(t, 6), round(a[i], 9)]
        controllers.append({'type': 'schedule', 'name': 'path_%d' % n,
                            'interpolation': 'cubic', 'points': flat,
                            'targets': ['controllers/drive_%d/target' % n]})
        controllers.append({'type': 'pid', 'name': 'drive_%d' % n,
                            'kp': KP, 'ki': KI, 'kd': KD,
                            'target': round(theta0[i], 9),
                            'sensor': 'motor_%d_angle' % n,
                            'joint': 'motor_%d' % n})
        parent = matmul(rows, rz(theta0[i]))
        for k in range(2):
            m = 2 * i + k + 1
            top = elbow_in_base(i, theta0[i], k)
            bottom = effector_point(i, k, start)
            rod = rod_rotation(top, bottom)
            ball = effector_point(i, k, (0.0, 0.0, 0.0))
            effector_frames.append({'name': 'ball_%d' % m,
                                    'T': rounded(ball)})
            # the ends of the tube tied rigidly to the centres of its
            # balls, by the nodes within a little more than its radius
            tie = (ROD_RADIUS + 3.0) / 1000.0
            r = (ROD_RADIUS - ROD_WALL / 2.0) / 1000.0
            bodies.append({
                'name': 'rod_%d' % m, 'type': 'nodal',
                'density': TITANIUM, 'youngs_modulus': 1.14e11,
                'poisson_ratio': 0.34, 'yield_strength': 8.8e8,
                'fe_geometry': 'rod', 'element_size': 0.004,
                'damping_ratio': 0.02,
                'retained_points': [[r, round(f * ROD, 9), 0.0]
                                    for f in ROD_RETAINED],
                'attachments': [{'frame': 'top', 'radius': tie,
                                 'spider': 'rbe2'},
                                {'frame': 'bottom', 'radius': tie,
                                 'spider': 'rbe2'}],
                'geometry': [{'name': 'rod', 'type': 'cad',
                              'filename': 'delta_rod.step'}],
                'frames': [{'name': 'top'},
                           {'name': 'bottom', 'T': [0.0, ROD, 0.0]}]})
            joints.append({'name': 'shoulder_%d' % m, 'type': 'spherical',
                           'parent': [['elbow_%d' % n],
                                      'ball_%d' % (k + 1)],
                           'child': [['rod_%d' % m], 'top'],
                           'initial_displacement': {
                               'R': rounded(matmul(transpose(parent), rod))}})
            joints.append({'name': 'wrist_%d' % m, 'type': 'spherical',
                           'parent': [['rod_%d' % m], 'bottom'],
                           'child': [['effector'], 'ball_%d' % m],
                           'initial_displacement': {
                               'R': rounded(transpose(rod))}})
    bodies.append({
        'name': 'effector',
        'geometry': [{'type': 'mesh',
                      'filename': ['abiflexx_d4_1300_end_effector.obj',
                                   'abiflexx_d4_1300_end_effector.mtl']}],
        'frames': effector_frames,
        'center_of_mass': [0.0, 0.0, -0.05],
        'inertia': {'mass': EFFECTOR_MASS, 'Ixx': 0.006, 'Iyy': 0.006,
                    'Izz': 0.005, 'Ixy': 0.0, 'Iyz': 0.0, 'Izx': 0.0}})
    joints.append({'name': 'effector', 'type': 'float',
                   'parent': [['base'], 'origin'],
                   'child': [['effector'], 'origin'],
                   'initial_displacement': {'T': rounded(start)}})
    model_ = {
        'model_parameters': {
            'version': '2.0.0',
            'units': {'angle': 'radians', 'length': 'meters',
                      'mass': 'kilograms', 'time': 'seconds'},
            'gravity': [0.0, 0.0, 9.81],
            'include_directories': ['.', '../abiflexx_d4_1300'],
            'solvers': [{'type': 'rnca'}],
            'integrators': [{'type': 'ode113',
                             'time_span': round(points[-1][0], 6),
                             'time_step': 0.002,
                             'relative_error': 1e-6,
                             'absolute_error': 1e-8}]},
        'assemblies': [{'name': 'delta_robot', 'bodies': bodies,
                        'joints': joints, 'sensors': sensors,
                        'controllers': controllers}]}
    with open(path, 'w') as f:
        json.dump(model_, f, indent=2)
        f.write('\n')
    return points, angles


def main():
    directory = sys.argv[1] if len(sys.argv) > 1 else 'examples/flex'
    titanium = (0.62, 0.63, 0.66)
    d = tube_axis()
    e2 = (0.0, 0.0, 1.0)
    e1 = cross(e2, d)                    # e1 x e2 = d
    length = math.hypot(*ELBOW)
    write(os.path.join(directory, 'delta_arm.step'), 'delta_arm',
          'the upper arm of a delta robot, see scripts/make_delta_robot.py',
          [('arm', lambda s, n: extrude(
              s, n, [circle_loop((0.0, 0.0), TUBE_RADIUS, True),
                     circle_loop((0.0, 0.0), TUBE_RADIUS - TUBE_WALL, False)],
              (0.0, 0.0, 0.0), e1, e2, length), titanium)],
          'scripts/make_delta_robot.py')
    # the hub about z, from beyond the tube to the gearbox's flange
    write(os.path.join(directory, 'delta_hub.step'), 'delta_hub',
          'the hub of an upper arm of a delta robot, see '
          'scripts/make_delta_robot.py',
          [('hub', lambda s, n: extrude(
              s, n, [circle_loop((0.0, 0.0), HUB_RADIUS, True)],
              (0.0, 0.0, HUB_Z[0]), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0),
              HUB_Z[1] - HUB_Z[0]), (0.55, 0.57, 0.62))],
          'scripts/make_delta_robot.py')
    # a lower rod along y, from the centre of its upper ball to its lower
    write(os.path.join(directory, 'delta_rod.step'), 'delta_rod',
          'a lower rod of a delta robot, see scripts/make_delta_robot.py',
          [('rod', lambda s, n: extrude(
              s, n, [circle_loop((0.0, 0.0), ROD_RADIUS, True),
                     circle_loop((0.0, 0.0), ROD_RADIUS - ROD_WALL, False)],
              (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), (1.0, 0.0, 0.0),
              ROD * 1000.0), titanium)],
          'scripts/make_delta_robot.py')
    # the elbow's bar along z, centred on its frame
    write(os.path.join(directory, 'delta_elbow.step'), 'delta_elbow',
          'the elbow of a delta robot, see scripts/make_delta_robot.py',
          [('elbow', lambda s, n: extrude(
              s, n, [circle_loop((0.0, 0.0), ELBOW_RADIUS, True)],
              (0.0, 0.0, -ELBOW_LENGTH / 2.0), (1.0, 0.0, 0.0),
              (0.0, 1.0, 0.0), ELBOW_LENGTH), titanium)],
          'scripts/make_delta_robot.py')
    points, angles = model(os.path.join(directory, 'delta_robot.json'))
    for (t, p), a in zip(points[:10], angles):
        print('%5.2f s  %s  %s' % (t, rounded(p, 3), rounded(a, 3)))


if __name__ == '__main__':
    main()
