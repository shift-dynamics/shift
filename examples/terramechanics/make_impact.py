"""Writes impact.json and boulder.obj: a boulder that strikes a bed of dry sand.

The boulder, of basalt, 0.6 m across and 320 kg (a sphere to the soil, drawn
as a rock), strikes at 30 degrees at 20 m/s onto deformable terrain (SCM),
skips off it twice, plows in and comes to rest. The viewer draws the dust it raises and the sand it throws out.

    python3 make_impact.py
"""

import json
import math
import pathlib

import numpy as np

RADIUS = 0.3  # m
DENSITY = 2830.0  # kg/m^3
SPEED = 20.0  # m/s, as it strikes
ANGLE = math.radians(30.0)  # below the horizontal, as it strikes
ROLLING_DAMPING = 300.0  # N m s/rad under its weight, so that it comes to rest
APPROACH = 0.5  # s, in the air before it strikes
GRAVITY = 9.81  # m/s^2


def icosphere(subdivisions):
    """Vertices on the unit sphere and triangles, counterclockwise outside."""
    g = (1.0 + math.sqrt(5.0)) / 2.0
    vertices = [
        (-1, g, 0), (1, g, 0), (-1, -g, 0), (1, -g, 0),
        (0, -1, g), (0, 1, g), (0, -1, -g), (0, 1, -g),
        (g, 0, -1), (g, 0, 1), (-g, 0, -1), (-g, 0, 1),
    ]  # fmt: skip
    vertices = [np.array(v) / np.linalg.norm(v) for v in vertices]
    faces = [
        (0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11),
        (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6), (7, 1, 8),
        (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9),
        (4, 9, 5), (2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1),
    ]  # fmt: skip
    for _ in range(subdivisions):
        middles = {}

        def middle(a, b):
            key = (min(a, b), max(a, b))
            if key not in middles:
                m = vertices[a] + vertices[b]
                vertices.append(m / np.linalg.norm(m))
                middles[key] = len(vertices) - 1
            return middles[key]

        split = []
        for a, b, c in faces:
            ab, bc, ca = middle(a, b), middle(b, c), middle(c, a)
            split += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        faces = split
    return np.array(vertices), np.array(faces)


def boulder():
    """A sphere of RADIUS broken by flat faces with worn edges, and rough."""
    directions, faces = icosphere(5)
    random = np.random.default_rng(3)
    # the faces: planes at random distances, joined by a smooth minimum
    planes = random.normal(size=(22, 3))
    planes /= np.linalg.norm(planes, axis=1)[:, None]
    distance = random.uniform(0.86, 1.0, 22)
    reach = distance / np.maximum(directions @ planes.T, 1e-3)
    sharpness = 28.0
    reach = np.minimum(reach, 3.0)
    radius = -np.log(
        np.exp(-sharpness * reach).sum(axis=1) + math.exp(-sharpness * 1.08)
    ) / sharpness
    # roughness: waves in random directions, finer and lower
    for octave in range(5):
        for _ in range(6):
            wave = random.normal(size=3)
            wave *= 5.0 * 1.9**octave / np.linalg.norm(wave)
            phase = random.uniform(0.0, 2.0 * math.pi)
            radius += 0.010 * 0.52**octave * np.sin(directions @ wave + phase)
    vertices = RADIUS * directions * radius[:, None]
    # normals: the mean of the triangles around a vertex, by area
    a, b, c = (vertices[faces[:, k]] for k in range(3))
    area = np.cross(b - a, c - a)
    normals = np.zeros_like(vertices)
    for k in range(3):
        np.add.at(normals, faces[:, k], area)
    normals /= np.linalg.norm(normals, axis=1)[:, None]
    assert np.all((normals * directions).sum(axis=1) > 0.0)
    lines = ["# the boulder of impact.json, written by make_impact.py"]
    lines.append("mtllib boulder.mtl")
    lines += ["v %.5f %.5f %.5f" % tuple(v) for v in vertices]
    lines += ["vn %.4f %.4f %.4f" % tuple(n) for n in normals]
    lines.append("usemtl rock")
    lines += ["f %d//%d %d//%d %d//%d" % tuple(np.repeat(f + 1, 2)) for f in faces]
    path = pathlib.Path(__file__).with_name("boulder.obj")
    path.write_text("\n".join(lines) + "\n")


def main():
    boulder()
    mass = round(DENSITY * 4.0 / 3.0 * math.pi * RADIUS**3, 1)
    inertia = round(0.4 * mass * RADIUS**2, 3)
    # back along the parabola from the strike, at the origin
    across = SPEED * math.cos(ANGLE)
    down = SPEED * math.sin(ANGLE) - GRAVITY * APPROACH
    height = down * APPROACH + 0.5 * GRAVITY * APPROACH**2
    model = {
        "model_parameters": {
            "version": "0.2",
            "units": {
                "angle": "radians",
                "length": "meters",
                "mass": "kilograms",
                "time": "seconds",
            },
            "gravity": [0.0, 0.0, GRAVITY],
            "solvers": [{"type": "rnca"}],
            "integrators": [
                {
                    "type": "ode113",
                    "time_span": 6.0,
                    "time_step": 0.005,
                    "relative_error": 1e-6,
                    "absolute_error": 1e-8,
                }
            ],
        },
        "environment": {
            "sky": {"type": "physical", "turbidity": 3.0},
            "sun": {"azimuth": 130.0, "elevation": 28.0},
        },
        "frames": [{"name": "terrain", "T": [0.0, 0.0, 0.0]}],
        # the ground the dust takes: sand of 2.5 % silt, an estimate at the
        # low end of the silt of unpaved roads (1.8 to 35 %, AP-42 13.2.2,
        # table 13.2.2-2), a fifth of it loose stones
        "surface_materials": [
            {
                "name": "sand",
                "silt": 0.025,
                "clay": 0.03,
                "bulk_density": 1600,
                "loose_depth": 0.001,
                "stones": 0.2,
            }
        ],
        "terrain": [
            {
                "type": "scm",
                "name": "sand",
                "surface_material": "sand",
                "parent": [["fixed"], "terrain"],
                "x": [-10.0, 22.0],
                "y": [-6.0, 6.0],
                "spacing": 0.04,
                "max_sinkage": 1.0,
                "damping": 0.1,
                "unloading_ratio": 10.0,
                "texture_filename": "qrc:/textures/dry_sand.jpg",
                "normal_map_filename": "qrc:/textures/dry_sand_normal.jpg",
                "texture_scale": 2.0,
                "soil": {"name": "dry_sand", "max_unit_weight": 17500.0},
                "bulldozing": {"enable": True, "erosion_angle": 0.55},
            }
        ],
        "assemblies": [
            {
                "name": "impact",
                "bodies": [
                    {
                        "name": "boulder",
                        "center_of_mass": [0.0, 0.0, 0.0],
                        "inertia": {
                            "mass": mass,
                            "Ixx": inertia,
                            "Iyy": inertia,
                            "Izz": inertia,
                            "Ixy": 0.0,
                            "Iyz": 0.0,
                            "Izx": 0.0,
                        },
                        "geometry": [
                            {
                                "name": "boulder",
                                "type": "mesh",
                                "filename": ["boulder.obj", "boulder.mtl"],
                                "texture_mapping": "triplanar",
                                "texture_scale": 0.8,
                            }
                        ],
                        "collision_geometry": [
                            {
                                "name": "boulder",
                                "type": "sphere",
                                "radius": RADIUS,
                            }
                        ],
                    }
                ],
                "joints": [
                    {
                        "name": "float",
                        "type": "float",
                        "parent": [["fixed"], "origin"],
                        "child": [["boulder"], "origin"],
                        "initial_displacement": {
                            "T": [
                                -round(across * APPROACH, 3),
                                0.0,
                                -round(RADIUS + height, 3),
                            ]
                        },
                        "initial_velocity": [
                            round(across, 3),
                            0.0,
                            round(down, 3),
                            0.0,
                            0.0,
                            0.0,
                        ],
                    }
                ],
                "force_modules": [
                    {
                        "type": "soil_contact",
                        "name": "soil_contact",
                        "bodies": ["boulder"],
                    },
                    # the soil resists a sphere sliding but not rolling; the
                    # controller sets the damping
                    {
                        "type": "bushing",
                        "name": "rolling_resistance",
                        "frames": [
                            ["fixed", "origin"],
                            ["boulder", "origin"],
                        ],
                        "stiffness": [0.0] * 6,
                        "damping": [0.0] * 6,
                    },
                ],
                # only while the soil carries it: in the air it spins on
                "controllers": [
                    {
                        "type": "map",
                        "name": "rolling_resistance_in_soil",
                        "component": "soil_contact",
                        "output": "normal_force",
                        "points": [
                            0.0,
                            0.0,
                            round(mass * GRAVITY, 1),
                            ROLLING_DAMPING,
                        ],
                        "targets": [
                            f"force_modules/rolling_resistance/damping/{k}"
                            for k in (3, 4, 5)
                        ],
                    }
                ],
            }
        ],
    }
    path = pathlib.Path(__file__).with_name("impact.json")
    path.write_text(json.dumps(model, indent=2) + "\n")


if __name__ == "__main__":
    main()
