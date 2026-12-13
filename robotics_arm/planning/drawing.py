"""Convert paper shapes and raised transfers into batched joint waypoints."""
import math

import numpy as np

from . import kinematics as K

STEP_CM = 0.2                 # path resolution
DRAW_SPEED_CM_S = 1.0         # pen speed on the paper
SHAPE_PARAMS = {
    "line": "X1 Y1 X2 Y2",
    "square": "SIDE",
    "triangle": "SIDE",
    "circle": "RADIUS",
    "rect": "WIDTH HEIGHT",
    "rectangle": "WIDTH HEIGHT",
    "polygon": "SIDES RADIUS",
}


def shape_path(shape, params):
    """Return the vertices of one stroke, in cm relative to its origin."""
    labels = SHAPE_PARAMS[shape]
    if len(params) != len(labels.split()):
        raise ValueError(f"{shape} requires {labels}")
    if not all(map(math.isfinite, params)):
        raise ValueError(f"{shape} parameters must be finite")

    if shape == "line":
        return np.asarray(params).reshape(2, 2)
    if shape in ("square", "rect", "rectangle"):
        width = params[0]
        height = width if shape == "square" else params[1]
        x, y = height / 2, width / 2
        return np.array([(-x, -y), (-x, y), (x, y), (x, -y), (-x, -y)])
    if shape == "triangle":
        sides, radius = 3, params[0] / math.sqrt(3)
    elif shape == "circle":
        sides, radius = 64, params[0]
    else:
        sides, radius = int(params[0]), params[1]
        if sides < 3:
            raise ValueError("polygon requires at least 3 sides")
    return np.array([
        (radius * math.cos(2 * math.pi * k / sides), radius * math.sin(2 * math.pi * k / sides))
        for k in range(sides + 1)
    ])


def densify(stroke):
    """Sample every edge at intervals of at most STEP_CM."""
    vertices = np.asarray(stroke, dtype=float)
    delta = np.diff(vertices, axis=0)
    if not len(delta):
        return vertices

    lengths = np.hypot(delta[:, 0], delta[:, 1])
    counts = np.maximum(1, np.ceil(lengths / STEP_CM)).astype(np.intp)
    starts = np.cumsum(counts) - counts
    edge = np.repeat(np.arange(len(delta)), counts)
    step = np.arange(1, len(edge) + 1) - starts[edge]
    samples = vertices[edge] + delta[edge] * step[:, None] / counts[edge, None]
    return np.vstack((vertices[0], samples))


def build_plan(g, strokes, centre, pen_angle):
    """Return ordered joint angles and speeds for the entire drawing."""
    cx, cy, cz = centre
    up, down = cz + g["lift_cm"], cz - g["press_cm"]
    positions, distances = [], []
    previous_end = None
    max_radius = K.max_horizontal_reach(g)
    for i, stroke in enumerate(strokes, 1):
        vertices = np.asarray(stroke, dtype=float)
        if (np.hypot(vertices[:, 0] + cx, vertices[:, 1] + cy) > max_radius).any():
            raise K.Unreachable(f"stroke {i} extends beyond the arm's maximum reach")
        xy = densify(vertices) + (cx, cy)
        if previous_end is None:
            raised_xy = xy[:1]
            raised_distances = [0.0]
        else:
            transfer = densify([previous_end, xy[0]])
            raised_xy = transfer[1:]
            raised_distances = np.hypot(*np.diff(transfer, axis=0).T)

        heights = np.concatenate((np.full(len(raised_xy), up), np.full(len(xy), down), [up]))
        positions.append(np.column_stack((np.vstack((raised_xy, xy, xy[-1])), heights)))
        stroke_distances = np.hypot(*np.diff(xy, axis=0).T)
        distances.append(np.concatenate((raised_distances, [0.0], stroke_distances, [0.0])))
        previous_end = xy[-1]

    # Solve the full plan before any commands are sent, then use the firmware's
    # one-decimal command precision when calculating joint speed.
    joints = np.round(K.inverse_batch(g, np.concatenate(positions), pen_angle), decimals=1)
    travel = np.abs(np.diff(joints, axis=0)).max(axis=1)
    distances = np.concatenate(distances)[1:]
    times = np.where(distances > 0, distances / DRAW_SPEED_CM_S, 1.0)
    speeds = np.clip(np.rint(travel * (math.pi / 2) / np.maximum(times, 0.05)), 1, 30).astype(int)
    return joints, np.concatenate(([0], speeds))  # first move uses the current firmware speed
