"""Interpolation and joint limits for taught trajectories."""
import math

NAMES = ["base", "shoulder", "elbow", "twist", "tilt", "gripper"]
# Same limits as MIN_A / MAX_A in firmware/arm_draw/arm_draw.ino (keep in sync)
LIMITS = [(0, 180)] * len(NAMES)
TRAJ_MAX_STEP_DEG = 1.0          # trajectory sample spacing (largest joint change per sample)


def clamp(q):
    return [min(max(v, lo), hi) for v, (lo, hi) in zip(q, LIMITS)]


def catmull_rom(p0, p1, p2, p3, t):
    """Point on the Catmull-Rom curve between p1 and p2 (passes exactly through every point)."""
    t2, t3 = t * t, t * t * t
    return [0.5 * (2 * b + (-a + c) * t + (2 * a - 5 * b + 4 * c - d) * t2 + (-a + 3 * b - 3 * c + d) * t3)
            for a, b, c, d in zip(p0, p1, p2, p3)]


def trajectory(points, smooth=True, max_step=TRAJ_MAX_STEP_DEG):
    """Joint-space path through all points, sampled so no joint changes more than max_step per sample."""
    if len(points) < 2:
        return [list(p) for p in points]
    path = [list(points[0])]
    for i in range(len(points) - 1):
        p0 = points[max(i - 1, 0)]
        p1, p2 = points[i], points[i + 1]
        p3 = points[min(i + 2, len(points) - 1)]
        span = max(abs(b - a) for a, b in zip(p1, p2))
        n = max(1, math.ceil(span * (1.8 if smooth else 1.0) / max_step))   # curves bulge: sample denser
        for k in range(1, n + 1):
            t = k / n
            q = catmull_rom(p0, p1, p2, p3, t) if smooth else [a + (b - a) * t for a, b in zip(p1, p2)]
            path.append(clamp(q))
        path[-1] = list(p2)            # land exactly on the registered point
    return path
