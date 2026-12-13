"""Forward and inverse kinematics for the arm, in the frame used for drawing.

Frame: origin on the paper (table surface) directly under the base rotation axis.
x = straight ahead (base at base_center), y = to the left, z = up. Units: cm.

Joint conventions (measured, see CONTEXT.md):
  base      larger angle -> turns left
  shoulder  larger angle -> lower segment tilts back (toward vertical / the base side)
  elbow     larger angle -> forearm rotates down
  tilt      larger angle -> pen tip goes up
Forward kinematics multiplies the five standard DH rows and a fixed pen transform.
The drawing inverse uses the same rows with wrist twist held at its aligned reference.
Pen angle is measured from vertical-up, with 180 degrees pointing straight down.
"""
import json

import numpy as np

from robotics_arm.paths import ARM_GEOMETRY_FILE

from . import dh


def load_geometry(path=ARM_GEOMETRY_FILE):
    with open(path) as f:
        geometry = json.load(f)
    dh.parameters(geometry)
    return geometry


class Unreachable(ValueError):
    pass


def forward_batch(g, joints):
    """Convert an (N, 4) array of joint angles to (x, y, z, pen angle) rows."""
    joints = np.asarray(joints, dtype=float)
    if joints.ndim != 2 or joints.shape[1] != 4:
        raise ValueError("joints must have shape (N, 4): base, shoulder, elbow, tilt")
    base, shoulder, elbow, tilt = joints.T
    rows, tool_length = dh.parameters(g)
    servos = np.column_stack((base, shoulder, elbow, np.full_like(base, g["twist_deg"]), tilt))
    theta = dh.servo_to_theta(g, servos)
    pen_offset = g["pen_offset_deg"]
    pen_d = g.get("dh", {}).get("pen_d_cm")
    tip = dh.tip_transforms(rows, theta, tool_length, pen_offset, pen_d)
    mount_angle = 90 if pen_d is not None else 0
    pen_angle = theta[:, 1] + theta[:, 2] + theta[:, 4] + 90 + pen_offset + mount_angle
    return np.column_stack((tip[:, :3, 3], pen_angle))


def forward(g, base, shoulder, elbow, tilt):
    """Joint angles (deg) -> pen tip (x, y, z) in cm and pen angle (deg)."""
    return tuple(forward_batch(g, [[base, shoulder, elbow, tilt]])[0].tolist())


def max_horizontal_reach(g):
    """Conservative reach bound used before allocating drawing samples."""
    rows, tool_length = dh.parameters(g)
    a, _, d = rows.T
    pen_d = g.get("dh", {}).get("pen_d_cm")
    return abs(a[0]) + np.hypot(a[1:], d[1:]).sum() + tool_length + abs(pen_d or 0)


def inverse_batch(g, positions, pen_angle=None):
    """Convert an (N, 3) array of tip positions to (base, shoulder, elbow, tilt) rows.

    Supply one pen angle per waypoint, a shared angle, or None to use the configured angle.
    If a waypoint is unreachable or outside the joint limits, reject the entire batch.
    """
    positions = np.asarray(positions, dtype=float)
    if positions.ndim != 2 or positions.shape[1] != 3:
        raise ValueError("positions must have shape (N, 3): x, y, z")
    x, y, z = positions.T
    if pen_angle is None:
        pen_angle = g["pen_angle_deg"]
    pen = np.broadcast_to(np.asarray(pen_angle, dtype=float), x.shape)
    if not (np.isfinite(positions).all() and np.isfinite(pen).all()):
        raise Unreachable("pen positions and angles must be finite")

    rows, tool_length = dh.parameters(g)
    a, _, d = rows.T
    L1 = a[1]
    # With twist aligned, the two wrist-axis common normals and roll-axis
    # span form one rigid forearm vector in the shoulder/elbow plane.
    forearm_x = a[2] + a[3]
    L2 = np.hypot(forearm_x, d[3])
    forearm_angle_offset = np.rad2deg(np.arctan2(-d[3], forearm_x)) + 90

    # These three distances run parallel to the shoulder axis. Compensate
    # for their net sideways displacement before aiming the base.
    lateral = d[1] + d[2] + d[4]
    radius = np.hypot(x, y)
    too_close = radius < abs(lateral)
    if too_close.any():
        raise Unreachable(f"waypoint {too_close.argmax() + 1}: inside the DH lateral offset of {abs(lateral):.1f} cm")
    radial = np.sqrt((radius - abs(lateral)) * (radius + abs(lateral)))
    yaw = np.arctan2(y, x) - np.arctan2(lateral, radial)
    base = g["base_center_deg"] + np.rad2deg(yaw)

    # Remove the wrist-tilt row's extension and the pen transform, then
    # solve the two-link triangle in the arm's vertical plane.
    pen_rad = np.deg2rad(pen)
    pen_d = g.get("dh", {}).get("pen_d_cm")
    mount_angle = 90 if pen_d is not None else 0
    flange_angle = pen - g["pen_offset_deg"] - mount_angle
    flange_rad = np.deg2rad(flange_angle)
    grip_extension = a[4] + (tool_length if pen_d is not None else 0)
    pen_length = -pen_d if pen_d is not None else tool_length
    rw = radial - a[0] - grip_extension * np.sin(flange_rad) - pen_length * np.sin(pen_rad)
    zw = z - d[0] - grip_extension * np.cos(flange_rad) - pen_length * np.cos(pen_rad)
    distance = np.hypot(rw, zw)
    min_reach, max_reach = abs(L1 - L2), L1 + L2
    too_far = (distance > max_reach - 1e-6) | (distance < min_reach + 1e-6)
    if too_far.any():
        i = too_far.argmax()
        raise Unreachable(
            f"waypoint {i + 1}: wrist pivot {distance[i]:.1f} cm from shoulder, "
            f"arm spans {min_reach:.1f}..{max_reach:.1f} cm"
        )

    gamma = np.arctan2(rw, zw)
    cos_beta = (L1 * L1 + distance * distance - L2 * L2) / (2 * L1 * distance)
    upper = gamma - np.arccos(np.clip(cos_beta, -1, 1))  # elbow-up branch
    forearm = np.arctan2(rw - L1 * np.sin(upper), zw - L1 * np.cos(upper))
    upper, forearm = np.rad2deg(upper), np.rad2deg(forearm)
    elbow_angle = forearm - upper - forearm_angle_offset
    tilt_angle = flange_angle - forearm + forearm_angle_offset
    joints = {
        "base": base,
        "shoulder": g["shoulder_up_deg"] - upper,
        "elbow": g["elbow_inline_deg"] + elbow_angle,
        "tilt": g["wrist_inline_deg"] - tilt_angle,
    }
    # Keep the earliest limit violation in waypoint order.
    first_violation = len(positions)
    for name, (lo, hi) in g["limits"].items():
        outside = (joints[name] < lo - 1e-6) | (joints[name] > hi + 1e-6)
        if outside.any() and (i := outside.argmax()) < first_violation:
            first_violation = i
            violation = f"{name} {joints[name][i]:.1f} outside {lo}..{hi}"
    if first_violation < len(positions):
        i = first_violation
        raise Unreachable(f"waypoint {i + 1}: {violation} for point ({x[i]:.1f}, {y[i]:.1f}, {z[i]:.1f})")

    return np.column_stack(tuple(joints.values()))


def inverse(g, x, y, z, pen_angle=None):
    """Pen tip (cm) -> (base, shoulder, elbow, tilt) in degrees."""
    return tuple(inverse_batch(g, [[x, y, z]], pen_angle)[0].tolist())


def a_command(g, base, shoulder, elbow, tilt):
    """Firmware A command (joint order: base shoulder elbow twist tilt gripper)."""
    vals = [base, shoulder, elbow, g["twist_deg"], tilt, g["gripper_deg"]]
    return "A " + " ".join(f"{v:.1f}" for v in vals)


def main():
    # Self-check: inverse(forward(q)) == q, and report where logged contact poses put the pen tip.
    g = load_geometry()
    for q in [(90, 120, 113.5, 53.5), (90, 132, 120.5, 48.5), (100, 126, 118, 51)]:
        x, y, z, a3 = forward(g, *q)
        print(f"forward{q} -> x {x:6.2f} y {y:6.2f} z {z:6.2f} cm, pen {a3:5.1f} deg")
        try:
            back = inverse(g, x, y, z, a3)
            print("   inverse ->", tuple(round(v, 2) for v in back))
        except Unreachable as e:
            print("   inverse: unreachable:", e)


if __name__ == "__main__":
    main()
