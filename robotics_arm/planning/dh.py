"""Standard DH parameters and batched transforms for the drawing arm."""
import numpy as np

JOINT_ORDER = ("base", "shoulder", "elbow", "wrist_twist", "wrist_tilt")
ALPHA_DEG = (-90, 0, 90, -90, 0)
THETA_OFFSETS_DEG = (0, -90, 90, 0, -90)
SERVO_DIRECTIONS = (1, -1, 1, 1, -1)


def servo_zeroes(geometry):
    """Servo angles of the DH references, including the aligned wrist twist."""
    return (
        geometry["base_center_deg"], geometry["shoulder_up_deg"],
        geometry["elbow_inline_deg"], geometry["twist_deg"], geometry["wrist_inline_deg"],
    )


def servo_to_theta(geometry, servos):
    """Convert servo coordinates in joint order to the existing DH angles."""
    return (np.asarray(servos) - servo_zeroes(geometry)) * SERVO_DIRECTIONS + THETA_OFFSETS_DEG


def parameters(geometry):
    """Return rows in (a_cm, alpha_deg, d_cm) order and the tool length."""
    if "dh" not in geometry:
        # A geometry file saved before the DH table describes the same chain.
        a = [geometry["d0_cm"], geometry["L1_cm"], 0, 0, 0]
        d = [geometry["h0_cm"], 0, 0, geometry["L2_cm"], 0]
        return np.column_stack((a, ALPHA_DEG, d)).astype(float), geometry["L3_cm"]

    table = geometry["dh"]
    if table["convention"] != "standard":
        raise ValueError("dh.convention must be standard")
    rows = table["rows"]
    if tuple(row["joint"] for row in rows) != JOINT_ORDER:
        raise ValueError("dh.rows must be in this joint order: " + ", ".join(JOINT_ORDER))
    values = np.array([[row["a_cm"], row["alpha_deg"], row["d_cm"]] for row in rows], dtype=float)
    if not np.array_equal(values[:, 1], ALPHA_DEG):
        raise ValueError("drawing requires dh.rows alpha_deg values of -90, 0, 90, -90, 0")
    tool_length = float(table["tool_length_cm"])
    if not (np.isfinite(values).all() and np.isfinite(tool_length)):
        raise ValueError("DH distances must be finite")
    if values[1, 0] <= 0 or tool_length < 0:
        raise ValueError("DH shoulder length must be positive and tool_length_cm must be nonnegative")
    d = table.get("pen_d_cm")
    if d is not None and (not np.isfinite(d) or d >= 0):
        raise ValueError("The fixed marker row requires a finite negative pen_d_cm")
    if np.hypot(values[2, 0] + values[3, 0], values[3, 2]) == 0:
        raise ValueError("DH elbow and wrist rows must define a nonzero forearm length")
    return values, tool_length


def standard_transform(a, alpha_deg, d, theta_deg):
    """Batched Rz(theta) Tz(d) Tx(a) Rx(alpha) for one standard DH row."""
    theta = np.deg2rad(theta_deg)
    cos_theta, sin_theta = np.cos(theta), np.sin(theta)
    alpha = np.deg2rad(alpha_deg)
    cos_alpha, sin_alpha = np.cos(alpha), np.sin(alpha)

    transform = np.zeros((*theta.shape, 4, 4))
    transform[..., 0, 0] = cos_theta
    transform[..., 0, 1] = -sin_theta * cos_alpha
    transform[..., 0, 2] = sin_theta * sin_alpha
    transform[..., 0, 3] = a * cos_theta
    transform[..., 1, 0] = sin_theta
    transform[..., 1, 1] = cos_theta * cos_alpha
    transform[..., 1, 2] = -cos_theta * sin_alpha
    transform[..., 1, 3] = a * sin_theta
    transform[..., 2, 1] = sin_alpha
    transform[..., 2, 2] = cos_alpha
    transform[..., 2, 3] = d
    transform[..., 3, 3] = 1
    return transform


def tool_mount_transform(length, offset, pen_d):
    """Place the marker grip on the gripper and align its Z axis with the marker."""
    if pen_d is None:
        return standard_transform(length, 0, 0, offset)
    return standard_transform(length, 0, 0, 0) @ standard_transform(0, 90, 0, offset)


def tool_transform(length, offset, pen_d):
    mount = tool_mount_transform(length, offset, pen_d)
    if pen_d is None:
        return mount
    return mount @ standard_transform(0, 0, pen_d, 0)


def tip_transforms(rows, joint_angles, tool_length, pen_offset, pen_d=None):
    """Multiply all five DH transforms and the fixed tool transform per pose."""
    chain = np.eye(4)
    for (a, alpha, d), theta in zip(rows, joint_angles.T):
        chain = chain @ standard_transform(a, alpha, d, theta)
    return chain @ tool_transform(tool_length, pen_offset, pen_d)
