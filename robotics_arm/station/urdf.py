"""Generate the renderer's joint hierarchy directly from the active DH configuration."""
import math
from xml.etree.ElementTree import Element, SubElement, tostring


def make_urdf(configuration):
    robot = Element("robot", {"name": "drawing_arm"})
    parent = "paper"
    SubElement(robot, "link", {"name": parent})
    for row in configuration.joints:
        rotor, frame = f"{row.name}_rotor", f"{row.name}_frame"
        SubElement(robot, "link", {"name": rotor})
        SubElement(robot, "link", {"name": frame})
        joint = SubElement(robot, "joint", {"name": row.name, "type": "continuous"})
        SubElement(joint, "parent", {"link": parent})
        SubElement(joint, "child", {"link": rotor})
        SubElement(joint, "axis", {"xyz": "0 0 1"})
        fixed = SubElement(robot, "joint", {"name": f"{row.name}_offset", "type": "fixed"})
        SubElement(fixed, "parent", {"link": rotor})
        SubElement(fixed, "child", {"link": frame})
        SubElement(fixed, "origin", {"xyz": f"{row.a} 0 {row.d}", "rpy": f"{math.radians(row.alpha)} 0 0"})
        parent = frame
    length = configuration.tool_length_cm
    angle = math.radians(configuration.pen_offset_deg)
    if configuration.pen_d_cm is None:
        fixed_link(robot, "pen_tip", parent, "tcp",
                   f"{length * math.cos(angle)} {length * math.sin(angle)} 0", f"0 0 {angle}")
    else:
        fixed_link(robot, "marker_mount", parent, "pen_mount", f"{length} 0 0", f"{math.pi / 2} 0 {angle}")
        fixed_link(robot, "pen_tip", "pen_mount", "tcp", f"0 0 {configuration.pen_d_cm}", "0 0 0")
    return tostring(robot, encoding="unicode")


def fixed_link(robot, name, parent, child, xyz, rpy):
    SubElement(robot, "link", {"name": child})
    joint = SubElement(robot, "joint", {"name": name, "type": "fixed"})
    SubElement(joint, "parent", {"link": parent})
    SubElement(joint, "child", {"link": child})
    SubElement(joint, "origin", {"xyz": xyz, "rpy": rpy})
