"""Send a planned drawing to the arm in waypoint order."""
from robotics_arm.planning.kinematics import a_command

from .client import send_command


def execute_plan(g, joints, speeds):
    """Send each command through the bridge and wait for the firmware reply."""
    for pose, speed in zip(joints, speeds):
        if speed:
            command = f"V {speed}"
            reply = send_command(command)
            if not reply.startswith("OK"):
                print("stopped:", command, "->", reply)
                return 1
        command = a_command(g, *pose)
        reply = send_command(command)
        if not reply.startswith("OK"):
            print("stopped:", command, "->", reply)
            send_command("V 3")
            return 1
    print("done")
    return 0
