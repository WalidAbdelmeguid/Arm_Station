"""Draw shapes with the pen using inverse kinematics.

The planner samples the path in STEP_CM pieces and solves every pen position in a NumPy batch.
The pen keeps the angle of the centre pose. The bridge sends one coordinated joint move at a time,
and the firmware checks limits and estimated load along each move.

Coordinates: cm on the paper, relative to the paper centre. +x = away from the base, +y = left.
The --center joint pose sets the paper centre in the model.

Needs a running tools/arm_bridge.py, unless --dry (just computes and checks all joint angles).

Examples:
  python draw.py --dry --offset -1.5 0 line 0 -3 0 3  (6 cm line across)
  python draw.py --dry --offset -1.5 0 rect 5 2.5
  python draw.py --dry --offset -1.5 0 circle 1
  python draw.py --dry --offset -1.5 0 polygon 3 1
  python draw.py --dry --offset -1.9 0 --shape square 0 -1 1 --shape circle 0 1 0.5
"""
import argparse
import math
import sys

from robotics_arm.control.playback import execute_plan
from robotics_arm.planning import kinematics as K
from robotics_arm.planning.drawing import SHAPE_PARAMS, build_plan, shape_path


def placed_strokes(args):
    """Resolve the one-shape syntax or the list of placed shapes."""
    if args.placements:
        if args.shape or args.params:
            raise ValueError("use either a positional shape or repeated --shape options")
        strokes = []
        for shape, *values in args.placements:
            if shape not in SHAPE_PARAMS:
                raise ValueError(f"unknown shape {shape!r}; choose from {', '.join(SHAPE_PARAMS)}")
            if len(values) < 2:
                raise ValueError(f"--shape {shape} requires DX DY {SHAPE_PARAMS[shape]}")
            dx, dy, *params = map(float, values)
            if not (math.isfinite(dx) and math.isfinite(dy)):
                raise ValueError(f"--shape {shape} offsets must be finite")
            strokes.append(shape_path(shape, params) + (dx, dy))
        return strokes
    if not args.shape:
        raise ValueError("specify a shape or use --shape SHAPE DX DY PARAMS")
    return [shape_path(args.shape, args.params)]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dry", action="store_true", help="only compute and check, don't move")
    ap.add_argument("--center", nargs=4, type=float, metavar=("BASE", "SHOULDER", "ELBOW", "TILT"),
                    default=[90, 120, 113.5, 53.5],
                    help="servo pose defining the drawing origin and pen angle (default: historical reference)")
    ap.add_argument("--offset", nargs=2, type=float, default=[0, 0], metavar=("DX", "DY"),
                    help="shift the whole drawing (cm): +DX away from the base, +DY to the left")
    ap.add_argument("--shape", dest="placements", action="append", nargs="+", metavar="VALUE",
                    help="place a shape with SHAPE DX DY PARAMS (cm); repeat in drawing order")
    ap.add_argument("shape", nargs="?", choices=SHAPE_PARAMS)
    ap.add_argument("params", nargs="*", type=float)
    args = ap.parse_args()

    if not all(map(math.isfinite, (*args.center, *args.offset))):
        ap.error("centre and offset values must be finite")
    try:
        strokes = placed_strokes(args)
    except ValueError as e:
        ap.error(str(e))
    try:
        g = K.load_geometry()
    except (OSError, ValueError, KeyError, TypeError) as e:
        ap.error(f"arm geometry: {e}")
    cx, cy, cz, pen = K.forward(g, *args.center)
    centre = cx + args.offset[0], cy + args.offset[1], cz
    print(f"paper centre at x {centre[0]:.2f} y {centre[1]:.2f} z {cz:.2f} cm (model), pen {pen:.1f} deg")

    joints, speeds = build_plan(g, strokes, centre, pen)
    for name, values in zip(("base", "shoulder", "elbow", "tilt"), joints.T):
        print(f"  {name:8} {values.min():6.1f} .. {values.max():6.1f}")
    if len(strokes) > 1:
        print(f"{len(strokes)} shapes in one plan")
    print(f"{len(joints)} moves planned")
    if args.dry:
        for pose in joints[:3]:
            print("  ", K.a_command(g, *pose))
        print("   ...")
        for pose in joints[-3:]:
            print("  ", K.a_command(g, *pose))
        return 0

    try:
        return execute_plan(g, joints, speeds)
    except OSError as e:
        print(f"Arm bridge connection failed: {e}", file=sys.stderr)
        return 1


def run():
    try:
        return main()
    except K.Unreachable as e:
        print("NOT DRAWN, nothing moved:", e)
        print("Make the shape smaller, or pick a --center pose further from the joint limits.")
        return 2


if __name__ == "__main__":
    raise SystemExit(run())
