"""Validate and export an Ethernet command route without a robot connection."""
import argparse
from pathlib import Path

from planner import prepare
from profile_air import example
from recording import write_plan


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stl")
    parser.add_argument("--units", default="mm", choices=("mm", "cm", "in", "m"))
    parser.add_argument("--mode", default="contours", choices=("contours", "infill"))
    parser.add_argument("--layer-mm", type=float, default=1.)
    parser.add_argument("--spacing-mm", type=float, default=1.)
    parser.add_argument("--tolerance-mm", type=float, default=.1)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--bridge", action="store_true", help="Use the Windows localhost planner bridge")
    args = parser.parse_args()
    cell = example()
    job = prepare(args.stl, args.units, cell, cell["ready_q"], mode=args.mode,
                  layer_mm=args.layer_mm, spacing_mm=args.spacing_mm,
                  tolerance_mm=args.tolerance_mm, local=not args.bridge)
    args.out.mkdir(parents=True)
    summary = write_plan(args.out, job)
    print(f"Offline validation passed. {summary['joint_targets']} rows in {args.out}")


if __name__ == "__main__":
    main()
