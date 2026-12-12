#!/usr/bin/env python3
"""
Align a saved SLAM Toolbox map YAML's origin with the Gazebo world frame
when the map was saved without `map_start_pose` set.
"""

import argparse
from pathlib import Path
import re


def main():
    parser = argparse.ArgumentParser(description="Shift map origin by robot spawn coordinates")
    parser.add_argument("map_yaml", help="Path to map.yaml")
    parser.add_argument("--dx", type=float, default=-0.75, help="Spawn X in world frame")
    parser.add_argument("--dy", type=float, default=-1.25, help="Spawn Y in world frame")
    args = parser.parse_args()

    path = Path(args.map_yaml)
    text = path.read_text(encoding="utf-8")
    m = re.search(r"^origin:\s*\[\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+)\s*,\s*([-\d.eE+]+)\s*\]", text, re.M)
    if not m:
        raise SystemExit(f"No 'origin: [x, y, yaw]' line found in {path}")
    ox, oy, oyaw = (float(v) for v in m.groups())
    nx, ny = ox + args.dx, oy + args.dy
    new_line = f"origin: [{nx:.6f}, {ny:.6f}, {oyaw:.6f}]"
    path.write_text(text[: m.start()] + new_line + text[m.end() :], encoding="utf-8")
    print(f"{path}: origin [{ox:.3f}, {oy:.3f}] -> [{nx:.3f}, {ny:.3f}]")


if __name__ == "__main__":
    main()
