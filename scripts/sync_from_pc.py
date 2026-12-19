#!/usr/bin/env python3
"""
One-click PC -> DM-PocketTeach parameter sync helper.
Reads real_gravity_base.json from your robot codebase and prints the updated
10-parameter C++ initializer for firmware_base/src/gravity_model.cpp.
"""
import argparse
import json
from pathlib import Path

def main():
    parser = argparse.ArgumentParser(description="Sync real_gravity_base.json to DM-PocketTeach")
    parser.add_argument("json_path", help="Path to real_gravity_base.json")
    args = parser.parse_args()
    data = json.loads(Path(args.json_path).read_text(encoding="utf-8"))
    params = data.get("base_params") or data.get("params") or data.get("theta_base")
    if not params or len(params) != 10:
        raise SystemExit(f"Expected 10 base gravity params, got: {params}")
    print("static float g_grav_values[10] = {")
    for p in params:
        print(f"    {float(p):+.9f}f,")
    print("};")

if __name__ == "__main__":
    main()
