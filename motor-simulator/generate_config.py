#!/usr/bin/env python3
"""Generate motors.json: concentric rings of motors under a plate, each raising a sphere on a rod.

Address of a motor: "L<layer>@<angle>", e.g. "L0@45" = layer 0 (inner ring), 45 degrees.
Angles: 0 deg = +X axis, counter-clockwise seen from above; motors equally spaced per ring.

Edit LAYERS / defaults below and re-run, or edit motors.json by hand (the server only reads the JSON).
    python3 generate_config.py            # writes motors.json
    python3 generate_config.py -o other.json
"""
import argparse
import json

# count, ring radius (mm), first motor angle (deg), CAN bus.
# Two inner rings share can0, outer ring on can1. CAN IDs are numbered per bus starting at
# FIRST_CAN_ID, ring by ring (inner first), by increasing angle. RMD motors accept IDs 1..32.
# length_mm = travel of the spheres on that ring (max_length_mm), same as event_bridge config.json
# "layer_length_mm": inner 26.5 cm, middle 20.5 cm, outer 8.5 cm.
LAYERS = [
    {"count": 8,  "radius_mm": 150, "start_angle_deg": 0.0, "bus": "can0", "length_mm": 265.0},
    {"count": 16, "radius_mm": 300, "start_angle_deg": 0.0, "bus": "can0", "length_mm": 205.0},
    {"count": 24, "radius_mm": 450, "start_angle_deg": 0.0, "bus": "can1", "length_mm": 85.0},
]
FIRST_CAN_ID = 2
MAX_CAN_ID = 32
MIN_LENGTH_MM = 0.0      # sphere position when fully down (height above the plate)
START_POSITION_MM = 0.0


def fmt_angle(a):
    a = round(a % 360.0, 3)
    return f"{a:g}"


def build():
    motors = []
    layers = []
    next_id = {}
    for li, L in enumerate(LAYERS):
        step = 360.0 / L["count"]
        layers.append({"layer": li, **L, "spacing_deg": step})
        for i in range(L["count"]):
            angle = (L["start_angle_deg"] + i * step) % 360.0
            can_id = next_id.get(L["bus"], FIRST_CAN_ID)
            next_id[L["bus"]] = can_id + 1
            if can_id > MAX_CAN_ID:
                raise SystemExit(f"{L['bus']}: CAN id {can_id} > {MAX_CAN_ID}, too many motors on one bus")
            motors.append({
                "id": f"L{li}@{fmt_angle(angle)}",
                "bus": L["bus"],
                "can_id": can_id,
                "layer": li,
                "angle_deg": round(angle, 3),
                "radius_mm": L["radius_mm"],
                "min_length_mm": MIN_LENGTH_MM,
                "max_length_mm": MIN_LENGTH_MM + L["length_mm"],
                "current_position_mm": START_POSITION_MM,
            })
    return {
        "units": "mm, degrees",
        "conventions": {
            "address": "L<layer>@<angle_deg>, e.g. L0@45",
            "angle": "0 deg = +X, counter-clockwise seen from above",
            "position": "height of the sphere above the plate; min_length_mm = down, max_length_mm = up",
        },
        "sphere_diameter_mm": 30,
        "layers": layers,
        "motors": motors,
    }


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("-o", "--output", default="motors.json")
    args = ap.parse_args()
    cfg = build()
    with open(args.output, "w") as f:
        json.dump(cfg, f, indent=2)
        f.write("\n")
    print(f"wrote {args.output}: {len(cfg['motors'])} motors in {len(cfg['layers'])} layers")
