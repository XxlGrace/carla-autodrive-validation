#!/usr/bin/env python3
"""CARLA 0.9.16 IMU compass is offset by 180 deg vs the 0.9.13 convention."""
import io

P = "/root/autodl-tmp/third_party/Bench2DriveZoo/team_code/vad_b2d_agent.py"
s = io.open(P, encoding="utf-8").read()

if "VAD_COMPASS_0916" in s:
    print("already patched")
    raise SystemExit(0)

OLD = "        compass = input_data['IMU'][1][-1]\n"
NEW = (
    "        compass = input_data['IMU'][1][-1]\n"
    "        if os.environ.get(\"VAD_COMPASS_0916\") == \"1\":  # VAD_COMPASS_0916\n"
    "            # 0.9.16 compass = 0.9.13 compass + pi for the same ego yaw.\n"
    "            compass = compass - math.pi\n"
)
assert OLD in s
s = s.replace(OLD, NEW, 1)
io.open(P, "w", encoding="utf-8").write(s)
print("patched compass")
