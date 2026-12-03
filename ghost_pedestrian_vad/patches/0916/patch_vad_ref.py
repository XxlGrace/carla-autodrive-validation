#!/usr/bin/env python3
"""Fix the VAD global-plan reference on CARLA 0.9.16 (Town05_Opt)."""
import io

P = "/root/autodl-tmp/third_party/Bench2DriveZoo/team_code/vad_b2d_agent.py"
s = io.open(P, encoding="utf-8").read()

if "VAD_REF_0916" in s:
    print("already patched")
    raise SystemExit(0)

START = "    def _init(self):"
END = "        self._route_planner = RoutePlanner"
i = s.find(START)
j = s.find(END, i)
assert i != -1 and j != -1, "anchors missing"

NEW = (
    "    def _init(self):\n"
    "        # VAD_REF_0916: on CARLA 0.9.16 the GNSS sensor reports latitude\n"
    "        # with the opposite sign to the leaderboard route GPS (0.9.13\n"
    "        # matched). _location_to_gps is patched to the map convention and\n"
    "        # Town05_Opt's OpenDRIVE geoReference is lat0=0, lon0=0, so the\n"
    "        # projection origin is fixed instead of the fragile fsolve.\n"
    "        self.lat_ref, self.lon_ref = 0.0, 0.0\n"
)

s = s[:i] + NEW + s[j:]
io.open(P, "w", encoding="utf-8").write(s)
print("patched ref")
