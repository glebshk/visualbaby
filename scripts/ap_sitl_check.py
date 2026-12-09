#!/usr/bin/env python3
"""Fly ArduCopter SITL through ardupilot_to_ros2's link the way the mission node drives it.

No ROS and no Gazebo: this checks the MAVLink side of the bridge (health, GUIDED, arming, the
take-off command, position targets, yaw, LAND, disarm) against the real ArduCopter firmware.
Positions and targets are relative to home, as the bridge gives them to the mission.

With --relocate N it first flies N m north and lands there, then starts the checked flight from
that spot: home must move to it on arming, so the take-off point is (0, 0) although the EKF origin
is N m away (on the real drone the origin is wherever GPS first got a fix).

    # in an ArduPilot checkout at Copter-4.7.3 (the camera drone runs 4.7), after ./waf copter:
    build/sitl/bin/arducopter --model x -I0 --home 52.311,10.56,80,0 \
        --defaults Tools/autotest/default_params/copter.parm,<repo>/simulation/ardupilot/kameradrohne.parm
    python3 scripts/ap_sitl_check.py tcp:127.0.0.1:5760 --relocate 6

Passed on Copter-4.7.3 with kameradrohne.parm and on 4.6.2 with the defaults (2026-12-09).

Exits 0 when every step passed. Targets are sent at 10 Hz and at most 1 s of flight ahead, like
the mission's setpoints (aufdeckung.planning.mission._lead_limited).
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "ardupilot_to_ros2"))

from ardupilot_to_ros2.link import GUIDED, ApLink, heading_deg

RATE_HZ = 10.0
MAX_SPEED, MAX_CLIMB, LEAD_S = 2.0, 1.5, 1.0
YAW_DEG = 90.0
TOL_M = 0.5


class Check:
    def __init__(self, link: ApLink) -> None:
        self.link = link
        self.failed: list[str] = []
        self.t0 = time.monotonic()

    def say(self, text: str) -> None:
        print(f"[{time.monotonic() - self.t0:6.1f}s] {text}", flush=True)

    def result(self, ok: bool, what: str) -> bool:
        self.say(("PASS " if ok else "FAIL ") + what)
        if not ok:
            self.failed.append(what)
        return ok

    def wait(self, cond, timeout: float, what: str) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if cond():
                return self.result(True, what)
            time.sleep(0.1)
        return self.result(False, f"{what} (not within {timeout:.0f} s)")

    def up(self) -> tuple[float, float, float]:
        """North, east, up relative to home."""
        n, e, d = self.link.position() or (math.nan, math.nan, math.nan)
        return n, e, -d

    def take_off(self, alt: float) -> bool:
        """The mission node's start: a target at home on the ground, GUIDED, arm, climb."""
        link, st = self.link, self.link.state
        link.send_setpoint(0.0, 0.0, 0.0, YAW_DEG)
        link.set_guided(True)
        link.arm(True)
        self.wait(lambda: st.mode == GUIDED, 10, "GUIDED")
        if not self.wait(lambda: st.armed, 10, "armed"):
            return False
        # HOME_POSITION is sent when arming moves home; allow a few streamed messages more.
        self.wait(lambda: (p := self.up()) and math.hypot(p[0], p[1]) < TOL_M, 5,
                  "take-off point is home (0, 0)")
        p, raw = self.up(), self.link.state.ned
        self.say(f"start relative to home: {p[0]:.2f} {p[1]:.2f} {p[2]:.2f}; "
                 f"from the EKF origin: {raw[0]:.2f} {raw[1]:.2f} {-raw[2]:.2f}")
        if not self.fly_to((0.0, 0.0, alt), 40):
            return False
        return self.result(st.landed == "IN_AIR", f"landed state IN_AIR ({st.landed})")

    def land(self) -> None:
        st = self.link.state
        self.link.land()
        self.wait(lambda: st.mode == "LAND", 10, "LAND mode")
        self.wait(lambda: not st.armed, 60, "landed and disarmed")

    def fly_to(self, goal: tuple[float, float, float], timeout: float) -> bool:
        """Send lead-limited targets toward ``goal`` (north, east, up) until within TOL_M."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            p = self.up()
            d = [g - c for g, c in zip(goal, p, strict=True)]
            if math.dist(goal, p) < TOL_M:
                return self.result(True, f"reached N{goal[0]:.0f} E{goal[1]:.0f} up {goal[2]:.0f}: "
                                         f"at {p[0]:.2f} {p[1]:.2f} {p[2]:.2f}")
            h = math.hypot(d[0], d[1])
            f = min(1.0, MAX_SPEED * LEAD_S / h if h > 0 else 1.0,
                    MAX_CLIMB * LEAD_S / abs(d[2]) if d[2] else 1.0)
            if any(math.isnan(v) for v in p):
                f, p = 1.0, (0.0, 0.0, 0.0)
            self.link.send_setpoint(p[0] + f * d[0], p[1] + f * d[1], p[2] + f * d[2], YAW_DEG)
            time.sleep(1.0 / RATE_HZ)
        p = self.up()
        return self.result(False, f"reach N{goal[0]:.0f} E{goal[1]:.0f} up {goal[2]:.0f} within "
                                  f"{timeout:.0f} s: at {p[0]:.2f} {p[1]:.2f} {p[2]:.2f}, "
                                  f"mode {self.link.state.mode}, {self.link.state.landed}")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("url", nargs="?", default="tcp:127.0.0.1:5760")
    ap.add_argument("--side", type=float, default=8.0, help="square side (m)")
    ap.add_argument("--alt", type=float, default=5.0, help="flight altitude (m)")
    ap.add_argument("--relocate", type=float, default=0.0,
                    help="first fly this far north and land, then check from there (m)")
    args = ap.parse_args()

    link = ApLink(args.url)
    link.connect()
    c = Check(link)
    st = link.state
    c.wait(lambda: st.attitude is not None, 10, "attitude streaming")
    c.wait(lambda: st.landed != "UNKNOWN", 10, f"landed state reported ({st.landed})")
    h = st.health
    ready = c.wait(lambda: h.ned and h.globalpos and h.homepos and h.armable and h.gyro and h.acc and h.mag,
                   180, "health: gyro, acc, mag, ned, globalpos, homepos, armable")
    # LOCAL_POSITION_NED only starts once the EKF has an origin (GPS fix in SITL).
    c.wait(lambda: st.ned is not None, 10, "local position streaming")
    if not ready:
        c.say(f"health now: {h}")
        return 1

    if args.relocate:
        c.say(f"--- relocation: fly {args.relocate:.0f} m north and land there")
        if c.take_off(args.alt):
            c.fly_to((args.relocate, 0.0, args.alt), 60)
        c.land()
        n, e, _ = st.ned or (math.nan, math.nan, math.nan)
        c.result(abs(n - args.relocate) < 1.5,
                 f"landed {args.relocate:.0f} m north of the EKF origin ({n:.2f} {e:.2f})")
        c.say("--- checked flight from the new spot")

    if c.take_off(args.alt):
        s = args.side
        for n, e in ((s, 0.0), (s, s), (0.0, s), (0.0, 0.0)):
            if not c.fly_to((n, e, args.alt), 40):
                break
        hd = heading_deg(st.attitude) if st.attitude else math.nan
        c.result(abs((hd - YAW_DEG + 180) % 360 - 180) < 5, f"heading {hd:.1f} deg (sent {YAW_DEG:.0f})")
    c.land()
    p = c.up()
    c.result(math.hypot(p[0], p[1]) < 1.0, f"landed within 1 m of home: {p[0]:+.2f} {p[1]:+.2f}")
    link.close()
    print("\nALL PASSED" if not c.failed else "\nFAILED:\n  " + "\n  ".join(c.failed))
    return 1 if c.failed else 0


if __name__ == "__main__":
    sys.exit(main())
