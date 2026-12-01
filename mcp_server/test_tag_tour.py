#!/usr/bin/env python3
"""Hardware-free tests for tag_tour.py against the same simulated 2D floor as
test_plan_module.py: three AprilTags in a ring, a camera that runs LATENCY late.

    ELLAMA_SERIAL_PORT=/dev/none mcp_server/.venv/bin/python mcp_server/test_tag_tour.py
"""

import math
import sys
import tempfile
import threading
import time
import types
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import tag_tour as tt  # noqa: E402
import vision_drive as vd  # noqa: E402
from drive_lease import DriveLease  # noqa: E402
from operator_stop import OperatorStop  # noqa: E402
import recording  # noqa: E402

W, H, HFOV = 640, 480, 60.0
F_PX = (W / 2) / math.tan(math.radians(HFOV) / 2)
TAG_IN = 186.0 * 12.0 / F_PX     # a tag that fills 29% of the width at 12 in
IN_PER_S_PER_PWM = 0.2           # pwm 60 forward = 12 in/s
DEG_PER_S_PER_PWM_DIFF = 0.15    # spin at pwm 50 (diff 100) = 15 deg/s
FAILSAFE_S = 0.3
LATENCY = 0.3
vd.hfov_deg = lambda: (HFOV, "test")


class Sim:
    """x forward, y right (inches); heading in degrees, + = clockwise (right)."""

    def __init__(self, tags):
        self.lock = threading.Lock()
        self.x = self.y = self.h = 0.0
        self.l = self.r = 0.0
        self.last_cmd = 0.0
        self.tags = dict(tags)            # id -> (x, y)
        self.hist = [(time.monotonic(), 0.0, 0.0, 0.0)]
        self.drives = []                  # (left, right) from send_drive
        self.opstop = OperatorStop()
        self.rec_dir = tempfile.mkdtemp(prefix="tour_rec_")
        self.recorder = recording.Recorder(self.rec_dir)
        self.enc = types.SimpleNamespace(dist_l=0.0, dist_r=0.0, dist_avg=0.0)
        self.orient = types.SimpleNamespace(pitch=0.0, roll=0.0, yaw=0.0)
        self.alive = True
        threading.Thread(target=self._integrate, daemon=True).start()

    def send_drive(self, left, right):
        if self.opstop.latched:
            raise RuntimeError("operator stop is latched")
        with self.lock:
            self.l, self.r, self.last_cmd = left, right, time.monotonic()
            self.drives.append((left, right))

    def send_stop(self):
        with self.lock:
            self.l = self.r = 0.0

    def _integrate(self):
        last = time.monotonic()
        while self.alive:
            time.sleep(0.005)
            now = time.monotonic()
            dt = now - last
            last = now
            with self.lock:
                if now - self.last_cmd > FAILSAFE_S:
                    self.l = self.r = 0.0
                v = IN_PER_S_PER_PWM * (self.l + self.r) / 2.0
                self.h += DEG_PER_S_PER_PWM_DIFF * (self.l - self.r) * dt
                self.x += v * math.cos(math.radians(self.h)) * dt
                self.y += v * math.sin(math.radians(self.h)) * dt

    def bearing_to(self, tid):
        tx, ty = self.tags[tid]
        a = math.degrees(math.atan2(ty - self.x, tx - self.x)) - self.h
        return (a + 180) % 360 - 180

    def dist_to(self, tid):
        tx, ty = self.tags[tid]
        return math.hypot(tx - self.x, ty - self.y)

    def frame(self, now):
        out = []
        for tid, (tx, ty) in self.tags.items():
            rel = self.bearing_to(tid)
            d = self.dist_to(tid)
            if abs(rel) >= HFOV / 2 or d < 1:
                continue
            u = W / 2 + F_PX * math.tan(math.radians(rel))
            s = F_PX * TAG_IN / d / 2
            out.append((tid, (u, H / 2), [(u - s, 240 + s), (u + s, 240 - s),
                                          (u + s, 240 - s), (u - s, 240 - s)]))
        return out


class FakeVision:
    def __init__(self, sim):
        self.sim = sim
        self.lock = threading.Lock()
        self.cond = threading.Condition(self.lock)
        self.seq, self.result = 0, None
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while self.sim.alive:
            now = time.monotonic()
            tags = self.sim.frame(now - LATENCY)
            with self.cond:
                self.seq += 1
                self.result = {"seq": self.seq, "tags": tags, "size": (W, H),
                               "frame_t": now, "jpg": b""}
                self.cond.notify_all()
            time.sleep(1 / 30)

    def use(self, address=None, family=None):
        pass

    def touch(self):
        pass

    def status(self):
        return {"tags": []}

    def wait_new(self, after_seq, timeout_s):
        with self.cond:
            self.cond.wait_for(lambda: self.seq > after_seq, timeout_s)
            return self.result if self.seq > after_seq else None


class DeadVision:
    """The camera never delivers: every look sees nothing."""

    def __init__(self):
        self.lock = threading.Lock()
        self.seq = 0
        self.touches = 0

    def use(self, address=None, family=None):
        pass

    def touch(self):
        with self.lock:
            self.touches += 1

    def status(self):
        return {"tags": [], "note": "dark"}

    def wait_new(self, after_seq, timeout_s):
        time.sleep(min(timeout_s, 0.05))
        return None


def setup(tags, vision=None):
    sim = Sim(tags)

    def operator_stop(who="operator", reason=""):
        snap = sim.opstop.latch(who, reason)
        sim.send_stop()
        return snap

    ctx = types.SimpleNamespace(link=sim, LEASE=DriveLease(required=True),
                                OPSTOP=sim.opstop, operator_stop=operator_stop)
    tour = tt.Tour(ctx, vision=vision or FakeVision(sim))
    tour.ping("test page")
    return sim, ctx, tour


def visited_ids(tour):
    out = []
    for line in tour.log:
        if "running toward tag" in line:
            out.append(int(line.rsplit("tag", 1)[1]))
    return out


def test_ring_walk_visits_new_tags_in_order():
    sim, ctx, tour = setup({6: (40.0, 0.0), 7: (0.0, 40.0), 8: (-40.0, 0.0)})
    try:
        code, out = tour.start("test", width_pct=20, seek_pwm=70, max_legs=2)
        assert code == 200, out
        tour.thread.join(300)
        assert not tour.thread.is_alive(), "tour did not finish"
        st = tour.status()
        assert st["phase"] == "done", (st["phase"], st["note"], tour.log[-5:])
        assert st["legs_done"] == 2, st
        seen = visited_ids(tour)
        assert len(seen) == 2 and len(set(seen)) == 2, seen
        assert 6 in seen, seen    # tag 6 dead ahead is the first leg
    finally:
        sim.alive = False


def test_dark_camera_parks_after_blind_seeks():
    sim, ctx, tour = setup({6: (40.0, 0.0)}, vision=DeadVision())
    old_dark, old_burst = tt.DARK_MAX_BURSTS, tt.SEEK_BURST_S
    tt.DARK_MAX_BURSTS, tt.SEEK_BURST_S = 4, 0.3
    try:
        code, out = tour.start("test", max_legs=0)
        assert code == 200, out
        tour.thread.join(120)
        assert not tour.thread.is_alive(), "tour did not finish"
        st = tour.status()
        assert st["phase"] == "failed" and "parked" in st["note"], (st, tour.log[-5:])
        assert sim.drives, "blind seek bursts should have moved the wheels"
        assert tour.view.touches > 0, "reconnect re-touches the detector"
    finally:
        tt.DARK_MAX_BURSTS, tt.SEEK_BURST_S = old_dark, old_burst
        sim.alive = False


def test_stop_latches_and_ends_the_tour():
    sim, ctx, tour = setup({6: (40.0, 0.0)})
    try:
        code, out = tour.start("test", max_legs=0)
        assert code == 200, out
        time.sleep(4.0)
        assert tour.thread.is_alive(), "tour should still run with max_legs=0"
        code, out = tour.stop("test")
        assert code == 200, out
        tour.thread.join(30)
        assert not tour.thread.is_alive(), "tour did not stop"
        st = tour.status()
        assert st["phase"] == "stopped", (st, tour.log[-5:])
        assert ctx.OPSTOP.latched, "Stop latches the operator stop like the plan page"
    finally:
        sim.alive = False


def test_start_refuses_bad_input():
    sim, ctx, tour = setup({6: (40.0, 0.0)})
    try:
        for bad in ({"width_pct": 0.5}, {"width_pct": 200}, {"seek_pwm": 20},
                    {"seek_pwm": 200}, {"max_legs": -1}):
            code, out = tour.start("test", **bad)
            assert code == 400, (bad, out)
            assert tour.thread is None
        ctx.LEASE.release(tour.lease)                # give up the page lease
        tour.page.token = None
        code, out = tour.start("test", max_legs=1)
        assert code == 409 and tour.thread is None, out
    finally:
        sim.alive = False


if __name__ == "__main__":
    fails = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print("ok   ", name)
            except Exception as e:
                fails += 1
                print("FAIL ", name, repr(e)[:300])
    sys.exit(1 if fails else 0)