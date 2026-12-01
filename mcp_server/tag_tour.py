#!/usr/bin/env python3
"""tag-tour module: chain AprilTags into a driving loop using only the camera.

Registered by register(mcp, ctx) from robot_server. Page: GET /tour on the daemon,
linked from the operator page's Modules card.

One leg at a time, braked between phases:

  SEEK      step-turn right in short bursts (brake, settle, look) until a tag
            whose id differs from the one just left is in view
  AIM       spin onto it (vision_drive.center, as on the tag turn page)
  APPROACH  drive to it until it fills width_pct of the frame
            (vision_drive.toward with no ToF stop -- pure frame-width servo)

Then the next leg starts from SEEK, so the robot walks a ring of tags placed
around the room. No encoders, no IMU, no ToF: every move is a momentary
send_drive under the lease and guards (via vision_drive.Driver), steered by the
camera. The just-left tag id is excluded from SEEK so the tour cannot pace back
and forth; anything else it sees to the right is the next leg.

Camera loss is a pause-and-probe state, not a failure (this module is the demo
fallback). While frames are dark the tour keeps re-touching the detector, keeps
stepping right in short blind bursts -- the motion most likely to bring a tag
back into view -- and resumes the same leg when frames return. It parks itself,
braked, only after DARK_MAX_BURSTS of blindness. Forward approach never runs
blind: only the roughly-in-place seek bursts do.

Drive lease: held while the page is open (vision_drive.PageLease, holder
"tour"). Start is the go-ahead for the run; Stop latches the operator stop
(like the plan page: Resume on the operator page afterwards), which is also
what cuts a burst short. Close the page and within 3 s the robot is braked and
the lease released.
"""

import math
import sys
import threading
import time
from pathlib import Path

from starlette.requests import Request
from starlette.responses import HTMLResponse, JSONResponse

sys.path.insert(0, str(Path(__file__).resolve().parent))
import vision_drive as vd  # noqa: E402

HOLDER = "tour"
DEFAULT_WIDTH_PCT = 20.0
MIN_WIDTH_PCT, MAX_WIDTH_PCT = 2.0, 95.0
SEEK_PWM = 70
SEEK_BURST_S = 0.5        # one right-step: spin this long, then brake, settle, look
SEEK_SETTLE_S = 0.6       # still time before a frame counts (camera latency)
SWEEP_MAX_BURSTS = 30     # live-frame bursts before "no new tag to the right"
DARK_MAX_BURSTS = 90      # blind bursts (~2 min) before parking for good
RECONNECT_S = 3.0         # re-touch the detector this often while dark
TOWARD_PWM = 60
MAX_LEGS = 100
MAX_CONSECUTIVE_FAILURES = 3


def _tag_size(corners):
    """Perimeter of a tag's corners: bigger in frame = closer, like sight()."""
    return sum(math.dist(corners[k], corners[(k + 1) % 4]) for k in range(4))


def _num(v, lo, hi, default, kind=float):
    if v is None or v == "":
        return default
    try:
        v = kind(v)
    except (TypeError, ValueError):
        raise ValueError("must be a number, got %r" % (v,))
    if not lo <= v <= hi:
        raise ValueError("%g is outside %g..%g" % (v, lo, hi))
    return v


class Tour:
    def __init__(self, ctx, vision=None):
        self.ctx = ctx
        self._vision = vision          # None = the shared apriltag_module.VIEW
        self.lock = threading.Lock()
        self.thread = None
        self.stop_evt = threading.Event()
        self.phase = "idle"
        self.note = "press Start to walk the tags"
        self.target_id = None
        self.legs_done = 0
        self.max_legs = 0
        self.log = []
        self.page = vd.PageLease(ctx, HOLDER, self._log, on_quiet=self._quiet)

    @property
    def view(self):
        return self._vision if self._vision is not None else vd._vision()

    @property
    def lease(self):
        return self.page.token

    def _log(self, text):
        with self.lock:
            self.log.append(time.strftime("%H:%M:%S ") + text)
            self.log = self.log[-60:]

    def _set(self, **kw):
        with self.lock:
            for k, v in kw.items():
                setattr(self, k, v)

    def _mark(self, text):
        try:
            link = self.ctx.link
            if link is not None and getattr(link.recorder, "active", False):
                link.recorder.mark(link.enc, link.orient, "MARK", "tour: %s" % text)
        except Exception:
            pass    # recording must never break driving

    def ping(self, who, cam=None):
        self.view.use(cam or None)
        self.page.ping(who or "tour page")

    def watchdog(self):
        return self.page.watchdog()

    def _quiet(self):
        self.stop_evt.set()
        if self.thread is not None:
            self.thread.join(2.0)
        try:
            if self.ctx.link is not None:
                self.ctx.link.send_stop()
        except Exception:
            pass

    def start(self, who, width_pct=None, seek_pwm=None, max_legs=None):
        try:
            width = _num(width_pct, MIN_WIDTH_PCT, MAX_WIDTH_PCT, DEFAULT_WIDTH_PCT)
            pwm = _num(seek_pwm, vd.PWM_MIN, vd.PWM_MAX, SEEK_PWM, kind=int)
            legs = _num(max_legs, 0, MAX_LEGS, 1, kind=int)
        except ValueError as e:
            return 400, {"ok": False, "error": str(e)}
        with self.lock:
            if self.thread is not None and self.thread.is_alive():
                return 409, {"ok": False, "error": "a tour is already running"}
        if self.lease is None:
            return 409, {"ok": False, "error": "this page does not hold the drive lease: "
                         + (self.page.error or "open the page first")}
        if self.ctx.link is None:
            return 409, {"ok": False, "error": "no robot connected"}
        if self.ctx.OPSTOP.latched:
            return 409, {"ok": False, "error": "operator stop is latched: Resume on the operator page"}
        self.stop_evt.clear()
        self._set(phase="running", note="starting", target_id=None, legs_done=0,
                  max_legs=legs)
        params = {"width_pct": width, "seek_pwm": pwm, "max_legs": legs}
        t = threading.Thread(target=self._run, args=(params, who), name="tour", daemon=True)
        with self.lock:
            self.thread = t
        t.start()
        return 200, {"ok": True, "width_pct": width, "seek_pwm": pwm, "max_legs": legs}

    def stop(self, who):
        """Latch the operator stop (as on the plan page) and end the tour."""
        self.stop_evt.set()
        try:
            self.ctx.operator_stop(who, "tour Stop")
        except Exception:
            try:
                if self.ctx.link is not None:
                    self.ctx.link.send_stop()
            except Exception:
                pass
        self._log("Stop by %s (operator stop latched: Resume on the operator page)" % who)
        return 200, {"ok": True}

    def _run(self, params, who):
        drv = vd.Driver(self.ctx, self.lease, self.stop_evt, self._log, view=self.view,
                        status=lambda note, pwm=0: self._set(note=note))
        self._log("Tour by %s: approach to %.0f%%, step right, repeat%s"
                  % (who, params["width_pct"],
                     "" if params["max_legs"] else " until Stop"))
        self._mark("start by %s" % who)
        last_id, failures = None, 0
        try:
            while True:
                why = drv.halted()
                if why:
                    return self._end(False, why, drv)
                if params["max_legs"] and self.legs_done >= params["max_legs"]:
                    return self._end(True, "tour finished %d legs" % self.legs_done, drv)
                ok, tid, note = self._seek(drv, last_id, params)
                if not ok:
                    return self._end(note == "stopped", note, drv)
                self._set(target_id=tid)
                self._log("running toward tag %d" % tid)
                self._mark("leg %d: toward tag %d" % (self.legs_done + 1, tid))
                ok, note = vd.center(drv, tid)
                if not ok:
                    failures += 1
                    self._log("aim at tag %d failed: %s" % (tid, note))
                    if failures >= MAX_CONSECUTIVE_FAILURES:
                        return self._end(False, "stuck aiming: %s" % note, drv)
                    continue
                ok, note = vd.toward(drv, tid, params["width_pct"], None, TOWARD_PWM)
                if not ok:
                    failures += 1
                    self._log("approach to tag %d failed: %s" % (tid, note))
                    if failures >= MAX_CONSECUTIVE_FAILURES:
                        return self._end(False, "stuck approaching: %s" % note, drv)
                    continue
                failures = 0
                last_id = tid
                with self.lock:
                    self.legs_done += 1
                self._log("leg %d done: %s" % (self.legs_done, note))
                self._mark("leg %d done: tag %d" % (self.legs_done, tid))
        finally:
            self._quiet_inner(drv)

    def _end(self, ok, note, drv):
        self._mark("end: %s" % note)
        phase = "done" if ok else ("stopped" if note == "stopped" else "failed")
        self._set(phase=phase, note=note, target_id=None)
        return ok, note

    def _quiet_inner(self, drv):
        try:
            drv.brake()
        except Exception:
            pass

    def _seek(self, drv, last_id, params):
        """Step right in bursts until a tag other than last_id is in view.

        Returns (True, tag_id, note) or (False, note, note): "stopped" when the
        run was halted, anything else when the sweep or the dark budget ran out.
        Burst/brake/look cycles run the same whether frames are live or dark, so
        a dead camera still steps right -- the motion most likely to bring a tag
        back -- up to DARK_MAX_BURSTS before parking.
        """
        want = ("a tag" if last_id is None else "a tag other than %d" % last_id)
        bursts = dark_bursts = 0
        dark_since = None
        last_kick = 0.0
        look_after = 0.0
        seen_frames = 0
        while True:
            why = drv.halted()
            if why:
                drv.brake()
                return False, why, why
            # --- one right-step burst, re-sent like center() does ---
            t0 = time.monotonic()
            while time.monotonic() - t0 < SEEK_BURST_S:
                if drv.halted():
                    drv.brake()
                    return False, drv.halted(), drv.halted()
                err = drv.spin("right", params["seek_pwm"])
                if err:
                    drv.brake()
                    return False, "refused: " + err, "refused: " + err
                drv.status("looking right for %s (burst %d)" % (want, bursts + 1),
                           params["seek_pwm"])
                time.sleep(vd.RESEND_S)
            drv.brake()
            bursts += 1
            # --- settle, then look at frames taken after the robot stopped ---
            # (one code path for live and dark frames: dark looks just see nothing)
            found, saw_frame = self._look(drv, last_id, time.monotonic() + SEEK_SETTLE_S)
            if found is not None:
                return True, found, "tag %d" % found
            if saw_frame:
                dark_since = None
                if bursts >= SWEEP_MAX_BURSTS:
                    return False, "no %s after %d right steps" % (want, bursts), \
                        "no %s after %d right steps" % (want, bursts)
            else:
                now = time.monotonic()
                if dark_since is None:
                    dark_since = now
                    self._log("camera lost: holding, re-touching, still stepping right")
                if now - last_kick >= RECONNECT_S:
                    last_kick = now
                    try:
                        self.view.touch()
                    except Exception:
                        pass
                    self._set(note="camera lost, retrying (%ds), still stepping right"
                              % int(now - dark_since))
                dark_bursts += 1
                if dark_bursts >= DARK_MAX_BURSTS:
                    note = ("no camera frames for ~%d s: parked"
                            % int(DARK_MAX_BURSTS * (SEEK_BURST_S + SEEK_SETTLE_S)))
                    return False, note, note

    def _look(self, drv, last_id, look_after):
        """Newest settled frames: (tag_id or None, saw_any_frame)."""
        saw, checked, best = False, 0, None
        deadline = time.monotonic() + 2.0
        with drv.view.lock:
            seq = drv.view.seq
        while time.monotonic() < deadline and checked < 5:
            if drv.halted():
                break
            self.view.touch()
            res = drv.view.wait_new(seq, vd.RESEND_S)
            if res is None:
                continue
            seq = res["seq"]
            saw = True
            if (res.get("frame_t") or 0) < look_after:
                continue    # picture from before the brake: the robot was moving
            checked += 1
            tags = [t for t in (res.get("tags") or [])
                    if last_id is None or t[0] != last_id]
            if not tags:
                continue
            best = max(tags, key=lambda t: _tag_size(t[2]))[0]
            break
        return best, saw

    def status(self):
        hfov, src = vd.hfov_deg()
        with self.lock:
            out = {"phase": self.phase, "note": self.note, "target_id": self.target_id,
                   "legs_done": self.legs_done, "max_legs": self.max_legs,
                   "log": list(self.log),
                   "hfov_deg": hfov, "hfov_source": src}
        out["holding_lease"] = self.lease is not None
        out["lease_error"] = self.page.error
        out["drive_lease"] = self.ctx.LEASE.snapshot()
        out["operator_stop"] = self.ctx.OPSTOP.latched
        out["vision"] = self.view.status()
        return out


SESSION = None


def _watchdog_loop():
    while True:
        try:
            if SESSION is not None:
                SESSION.watchdog()
        except Exception:
            pass
        time.sleep(0.2)


def tag_tour_status() -> dict:
    """Read-only: the tag tour page's state, its drive lease and its log. Never drives;
    a tour is started from the /tour page, which holds the lease while it is open."""
    return SESSION.status()


def register(mcp, ctx):
    global SESSION
    SESSION = Tour(ctx)
    mcp.tool()(tag_tour_status)
    threading.Thread(target=_watchdog_loop, name="tour-watchdog", daemon=True).start()

    def who_of(request):
        return "tour page (%s)" % (request.client.host if request.client else "?")

    async def body_of(request):
        import json
        try:
            b = json.loads((await request.body()).decode() or "{}")
            return b if isinstance(b, dict) else {}
        except Exception:
            return {}

    @mcp.custom_route("/tour", methods=["GET"], include_in_schema=False)
    async def page(request: Request):
        return HTMLResponse(PAGE)

    @mcp.custom_route("/tour/state", methods=["GET"], include_in_schema=False)
    async def state(request: Request):
        SESSION.ping(who_of(request), request.query_params.get("cam"))
        return JSONResponse(SESSION.status())

    @mcp.custom_route("/tour/start", methods=["POST"], include_in_schema=False)
    async def start(request: Request):
        b = await body_of(request)
        code, out = SESSION.start(who_of(request), b.get("width_pct"),
                                  b.get("seek_pwm"), b.get("max_legs"))
        return JSONResponse(out, status_code=code)

    @mcp.custom_route("/tour/stop", methods=["POST"], include_in_schema=False)
    async def stop(request: Request):
        b = await body_of(request)
        code, out = SESSION.stop(who_of(request))
        return JSONResponse(out, status_code=code)


# Raw string: a "\n" here must reach the browser as backslash-n, not a line break
# inside a JavaScript string (that syntax error is what blanked the old /tag page).
PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>eLlama tag tour</title>
<style>body{font-family:system-ui,sans-serif;margin:12px;background:#161616;color:#e8e8e8}
h1{font-size:1.2em}h2{font-size:1em;margin-top:18px}
.view{position:relative;display:inline-block;width:min(92vw,640px)}
.view img{display:block;width:100%;min-height:120px;border:1px solid #3a3a3a;border-radius:8px;background:#1e1e1e}
.mid{position:absolute;top:0;bottom:0;left:50%;border-left:2px dashed #5aa0ff;opacity:.7}
#s,#lease{color:#9a9a9a}#b{font-size:1.4em;margin:8px 0}
input{font:inherit;padding:6px 10px;border-radius:8px;border:1px solid #3a3a3a;background:#1e1e1e;color:#e8e8e8;width:5em}
button{font:inherit;padding:10px 22px;margin:4px;border-radius:8px;border:0;color:#fff}
#go{background:#2e6b3a}#go:disabled{background:#3a3a3a;color:#888}#stop{background:#c62828}
pre{white-space:pre-wrap;color:#c8c8c8}</style></head><body>
<h1>Tag tour: walk a ring of tags on the camera alone</h1>
<p>Camera: <input id=cam size=22 placeholder="phone URL (blank = auto)">
Width %: <input id=wid size=4 value=20> Seek pwm: <input id=spwm size=4 value=70>
Legs (0 = until Stop): <input id=legs size=4 value=0></p>
<p><button id=go disabled>Start</button> <button id=stop>Stop</button></p>
<p id=lease>checking the drive lease&hellip;</p>
<div class=view><img id=f alt="tags appear here once the camera connects"><div class=mid></div></div>
<p id=b>&nbsp;</p>
<p id=s>enter the camera address&hellip;</p>
<h2>What this tour did</h2>
<pre id=log>(nothing yet)</pre>
<script>
const $ = id => document.getElementById(id);
async function post(p, b){
  const r = await fetch(p, {method:'POST', headers:{'content-type':'application/json'}, body: JSON.stringify(b)});
  try { return await r.json(); } catch (e) { return {}; }
}
$('go').onclick = async () => {
  const b = await post('/tour/start', {width_pct: parseFloat($('wid').value),
    seek_pwm: parseInt($('spwm').value), max_legs: parseInt($('legs').value)});
  if (b && b.ok === false) $('s').textContent = 'Start refused: ' + (b.error || '?');
};
$('stop').onclick = () => post('/tour/stop', {});
let streaming = '';
async function tick(){
  const cam = $('cam').value.trim();
  try {
    const r = await fetch('/tour/state?cam=' + encodeURIComponent(cam), {cache:'no-store'});
    const s = await r.json();
    const l = s.drive_lease || {};
    $('lease').textContent = s.holding_lease
      ? 'This page holds the drive lease (released when you close it).'
      : 'No drive lease: ' + (s.lease_error || 'not taken yet');
    $('go').disabled = !s.holding_lease || s.phase === 'running' || !cam && !(s.vision || {}).frame_age_s;
    const t = s.target_id;
    $('b').textContent = s.phase + (s.max_legs ? ' (leg ' + (s.legs_done + 1) + ' of ' + s.max_legs + ')' : ' (leg ' + (s.legs_done + 1) + ')')
      + (t === null || t === undefined ? '' : ': running toward tag ' + t);
    $('s').textContent = s.note + (s.operator_stop ? '  (operator stop latched: Resume on the operator page)' : '');
    if (s.log && s.log.length) $('log').textContent = s.log.join('\n');
    if (cam && streaming !== cam) { streaming = cam; $('f').src = '/apriltag/stream.mjpg?t=' + Date.now(); }
  } catch (e) { $('s').textContent = 'daemon not answering'; }
}
$('f').addEventListener('error', () => { streaming = ''; });
setInterval(tick, 500); tick();
</script></body></html>"""
