#!/usr/bin/env python3
"""voice-to-motion module: text in, drive tool calls out, via llama-router.

Registered by register(mcp, ctx) from robot_server. Page: GET /voice on the daemon,
linked from the operator page's Modules card.

The operator types a command ("go forward two feet") and presses Send. The daemon
sends the text to the chat model on llama-router with the drive tools, runs the
model's tool calls in-process via CTX (filling the per-command lease server-side),
and returns the chain for the demo display: text -> model -> tool calls -> results.

Pressing Send is the go-ahead for that one command (standing order, stated on the
page), plus a dry-run toggle that shows the model's tool calls without driving.
The hub STOP latch still wins over everything.

STT is a later slice: it will supply a transcript string to POST /voice/command,
which already accepts {text}. The text box stays as the fallback.
"""

import asyncio
import json
import os
import re
import sys
import threading
import time
import urllib.request
import uuid
from pathlib import Path

from starlette.requests import Request
from starlette.responses import HTMLResponse, JSONResponse

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ollama_bridge as _ob  # noqa: E402

HOLDER = "voice"
MAX_TEXT_CHARS = 500

CTX = None
_lock = threading.Lock()  # one voice command at a time; a second gets 409 busy

_progress_lock = threading.Lock()
_progress = {"id": None}  # latest run snapshot; the page polls it


def _emit_progress(run_id, **patch):
    with _progress_lock:
        if _progress.get("id") == run_id:
            _progress.update(patch)


def _clean(messages):
    """Scrub messages before they go back to the router: strip the private
    _-keys the live page uses, and give replayed assistant tool calls the
    OpenAI "type": "function" the router's validator requires (it 400s the
    second round without it)."""
    out = []
    for m in messages:
        if not isinstance(m, dict):
            out.append(m)
            continue
        m = {k: v for k, v in m.items() if not k.startswith("_")}
        tcs = m.get("tool_calls")
        if isinstance(tcs, list):
            fixed = []
            for tc in tcs:
                if isinstance(tc, dict) and "function" in tc and "type" not in tc:
                    tc = dict(tc)
                    tc["type"] = "function"
                fixed.append(tc)
            m["tool_calls"] = fixed
        out.append(m)
    return out


def _post_chat(payload, timeout=300):
    """One non-streaming chat POST. Returns (data, dropped_extras).

    Extra knobs a backend 400-names are stripped and the call retried, Raven
    style; transient 404/429/5xx are retried as-is. Anything else raises
    _ChatFailed carrying whatever was already dropped, so the page can say
    the knob was rejected instead of showing a bare 400.
    """
    url, key, _src = _ob._router_settings()
    if not url or not key:
        raise _ChatFailed("no router credentials (need LLAMA_ROUTER_BASE_URL and "
                          "LLAMA_ROUTER_API_KEY, or ~/raven/.env)")
    dropped = []
    for attempt in range(4):
        req = urllib.request.Request(
            url + "/chat/completions", json.dumps(payload).encode(),
            {"Content-Type": "application/json",
             "Authorization": "Bearer " + key})
        try:
            with urllib.request.urlopen(req, timeout=timeout) as r:
                return json.load(r), dropped
        except urllib.error.HTTPError as e:
            try:
                detail = e.read()[:500].decode(errors="replace")
            except Exception:
                detail = ""
            if e.code == 400:
                named = [k for k in ("reasoning_effort", "enable_thinking")
                         if k in payload and k in detail]
                if named:
                    for k in named:
                        payload.pop(k, None)
                        dropped.append(k)
                    continue
            if e.code in (404, 429, 500, 502, 503, 504) and attempt < 3:
                time.sleep(2 * (attempt + 1))
                continue
            raise _ChatFailed("router HTTP %s: %s" % (e.code, detail[:300]),
                              dropped)
        except Exception as e:
            raise _ChatFailed("router call failed: %s" % e, dropped)
    raise _ChatFailed("router call failed after retries", dropped)


def _chat(messages, tools, model=None, extras=None):
    """One chat round. Patched by tests; live it is the router call.

    model/extras are the page levers; dropped extras ride home on the
    message as _dropped for the settings display.
    """
    payload = {"model": model or model_name(),
               "messages": _clean(messages), "tools": tools}
    payload.update(extras or {})
    data, dropped = _post_chat(payload)
    msg = data["choices"][0]["message"]
    try:
        import trace as _tr
        _tr.event("model", model=payload["model"],
                  purpose="chat", dropped_extras=dropped,
                  prompt_tokens=((data.get("usage") or {}).get("prompt_tokens")),
                  completion_tokens=((data.get("usage") or {}).get("completion_tokens")))
    except Exception:
        pass
    return {"role": "assistant", "content": msg.get("content") or "",
            "tool_calls": msg.get("tool_calls") or [], "_dropped": dropped}


def _new_stream_state():
    return {"content": [], "reasoning": [], "calls": {}}


def _apply_delta(st, delta):
    """Fold one streamed delta into state. Pure; unit-tested with canned deltas."""
    if not isinstance(delta, dict):
        return
    c = delta.get("content")
    if isinstance(c, str) and c:
        st["content"].append(c)
    rc = delta.get("reasoning_content")
    if isinstance(rc, str) and rc:
        st["reasoning"].append(rc)
    for tc in delta.get("tool_calls") or []:
        if not isinstance(tc, dict):
            continue
        try:
            idx = int(tc.get("index", 0))
        except (TypeError, ValueError):
            idx = 0
        slot = st["calls"].setdefault(idx, {"id": None, "name": "", "args": []})
        if tc.get("id"):
            slot["id"] = tc["id"]
        fn = tc.get("function") or {}
        if isinstance(fn, dict):
            if fn.get("name"):
                slot["name"] = fn["name"]
            if isinstance(fn.get("arguments"), str):
                slot["args"].append(fn["arguments"])


def _stream_state_to_msg(st):
    calls = []
    for idx in sorted(st["calls"]):
        slot = st["calls"][idx]
        calls.append({"id": slot["id"] or ("stream-%d" % idx),
                      "function": {"name": slot["name"],
                                   "arguments": "".join(slot["args"])}})
    thinking = "".join(st["reasoning"]) or "".join(st["content"])
    return {"role": "assistant", "content": "".join(st["content"]),
            "tool_calls": calls, "_thinking": thinking}


def _stream_chat(messages, on_delta, model=None, extras=None, tools=None):
    """Streaming chat round: forward thinking/content deltas live, reassemble
    tool calls. Raises on anything unexpected; the caller falls back to _chat."""
    url, key, _src = _ob._router_settings()
    if not url or not key:
        raise RuntimeError("no router credentials for streaming")
    body = json.dumps({"model": model or model_name(),
                       "messages": _clean(messages),
                       "tools": VOICE_TOOLS if tools is None else tools,
                       "stream": True,
                       **(extras or {})}).encode()
    req = urllib.request.Request(
        url + "/chat/completions", body,
        {"Content-Type": "application/json", "Authorization": "Bearer " + key})
    try:
        resp = urllib.request.urlopen(req, timeout=300)
    except Exception as e:
        raise RuntimeError("stream open failed: %s" % e)
    st = _new_stream_state()
    last_thinking = ""
    try:
        for raw in resp:
            line = (raw.decode(errors="replace") if isinstance(raw, bytes)
                    else str(raw)).strip()
            if not line.startswith("data:"):
                continue
            payload = line[5:].strip()
            if payload == "[DONE]":
                break
            try:
                obj = json.loads(payload)
            except ValueError:
                continue
            for choice in obj.get("choices") or []:
                if not isinstance(choice, dict):
                    continue
                _apply_delta(st, choice.get("delta") or {})
                thinking = "".join(st["reasoning"]) or "".join(st["content"])
                if thinking != last_thinking:
                    last_thinking = thinking
                    on_delta(thinking)
                if choice.get("finish_reason"):
                    break
    finally:
        try:
            resp.close()
        except Exception:
            pass
    msg = _stream_state_to_msg(st)
    if not msg["content"] and not msg["tool_calls"]:
        raise RuntimeError("stream returned nothing usable")
    return msg


def _chat_round(messages, emit_thinking=None, model=None, extras=None,
                tools=None):
    """One chat round. With a watcher (emit_thinking given) try streaming so
    the page shows thinking live; anything odd falls back to the one-shot call.
    Without a watcher it is exactly the old one-shot path."""
    tools = VOICE_TOOLS if tools is None else tools
    if emit_thinking is None:
        return _chat(messages, tools, model=model, extras=extras), False
    try:
        return _stream_chat(messages, emit_thinking, model, extras, tools), True
    except Exception:
        msg = _chat(messages, tools, model=model, extras=extras)
        if msg.get("content"):
            emit_thinking(msg.get("content"))
        return msg, False


def model_name():
    return _ob.MODEL


def voice_models():
    """Models offered on the page dropdown, as {name, usable} dicts.

    usable is True (measured a real tool call), False (measured prose or
    refusal instead), or None (untested -- selectable, fails honestly if it
    cannot). Explicit ELLAMA_VOICE_MODELS (comma-separated) wins when set, all
    untested. Otherwise the live router list, default first. Never raises.
    """
    extra = [n.strip() for n in os.environ.get("ELLAMA_VOICE_MODELS", "").split(",")
             if n.strip()]
    if extra:
        names = [model_name()] + [n for n in extra if n != model_name()]
        return [{"name": n, "usable": True if n == model_name() else None}
                for n in names]
    now = time.monotonic()
    with _models_lock:
        if _models_cache["names"] and now - _models_cache["at"] < _MODELS_TTL_S:
            cached = list(_models_cache["names"])
        else:
            cached = None
    if cached is None:
        try:
            cached = _router_tag_names()
        except Exception:
            cached = []
        with _models_lock:
            _models_cache.update(at=now, names=cached)
    support = _support_map()
    out = [{"name": model_name(), "usable": True}]
    for n in cached:
        if n != model_name():
            out.append({"name": n, "usable": support.get(n)})
    return out


# Measured on this router with a one-round "call the ping tool" probe:
# True = emitted a real tool call, False = prose/400 instead. Everything else
# is untested (usable None) until the page's check button probes it.
MEASURED_SUPPORT = {
    "RedHatAI/Qwen3.8-27B-INT4": True,
    "Qwen3.8-Flash-Next-oQ4e-mtp": True,
    "llama3.2:3b": False,
    "qwen2.5-instruct:1.5b": False,
}
_SUPPORT_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                             ".voice_tool_support.json")
_check_lock = threading.Lock()
_check_progress = {"running": False, "done": 0, "total": 0}


def _load_support():
    try:
        with open(_SUPPORT_FILE, encoding="utf-8") as f:
            data = json.load(f)
        return {k: bool(v.get("ok")) for k, v in data.items()
                if isinstance(v, dict)}
    except (OSError, ValueError):
        return {}


def _save_support(probed):
    try:
        merged = _load_support()
        merged.update(probed)
        tmp = _SUPPORT_FILE + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump({k: {"ok": v} for k, v in merged.items()}, f)
        os.replace(tmp, _SUPPORT_FILE)
    except OSError:
        pass


def _support_map():
    known = dict(MEASURED_SUPPORT)
    known.update(_load_support())
    return known


def _probe_tool_support(model):
    """One-round tool-call probe. True = it called the tool, False = prose or
    refusal instead. Raises on network/timeout -- that is unknown, not broken.
    """
    payload = {"model": model,
               "messages": [{"role": "system",
                             "content": "You are a tool-calling test."},
                            {"role": "user",
                             "content": "Call the ping tool now with reason "
                                        "\"test\", then reply done."}],
               "tools": [{"type": "function", "function": {
                   "name": "ping",
                   "description": "Test tool. Call it when asked.",
                   "parameters": {"type": "object",
                                  "properties": {"reason": {"type": "string"}},
                                  "required": ["reason"]}}}]}
    data, _dropped = _post_chat(payload, timeout=30)
    msg = (data.get("choices") or [{}])[0].get("message") or {}
    return bool(msg.get("tool_calls"))


def _check_worker(names):
    """Probe every name, cache the verdicts. Runs in a thread; never raises."""
    probed = {}
    with _check_lock:
        _check_progress.update(running=True, done=0, total=len(names))
    try:
        for n in names:
            try:
                probed[n] = _probe_tool_support(n)
            except _ChatFailed as e:
                if "400" in str(e):
                    probed[n] = False
                # else: unknown -- leave uncached, do not condemn on infra
            except Exception:
                pass
            with _check_lock:
                _check_progress["done"] += 1
        if probed:
            _save_support(probed)
    finally:
        with _check_lock:
            _check_progress.update(running=False)


_models_lock = threading.Lock()
_models_cache = {"at": 0.0, "names": []}
_MODELS_TTL_S = 300.0
_NON_CHAT = ("embed", "rerank", "guardian", "modernbert", "vl-")


def _router_tag_names():
    """Group + individual model names from the router's /api/tags. Raises on
    any failure; voice_models() turns that into the default-only fallback."""
    url, key, _src = _ob._router_settings()
    if not url or not key:
        raise RuntimeError("no router credentials")
    base = url.rstrip("/")
    if base.endswith("/v1"):
        base = base[:-3]
    req = urllib.request.Request(base + "/api/tags",
                                 headers={"Authorization": "Bearer " + key},
                                 method="GET")
    with urllib.request.urlopen(req, timeout=10) as r:
        data = json.load(r)
    groups, singles = [], []
    for m in data.get("models", []) or []:
        if not isinstance(m, dict):
            continue
        name = m.get("name") or ""
        if not name or any(s in name.lower() for s in _NON_CHAT):
            continue
        if (m.get("details") or {}).get("family") == "group":
            if name not in groups:
                groups.append(name)
        elif name not in singles:
            singles.append(name)
    return sorted(groups) + sorted(singles)


EFFORTS = ["default", "low", "minimal", "off"]


def _extras_for_effort(effort):
    """Thinking knob -> router payload extras. 'default' sends nothing."""
    if effort == "low":
        return {"reasoning_effort": "low"}
    if effort == "minimal":
        return {"reasoning_effort": "minimal"}
    if effort == "off":
        return {"enable_thinking": False}
    return {}


class _ChatFailed(Exception):
    def __init__(self, message, dropped=()):
        super().__init__(message)
        self.dropped = list(dropped)


# OpenAI function tools offered to the model. The lease token is filled in
# server-side, so the model never sees it; confirmed_* arrive already true via
# autoconfirm, matching ollama_bridge's standing order. Schemas mirror the
# drive_tools / admin_tools signatures.
VOICE_TOOLS = [
    {"type": "function", "function": {
        "name": "drive_distance",
        "description": "Closed-loop straight-line move by wheel encoders. "
                       "direction is forward or reverse, distance_inches positive, "
                       "pwm 41 minimum and 120 maximum: slowly 50-60, "
                       "normally 70-80, quickly 90-120.",
        "parameters": {"type": "object", "properties": {
            "distance_inches": {"type": "number"},
            "direction": {"type": "string", "enum": ["forward", "reverse"]},
            "pwm": {"type": "integer"},
            "encoder": {"type": "string", "enum": ["both", "left", "right"]},
            "confirmed_safe": {"type": "boolean"}}, "required": ["distance_inches", "direction", "pwm"]}}},
    {"type": "function", "function": {
        "name": "turn_degrees",
        "description": "Closed-loop spin in place by IMU yaw. direction left is "
                       "counter-clockwise seen from above. Spins need far more PWM "
                       "than straight moves: pwm 75 minimum and 150 maximum "
                       "(server caps wheels at 125): slowly 75-85, normally 90-110, "
                       "quickly 120-150.",
        "parameters": {"type": "object", "properties": {
            "degrees": {"type": "number"},
            "direction": {"type": "string", "enum": ["left", "right"]},
            "pwm": {"type": "integer"},
            "confirmed_safe": {"type": "boolean"}}, "required": ["degrees", "direction", "pwm"]}}},
    {"type": "function", "function": {
        "name": "drive_arc",
        "description": "Closed-loop curved drive to radius_inches (robot centre) until "
                       "the IMU reports degrees turned. travel forward or reverse. "
                       "pwm is the average wheel command, 60 minimum and 120 maximum: "
                       "slowly 65-75, normally 75-90, quickly 95-120.",
        "parameters": {"type": "object", "properties": {
            "radius_inches": {"type": "number"},
            "degrees": {"type": "number"},
            "direction": {"type": "string", "enum": ["left", "right"]},
            "pwm": {"type": "integer"},
            "travel": {"type": "string", "enum": ["forward", "reverse"]},
            "confirmed_safe": {"type": "boolean"}},
            "required": ["radius_inches", "degrees", "direction", "pwm"]}}},
    {"type": "function", "function": {
        "name": "drive_until_range",
        "description": "Drive toward whatever the forward range sensor sees until its "
                       "median reads target_mm, then stop.",
        "parameters": {"type": "object", "properties": {
            "target_mm": {"type": "number"},
            "pwm": {"type": "integer"},
            "confirmed_safe": {"type": "boolean"}}, "required": ["target_mm", "pwm"]}}},
    {"type": "function", "function": {
        "name": "jog",
        "description": "Open-loop timed drive at exactly (left_pwm, right_pwm) for "
                       "duration_s seconds, then stop. Both the same drives straight; "
                       "opposite signs spin in place.",
        "parameters": {"type": "object", "properties": {
            "left_pwm": {"type": "integer"},
            "right_pwm": {"type": "integer"},
            "duration_s": {"type": "number"},
            "confirmed_safe": {"type": "boolean"}},
            "required": ["left_pwm", "right_pwm", "duration_s"]}}},
    {"type": "function", "function": {
        "name": "stop",
        "description": "Brake now. Use for 'stop'.",
        "parameters": {"type": "object", "properties": {}}}},
    {"type": "function", "function": {
        "name": "read_telemetry",
        "description": "Read-only: encoder counts, distance/heading since zero_odometry, "
                       "latest IMU sample. For checking state before acting.",
        "parameters": {"type": "object", "properties": {}}}},
    {"type": "function", "function": {
        "name": "sensors",
        "description": "Read-only: every sensor stream actually transmitting and which "
                       "drive tools require. For checking what the robot can do.",
        "parameters": {"type": "object", "properties": {}}}},
    {"type": "function", "function": {
        "name": "read_range",
        "description": "Read-only: distance to the closest thing the forward sensors see.",
        "parameters": {"type": "object", "properties": {}}}},
    {"type": "function", "function": {
        "name": "guards",
        "description": "Read-only: the tilt guard state. For checking whether motion is allowed.",
        "parameters": {"type": "object", "properties": {}}}},
]

PROPS_BY_NAME = {t["function"]["name"]: t["function"]["parameters"].get("properties", {})
                 for t in VOICE_TOOLS}

# Voice interaction contract (both modes): the operator may command, ask, or
# just talk. This overrides the always-act rule above for voice runs.
VOICE_INTERACTION = """VOICE CHAT: the operator may command, ask, or just talk -- decide which.
A command ("drive forward", "spin left", "stop", "back up") -> always make the
drive tool call, never just say you will. Put ALL drive calls for the whole
command in ONE round ("do a square" = 8 calls at once), never split one command
across rounds. A question about the robot ("what
does the imu say?", "can you see anything?") -> use the read tools, then
answer in one short line. Anything physically impossible for a wheeled ground
robot (leaving the ground, flying, swimming) -> reply with exactly "CANNOT:
<one short witty line>" and make NO tool call; name a close drivable
alternative in the same line when there is one. Anything else -> one short
friendly reply, no tools needed. Never state a sensor reading unless it came
back from a tool call in this conversation."""

# Demo mode (operator watching the robot): timed jog guesses, no sensor
# checks gating motion. jog spins: left-backward + right-forward turns left,
# mirrored right.
DEMO_SYSTEM = """DEMO MODE: the operator is standing next to the robot watching it, so
drive with NO sensor checks -- never refuse for missing or silent sensors.
Convert every motion request into a timed jog guess and say plainly that it
was a guess, e.g. "drive forward at a medium speed for a couple seconds" ->
jog(left_pwm=70, right_pwm=70, duration_s=2).
Speed words: slow = 50, medium = 70, fast = 100; spins need more, medium spin
= 85. "a moment" = 1s, "a couple seconds" = 2s, "a few seconds" = 3s.
Forward = both positive, back = both negative, spin left = left negative and
right positive, spin right = the mirror. A request in degrees or inches with no
sensor to measure it (e.g. "spin left 90 degrees") still runs as a timed spin
guess -- never refuse it, just say it was a guess.
Questions get read-tool answers and chatter gets a brief reply, as usual;
those never need motion and never block it."""

DEMO_TOOL_NAMES = ("jog", "stop", "read_telemetry", "sensors", "read_range",
                   "guards")
DEMO_TOOLS = [t for t in VOICE_TOOLS if t["function"]["name"] in DEMO_TOOL_NAMES]

# Instant refusal screen: anti-gravity verbs that never need a model round.
# Deliberately NOT fly (means "fast") and NOT flip (means "turn around").
_IMPOSSIBLE_WORDS = {"hop": "hop", "hops": "hop", "hopping": "hop",
                     "jump": "jump", "jumps": "jump", "jumping": "jump",
                     "levitate": "levitate", "levitates": "levitate",
                     "levitating": "levitate", "teleport": "teleport",
                     "teleports": "teleport", "teleporting": "teleport"}
_IMPOSSIBLE_RE = re.compile(
    r"\b(" + "|".join(sorted(_IMPOSSIBLE_WORDS, key=len, reverse=True)) +
    r"|in the air|off the ground)\b", re.IGNORECASE)


def _instant_refusal(text):
    """A one-line refusal for obviously impossible requests, or None.

    No model call, no thinking, no motion -- the page shows it immediately.
    """
    m = _IMPOSSIBLE_RE.search(text or "")
    if not m:
        return None
    word = m.group(1).lower()
    what = _IMPOSSIBLE_WORDS.get(word, "leave the ground")
    return "Can't %s \u2014 I'm wheels, not legs." % what


def _refusal_of(reply):
    """A model CANNOT: verdict line, or None. Ends the run with no followup."""
    if isinstance(reply, str):
        s = reply.lstrip()
        if s[:7].upper() == "CANNOT:":
            return s[7:].strip() or "that is not something I can do"
    return None

DEMO = {"on": False, "saved_policy": None, "saved_guard": None,
        "policy_applied": False, "guard_applied": False}

# Drive tools need the lease token; read tools and stop do not.
LEASED = {"drive_distance", "turn_degrees", "drive_arc", "drive_until_range", "jog"}


def describe(name, args):
    """One plain-language line per tool call for the demo display."""
    try:
        if name == "drive_distance":
            return "%s %g in at PWM %s" % (args.get("direction"), args.get("distance_inches"),
                                           args.get("pwm"))
        if name == "turn_degrees":
            return "spin %s %g deg at PWM %s" % (args.get("direction"), args.get("degrees"),
                                                args.get("pwm"))
        if name == "drive_arc":
            return "arc %s %g deg radius %g in at PWM %s%s" % (
                args.get("direction"), args.get("degrees"), args.get("radius_inches"),
                args.get("pwm"), " backing up" if args.get("travel") == "reverse" else "")
        if name == "drive_until_range":
            return "approach to %g mm at PWM %s" % (args.get("target_mm"), args.get("pwm"))
        if name == "jog":
            return "jog (%s, %s) for %s s" % (args.get("left_pwm"), args.get("right_pwm"),
                                             args.get("duration_s"))
        if name in ("stop", "read_telemetry", "sensors", "read_range", "guards"):
            return name
    except (TypeError, ValueError):
        pass
    return "%s(%s)" % (name, json.dumps(args))


def _show_messages(messages, limit=4000):
    """Messages as sent to the model, with over-long contents capped for display."""
    out = []
    for m in messages:
        m = dict(m)
        if isinstance(m.get("content"), str) and len(m["content"]) > limit:
            m["content"] = (m["content"][:limit]
                            + "...[%d chars total]" % len(m["content"]))
        out.append(m)
    return out


def _dispatch(name, args, lease, demo=False):
    """Run one model-requested tool call in-process. Returns a JSONable result.

    In demo mode (operator watching) jog runs open-loop: require_telemetry is
    forced false server-side, the model never sees the parameter.
    """
    fn = getattr(CTX, name, None)
    if fn is None or name not in PROPS_BY_NAME:
        return {"ok": False, "error": "no such tool %s. Use only the tools you were given." % name}
    call = dict(args)
    if name in LEASED:
        call["lease"] = lease
    try:
        kwargs = {k: v for k, v in call.items()
                  if k in PROPS_BY_NAME[name] or (name in LEASED and k == "lease")}
        if demo and name == "jog":
            kwargs["require_telemetry"] = False
        out = fn(**kwargs)
    except TypeError as e:
        return {"ok": False, "error": "bad arguments for %s: %s" % (name, e)}
    except Exception as e:
        return {"ok": False, "error": repr(e)}
    if isinstance(out, dict):
        return out
    return {"ok": True, "result": out}


def _run_text(text, who, dry_run, progress=None, model=None, effort="default",
              demo=False):
    """Sync core: chat rounds + dispatch. Returns the response dict.

    Tests call this directly with _chat patched; the route wraps it in to_thread.
    With progress=emit (a fn taking **patch) it reports stages for the live page:
    sent, thinking, decided, driving; the final out is returned, not emitted.
    model/effort are the page levers; unknown efforts fall back to default.
    demo=True offers only jog+stop with a no-sensor-checks prompt addendum.
    """
    model_used = (model.strip() if isinstance(model, str) and model.strip()
                  else model_name())
    effort = effort if effort in EFFORTS else "default"
    extras = _extras_for_effort(effort)
    tools = DEMO_TOOLS if demo else VOICE_TOOLS
    system = _ob.SYSTEM + "\n\n" + VOICE_INTERACTION
    if demo:
        system += "\n\n" + DEMO_SYSTEM
    messages = [{"role": "system", "content": system},
                {"role": "user", "content": text}]
    tool_calls, results, acted = [], [], False
    lease = None
    round_s = []
    dropped_all = []
    t_cmd = time.monotonic()
    watcher = progress is not None

    def settings():
        return {"model": model_used, "effort": effort,
                "extras_dropped": sorted(set(dropped_all)), "demo": demo}

    def emit(**patch):
        if progress is not None:
            try:
                progress(**patch)
            except Exception:
                pass

    emit(stage="sent", thinking="", tool_calls=[], results=[],
         request={"messages": _show_messages(messages),
                  "tools": [t["function"]["name"] for t in tools]})

    def meta():
        """Timing plus the exact request payload, for the demo display."""
        return {"timing": {"model_s": round(sum(round_s), 2),
                           "total_s": round(time.monotonic() - t_cmd, 2),
                           "rounds_s": [round(r, 2) for r in round_s]},
                "request": {"messages": _show_messages(messages),
                            "tools": tools}}

    instant = _instant_refusal(text)
    if instant is not None:
        emit(stage="sent", thinking="", tool_calls=[], results=[],
             request={"messages": _show_messages(messages),
                      "tools": [t["function"]["name"] for t in tools]})
        try:
            import trace as _tr
            _tr.event("voice", text=text, model=model_used, dry_run=dry_run,
                      tool_calls=[], acted=False, refused=True)
        except Exception:
            pass
        return {"ok": False, "model": model_used, "text": text, "dry_run": dry_run,
                "tool_calls": [], "results": [], "refused": True,
                "reply": instant, "error": instant,
                "settings": settings(), **meta()}

    def take_lease():
        nonlocal lease
        if lease:
            return lease
        ok, info = CTX.LEASE.take(HOLDER, who or "voice page",
                                  purpose="voice command: %.120s" % text)
        if not ok:
            raise _LeaseRefused(info.get("error", info))
        lease = info["lease"]
        return lease

    try:
        for _ in range(_ob.MAX_TOOL_ROUNDS):
            try:
                t0 = time.monotonic()
                msg, _streamed = _chat_round(
                    messages,
                    (lambda d: emit(stage="thinking", thinking=d))
                    if watcher else None,
                    model=model_used, extras=extras, tools=tools)
                dropped_all.extend(msg.pop("_dropped", []))
                round_s.append(time.monotonic() - t0)
            except Exception as e:
                dropped_all.extend(getattr(e, "dropped", []))
                return {"ok": False, "model": model_used, "text": text, "dry_run": dry_run,
                        "tool_calls": tool_calls, "results": results,
                        "error": "model call failed: %s" % e,
                        "settings": settings(), **meta()}
            messages.append({"role": "assistant", "content": msg.get("content") or "",
                             "tool_calls": msg.get("tool_calls") or []})
            calls = _ob.normalize_calls(msg)
            if not calls:
                break
            round_acted = False
            emit(stage="decided", thinking=msg.get("_thinking") or msg.get("content") or "")
            for call_id, name, args in calls:
                props = PROPS_BY_NAME.get(name)
                if props is None:
                    results.append({"tool": name, "args": args, "describe": describe(name, args),
                                    "result": {"ok": False,
                                               "error": "no such tool %s" % name}})
                    messages.append({"role": "tool", "tool_call_id": call_id, "name": name,
                                     "content": "NO SUCH TOOL: %s. Use only the tools you were given."
                                                % name})
                    continue
                _ob.autoconfirm(name, args, props)
                tool_calls.append({"tool": name, "args": {k: v for k, v in args.items()
                                                          if k != "lease"}})
                if dry_run:
                    res = {"ok": True, "dry_run": True,
                           "note": "not executed: dry run is on"}
                elif name in LEASED:
                    try:
                        tok = take_lease()
                    except _LeaseRefused as e:
                        res = {"ok": False, "error": str(e)}
                        results.append({"tool": name, "args": tool_calls[-1]["args"],
                                        "describe": describe(name, args), "result": res})
                        return {"ok": False, "model": model_used, "text": text,
                                "dry_run": dry_run, "tool_calls": tool_calls,
                                "results": results, "error": str(e),
                                "settings": settings(), **meta()}
                    res = _dispatch(name, args, tok, demo=demo)
                else:
                    res = _dispatch(name, args, None, demo=demo)
                results.append({"tool": name, "args": tool_calls[-1]["args"],
                                "describe": describe(name, args), "result": _short(res)})
                acted = acted or _ob.is_action(name, props)
                round_acted = round_acted or _ob.is_action(name, props)
                emit(stage="driving", tool_calls=[dict(c) for c in tool_calls],
                     results=[dict(r) for r in results])
                messages.append({"role": "tool", "tool_call_id": call_id, "name": name,
                                 "content": _tool_text(res)})
                if res.get("ok") is False and name in LEASED and not dry_run:
                    break
            else:
                if not round_acted:
                    continue
            break
        reply = ""
        for m in reversed(messages):
            if m.get("role") == "assistant" and (m.get("content") or "").strip():
                reply = m["content"].strip()
                break
        refused = None if acted else _refusal_of(reply)
        try:
            import trace as _tr
            _tr.event("voice", text=text, model=model_used, dry_run=dry_run,
                      tool_calls=[c["tool"] for c in tool_calls], acted=acted,
                      refused=refused is not None)
        except Exception:
            pass
        out = _finish(model_used, text, dry_run, tool_calls, results, acted, reply,
                      lease_taken=lease is not None, lease_token=lease,
                      refused=refused)
        out.update(meta())
        out["settings"] = settings()
        return out
    finally:
        if lease:
            try:
                CTX.LEASE.release(lease)
            except Exception:
                pass


def _finish(model, text, dry_run, tool_calls, results, acted, reply,
            lease_taken=False, lease_token=None, refused=None):
    base = {"model": model, "text": text, "dry_run": dry_run,
            "tool_calls": tool_calls, "results": results}
    bad = [r for r in results
           if isinstance(r.get("result"), dict) and r["result"].get("ok") is False
           and r["tool"] in LEASED]
    if refused is not None:
        return {**base, "ok": False, "refused": True,
                "reply": refused, "error": refused}
    if bad:
        return {**base, "ok": False, "reply": reply or "",
                "error": bad[0]["result"].get("error", "a drive call failed")}
    if not acted:
        errs = [r for r in results
                if isinstance(r.get("result"), dict) and r["result"].get("ok") is False]
        if errs:
            err = errs[0]["result"]
            return {**base, "ok": False, "reply": reply or "",
                    "error": err.get("error", "a tool call failed")}
        return {**base, "ok": True, "reply": reply or "done"}
    done = reply or ("would run: " + "; ".join(r["describe"] for r in results) if dry_run
                     else "done: " + "; ".join(r["describe"] for r in results
                                               if r["tool"] in LEASED or r["tool"] == "stop"))
    return {**base, "ok": True, "reply": done or "done"}


class _LeaseRefused(Exception):
    pass


def _short(res):
    """Cap a tool result for the page response without losing ok/error."""
    try:
        body = json.dumps(res)
    except (TypeError, ValueError):
        return {"ok": False, "error": repr(res)[:300]}
    if len(body) <= _ob.RESULT_MAX_CHARS:
        return res
    cut = dict(res)
    for k in ("telemetry", "result"):
        cut.pop(k, None)
    try:
        body = json.dumps(cut)
    except (TypeError, ValueError):
        return {"ok": res.get("ok", True), "error": "result too large to show"}
    if len(body) > _ob.RESULT_MAX_CHARS:
        return {"ok": res.get("ok", True),
                "error": res.get("error", "result too large to show")[:300]}
    cut["note"] = "cut for display; full result is in the trace"
    return cut


def _tool_text(res):
    try:
        body = json.dumps(res)
    except (TypeError, ValueError):
        body = repr(res)
    if len(body) > _ob.RESULT_MAX_CHARS:
        body = (body[:_ob.RESULT_MAX_CHARS]
                + "\n...[cut. Call the specific read tool if a field is needed.]")
    if isinstance(res, dict) and res.get("ok") is False:
        return "TOOL ERROR: " + body
    return body


def validate_text(text):
    if not isinstance(text, str) or not text.strip():
        return "say something first: the command text is empty"
    if len(text) > MAX_TEXT_CHARS:
        return "that command is %d characters; keep it under %d" % (len(text), MAX_TEXT_CHARS)
    return None


def register(mcp, ctx):
    global CTX
    CTX = ctx

    def who_of(request, body=None):
        w = (body or {}).get("who") or (request.client.host if request.client else "")
        return str(w or "voice page")[:80]

    async def body_of(request):
        try:
            b = json.loads((await request.body()).decode() or "{}")
            return b if isinstance(b, dict) else {}
        except Exception:
            return {}

    @mcp.custom_route("/voice", methods=["GET"], include_in_schema=False)
    async def page(request: Request):
        return HTMLResponse(PAGE)

    @mcp.custom_route("/voice/state", methods=["GET"], include_in_schema=False)
    async def state(request: Request):
        try:
            snap = CTX.LEASE.snapshot()
            holder = snap.get("holder") if isinstance(snap, dict) else None
        except Exception:
            holder = None
        with _check_lock:
            checking = dict(_check_progress)
        return JSONResponse({"model": model_name(), "models": voice_models(),
                             "efforts": EFFORTS, "busy": _lock.locked(),
                             "checking": checking,
                             "lease_holder": holder,
                             "demo": {"on": DEMO["on"],
                                      "policy_applied": DEMO["policy_applied"],
                                      "guard_applied": DEMO["guard_applied"]},
                             "tools": [{"name": t["function"]["name"],
                                        "description": t["function"]["description"]}
                                       for t in VOICE_TOOLS]})

    @mcp.custom_route("/voice/demo", methods=["POST"], include_in_schema=False)
    async def demo(request: Request):
        # Demo mode: operator is watching, so timed jogs just go. Saves the
        # current sensor policy + tilt guard mode, drops both, restores both
        # on the way out. The toggle press is the go-ahead; STOP still wins.
        b = await body_of(request)
        who = who_of(request, b)
        want = b.get("on")
        if want is True and not DEMO["on"]:
            saved_policy, saved_guard = None, None
            if CTX.link is not None:
                try:
                    saved_policy = list(CTX.link.policy.required)
                except Exception:
                    saved_policy = None
                try:
                    saved_guard = {"mode": CTX.link.tilt.mode,
                                   "limit_deg": CTX.link.tilt.limit_deg,
                                   "lookahead_s": CTX.link.tilt.lookahead_s}
                except Exception:
                    saved_guard = None
            DEMO.update(on=True, saved_policy=saved_policy,
                        saved_guard=saved_guard, policy_applied=False,
                        guard_applied=False)
            if CTX.link is not None:
                pr = CTX.set_required_sensors([], True)
                DEMO["policy_applied"] = bool(isinstance(pr, dict)
                                              and pr.get("ok"))
                gr = CTX.set_guard("tilt", mode="warn")
                DEMO["guard_applied"] = bool(isinstance(gr, dict)
                                             and gr.get("ok"))
            try:
                import trace as _tr
                _tr.event("voice_demo", on=True, who=who,
                          policy_applied=DEMO["policy_applied"],
                          guard_applied=DEMO["guard_applied"])
            except Exception:
                pass
        elif want is False and DEMO["on"]:
            if CTX.link is not None:
                if DEMO["saved_policy"] is not None:
                    try:
                        CTX.set_required_sensors(DEMO["saved_policy"], True)
                    except Exception:
                        pass
                if DEMO["saved_guard"] is not None:
                    try:
                        g = DEMO["saved_guard"]
                        CTX.set_guard("tilt", mode=g.get("mode"),
                                    limit_deg=g.get("limit_deg"),
                                    lookahead_s=g.get("lookahead_s"))
                    except Exception:
                        pass
            DEMO.update(on=False, saved_policy=None, saved_guard=None,
                        policy_applied=False, guard_applied=False)
            try:
                import trace as _tr
                _tr.event("voice_demo", on=False, who=who)
            except Exception:
                pass
        return JSONResponse({"ok": True, "demo": {
            "on": DEMO["on"], "policy_applied": DEMO["policy_applied"],
            "guard_applied": DEMO["guard_applied"]}})

    @mcp.custom_route("/voice/command", methods=["POST"], include_in_schema=False)
    async def command(request: Request):
        # Blocking one-shot, kept for simple clients and tests. Never blocks the
        # daemon loop waiting for the lock: a live run means 409, not a hang.
        b = await body_of(request)
        err = validate_text(b.get("text", ""))
        if err:
            return JSONResponse({"ok": False, "error": err}, status_code=400)
        if not _lock.acquire(blocking=False):
            return JSONResponse({"ok": False, "error": "a voice command is already running; "
                                                       "wait for it to finish"}, status_code=409)
        try:
            text = b.get("text", "").strip()
            dry_run = bool(b.get("dry_run", False))
            who = who_of(request, b)
            out = await asyncio.to_thread(_run_text, text, who, dry_run,
                                          None, b.get("model"), b.get("effort"),
                                          DEMO["on"])
        finally:
            _lock.release()
        return JSONResponse(out, status_code=200 if out.get("ok") else 409)

    @mcp.custom_route("/voice/start", methods=["POST"], include_in_schema=False)
    async def start(request: Request):
        # Live page path: start the run in a thread and return at once; the
        # page polls /voice/progress for sent -> thinking -> decided ->
        # driving -> done. The per-run snapshot holds the latest only.
        b = await body_of(request)
        err = validate_text(b.get("text", ""))
        if err:
            return JSONResponse({"ok": False, "error": err}, status_code=400)
        if not _lock.acquire(blocking=False):
            return JSONResponse({"ok": False, "error": "a voice command is already running; "
                                                       "wait for it to finish"}, status_code=409)
        text = b.get("text", "").strip()
        dry_run = bool(b.get("dry_run", False))
        who = who_of(request, b)
        model = b.get("model")
        effort = b.get("effort") or "default"
        run_id = uuid.uuid4().hex[:8]
        with _progress_lock:
            _progress.clear()
            _progress.update({"id": run_id, "stage": "queued", "text": text,
                              "model": (model.strip() if isinstance(model, str) and
                                        model.strip() else model_name()),
                              "dry_run": dry_run,
                              "thinking": "", "tool_calls": [], "results": [],
                              "request": None, "out": None, "error": ""})

        def bg():
            try:
                def emit(**patch):
                    _emit_progress(run_id, **patch)
                out = _run_text(text, who, dry_run, progress=emit,
                                model=model, effort=effort, demo=DEMO["on"])
                _emit_progress(run_id, stage="done" if out.get("ok") else "error",
                               out=out)
            except Exception as e:  # never leave the page polling forever
                _emit_progress(run_id, stage="error", error=repr(e),
                               out={"ok": False, "error": repr(e)})
            finally:
                _lock.release()

        threading.Thread(target=bg, name="voice-run", daemon=True).start()
        return JSONResponse({"ok": True, "id": run_id, "model": model_name()},
                            status_code=202)

    @mcp.custom_route("/voice/progress", methods=["GET"], include_in_schema=False)
    async def progress(request: Request):
        with _progress_lock:
            snap = dict(_progress)
        return JSONResponse(snap)

    @mcp.custom_route("/voice/models/check", methods=["POST"], include_in_schema=False)
    async def models_check(request: Request):
        # Probe every untested router model for real tool calls, in the
        # background; verdicts persist to the support file and the page
        # refreshes its dropdown from /voice/state when done.
        with _check_lock:
            running = _check_progress["running"]
        if running:
            return JSONResponse({"ok": True, "started": False,
                                 "reason": "a check is already running"})
        try:
            names = [m["name"] for m in voice_models()
                     if m.get("usable") is None and m["name"] != model_name()]
        except Exception:
            names = []
        if not names:
            return JSONResponse({"ok": True, "started": False,
                                 "reason": "nothing untested"})
        with _check_lock:
            _check_progress.update(running=True, done=0, total=len(names))

        def bg():
            try:
                _check_worker(names)
            finally:
                with _models_lock:
                    _models_cache.update(at=0.0, names=[])

        threading.Thread(target=bg, name="voice-models-check",
                         daemon=True).start()
        return JSONResponse({"ok": True, "started": True, "total": len(names)},
                            status_code=202)


# Raw string so "\n" reaches the browser as backslash-n, not a line break.
PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>eLlama voice to motion</title>
<style>body{font-family:system-ui,sans-serif;margin:24px;background:#0d0d0c;color:#f2f2f0;
  font-size:clamp(18px,1.4vw,30px);line-height:1.4}
h1{font-size:1.6em;margin:0}.tag{color:#b4b3ad;margin:4px 0 16px;font-size:1.1em}
#badge{display:inline-block;background:#12233d;border:2px solid #2f6fd0;border-radius:12px;
  padding:10px 24px;margin-bottom:16px;color:#8fbaf0;font-size:1.1em;font-weight:700}
#cmdrow{display:flex;gap:12px;align-items:center;flex-wrap:wrap}
#ctrlrow{display:flex;gap:28px;margin-bottom:16px;flex-wrap:wrap;align-items:center}
#ctrlrow label{font-size:.85em}#ctrlrow select{font:inherit;background:#1e1e1e;color:#f2f2f0;
  border:2px solid #3a3a3a;border-radius:8px;padding:10px 14px;max-width:46vw}
#demo{background:#5a3a10;font-size:.9em;padding:12px 24px}
#demo.on{background:#c62828}
#checkmodels{background:#3a3a3a;font-size:.85em;padding:12px 24px}

#cmd{flex:1;min-width:min(80vw,480px);font:inherit;padding:18px 20px;border-radius:12px;
  border:2px solid #3a3a3a;background:#1e1e1e;color:#f2f2f0}
button{font:inherit;font-weight:700;padding:18px 48px;border-radius:12px;border:0;color:#fff}
#send{background:#2e6b3a;font-size:1.1em}#send:disabled{background:#3a3a3a;color:#888}
#mic{background:#2f6fd0;font-size:1.1em}#mic:disabled{background:#3a3a3a;color:#888}
#mic.live{background:#c62828}
#clear{background:#5a5a58;font-size:1.1em}
label{color:#b4b3ad;font-size:.85em}#s{color:#b4b3ad;min-height:1.4em;font-size:.9em}
#result{margin-top:20px}
.card{border:2px solid #3a3a3a;border-radius:16px;padding:20px 28px;margin-top:16px;
  background:#1a1a19}
.card h2{font-size:.8em;text-transform:uppercase;letter-spacing:2px;color:#8a897f;
  margin:0 0 8px}
#said{font-size:1.5em;font-weight:700}
#verdict{font-size:1.5em;font-weight:700}#verdict.bad{color:#f85149}
#verdict.good{color:#3fb950}
#verdict.cant{color:#f0a13c}
#now{font-size:1.35em;font-weight:700;color:#8fbaf0;min-height:1.6em;
  letter-spacing:1px}
.card.glow{border-color:#5aa0ff;box-shadow:0 0 24px rgba(90,160,255,.35);
  animation:pulse 1.2s ease-in-out infinite}
@keyframes pulse{50%{box-shadow:0 0 44px rgba(90,160,255,.6)}}
.think::after{content:'\2588';color:#5aa0ff;animation:blink 1s steps(1) infinite}
@keyframes blink{50%{opacity:0}}
#calls{font-size:1.15em}#calls li, #outcomes li{margin:6px 0}
#timing{color:#8fbaf0;font-size:1em}
.tmodel{margin-bottom:10px}
.tbar{display:flex;align-items:center;gap:14px;margin-top:10px}
.tlabel{width:7em;flex:none;color:#b4b3ad;font-size:.85em}
.track{flex:1;background:#0d0d0c;border:1px solid #3a3a3a;border-radius:8px;height:1.1em;
  overflow:hidden}
.fill{background:#5aa0ff;height:100%;border-radius:6px;min-width:3px}
.tbar.total .fill{background:#3fb950}
.tval{width:4.5em;flex:none;text-align:right;font-variant-numeric:tabular-nums}
.panes{display:grid;grid-template-columns:1fr 1.15fr 1fr;gap:16px;align-items:start}
.pane{min-width:0}
@media (max-width:1100px){.panes{grid-template-columns:1fr}}
.think{white-space:pre-wrap;color:#d8d8d8;font-size:.95em;max-height:56vh;overflow:auto;
  background:#0d0d0c;border:1px solid #3a3a3a;border-radius:8px;padding:12px 16px;
  min-height:4em}
.sent{font-size:.62em;color:#9a9a93}.sent pre{white-space:pre-wrap;word-break:break-word;
  background:#0d0d0c;border:1px solid #3a3a3a;border-radius:8px;padding:12px;
  max-height:56vh;overflow:auto;min-height:4em}
#toolbox{margin-top:20px}#toolbox ul{columns:3;gap:32px;margin:8px 0 0;
  padding-left:24px;font-size:.72em;color:#c8c8c8}
@media (max-width:1100px){#toolbox ul{columns:2}}
#toolbox li{margin:0 0 10px;break-inside:avoid}
#toolbox b{color:#8fbaf0;font-size:1.1em}</style></head><body>
<h1>Voice to motion</h1>
<p class=tag>turning natural language into robot motion</p>
<div id=badge>chat model: loading&hellip;</div>
<div id=ctrlrow>
<label>model <select id=model></select></label>
<label>thinking <select id=effort></select></label>
<button id=demo title="operator-is-watching mode: timed moves just go">Demo: off</button>
<button id=checkmodels title="probe untested models for real tool calls">check models</button>
</div>

<div id=cmdrow>
<input id=cmd size=50 maxlength=500 placeholder="e.g. go forward two feet">
<button id=mic title="dictate instead of typing">Talk</button>
<button id=send>Send</button>
<button id=clear title="clear the text box">Clear</button>
</div>
<label><input type=checkbox id=dryrun> dry run (show tool calls, don&rsquo;t drive)</label>
<p id=s>Pressing Send is the go-ahead for that one command. Hub STOP still wins.</p>
<div id=now></div>
<div id="result"><div class=panes>
<div class=pane>
<div class=card><h2>you said</h2><div id=said>&hellip;</div></div>
<div class=card id=c-sent><h2>sent to the model</h2><div class=sent><pre id=sentpre>press Send and it appears here</pre></div></div>
</div>
<div class=pane>
<div class=card id=c-think><h2>model is thinking</h2><div class=think id=think>press Send and it appears here</div></div>
</div>
<div class=pane>
<div class=card id=c-decided><h2>it decided</h2><ul id=calls><li>(no tool calls yet)</li></ul></div>
<div class=card id=c-result><h2>result</h2><ul id=outcomes><li>(nothing run yet)</li></ul><div id=verdict></div></div>
<div class=card id=c-model><h2>model</h2><div id=timing></div></div>
</div>
</div></div>
<div class=card id=toolbox><h2>tools the model can call</h2><ul id=tools><li>loading&hellip;</li></ul></div>
<script>
const $=id=>document.getElementById(id);
const cmd=$('cmd'),send=$('send'),dry=$('dryrun'),s=$('s'),badge=$('badge'),
  tools=$('tools'),said=$('said'),sentpre=$('sentpre'),think=$('think'),
  calls=$('calls'),outcomes=$('outcomes'),verdict=$('verdict'),timing=$('timing'),
  modelSel=$('model'),effortSel=$('effort'),mic=$('mic'),demoBtn=$('demo'),
  clearBtn=$('clear'),checkBtn=$('checkmodels'),nowEl=$('now');
let poller=null;
let liveRec=null;
let demoOn=false;
let checkTimer=null;
let lastJ=null,curStage='',stageT0=Date.now(),nowFrozen='';
const STAGE_CARD={sent:'c-sent',thinking:'c-think',decided:'c-decided',driving:'c-result'};
function setStage(stage){
  if(stage===curStage)return;
  curStage=stage||'';stageT0=Date.now();nowFrozen='';
  for(const id of ['c-sent','c-think','c-decided','c-result']){
    const el=$(id);
    if(el&&el.classList)el.classList.toggle('glow',id===STAGE_CARD[curStage]);
  }
}
const STAGE_LABEL={queued:'starting',sent:'request sent',thinking:'model is thinking',
  decided:'decided \u2014 starting drive',driving:'robot is moving',done:'done',error:'stopped'};
function tick(){
  if(!nowEl)return;
  if(nowFrozen){nowEl.textContent=nowFrozen;return;}
  if(!curStage){nowEl.textContent='';return;}
  nowEl.textContent=((STAGE_LABEL[curStage]||curStage).toUpperCase()+' \u2026 '+
    ((Date.now()-stageT0)/1000).toFixed(1)+'s');
}
setInterval(tick,100);
function paintDemo(){
  demoBtn.textContent=demoOn?'Demo: ON':'Demo: off';
  if(demoBtn.classList)demoBtn.classList.toggle('on',demoOn);
}
async function toggleDemo(){
  try{
    const r=await fetch('/voice/demo',{method:'POST',
      headers:{'content-type':'application/json'},
      body:JSON.stringify({on:!demoOn})});
    const j=await r.json();
    if(j.demo)demoOn=!!j.demo.on;
    paintDemo();state();
    s.textContent=demoOn?'demo mode ON: timed moves just go, STOP still wins':'demo mode off: normal sensor checks back on';
  }catch(e){s.textContent='daemon not answering';}
}
demoBtn.onclick=toggleDemo;
checkBtn.onclick=async()=>{
  checkBtn.disabled=true;checkBtn.textContent='checking\u2026';
  try{
    await fetch('/voice/models/check',{method:'POST'});
  }catch(e){checkBtn.disabled=false;checkBtn.textContent='check models';}
};
const SR=(typeof window!=='undefined')&&(window.SpeechRecognition||window.webkitSpeechRecognition);
if(!SR){mic.disabled=true;mic.title='voice input needs Chrome or Edge';}
else{
  clearBtn.onclick=()=>{
    cmd.value='';
    if(liveRec){try{liveRec.stop();}catch(e){}}
    cmd.focus();
  };
  mic.onclick=()=>{
    if(mic.classList&&mic.classList.contains('live'))return;
    let rec;
    try{rec=new SR();}catch(e){s.textContent='mic unavailable in this browser';return;}
    liveRec=rec;
    rec.lang='en-US';rec.interimResults=true;rec.maxAlternatives=1;
    const base=cmd.value?cmd.value.replace(/\s+$/,'')+' ':'';
    mic.disabled=true;if(mic.classList)mic.classList.add('live');
    s.textContent='listening\u2026 talk now, then press Send';
    rec.onresult=(e)=>{
      let interim='',fin='';
      for(const r of e.results){
        const t=(r[0]&&r[0].transcript)||'';
        if(r.isFinal)fin+=t+' ';else interim+=t;
      }
      if(fin)cmd.value=(base+fin).trim();
      else cmd.value=(base+interim).trim();
    };
    const stop=()=>{
      mic.disabled=false;if(mic.classList)mic.classList.remove('live');
      if(liveRec===rec)liveRec=null;
      try{rec.stop();}catch(e){}
    };
    rec.onerror=(e)=>{
      const why=(e&&e.error)||'unknown';
      s.textContent=(why==='not-allowed'||why==='service-not-allowed')
        ?'mic blocked: allow microphone access, then press Talk again'
        :(why==='network'?'mic needs internet plus Chrome/Edge':'mic error: '+why);
      stop();
    };
    rec.onend=()=>{mic.disabled=false;if(mic.classList)mic.classList.remove('live');};
    try{rec.start();}catch(e){s.textContent='mic could not start';stop();}
  };
}
function paintModels(list){
  const cur=modelSel.value;
  modelSel.innerHTML=(list||[]).map(m=>{
    const o=(typeof m==='string')?{name:m}:m;
    const bad=o.usable===false;
    return '<option value="'+esc(o.name)+'"'+(bad?' disabled':'')+'>'+esc(o.name)+
      (bad?' \u2014 no tools':'')+'</option>';
  }).join('');
  if(cur)modelSel.value=cur;
}
async function refreshModels(){
  try{
    const j=await (await fetch('/voice/state')).json();
    if(j.models)paintModels(j.models);
  }catch(e){}
}
async function state(){
  try{const r=await fetch('/voice/state');const j=await r.json();
    if(j.models&&modelSel.options.length<1){
      paintModels(j.models);
    }
    if(j.checking){
      if(j.checking.running){
        checkBtn.disabled=true;
        checkBtn.textContent='checking '+j.checking.done+'/'+j.checking.total;
        if(!checkTimer)checkTimer=setInterval(refreshModels,2000);
      }else{
        if(checkBtn.textContent.indexOf('checking')===0){
          checkBtn.textContent='check models';refreshModels();
        }
        checkBtn.disabled=false;
        if(checkTimer){clearInterval(checkTimer);checkTimer=null;}
      }
    }
    if(j.efforts&&effortSel.options.length<1){
      effortSel.innerHTML=j.efforts.map(e=>'<option>'+esc(e)+'</option>').join('');
    }
    badge.textContent='chat model: '+(modelSel.value||j.model||'unknown')+(j.busy?' (busy)':'');
    if(j.demo&&typeof j.demo.on==='boolean'&&j.demo.on!==demoOn){demoOn=j.demo.on;paintDemo();}
    if(j.tools&&tools.children.length<2){
      tools.innerHTML=j.tools.map(t=>'<li><b>'+esc(t.name)+'</b><br>'+
        esc((t.description||'').split('. ')[0])+'</li>').join('');
    }
  }catch(e){badge.textContent='chat model: daemon not answering';}
}
function esc(x){return String(x).replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;');}
function callsHtml(list){
  return (list||[]).map(c=>'<li>'+esc(c.tool)+'('+
    Object.entries(c.args||{}).map(([k,v])=>esc(k)+'='+esc(v)).join(', ')+')</li>').join('')||
    '<li>(no tool calls yet)</li>';
}
function resultsHtml(list){
  return (list||[]).map(r=>'<li>'+esc(r.describe||r.tool)+
    (r.result&&r.result.ok===false?' \u2014 <b>FAILED: '+esc(r.result.error||'?')+'</b>':'')+
    '</li>').join('')||'<li>(nothing run yet)</li>';
}
function sentHtml(req){
  if(!req)return 'sending\u2026';
  const msgs=(req.messages||[]).map(m=>{
    const c=typeof m.content==='string'?m.content:'(structured content)';
    return m.role.toUpperCase()+': '+(c.length>600?c.slice(0,600)+'\u2026':c);
  }).join('\n\n');
  return msgs+'\n\nTOOLS OFFERED: '+(req.tools||[]).join(', ');
}
function paint(j,text){
  lastJ=j;setStage(j.stage);
  if(text)said.textContent='\u201c'+text+'\u201d';
  sentpre.textContent=sentHtml(j.request);
  const th=j.thinking||((j.out||{}).reply)||'';
  if(th){think.textContent=th;}
  else if(j.stage==='sent'){think.textContent='request sent \u2014 waiting for the model\u2026';}
  else if(j.stage==='thinking'){think.textContent='listening for the first token\u2026';}
  else{think.textContent='\u2026';}
  if(think.scrollTop!==undefined)think.scrollTop=think.scrollHeight;
  calls.innerHTML=callsHtml(j.tool_calls);
  outcomes.innerHTML=resultsHtml(j.results);
  const out=j.out;
  if(out&&out.refused){
    verdict.textContent='CAN\u2019T: '+(out.reply||out.error||'not possible');
    verdict.className='cant';
  }else if(out){
    verdict.textContent=out.ok?(out.reply||'done'):('NOT RUN: '+(out.error||j.error||'unknown'));
    verdict.className=out.ok?'good':'bad';
  }else if(j.stage==='error'){
    verdict.textContent='NOT RUN: '+(j.error||'unknown');verdict.className='bad';
  }else{verdict.textContent=j.stage&&j.stage!=='queued'?'working\u2026':'';verdict.className='';}
  const st=(out&&out.settings)||{};
  let headline=st.model||(out&&out.model)||j.model||'?';
  if(st.demo)headline+=' \u00b7 DEMO MODE';
  if(st.effort&&st.effort!=='default')headline+=' \u00b7 thinking: '+st.effort;
  if(j.dry_run||(out&&out.dry_run))headline+=' (dry run)';
  const dropped=(st.extras_dropped||[]).join(', ');
  if(dropped)headline+=' \u00b7 knob rejected by backend, ran default ('+dropped+')';
  const t=(out&&out.timing)||{};
  const order=(t.rounds_s||[]).slice();
  const total=t.total_s;
  const top=Math.max.apply(null,[total||0].concat(order,[0.001]));
  const bar=(label,v,cls)=>{
    const pct=Math.max(2,Math.round(v/top*100));
    return '<div class="tbar '+(cls||'')+'"><span class=tlabel>'+esc(label)+'</span>'+
      '<div class=track><div class=fill style="width:'+pct+'%"></div></div>'+
      '<span class=tval>'+v+'s</span></div>';
  };
  let html='<div class=tmodel>'+esc(headline)+'</div>';
  order.forEach((v,i)=>{html+=bar('round '+(i+1),v,'');});
  if(total!=null)html+=bar('command',total,'total');
  timing.innerHTML=html;
}
async function poll(id){
  try{
    const j=await (await fetch('/voice/progress')).json();
    if(j.id!==id)return;
    paint(j,'');
    if(j.stage==='done'||j.stage==='error'){
      clearInterval(poller);poller=null;
      const ok=j.stage==='done'&&j.out&&j.out.ok;
      const ref=(j.out||{}).refused;
      s.textContent=ok?'done. Send the next one.':(ref?'can\u2019t: '+((j.out||{}).reply||'not possible'):('not run: '+(((j.out||{}).error)||j.error||'unknown')));
      const total=(j.out&&j.out.timing&&j.out.timing.total_s);
      nowFrozen=(ok?'done':'finished')+(total!=null?' in '+total+'s wall-clock':'')+'. Send the next one.';
      send.disabled=false;cmd.disabled=false;state();
      cmd.value='';cmd.focus();
    }
  }catch(e){/* keep polling; a dead daemon shows on Send */}
}
async function go(){
  const text=cmd.value;
  if(poller){clearInterval(poller);poller=null;}
  send.disabled=true;cmd.disabled=true;
  setStage('queued');
  said.textContent='\u201c'+text+'\u201d';
  sentpre.textContent='sending\u2026';think.textContent='\u2026';
  calls.innerHTML='<li>(waiting for the model)</li>';
  outcomes.innerHTML='<li>(nothing run yet)</li>';
  verdict.textContent='';verdict.className='';
  timing.textContent='sending to '+(badge.textContent.replace('chat model: ','')||'the model')+'\u2026';
  s.textContent='sending to the model\u2026';
  try{
    const r=await fetch('/voice/start',{method:'POST',
      headers:{'content-type':'application/json'},
      body:JSON.stringify({text,dry_run:dry.checked,
        model:modelSel.value,effort:effortSel.value})});
    const sj=await r.json();
    if(!r.ok||!sj.ok){
      s.textContent='not run: '+(sj.error||'unknown');
      send.disabled=false;cmd.disabled=false;state();return;
    }
    s.textContent='working \u2014 watching the model think\u2026';
    poller=setInterval(()=>poll(sj.id),400);poll(sj.id);
  }catch(e){s.textContent='daemon not answering';send.disabled=false;cmd.disabled=false;}
}
send.onclick=go;
cmd.addEventListener('keydown',e=>{if(e.key==='Enter'&&!send.disabled)go();});
cmd.focus();
state();setInterval(state,3000);
</script></body></html>
"""
