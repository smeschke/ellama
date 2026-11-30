#!/usr/bin/env python3
"""Hardware-free tests for voice_module.py (text command -> router tool calls).

No hardware needed:

    ELLAMA_SERIAL_PORT=/dev/none mcp_server/.venv/bin/python mcp_server/test_voice_module.py
"""

import asyncio
import copy
import json
import sys
import time
import types
from contextlib import contextmanager
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import voice_module as vm  # noqa: E402
from drive_lease import DriveLease  # noqa: E402


# ---- fakes ------------------------------------------------------------------

def make_ctx(fail_drive=None):
    calls = []
    link = types.SimpleNamespace(
        policy=types.SimpleNamespace(required=["enc", "imu"]),
        tilt=types.SimpleNamespace(mode="on", limit_deg=25.0, lookahead_s=1.0))

    def drive_distance(distance_inches, direction, pwm, confirmed_safe,
                       encoder="both", lease=None):
        assert confirmed_safe is True, "standing order must autoconfirm"
        assert lease, "server must fill the lease token"
        calls.append(("drive_distance", distance_inches, direction, pwm))
        if fail_drive:
            return {"ok": False, "error": fail_drive}
        return {"ok": True, "distance_in": distance_inches}

    def turn_degrees(degrees, direction, pwm, confirmed_safe, lease=None):
        assert confirmed_safe is True
        assert lease
        calls.append(("turn_degrees", degrees, direction, pwm))
        return {"ok": True}

    def drive_arc(radius_inches, degrees, direction, pwm, confirmed_safe,
                  travel="forward", lease=None):
        assert confirmed_safe is True
        assert lease
        calls.append(("drive_arc", radius_inches, degrees, direction, pwm))
        return {"ok": True}

    def drive_until_range(target_mm, pwm, confirmed_safe, lease=None):
        assert confirmed_safe is True
        assert lease
        calls.append(("drive_until_range", target_mm, pwm))
        return {"ok": True}

    def jog(left_pwm, right_pwm, duration_s, confirmed_safe, lease=None,
            require_telemetry=None):
        assert confirmed_safe is True
        assert lease
        calls.append(("jog", left_pwm, right_pwm, duration_s, require_telemetry))
        return {"ok": True}

    def stop():
        calls.append(("stop",))
        return {"ok": True}

    def read_telemetry():
        calls.append(("read_telemetry",))
        return {"ok": True, "telemetry_live": False}

    def sensors():
        calls.append(("sensors",))
        return {"ok": True}

    def read_range():
        calls.append(("read_range",))
        return {"ok": True}

    def guards():
        calls.append(("guards",))
        return {"ok": True}

    def set_required_sensors(names, confirmed_safe):
        assert confirmed_safe is True
        calls.append(("set_required_sensors", list(names)))
        link.policy.required = list(names)
        return {"ok": True}

    def set_guard(name="tilt", mode=None, limit_deg=None, lookahead_s=None):
        calls.append(("set_guard", name, mode, limit_deg, lookahead_s))
        if mode is not None:
            link.tilt.mode = mode
        return {"ok": True}

    ctx = types.SimpleNamespace(
        LEASE=DriveLease(), link=link, drive_distance=drive_distance,
        turn_degrees=turn_degrees, drive_arc=drive_arc,
        drive_until_range=drive_until_range, jog=jog, stop=stop,
        read_telemetry=read_telemetry, sensors=sensors, read_range=read_range,
        guards=guards, set_required_sensors=set_required_sensors,
        set_guard=set_guard)
    return ctx, calls


def tool_msg(calls, content=""):
    """calls: [(name, args_dict)]."""
    return {"role": "assistant", "content": content,
            "tool_calls": [{"id": "c%d" % i, "function": {"name": n, "arguments": a}}
                           for i, (n, a) in enumerate(calls)]}


def quiet_msg(content="done"):
    return {"role": "assistant", "content": content, "tool_calls": []}


def chat_script(*rounds):
    it = iter(rounds)
    seen = []

    def fake(messages, tools, model=None, extras=None):
        seen.append(list(messages))
        return next(it)
    fake.seen = seen
    return fake


@contextmanager
def patched(ctx, chat):
    old_ctx, old_chat = vm.CTX, vm._chat
    vm.CTX, vm._chat = ctx, chat
    try:
        yield
    finally:
        vm.CTX, vm._chat = old_ctx, old_chat


class FakeMCP:
    def __init__(self):
        self.routes = {}

    def custom_route(self, path, methods=None, include_in_schema=False):
        def deco(fn):
            self.routes[path] = fn
            return fn
        return deco

    def tool(self):
        def deco(fn):
            return fn
        return deco


def run(coro):
    return asyncio.run(coro)


def fake_request(body, host="test"):
    async def _body():
        return json.dumps(body).encode()
    return types.SimpleNamespace(body=_body, client=types.SimpleNamespace(host=host))


# ---- validation ---------------------------------------------------------------

def test_validate_text():
    assert vm.validate_text("") is not None
    assert vm.validate_text("   ") is not None
    assert vm.validate_text("x" * (vm.MAX_TEXT_CHARS + 1)) is not None
    assert vm.validate_text("go forward two feet") is None


def test_register_routes_and_modules_card():
    ctx, _ = make_ctx()
    mcp = FakeMCP()
    old = vm.CTX
    vm.register(mcp, ctx)
    try:
        assert set(("/voice", "/voice/state", "/voice/command")) <= set(mcp.routes)
    finally:
        vm.CTX = old
    import daemon_http as dh
    assert 'href="/voice"' in dh.PAGE


# ---- command path ---------------------------------------------------------------

def test_dry_run_makes_no_drive_call():
    ctx, calls = make_ctx()
    chat = chat_script(
        tool_msg([("drive_distance", {"distance_inches": 24, "direction": "forward",
                                      "pwm": 70})]),
        quiet_msg())
    with patched(ctx, chat):
        out = vm._run_text("go forward two feet", "tester", True)
    assert out["ok"] is True, out
    assert out["dry_run"] is True
    assert out["model"] == vm.model_name()
    assert [c["tool"] for c in out["tool_calls"]] == ["drive_distance"]
    assert calls == [], "dry run must not touch the drive tools"
    assert ctx.LEASE.snapshot()["held"] is False


def test_executes_tool_call_and_releases_lease():
    ctx, calls = make_ctx()
    chat = chat_script(
        tool_msg([("drive_distance", {"distance_inches": 24, "direction": "forward",
                                      "pwm": 70})]),
        quiet_msg())
    with patched(ctx, chat):
        out = vm._run_text("go forward two feet", "tester", False)
    assert out["ok"] is True, out
    assert ("drive_distance", 24, "forward", 70) in calls
    assert ctx.LEASE.snapshot()["held"] is False, "per-command lease must be released"
    assert out["results"][0]["describe"] == "forward 24 in at PWM 70"


def test_stop_needs_no_lease():
    ctx, calls = make_ctx()
    chat = chat_script(tool_msg([("stop", {})]), quiet_msg())
    with patched(ctx, chat):
        out = vm._run_text("stop", "tester", False)
    assert out["ok"] is True, out
    assert ("stop",) in calls
    assert ctx.LEASE.snapshot()["held"] is False


def test_lease_held_by_other_names_holder():
    ctx, calls = make_ctx()
    ok, _ = ctx.LEASE.take("dashboard", "stephen", "hold-to-drive")
    assert ok
    chat = chat_script(
        tool_msg([("drive_distance", {"distance_inches": 24, "direction": "forward",
                                      "pwm": 70})]))
    with patched(ctx, chat):
        out = vm._run_text("go forward", "tester", False)
    assert out["ok"] is False, out
    assert "dashboard" in (out.get("error") or ""), out
    assert calls == []
    assert ctx.LEASE.snapshot()["holder"] == "dashboard"


def test_drive_failure_is_reported_not_hidden():
    ctx, calls = make_ctx(fail_drive="operator stop is latched")
    chat = chat_script(
        tool_msg([("drive_distance", {"distance_inches": 24, "direction": "forward",
                                      "pwm": 70})]))
    with patched(ctx, chat):
        out = vm._run_text("go forward", "tester", False)
    assert out["ok"] is False, out
    assert "latched" in (out.get("error") or ""), out
    assert ctx.LEASE.snapshot()["held"] is False


def test_chatter_gets_brief_reply_no_followup():
    ctx, calls = make_ctx()
    chat = chat_script(quiet_msg("hey there!"))
    with patched(ctx, chat):
        out = vm._run_text("hello", "tester", False)
    assert out["ok"] is True, out
    assert out["reply"] == "hey there!", out
    assert calls == []
    assert len(chat.seen) == 1, "no forced follow-up: chatter is a final answer"


def test_question_answered_without_motion():
    ctx, calls = make_ctx()
    chat = chat_script(
        tool_msg([("read_telemetry", {})], content="checking the sensors"),
        quiet_msg("telemetry looks calm"))
    with patched(ctx, chat):
        out = vm._run_text("what does the telemetry say", "tester", False)
    assert out["ok"] is True, out
    assert out["reply"] == "telemetry looks calm", out
    assert [c["tool"] for c in out["tool_calls"]] == ["read_telemetry"], out
    assert len(chat.seen) == 2, "act round plus confirming quiet round, nothing more"


def test_cannot_prefix_accepted_without_followup():
    ctx, calls = make_ctx()
    chat = chat_script(quiet_msg("CANNOT: I'm wheels, not legs -- how about a spin instead?"))
    with patched(ctx, chat):
        out = vm._run_text("do a backflip", "tester", True)
    assert out["ok"] is False, out
    assert out.get("refused") is True, out
    assert out["reply"] == "I'm wheels, not legs -- how about a spin instead?", out
    assert calls == []
    assert len(chat.seen) == 1, "refusal ends the run, no forced followup"


def test_instant_refusal_matches_and_ignores():
    assert vm._instant_refusal("hop in the air") == \
        "Can't hop \u2014 I'm wheels, not legs."
    assert vm._instant_refusal("JUMP!") == \
        "Can't jump \u2014 I'm wheels, not legs."
    assert vm._instant_refusal("take me up off the ground please") == \
        "Can't leave the ground \u2014 I'm wheels, not legs."
    assert vm._instant_refusal("fly across the floor") is None
    assert vm._instant_refusal("flip around") is None
    assert vm._instant_refusal("go forward two feet") is None
    assert vm._instant_refusal("") is None


def test_instant_refusal_skips_model_entirely():
    ctx, _ = make_ctx()

    def exploding_chat(messages, tools, model=None, extras=None):
        raise AssertionError("no model call should happen")

    old_chat = vm._chat
    vm._chat = exploding_chat
    try:
        out = vm._run_text("hop in the air", "tester", True)
    finally:
        vm._chat = old_chat
    assert out["ok"] is False, out
    assert out.get("refused") is True, out
    assert out["reply"] == "Can't hop \u2014 I'm wheels, not legs.", out
    assert out["tool_calls"] == [] and out["results"] == [], out
    assert out["timing"]["model_s"] == 0.0, out
    assert out["settings"]["demo"] is False, out


def test_refusal_of_parsing():
    assert vm._refusal_of("CANNOT: nope") == "nope"
    assert vm._refusal_of("  cannot: spaced out  ") == "spaced out"
    assert vm._refusal_of("CANNOT:") == "that is not something I can do"
    assert vm._refusal_of("just chatting") is None
    assert vm._refusal_of("") is None
    assert vm._refusal_of(None) is None


def test_response_carries_timing_and_request_echo():
    ctx, calls = make_ctx()
    chat = chat_script(
        tool_msg([("drive_distance", {"distance_inches": 12, "direction": "back",
                                      "pwm": 60})]),
        quiet_msg())
    with patched(ctx, chat):
        out = vm._run_text("back up a foot", "tester", False)
    assert out["ok"] is True, out
    t = out["timing"]
    assert len(t["rounds_s"]) == 1 and t["model_s"] >= 0  # one action round, no confirm
    assert t["total_s"] >= t["model_s"]
    req = out["request"]
    assert req["messages"][0]["role"] == "system"
    assert req["messages"][1] == {"role": "user", "content": "back up a foot"}
    assert "drive_distance" in [t["function"]["name"] for t in req["tools"]]


def test_page_shows_last_answer_only_with_details():
    assert 'id="result"' in vm.PAGE
    assert "sent to the model" in vm.PAGE
    assert "tools the model can call" in vm.PAGE
    assert "<details" not in vm.PAGE
    assert 'id="log"' not in vm.PAGE and "prepend" not in vm.PAGE


def test_apply_delta_reassembles_content_and_tool_calls():
    st = vm._new_stream_state()
    vm._apply_delta(st, {"content": "I will drive ",
                         "tool_calls": [{"index": 0, "id": "c1",
                                         "function": {"name": "drive_dis",
                                                      "arguments": '{"dist'}}]})
    vm._apply_delta(st, {"content": "forward.",
                         "tool_calls": [{"index": 0,
                                         "function": {"arguments": 'ance_in": 12}'}}]})
    vm._apply_delta(st, {"reasoning_content": "user wants ",
                         "tool_calls": [{"index": 1, "id": "c2",
                                         "function": {"name": "stop",
                                                      "arguments": "{}"}}]})
    vm._apply_delta(st, {"reasoning_content": "to move."})
    msg = vm._stream_state_to_msg(st)
    assert msg["content"] == "I will drive forward."
    assert msg["tool_calls"] == [
        {"id": "c1", "function": {"name": "drive_dis",
                                  "arguments": '{"distance_in": 12}'}},
        {"id": "c2", "function": {"name": "stop", "arguments": "{}"}}]
    assert msg["_thinking"] == "user wants to move."
    # junk deltas never break reassembly
    vm._apply_delta(st, None)
    vm._apply_delta(st, {"content": ""})
    vm._apply_delta(st, {"tool_calls": [{"index": "x"}]})
    vm._apply_delta(st, {"tool_calls": "junk"})


def test_single_action_round_breaks_loop():
    ctx, calls = make_ctx()
    chat = chat_script(
        tool_msg([("drive_distance", {"distance_inches": 24, "direction": "forward",
                                      "pwm": 70})]),
        quiet_msg("never asked"))
    with patched(ctx, chat):
        out = vm._run_text("go forward", "tester", False)
    assert out["ok"] is True, out
    assert ("drive_distance", 24, "forward", 70) in calls
    assert len(chat.seen) == 1, "no confirm round after an action round"
    assert out["reply"] == "done: forward 24 in at PWM 70", out


def test_action_round_prose_becomes_verdict():
    ctx, calls = make_ctx()
    chat = chat_script(
        tool_msg([("drive_distance", {"distance_inches": 24, "direction": "forward",
                                      "pwm": 70})], content="moving now"),
        quiet_msg("never asked"))
    with patched(ctx, chat):
        out = vm._run_text("go forward", "tester", False)
    assert out["ok"] is True, out
    assert len(chat.seen) == 1
    assert out["reply"] == "moving now", out


def test_failure_ends_run_without_second_round():
    ctx, calls = make_ctx(fail_drive="operator stop is latched")
    chat = chat_script(
        tool_msg([("drive_distance", {"distance_inches": 24, "direction": "forward",
                                      "pwm": 70})]))
    with patched(ctx, chat):
        out = vm._run_text("go forward", "tester", False)
    assert out["ok"] is False, out
    assert "latched" in (out.get("error") or ""), out
    assert len(chat.seen) == 1, "failures end the run, no explanation round"


def test_batch_round_executes_every_call():
    ctx, calls = make_ctx()
    chat = chat_script(
        tool_msg([("drive_distance", {"distance_inches": 12, "direction": "back",
                                      "pwm": 60}),
                  ("stop", {})]),
        quiet_msg("never asked"))
    with patched(ctx, chat):
        out = vm._run_text("back up then stop", "tester", False)
    assert out["ok"] is True, out
    assert ("drive_distance", 12, "back", 60) in calls
    assert ("stop",) in calls
    assert len(chat.seen) == 1, "one batched action round"


def test_unknown_tool_is_an_error_not_a_drive():
    ctx, calls = make_ctx()
    chat = chat_script(
        tool_msg([("teleport", {"where": "mars"})]),
        quiet_msg("my mistake"),
        quiet_msg("sorry"))
    with patched(ctx, chat):
        out = vm._run_text("beam me up", "tester", False)
    assert out["ok"] is False, out
    assert calls == []


# ---- routes ---------------------------------------------------------------------

def test_command_route_validation_and_flow():
    ctx, calls = make_ctx()
    mcp = FakeMCP()
    old, old_chat = vm.CTX, vm._chat
    vm.register(mcp, ctx)
    cmd = mcp.routes["/voice/command"]
    try:
        r = run(cmd(fake_request({"text": "   "})))
        assert r.status_code == 400, r.body
        vm._chat = chat_script(
            tool_msg([("drive_distance", {"distance_inches": 12, "direction": "back",
                                          "pwm": 60})]),
            quiet_msg())
        r = run(cmd(fake_request({"text": "back up a foot"})))
        body = json.loads(r.body)
        assert r.status_code == 200, body
        assert body["ok"] is True and body["model"] == vm.model_name(), body
        assert ("drive_distance", 12, "back", 60) in calls
        r = run(cmd(fake_request({"text": "x" * (vm.MAX_TEXT_CHARS + 1)})))
        assert r.status_code == 400, r.body
    finally:
        vm.CTX, vm._chat = old, old_chat


def test_start_and_progress_flow_reports_stages():
    ctx, calls = make_ctx()
    mcp = FakeMCP()
    old, old_chat, old_stream = vm.CTX, vm._chat, vm._stream_chat
    vm.register(mcp, ctx)
    try:
        def no_stream(messages, on_delta, model=None, extras=None, tools=None):
            raise RuntimeError("streaming unavailable in tests")
        vm._stream_chat = no_stream
        chat = chat_script(
            tool_msg([("drive_distance", {"distance_inches": 12, "direction": "back",
                                          "pwm": 60})], content="backing up now"),
            quiet_msg())
        vm._chat = chat
        r = run(mcp.routes["/voice/start"](
            fake_request({"text": "back up a foot"})))
        assert r.status_code == 202, r.body
        run_id = json.loads(r.body)["id"]
        assert run_id
        deadline = time.monotonic() + 10
        snap = {}
        while time.monotonic() < deadline:
            snap = json.loads(run(mcp.routes["/voice/progress"](
                fake_request({}))).body)
            if snap.get("id") == run_id and snap.get("stage") in ("done", "error"):
                break
            time.sleep(0.05)
        assert snap.get("stage") == "done", snap
        assert snap["out"]["ok"] is True, snap
        assert snap["thinking"], "fallback path still reports the reply as thinking"
        assert snap["tool_calls"][0]["tool"] == "drive_distance"
        assert snap["request"]["messages"][1]["content"] == "back up a foot"
        assert ("drive_distance", 12, "back", 60) in calls
        for seen in chat.seen:
            for m in seen:
                assert not any(k.startswith("_") for k in m), seen
        assert not vm._lock.locked(), "run must release the page lock"
    finally:
        vm.CTX, vm._chat, vm._stream_chat = old, old_chat, old_stream


def test_clean_strips_private_keys_before_router():
    msgs = [{"role": "assistant", "content": "hi", "_thinking": "hmm",
             "tool_calls": []}]
    assert vm._clean(msgs) == [{"role": "assistant", "content": "hi",
                                "tool_calls": []}]


def test_clean_adds_openai_type_to_replayed_tool_calls():
    msgs = [{"role": "assistant", "content": "",
             "tool_calls": [{"id": "c1",
                             "function": {"name": "stop", "arguments": "{}"}}]}]
    out = vm._clean(msgs)
    assert out[0]["tool_calls"] == [{"id": "c1", "type": "function",
                                     "function": {"name": "stop",
                                                  "arguments": "{}"}}]
    # already-typed calls and non-dicts pass through untouched
    msgs = [{"role": "assistant",
             "tool_calls": [{"id": "c2", "type": "function",
                             "function": {"name": "stop", "arguments": "{}"}}]},
            "just a string"]
    assert vm._clean(msgs) == msgs


def test_second_round_replays_typed_tool_calls_to_router():
    # Regression test for the live router 400: the answer round must carry
    # type:"function" on the round-1 assistant tool calls.
    ctx, _ = make_ctx()
    script = [
        {"choices": [{"message": {"content": "", "tool_calls": [
            {"id": "c1", "function": {"name": "read_telemetry",
                                      "arguments": "{}"}}]}}]},
        {"choices": [{"message": {"content": "all quiet",
                                  "tool_calls": []}}]},
    ]
    seen = []

    def fake_post(payload):
        seen.append(copy.deepcopy(payload))
        return script.pop(0), []

    def no_stream(messages, on_delta, model=None, extras=None, tools=None):
        raise RuntimeError("no stream in tests")

    old_ctx, old_post, old_stream = vm.CTX, vm._post_chat, vm._stream_chat
    vm.CTX, vm._post_chat, vm._stream_chat = ctx, fake_post, no_stream
    try:
        out = vm._run_text("what does the telemetry say", "tester", False,
                           progress=lambda **k: None)
    finally:
        vm.CTX, vm._post_chat, vm._stream_chat = old_ctx, old_post, old_stream
    assert out["ok"] is True, out
    assert out["reply"] == "all quiet", out
    assert len(seen) == 2, seen
    replayed = [m for m in seen[1]["messages"] if m.get("role") == "assistant"
                and m.get("tool_calls")]
    assert replayed, seen[1]
    tc = replayed[0]["tool_calls"][0]
    assert tc.get("type") == "function", tc
    assert not any(k.startswith("_") for m in seen[1]["messages"]
                   for k in m), seen[1]


def _reset_models_cache():
    with vm._models_lock:
        vm._models_cache.update(at=0.0, names=[])


def test_voice_models_lists_router_groups_and_singles():
    tags = {"models": [
        {"name": "chat", "details": {"family": "group", "members": ["a", "b"]}},
        {"name": "Qwen3.8-Flash-Next-oQ4e-mtp"},
        {"name": "Qwen3.8-Flash-Next-oQ4e-mtp"},
        {"name": "text-embedding-nomic", "details": {}},
        {"name": "BAAI-bge-reranker-v2", "details": {}},
        "junk",
    ]}

    class FakeResp:
        def __init__(self, obj):
            self._b = json.dumps(obj).encode()
        def read(self, *a):
            return self._b
        def __enter__(self):
            return self
        def __exit__(self, *a):
            return False

    seen = []

    def fake_open(req, timeout=10):
        seen.append(req.full_url)
        return FakeResp(tags)

    real_open = vm.urllib.request.urlopen
    __import__("os").environ.pop("ELLAMA_VOICE_MODELS", None)
    vm.urllib.request.urlopen = fake_open
    _reset_models_cache()
    try:
        got = vm.voice_models()
        got2 = vm.voice_models()
    finally:
        vm.urllib.request.urlopen = real_open
    names = [m["name"] for m in got]
    assert got[0] == {"name": vm.model_name(), "usable": True}, got
    assert "chat" in names and "Qwen3.8-Flash-Next-oQ4e-mtp" in names, names
    assert names.count("Qwen3.8-Flash-Next-oQ4e-mtp") == 1, names
    assert not any("embed" in n or "rerank" in n for n in names), names
    assert names.index("chat") < names.index("Qwen3.8-Flash-Next-oQ4e-mtp"), names
    by_name = {m["name"]: m["usable"] for m in got}
    assert by_name["chat"] is None, got  # groups stay selectable
    assert got2 == got and len(seen) == 1, (seen, got2)  # cached
    assert seen[0].endswith("/api/tags"), seen


def test_voice_models_falls_back_to_default_when_router_down():
    def no_router(req, timeout=10):
        raise RuntimeError("router away")

    real_open = vm.urllib.request.urlopen
    vm.urllib.request.urlopen = no_router
    _reset_models_cache()
    try:
        assert vm.voice_models() == [{"name": vm.model_name(), "usable": True}]
    finally:
        vm.urllib.request.urlopen = real_open


def test_voice_models_env_override_wins():
    import os
    os.environ["ELLAMA_VOICE_MODELS"] = "tiny-a, tiny-b"
    _reset_models_cache()
    try:
        assert vm.voice_models() == [
            {"name": vm.model_name(), "usable": True},
            {"name": "tiny-a", "usable": None},
            {"name": "tiny-b", "usable": None}]
    finally:
        del os.environ["ELLAMA_VOICE_MODELS"]


def test_extras_for_effort_mapping():
    assert vm._extras_for_effort("default") == {}
    assert vm._extras_for_effort("bogus") == {}
    assert vm._extras_for_effort("low") == {"reasoning_effort": "low"}
    assert vm._extras_for_effort("minimal") == {"reasoning_effort": "minimal"}
    assert vm._extras_for_effort("off") == {"enable_thinking": False}


def test_chat_applies_model_and_strips_rejected_knob():
    import io
    import urllib.error as urlerr
    calls = []

    class FakeResp:
        def __init__(self, obj):
            self._b = json.dumps(obj).encode()
        def read(self, *a):
            return self._b
        def __enter__(self):
            return self
        def __exit__(self, *a):
            return False

    script = [
        urlerr.HTTPError(
            "http://router/chat/completions", 400, "Bad Request", {},
            io.BytesIO(b'{"error": {"message": "Unrecognized request argument '
                       b'supplied: reasoning_effort"}}')),
        FakeResp({"choices": [{"message": {"content": "done",
                                            "tool_calls": []}}]}),
    ]

    def fake_open(req, timeout=300):
        calls.append(json.loads(req.data.decode()))
        nxt = script.pop(0)
        if isinstance(nxt, Exception):
            raise nxt
        return nxt

    real_open = vm.urllib.request.urlopen
    vm.urllib.request.urlopen = fake_open
    try:
        msg = vm._chat([{"role": "user", "content": "hi"}], [],
                       model="tiny-model", extras={"reasoning_effort": "low"})
    finally:
        vm.urllib.request.urlopen = real_open
    assert len(calls) == 2, calls
    assert calls[0]["model"] == "tiny-model"
    assert calls[0]["reasoning_effort"] == "low"
    assert "reasoning_effort" not in calls[1]
    assert calls[1]["model"] == "tiny-model"
    assert msg["_dropped"] == ["reasoning_effort"]
    assert msg["content"] == "done"


def test_start_passes_levers_and_reports_settings():
    ctx, calls = make_ctx()
    mcp = FakeMCP()
    old, old_post, old_stream = vm.CTX, vm._post_chat, vm._stream_chat
    vm.register(mcp, ctx)
    payloads = []
    responses = [
        {"choices": [{"message": {"content": "", "tool_calls": [
            {"id": "c1", "function": {
                "name": "turn_degrees",
                "arguments": json.dumps({"degrees": 90, "direction": "left",
                                          "pwm": 80})}}]}}]},
        {"choices": [{"message": {"content": "done", "tool_calls": []}}]},
    ]

    def fake_post(payload):
        payloads.append(copy.deepcopy(payload))
        return responses.pop(0), []

    def no_stream(messages, on_delta, model=None, extras=None, tools=None):
        raise RuntimeError("no stream in tests")

    vm._post_chat, vm._stream_chat = fake_post, no_stream
    try:
        r = run(mcp.routes["/voice/start"](
            fake_request({"text": "spin left", "dry_run": True,
                          "model": "tiny-model", "effort": "low"})))
        assert r.status_code == 202, r.body
        run_id = json.loads(r.body)["id"]
        deadline = time.monotonic() + 10
        snap = {}
        while time.monotonic() < deadline:
            snap = json.loads(run(mcp.routes["/voice/progress"](
                fake_request({}))).body)
            if snap.get("id") == run_id and snap.get("stage") in ("done", "error"):
                break
            time.sleep(0.05)
        assert snap.get("stage") == "done", snap
        assert payloads and all(p["model"] == "tiny-model" for p in payloads)
        assert payloads[0].get("reasoning_effort") == "low", payloads[0]
        st = snap["out"]["settings"]
        assert st["model"] == "tiny-model" and st["effort"] == "low", st
        assert st["extras_dropped"] == []
    finally:
        vm.CTX, vm._post_chat, vm._stream_chat = old, old_post, old_stream


def reset_demo():
    vm.DEMO.update(on=False, saved_policy=None, saved_guard=None,
                   policy_applied=False, guard_applied=False)


def test_demo_toggle_saves_applies_and_restores():
    ctx, calls = make_ctx()
    mcp = FakeMCP()
    old = vm.CTX
    vm.register(mcp, ctx)
    reset_demo()
    try:
        r = run(mcp.routes["/voice/demo"](fake_request({"on": True})))
        body = json.loads(r.body)
        assert r.status_code == 200 and body["demo"]["on"] is True, body
        assert ("set_required_sensors", []) in calls, calls
        assert ("set_guard", "tilt", "warn", None, None) in calls, calls
        assert ctx.link.policy.required == [], ctx.link.policy.required
        assert ctx.link.tilt.mode == "warn"
        assert vm.DEMO["saved_policy"] == ["enc", "imu"], vm.DEMO
        st = json.loads(run(mcp.routes["/voice/state"](
            fake_request({}))).body)
        assert st["demo"]["on"] is True, st
        r = run(mcp.routes["/voice/demo"](fake_request({"on": False})))
        body = json.loads(r.body)
        assert body["demo"]["on"] is False, body
        assert ("set_required_sensors", ["enc", "imu"]) in calls, calls
        assert ("set_guard", "tilt", "on", 25.0, 1.0) in calls, calls
        assert ctx.link.policy.required == ["enc", "imu"]
        assert ctx.link.tilt.mode == "on"
    finally:
        reset_demo()
        vm.CTX = old


def test_demo_toggle_without_robot_still_reports_honestly():
    ctx, _ = make_ctx()
    ctx.link = None
    mcp = FakeMCP()
    old = vm.CTX
    vm.register(mcp, ctx)
    reset_demo()
    try:
        r = run(mcp.routes["/voice/demo"](fake_request({"on": True})))
        body = json.loads(r.body)
        assert body["demo"]["on"] is True, body
        assert body["demo"]["policy_applied"] is False, body
        r = run(mcp.routes["/voice/demo"](fake_request({"on": False})))
        assert json.loads(r.body)["demo"]["on"] is False
    finally:
        reset_demo()
        vm.CTX = old


def test_demo_run_offers_jog_only_and_forces_open_loop():
    ctx, calls = make_ctx()
    script = [
        {"choices": [{"message": {"content": "", "tool_calls": [
            {"id": "c1", "function": {
                "name": "jog",
                "arguments": json.dumps({"left_pwm": 70, "right_pwm": 70,
                                          "duration_s": 2})}}]}}]},
        {"choices": [{"message": {"content": "done", "tool_calls": []}}]},
    ]
    seen = []

    def fake_post(payload):
        seen.append(copy.deepcopy(payload))
        return script.pop(0), []

    def no_stream(messages, on_delta, model=None, extras=None, tools=None):
        raise RuntimeError("no stream in tests")

    old_ctx, old_post, old_stream = vm.CTX, vm._post_chat, vm._stream_chat
    vm.CTX, vm._post_chat, vm._stream_chat = ctx, fake_post, no_stream
    reset_demo()
    try:
        out = vm._run_text("drive forward at a medium speed for a couple seconds",
                           "tester", False, demo=True)
    finally:
        reset_demo()
        vm.CTX, vm._post_chat, vm._stream_chat = old_ctx, old_post, old_stream
    assert out["ok"] is True, out
    assert [t["function"]["name"] for t in seen[0]["tools"]] == [
        "jog", "stop", "read_telemetry", "sensors", "read_range", "guards"], seen[0]
    assert "DEMO MODE" in seen[0]["messages"][0]["content"]
    assert ("jog", 70, 70, 2, False) in calls, calls
    assert out["settings"]["demo"] is True, out


def test_demo_degree_request_becomes_timed_spin_guess():
    ctx, calls = make_ctx()
    script = [
        {"choices": [{"message": {"content": "no IMU here, so a timed spin instead",
                                  "tool_calls": [
            {"id": "c1", "function": {
                "name": "jog",
                "arguments": json.dumps({"left_pwm": -85, "right_pwm": 85,
                                          "duration_s": 2})}}]}}]},
        {"choices": [{"message": {"content": "timed spin done", "tool_calls": []}}]},
    ]

    def fake_post(payload):
        return script.pop(0), []

    def no_stream(messages, on_delta, model=None, extras=None, tools=None):
        raise RuntimeError("no stream in tests")

    old_ctx, old_post, old_stream = vm.CTX, vm._post_chat, vm._stream_chat
    vm.CTX, vm._post_chat, vm._stream_chat = ctx, fake_post, no_stream
    reset_demo()
    try:
        out = vm._run_text("spin left 90 degrees", "tester", False, demo=True)
    finally:
        reset_demo()
        vm.CTX, vm._post_chat, vm._stream_chat = old_ctx, old_post, old_stream
    assert out["ok"] is True, out
    assert ("jog", -85, 85, 2, False) in calls, calls
    assert "turn_degrees" not in json.dumps(out["tool_calls"]), out
    assert "timed spin" in (out.get("reply") or ""), out


def test_normal_run_unaffected_by_demo_code():
    ctx, calls = make_ctx()
    reset_demo()
    assert vm.DEMO["on"] is False
    assert [t["function"]["name"] for t in vm.VOICE_TOOLS] == [
        "drive_distance", "turn_degrees", "drive_arc", "drive_until_range",
        "jog", "stop", "read_telemetry", "sensors", "read_range", "guards"]
    assert "require_telemetry" not in json.dumps(vm.VOICE_TOOLS)


def test_probe_true_on_tool_call_false_on_prose():
    def run_probe(script):
        script = list(script)
        old = vm._post_chat
        vm._post_chat = lambda payload, timeout=30: (script.pop(0), [])
        try:
            return vm._probe_tool_support("candidate")
        finally:
            vm._post_chat = old

    calls = {"choices": [{"message": {"content": "",
                                       "tool_calls": [{"id": "c1", "function": {
                                           "name": "ping",
                                           "arguments": '{"reason": "test"}'}}]}}]}
    assert run_probe([calls]) is True
    assert run_probe([{"choices": [{"message": {"content": "sure thing",
                                                 "tool_calls": []}}]}]) is False


def test_probe_400_means_no_tools_but_timeout_is_unknown():
    def fake_400(payload, timeout=30):
        raise vm._ChatFailed("router HTTP 400: bad request", [])

    def fake_timeout(payload, timeout=30):
        raise vm._ChatFailed("router call failed: timed out", [])

    old = vm._post_chat
    try:
        vm._post_chat = fake_400
        # 400 without the knob names is a refusal, surfaced by _check_worker
        try:
            vm._probe_tool_support("candidate")
            raised_400 = None
        except Exception as e:
            raised_400 = e
        assert isinstance(raised_400, vm._ChatFailed)
        vm._post_chat = fake_timeout
        try:
            vm._probe_tool_support("candidate")
            raised_to = None
        except Exception as e:
            raised_to = e
        assert isinstance(raised_to, vm._ChatFailed)
    finally:
        vm._post_chat = old


def test_check_worker_caches_verdicts_and_skips_unknowns():
    import tempfile, os as _os
    d = tempfile.mkdtemp(prefix="voice_support_")
    cache = _os.path.join(d, "support.json")
    old_file = vm._SUPPORT_FILE
    vm._SUPPORT_FILE = cache
    old_probe = vm._probe_tool_support

    def fake_probe(model):
        if model == "good-m":
            return True
        if model == "bad-m":
            return False
        raise vm._ChatFailed("router call failed: timed out", [])

    vm._probe_tool_support = fake_probe
    try:
        vm._check_worker(["good-m", "bad-m", "flaky-m"])
        with open(cache, encoding="utf-8") as f:
            saved = json.load(f)
        assert saved == {"good-m": {"ok": True},
                         "bad-m": {"ok": False}}, saved
        with vm._check_lock:
            prog = dict(vm._check_progress)
        assert prog["running"] is False and prog["done"] == 3, prog
    finally:
        vm._probe_tool_support = old_probe
        vm._SUPPORT_FILE = old_file


def test_models_check_route_runs_check_to_completion():
    ctx, _ = make_ctx()
    mcp = FakeMCP()
    old = vm.CTX
    vm.register(mcp, ctx)

    class FakeResp:
        def __init__(self, obj):
            self._b = json.dumps(obj).encode()
        def read(self, *a):
            return self._b
        def __enter__(self):
            return self
        def __exit__(self, *a):
            return False

    tags = {"models": [{"name": "solo-m"}]}
    real_open, real_probe = vm.urllib.request.urlopen, vm._probe_tool_support
    import tempfile, os as _os
    d = tempfile.mkdtemp(prefix="voice_support_")
    old_file = vm._SUPPORT_FILE
    vm._SUPPORT_FILE = _os.path.join(d, "support.json")
    vm.urllib.request.urlopen = lambda req, timeout=10: FakeResp(tags)
    vm._probe_tool_support = lambda model: True
    _reset_models_cache()
    try:
        r = run(mcp.routes["/voice/models/check"](fake_request({})))
        assert r.status_code == 202, r.body
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            st = json.loads(run(mcp.routes["/voice/state"](
                fake_request({}))).body)
            if not st["checking"]["running"]:
                break
            time.sleep(0.05)
        names = {m["name"]: m["usable"] for m in st["models"]}
        assert names.get("solo-m") is True, st["models"]
        # second call with nothing new: nothing to do
        r = run(mcp.routes["/voice/models/check"](fake_request({})))
        assert json.loads(r.body)["started"] is False, r.body
    finally:
        vm.urllib.request.urlopen = real_open
        vm._probe_tool_support = real_probe
        vm._SUPPORT_FILE = old_file
        vm.CTX = old


def test_unknown_effort_falls_back_to_default():
    ctx, _ = make_ctx()
    payloads = []

    def fake_post(payload):
        payloads.append(copy.deepcopy(payload))
        return {"choices": [{"message": {"content": "done", "tool_calls": []}}]}, []

    def no_stream(messages, on_delta, model=None, extras=None, tools=None):
        raise RuntimeError("no stream in tests")

    old_ctx, old_post, old_stream = vm.CTX, vm._post_chat, vm._stream_chat
    vm.CTX, vm._post_chat, vm._stream_chat = ctx, fake_post, no_stream
    try:
        out = vm._run_text("wave hello", "tester", True, effort="turbo")
    finally:
        vm.CTX, vm._post_chat, vm._stream_chat = old_ctx, old_post, old_stream
    assert out["ok"] is True, out  # prose answered, no motion needed
    assert out["reply"] == "done", out
    assert out["settings"]["effort"] == "default", out
    assert all("reasoning_effort" not in p and "enable_thinking" not in p
               for p in payloads), payloads


def test_second_start_while_running_gets_409():
    ctx, _ = make_ctx()
    mcp = FakeMCP()
    old = vm.CTX
    vm.register(mcp, ctx)
    try:
        assert vm._lock.acquire(blocking=False)
        try:
            r = run(mcp.routes["/voice/start"](fake_request({"text": "go"})))
            assert r.status_code == 409, r.body
        finally:
            vm._lock.release()
    finally:
        vm.CTX = old


def test_state_reports_model():
    ctx, _ = make_ctx()
    mcp = FakeMCP()
    old = vm.CTX
    vm.register(mcp, ctx)
    try:
        body = json.loads(run(mcp.routes["/voice/state"](
            fake_request({}))).body)
        assert body["model"] == vm.model_name(), body
        assert body["busy"] is False
        names = [t["name"] for t in body["tools"]]
        assert len(names) == 10 and "drive_distance" in names, body
        assert all(t["description"] for t in body["tools"])
        assert body["models"][0] == {"name": vm.model_name(),
                                              "usable": True}, body
        assert body["efforts"] == ["default", "low", "minimal", "off"], body
        assert set(body["checking"]) >= {"running", "done", "total"}, body
    finally:
        vm.CTX = old


if __name__ == "__main__":
    test_validate_text()
    test_register_routes_and_modules_card()
    test_dry_run_makes_no_drive_call()
    test_executes_tool_call_and_releases_lease()
    test_stop_needs_no_lease()
    test_lease_held_by_other_names_holder()
    test_drive_failure_is_reported_not_hidden()
    test_chatter_gets_brief_reply_no_followup()
    test_question_answered_without_motion()
    test_cannot_prefix_accepted_without_followup()
    test_instant_refusal_matches_and_ignores()
    test_instant_refusal_skips_model_entirely()
    test_refusal_of_parsing()
    test_probe_true_on_tool_call_false_on_prose()
    test_probe_400_means_no_tools_but_timeout_is_unknown()
    test_check_worker_caches_verdicts_and_skips_unknowns()
    test_models_check_route_runs_check_to_completion()
    test_demo_toggle_saves_applies_and_restores()
    test_demo_toggle_without_robot_still_reports_honestly()
    test_demo_run_offers_jog_only_and_forces_open_loop()
    test_demo_degree_request_becomes_timed_spin_guess()
    test_normal_run_unaffected_by_demo_code()
    test_voice_models_lists_router_groups_and_singles()
    test_voice_models_falls_back_to_default_when_router_down()
    test_voice_models_env_override_wins()
    test_clean_strips_private_keys_before_router()
    test_clean_adds_openai_type_to_replayed_tool_calls()
    test_second_round_replays_typed_tool_calls_to_router()
    test_extras_for_effort_mapping()
    test_chat_applies_model_and_strips_rejected_knob()
    test_start_passes_levers_and_reports_settings()
    test_unknown_effort_falls_back_to_default()
    test_apply_delta_reassembles_content_and_tool_calls()
    test_start_and_progress_flow_reports_stages()
    test_second_start_while_running_gets_409()
    test_response_carries_timing_and_request_echo()
    test_page_shows_last_answer_only_with_details()
    test_single_action_round_breaks_loop()
    test_action_round_prose_becomes_verdict()
    test_failure_ends_run_without_second_round()
    test_batch_round_executes_every_call()
    test_unknown_tool_is_an_error_not_a_drive()
    test_command_route_validation_and_flow()
    test_state_reports_model()
    print("voice_module: all tests passed")
