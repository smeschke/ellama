#!/usr/bin/env python3
"""Phone camera over WebRTC: the low-latency replacement for IP-webcam MJPEG.

Ported from ~/phone_server.py (standalone demo). The computer serves a tiny
HTTPS page; the phone opens it in Chrome and pushes its camera back over
WebRTC. Why this beats MJPEG polling (/video, /video/mjpeg, /shot.jpg):

  * the phone pushes at a steady 640x480@20; the daemon never polls,
  * only the newest frame is kept (``_consume`` overwrites ``_latest``), so no
    backlog builds up in the uplink the way consecutive MJPEG GETs queue,
  * the browser dashboard and the AprilTag detector read the same cached
    frame instead of opening one MJPEG connection each.

Two phones at once: slot 1 is the detector/annotated camera, slot 2 is the
spare (raw view on the dashboard). Each slot has its own page (/ and /cam2)
and a new offer only replaces that slot's connection.

Setup: pip install aiortc aiohttp opencv-python numpy (cryptography for the
self-signed cert, only generated once). Then on each phone (same Wi-Fi) open
its https:// address from status(). Chrome warns "connection not private"
(self-signed) -> Advanced -> Proceed -> Start camera. Start locks the phone
to landscape. A truly-off screen kills the camera in any browser, so the
page has a "Dim screen" button instead (black overlay, tap to restore).
"""

import datetime
import os
import socket
import ssl
import threading
import time

PORT = 8443
WIDTH, HEIGHT, FPS = 640, 480, 20   # keep these low for low lag
HERE = os.path.dirname(os.path.abspath(__file__))
HOME = os.path.expanduser("~")
# Reuse the standalone script's cert when it exists, else keep one next to us.
CERT = os.path.join(HOME, "cam_cert.pem")
KEY = os.path.join(HOME, "cam_key.pem")
if not (os.path.exists(CERT) and os.path.exists(KEY)):
    CERT = os.path.join(HERE, "cam_cert.pem")
    KEY = os.path.join(HERE, "cam_key.pem")

MAX_CAMS = 2  # slot 1: detector camera, slot 2: spare

_latest = {1: None, 2: None}
_latest_time = {1: 0.0, 2: 0.0}
_lock = threading.Lock()
_pcs = {1: set(), 2: set()}
_server_thread = None
_server_started = threading.Event()
_server_error = None


def _slot(cam):
    try:
        cam = int(cam)
    except (TypeError, ValueError):
        cam = 1
    return min(max(cam, 1), MAX_CAMS)

PAGE = """<!doctype html>
<html><head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Robot cam __N__</title>
<style>
 body{font-family:sans-serif;background:#111;color:#eee;text-align:center;margin:0;padding:12px}
 video{width:100%;max-width:640px;background:#000}
 button{font-size:20px;padding:12px 24px;margin:10px}
 #blackout{position:fixed;inset:0;background:#000;z-index:10}
</style></head>
<body>
<button id="go">Start camera</button>
<button id="dim">Dim screen</button>
<div id="status">camera __N__: idle</div>
<video id="v" autoplay playsinline muted></video>
<div id="blackout" hidden></div>
<script>
const W=__W__, H=__H__, F=__F__;
const status = t => document.getElementById('status').textContent = t;
let pc;
document.getElementById('go').onclick = async () => {
  try {
    // landscape: needs fullscreen first on most phones; skipped if refused
    try { await document.documentElement.requestFullscreen(); } catch(e) {}
    try { await screen.orientation.lock('landscape'); } catch(e) {}
    // keep the screen on so the phone doesn't sleep and kill the stream
    try { await navigator.wakeLock.request('screen'); } catch(e) {}
    const stream = await navigator.mediaDevices.getUserMedia({
      audio: false,
      video: { facingMode: 'environment', width:{ideal:W}, height:{ideal:H}, frameRate:{ideal:F, max:F} }
    });
    document.getElementById('v').srcObject = stream;
    if (pc) pc.close();
    pc = new RTCPeerConnection({ iceServers: [] });   // local network only
    stream.getTracks().forEach(t => pc.addTrack(t, stream));
    pc.onconnectionstatechange = () => status('connection: ' + pc.connectionState);
    await pc.setLocalDescription(await pc.createOffer());
    await new Promise(res => {
      if (pc.iceGatheringState === 'complete') return res();
      pc.onicegatheringstatechange = () => { if (pc.iceGatheringState === 'complete') res(); };
      setTimeout(res, 2000);
    });
    const r = await fetch('/offer?cam=__N__', {
      method: 'POST', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({ sdp: pc.localDescription.sdp, type: pc.localDescription.type })
    });
    await pc.setRemoteDescription(await r.json());
    stream.getVideoTracks()[0].onended = () =>
      status('camera stopped (screen off?) -- reopen the page and tap Start camera');
  } catch (e) { status('error: ' + e); }
};
// screen-off substitute: the camera dies if the screen truly turns off in a
// browser, so this just blacks the page out (screen stays on but dark --
// nearly free on OLED). Tap anywhere to bring the page back.
document.getElementById('dim').onclick = () => {
  document.getElementById('blackout').hidden = false;
};
document.getElementById('blackout').onclick = () => {
  document.getElementById('blackout').hidden = true;
};
document.addEventListener('visibilitychange', () => {
  if (document.hidden) status('page hidden -- the stream may have paused');
});
</script>
</body></html>
""".replace("__W__", str(WIDTH)).replace("__H__", str(HEIGHT)).replace("__F__", str(FPS))


def page(cam=1):
    """The phone page for one slot."""
    return PAGE.replace("__N__", str(_slot(cam)))


def get_latest_frame(max_age=1.0, cam=1):
    """Newest frame (BGR numpy array), or None if nothing fresh has arrived."""
    cam = _slot(cam)
    with _lock:
        if _latest[cam] is None or time.time() - _latest_time[cam] > max_age:
            return None
        return _latest[cam]


def get_latest_jpg(max_age=1.0, quality=80, cam=1):
    """Newest frame as JPEG bytes (for MJPEG-era consumers), or None."""
    frame = get_latest_frame(max_age, cam)
    if frame is None:
        return None
    try:
        import cv2
    except ImportError:
        return None
    ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, quality])
    return jpg.tobytes() if ok else None


def frame_age_s(cam=1):
    """Seconds since the last WebRTC frame arrived, or None if never."""
    cam = _slot(cam)
    with _lock:
        if _latest[cam] is None:
            return None
        return time.time() - _latest_time[cam]


async def _consume(track, cam):
    from aiortc.mediastreams import MediaStreamError
    while True:
        try:
            frame = await track.recv()
        except MediaStreamError:
            print("Phone camera %d: video track ended" % cam)
            return
        img = frame.to_ndarray(format="bgr24")
        with _lock:   # only the newest frame is kept, so no lag builds up
            _latest[cam] = img
            _latest_time[cam] = time.time()


async def _index(request):
    from aiohttp import web
    cam = 2 if request.path.rstrip("/") == "/cam2" else 1
    return web.Response(text=page(cam), content_type="text/html")


async def _offer(request):
    from aiortc import RTCPeerConnection, RTCSessionDescription
    cam = _slot(request.query.get("cam", 1))
    params = await request.json()
    # one phone per slot: a new offer only replaces this slot's connection
    for old in list(_pcs[cam]):
        await old.close()
        _pcs[cam].discard(old)

    pc = RTCPeerConnection()
    _pcs[cam].add(pc)

    @pc.on("track")
    def on_track(track, cam=cam):
        if track.kind == "video":
            print("Phone camera %d connected" % cam)
            import asyncio
            asyncio.ensure_future(_consume(track, cam))

    @pc.on("connectionstatechange")
    async def on_state():
        print("Phone camera %d connection:" % cam, pc.connectionState)
        if pc.connectionState in ("failed", "closed"):
            await pc.close()
            _pcs[cam].discard(pc)

    await pc.setRemoteDescription(RTCSessionDescription(sdp=params["sdp"], type=params["type"]))
    await pc.setLocalDescription(await pc.createAnswer())
    from aiohttp import web
    return web.json_response({"sdp": pc.localDescription.sdp, "type": pc.localDescription.type})


def _make_cert():
    """Phones only allow camera access on https pages, so make a self-signed cert once."""
    if os.path.exists(CERT) and os.path.exists(KEY):
        return
    from cryptography import x509
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import rsa
    from cryptography.x509.oid import NameOID

    key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
    name = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, "robot-cam")])
    now = datetime.datetime.now(datetime.timezone.utc)
    cert = (
        x509.CertificateBuilder()
        .subject_name(name).issuer_name(name)
        .public_key(key.public_key())
        .serial_number(x509.random_serial_number())
        .not_valid_before(now - datetime.timedelta(days=1))
        .not_valid_after(now + datetime.timedelta(days=3650))
        .sign(key, hashes.SHA256())
    )
    with open(KEY, "wb") as f:
        f.write(key.private_bytes(serialization.Encoding.PEM,
                                  serialization.PrivateFormat.TraditionalOpenSSL,
                                  serialization.NoEncryption()))
    with open(CERT, "wb") as f:
        f.write(cert.public_bytes(serialization.Encoding.PEM))


def _local_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("8.8.8.8", 80))
        return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


def _run_server():
    global _server_error
    import asyncio
    from aiohttp import web
    loop = None
    try:
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        app = web.Application()
        app.router.add_get("/", _index)
        app.router.add_get("/cam2", _index)
        app.router.add_post("/offer", _offer)
        ctx = ssl.create_default_context(ssl.Purpose.CLIENT_AUTH)
        ctx.load_cert_chain(CERT, KEY)
        runner = web.AppRunner(app)
        loop.run_until_complete(runner.setup())
        loop.run_until_complete(web.TCPSite(runner, "0.0.0.0", PORT, ssl_context=ctx).start())
    except Exception as e:
        _server_error = e
        print("phone camera receiver failed: %s" % e)
    finally:
        _server_started.set()
    if _server_error is None and loop is not None:
        loop.run_forever()


def phone_url(cam=1):
    base = "https://%s:%d" % (_local_ip(), PORT)
    return base if _slot(cam) == 1 else base + "/cam2"


def running():
    return _server_thread is not None and _server_thread.is_alive()


def start():
    """Start the HTTPS/WebRTC receiver in a background thread (idempotent)."""
    global _server_thread
    try:
        import aiortc  # noqa: F401
        import aiohttp  # noqa: F401
    except ImportError as e:
        raise RuntimeError("phone camera needs 'pip install aiortc aiohttp': %s" % e)
    if running():
        return phone_url()
    global _server_error
    _make_cert()
    _server_error = None
    _server_started.clear()
    _server_thread = threading.Thread(target=_run_server, name="phone-cam", daemon=True)
    _server_thread.start()
    _server_started.wait(10.0)
    if _server_error is not None:
        raise RuntimeError("receiver on port %d failed: %s (is %s already running?)"
                           % (PORT, _server_error, phone_url()))
    print("\nCamera 1 phone, open:  %s\nCamera 2 phone, open:  %s\n"
          % (phone_url(1), phone_url(2)))
    return phone_url()


def ensure_started():
    """Best-effort start for daemon paths: never raises, returns url or ''."""
    try:
        return start()
    except Exception as e:
        print("Phone camera not started (%s); MJPEG fallback in use" % e)
        return ""


def _cam_status(cam):
    cam = _slot(cam)
    with _lock:
        has = _latest[cam] is not None
        age = None if _latest[cam] is None else time.time() - _latest_time[cam]
    return {"has_frame": has,
            "frame_age_s": None if age is None else round(age, 2),
            "connections": len(_pcs[cam]),
            "phone_url": phone_url(cam)}


def status():
    """JSON-able state for /cam/state and the dashboard."""
    c1, c2 = _cam_status(1), _cam_status(2)
    out = {"running": running(), "port": PORT,
           "width": WIDTH, "height": HEIGHT, "fps": FPS,
           "cams": {"1": c1, "2": c2},
           # slot-1 keys, kept so old dashboard/tests keep working:
           "url": phone_url(1) if running() else "",
           "phone_url": phone_url(1),
           "has_frame": c1["has_frame"],
           "frame_age_s": c1["frame_age_s"],
           "connections": c1["connections"]}
    out["note"] = ("tap Start camera on the phone" if not c1["has_frame"]
                   else "cam1 live (%ss old)" % c1["frame_age_s"])
    return out
