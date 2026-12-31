"""A pretend robot: the same web addresses as the real one, on this computer. It follows the firmware's rules
(brain-guard.h) in Python, so it is a stand-in for trying the program, not a test of the firmware."""
import io
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

from PIL import Image, ImageDraw

AMOUNTS = {"turn": ("deg", 180), "go": ("mm", 1000), "line": ("x", 1000), "leave": (None, 0)}      # 12 servos: these end by themselves. There is no pretend dock
LOOPS = {"forward", "backward", "left", "right", "side_left", "side_right", "dance", "swing"}
ONCE = {"wave": 3, "salute": 3, "claws_up": 1.5, "claws_down": 1.5, "sit": 1, "stand": 1,
        "look_left": 1, "look_right": 1, "look_up": 1, "look_down": 1, "look_around": 5, "pinch": 3}


def serve(handler):
    class Quiet(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        def log_message(self, *a): pass
        def reply(self, code, data=b"", kind="application/json", **headers):
            if isinstance(data, (dict, list)):
                data = json.dumps(data).encode()
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(data)))
            for k, v in headers.items():
                self.send_header(k.replace("_", "-"), v)
            self.end_headers()
            self.wfile.write(data)
        def do_GET(self):
            n = int(self.headers.get("Content-Length") or 0)
            u = urlparse(self.path)
            try:
                handler(self, self.command, u.path, {k: v[0] for k, v in parse_qs(u.query).items()}, self.rfile.read(n))
            except (BrokenPipeError, ConnectionResetError):
                self.close_connection = True
        do_POST = do_GET
    class Server(ThreadingHTTPServer):
        daemon_threads = True
        def handle_error(self, *a): pass
    s = Server(("127.0.0.1", 0), Quiet)
    threading.Thread(target=s.serve_forever, args=(0.05,), daemon=True).start()
    return s


class FakeBody:
    def __init__(self):
        self.ai = False
        self.log, self.stopped_by_silence = [], 0
        self.playing, self.end, self.heard, self.person_until = None, 0.0, 0.0, 0.0
        self.signs, self.face, self.low = {}, "default", False
        self.server = serve(self.handle)
        self.address = f"127.0.0.1:{self.server.server_port}"

    def tick(self):
        now = time.monotonic()
        if self.playing and now >= self.end:
            self.playing = None
        if self.playing and now - self.heard > 1.0:
            self.playing = None
            self.stopped_by_silence += 1

    def person(self):
        self.playing, self.person_until = None, time.monotonic() + 20

    def handle(self, h, how, path, q, body):
        now = time.monotonic()
        self.tick()
        if path == "/api/ai" and how == "POST":
            self.ai = q.get("allow") == "1"
            self.playing = None if not self.ai else self.playing
            self.log.append("allow" if self.ai else "STOP")
        elif path == "/api/brain" and how == "POST":
            self.heard = now
            cmd, ms = q.get("cmd"), int(q.get("ms", 0))
            if cmd == "stop":
                self.playing = None
                self.log.append("stop")
            elif cmd:
                if not self.ai or now < self.person_until:
                    return h.reply(423, {"error": "A person is in charge"})
                if cmd in AMOUNTS:
                    field, most = AMOUNTS[cmd]
                    if field and not 0 < abs(float(q.get(field, 0))) <= most:
                        return h.reply(400, {"error": "no"})
                    self.playing, self.end = cmd, now + 0.5
                    self.log.append(cmd)
                    cmd = None
                elif cmd not in LOOPS and cmd not in ONCE or (cmd in LOOPS and ms < 200):
                    return h.reply(400, {"error": "no"})
                if cmd:
                    self.playing, self.end = cmd, now + (min(ms, 4000) / 1000 if cmd in LOOPS else ONCE[cmd])
                    self.log.append(cmd)
            self.face = q.get("face", self.face)
            if "mic" in q:
                self.signs = {"mic": q["mic"], "listen": q.get("listen")}
        elif path != "/api/status":
            return h.reply(404, {})
        h.reply(200, {"ai": self.ai, "personDriving": now < self.person_until, "busy": self.playing is not None,
                      "batteryLow": self.low, "posture": "standing"})


def scene(t=0.0, words=""):
    """A drawn room with a ball that rolls through."""
    im = Image.new("RGB", (640, 480), (205, 196, 180))
    d = ImageDraw.Draw(im)
    d.rectangle([0, 250, 640, 480], fill=(150, 110, 75))
    d.rectangle([60, 110, 190, 300], fill=(70, 95, 130))
    x = int(80 + (t * 60) % 480)
    d.ellipse([x, 290, x + 110, 400], fill=(215, 60, 45))
    if words:
        d.text((260, 60), words, fill=(0, 0, 0), font_size=28)
    b = io.BytesIO()
    im.save(b, "JPEG", quality=85)
    return b.getvalue()


class FakeHead:
    def __init__(self):
        self.t0, self.jpeg, self.rotate = time.monotonic(), None, "0"
        self.camera_on = True
        self.spoken, self.sound = [], b""              # sound: what the pretend microphone will hear
        self.lock = threading.Lock()
        self.server = serve(self.handle)
        self.port = self.server.server_port
        self.address = f"127.0.0.1:{self.port}"

    def say_into_mic(self, pcm):
        with self.lock:
            self.sound += pcm + b"\0" * 32000

    def handle(self, h, how, path, q, body):
        if path == "/frame":
            if not self.camera_on:
                return h.reply(503, b"no picture")
            return h.reply(200, self.jpeg or scene((time.monotonic() - self.t0) // 20 * 3), "image/jpeg", X_Rotate=self.rotate)
        if path == "/mic":
            h.send_response(200)
            h.end_headers()
            h.close_connection = True
            due = time.monotonic()
            while True:
                with self.lock:
                    block, self.sound = self.sound[:1024], self.sound[1024:]
                h.wfile.write(block.ljust(1024, b"\0"))
                due += 0.032
                time.sleep(max(0, due - time.monotonic()))
        if path == "/speak" and how == "POST":
            self.spoken.append(len(body) / 32000)
            time.sleep(len(body) / 32000)
            return h.reply(200, b"OK")
        if path == "/hush":
            return h.reply(200, b"OK")
        h.reply(200, {"camera": self.camera_on, "sensor": "pretend", "microphone": True, "speaker": True})
