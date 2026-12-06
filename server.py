#!/usr/bin/env python3
"""PC controller for RC FPV (CooingDV / E88-style) Wi-Fi drones.

Python standard library only (no pip install needed).
Join the drone's Wi-Fi network, then run:  python server.py
The control panel opens in your browser: http://127.0.0.1:8765
"""
import argparse
import json
import os
import socket
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from links import RtspKeeper, TcpKeeper

HERE = os.path.dirname(os.path.abspath(__file__))

# --- Protocol (com.cooingdv.rcfpv, UDP 192.168.1.1:7099) --------------------
CENTER = 128
HEARTBEAT = bytes([0x01, 0x01])   # once per second
STOP_PACKET = bytes([0x08, 0x01])  # sent on exit

# name: (flag bit, seconds to keep sending it)
COMMANDS = {
    "takeoff": (0x01, 1.0),
    "land": (0x02, 1.0),
    "estop": (0x04, 1.5),
    "flip": (0x08, 0.6),
    "headless": (0x10, 1.0),
    "calibrate": (0x80, 1.0),
}


def clamp_byte(v):
    return max(1, min(255, int(round(v))))


def axis_byte(x, speed, invert=False):
    """Map an axis value in -1..1 to a byte in 1..255 (128 = centre)."""
    x = max(-1.0, min(1.0, x))
    if invert:
        x = -x
    return clamp_byte(CENTER + x * 127 * speed)


# Two known variants: cooingdv (RC FPV / RC UFO apps) and e58 (WIFI_8K_ / E58-style)
PROFILES = {
    "cooingdv": dict(host="192.168.1.1", port=7099, prefix=True, heartbeat=True),
    "e58": dict(host="192.168.4.153", port=8090, prefix=False, heartbeat=False),
}


def build_packet(roll, pitch, thr, yaw, flags=0, prefix=True):
    """cooingdv: 03 66 roll pitch thr yaw flags xor 99 (9 bytes); e58: 66 ... 99 (8 bytes)."""
    roll, pitch, thr, yaw = (clamp_byte(v) for v in (roll, pitch, thr, yaw))
    if thr == 1:  # the original app does this: lowest throttle is sent as 0
        thr = 0
    xor = roll ^ pitch ^ thr ^ yaw ^ (flags & 0xFF)
    body = bytes([0x66, roll, pitch, thr, yaw, flags & 0xFF, xor, 0x99])
    return (b"\x03" + body) if prefix else body


# --- Drone state and send loop ----------------------------------------------
class Drone:
    TICK = 0.04            # 25 Hz
    WATCHDOG = 0.6         # no input from the browser -> go neutral
    RAMP_UP = 0.16         # max change per tick (soft start)
    RAMP_DOWN = 0.35       # return to centre when released

    def __init__(self, host, port, prefix=True, heartbeat=True):
        self.addr = (host, port)
        self.prefix = prefix
        self.heartbeat = heartbeat
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.lock = threading.Lock()
        self.target = dict(roll=0.0, pitch=0.0, thr=0.0, yaw=0.0)
        self.cur = dict(roll=0.0, pitch=0.0, thr=0.0, yaw=0.0)
        self.speed = 0.6
        # user-controlled axis inversion (default: none)
        self.invert = dict(roll=False, pitch=False, thr=False, yaw=False)
        self.flags = 0
        self.flags_until = 0.0
        self.last_input = 0.0
        self.tx = 0
        self.rx = 0
        self.rx_last = None
        self.rx_first = None
        self.last_packet = b""
        self.last_error = None
        self.keepers = []
        self.rx_hex = ""
        self.rx_changes = []
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)

    # --- input ---
    def set_input(self, data):
        with self.lock:
            for k in self.target:
                if k in data:
                    self.target[k] = max(-1.0, min(1.0, float(data[k])))
            if "speed" in data:
                self.speed = max(0.1, min(1.0, float(data["speed"])))
            if "invert" in data:
                for k in self.invert:
                    if k in data["invert"]:
                        self.invert[k] = bool(data["invert"][k])
            self.last_input = time.monotonic()

    def command(self, name):
        if name not in COMMANDS:
            return False
        bit, dur = COMMANDS[name]
        with self.lock:
            now = time.monotonic()
            if now > self.flags_until:
                self.flags = 0
            if name == "estop":
                self.flags = 0  # don't mix with other commands (e.g. takeoff)
                for k in self.target:
                    self.target[k] = 0.0
                    self.cur[k] = 0.0
            elif name in ("takeoff", "land"):
                self.flags &= ~0x07  # takeoff / land / e-stop cancel each other
            self.flags |= bit
            self.flags_until = max(self.flags_until, now + dur)
            self.last_input = now
        return True

    # --- loop ---
    def _slew(self, k):
        t, c = self.target[k], self.cur[k]
        away = abs(t) > abs(c) and (t * c >= 0)
        step = self.RAMP_UP if away else self.RAMP_DOWN
        if t > c:
            c = min(t, c + step)
        else:
            c = max(t, c - step)
        self.cur[k] = c

    def _drain_rx(self):
        while True:
            try:
                data, _ = self.sock.recvfrom(2048)
            except (BlockingIOError, ConnectionResetError):
                return
            except OSError:
                return
            if data:
                self.rx += 1
                self.rx_last = time.monotonic()
                self.rx_first = data[0]
                h = data.hex(" ")
                if h != self.rx_hex:
                    self.rx_hex = h
                    self.rx_changes = (self.rx_changes + [h])[-6:]

    def _loop(self):
        next_tick = time.monotonic()
        next_hb = 0.0
        while self.running:
            now = time.monotonic()
            with self.lock:
                if now - self.last_input > self.WATCHDOG:
                    for k in self.target:
                        self.target[k] = 0.0
                for k in self.cur:
                    self._slew(k)
                if now > self.flags_until:
                    self.flags = 0
                c, inv, sp, fl = dict(self.cur), dict(self.invert), self.speed, self.flags
            pkt = build_packet(
                axis_byte(c["roll"], sp, inv["roll"]),
                axis_byte(c["pitch"], sp, not inv["pitch"]),  # in the protocol 0 = forward
                axis_byte(c["thr"], sp, inv["thr"]),
                axis_byte(c["yaw"], sp, inv["yaw"]),
                fl,
                self.prefix,
            )
            try:
                if self.heartbeat and now >= next_hb:
                    self.sock.sendto(HEARTBEAT, self.addr)
                    next_hb = now + 1.0
                self.sock.sendto(pkt, self.addr)
                self.tx += 1
                self.last_packet = pkt
                self.last_error = None
            except OSError as e:
                self.last_error = str(e)
            self._drain_rx()
            next_tick += self.TICK
            time.sleep(max(0.0, next_tick - time.monotonic()))
            if next_tick < time.monotonic() - 0.5:
                next_tick = time.monotonic()

    def start(self):
        self.thread.start()
        for k in self.keepers:
            k.start()

    def shutdown(self):
        self.running = False
        for k in self.keepers:
            k.stop()
        try:
            neutral = build_packet(CENTER, CENTER, CENTER, CENTER, 0, self.prefix)
            self.sock.sendto(neutral, self.addr)
            if self.heartbeat:
                self.sock.sendto(STOP_PACKET, self.addr)
        except OSError:
            pass

    def status(self):
        now = time.monotonic()
        with self.lock:
            age = None if self.rx_last is None else round(now - self.rx_last, 2)
            names = [n for n, (b, _) in COMMANDS.items() if self.flags & b]
            return {
                "target": f"{self.addr[0]}:{self.addr[1]}",
                "connected": age is not None and age < 2.5,
                "rx": self.rx,
                "tx": self.tx,
                "rx_age": age,
                "rx_first": self.rx_first,
                "axes": {k: round(v, 3) for k, v in self.cur.items()},
                "flags": names,
                "speed": self.speed,
                "invert": dict(self.invert),
                "packet": self.last_packet.hex(" "),
                "error": self.last_error,
                "rx_hex": self.rx_hex,
                "rx_changes": list(self.rx_changes),
                "links": [k.info() for k in self.keepers],
            }


class FrameHub:
    """Holds the latest JPEG frame; browser connections wait for the next one."""

    def __init__(self):
        self.cond = threading.Condition()
        self.jpeg = None
        self.count = 0
        self.times = []

    def put(self, jpeg):
        with self.cond:
            self.jpeg = jpeg
            self.count += 1
            now = time.monotonic()
            self.times = [t for t in self.times if now - t < 2.0] + [now]
            self.cond.notify_all()

    def wait_next(self, last, timeout=2.0):
        with self.cond:
            self.cond.wait_for(lambda: self.count != last, timeout)
            return self.count, self.jpeg

    def fps(self):
        now = time.monotonic()
        return round(len([t for t in self.times if now - t < 2.0]) / 2.0, 1)


class QuietServer(ThreadingHTTPServer):
    daemon_threads = True


# --- HTTP -------------------------------------------------------------------
def make_handler(drone, web_port, hub=None):
    allowed_hosts = {f"127.0.0.1:{web_port}", f"localhost:{web_port}"}

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _ok_origin(self):
            if self.headers.get("Host", "") not in allowed_hosts:
                return False
            origin = self.headers.get("Origin")
            return origin is None or origin.split("://", 1)[-1] in allowed_hosts

        def _json(self, obj, code=200):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if not self._ok_origin():
                return self._json({"error": "forbidden"}, 403)
            if self.path == "/api/status":
                st = drone.status()
                st["video"] = {"frames": hub.count if hub else 0, "fps": hub.fps() if hub else 0}
                return self._json(st)
            if self.path.startswith("/video.mjpg") and hub:
                return self._stream_video()
            if self.path.startswith("/api/snapshot.jpg") and hub and hub.jpeg:
                body = hub.jpeg
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
                return
            if self.path in ("/", "/index.html"):
                with open(os.path.join(HERE, "index.html"), "rb") as f:
                    body = f.read()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
                return
            self._json({"error": "not found"}, 404)

        def _stream_video(self):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last = -1
            try:
                while True:
                    last, jpeg = hub.wait_next(last)
                    if jpeg is None:
                        continue
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                     + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
            except (BrokenPipeError, ConnectionResetError, OSError):
                return

        def do_POST(self):
            if not self._ok_origin():
                return self._json({"error": "forbidden"}, 403)
            try:
                n = int(self.headers.get("Content-Length", "0"))
                if n > 2048:
                    return self._json({"error": "too large"}, 413)
                data = json.loads(self.rfile.read(n) or b"{}")
            except (ValueError, json.JSONDecodeError):
                return self._json({"error": "bad json"}, 400)
            if self.path == "/api/input":
                drone.set_input(data)
                return self._json({"ok": True})
            if self.path == "/api/cmd":
                return self._json({"ok": drone.command(str(data.get("cmd", "")))})
            self._json({"error": "not found"}, 404)

    return H


def main():
    ap = argparse.ArgumentParser(description="PC controller for RC FPV Wi-Fi drones")
    ap.add_argument("--profile", choices=sorted(PROFILES), default="cooingdv",
                    help="cooingdv (RC FPV, 192.168.1.1:7099) or e58 (WIFI_8K_, 192.168.4.153:8090)")
    ap.add_argument("--host", default=None, help="drone IP (taken from the profile by default)")
    ap.add_argument("--port", type=int, default=None, help="drone UDP port (taken from the profile by default)")
    ap.add_argument("--tcp", action="store_true", help="also open the TCP 5000 channel (most drones refuse it)")
    ap.add_argument("--no-rtsp", action="store_true", help="disable the RTSP 7070 channel (video)")
    ap.add_argument("--tcp-port", type=int, default=5000)
    ap.add_argument("--rtsp-port", type=int, default=7070)
    ap.add_argument("--web-port", type=int, default=8765)
    ap.add_argument("--no-browser", action="store_true")
    a = ap.parse_args()

    prof = PROFILES[a.profile]
    host = a.host or prof["host"]
    port = a.port or prof["port"]
    drone = Drone(host, port, prof["prefix"], prof["heartbeat"])
    if a.profile == "cooingdv":  # the original app opens these extra channels too
        if a.tcp:
            drone.keepers.append(TcpKeeper(host, a.tcp_port))
        if not a.no_rtsp:
            drone.keepers.append(RtspKeeper(host, a.rtsp_port))
    drone.start()
    hub = FrameHub()
    for k in drone.keepers:
        if isinstance(k, RtspKeeper):
            k.on_frame = hub.put
    srv = QuietServer(("127.0.0.1", a.web_port), make_handler(drone, a.web_port, hub))
    url = f"http://127.0.0.1:{a.web_port}"
    print(f"Profile: {a.profile}  |  Drone: {host}:{port}  |  Panel: {url}  |  Press Ctrl+C to quit")
    if not a.no_browser:
        threading.Timer(0.6, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        drone.shutdown()
        srv.server_close()


if __name__ == "__main__":
    sys.exit(main())
