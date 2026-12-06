import json
import threading
import time
import unittest
import urllib.request
from http.server import ThreadingHTTPServer

import fake_drone
import server


class Protocol(unittest.TestCase):
    def test_neutral(self):
        self.assertEqual(server.build_packet(128, 128, 128, 128, 0).hex(" "), "03 66 80 80 80 80 00 00 99")

    def test_takeoff_checksum(self):
        p = server.build_packet(128, 128, 128, 128, 1)
        self.assertEqual(p[7], 1)
        self.assertEqual(fake_drone.decode(p)["flags"], ["takeoff"])

    def test_checksum_random(self):
        for r, pi, t, y, f in [(10, 200, 99, 255, 0x80), (1, 1, 1, 1, 0x0C), (255, 255, 255, 255, 0x1F)]:
            d = fake_drone.decode(server.build_packet(r, pi, t, y, f))
            self.assertTrue(d["xor_ok"])

    def test_e58_profile_packet(self):
        p = server.build_packet(128, 128, 128, 128, 1, prefix=False)
        self.assertEqual(p.hex(" "), "66 80 80 80 80 01 01 99")

    def test_throttle_quirk_and_clamp(self):
        self.assertEqual(server.build_packet(128, 128, 1, 128)[4], 0)
        self.assertEqual(server.build_packet(0, 300, 128, -5)[2], 1)
        self.assertEqual(server.build_packet(0, 300, 128, -5)[3], 255)

    def test_axis_byte(self):
        self.assertEqual(server.axis_byte(0, 1), 128)
        self.assertEqual(server.axis_byte(1, 1), 255)
        self.assertEqual(server.axis_byte(-1, 1), 1)
        self.assertEqual(server.axis_byte(1, 0.5), 192)
        self.assertEqual(server.axis_byte(1, 1, invert=True), 1)


class Integration(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.log = []
        cls.stop = False
        threading.Thread(target=fake_drone.run, kwargs=dict(port=17099, log=cls.log, stop=lambda: cls.stop), daemon=True).start()
        time.sleep(0.2)
        cls.drone = server.Drone("127.0.0.1", 17099)
        cls.drone.start()
        cls.srv = ThreadingHTTPServer(("127.0.0.1", 18765), server.make_handler(cls.drone, 18765))
        threading.Thread(target=cls.srv.serve_forever, daemon=True).start()

    @classmethod
    def tearDownClass(cls):
        cls.stop = True
        cls.drone.running = False
        cls.srv.shutdown()

    def post(self, path, body, headers=None):
        req = urllib.request.Request(f"http://127.0.0.1:18765{path}", json.dumps(body).encode(),
                                     {"Content-Type": "application/json", **(headers or {})})
        return json.loads(urllib.request.urlopen(req).read())

    def status(self):
        return json.loads(urllib.request.urlopen("http://127.0.0.1:18765/api/status").read())

    def latest(self, n=1):
        pk = [fake_drone.decode(d) for _, d in self.log[-40:] if len(d) == 9]
        return pk[-n:]

    def test_1_heartbeat_and_connected(self):
        time.sleep(1.3)
        self.assertTrue(any(d == b"\x01\x01" for _, d in self.log))
        self.assertTrue(self.status()["connected"])

    def test_2_forward_and_neutral_watchdog(self):
        self.post("/api/input", {"pitch": 1, "speed": 1})
        time.sleep(0.5)
        # pitch forward = 0 -> byte 1
        self.assertEqual(self.latest()[0]["pitch"], 1)
        time.sleep(1.2)  # watchdog 0.6 s + ramp
        self.assertEqual(self.latest()[0]["pitch"], 128)

    def test_3_takeoff_flag_expires(self):
        self.post("/api/cmd", {"cmd": "takeoff"})
        time.sleep(0.2)
        self.assertIn("takeoff", self.latest()[0]["flags"])
        time.sleep(1.2)
        self.assertEqual(self.latest()[0]["flags"], [])

    def test_4_estop_zeroes_axes(self):
        self.post("/api/input", {"thr": 1, "speed": 1})
        time.sleep(0.4)
        self.post("/api/cmd", {"cmd": "estop"})
        time.sleep(0.15)
        d = self.latest()[0]
        self.assertIn("estop", d["flags"])
        self.assertEqual(d["thr"], 128)
        self.assertTrue(d["xor_ok"])

    def test_4b_estop_cancels_takeoff(self):
        self.post("/api/cmd", {"cmd": "takeoff"})
        self.post("/api/cmd", {"cmd": "estop"})
        time.sleep(0.15)
        self.assertEqual(self.latest()[0]["flags"], ["estop"])
        time.sleep(1.7)

    def test_5_foreign_origin_rejected(self):
        with self.assertRaises(urllib.error.HTTPError) as c:
            self.post("/api/cmd", {"cmd": "takeoff"}, {"Origin": "http://evil.example"})
        self.assertEqual(c.exception.code, 403)
        with self.assertRaises(urllib.error.HTTPError):
            self.post("/api/cmd", {"cmd": "takeoff"}, {"Host": "evil.example"})

    def test_6_unknown_command(self):
        self.assertFalse(self.post("/api/cmd", {"cmd": "nuke"})["ok"])


if __name__ == "__main__":
    unittest.main(verbosity=2)


# ---- extra channels: fake TCP 5000 and RTSP 7070 ----
import socket as _socket
import links


def _fake_tcp(port, stop):
    srv = _socket.socket(); srv.setsockopt(_socket.SOL_SOCKET, _socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", port)); srv.listen(2); srv.settimeout(0.2)
    conns = []
    while not stop():
        try:
            c, _ = srv.accept(); conns.append(c)
        except _socket.timeout:
            pass
    for c in conns:
        c.close()
    srv.close()


def _fake_rtsp(port, stop, seen, feed=None):
    srv = _socket.socket(); srv.setsockopt(_socket.SOL_SOCKET, _socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", port)); srv.listen(2); srv.settimeout(0.2)
    while not stop():
        try:
            c, _ = srv.accept()
        except _socket.timeout:
            continue
        c.settimeout(0.5)
        while not stop():
            try:
                req = c.recv(4096).decode()
            except _socket.timeout:
                continue
            except OSError:
                break
            if not req:
                break
            method = req.split()[0]
            seen.append(method)
            cseq = [l for l in req.split("\r\n") if l.startswith("CSeq")][0].split(":")[1].strip()
            if method == "DESCRIBE":
                sdp = "v=0\r\nm=video 0 RTP/AVP 26\r\na=control:track0\r\n"
                c.sendall((f"RTSP/1.0 200 OK\r\nCSeq: {cseq}\r\nContent-Base: rtsp://127.0.0.1:{port}/webcam/\r\n"
                           f"Content-Type: application/sdp\r\nContent-Length: {len(sdp)}\r\n\r\n{sdp}").encode())
            elif method == "SETUP":
                cp = req.split("client_port=")[1].split()[0].strip()
                _fake_rtsp.cp = int(cp.split("-")[0])
                c.sendall((f"RTSP/1.0 200 OK\r\nCSeq: {cseq}\r\nTransport: RTP/AVP;unicast;client_port={cp};server_port=50410-50411\r\n"
                           f"Session: ABC123\r\n\r\n").encode())
            else:
                c.sendall(f"RTSP/1.0 200 OK\r\nCSeq: {cseq}\r\n\r\n".encode())
                if method == "PLAY" and feed:
                    feed(_fake_rtsp.cp)
        c.close()
    srv.close()


class Keepers(unittest.TestCase):
    def test_tcp_and_rtsp_reach_play(self):
        stop = False
        seen = []
        threading.Thread(target=_fake_tcp, args=(15000, lambda: stop), daemon=True).start()
        threading.Thread(target=_fake_rtsp, args=(17070, lambda: stop, seen), daemon=True).start()
        time.sleep(0.2)
        t = links.TcpKeeper("127.0.0.1", 15000)
        r = links.RtspKeeper("127.0.0.1", 17070)
        t.start(); r.start()
        time.sleep(1.5)
        self.assertTrue(t.ok, t.state)
        self.assertTrue(r.ok, r.state)
        self.assertEqual(seen[:4], ["OPTIONS", "DESCRIBE", "SETUP", "PLAY"])
        t.stop(); r.stop(); stop = True

    def test_unreachable_reports_error_and_retries(self):
        t = links.TcpKeeper("127.0.0.1", 15999)
        t.start()
        time.sleep(0.6)
        self.assertFalse(t.ok)
        self.assertIn("error", t.state)
        t.stop()


import shutil
import subprocess


@unittest.skipUnless(shutil.which("ffmpeg"), "ffmpeg not installed")
class RtpJpeg(unittest.TestCase):
    def test_depacketize_ffmpeg_stream(self):
        import io
        import rtpjpeg
        s = _socket.socket(_socket.AF_INET, _socket.SOCK_DGRAM)
        s.bind(("127.0.0.1", 0)); s.settimeout(0.5)
        port = s.getsockname()[1]
        p = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-re", "-f", "lavfi", "-i", "testsrc=size=320x240:rate=15",
                              "-pix_fmt", "yuvj420p", "-c:v", "mjpeg", "-huffman", "default", "-f", "rtp", f"rtp://127.0.0.1:{port}"],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        frames = []
        d = rtpjpeg.RtpJpegDepacketizer(frames.append)
        end = time.time() + 2.5
        while time.time() < end:
            try:
                d.feed(s.recv(65535))
            except _socket.timeout:
                pass
        p.kill()
        self.assertGreater(len(frames), 10)
        from PIL import Image
        im = Image.open(io.BytesIO(frames[3])); im.load()
        self.assertEqual(im.size, (320, 240))
