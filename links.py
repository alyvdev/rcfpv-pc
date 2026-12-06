"""Extra channels the original RC FPV app opens (so the drone counts the client as "connected").

- TCP 192.168.1.1:5000  (Config.java: TCP_SERVER_PORT, keep-alive every 5 s, reconnect after 1 s)
- RTSP 192.168.1.1:7070/webcam  (video preview; the frames are decoded and shown in the panel)
"""
import re
import select
import socket
import threading
import time

from rtpjpeg import RtpJpegDepacketizer


class Keeper:
    label = ""

    def __init__(self, host):
        self.host = host
        self.ok = False
        self.state = "waiting"
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.thread.start()

    def stop(self):
        self.running = False

    def _set(self, ok, text):
        self.ok, self.state = ok, text

    def _sleep(self, sec):
        end = time.monotonic() + sec
        while self.running and time.monotonic() < end:
            time.sleep(0.05)

    def _run(self):
        while self.running:
            try:
                self._session()
                self._set(False, "disconnected")
            except Exception as e:  # network errors are normal: just retry
                self._set(False, f"error: {e}")
            self._sleep(1.0)

    def info(self):
        return {"label": self.label, "ok": self.ok, "state": self.state}


class TcpKeeper(Keeper):
    def __init__(self, host, port=5000, alive=5.0, payload=b""):
        super().__init__(host)
        self.port, self.alive, self.payload = port, alive, payload
        self.label = f"TCP {port}"
        self.rx_bytes = 0

    def _session(self):
        s = socket.create_connection((self.host, self.port), timeout=3)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        s.settimeout(0.3)
        self._set(True, "connected")
        last = time.monotonic()
        try:
            while self.running:
                try:
                    d = s.recv(2048)
                    if not d:
                        raise ConnectionError("drone closed the connection")
                    self.rx_bytes += len(d)
                    self._set(True, f"connected, {self.rx_bytes} bytes received")
                except socket.timeout:
                    pass
                if self.payload and time.monotonic() - last >= self.alive:
                    s.sendall(self.payload)
                    last = time.monotonic()
        finally:
            s.close()


class RtspKeeper(Keeper):
    UA = "Lavf57.71.100"

    def __init__(self, host, port=7070, path="/webcam"):
        super().__init__(host)
        self.port, self.path = port, path
        self.label = f"RTSP {port}"
        self.pkts = 0
        self.cseq = 0
        self.session = None
        self.on_frame = None
        self.depay = RtpJpegDepacketizer(self._frame)

    def _frame(self, jpeg):
        if self.on_frame:
            self.on_frame(jpeg)

    def _request(self, s, method, url, extra=""):
        self.cseq += 1
        msg = f"{method} {url} RTSP/1.0\r\nCSeq: {self.cseq}\r\nUser-Agent: {self.UA}\r\n"
        if self.session and method != "DESCRIBE":
            msg += f"Session: {self.session}\r\n"
        s.sendall((msg + extra + "\r\n").encode())
        buf = b""
        while b"\r\n\r\n" not in buf:
            d = s.recv(4096)
            if not d:
                raise ConnectionError("RTSP connection closed")
            buf += d
        head, _, body = buf.partition(b"\r\n\r\n")
        lines = head.decode(errors="replace").split("\r\n")
        code = int(lines[0].split()[1])
        hdr = {}
        for ln in lines[1:]:
            if ":" in ln:
                k, v = ln.split(":", 1)
                hdr[k.strip().lower()] = v.strip()
        need = int(hdr.get("content-length", "0"))
        while len(body) < need:
            body += s.recv(4096)
        return code, hdr, body.decode(errors="replace")

    def _udp_pair(self):
        for _ in range(30):
            a = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            a.bind(("", 0))
            p = a.getsockname()[1]
            if p % 2 == 1:
                a.close()
                continue
            b = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                b.bind(("", p + 1))
                return a, b
            except OSError:
                a.close()
                b.close()
        raise OSError("no free UDP port pair found")

    def _session(self):
        self.cseq, self.session = 0, None
        base = f"rtsp://{self.host}:{self.port}{self.path}"
        s = socket.create_connection((self.host, self.port), timeout=3)
        s.settimeout(3)
        rtp, rtcp = self._udp_pair()
        try:
            self._set(False, "OPTIONS")
            self._request(s, "OPTIONS", base)
            self._set(False, "DESCRIBE")
            code, hdr, sdp = self._request(s, "DESCRIBE", base, "Accept: application/sdp\r\n")
            if code != 200:
                raise RuntimeError(f"DESCRIBE {code}")
            content_base = hdr.get("content-base", base + "/")
            m = re.search(r"a=control:(\S+)", sdp)
            control = m.group(1) if m else "track0"
            track = control if control.startswith("rtsp://") else content_base.rstrip("/") + "/" + control
            cp = rtp.getsockname()[1]
            self._set(False, "SETUP")
            code, hdr, _ = self._request(s, "SETUP", track,
                                         f"Transport: RTP/AVP/UDP;unicast;client_port={cp}-{cp + 1}\r\n")
            if code != 200:
                raise RuntimeError(f"SETUP {code}")
            self.session = hdr.get("session", "").split(";")[0] or None
            sp = re.search(r"server_port=(\d+)", hdr.get("transport", ""))
            if sp:  # 12-byte "hole punch" packet, as the original app sends
                rtp.sendto(b"\x80" + b"\x00" * 11, (self.host, int(sp.group(1))))
            self._set(False, "PLAY")
            code, _, _ = self._request(s, "PLAY", content_base, "Range: npt=0.000-\r\n")
            if code != 200:
                raise RuntimeError(f"PLAY {code}")
            self.pkts = 0
            self._set(True, "PLAY running")
            last_ka = time.monotonic()
            s.settimeout(3)
            while self.running:
                r, _, _ = select.select([s, rtp, rtcp], [], [], 0.3)
                for x in r:
                    if x is s:
                        d = s.recv(4096)
                        if not d:
                            raise ConnectionError("RTSP connection closed")
                    else:
                        data, _ = x.recvfrom(65535)
                        if x is rtp:
                            self.pkts += 1
                            self.depay.feed(data)
                if time.monotonic() - last_ka > 10:
                    s.sendall((f"OPTIONS {base} RTSP/1.0\r\nCSeq: {self._next()}\r\n"
                               f"User-Agent: {self.UA}\r\n"
                               + (f"Session: {self.session}\r\n" if self.session else "") + "\r\n").encode())
                    last_ka = time.monotonic()
                self._set(True, f"PLAY running, {self.depay.frames} frames")
        finally:
            s.close()
            rtp.close()
            rtcp.close()

    def _next(self):
        self.cseq += 1
        return self.cseq
