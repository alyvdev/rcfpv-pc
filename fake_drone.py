#!/usr/bin/env python3
"""Fake drone for testing: listens on a UDP port, decodes incoming packets, replies with a status packet."""
import socket
import sys
import time

FLAGS = {0x01: "takeoff", 0x02: "land", 0x04: "estop", 0x08: "flip", 0x10: "headless", 0x80: "calibrate"}


def decode(p):
    if len(p) == 9 and p[0] == 3 and p[1] == 0x66 and p[8] == 0x99:
        ok = p[7] == (p[2] ^ p[3] ^ p[4] ^ p[5] ^ p[6])
        fl = [n for b, n in FLAGS.items() if p[6] & b]
        return dict(roll=p[2], pitch=p[3], thr=p[4], yaw=p[5], flags=fl, xor_ok=ok)
    return None


def run(host="127.0.0.1", port=7099, log=None, stop=lambda: False):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind((host, port))
    s.settimeout(0.2)
    while not stop():
        try:
            data, addr = s.recvfrom(2048)
        except socket.timeout:
            continue
        if log is not None:
            log.append((time.monotonic(), data))
        s.sendto(bytes([0x28, 0, 0, 0, 0]), addr)  # 5-byte status
    s.close()


if __name__ == "__main__":
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 7099
    log = []
    import threading
    threading.Thread(target=run, kwargs=dict(port=port, log=log), daemon=True).start()
    last = None
    print(f"Fake drone listening on UDP {port}. Press Ctrl+C to quit.")
    try:
        while True:
            time.sleep(0.1)
            while log:
                _, d = log.pop(0)
                dec = decode(d)
                key = (dec and tuple(dec.values())) or d
                if key != last:
                    print(dec if dec else f"raw {d.hex(' ')}")
                    last = key
    except KeyboardInterrupt:
        pass
