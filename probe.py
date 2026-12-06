"""After joining the drone's Wi-Fi, checks which protocol the drone answers to.
Run: python probe.py"""
import socket
import sys

TESTS = [
    ("cooingdv / RC FPV", "192.168.1.1", 7099, b"\x01\x01"),
    ("e58 / WIFI_8K_ (may not answer)", "192.168.4.153", 8090, bytes([0x66, 128, 128, 128, 128, 0, 0, 0x99])),
]

for name, host, port, payload in TESTS:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(1.5)
    try:
        for _ in range(3):
            s.sendto(payload, (host, port))
        data, addr = s.recvfrom(2048)
        print(f"REPLY       {name}: {host}:{port} -> {data.hex(' ')}")
    except socket.timeout:
        print(f"no reply    {name}: {host}:{port}")
    except OSError as e:
        print(f"error       {name}: {host}:{port}: {e}")
    finally:
        s.close()
