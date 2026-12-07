#!/usr/bin/env python3
"""EXP-s288/s289: read / set PX4 parameters through the radio router (UDP 127.0.0.1:14551, the link the flight
scripts use), so Unreal can keep PX4's USB port.  Same MAVLink framing as px4_param.py.
Usage: px4_param_radio.py get NAME [NAME ...] | set NAME VALUE [NAME VALUE ...]"""
import socket, sys, time
sys.path.insert(0, __import__("os").path.dirname(__import__("os").path.abspath(__file__)))
import glob
sys.modules.setdefault("serial", type(sys)("serial"))     # px4_param imports pyserial at module level; not used here
glob_orig = glob.glob
glob.glob = lambda p: glob_orig(p) or ["/dev/null"]
import px4_param as P
glob.glob = glob_orig

class Px4Radio(P.Px4):
    def __init__(self):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); self.s.settimeout(0.05)
        self.addr = ("127.0.0.1", 14551); self.seq = 0; self.buf = b""
        self.s.sendto(b"", self.addr)
        class W: pass
    def _write(self, b): self.s.sendto(b, self.addr)
    def send(self, msgid, payload):
        import struct
        while len(payload) > 1 and payload[-1] == 0: payload = payload[:-1]
        h = struct.pack("<BBBBBBB", 0xFD, len(payload), 0, 0, self.seq & 255, 255, 190) + struct.pack("<I", msgid)[:3]
        self.seq += 1
        self._write(h + payload + struct.pack("<H", P.crc16(h[1:] + payload, P.CRC_EXTRA[msgid])))
    def recv(self, timeout):
        class R:
            def __init__(s, sock): s.sock = sock
            def read(s, n):
                try: return s.sock.recv(65536)
                except socket.timeout: return b""
        real = self.s; self.s = R(real)
        try: yield from P.Px4.recv(self, timeout)
        finally: self.s = real

if __name__ == "__main__":
    p = Px4Radio(); a = sys.argv[1:]
    if a[0] == "get":
        for n in a[1:]: print("%-16s = %s" % (n, p.get(n)[0]))
    elif a[0] == "set":
        for n, v in zip(a[1::2], a[2::2]): print("%-16s : %s -> %s" % (n, p.get(n)[0], p.set(n, v)))
