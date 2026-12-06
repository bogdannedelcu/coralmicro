#!/usr/bin/env python3
"""EXP-s288: read / set PX4 parameters over the autopilot's USB port with plain MAVLink (no pymavlink here).
Unreal must be stopped (it owns this port in HIL).  Also counts the messages PX4 streams on USB for 3 s.
Usage: px4_param.py get NAME [NAME ...]
       px4_param.py set NAME VALUE [NAME VALUE ...]      (values are written to PX4's parameter storage)
       px4_param.py reboot"""
import glob, struct, sys, time
sys.path += glob.glob("/home/bogdan/work/coralmicro/.venv-flash/lib/python*/site-packages") + glob.glob("/home/bogdan/work/coralmicro/venv-flash/lib/python*/site-packages")
import serial
PORT = glob.glob("/dev/serial/by-id/*PX4*")[0]
CRC_EXTRA = {20: 214, 22: 220, 23: 168, 76: 152, 0: 50}

def crc16(buf, extra):
    c = 0xFFFF
    for b in buf + bytes([extra]):
        t = b ^ (c & 0xFF); t = (t ^ ((t << 4) & 0xFF)) & 0xFF
        c = ((c >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return c

class Px4:
    def __init__(self):
        self.s = serial.Serial(PORT, 115200, timeout=0.05); self.seq = 0; self.buf = b""
        for _ in range(12):                       # after a reboot PX4 starts MAVLink on USB only after a heartbeat
            self.send(0, struct.pack("<IBBBBB", 0, 6, 8, 0, 0, 3))
            if sum(1 for _m in self.recv(0.4)) > 5: break
    def send(self, msgid, payload):
        while len(payload) > 1 and payload[-1] == 0: payload = payload[:-1]
        h = struct.pack("<BBBBBBB", 0xFD, len(payload), 0, 0, self.seq & 255, 255, 190) + struct.pack("<I", msgid)[:3]
        self.seq += 1
        self.s.write(h + payload + struct.pack("<H", crc16(h[1:] + payload, CRC_EXTRA[msgid])))
    def recv(self, timeout):
        """Yield (msgid, payload) for timeout seconds (v1 and v2 frames, CRC not checked for unknown ids)."""
        t0 = time.time()
        while time.time() - t0 < timeout:
            self.buf += self.s.read(4096)
            while True:
                i = min([k for k in (self.buf.find(b"\xfd"), self.buf.find(b"\xfe")) if k >= 0], default=-1)
                if i < 0: self.buf = b""; break
                self.buf = self.buf[i:]
                if len(self.buf) < 12: break
                if self.buf[0] == 0xFD:
                    n = self.buf[1]; tot = 12 + n + (13 if self.buf[2] & 1 else 0)
                    if len(self.buf) < tot: break
                    mid = self.buf[7] | (self.buf[8] << 8) | (self.buf[9] << 16); pl = self.buf[10:10 + n]
                    ok = mid not in CRC_EXTRA or crc16(self.buf[1:10 + n], CRC_EXTRA[mid]) == struct.unpack("<H", self.buf[10 + n:12 + n])[0]
                else:
                    n = self.buf[1]; tot = 8 + n
                    if len(self.buf) < tot: break
                    mid = self.buf[5]; pl = self.buf[6:6 + n]
                    ok = mid not in CRC_EXTRA or crc16(self.buf[1:6 + n], CRC_EXTRA[mid]) == struct.unpack("<H", self.buf[6 + n:8 + n])[0]
                if ok: self.buf = self.buf[tot:]; yield mid, pl
                else: self.buf = self.buf[1:]
    def get(self, name):
        for _ in range(4):
            self.send(20, struct.pack("<hBB16s", -1, 1, 1, name.encode()))
            for mid, pl in self.recv(0.8):
                if mid == 22:
                    pl = pl + bytes(25 - len(pl)); raw, cnt, idx, pid, typ = struct.unpack("<4sHH16sB", pl)
                    if pid.rstrip(b"\0").decode() == name:
                        return (struct.unpack("<i", raw)[0] if typ in (5, 6) else struct.unpack("<f", raw)[0]), typ
        return None, None
    def set(self, name, value):
        cur, typ = self.get(name)
        if typ is None: return None
        raw = struct.pack("<i", int(value)) if typ in (5, 6) else struct.pack("<f", float(value))
        for _ in range(4):
            self.send(23, raw + struct.pack("<BB16sB", 1, 1, name.encode(), typ))
            for mid, pl in self.recv(0.8):
                if mid == 22:
                    pl = pl + bytes(25 - len(pl)); r2, cnt, idx, pid, t2 = struct.unpack("<4sHH16sB", pl)
                    if pid.rstrip(b"\0").decode() == name: return struct.unpack("<i", r2)[0] if t2 in (5, 6) else struct.unpack("<f", r2)[0]
        return None

if __name__ == "__main__":
    p = Px4(); a = sys.argv[1:]
    if a[0] == "get":
        cnt = {}
        for mid, pl in p.recv(3.0): cnt[mid] = cnt.get(mid, 0) + 1
        print("USB stream, messages in 3 s by id:", dict(sorted(cnt.items())))
        for n in a[1:]: print("%-16s = %s" % (n, p.get(n)[0]))
    elif a[0] == "set":
        for n, v in zip(a[1::2], a[2::2]): print("%-16s : %s -> %s" % (n, p.get(n)[0], p.set(n, v)))
    elif a[0] == "reboot":
        p.send(76, struct.pack("<7fHBBB", 1, 0, 0, 0, 0, 0, 0, 246, 1, 1, 0)); print("reboot command sent")
