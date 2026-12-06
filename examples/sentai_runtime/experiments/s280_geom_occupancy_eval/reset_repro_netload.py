"""Network load on the board's USB-Ethernet interface, one ingredient at a time.
Usage: netload2.py <secs> <mode>   mode: dhcp | frag | tcp | udp | bcast"""
import socket, sys, time, random
secs = float(sys.argv[1]); mode = sys.argv[2]
u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); u.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
u.bind(("10.0.0.100", 0)); t0 = time.time(); n = 0; random.seed(1)
def dhcp(kind):
    p = bytearray(240); p[0] = 1; p[1] = 1; p[2] = 6; p[4:8] = random.randbytes(4); p[28:34] = bytes.fromhex("001a11badfad")
    p[236:240] = bytes([0x63, 0x82, 0x53, 0x63])
    opts = bytes([53, 1, kind, 50, 4, 10, 0, 0, 100, 55, 4, 1, 3, 6, 26, 255])
    return bytes(p) + opts + bytes(random.choice([0, 20, 60, 300]))
while time.time() - t0 < secs:
    try:
        if mode == "dhcp": u.sendto(dhcp(random.choice([1, 3, 3, 8])), (random.choice(["255.255.255.255", "10.0.0.1"]), 67))
        elif mode == "frag": u.sendto(bytes([n & 255]) * random.choice([1473, 3000, 8000]), ("10.0.0.1", 9))
        elif mode == "udp": u.sendto(bytes([n & 255]) * random.choice([1, 64, 512, 1472]), ("10.0.0.1", random.choice([9, 5353, 14550])))
        elif mode == "bcast": u.sendto(bytes([n & 255]) * random.choice([1, 64, 512, 1472]), (random.choice(["10.0.0.255", "255.255.255.255"]), random.choice([9, 5353, 68])))
        elif mode == "tcp":
            c = socket.socket(); c.settimeout(0.2); c.bind(("10.0.0.100", 0))
            if c.connect_ex(("10.0.0.1", random.choice([80, 80, 8080, 23]))) == 0:
                try: c.send(b"GET / HTTP/1.0\r\n\r\n"); c.recv(200)
                except OSError: pass
            c.close()
    except OSError: pass
    n += 1; time.sleep(0.002)
print("sent", n)
