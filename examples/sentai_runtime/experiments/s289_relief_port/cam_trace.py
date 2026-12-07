"""EXP-s289: read the camera interrupt trace of the board (libs/camera/camera_support.c g_cam_isrlog_*), which
freezes 24 entries after the map task saw the two camera labels change places.  q(expr) -> list of 'RLF ...'."""
def dump(q, show):
    head = int(q("sentai.flow.gray_snap(16390 + 32, 1, 10)")[0][4:]); stop = int(q("sentai.flow.gray_snap(16390 + 33, 1, 10)")[0][4:])
    show("trace: head %d, frozen at %d" % (head, stop)); rows = []
    for b in range(0, 128, 16):
        v = q("[sentai.flow.gray_snap(16390 + 200 + k, 1, 10) & 0xFFFFFFFF for k in range(%d, %d)]" % (2 * b, 2 * b + 32), 8.0)
        a = [int(x) for x in v[0][5:-1].split(",")]; rows += [(a[2 * k], a[2 * k + 1]) for k in range(16)]
    end = stop if stop >= 0 else head; order = [(end - 128 + k) % 128 for k in range(128)] if end >= 128 else list(range(end))
    prev = None
    for i in order:
        ts, w = rows[i]; dt = ((ts - prev) & 0xFFFFFFFF) if prev is not None else 0; prev = ts
        if w >> 31: show("TR %3d  +%6d us  FLIP to %d            pin latch %d pad %d  frames %3d" % (i, dt, (w >> 2) & 1, (w >> 3) & 1, (w >> 4) & 1, (w >> 16) & 255))
        else: show("TR %3d  +%6d us  CSI fb1 %d fb2 %d owner %d pin latch %d pad %d  frames %3d pushed %2d pending %2d armed %2d dirty %d" % (i, dt, w & 1, (w >> 1) & 1, (w >> 2) & 1, (w >> 3) & 1, (w >> 4) & 1, (w >> 16) & 255, (w >> 24) & 63, ((w >> 5) & 3) - 1, ((w >> 7) & 3) - 1, (w >> 9) & 3))


def dump_offers(q, show):
    """Frames offered to the map task around the first change between right and wrong label (content oracle)."""
    head = int(q("sentai.flow.gray_snap(16390 + 41, 1, 10)")[0][4:]); stop = int(q("sentai.flow.gray_snap(16390 + 42, 1, 10)")[0][4:])
    tot = q("[sentai.flow.gray_snap(16390 + c, 1, 10) for c in (35, 36, 37, 38)]")
    show("oracle: judged, mixed, wrong, changes %s | offers %d, frozen at %d" % (tot, head, stop)); rows = []
    for b in range(0, 64, 32):
        v = q("[sentai.flow.gray_snap(16390 + 500 + k, 1, 10) & 0xFFFFFFFF for k in range(%d, %d)]" % (b, b + 32), 8.0)
        rows += [int(x) for x in v[0][5:-1].split(",")]
    end = stop if stop >= 0 else head; order = [(end - 64 + k) % 64 for k in range(64)] if end >= 64 else list(range(end))
    pf = pt = None
    for i in order:
        w = rows[i]; f = w & 0xFFFF; lab = (w >> 16) & 1; c = (w >> 17) & 3; t = (w >> 20) & 0xFFF
        show("OF %2d  frames %5d (+%d)  tick +%3d ms  label %d content %s %s" % (i, f, 0 if pf is None else (f - pf) & 0xFFFF, 0 if pt is None else (t - pt) & 0xFFF, lab, "mixed" if c == 2 else c, "" if c == 2 or c == lab else "WRONG"))
        pf, pt = f, t
