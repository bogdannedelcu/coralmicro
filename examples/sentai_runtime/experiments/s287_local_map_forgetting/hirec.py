#!/usr/bin/env python3
"""EXP-s287: helpers for the SD recorder (sentai_hirec.cc, build >= 1952) and a ground test.
Board side: sentai.flow.gray_snap(div, 1, 4) start into /log/hr, (0, 1, 5) stop, (0, 1, 6) stats.
Download: HTTP over the USB network (sentai.usb.ip(1), GET http://10.0.0.1/api/raw/log/hr/<file>).
Record: 96 B header + 320x240 luma (see sentai_hirec_hdr_t).
Usage: hirec.py test <secs> [div=3]     ground test: record, download, report rates; files removed after."""
import ast, datetime, glob, json, os, struct, subprocess, sys, time, urllib.request
import numpy as np
SCR = "/home/bogdan/.gemini/antigravity-cli/brain/0604e200-2e09-466f-ab1a-3658f4af778c/scratch"
sys.path.insert(0, SCR)
REC = 96 + 320 * 240
HDR = struct.Struct("<IHBBIIHH14fII12x")
PREP = ["import sentai", "sentai.pipeline.stop() if sentai.pipeline.running() else None", "sentai.pipeline.prep_stop()",
        "sentai.pipeline.direct_tensor(1); sentai.pipeline.invokes_per_frame(1); sentai.camera.yuv_mode(1); sentai.camera.select(0)",
        "rc=sentai.camera.init(1, 45); sentai.rtos.sleep_ms(300); sentai.camera.ratio(1, 1); print('INIT45', rc)",
        "print('PREP_START', sentai.pipeline.prep_start()); sentai.flow.enable(); sentai.flow.use_prep_slot(1); sentai.flow.slot_div(1); sentai.flow.start(0)",
        "sentai.rtos.sleep_ms(600); print('VER', sentai.version())"]
CLEAN = "exec(\"try:\\n for f in sentai.fs.ls('/log/hr'):\\n  sentai.fs.remove('/log/hr/'+f[0])\\nexcept Exception as e:\\n print('CLEANERR', e)\")"


def board_prep(r, show=print):
    for l in PREP:
        for x in r.run(l, wait=10.0).splitlines():
            if any(k in x for k in ("INIT45", "PREP_START", "VER ", "Traceback", "Error")) and "print(" not in x: show("  [58eb] " + x.strip()[:120])
    r.run("sentai.fs.mkdir('/log/hr')", wait=3.0); r.run(CLEAN, wait=120.0)


def snapshot_cfg(r, out_dir, tag, show=print):
    """Capture board firmware version, resolved sentai.sys.cfg() dict, and raw /sys/sentai.ini into cfg_<tag>.json."""
    cmd = (
        "print('CFG_SNAP', repr({"
        "'version': sentai.version(),"
        "'is_hil': sentai.link.is_hil() if hasattr(sentai.link, 'is_hil') else None,"
        "'cfg': sentai.sys.cfg() if hasattr(sentai.sys, 'cfg') else None,"
        "'raw_ini': sentai.fs.read_str('/sys/sentai.ini') if sentai.fs.exists('/sys/sentai.ini') else None,"
        "}))"
    )
    snap = None
    try:
        out = r.run(cmd, wait=6.0)
        for line in out.splitlines():
            if line.startswith("CFG_SNAP "):
                snap = ast.literal_eval(line[len("CFG_SNAP "):].strip())
                break
    except Exception as e:
        show("  [58eb cfg] snapshot read failed: %r" % (e,))
        return None
    if snap is None:
        show("  [58eb cfg] snapshot missing")
        return None
    git_head = None
    try:
        git_head = subprocess.check_output(
            ["git", "-C", os.path.dirname(os.path.abspath(__file__)), "rev-parse", "--short", "HEAD"],
            text=True, stderr=subprocess.DEVNULL).strip()
    except Exception:
        pass
    rec = {
        "tag": tag,
        "timestamp_utc": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "git_head": git_head,
        "firmware_version": snap.get("version"),
        "is_hil": snap.get("is_hil"),
        "cfg": snap.get("cfg"),
        "raw_ini": snap.get("raw_ini"),
    }
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, "cfg_%s.json" % tag)
    with open(path, "w") as f:
        json.dump(rec, f, indent=2)
    c = snap.get("cfg") or {}
    show("  [58eb cfg] profile=%s ini=%s fps=%s lag=%sms cam0=%s cam1=%s -> %s" % (
        c.get("profile"), c.get("ini"), c.get("cam_fps"), c.get("pose_lag_ms"),
        c.get("cam0_pose"), c.get("cam1_pose"), os.path.basename(path)))
    return rec


def rec_start(r, div):
    o = r.run("print('REC_START', sentai.flow.gray_snap(%d, 1, 4))" % div, wait=5.0)
    return [x.strip() for x in o.splitlines() if x.startswith("REC_START")]


def rec_stats(r):
    o = r.run("print('REC_STATS', sentai.flow.gray_snap(0, 1, 6))", wait=5.0)
    return [x.strip() for x in o.splitlines() if x.startswith("REC_STATS")]


def rec_stop(r):
    o = r.run("print('REC_STOP', sentai.flow.gray_snap(0, 1, 5), sentai.flow.gray_snap(0, 1, 6)); sentai.fs.sync()", wait=15.0)
    return [x.strip() for x in o.splitlines() if x.startswith("REC_STOP")]


def download(r, out_dir, show=print):
    """Fetch every /log/hr file over HTTP; returns the list of local paths (sorted)."""
    os.makedirs(out_dir, exist_ok=True)
    r.run("sentai.usb.ip(1)", wait=5.0)
    t0 = time.time(); total = 0; paths = []; names = []
    for _round in range(8):                       # the directory listing returns at most 512 names per call
        o = r.run("print('LS', ','.join(f[0] for f in sentai.fs.ls('/log/hr')))", wait=30.0)
        got = sorted(n for l in o.splitlines() if l.startswith("LS ") for n in l[3:].strip().split(",") if n.endswith(".bin"))
        new = [n for n in got if n not in names]
        if not new: break
        names += new; done = []; failed = False
        for n in new:
            d = b""; dead = 0
            for _ in range(40):                   # the file task answers "busy" until the file is loaded
                try: d = urllib.request.urlopen("http://10.0.0.1/api/raw/log/hr/" + n, timeout=15).read(); dead = 0
                except OSError:                   # timeout or reset connection: ask again
                    d = b""; dead += 1
                    if dead == 2: r.run("sentai.usb.ip(1)", wait=5.0)     # the USB network link went away (flight f1): bring it up again
                    if dead >= 4: break
                if len(d) >= REC and len(d) % REC == 0: break
                time.sleep(0.05)
            if len(d) < REC or len(d) % REC:
                show("  download FAILED for %s (%d B); stopping, the card keeps the files" % (n, len(d))); failed = True; break
            p = os.path.join(out_dir, n); open(p, "wb").write(d); paths.append(p); total += len(d); done.append(n)
        if failed: break
        if len(got) < 512: break
        if len(done) != len(new): break           # something failed: leave the card as it is
        lo, hi = int(done[0][:5]), int(done[-1][:5])   # downloaded and verified: free the listing for the next 512
        r.run("exec(\"for i in range(%d, %d):\\n try:\\n  sentai.fs.remove('/log/hr/%%05d.bin' %% i)\\n except Exception:\\n  pass\")" % (lo, hi + 1), wait=300.0)
    show("  downloaded %d of %d files, %.1f MB in %.1f s" % (len(paths), len(names), total / 1e6, time.time() - t0))
    download.complete = len(paths) == len(names) and len(names) > 0     # read by the callers before they clean the card
    return paths


def parse(paths):
    """-> dict of arrays: cam, seq, tick, pose (n,14), pose_ok, pose_t, frame_no, img (n,240,320)."""
    H = []; I = []
    for p in paths:
        d = open(p, "rb").read()
        for k in range(len(d) // REC):
            h = HDR.unpack_from(d, k * REC)
            if h[0] != 0x43455248: continue
            H.append(h); I.append(np.frombuffer(d, np.uint8, 76800, k * REC + 96).reshape(240, 320))
    H = np.array(H, dtype=object) if not H else H
    return dict(cam=np.array([h[2] for h in H]), pose_ok=np.array([h[3] for h in H]), seq=np.array([h[4] for h in H]),
                tick=np.array([h[5] for h in H]), pose=np.array([h[8:22] for h in H], np.float32),
                pose_t=np.array([h[22] for h in H]), frame_no=np.array([h[23] for h in H]), img=np.stack(I) if I else np.zeros((0, 240, 320), np.uint8))


def report(D, show=print):
    for c in (0, 1):
        k = D["cam"] == c; t = D["tick"][k]
        if k.sum() < 3: show("  cam %d: %d records" % (c, k.sum())); continue
        dt = np.diff(t); fn = np.diff(D["frame_no"][k])
        show("  cam %d: %d records in %.1f s = %.2f per s | interval median %.0f ms, max %.0f ms | missing (dropped) records %d | pose age median %.0f ms, max %.0f ms | pose valid %.0f %%" %
             (c, k.sum(), (t[-1] - t[0]) / 1000, (k.sum() - 1) / max(1e-3, (t[-1] - t[0]) / 1000), np.median(dt), dt.max(),
              int(((fn / max(1, np.min(fn))) - 1).sum()), np.median((t - D["pose_t"][k]).astype(np.int64)), np.max((t - D["pose_t"][k]).astype(np.int64)), 100 * D["pose_ok"][k].mean()))


if __name__ == "__main__" and len(sys.argv) > 2 and sys.argv[1] == "test":
    import sentai_repl as SR
    secs = float(sys.argv[2]); div = int(sys.argv[3]) if len(sys.argv) > 3 else 3
    r = SR.SentaiREPL(glob.glob('/dev/serial/by-id/*SentAI*')[0]); time.sleep(1.0)
    board_prep(r); print(" ", rec_start(r, div))
    t0 = time.time()
    while time.time() - t0 < secs:
        time.sleep(5.0); print(" ", rec_stats(r))
    print(" ", rec_stop(r))
    S = "/tmp/claude-1000/-home-bogdan-work-thesis/3c9cf2bf-035a-4033-91c2-ea09c24d4598/scratchpad/hirec_test"
    for f in glob.glob(S + "/*.bin"): os.remove(f)
    D = parse(download(r, S)); report(D)
    if len(D["img"]):
        from PIL import Image
        Image.fromarray(np.hstack([D["img"][D["cam"] == 0][-1], D["img"][D["cam"] == 1][-1]])).save(S + "/last.png")
    r.run(CLEAN, wait=120.0); r.reset_board(); r.close()
