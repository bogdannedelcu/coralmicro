#!/usr/bin/env python3
"""Fast (< 5 s) self-contained regression smoke test for ./build-sim/sim/sentai_sim."""
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SIM_BIN = os.path.join(REPO_ROOT, "build-sim", "sim", "sentai_sim")


def pick_free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def run_sim(lines, timeout_s=4.0):
    if not os.path.exists(SIM_BIN):
        raise FileNotFoundError(f"SIM binary not found: {SIM_BIN}")
    with tempfile.TemporaryDirectory(prefix="sentai_sim_smoke_") as td:
        env = os.environ.copy()
        env["SENTAI_SIM_ROOT"] = td
        env["SENTAI_SIM_NO_DEBUG_TEE"] = "1"
        env["SENTAI_SIM_NO_CAMERA_BRIDGE"] = "1"
        env["SENTAI_LINK_UDP_LOCAL_PORT"] = str(pick_free_udp_port())
        env["SENTAI_LINK_UDP_REMOTE_PORT"] = str(pick_free_udp_port())
        payload = "\n".join(lines + ["sentai.sys.reset()"]) + "\n"
        t0 = time.monotonic()
        proc = subprocess.Popen(
            [SIM_BIN],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            env=env,
            start_new_session=True,
        )
        try:
            out, err = proc.communicate(payload, timeout=timeout_s)
            return proc.returncode, time.monotonic() - t0, out, err
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            out, err = proc.communicate()
            return -9, time.monotonic() - t0, out, err
        finally:
            if proc.poll() is None:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                proc.wait(timeout=2)


def main() -> int:
    tests = [
        "import gc, math, sentai",
        "v = sentai.version(); assert 'SentAI SIM' in v, v; print('PASS:version')",
        "assert abs(math.sin(math.pi / 2.0) - 1.0) < 1e-5; gc.collect(); assert gc.mem_free() > 100000; print('PASS:math_gc')",
        "assert sentai.camera.init() == 0; st = sentai.camera.prep_stats(); assert 'slot_refcount' in st; print('PASS:camera')",
        "assert sentai.flow.enable() == 0; fr = sentai.flow.read(); assert fr['alive'] is True; assert sentai.flow.detail_score() >= 0; print('PASS:flow')",
        "c = sentai.places.cell_at(48.8566, 2.3522, 10); ll = sentai.places.cell_to_latlng(c); assert abs(ll[0]-48.8566) < 0.01; pid = sentai.places.add(c, None, 1.0, 2.0, 3.0); assert pid > 0 and sentai.places.count() == 1 and len(sentai.places.neighbors(c, 1)) == 7; sentai.places.clear(); assert sentai.places.count() == 0; print('PASS:places')",
        "assert sentai.imu.init() == 0; r = sentai.imu.read(); assert abs(r['z'] - 1000.0) < 1.0; print('PASS:imu')",
        "assert sentai.fs.write('/smoke.txt', b'sentai-ok') is True; assert sentai.fs.read('/smoke.txt') == b'sentai-ok'; sentai.fs.remove('/smoke.txt'); print('PASS:fs')",
        # UART ownership: uart claims -> link.init() must raise OSError -> uart releases
        "assert sentai.uart.open() is True",
        "exec('ok=False\\ntry:\\n sentai.link.init()\\nexcept OSError:\\n ok=True\\nassert ok, \"link.init should fail while uart open\"')",
        "sentai.uart.close(); print('PASS:uart_claim_blocks_link')",
        # Reverse ownership: link claims -> uart.open() must raise OSError -> link stops -> uart re-opens
        # (Exercises C4 fix: requires link_rx to vTaskDelay when idle on POSIX FreeRTOS!)
        "assert sentai.link.init() in (0, 1)",
        "exec('ok=False\\ntry:\\n sentai.uart.open()\\nexcept OSError:\\n ok=True\\nassert ok, \"uart.open should fail while link active\"')",
        "sentai.link.stop()",
        "assert sentai.uart.open() is True; sentai.uart.close(); print('PASS:link_claim_blocks_uart')",
    ]
    expected = [
        "PASS:version",
        "PASS:math_gc",
        "PASS:camera",
        "PASS:flow",
        "PASS:places",
        "PASS:imu",
        "PASS:fs",
        "PASS:uart_claim_blocks_link",
        "PASS:link_claim_blocks_uart",
    ]
    rc, dt, out, err = run_sim(tests, timeout_s=4.5)
    missing = [m for m in expected if m not in out]
    if rc != 0 or missing or "Traceback" in out:
        print(f"FAIL (rc={rc}, dt={dt:.3f}s, missing={missing})")
        print("--- STDOUT ---\n" + out)
        if err:
            print("--- STDERR ---\n" + err)
        return 1
    print(f"ALL {len(expected)} SIM SMOKE TESTS PASSED in {dt:.3f}s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
