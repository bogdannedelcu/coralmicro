#!/usr/bin/env python3
"""Check that every patched third-party tree equals its recorded base + the patches in patches/ (EXP-s289,
2026-12-07: a label queue in fsl_csi lived only in the SDK working tree for two days, in no patch).

For each target of apply_sdk_patches.sh: take the submodule's committed HEAD version of every file that the
working tree changes or that a patch touches, apply the patches in order into a scratch copy (a patch already
contained in HEAD is skipped, as the apply script does), and compare with the working tree.  Untracked files
inside the submodule are reported too.  Exit 0 = clean, 1 = a difference (listed), 2 = a patch does not apply.
Usage: scripts/check_sdk_patches.py [--quiet]"""
import glob, os, re, shutil, subprocess, sys, tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TARGETS = [("coralmicro-rt1176-sdk", "third_party/nxp/rt1176-sdk"), ("micropython", "third_party/micropython"),
           ("filex", "third_party/eclipse-threadx/filex")]
quiet = "--quiet" in sys.argv


def git(sub, *a, binary=False):
    r = subprocess.run(["git", "-C", sub] + list(a), capture_output=True)
    if r.returncode:
        raise RuntimeError("git %s: %s" % (" ".join(a), r.stderr.decode()[:300]))
    return r.stdout if binary else r.stdout.decode()


def patch_files(p):
    return sorted(set(re.findall(r"^\+\+\+ b/(\S+)", open(p, errors="replace").read(), re.M)))


status = 0
for name, rel in TARGETS:
    sub = os.path.join(ROOT, rel)
    pats = sorted(glob.glob(os.path.join(ROOT, "patches", name, "*.patch")))
    changed = [l for l in git(sub, "diff", "--name-only", "HEAD").splitlines() if l]
    untracked = [l for l in git(sub, "ls-files", "--others", "--exclude-standard").splitlines() if l]
    files = sorted(set(changed) | set(f for p in pats for f in patch_files(p)))
    scratch_parent = os.path.join(ROOT, "build")
    tmp = tempfile.mkdtemp(prefix="sdkchk_", dir=scratch_parent if os.path.isdir(scratch_parent) else None)
    try:
        for f in files:
            os.makedirs(os.path.dirname(os.path.join(tmp, f)), exist_ok=True)
            try:
                data = git(sub, "show", "HEAD:" + f, binary=True)
            except RuntimeError:
                continue  # new file created by a patch
            with open(os.path.join(tmp, f), "wb") as fh:
                fh.write(data)
        subprocess.run(["git", "init", "-q", tmp], check=True)
        for p in pats:
            if subprocess.run(["git", "-C", tmp, "apply", "--reverse", "--check", p], capture_output=True).returncode == 0:
                continue
            r = subprocess.run(["git", "-C", tmp, "apply", p], capture_output=True)
            if r.returncode:
                print("[%s] PATCH DOES NOT APPLY: %s\n  %s" % (name, os.path.basename(p), r.stderr.decode()[:300]))
                status = max(status, 2)
        diff = []
        for f in files:
            a, b = os.path.join(tmp, f), os.path.join(sub, f)
            ea, eb = os.path.exists(a), os.path.exists(b)
            if ea != eb or (ea and open(a, "rb").read() != open(b, "rb").read()):
                diff.append(f)
        if diff or untracked:
            status = max(status, 1)
            for f in diff:
                print("[%s] working tree differs from base + patches: %s" % (name, f))
            for f in untracked:
                print("[%s] untracked file not in any patch: %s" % (name, f))
        elif not quiet:
            print("[%s] clean: %d patches, %d files" % (name, len(pats), len(files)))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
sys.exit(status)
