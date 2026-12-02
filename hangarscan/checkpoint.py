"""Run checkpoints: save progress so an interrupted run can resume.

Why: a full 787 run takes ~20 min of compute. If the machine restarts
(a cloud sandbox recycling, a hosted Space restarting, a laptop sleeping),
the run would otherwise start from zero.

What is saved: the whole state of the run between phases, in one file
next to the output (<out>_ckpt.pkl):
  * the pipeline side: world model, fused-point accumulator, estimated
    poses, statistics, log lines, events;
  * the simulator side that a real system would not need to "save"
    (true sensor poses, the random-number generator), so the resumed
    run continues the SAME simulated world. A resumed run gives the same
    result as an uninterrupted one.
The object mesh is NOT in the checkpoint; it is re-loaded by the
simulator (truth side) on resume, exactly as at the start of a run.

When it is saved: after the fixed scans, after the crane, every
~2 minutes of compute during Husky exploration (between segments), and
after the Huskies. The file is written to a temp name and renamed, so a
crash mid-write never leaves a broken checkpoint.

When it is used: on start, if a checkpoint exists for the SAME simulated
object, config and mode, the run resumes from it. Otherwise it is ignored.
It is deleted once the .ply and run log are written.
"""
import hashlib
import os
import pickle

VERSION = 1
PHASES = ["fixed", "crane", "husky_partial", "husky"]


def fingerprint(scene_id, root, quick, seed=0):
    """scene_id comes from the simulator's TruthScene (a hash of the mesh it
    loaded for ray casting). This module never opens the object STL."""
    h = hashlib.sha1(scene_id.encode())
    for p in (os.path.join(root, "config", "sensors.yaml"), os.path.join(root, "config", "system.yaml")):
        with open(p, "rb") as f:
            h.update(f.read())
    h.update(b"quick" if quick else b"fine")
    h.update(f"seed{seed}".encode())
    h.update(str(VERSION).encode())
    return h.hexdigest()


def path_for(out_ply):
    return os.path.splitext(out_ply)[0] + "_ckpt.pkl"


def save(path, payload):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)   # e.g. out/ on a fresh clone
    tmp = path + ".tmp"
    with open(tmp, "wb") as f:
        pickle.dump(payload, f, protocol=pickle.HIGHEST_PROTOCOL)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)          # atomic: the old checkpoint stays valid until this point


def load(path, fp):
    if not os.path.exists(path):
        return None
    try:
        with open(path, "rb") as f:
            ck = pickle.load(f)
    except Exception:
        return None                # unreadable -> start fresh
    if ck.get("fingerprint") != fp or ck.get("phase") not in PHASES:
        return None
    return ck


def reached(ck, phase):
    """True if the checkpoint is at or past `phase`."""
    return ck is not None and PHASES.index(ck["phase"]) >= PHASES.index(phase)


def remove(path):
    for p in (path, path + ".tmp"):
        if os.path.exists(p):
            os.remove(p)
