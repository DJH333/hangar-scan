"""Live link: upload an object STL, get the stitched point cloud (.ply).

Background mode (allowed by the challenge): each upload becomes a job with its
own results page, /job/<id>. The page refreshes itself, shows progress and the
queue position, and when the job is done offers the .ply download, the run log,
our score and the 3D playback viewer. Up to HANGARSCAN_WORKERS jobs run at
once (3 on the 8-vCPU Space); later jobs wait in the queue.

The pipeline is run exactly as locally:  python -m hangarscan.run --object ... --out ...
The uploaded STL goes only to the simulator (ray casting + collision audit) and,
after the run, to our scorer. It's the same rule boundary as the local run.

Run locally:  python app.py   ->  http://localhost:7860
"""
from __future__ import annotations

import html
import json
import os
import shutil
import subprocess
import sys
import threading
import time
import uuid

import gradio as gr
from fastapi import FastAPI
from fastapi.responses import HTMLResponse
from fastapi.staticfiles import StaticFiles

ROOT = os.path.dirname(os.path.abspath(__file__))
RUNS = os.path.join(ROOT, "runs")
os.makedirs(RUNS, exist_ok=True)
MODE_ARGS = ["--fine"] if os.environ.get("HANGARSCAN_MODE", "standard") == "fine" else []   # standard = tested default
EXAMPLE = os.environ.get("HANGARSCAN_EXAMPLE", "examples/b787")   # precomputed 787 run for instant viewing


# --------------------------------------------------------------------- jobs
def _job_dir(jid):
    return os.path.join(RUNS, jid)


def _status(jid):
    d = _job_dir(jid)
    if not os.path.isdir(d):
        return "unknown"
    for s in ("done", "failed", "running", "queued"):
        if os.path.exists(os.path.join(d, s.upper())):
            return s
    return "unknown"


def _queue():
    js = [j for j in os.listdir(RUNS) if _status(j) == "queued"]
    return sorted(js, key=lambda j: os.path.getmtime(os.path.join(_job_dir(j), "QUEUED")))


_claim = threading.Lock()
WORKERS = max(1, int(os.environ.get("HANGARSCAN_WORKERS", "1")))   # parallel jobs (3 on the 8-vCPU Space)


def _worker():
    """Takes the oldest queued job; several workers can run in parallel."""
    while True:
        with _claim:                      # claim atomically so two workers never take the same job
            q = _queue()
            jid = q[0] if q else None
            if jid:
                d = _job_dir(jid)
                os.remove(os.path.join(d, "QUEUED"))
                open(os.path.join(d, "RUNNING"), "w").write(str(time.time()))
        if not jid:
            time.sleep(2)
            continue
        log = open(os.path.join(d, "pipeline.log"), "a")       # append: a resumed job keeps its earlier log
        obj, out = os.path.join(d, "object.stl"), os.path.join(d, "scan.ply")
        rc = subprocess.call([sys.executable, "-m", "hangarscan.run", "--object", obj, "--out", out] + MODE_ARGS,
                             cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
        if rc == 0:
            with open(os.path.join(d, "scan_score.json"), "w") as f:
                subprocess.call([sys.executable, "-m", "hangarscan.eval.score", "--object", obj, "--cloud", out],
                                cwd=ROOT, stdout=f, stderr=log)
        os.remove(os.path.join(d, "RUNNING"))
        open(os.path.join(d, "DONE" if rc == 0 else "FAILED"), "w").write(str(time.time()))


def _requeue_interrupted():
    """A job that was RUNNING when the app stopped (restart, crash) goes back
    to the front of the queue; the pipeline resumes it from its checkpoint."""
    for j in os.listdir(RUNS):
        d = _job_dir(j)
        if _status(j) == "running":
            os.remove(os.path.join(d, "RUNNING"))
            open(os.path.join(d, "QUEUED"), "w").write("0")
            os.utime(os.path.join(d, "QUEUED"), (0, 0))      # oldest -> runs first


_requeue_interrupted()
for _ in range(WORKERS):
    threading.Thread(target=_worker, daemon=True).start()


def submit(stl_path):
    if not stl_path:
        return "Please choose an STL file first."
    jid = time.strftime("%Y%m%d-%H%M%S-") + uuid.uuid4().hex[:6]
    d = _job_dir(jid)
    os.makedirs(d)
    shutil.copy(stl_path, os.path.join(d, "object.stl"))
    open(os.path.join(d, "QUEUED"), "w").write(str(time.time()))
    pos = _queue().index(jid) + 1
    return (f"### Job `{jid}` queued (position {pos})\n\n"
            f"**Your results page:** [/job/{jid}](/job/{jid}). Bookmark it; you can close this tab. "
            f"A run takes about 10–20 minutes. The page refreshes itself and offers the .ply download when the job is done.")


# --------------------------------------------------------------------- web
app = FastAPI()
app.mount("/viewer", StaticFiles(directory=os.path.join(ROOT, "viewer"), html=True), name="viewer")
app.mount("/runs", StaticFiles(directory=RUNS), name="runs")
app.mount("/data", StaticFiles(directory=os.path.join(ROOT, "data")), name="data")
if os.path.isdir(os.path.join(ROOT, EXAMPLE)):
    app.mount("/example", StaticFiles(directory=os.path.join(ROOT, EXAMPLE)), name="example")

PAGE = """<!DOCTYPE html><html><head><meta charset="utf-8"><title>Hangar Scan job {jid}</title>{refresh}
<style>body{{background:#0f1216;color:#dfe6ee;font:14px/1.5 system-ui,sans-serif;max-width:900px;margin:30px auto;padding:0 16px}}
a{{color:#f2b705}} pre{{background:#171c22;border:1px solid #2a323c;padding:10px;border-radius:6px;white-space:pre-wrap;font-size:12px}}
.k{{display:inline-block;background:#171c22;border:1px solid #2a323c;border-radius:6px;padding:8px 12px;margin:4px}} .k b{{display:block;font-size:20px;color:#f2b705}}</style>
</head><body><h2>Hangar Scan, job <code>{jid}</code></h2><p>Status: <b>{status}</b> {extra}</p>{body}
<p style="color:#8a96a3">Back to <a href="/">upload page</a>.</p></body></html>"""


@app.get("/job/{jid}", response_class=HTMLResponse)
def job_page(jid: str):
    jid = os.path.basename(jid)
    d = _job_dir(jid)
    st = _status(jid)
    if st == "unknown":
        return PAGE.format(jid=html.escape(jid), refresh="", status="not found", extra="", body="")
    extra, body = "", ""
    refresh = '<meta http-equiv="refresh" content="10">' if st in ("queued", "running") else ""
    if st == "queued":
        q = _queue()
        extra = f"(position {q.index(jid) + 1} in the queue; {WORKERS} job(s) run at a time)" if jid in q else ""
    logp = os.path.join(d, "pipeline.log")
    tail = ""
    if os.path.exists(logp):
        lines = open(logp, errors="replace").read().splitlines()
        tail = "\n".join(l for l in lines[-18:])
    if st == "running":
        t0 = float(open(os.path.join(d, "RUNNING")).read() or time.time())
        extra = f"(running for {(time.time() - t0) / 60:.1f} min; this page refreshes every 10 s)"
    if st == "done":
        summ, score = {}, {}
        try:
            summ = json.load(open(os.path.join(d, "scan_runlog.json")))["summary"]
        except Exception:
            pass
        try:
            score = json.load(open(os.path.join(d, "scan_score.json")))
        except Exception:
            pass
        kp = []
        if score:
            kp += [(f"{score.get('coverage_100mm_pct')} %", "coverage @100 mm (our scorer)"), (f"{score.get('rms_mm')} mm", "RMS error (our scorer)")]
        if summ:
            kp += [(f"{summ.get('time_to_full_scan_min')} min", "time to full scan (simulated)"),
                   (f"{summ.get('points_output')}", "points in .ply"), (str(len(summ.get('collisions', []))), "collisions")]
        viewer = f"/viewer/index.html?run=/runs/{jid}/scan&obj=/runs/{jid}/object.stl&hangar=/data/hangar.stl&models=/viewer/models/"
        body = ("".join(f'<span class="k"><b>{html.escape(a)}</b>{html.escape(b)}</span>' for a, b in kp) +
                f'<h3>Downloads</h3><p><a href="/runs/{jid}/scan.ply" download>scan.ply</a> (stitched point cloud, world frame) · '
                f'<a href="/runs/{jid}/scan_runlog.json">run log</a> · <a href="/runs/{jid}/scan_score.json">score</a></p>'
                f'<h3><a href="{viewer}" target="_blank">Open the 3D playback ↗</a></h3>')
    if st == "failed":
        body = "<p>The run failed. The log tail is below.</p>"
    if tail:
        body += f"<h3>Log</h3><pre>{html.escape(tail)}</pre>"
    return PAGE.format(jid=html.escape(jid), refresh=refresh, status=st, extra=extra, body=body)


INTRO = """
# Hangar Scan: autonomous scan of an unknown object

Upload an object **STL** (any size, any position in the hangar). The system finds the object, scans it with
**10 × Leica BLK360 G2** on the catwalks, **2 × Hesai XT32M2X** on the overhead crane and
**2 × Clearpath Husky A300**, and returns **one stitched point cloud (.ply) in the world frame**.

* **Background mode:** each upload gets its own results page. Bookmark it; a run takes about 10–20 minutes.
* The uploaded STL is used **only** to simulate the sensors (ray casting), for the collision audit and, after the run, by our scorer. The pipeline never reads it.
"""

with gr.Blocks(title="Hangar Scan", theme=gr.themes.Soft()) as demo:
    gr.Markdown(INTRO)
    with gr.Row():
        f = gr.File(label="Object STL", file_types=[".stl"], type="filepath")
    btn = gr.Button("Start scan", variant="primary")
    out = gr.Markdown()
    btn.click(submit, inputs=f, outputs=out)
    if os.path.isdir(os.path.join(ROOT, EXAMPLE)):
        gr.Markdown("### Example: Boeing 787-10 (precomputed)\n"
                    "[Open the 3D playback of our 787-10 run ↗](/viewer/index.html?run=/example/scan&obj=/example/object.stl&hangar=/data/hangar.stl&models=/viewer/models/)")
    gr.Markdown("Code, local-run instructions and the sensor configuration: [github.com/DJH333/hangar-scan](https://github.com/DJH333/hangar-scan)")

app = gr.mount_gradio_app(app, demo, path="/")

if __name__ == "__main__":
    # Locally and on a Hugging Face Gradio Space (which runs `python app.py` and
    # expects the server on port 7860).
    import uvicorn
    uvicorn.run(app, host="0.0.0.0", port=int(os.environ.get("PORT", os.environ.get("GRADIO_SERVER_PORT", 7860))))
