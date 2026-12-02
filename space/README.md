---
title: Hangar Scan
emoji: ✈️
colorFrom: yellow
colorTo: gray
sdk: gradio
sdk_version: 5.50.0
python_version: "3.11"
app_file: app.py
pinned: true
license: mit
short_description: Autonomous hangar scan — upload an STL, get a stitched .ply
---

# Hangar Scan (GMR Hangar Scan Challenge)

Upload an object STL; the system finds it, scans it with 10 × Leica BLK360 G2, 2 × Hesai XT32M2X on the
overhead crane and 2 × Clearpath Husky A300, and returns one stitched point cloud (.ply) in the world frame.
Each upload gets its own results page (background mode) with the .ply download and a 3D playback.

Source code and local-run instructions: https://github.com/DJH333/hangar-scan
