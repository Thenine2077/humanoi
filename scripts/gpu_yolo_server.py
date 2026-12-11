#!/usr/bin/env python3
"""YOLO on the notebook's own GPU/CPU (Ultralytics) — a drop-in for scripts/hailo_yolo_server.py when there is no Hailo card
  python3 ~/Humanoi/scripts/gpu_yolo_server.py                 # yolo11m.pt, CUDA if available, else CPU
  python3 ~/Humanoi/scripts/gpu_yolo_server.py --model yolo11s.pt --device cpu
then in the container, exactly as on the Pi:  ros2 launch humanoi_vision yolo.launch.py   (yolo_node connects to 127.0.0.1:5555)

Why: the notebook standing in for the Pi (docs/NOTEBOOK_HOST.md) has no Hailo-10H, so the Pi's server can't run. This one
speaks the same TCP protocol (see hailo_yolo_server.py), so yolo_node and everything behind it stay unchanged.
Runs on the host outside the container, in its own venv (one-time install, needs internet once — after that fully offline):
  python3 -m venv ~/humanoi-yolo && ~/humanoi-yolo/bin/pip install ultralytics      # + torch with CUDA, ~3 GB
  ~/humanoi-yolo/bin/python ~/Humanoi/scripts/gpu_yolo_server.py                    # 1st run downloads the .pt (~40 MB)
Models: yolo11m.pt (same model as the Pi's yolov11m HEF, ~25 fps on an RTX 2050) · yolo11s.pt / yolo11n.pt faster, less accurate
Class ids are COCO order 0-79, the same order as humanoi_vision/coco.py (the Hailo HEFs use it too).
"""
import argparse
import json
import os
import socket
import sys
import time

import numpy as np

IMG = 640  # letterbox size the client is told to send (the Hailo HEFs are 640x640 too)


def recv_exact_into(conn, arr):
    view = memoryview(arr).cast("B")
    got = 0
    while got < len(view):
        n = conn.recv_into(view[got:])
        if n == 0:
            return False
        got += n
    return True


def send_line(conn, obj):
    conn.sendall((json.dumps(obj) + "\n").encode())


def serve_client(conn, model, device, conf, hello):
    send_line(conn, hello)
    frame = np.empty((IMG, IMG, 3), np.uint8)
    n, busy, t0 = 0, 0.0, time.monotonic()
    while recv_exact_into(conn, frame):
        t = time.monotonic()
        # the client sends RGB (as the Hailo HEF wants); Ultralytics treats a numpy array as BGR -> flip the channels
        res = model.predict(frame[:, :, ::-1], imgsz=IMG, conf=conf, device=device, verbose=False)[0]
        dets = []
        if res.boxes is not None and len(res.boxes):
            xyxy = res.boxes.xyxy.cpu().numpy() / IMG
            cls = res.boxes.cls.cpu().numpy().astype(int)
            score = res.boxes.conf.cpu().numpy()
            for (x1, y1, x2, y2), c, s in zip(xyxy, cls, score):
                dets.append([int(c), round(float(s), 4), round(float(y1), 5), round(float(x1), 5),
                             round(float(y2), 5), round(float(x2), 5)])
        ms = 1000 * (time.monotonic() - t)
        send_line(conn, {"dets": dets, "ms": round(ms, 1)})
        n, busy = n + 1, busy + ms
        if time.monotonic() - t0 >= 10.0:
            print(f"{n / (time.monotonic() - t0):.1f} frames/s ({device} {busy / n:.1f} ms/frame)", flush=True)
            n, busy, t0 = 0, 0.0, time.monotonic()


def main():
    ap = argparse.ArgumentParser(description="YOLO (Ultralytics, GPU/CPU) for yolo_node in the container — Hailo server stand-in")
    ap.add_argument("--model", default="yolo11m.pt", help="Ultralytics model file (downloaded once if missing)")
    ap.add_argument("--device", default="", help="'' = CUDA if available else CPU · cpu · 0")
    ap.add_argument("--conf", type=float, default=0.15, help="lowest score sent to the client (yolo_node filters again with its conf)")
    ap.add_argument("--host", default="127.0.0.1", help="127.0.0.1 = only this machine (the container uses host networking)")
    ap.add_argument("--port", type=int, default=5555)
    args = ap.parse_args()

    try:
        import torch
        from ultralytics import YOLO
    except ImportError as exc:
        sys.exit(f"ultralytics/torch not installed ({exc}) — see the header of this file for the one-time venv install")
    device = args.device or ("0" if torch.cuda.is_available() else "cpu")
    if device != "cpu" and not torch.cuda.is_available():
        sys.exit(f"--device {device} but CUDA is not available (torch {torch.__version__}) — use --device cpu or install a CUDA torch")
    os.chdir(os.path.expanduser("~"))  # the .pt download lands in the home folder, not wherever this was started
    model = YOLO(args.model)
    names = model.names
    if len(names) != 80 or names.get(0) != "person":
        sys.exit(f"{args.model} is not an 80-class COCO model ({len(names)} classes) — yolo_node expects COCO class ids")
    gpu = torch.cuda.get_device_name(0) if device != "cpu" else "CPU"
    t = time.monotonic()
    model.predict(np.zeros((IMG, IMG, 3), np.uint8), imgsz=IMG, device=device, verbose=False)  # warm-up (loads the weights on the GPU)
    print(f"Model loaded: {args.model} on {gpu} (warm-up {time.monotonic() - t:.1f} s)", flush=True)

    hello = {"input": [IMG, IMG, 3], "classes": 80, "hef": f"{args.model} ({gpu})"}
    srv = socket.create_server((args.host, args.port))
    print(f"Ready: waiting at {args.host}:{args.port} for yolo_node (ros2 launch humanoi_vision yolo.launch.py)", flush=True)
    while True:
        conn, addr = srv.accept()
        print(f"client {addr[0]}:{addr[1]} connected", flush=True)
        try:
            with conn:
                serve_client(conn, model, device, args.conf, hello)
        except (ConnectionError, OSError) as exc:
            print(f"client gone ({exc})", flush=True)
        print("client disconnected", flush=True)


if __name__ == "__main__":
    main()
