#!/usr/bin/env bash
# One-time setup: YOLO on this machine's own GPU (NVIDIA, CUDA) — for a notebook/PC driving the robot with no Hailo card
#   bash ~/Humanoi/scripts/setup_gpu_yolo.sh            (asks for your password once, for the python venv package)
# Installs (needs internet once, ~3 GB): ~/humanoi-yolo venv with ultralytics + torch (CUDA) + the yolo11m.pt model
# After that everything runs offline:  arm yolo   (or by hand: scripts/gpu_yolo_server.py + ros2 launch humanoi_vision yolo.launch.py)
# Safe to run again: skips what's already there
set -euo pipefail
VENV="$HOME/humanoi-yolo"
MODEL="${1:-yolo11m.pt}"

if ! python3 -c 'import ensurepip' 2>/dev/null; then
  echo "=== python venv package (sudo)"
  sudo apt-get install -y "python3.$(python3 -c 'import sys; print(sys.version_info.minor)')-venv"
fi

if [ ! -x "$VENV/bin/pip" ]; then
  echo "=== venv $VENV"
  rm -rf "$VENV"
  python3 -m venv "$VENV"
fi

if ! "$VENV/bin/python" -c 'import ultralytics, torch' 2>/dev/null; then
  echo "=== ultralytics + torch (CUDA) — large download, takes a while"
  "$VENV/bin/pip" install --upgrade pip
  "$VENV/bin/pip" install ultralytics
fi

echo "=== model $MODEL + GPU check"
cd "$HOME"
"$VENV/bin/python" - "$MODEL" <<'EOF'
import sys, time, numpy as np, torch
from ultralytics import YOLO
print(f"torch {torch.__version__} · CUDA {'yes — ' + torch.cuda.get_device_name(0) if torch.cuda.is_available() else 'NO (CPU only, slow)'}")
m = YOLO(sys.argv[1])  # downloads the .pt the first time
dev = "0" if torch.cuda.is_available() else "cpu"
img = np.zeros((640, 640, 3), np.uint8)
m.predict(img, imgsz=640, device=dev, verbose=False)
t = time.monotonic()
for _ in range(20):
    m.predict(img, imgsz=640, device=dev, verbose=False)
print(f"✓ {sys.argv[1]} on {dev}: {1000 * (time.monotonic() - t) / 20:.0f} ms/frame")
EOF
echo "done — start it with: arm yolo"
