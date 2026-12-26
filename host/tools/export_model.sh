#!/bin/bash
# Exports yolo26n.onnx at 640 x 640 into host/models/.
# Run it once from anywhere: host/tools/export_model.sh
# It makes its own Python venv in host/tools/.venv. Git ignores the venv and the model.
set -euo pipefail

TOOLS_DIR="$(cd "$(dirname "$0")" && pwd)"
MODELS_DIR="$TOOLS_DIR/../models"
VENV="$TOOLS_DIR/.venv"
PYTHON="${PYTHON:-python3.13}"

if [ ! -x "$VENV/bin/python" ]; then
  "$PYTHON" -m venv "$VENV"
fi
"$VENV/bin/python" -m pip install --quiet -r "$TOOLS_DIR/requirements.txt"

mkdir -p "$MODELS_DIR"
cd "$MODELS_DIR"  # the .pt and .onnx files land here
"$VENV/bin/python" "$TOOLS_DIR/export_model.py"
