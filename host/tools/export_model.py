"""Exports YOLO26n to ONNX. Run it through export_model.sh."""

import sys

import onnx
from ultralytics import YOLO

MODEL = "yolo26n"
SIZE = 640

# nms=False picks YOLO26's NMS-free head. Each output row is one final box:
# x1, y1, x2, y2, score, class, in pixels of the 640 x 640 input.
path = YOLO(f"{MODEL}.pt").export(
    format="onnx", imgsz=SIZE, dynamic=False, simplify=True, nms=False
)

output = onnx.load(path).graph.output[0]
shape = [d.dim_value for d in output.type.tensor_type.shape.dim]
print(f"Wrote {path}, output shape {shape}")
if len(shape) != 3 or shape[2] != 6:
    sys.exit("Expected 6 values per box. This is not the NMS-free model.")
