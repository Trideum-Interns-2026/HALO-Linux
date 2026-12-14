#!/bin/bash
# Builds the TensorRT engine Triton serves, ON THE SPARK. Run from any
# directory; output lands in infra/triton/model_repository/yolo_person/1/.
#
# Two steps, each in a container so nothing has to be installed on the host:
#   1. $MODEL .pt (default yolo26x, downloaded by Ultralytics) → ONNX, using the
#      Ultralytics already baked into the project's dev image. The export must
#      keep the classic head output [84, 8400] that config.pbtxt and Perception's
#      decoder expect, so the end-to-end (NMS-free, [300, 6]) branch is switched
#      off and the shape is checked before the engine is built.
#   2. ONNX → TensorRT plan with trtexec from NVIDIA's TensorRT container of
#      the SAME release as the Triton server, so the plan is built by exactly
#      the TensorRT version that will load it.
#
# Why not `YOLO(...).export(format='engine')`? Ultralytics writes its own
# metadata header in front of the serialized engine, which Triton's
# tensorrt backend can't deserialize, and it would build with whatever
# TensorRT pip resolved rather than Triton's. This still builds on the Spark
# itself — a .plan from any other GPU/driver/TRT combination is not portable.
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
# `|| true`: with no .env the grep fails, and pipefail + errexit would end the script here silently.
TRITON_TAG="${TRITON_TAG:-$(grep -h '^TRITON_TAG=' "$HERE/.env" 2>/dev/null | cut -d= -f2 || true)}"
TRITON_TAG="${TRITON_TAG:-25.09}"
# Any developer's base image works — it only needs Ultralytics + the weights.
BASE_IMAGE="${BASE_IMAGE:-$(docker images --format '{{.Repository}}:{{.Tag}}' | grep -m1 '^halo-base:' || true)}"
OUT="$HERE/model_repository/yolo_person/1"
WORK="$HERE/.build"
IMGSZ=640
MODEL="${MODEL:-yolo26x}"

if [ -z "$BASE_IMAGE" ]; then
    echo "error: no halo-base:<dev> image found - open the repo in a Spark dev container once first (or set BASE_IMAGE)" >&2
    exit 1
fi

mkdir -p "$OUT" "$WORK"

echo "==> [1/2] ${MODEL}.pt -> ONNX  (in $BASE_IMAGE)"
docker run --rm -i -v "$WORK:/out" "$BASE_IMAGE" python3 - <<EOF
import subprocess, sys
subprocess.run(
    [sys.executable, "-m", "pip", "install", "--no-cache-dir", "--break-system-packages",
     "numpy<2", "onnx>=1.12.0,<2.0.0", "onnxruntime", "onnxslim>=0.1.82"],
    check=True,
)
from ultralytics import YOLO
import onnx, shutil
model = YOLO('${MODEL}.pt')
model.model.end2end = False   # classic [84, 8400] output, see the header
path = model.export(format='onnx', imgsz=$IMGSZ, dynamic=True, simplify=True, opset=17)
# With dynamic=True the 8400 axis is symbolic in the ONNX file and reads as 0, so only the 84
# rows (4 box values + 80 classes) are checked; the end-to-end head would give [300, 6].
shape = [d.dim_value for d in onnx.load(path).graph.output[0].type.tensor_type.shape.dim][1:]
if len(shape) != 2 or shape[0] != 84 or shape[1] not in (0, 8400):
    sys.exit(f'${MODEL}: export output is {shape}, not [84, 8400]; config.pbtxt would not match')
shutil.copy(path, '/out/${MODEL}.onnx')
print('wrote', path)
EOF

echo "==> [2/2] ONNX -> TensorRT plan  (nvcr.io/nvidia/tensorrt:${TRITON_TAG}-py3, fp16)"
docker run --rm --device nvidia.com/gpu=all \
    -v "$WORK:/work" -v "$OUT:/out" \
    "nvcr.io/nvidia/tensorrt:${TRITON_TAG}-py3" \
        trtexec --onnx=/work/${MODEL}.onnx --saveEngine=/out/model.plan --fp16 \
        --minShapes=images:1x3x${IMGSZ}x${IMGSZ} \
        --optShapes=images:4x3x${IMGSZ}x${IMGSZ} \
        --maxShapes=images:8x3x${IMGSZ}x${IMGSZ} \
        --skipInference

echo
echo "engine written to $OUT/model.plan"
echo "next: (cd $HERE && docker compose up -d && docker compose logs -f)"
