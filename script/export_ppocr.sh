#!/usr/bin/env bash
# Download the PaddleOCR PP-OCRv6 text detection and recognition models and convert them to
# OpenVINO IR for the TextRecognition (OCR) pipelines.
#
# Usage:
#   export_ppocr.sh                               # tier small, FP16
#   export_ppocr.sh --tier tiny --precision FP32  # tier: tiny small medium, precision: FP32 FP16
#
# The official ONNX models are downloaded from fixed revisions of the PaddlePaddle Hugging Face
# repositories and converted in a Python virtual environment with the openvino package. Target
# directory as for download_models.sh: $OPENVINO_TOOLKIT_DIR, else $XDG_DATA_HOME/openvino_toolkit
# (default ~/.local/share/openvino_toolkit). Models land in
# <target>/models/ppocr/PP-OCRv6_<tier>/<precision>/ as PP-OCRv6_<tier>_det.{xml,bin},
# PP-OCRv6_<tier>_rec.{xml,bin} and the character list PP-OCRv6_<tier>_rec.labels.
#
# The PP-OCRv6 models are provided by PaddlePaddle under Apache-2.0. This script downloads them;
# they are not part of this repository.
set -euo pipefail

if [[ "$EUID" -eq 0 && -z "${OPENVINO_TOOLKIT_DIR:-}" ]]; then
  echo "Run as your user, not root: root would write to /root/.local (or set OPENVINO_TOOLKIT_DIR)" >&2
  exit 2
fi

# Keep the Python packages of a sourced ROS environment out of the virtual environment.
unset PYTHONPATH

OPENVINO_VERSION="${OPENVINO_VERSION:-2026.5.0}"
#Houston! OpenVINO 2026.5 needs Python 3.11 or newer; the python3 of Ubuntu 26.04 is 3.14.
PYTHON=python3
TOOLKIT_DIR="${OPENVINO_TOOLKIT_DIR:-${XDG_DATA_HOME:-$HOME/.local/share}/openvino_toolkit}"
VENV_DIR="$TOOLKIT_DIR/venv/ppocr"
WORK_DIR="$TOOLKIT_DIR/cache/ppocr"

declare -A REVISION=(
  [tiny_det]=2ba1506c0380b8f0b03dd142459aac66d4421f6c
  [tiny_rec]=2612ab37152ae0a677521bae4e1e3d4fb4cf7c30
  [small_det]=28fe5895c24fd108c19eb3e8479f4ab385fbfc62
  [small_rec]=b8f84f0b80c529de40b4fbb3544b84fa7233a513
  [medium_det]=61323801669c338b7891481ec7bac61ce31b576a
  [medium_rec]=50c7eacafc52fa7bcf4194e8cd08e46f8558504b
)

tier=small
precision=FP16

while [[ $# -gt 0 ]]; do
  case "$1" in
    --tier)
      tier="${2:?--tier needs a value}"
      shift 2
      ;;
    --precision)
      precision="${2:?--precision needs a value}"
      shift 2
      ;;
    -h | --help)
      sed -n '2,/^set -euo pipefail$/p' "$0" | sed '$d; s/^# \{0,1\}//'
      exit 0
      ;;
    *)
      echo "Unknown argument: $1 (see --help)" >&2
      exit 2
      ;;
  esac
done

if [[ ! "$tier" =~ ^(tiny|small|medium)$ ]]; then
  echo "Unknown tier: $tier (valid: tiny small medium)" >&2
  exit 2
fi
if [[ ! "$precision" =~ ^FP(32|16)$ ]]; then
  echo "Unknown precision: $precision (valid: FP32 FP16)" >&2
  exit 2
fi

NAME="PP-OCRv6_$tier"
OUT_DIR="$TOOLKIT_DIR/models/ppocr/$NAME/$precision"

if [[ -s "$OUT_DIR/${NAME}_det.xml" && -s "$OUT_DIR/${NAME}_rec.xml" && -s "$OUT_DIR/${NAME}_rec.labels" ]]; then
  echo "$NAME/$precision is already converted"
  exit 0
fi

if [[ ! -x "$VENV_DIR/bin/python" ]] || ! "$VENV_DIR/bin/python" -c "import openvino, yaml" 2>/dev/null; then
  echo "Creating the Python environment in $VENV_DIR"
  "$PYTHON" -m venv --clear "$VENV_DIR"
  "$VENV_DIR/bin/pip" install --quiet --upgrade pip
  "$VENV_DIR/bin/pip" install --quiet "openvino==$OPENVINO_VERSION" pyyaml
fi

mkdir -p "$WORK_DIR" "$OUT_DIR"

echo "[1/2] Downloading $NAME ONNX models..."
for part in det rec; do
  dir="$WORK_DIR/${NAME}_$part/${REVISION[${tier}_$part]}"
  mkdir -p "$dir"
  for file in inference.onnx inference.yml; do
    if [[ ! -s "$dir/$file" ]]; then
      # curl, not wget: curl is a dependency of the openvino_node package and of the Docker image.
      curl -fsSL --retry 3 -o "$dir/$file.part" \
        "https://huggingface.co/PaddlePaddle/${NAME}_${part}_onnx/resolve/${REVISION[${tier}_$part]}/$file"
      mv "$dir/$file.part" "$dir/$file"
    fi
  done
done

echo "[2/2] Converting to OpenVINO IR ($precision)..."
"$VENV_DIR/bin/python" - "$WORK_DIR" "$OUT_DIR" "$NAME" "$precision" \
  "${REVISION[${tier}_det]}" "${REVISION[${tier}_rec]}" <<'EOF'
import sys
import yaml
import openvino as ov

work_dir, out_dir, name, precision, det_rev, rec_rev = sys.argv[1:]
compress = precision == "FP16"
for part, rev in (("det", det_rev), ("rec", rec_rev)):
    src = f"{work_dir}/{name}_{part}/{rev}"
    model = ov.convert_model(f"{src}/inference.onnx")
    ov.save_model(model, f"{out_dir}/{name}_{part}.xml", compress_to_fp16=compress)
    if part == "rec":
        with open(f"{src}/inference.yml", encoding="utf-8") as f:
            chars = yaml.safe_load(f)["PostProcess"]["character_dict"]
        with open(f"{out_dir}/{name}_rec.labels", "w", encoding="utf-8") as f:
            f.write("".join(f"{c}\n" for c in chars))
EOF

echo "Conversion complete!"
echo "Text detection:   $OUT_DIR/${NAME}_det.xml"
echo "Text recognition: $OUT_DIR/${NAME}_rec.xml"
echo "Characters:       $OUT_DIR/${NAME}_rec.labels"
