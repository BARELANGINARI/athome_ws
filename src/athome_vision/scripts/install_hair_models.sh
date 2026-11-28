#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODEL_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)/models/receptionist"

SEG_MODEL="${MODEL_DIR}/segformer_face_parsing.onnx"
SEG_URL="https://huggingface.co/Flafa/hair-segmentation-models/resolve/main/segformer_face_parsing.onnx"

CLIP_MODEL="${MODEL_DIR}/clip_vision_hairstyle.onnx"
CLIP_URL="https://huggingface.co/Xenova/clip-vit-base-patch32/resolve/main/onnx/vision_model.onnx"

mkdir -p "${MODEL_DIR}"

download_file() {
  local url="$1"
  local target="$2"
  local name="$3"
  if [ -f "${target}" ] && [ -s "${target}" ]; then
    echo "[install_hair_models] ${name} already exists: ${target}"
    return 0
  fi
  echo "[install_hair_models] Downloading ${name}..."
  local tmp_file="${target}.tmp"
  if command -v curl >/dev/null 2>&1; then
    curl -fL --retry 3 -o "${tmp_file}" "${url}"
  elif command -v wget >/dev/null 2>&1; then
    wget -q --show-progress -O "${tmp_file}" "${url}"
  else
    echo "[install_hair_models] ERROR: Neither curl nor wget found." >&2
    return 1
  fi
  mv "${tmp_file}" "${target}"
  echo "[install_hair_models] Installed: ${target}"
}

download_file "${SEG_URL}" "${SEG_MODEL}" "segformer_face_parsing.onnx"
download_file "${CLIP_URL}" "${CLIP_MODEL}" "clip_vision_hairstyle.onnx"
