#!/usr/bin/env bash
# =============================================================================
# install_rsg_dependencies.sh
#
# Installs everything the RSG pipeline needs on an NVIDIA Jetson AGX Thor
# (JetPack 7, Ubuntu 24.04, Python 3.12) with ROS 2 Jazzy already installed:
#
#   apt      CUDA dev libraries, TensorRT + trtexec, build tools
#   venv     Python virtual environment used by the RSG nodes and servers
#   torch    PyTorch with CUDA, from the Jetson wheel index
#   python   requirements-rsg.txt (NumPy<2, transformers, chromadb, ...)
#   nanosam  torch2trt + NanoSAM (Python packages)
#   onnx     NanoSAM ONNX models (image encoder + mask decoder)
#   engines  TensorRT engines built on this device with trtexec
#   llama    llama.cpp built from source with CUDA (llama-server)
#   models   Qwen3.5-4B GGUF + vision projector (the evaluated VLM)
#   verify   checks every path that config/rsg_pipeline.yaml expects
#
# NOT installed here: ROS 2, rosdep/colcon, the workspace build itself, Docker,
# and the datasets (see docs/INSTALLATION.md).
#
# Usage:
#   ./install_rsg_dependencies.sh                 # all steps
#   ./install_rsg_dependencies.sh --dry-run       # print what would run
#   ./install_rsg_dependencies.sh --steps models,verify
#   ./install_rsg_dependencies.sh --skip apt,llama
#   ./install_rsg_dependencies.sh --extras        # also SAM ViT-B checkpoint + CLIP cache
#   ./install_rsg_dependencies.sh --force         # redo steps whose output already exists
#   ./install_rsg_dependencies.sh --any-platform  # run on a non-Thor machine anyway (unsupported)
#
# Every step is idempotent: existing outputs are detected and skipped.
#
# Environment overrides (defaults match src/rsg/config/rsg_pipeline.yaml):
#   RSG_VENV_PATH      ~/.venvs/rsg_thor        (also read by the launch files)
#   RSG_MODELS_DIR     ~/rsg_models             (the YAML hard-codes ~/rsg_models/...)
#   LLAMA_CPP_DIR      ~/llama.cpp              (the YAML expects ~/llama.cpp/build/bin/llama-server)
#   NANOSAM_DIR        ~/nanosam
#   TORCH_INDEX_URL    https://pypi.jetson-ai-lab.io/sbsa/cu130
#   TORCH_PIP_SPEC     "torch torchvision"
#   CUDA_ARCH          110 (Thor, Blackwell)
#   LLAMA_CPP_REF      e9fa0781f   (commit used for the Thor runtime results)
#   NANOSAM_REF        6536336     TORCH2TRT_REF  4e820ae
#   NANOSAM_ENCODER_ONNX / NANOSAM_DECODER_ONNX   use local ONNX files instead of downloading
# =============================================================================
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ALL_STEPS=(apt venv torch python nanosam onnx engines llama models verify)

VENV="${RSG_VENV_PATH:-$HOME/.venvs/rsg_thor}"
MODELS="${RSG_MODELS_DIR:-$HOME/rsg_models}"
LLAMA_DIR="${LLAMA_CPP_DIR:-$HOME/llama.cpp}"
NANOSAM_DIR="${NANOSAM_DIR:-$HOME/nanosam}"
LLAMA_REF="${LLAMA_CPP_REF:-e9fa0781f}"
NANOSAM_REF="${NANOSAM_REF:-6536336}"
TORCH2TRT_REF="${TORCH2TRT_REF:-4e820ae}"
TORCH_SPEC="${TORCH_PIP_SPEC:-torch torchvision}"

QWEN_REPO="unsloth/Qwen3.5-4B-GGUF"
QWEN_FILES=("Qwen3.5-4B-Q4_K_M.gguf" "mmproj-BF16.gguf")
NANOSAM_DOCKER_IMAGE="dustynv/nanosam:r36.2.0"
ENCODER_MD5="7ebbeda13ba8f32327599978b0d892ae"
DECODER_MD5="39b1885fcb4d281bf7c0f257ac4ea2e9"
SAM_VITB_URL="https://dl.fbaipublicfiles.com/segment_anything/sam_vit_b_01ec64.pth"

DRY_RUN=0; FORCE=0; EXTRAS=0; ANY_PLATFORM=0
STEPS=("${ALL_STEPS[@]}"); SKIP=()

# ----------------------------------------------------------------------------- helpers
c_info=$'\e[1;34m'; c_ok=$'\e[1;32m'; c_warn=$'\e[1;33m'; c_err=$'\e[1;31m'; c_off=$'\e[0m'
info() { printf '%s==>%s %s\n' "$c_info" "$c_off" "$*"; }
ok()   { if (( DRY_RUN )); then printf "%s ok%s (dry-run) %s\n" "$c_ok" "$c_off" "$*"; else printf "%s ok%s %s\n" "$c_ok" "$c_off" "$*"; fi; }
warn() { printf '%s !!%s %s\n' "$c_warn" "$c_off" "$*" >&2; }
die()  { printf '%sERR%s %s\n' "$c_err" "$c_off" "$*" >&2; exit 1; }

run() {   # run a command, or print it in --dry-run mode
  if (( DRY_RUN )); then printf '   [dry-run] %s\n' "$*"; else "$@"; fi
}
run_in() {   # run_in DIR cmd...
  local dir="$1"; shift
  if (( DRY_RUN )); then printf '   [dry-run] (cd %s) %s\n' "$dir" "$*"; else (cd "$dir" && "$@"); fi
}
SUDO=""; [[ $EUID -ne 0 ]] && SUDO="sudo"
PY="$VENV/bin/python3"
PIP=("$PY" -m pip)

usage() { sed -n '2,45p' "$0" | sed 's/^# \{0,1\}//'; exit 0; }

while [[ $# -gt 0 ]]; do
  case "$1" in
    --steps)   IFS=, read -r -a STEPS <<< "$2"; shift 2 ;;
    --skip)    IFS=, read -r -a SKIP  <<< "$2"; shift 2 ;;
    --dry-run) DRY_RUN=1; shift ;;
    --force)   FORCE=1; shift ;;
    --extras)  EXTRAS=1; shift ;;
    --any-platform) ANY_PLATFORM=1; shift ;;
    -h|--help) usage ;;
    *) die "Unknown argument: $1 (see --help)" ;;
  esac
done
for s in "${STEPS[@]}" "${SKIP[@]}"; do
  [[ " ${ALL_STEPS[*]} " == *" $s "* ]] || die "Unknown step '$s'. Valid: ${ALL_STEPS[*]}"
done
want() { local s="$1"; [[ " ${STEPS[*]} " == *" $s "* && " ${SKIP[*]} " != *" $s "* ]]; }

# ----------------------------------------------------------------------------- platform
detect_platform() {
  PLATFORM="unknown"; L4T_MAJOR=""
  if [[ -r /etc/nv_tegra_release ]]; then
    L4T_MAJOR="$(sed -n 's/^# R\([0-9]\+\).*/\1/p' /etc/nv_tegra_release | head -1)"
  fi
  # Jetson AGX Thor ships JetPack 7 = L4T R38 or newer.
  if [[ -n "$L4T_MAJOR" && "$L4T_MAJOR" -ge 38 ]]; then PLATFORM="thor"; fi
  if [[ "$PLATFORM" != thor ]]; then
    if (( ANY_PLATFORM )); then
      warn "Not a Jetson AGX Thor (L4T R${L4T_MAJOR:-none}). Continuing because of --any-platform; this is unsupported."
    else
      die "This script targets the Jetson AGX Thor (JetPack 7, L4T R38+); found L4T R${L4T_MAJOR:-none}.
     Use --any-platform to try anyway (for example with --dry-run)."
    fi
  fi
  : "${CUDA_ARCH:=110}"
  TORCH_INDEX="${TORCH_INDEX_URL:-https://pypi.jetson-ai-lab.io/sbsa/cu130}"

  CUDA_HOME="${CUDA_HOME:-/usr/local/cuda}"
  CUDA_VER=""
  if [[ -x "$CUDA_HOME/bin/nvcc" ]]; then
    CUDA_VER="$("$CUDA_HOME/bin/nvcc" --version | sed -n 's/.*release \([0-9]\+\.[0-9]\+\).*/\1/p')"
  elif [[ -r "$CUDA_HOME/version.json" ]]; then
    CUDA_VER="$(sed -n 's/.*"cuda"[^}]*"version" *: *"\([0-9]\+\.[0-9]\+\).*/\1/p' "$CUDA_HOME/version.json" | head -1)"
  fi
  export CUDA_HOME PATH="$CUDA_HOME/bin:$PATH"

  TRTEXEC="$(command -v trtexec || true)"
  [[ -z "$TRTEXEC" && -x /usr/src/tensorrt/bin/trtexec ]] && TRTEXEC=/usr/src/tensorrt/bin/trtexec

  info "Platform: $PLATFORM (L4T R${L4T_MAJOR:-?}), CUDA ${CUDA_VER:-not found}, CUDA arch $CUDA_ARCH"
  info "venv=$VENV  models=$MODELS  llama.cpp=$LLAMA_DIR  nanosam=$NANOSAM_DIR"
  if [[ -n "$CUDA_VER" && "${CUDA_VER%%.*}" -lt 13 ]]; then
    warn "CUDA $CUDA_VER found; the Thor setup uses CUDA 13.x (JetPack 7)."
  fi
  if [[ "$(python3 -c 'import sys;print("%d.%d"%sys.version_info[:2])')" != "3.12" ]]; then
    warn "System Python is not 3.12 (Ubuntu 24.04 / ROS 2 Jazzy); the venv must match the ROS Python."
  fi
  if [[ -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != jazzy ]]; then
    warn "ROS_DISTRO=$ROS_DISTRO; the Thor setup uses ROS 2 Jazzy."
  fi
  [[ "$MODELS" != "$HOME/rsg_models" ]] && warn "RSG_MODELS_DIR differs from ~/rsg_models: update the model paths in src/rsg/config/rsg_pipeline*.yaml."
  if [[ -z "${ROS_DISTRO:-}" ]]; then
    warn "ROS 2 is not sourced in this shell. That is fine for this script, but required to build/run the workspace."
  fi
  return 0
}

# ----------------------------------------------------------------------------- steps
step_apt() {
  info "[apt] CUDA dev libraries, TensorRT, build tools"
  local cv="${CUDA_VER/./-}"
  local pkgs=(git git-lfs cmake build-essential pkg-config ccache curl
              libcurl4-openssl-dev python3-venv python3-pip python3-dev)
  if [[ -n "$cv" ]]; then
    pkgs+=("cuda-libraries-dev-$cv" "cuda-cupti-$cv" "cuda-nvcc-$cv" "cuda-cudart-dev-$cv")
  else
    warn "CUDA not found under $CUDA_HOME; skipping CUDA dev packages (install JetPack's CUDA first)."
  fi
  pkgs+=(tensorrt libnvinfer-bin python3-libnvinfer python3-libnvinfer-dev)
  run $SUDO apt-get update
  local p
  for p in "${pkgs[@]}"; do
    if dpkg -s "$p" >/dev/null 2>&1; then continue; fi
    run $SUDO apt-get install -y --no-install-recommends "$p" || warn "apt package '$p' not available on this system (skipped)"
  done
  ok "apt packages"
}

step_venv() {
  info "[venv] $VENV"
  if [[ -x "$PY" && $FORCE -eq 0 ]]; then ok "venv exists"; return; fi
  run mkdir -p "$(dirname "$VENV")"
  # --system-site-packages: TensorRT's Python bindings come from apt (python3-libnvinfer),
  # and rclpy/cv_bridge come from the sourced ROS install.
  run python3 -m venv --system-site-packages "$VENV"
  run "${PIP[@]}" install --upgrade pip 'setuptools<80' wheel
  ok "venv created"
}

torch_has_cuda() {
  [[ -x "$PY" ]] && "$PY" -c 'import torch,sys; sys.exit(0 if torch.cuda.is_available() else 1)' >/dev/null 2>&1
}

register_venv_cuda_libs() {
  # Some Jetson torch wheels pull CUDA libraries (e.g. libcudss) as pip packages.
  # Make them visible to the dynamic linker system-wide.
  (( DRY_RUN )) && { printf '   [dry-run] register venv nvidia/*/lib dirs with ldconfig\n'; return; }
  local dirs
  dirs="$(find "$VENV"/lib/python3*/site-packages/nvidia -maxdepth 3 -type d -name lib 2>/dev/null || true)"
  [[ -z "$dirs" ]] && return
  echo "$dirs" | $SUDO tee /etc/ld.so.conf.d/zz-rsg-venv-nvidia.conf >/dev/null
  $SUDO ldconfig
  ok "registered venv CUDA libraries with ldconfig"
}

step_torch() {
  info "[torch] PyTorch with CUDA"
  if torch_has_cuda && [[ $FORCE -eq 0 ]]; then
    ok "torch already has CUDA: $("$PY" -c 'import torch;print(torch.__version__)')"; return
  fi
  if [[ -n "$TORCH_INDEX" ]]; then
    # shellcheck disable=SC2086
    run "${PIP[@]}" install --index-url "$TORCH_INDEX" $TORCH_SPEC
  else
    # shellcheck disable=SC2086
    run "${PIP[@]}" install $TORCH_SPEC
  fi
  register_venv_cuda_libs
  (( DRY_RUN )) && return
  if torch_has_cuda; then
    ok "torch $("$PY" -c 'import torch;print(torch.__version__, torch.version.cuda)') with CUDA"
  else
    die "torch was installed but torch.cuda.is_available() is False.
     The Jetson wheel index changes often. Find a CUDA build for your JetPack at
     https://pypi.jetson-ai-lab.io (Thor: sbsa/cu13x) or https://download.pytorch.org/whl/ (cu13x) and rerun with
       TORCH_INDEX_URL=<index> ./install_rsg_dependencies.sh --steps torch,python --force"
  fi
}

step_python() {
  info "[python] requirements-rsg.txt"
  run "${PIP[@]}" install -r "$REPO_DIR/requirements-rsg.txt"
  (( DRY_RUN )) && return
  "$PY" -c 'import numpy; assert int(numpy.__version__.split(".")[0]) < 2, numpy.__version__' \
    || die "NumPy >= 2 ended up in the venv; ROS cv_bridge needs NumPy 1.x. Run: $PY -m pip install 'numpy<2'"
  torch_has_cuda || warn "torch lost CUDA support after installing requirements (a package pulled a CPU build). Rerun --steps torch --force."
  ok "python packages"
}

step_nanosam() {
  info "[nanosam] torch2trt + NanoSAM"
  if [[ $FORCE -eq 0 ]] && "$PY" -c 'import torch2trt, nanosam.utils.predictor' >/dev/null 2>&1; then
    ok "torch2trt and nanosam importable"; return
  fi
  run "${PIP[@]}" install --no-build-isolation "git+https://github.com/NVIDIA-AI-IOT/torch2trt.git@${TORCH2TRT_REF}"
  if [[ ! -d "$NANOSAM_DIR/.git" ]]; then
    run git clone https://github.com/NVIDIA-AI-IOT/nanosam.git "$NANOSAM_DIR"
  fi
  run_in "$NANOSAM_DIR" git checkout "$NANOSAM_REF"
  run "${PIP[@]}" install --no-build-isolation -e "$NANOSAM_DIR"
  ok "nanosam installed"
}

md5_of() { md5sum "$1" | cut -d' ' -f1; }

docker_cmd() {
  if docker info >/dev/null 2>&1; then echo docker; elif command -v docker >/dev/null; then echo "$SUDO docker"; fi
}

step_onnx() {
  info "[onnx] NanoSAM ONNX models -> $MODELS/nanosam"
  local d="$MODELS/nanosam" enc="$MODELS/nanosam/resnet18_image_encoder.onnx" dec="$MODELS/nanosam/mobile_sam_mask_decoder.onnx"
  run mkdir -p "$d"
  [[ -n "${NANOSAM_ENCODER_ONNX:-}" ]] && run cp "$NANOSAM_ENCODER_ONNX" "$enc"
  [[ -n "${NANOSAM_DECODER_ONNX:-}" ]] && run cp "$NANOSAM_DECODER_ONNX" "$dec"

  if [[ $FORCE -eq 1 || ! -s "$enc" || ! -s "$dec" ]]; then
    # NanoSAM's own Google Drive links no longer work (see DEPENDENCIES.md 4d-i). The official
    # ONNX files are taken from NVIDIA's jetson-containers image; only the .onnx files are used.
    local dk; dk="$(docker_cmd || true)"
    if [[ -n "$dk" ]]; then
      run $dk pull "$NANOSAM_DOCKER_IMAGE"
      run $dk rm -f rsg_nanosam_tmp >/dev/null 2>&1 || true
      run $dk create --name rsg_nanosam_tmp "$NANOSAM_DOCKER_IMAGE"
      [[ $FORCE -eq 1 || ! -s "$enc" ]] && run $dk cp rsg_nanosam_tmp:/opt/nanosam/data/resnet18_image_encoder.onnx "$enc"
      [[ $FORCE -eq 1 || ! -s "$dec" ]] && run $dk cp rsg_nanosam_tmp:/opt/nanosam/data/mobile_sam_mask_decoder.onnx "$dec"
      run $dk rm rsg_nanosam_tmp
      run $SUDO chown "$(id -u):$(id -g)" "$enc" "$dec" || true
    else
      warn "Docker is not available."
      if [[ ! -s "$dec" ]]; then
        info "Exporting the mask decoder locally from nanosam/assets/mobile_sam.pt (bit-identical to the official file)"
        run_in "$NANOSAM_DIR" "$PY" -m nanosam.tools.export_sam_mask_decoder_onnx \
          --model-type=vit_t --checkpoint=assets/mobile_sam.pt --output="$dec"
      fi
      if [[ ! -s "$enc" ]] && (( ! DRY_RUN )); then
        die "The NanoSAM image encoder ONNX cannot be exported locally. Either install Docker and rerun
     '--steps onnx', or copy resnet18_image_encoder.onnx from another machine and run
       NANOSAM_ENCODER_ONNX=/path/to/resnet18_image_encoder.onnx ./install_rsg_dependencies.sh --steps onnx,engines"
      fi
    fi
  fi
  (( DRY_RUN )) && return
  [[ "$(md5_of "$enc")" == "$ENCODER_MD5" ]] && ok "encoder ONNX verified (md5)" || warn "encoder ONNX md5 differs from the verified file ($ENCODER_MD5)"
  [[ "$(md5_of "$dec")" == "$DECODER_MD5" ]] && ok "decoder ONNX verified (md5)" || warn "decoder ONNX md5 differs from the verified file ($DECODER_MD5)"
}

step_engines() {
  info "[engines] TensorRT engines (device-specific, never copy them between machines)"
  [[ -n "$TRTEXEC" ]] || { (( DRY_RUN )) && TRTEXEC=trtexec || die "trtexec not found (apt: libnvinfer-bin). Run --steps apt first."; }
  local d="$MODELS/nanosam"
  if [[ $FORCE -eq 1 || ! -s "$d/mobile_sam_mask_decoder.engine" ]]; then
    run "$TRTEXEC" --onnx="$d/mobile_sam_mask_decoder.onnx" --saveEngine="$d/mobile_sam_mask_decoder.engine" \
      --minShapes=point_coords:1x1x2,point_labels:1x1 \
      --optShapes=point_coords:1x1x2,point_labels:1x1 \
      --maxShapes=point_coords:1x10x2,point_labels:1x10
  else ok "decoder engine exists"; fi
  if [[ $FORCE -eq 1 || ! -s "$d/resnet18_image_encoder.engine" ]]; then
    run "$TRTEXEC" --onnx="$d/resnet18_image_encoder.onnx" --saveEngine="$d/resnet18_image_encoder.engine" --fp16
  else ok "encoder engine exists"; fi
}

step_llama() {
  info "[llama] llama.cpp @ $LLAMA_REF with CUDA (arch $CUDA_ARCH)"
  local bin="$LLAMA_DIR/build/bin/llama-server"
  if [[ -x "$bin" && $FORCE -eq 0 ]]; then ok "llama-server exists: $bin"; return; fi
  if [[ ! -d "$LLAMA_DIR/.git" ]]; then
    run git clone https://github.com/ggml-org/llama.cpp.git "$LLAMA_DIR"
  fi
  run_in "$LLAMA_DIR" git fetch --all --tags
  run_in "$LLAMA_DIR" git checkout "$LLAMA_REF"
  run_in "$LLAMA_DIR" cmake -B build -DCMAKE_BUILD_TYPE=Release -DGGML_CUDA=ON \
    "-DCMAKE_CUDA_ARCHITECTURES=$CUDA_ARCH" -DLLAMA_CURL=ON -DLLAMA_BUILD_SERVER=ON
  run_in "$LLAMA_DIR" cmake --build build -j "$(nproc)" --target llama-server
  ok "llama-server built"
}

step_models() {
  info "[models] $QWEN_REPO -> $MODELS/qwen3_5_4b"
  local d="$MODELS/qwen3_5_4b" f need=0
  run mkdir -p "$d"
  for f in "${QWEN_FILES[@]}"; do [[ -s "$d/$f" && $FORCE -eq 0 ]] || need=1; done
  if (( need )); then
    run "$PY" - "$QWEN_REPO" "$d" "${QWEN_FILES[@]}" <<'PYEOF'
import sys
from huggingface_hub import hf_hub_download
repo, dest, *files = sys.argv[1:]
for name in files:
    path = hf_hub_download(repo_id=repo, filename=name, local_dir=dest)
    print("downloaded", path)
PYEOF
  else ok "Qwen3.5-4B files present"; fi

  if (( EXTRAS )); then
    info "[models] extras: SAM ViT-B checkpoint (backend: real) and CLIP cache (RAP)"
    run mkdir -p "$MODELS/sam"
    [[ -s "$MODELS/sam/sam_vit_b_01ec64.pth" ]] || run curl -L -o "$MODELS/sam/sam_vit_b_01ec64.pth" "$SAM_VITB_URL"
    run "$PY" -c 'from transformers import CLIPModel, CLIPProcessor as P; m="openai/clip-vit-base-patch32"; CLIPModel.from_pretrained(m, use_safetensors=True); P.from_pretrained(m); print("CLIP cached")'
  fi
}

step_verify() {
  info "[verify] paths and imports expected by src/rsg/config/rsg_pipeline.yaml"
  (( DRY_RUN )) && { printf '   [dry-run] verification skipped\n'; return; }
  local fail=0
  "$PY" - "$REPO_DIR/src/rsg/config/rsg_pipeline.yaml" <<'PYEOF' || fail=1
import os, sys, yaml
cfg = yaml.safe_load(open(sys.argv[1]))
p1 = cfg["phase1"]; vlm = p1["vlm"]
prof = vlm["profiles"][vlm["active_profile"]]
srv = prof.get("server", {})
checks = {
    "NanoSAM image encoder engine": p1["sam"]["nanosam"]["image_encoder_engine"],
    "NanoSAM mask decoder engine":  p1["sam"]["nanosam"]["mask_decoder_engine"],
    "llama-server binary":          srv.get("binary", ""),
    f"VLM model ({vlm['active_profile']})": srv.get("model_path", ""),
    "VLM vision projector":         srv.get("mmproj_path", ""),
}
bad = 0
for name, path in checks.items():
    full = os.path.expanduser(path or "")
    good = bool(path) and os.path.exists(full)
    bad += not good
    print(f"  {'OK     ' if good else 'MISSING'}  {name}: {full}")
mods = {"torch (CUDA)": "import torch; assert torch.cuda.is_available()",
        "numpy < 2": "import numpy; assert int(numpy.__version__.split('.')[0]) < 2",
        "nanosam": "import nanosam.utils.predictor", "torch2trt": "import torch2trt",
        "tensorrt": "import tensorrt", "transformers": "import transformers",
        "chromadb": "import chromadb", "cv2": "import cv2", "openpyxl": "import openpyxl"}
for name, code in mods.items():
    try:
        exec(code); print(f"  OK       import {name}")
    except Exception as exc:
        bad += 1; print(f"  MISSING  import {name}: {type(exc).__name__}: {exc}")
sys.exit(1 if bad else 0)
PYEOF
  [[ -x "$VENV/bin/chroma" ]] && echo "  OK       chroma CLI ($VENV/bin/chroma)" || { echo "  MISSING  chroma CLI"; fail=1; }
  if [[ -x "$LLAMA_DIR/build/bin/llama-server" ]]; then
    "$PY" "$REPO_DIR/src/rsg/scripts/rsg_vlm_server" --config "$REPO_DIR/src/rsg/config/rsg_pipeline.yaml" --dry-run \
      | sed 's/^/  /' || fail=1
  fi
  if (( fail )); then warn "Some prerequisites are missing (see above)."; return 1; fi
  ok "all prerequisites present"
}

# ----------------------------------------------------------------------------- main
detect_platform
(( DRY_RUN )) && info "DRY RUN: nothing will be changed"
VERIFY_FAILED=0
for s in "${ALL_STEPS[@]}"; do
  if want "$s"; then
    if [[ "$s" == verify ]]; then step_verify || VERIFY_FAILED=1; else "step_$s"; fi
  fi
done
(( VERIFY_FAILED )) && warn "Verification found missing items; rerun the corresponding steps (see --help)."

cat <<EOF

${c_ok}Done.${c_off} Next:
  1. Build the workspace:   source /opt/ros/jazzy/setup.bash
                            rosdep install --from-paths src --ignore-src -y --skip-keys ament_python
                            colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
  2. Get a dataset bag (docs/INSTALLATION.md), then:
                            ros2 launch rsg rsg_all.launch.py start_risk_vlm:=false start_chroma:=false
EOF
