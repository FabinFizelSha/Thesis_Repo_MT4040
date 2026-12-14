# Installation

Target platform: **NVIDIA Jetson AGX Thor** (JetPack 7, Ubuntu 24.04, ROS 2 Jazzy). Back to the [README](../README.md).

## 1. Assumed to be installed already

The following are **not** covered by the install script:

| Requirement | Notes |
|---|---|
| NVIDIA Jetson AGX Thor | JetPack 7 (L4T R38+; tested on R39 with CUDA 13.2 and TensorRT 10.16), Ubuntu 24.04, Python 3.12. JetPack provides CUDA and TensorRT. |
| ROS 2 Jazzy | `ros-jazzy-desktop` with `rosdep` and `colcon` |
| Docker | Optional. Used only to extract the NanoSAM ONNX files, see below. |
| Free resources | About 15 GB of disk (models, llama.cpp build, venv, workspace build). The evaluated VLM needs at least 8 GB of RAM. |

## 2. Pipeline-specific requirements

| Component | What is needed | Where it ends up | Needed for |
|---|---|---|---|
| Python venv | `python3 -m venv --system-site-packages`, packages from [`requirements-rsg.txt`](../requirements-rsg.txt). **NumPy must stay < 2** (ROS `cv_bridge` ABI). | `~/.venvs/rsg_thor` (`RSG_VENV_PATH`) | all RSG nodes and servers |
| PyTorch with CUDA | Jetson wheel from `pypi.jetson-ai-lab.io/sbsa/cu130`. The PyPI aarch64 wheel is CPU-only. | venv | NanoSAM, CLIP |
| TensorRT + `trtexec` | apt `tensorrt`, `libnvinfer-bin`, `python3-libnvinfer` | system | NanoSAM |
| NanoSAM + torch2trt | Git installs (NVIDIA-AI-IOT) | `~/nanosam`, venv | segmentation |
| NanoSAM ONNX models | `resnet18_image_encoder.onnx`, `mobile_sam_mask_decoder.onnx`. NanoSAM's own download links are dead, so they are taken from the `dustynv/nanosam:r36.2.0` image (Docker). The decoder can also be exported locally. | `~/rsg_models/nanosam/` | segmentation |
| NanoSAM TensorRT engines | Built **on the target device** from the ONNX files with `trtexec` (engines are not portable) | `~/rsg_models/nanosam/*.engine` | segmentation |
| llama.cpp | Built from source with CUDA (`-DGGML_CUDA=ON`, CUDA architecture 110), commit `e9fa0781f` | `~/llama.cpp/build/bin/llama-server` | VLM server(s) |
| Object VLM | Qwen3.5-4B, `Qwen3.5-4B-Q4_K_M.gguf` + `mmproj-BF16.gguf` from Hugging Face `unsloth/Qwen3.5-4B-GGUF` (≈ 3.4 GB) | `~/rsg_models/qwen3_5_4b/` | labelling (and the risk VLM, which uses the same files) |
| ChromaDB + CLIP | `chromadb` (venv, provides the `chroma` server) and `openai/clip-vit-base-patch32` (downloaded on first use) | venv, Hugging Face cache | RAP only (disabled in the evaluated configuration) |
| SAM ViT-B checkpoint | `sam_vit_b_01ec64.pth` | `~/rsg_models/sam/` | only `phase1.sam.backend: real` |
| Hydra's C++ dependencies | GTSAM, nlohmann-json, CLI11, ZeroMQ, glog: installed by `rosdep` | system | workspace build |
| Datasets | uHumans2 office scene (TESSE simulation) and OpenLoRIS-Scene `office1`, as **ROS 2 bags**. ROS 1 bags can be converted with `rosbags-convert` (installed in the venv). | anywhere; set `RSG_UHUMANS2_BAG` / `RSG_OPENLORIS_BAG` | running the pipeline |

The model paths above are the ones written in `src/rsg/config/rsg_pipeline.yaml`. If you store models elsewhere, change the paths there as well.

## 3. Automated installation

[`install_rsg_dependencies.sh`](../install_rsg_dependencies.sh) installs everything in Section 2 except the datasets. It checks that it is running on a Jetson AGX Thor (JetPack 7) and stops otherwise. Each step skips work that is already done, so the script can safely be run again.

```bash
./install_rsg_dependencies.sh --dry-run          # show what would be done
./install_rsg_dependencies.sh                    # run all steps
./install_rsg_dependencies.sh --extras           # also SAM ViT-B checkpoint + CLIP cache (RAP / real SAM)
./install_rsg_dependencies.sh --steps verify     # only check that everything is in place
./install_rsg_dependencies.sh --steps models --force   # redo one step
```

Steps, in order: `apt`, `venv`, `torch`, `python`, `nanosam`, `onnx`, `engines`, `llama`, `models`, `verify`. Use `--steps` / `--skip` to select them, and `--help` for the environment variables that override paths, the PyTorch index and the pinned commits. The `verify` step checks every model and binary path that `rsg_pipeline.yaml` expects, the required Python imports, and the VLM server command.

Notes:

- The Jetson PyTorch index changes often. If the `torch` step reports that CUDA is not available, find a matching wheel on `pypi.jetson-ai-lab.io` and rerun with `TORCH_INDEX_URL=<index> ./install_rsg_dependencies.sh --steps torch,python --force`.
- The script uses `sudo` for apt and `ldconfig` only.

## 4. Build the workspace

After the install script, build the whole workspace (about 26 packages):

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y --skip-keys ament_python
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source install/setup.bash
```

Then continue with [HOW_TO_USE.md](HOW_TO_USE.md) to run the pipeline.
