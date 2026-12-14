# Risk-Annotated Spatial Scene Graph for Dynamic Risk Assessment in Autonomous Systems

This repository holds the implementation of the master's thesis *Risk-Annotated Spatial Scene Graph for Dynamic Risk Assessment in Autonomous Systems* (Fabin Fizel Sha, Institute of Industrial Automation and Software Engineering, University of Stuttgart, 2026). In the code, the system is called **RSG** (Risk Scene Graph).

RSG builds a **3D spatial scene graph from RGB-D data** and runs onboard on an **NVIDIA Jetson AGX Thor**. Every object in the graph carries a semantic label, a mobility class (static or dynamic) with confidences, and a presence likelihood: the information a downstream risk assessment needs.

## How it works

```text
RGB-D + odometry ──► Preprocessor ──► Phase 1 ─────────────────► Hydra ──► Scene graph fuser ──► fused scene graph
                     (sync, pose)     NanoSAM segmentation,      (3D map,    (labels, mobility,     (RViz + JSON)
                                      3D tracking, slot IDs      objects,     presence, relations)
                                         │                       places,         ▲
                                         └─► VLM labelling ──────rooms)──────────┘
                                             (asynchronous)
```

1. **Preprocessor** synchronises RGB, depth and odometry into one frame with a camera pose.
2. **Phase 1** segments each frame with NanoSAM, tracks every object in 3D, and gives each object a fixed ID (slot) that Hydra maps.
3. **Hydra** builds the 3D scene graph: mesh, objects, places and rooms.
4. A **vision-language model** (Qwen3.5-4B via llama.cpp) labels each object once, asynchronously, from its best view.
5. The **scene graph fuser** joins Hydra's graph with the labels, mobility and presence, and adds relations between objects.

The map can also be saved and continued in a later run.

## Documentation

| Document | Contents |
|---|---|
| [docs/INSTALLATION.md](docs/INSTALLATION.md) | Prerequisites, the install script, building the workspace |
| [docs/HOW_TO_USE.md](docs/HOW_TO_USE.md) | Running the pipeline, outputs, and how to change parts of it: SAM model, VLM, prompts, RAP, risk VLM, new datasets, new annotations |
| [docs/CONFIGURATION.md](docs/CONFIGURATION.md) | The important configuration parameters |
| [docs/SCENE_GRAPH_OUTPUT.md](docs/SCENE_GRAPH_OUTPUT.md) | **The result:** saving the fused scene graph as a JSON file, its format, and examples for using it |
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | Design decisions and a code map: which file implements what, topics between the nodes |
| [docs/HYDRA_MODIFICATIONS.md](docs/HYDRA_MODIFICATIONS.md) | What was changed in the vendored Hydra, and why |
| [docs/MAP_PERSISTENCE.md](docs/MAP_PERSISTENCE.md) | Saving the map and resuming a session |
| [memory/README.md](memory/README.md) | Data that persists between runs |

## Reading order

**First time**, in this order:

1. This README: what the system does.
2. [INSTALLATION.md](docs/INSTALLATION.md): set up the Thor and build.
3. [HOW_TO_USE.md §0–2](docs/HOW_TO_USE.md#0-ground-rules-what-needs-a-rebuild): run the pipeline, what needs a rebuild after a change, where the models are.
4. [SCENE_GRAPH_OUTPUT.md](docs/SCENE_GRAPH_OUTPUT.md): the result and how to save it.
5. [ARCHITECTURE.md §1](docs/ARCHITECTURE.md#1-system-overview): how the parts fit together. Read at least the design decisions, especially the slot IDs that connect Phase 1, Hydra and the fuser.
6. [CONFIGURATION.md §1–2](docs/CONFIGURATION.md#1-which-file-does-what) and [§10](docs/CONFIGURATION.md#10-values-that-must-agree-across-files): where settings live, and which values must agree across files.

**Then by task.** Each row lists what to read, in order, and what you will change:

| I want to … | Read | You change |
|---|---|---|
| use a **new VLM** served by llama.cpp (GGUF) | [HOW_TO_USE §4.1](docs/HOW_TO_USE.md#41-another-gguf-model-served-by-llamacpp-no-code-changes), [CONFIGURATION §7](docs/CONFIGURATION.md#7-object-vlm-phase1vlm) | config only: a new profile in `rsg_pipeline.yaml` |
| use a VLM on **another server** (vLLM, Ollama, remote, cloud API) | [HOW_TO_USE §4.2](docs/HOW_TO_USE.md#42-another-inference-server-vllm-ollama-tensorrt-llm-a-remote-gpu-a-cloud-api) | config or environment variables |
| use a VLM that is **not OpenAI-compatible** | [HOW_TO_USE §4.3](docs/HOW_TO_USE.md#43-a-model-that-is-not-openai-compatible), [ARCHITECTURE §2.3](docs/ARCHITECTURE.md#23-phase-1-nodesphase1py-nodesphase1_pipeline-nodessupportphase1) | `backends.py` |
| **change the prompt** | [HOW_TO_USE §5.1–5.2](docs/HOW_TO_USE.md#51-object-labelling-prompt) | `phase1.vlm.prompt`; `vlm_result.py` only if the output fields change |
| use **new NanoSAM engines** | [HOW_TO_USE §3.1](docs/HOW_TO_USE.md#31-same-nanosam-different-engines), [CONFIGURATION §4](docs/CONFIGURATION.md#4-segmentation-phase1sam) | config only |
| use the **original SAM** (ViT-H/L/B) | [HOW_TO_USE §3.2](docs/HOW_TO_USE.md#32-original-sam-vit-hlb-through-segment_anything) | config only |
| use a **new segmentation model** (SAM 2, FastSAM, …) | [HOW_TO_USE §3.3](docs/HOW_TO_USE.md#33-a-completely-new-segmentation-model-eg-sam-2-efficientsam-fastsam-a-detector--sam), [CONFIGURATION §4–5](docs/CONFIGURATION.md#4-segmentation-phase1sam) | `backends.py` (`CustomSegBackend`), config |
| enable or change **retrieval (RAP)** | [HOW_TO_USE §6](docs/HOW_TO_USE.md#6-enabling-and-changing-rap-retrieval), [CONFIGURATION §8](docs/CONFIGURATION.md#8-rap-and-risk-vlm-both-disabled-in-the-evaluated-setup) | config; `backends.py` for a new retrieval backend |
| enable the **risk VLM** or change its prompt | [HOW_TO_USE §7](docs/HOW_TO_USE.md#7-enabling-the-risk-assessment-vlm), [§5.3](docs/HOW_TO_USE.md#53-risk-assessment-prompt) | config |
| run on a **new dataset or sensor** | [HOW_TO_USE §8](docs/HOW_TO_USE.md#8-adding-a-new-dataset-or-sensor), [CONFIGURATION §3](docs/CONFIGURATION.md#3-input-preprocessor-preprocessing) and [§10](docs/CONFIGURATION.md#10-values-that-must-agree-across-files) | new config files, no code |
| use the **scene graph in another program** | [SCENE_GRAPH_OUTPUT.md](docs/SCENE_GRAPH_OUTPUT.md) | nothing in this repo |
| add a **new per-object annotation** or **relation** | [HOW_TO_USE §9.2–9.3](docs/HOW_TO_USE.md#92-adding-a-new-per-object-annotation-eg-affordance-material-a-second-risk-model), [ARCHITECTURE §2.4](docs/ARCHITECTURE.md#24-scene-graph-fuser-nodesfuserhppcpp) | Phase 1 dispatch stage, fuser C++ |
| **tune tracking** | [HOW_TO_USE §10](docs/HOW_TO_USE.md#10-tuning-object-tracking), [CONFIGURATION §5](docs/CONFIGURATION.md#5-object-tracking-phase1persistent_tracking) | config |
| **save and resume** the map | [MAP_PERSISTENCE.md](docs/MAP_PERSISTENCE.md) | one config switch |
| understand or change **Hydra** | [HYDRA_MODIFICATIONS.md](docs/HYDRA_MODIFICATIONS.md) | `src/hydra`, `src/hydra_ros` |
| fix something that **does not work** | [HOW_TO_USE §13](docs/HOW_TO_USE.md#13-troubleshooting) | n/a |

## Quick start

```bash
# 1. Install dependencies and models (Jetson AGX Thor, ROS 2 Jazzy already installed)
./install_rsg_dependencies.sh

# 2. Build
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y --skip-keys ament_python
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source install/setup.bash

# 3. Run (two terminals): the full stack, then the uHumans2 bag
ros2 launch rsg rsg_all.launch.py start_risk_vlm:=false start_chroma:=false
ros2 run rsg rsg_play_uhumans2
```

Details: [INSTALLATION.md](docs/INSTALLATION.md) and [HOW_TO_USE.md](docs/HOW_TO_USE.md).

## Evaluated configuration

| Component | Setting |
|---|---|
| Segmentation | NanoSAM (TensorRT) |
| Object VLM | Qwen3.5-4B (Q4_K_M GGUF) via llama.cpp |
| Retrieval (RAP), risk VLM, map saving | implemented, switched off for the reported runs |
| Datasets | uHumans2 office (simulation), OpenLoRIS office (real sensor) |
| Hardware | Jetson AGX Thor: JetPack 7, CUDA 13.2, Ubuntu 24.04, ROS 2 Jazzy |

## Repository layout

| Path | Contents |
|---|---|
| `src/rsg/` | The project package: three ROS 2 nodes, configs, launch files ([ARCHITECTURE.md](docs/ARCHITECTURE.md)) |
| `src/hydra/`, `src/hydra_ros/` | Hydra, modified for this project ([HYDRA_MODIFICATIONS.md](docs/HYDRA_MODIFICATIONS.md)) |
| `src/` (other) | Hydra's dependencies (unmodified or with small fixes) and two legacy packages |
| `docs/` | Documentation listed above |
| `memory/` | Saved state between runs (not in git) |
| `debug/`, `experiments/` | Experiment scripts, reports and results |
| `ias_latex_template/` | Thesis report (LaTeX) |
| `install_rsg_dependencies.sh`, `requirements-rsg.txt` | Installation |
