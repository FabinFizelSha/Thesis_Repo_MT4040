# How to use and extend the RSG pipeline

This guide covers running the pipeline and changing it one part at a time. Each section says which files to edit, what the code expects from them, and how to check the result. It assumes you have read the [README](../README.md) and installed the dependencies ([INSTALLATION.md](INSTALLATION.md)). The most important configuration parameters are explained in [`CONFIGURATION.md`](CONFIGURATION.md).

**Contents**

0. [Ground rules: what needs a rebuild](#0-ground-rules-what-needs-a-rebuild)
1. [Running the pipeline](#1-running-the-pipeline)
2. [Model files and servers](#2-model-files-and-servers)
3. [Using a different segmentation (SAM) model](#3-using-a-different-segmentation-sam-model)
4. [Using a different object-labelling VLM](#4-using-a-different-object-labelling-vlm)
5. [Updating the prompts](#5-updating-the-prompts)
6. [Enabling and changing RAP (retrieval)](#6-enabling-and-changing-rap-retrieval)
7. [Enabling the risk-assessment VLM](#7-enabling-the-risk-assessment-vlm)
8. [Adding a new dataset or sensor](#8-adding-a-new-dataset-or-sensor)
9. [Consuming the scene graph and adding new annotations](#9-consuming-the-scene-graph-and-adding-new-annotations)
10. [Tuning object tracking](#10-tuning-object-tracking)
11. [Persistence across runs](#11-persistence-across-runs)
12. [Diagnostics, timing and tests](#12-diagnostics-timing-and-tests)
13. [Troubleshooting](#13-troubleshooting)

---

## 0. Ground rules: what needs a rebuild

The workspace is built with `colcon build --symlink-install`, so most files are symlinked into `install/`:

| You changed | Needed |
|---|---|
| An existing YAML in `src/rsg/config/` | Nothing. The next launch reads it. |
| Python under `src/rsg/nodes/` | Nothing. Restart the nodes. |
| A **new** file in `config/`, `launch/` or `scripts/` | `colcon build --symlink-install --packages-select rsg` (a new script must also be added to `RSG_PYTHON_EXECUTABLES` in `src/rsg/CMakeLists.txt`) |
| C++ fuser (`nodes/fuser*.cpp`) or `msg/` | `colcon build --symlink-install --packages-select rsg` |
| Hydra configs in `src/hydra/config/` | `colcon build --packages-select hydra` (to be safe) |

**Paths in YAML.** Every string value may contain `~` or `${WORKSPACE_ROOT}`. `${WORKSPACE_ROOT}` is the directory that contains `src/rsg`, found at runtime by `nodes/support/workspace_paths.py`. No absolute, machine-specific paths are needed.

**One config file, two readers.** `rsg_pipeline.yaml` is read by the preprocessor (`preprocessing:` block, `support/preprocessor/config_loader.py`) and by Phase 1 (`phase1:` block, `support/phase1/phase1_config.py`). The fuser has its own ROS-parameter file.

---

## 1. Running the pipeline

### 1.1 Everything at once (uHumans2, default)

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch rsg rsg_all.launch.py start_risk_vlm:=false start_chroma:=false   # terminal A
ros2 run rsg rsg_play_uhumans2                                                # terminal B (bag replay with --clock)
```

`rsg_all.launch.py` starts:

- the three RSG nodes;
- the object-VLM server (`rsg_vlm_server`, port 8000);
- the risk-VLM server (`rsg_risk_vlm_server`, port 8100), unless `start_risk_vlm:=false`;
- ChromaDB (port 8001), unless `start_chroma:=false`;
- Hydra, the Hydra visualiser and RViz, unless `start_hydra:=false`.

The RSG Python nodes and both servers run under `$RSG_VENV_PATH/bin/python3`. The default is `$VIRTUAL_ENV`, or `~/.venvs/rsg_thor` if no venv is active.

Useful launch arguments (all in `rsg_all.launch.py`):

| Argument | Default | Meaning |
|---|---|---|
| `pipeline_config` | `share/rsg/config/rsg_pipeline.yaml` | Preprocessor and Phase 1 config |
| `fuser_config` | `share/rsg/config/rsg_scene_graph_fuser.yaml` | Fuser parameters |
| `input_config` | `share/rsg/config/hydra/rsg_phase1_input_tesse.yaml` | Hydra ROS input wiring |
| `dataset` | `uhumans2` | Selects `src/hydra/config/datasets/<dataset>.yaml` and namespaces `memory/hydra/<dataset>/` |
| `labelspace` | `rsg_slot_only_frozen` | Hydra label space (always the slot label space) |
| `sensor_frame`, `robot_frame`, `odom_frame`, `map_frame` | `left_cam`, `base_link_gt`, `world`, `world` | TF frames used by Hydra |
| `publish_sensor_body_frame_bridge`, `publish_visualization_odom_bridge`, `visualization_odom_bridge_child_frame` | `false`, `false`, `odom` | Static TF bridges for datasets without a body frame or without a `world` frame (OpenLoRIS, §1.2) |
| `start_qwen`, `start_risk_vlm`, `start_chroma`, `start_hydra`, `start_rviz`, `start_hydra_visualizer` | `true` | Switch processes on or off |
| `hydra_load_state_path` | `memory/hydra/<dataset>/backend/dsg_with_mesh.json` | Forced to `none` when `session_persistence.enabled` is false (see §11) |
| `hydra_enable_object_merging` | `true` | Hydra backend object merging |

### 1.2 OpenLoRIS profile

Run from the workspace root (two terminals):

```bash
ros2 launch rsg rsg_all.launch.py \
  dataset:=openloris \
  pipeline_config:=$PWD/src/rsg/config/rsg_pipeline_openloris.yaml \
  fuser_config:=$PWD/src/rsg/config/rsg_scene_graph_fuser_openloris.yaml \
  input_config:=$PWD/src/rsg/config/hydra/rsg_phase1_input_openloris.yaml \
  sensor_frame:=camera_color_optical_frame \
  robot_frame:=camera_link \
  odom_frame:=base_odom \
  map_frame:=base_odom \
  use_sim_time:=true \
  publish_sensor_body_frame_bridge:=true \
  publish_visualization_odom_bridge:=true \
  visualization_odom_bridge_child_frame:=base_odom
```

```bash
RSG_OPENLORIS_BAG=/path/to/your/bag_dir ros2 run rsg rsg_play_openloris --rate 0.1
```

Extra arguments of `rsg_play_openloris` (here `--rate 0.1`) are passed on to `ros2 bag play`.

The OpenLoRIS bag has no complete TF tree for the camera, so the frames are set up as follows:

- The preprocessor publishes the camera chain itself (`preprocessing.tf_output.publish_camera_tf: true`): `base_odom → base_link` from `/odom`, and the calibrated `base_link → camera_color_optical_frame` extrinsic from `rsg_pipeline_openloris.yaml`.
- `publish_sensor_body_frame_bridge:=true` publishes `camera_link` as a fixed child of `camera_color_optical_frame` that only rotates the optical axes into the body convention (x forward, z up). It changes only how the robot pose is drawn in RViz, not the reconstruction.
- `publish_visualization_odom_bridge:=true` with `visualization_odom_bridge_child_frame:=base_odom` publishes an identity transform `world → base_odom`, because the bundled RViz configurations use `world` as the fixed frame.
- `RSG_RAP_STORAGE_PATH` only needs to be set to `$PWD/memory/rap/chroma_openloris` if RAP is enabled (§6).

### 1.3 Partial launches

| Goal | Command |
|---|---|
| RSG nodes + servers, Hydra started separately | `ros2 launch rsg rsg_full_stack.launch.py` |
| Hydra + visualiser + RViz only | `ros2 launch rsg rsg_hydra_from_phase1.launch.py` |
| A single node | `ros2 launch rsg RSG_pre_processor.launch.py` / `rsg_phase1.launch.py` / `rsg_fuser.launch.py` |
| Check what a VLM server would run, without starting it | `python3 src/rsg/scripts/rsg_vlm_server --config src/rsg/config/rsg_pipeline.yaml --dry-run` |

---

## 2. Model files and servers

| Asset | Default location (from `rsg_pipeline.yaml`) | Used by |
|---|---|---|
| NanoSAM image encoder (TensorRT) | `~/rsg_models/nanosam/resnet18_image_encoder.engine` | `phase1.sam.nanosam.image_encoder_engine` |
| NanoSAM mask decoder (TensorRT) | `~/rsg_models/nanosam/mobile_sam_mask_decoder.engine` | `phase1.sam.nanosam.mask_decoder_engine` |
| SAM checkpoint (only for `backend: real`) | `~/rsg_models/sam/sam_vit_b_01ec64.pth` | `phase1.sam.checkpoint_path` |
| Qwen3.5-4B GGUF + vision projector | `~/rsg_models/qwen3_5_4b/Qwen3.5-4B-Q4_K_M.gguf`, `mmproj-BF16.gguf` | `phase1.vlm.profiles.qwen3_5_4b_q4.server` and `phase1.risk_vlm.server` |
| llama.cpp server binary (CUDA build) | `~/llama.cpp/build/bin/llama-server` | both VLM servers |
| CLIP model for RAP | downloaded by `transformers` (`openai/clip-vit-base-patch32`) | `phase1.rap.model_name` |

`install_rsg_dependencies.sh` (repository root) downloads or builds all of these. Run `./install_rsg_dependencies.sh --steps verify` to check that they are in place; [INSTALLATION.md](INSTALLATION.md) lists the prerequisites. TensorRT engines are specific to the device and the TensorRT version, so build them on the target Jetson with the `onnx` and `engines` steps of the script (`./install_rsg_dependencies.sh --steps onnx,engines`); [INSTALLATION.md](INSTALLATION.md) explains where the NanoSAM ONNX files come from.

---

## 3. Using a different segmentation (SAM) model

Segmentation is reached through a single interface. The SAM backend receives one RGB image (`uint8`, H×W×3, already downscaled by `phase1.sam.input_scale_ratio` and depth-filtered if that is enabled). It returns a list of `SamMask` objects (`backends.py`):

```python
@dataclass
class SamMask:
    mask_id: str            # unique within the frame, e.g. "mysam_003"
    mask: np.ndarray        # bool, same H×W as the input image
    bbox_2d: list[int]      # [x, y, w, h] in input-image pixels
    area_px: int            # number of True pixels in mask
    crop: Optional[Any] = None   # optional RGB crop of the bbox
    score: float = 0.0      # model confidence (used for ranking/NMS)
    metadata: dict | None = None # free-form, e.g. {"backend": "mysam"}
```

`Phase1SegmentationStage` (`phase1_pipeline/phase1_segmentation.py`) handles resizing, the depth ROI and scaling the masks back to full resolution. A backend therefore never sees original-resolution coordinates. The area threshold applies at the scale SAM sees: `min_mask_pixels` is given in full-resolution pixels and multiplied by `input_scale_ratio²` (`_effective_sam_min_mask_pixels`).

There are three levels of change, from least to most work.

### 3.1 Same NanoSAM, different engines

Build the new encoder and decoder engines and point the config at them. No code changes are needed.

```yaml
phase1:
  sam:
    backend: nanosam
    nanosam:
      image_encoder_engine: ~/rsg_models/nanosam/<new>_image_encoder.engine
      mask_decoder_engine:  ~/rsg_models/nanosam/<new>_mask_decoder.engine
```

NanoSAM is prompt-based. The backend places a `points_per_side × points_per_side` grid of foreground point prompts (`nanosam.points_per_side`, `point_margin_fraction`, `skip_black_points`), thresholds each mask at `nanosam.mask_threshold`, removes duplicates with `nanosam.nms_iou`, and keeps at most `max_masks`. **`points_per_side` caps the number of candidates**: a 3×3 grid can never produce more than 9 masks.

### 3.2 Original SAM (ViT-H/L/B) through `segment_anything`

```yaml
phase1:
  sam:
    backend: real                # aliases: baseline, sam, segment_anything, orin
    model_type: vit_b            # vit_h | vit_l | vit_b
    checkpoint_path: ~/rsg_models/sam/sam_vit_b_01ec64.pth   # or "" + auto_download: true
    points_per_side: 16
    pred_iou_thresh: 0.88
    mask_threshold: 0.92         # passed as stability_score_thresh
```

`RealSamBackend` first tries to import the baseline framework's `scripts.SamSegmenter`. If that is not on `PYTHONPATH`, it uses `segment_anything.SamAutomaticMaskGenerator` directly. `segment-anything` and `torch` must be installed in the RSG venv. Expect a much lower frame rate than with NanoSAM.

### 3.3 A completely new segmentation model (e.g. SAM 2, EfficientSAM, FastSAM, a detector + SAM)

A placeholder backend is already in place: `CustomSegBackend` in `src/rsg/nodes/support/phase1/backends.py`, selected with `phase1.sam.backend: custom`. It is registered in `make_sam_backend()`, and its parameters are already read from the YAML into `Phase1Config` (`sam_custom_weights`, `sam_custom_options`). Its `segment()` method already converts the model output into `SamMask` objects (minimum area, 2D box, crop, ranking by score, `max_masks`). Only two methods have to be written.

1. **Fill in the two TODO methods** of `CustomSegBackend`:

   ```python
   def _load_model(self) -> Any:
       # called once; import the model package here, not at the top of the file
       from my_model_package import load_model
       return load_model(self.weights, device=self.device, **self.options)

   def _predict(self, rgb: np.ndarray) -> List[Tuple[np.ndarray, float]]:
       # called for every frame; rgb is uint8, H x W x 3, RGB order,
       # already scaled by phase1.sam.input_scale_ratio
       results = self.model(rgb)
       return [(r.mask.astype(bool), float(r.score)) for r in results]
   ```

   `_predict` normally returns `(mask, score)` pairs with boolean masks of the same size as `rgb` and scores in [0, 1]. `segment()` also accepts the other common forms, so the model output rarely needs converting:

   | `_predict` may return | Handled as |
   |---|---|
   | list of `(mask, score)`, list of masks, list of dicts with `mask`/`segmentation` and `score`/`predicted_iou`, one N×H×W (or N×1×H×W) array or tensor, `None` | masks with their scores (score 1.0 if none is given); `None` = no masks |
   | NumPy arrays or PyTorch tensors (GPU tensors are moved to the CPU) | converted to NumPy |
   | bool masks / integer masks / float masks | as is / non-zero = object / probability above `options.mask_threshold` (default 0.5) = object |
   | masks of another size than `rgb`, extra singleton dimensions | resized (nearest neighbour) / squeezed, with a one-time warning |
   | missing, NaN or array-valued scores | 0.0 / 0.0 / first element |
   | an entry that is not a mask | skipped with a one-time warning; the other masks of the frame are kept |

   Until both methods are implemented, selecting `custom` stops the node at start with a `NotImplementedError` that points to this section (or falls back to the dummy backend if `deployment.allow_dummy_fallback: true`). If `_predict` raises an exception, only that frame is dropped and the error is logged; the node keeps running. GPU memory is shared with Hydra and the VLM server, so load the model once in `_load_model`.

2. **Select it and set its parameters** in the pipeline YAML. A commented-out template is already under `phase1.sam` in `rsg_pipeline.yaml`:

   ```yaml
   phase1:
     sam:
       backend: custom
       device: cuda                 # becomes self.device
       custom:
         weights: ~/rsg_models/custom/model.pt   # becomes self.weights (~ is expanded)
         options: {variant: small}               # becomes self.options, passed as you like
                                                 # (mask_threshold: 0.5 for float masks)
   ```

   Model-specific settings go into `options`, so no change to `Phase1Config` is needed. If you want a setting as a typed field of its own, add it next to `sam_custom_weights` in `support/phase1/phase1_config.py` and read it in `from_yaml()` in the same way.

3. **Install the model's Python package** in the RSG venv (`$RSG_VENV_PATH`, by default `~/.venvs/rsg_thor`) and put the weights where `weights` points.

4. **Re-tune the parameters that depend on the masks.** They were optimised for NanoSAM with a 3×3 grid (see `experiments/SAM_optimisation_experiment/`): `min_mask_pixels`, `max_masks`, `input_scale_ratio`, and the redundancy and nested-mask suppression in `persistent_tracking`. A segmenter that returns many nested masks (part and whole) relies more on `track_aware_redundancy_enabled` and `same_track_nested_suppression_enabled`.

5. **Test it.**

   - Unit tests: `tests/test_custom_seg_backend.py` checks the placeholder, the output forms above, the config keys, and the backend inside the real segmentation stage (input scaling and depth-filter crop). It uses small stand-in models, so it needs no GPU. Run it with:

     ```bash
     source install/setup.bash && cd src/rsg && python3 -m pytest tests/test_custom_seg_backend.py -q
     ```

     The tests do not depend on your model, so they must still pass after you fill in the two methods. Run them again afterwards to check that nothing else was changed by accident.

   - On one image, without the rest of the stack (run from `src/rsg` so that `nodes` can be imported):

     ```python
     from types import SimpleNamespace
     import cv2
     from nodes.support.phase1.phase1_config import Phase1Config
     from nodes.support.phase1.backends import make_sam_backend
     cfg = Phase1Config.from_yaml("config/rsg_pipeline.yaml", node_key="rsg_object_detection")
     log = SimpleNamespace(info=print, warn=print, warning=print, error=print)
     rgb = cv2.cvtColor(cv2.imread("frame.png"), cv2.COLOR_BGR2RGB)
     masks = make_sam_backend(cfg, log).segment(rgb)
     print(len(masks), [(m.area_px, round(m.score, 2)) for m in masks])
     ```

   - In the pipeline: run with `vlm.enabled: false` and `diagnostics.enabled: true`. The frame mask overlays (`debug/frame_mask_overlays/`) show every mask on the RGB image.
   - The PQ evaluation in `experiments/SAM_backend_PQ_comparison/` compares segmentation backends quantitatively.

To keep several models side by side, copy `CustomSegBackend` under a new name and add one more `if backend in {...}` branch to `make_sam_backend()`, following the `custom` branch.

**Dummy backend.** `backend: dummy` (aliases `mock`, `test`) produces `dummy_num_masks` fixed boxes. It is useful on a PC without a GPU. With `deployment.allow_dummy_fallback: true`, a failing real backend falls back to the dummy instead of stopping the node.

---

## 4. Using a different object-labelling VLM

The object VLM is any **OpenAI-compatible `/v1/chat/completions` endpoint that accepts images**. `OpenAICompatibleVlmBackend` sends one user message per call (the prompt text plus the crop as a base64 `data:` URL). It sets `temperature`, `max_tokens` and `chat_template_kwargs: {enable_thinking: false}`, and reads `choices[0].message.content`.

### 4.1 Another GGUF model served by llama.cpp (no code changes)

Add a profile under `phase1.vlm.profiles` and select it:

```yaml
phase1:
  vlm:
    active_profile: my_model_q4
    profiles:
      my_model_q4:
        endpoint: http://127.0.0.1:8000/v1/chat/completions
        model: My-Model-GGUF                     # sent as "model" in the request
        server:
          provider: llama_cpp                    # the only provider rsg_vlm_server can start
          binary: ~/llama.cpp/build/bin/llama-server
          model_path: ~/rsg_models/my_model/model-Q4_K_M.gguf
          mmproj_path: ~/rsg_models/my_model/mmproj-F16.gguf   # required with model_path
          # or, instead of model_path/mmproj_path:  hf_model: org/Repo-GGUF:Q4_K_M
          host: 0.0.0.0
          port: 8000
          context_size: 4096
          gpu_layers: 99
          min_system_memory_gib: 8               # refuses to start on smaller machines
          extra_args: ["--reasoning", "off", "-np", "1"]
```

How the profile is applied (`Phase1Config.from_yaml`): every key of the selected profile is deep-merged over `phase1.vlm`. A profile can therefore override any VLM key (e.g. `max_tokens`, `timeout_sec`, or even `prompt`), not only `endpoint`, `model` and `server`. An unknown `active_profile` stops the node with a list of the available profiles. `rsg_vlm_server` resolves the same profile and runs `llama-server` with the assembled command. Use `--dry-run` to print the command without running it.

Notes from the experiments:

- **Reasoning models** (Qwen3/3.5 "thinking"): keep `--reasoning off`. Otherwise the whole `max_tokens` budget goes into `<think>` and the reply is empty.
- **`-np 1`**: with more than one server slot, llama.cpp corrupted its multimodal KV cache on cold start (the first ~16 calls failed with HTTP 500). Phase 1 sends VLM requests one at a time anyway.
- Model comparison results: `debug/prompt_optimisation_experiment/EXPERIMENT_REPORT.md`.

### 4.2 Another inference server (vLLM, Ollama, TensorRT-LLM, a remote GPU, a cloud API)

1. Start the server yourself and launch with `start_qwen:=false`.
2. Point Phase 1 at it, either with a profile that has only `endpoint` and `model` (no `server:` block is needed when `start_qwen:=false`), or with environment variables that override the YAML:

   ```bash
   export OPENAI_BASE_URL=http://<host>:<port>/v1     # "/chat/completions" is appended
   export MODEL=<model name the server expects>
   ```

3. If the API needs a key, set `phase1.vlm.api_key`. It is sent as `Authorization: Bearer <key>`.
4. `vlm_inference_ms` is filled from llama.cpp's `timings` field. Other servers leave it at 0, but the end-to-end `vlm_delay_ms` is still measured.

### 4.3 A model that is not OpenAI-compatible

Write a class with the method `identify(rgb_crop: np.ndarray, metadata: dict) -> dict` and register it in `make_vlm_backend()` under a new `phase1.vlm.mode` value. The returned dict must contain at least the keys returned by `OpenAICompatibleVlmBackend.identify`: `success`, `label`, `confidence`, `label_confidence`, `mobility_class`, `mobility_confidence`, `object_detail`, `backend`, `model`, `raw_response`, `failure_reason`, `validation_status`, `validation_reason`. The simplest way to get them is to pass the model's text to `validate_vlm_response()` and call `.as_dict()` on the result.

---

## 5. Updating the prompts

### 5.1 Object-labelling prompt

The prompt is the multi-line string `phase1.vlm.prompt` in `rsg_pipeline.yaml`. It is sent **verbatim**, without placeholder substitution, so JSON braces can be written normally. Editing the YAML and restarting the node is enough.

The rest of the pipeline expects the following from the prompt:

| Requirement | Why |
|---|---|
| Reply is **one JSON object** with `label`, `label_confidence` (0–1), `mobility_class` (`static`/`dynamic`/`unknown`), `mobility_confidence` (0–1), optionally `object_detail` (short text) | Parsed by `validate_vlm_response()` in `support/phase1/vlm_result.py`. Also accepted: `object_label` for `label`, `confidence` for `label_confidence`, `mobility` for `mobility_class`, `dynamic_confidence` for `mobility_confidence`. Text around the JSON and code fences are tolerated, but they waste tokens. |
| Abstain with label `VLM_no_result` | Treated as "model abstained": the track can be retried with a better crop |
| The prompt refers to the **cyan** contour | The crop draws the target contour in `phase1.semantic_crop.target_contour_rgb: [0, 255, 255]`. If you change one, change the other. The code default without the YAML value is **white**. |
| Calibrated confidences | `result_validation.min_label_confidence` (0.80 for uHumans2, 0.76 for OpenLoRIS) rejects weak labels. A prompt that reports confidence differently needs this threshold re-tuned. |

What happens to the answer: the label is normalised (lowercase, `[a-z0-9_]`, at most 80 characters). If the label is unknown or its confidence is low, the attempt is rejected and the track waits for a better crop (up to `persistent_tracking.max_vlm_attempts` attempts). If the mobility confidence is low, mobility becomes `unknown`. `dynamic_label_hints` and `static_label_hints` can override contradictory mobility answers from the label; both are empty (off) in the evaluated configuration. Labels are mapped through `hydra_semantic.label_aliases` (e.g. `office_chair → chair`).

**Adding a new output field** (e.g. `material`):

1. Ask for it in the prompt.
2. Read it in `validate_vlm_response()` and add it to `ValidatedVlmResult` and its `as_dict()`. `object_detail` is a complete example of an optional field.
3. Pass it into the semantic-label event in `phase1_pipeline/phase1_semantic_label_dispatch.py` (`_emit_semantic_label_result`), and into `Phase1VlmResult.msg` if you want it on that topic.
4. Read it in the fuser (`handleSemanticLabel` in `fuser_ingestion.cpp`, the `SemanticOverlay` struct in `fuser_types.hpp`), then render and export it (`fuser_object_markers.cpp`, `fuser_json_export.cpp`). See §9.

### 5.2 Testing prompts systematically

The prompt was chosen in a controlled experiment (`debug/prompt_optimisation_experiment/`):

1. Add the candidate under `prompts:` in `debug/prompt_optimisation_experiment/prompts_under_test.yaml`, and paste its text into `phase1.vlm.prompt`.
2. Set:

   ```yaml
   phase1:
     vlm:
       prompt_optimisation:
         enabled: true
         run_id: R7__qwen35_4b__my_prompt
         prompt_version: P4_my_prompt
         output_root: ${WORKSPACE_ROOT}/debug/prompt_optimisation_experiment/runs
   ```

3. Replay the bag. Each VLM call writes its crop and one row in `runs/<run_id>/session_<timestamp>/vlm_results.csv` (template: `vlm_results_TEMPLATE.csv`). Grade the rows and compare with the existing runs (`make_figures.py`).

For additions on top of the frozen label prompt, use `vlm.object_detail_experiment` with `debug/object_detail_prompt_experiment/` in the same way. It stores lossless PNG crops by default. Turn both experiment switches off for normal runs.

### 5.3 Risk-assessment prompt

The default risk prompt is the string `risk_vlm_prompt` in `support/phase1/phase1_config.py`. It is deliberately not in the YAML, to avoid two copies that drift apart. To change it, either edit it there, or set `phase1.risk_vlm.prompt` in the YAML (the YAML value takes precedence).

**This prompt goes through Python `str.format`** (`RiskVlmBackend._build_prompt`):

- `{label}`, `{mobility_class}` and `{source}` are replaced with the object's classification;
- every literal brace must be **doubled**, e.g. `{{"risk_score": 0.0, "risk_factors": []}}`;
- if the template has single braces, formatting fails. The backend then sends the raw template with an extra context line, so the placeholders are not filled in.

Expected reply: `{"risk_score": <-1..1>, "risk_factors": ["...", ...]}`. Negative scores mean the object reduces risk (e.g. a fire extinguisher). A non-zero score without factors is rejected by `validate_risk_response()`. Factors are capped by `max_risk_factors` and `max_risk_factor_length`.

---

## 6. Enabling and changing RAP (retrieval)

RAP (Retrieval-Augmented Perception) is a visual memory. It embeds the track crop with CLIP and looks up the nearest labelled reference in a ChromaDB collection. If the CLIP distance is at most `distance_threshold` and `1 - distance` is at least `confidence_threshold`, the stored label (with its mobility and `object_detail`) is used, and no VLM call is made. Otherwise the track goes to the VLM. RAP is implemented but **disabled in the evaluated configuration**.

### 6.1 Switching it on

```yaml
phase1:
  rap:
    enabled: true
    backend: real
    storage_path: ${WORKSPACE_ROOT}/memory/rap/chroma        # must equal the server's --path
    collection_name: visual_rag_orin_deploy_vlm
    distance_threshold: 0.10
    confidence_threshold: 0.90
    update_memory_from_vlm: true     # write accepted VLM results back into the memory
    update_min_confidence: 0.90
```

Launch with `start_chroma:=true` (the default). **The Chroma server's storage path comes from the environment variable `RSG_RAP_STORAGE_PATH`** (default `memory/rap/chroma`), not from the YAML. Export it whenever you use a profile with a different `storage_path`, such as OpenLoRIS.

How the memory gets filled: with `update_memory_from_vlm: true`, each VLM result with `success` and `confidence ≥ update_min_confidence` is added to Chroma (`phase1_vlm_dispatch.py` → `RealRapBackend.add_image`). The stored image is exactly the crop the VLM saw, and its metadata includes label confidence, mobility and slot ID. Each addition is also logged to `memory/rap/phase1_rap_memory.jsonl`. To start over: `python3 clear_memory.py --rap`.

Keep `rap.device: cpu`. On the Jetson, CLIP on CUDA lost the GPU-memory contention against NanoSAM, the VLM and Hydra (`CUBLAS_STATUS_ALLOC_FAILED`), and every RAP query and write failed without an error being visible.

`semantic_crop.rap_target_only: false` sends RAP the plain bounding-box crop. Masking out the background made CLIP distances useless for walls, ceilings and other surfaces.

### 6.2 A different embedding model

`model_name` is any Hugging Face CLIP checkpoint that `transformers.CLIPModel` can load (e.g. `openai/clip-vit-large-patch14`). Embeddings of different models are not comparable, so **use a new `collection_name`** (or clear the store) when you change the model.

### 6.3 A different retrieval backend (other embedding model family, FAISS, a remote service)

Implement a class with these two methods and register it in `make_rap_backend()` under a new `phase1.rap.backend` value:

```python
def classify(self, rgb: np.ndarray, mask: SamMask, index: int) -> RapMatch: ...
    # RapMatch(label, confidence, is_known, distance, metadata)
    # is_known=False / label="unknown_object" sends the track on to the VLM.
    # Put stored mobility_class / mobility_confidence / label_confidence / object_detail
    # into metadata so the restored label carries its full semantic contract.

def add_image(self, image, label: str, metadata: dict | None = None) -> None: ...
```

`RealRapBackend` / `_NativeVisualRAP` in `backends.py` is the reference implementation. `phase1_rap_dispatch.py` additionally checks `rap.confidence >= rap_confidence_threshold`. Note: `make_rap_backend()` returns the dummy backend for any unrecognised value, so a mistyped backend name does not raise an error.

---

## 7. Enabling the risk-assessment VLM

Each track that receives a label (from RAP or the object VLM) is sent once to a second VLM. That VLM judges the hazard of the object in its visible condition and context.

```yaml
phase1:
  vlm:
    enabled: true
  risk_vlm:
    enabled: true
    mode: qwen_http
    endpoint: http://127.0.0.1:8100/v1/chat/completions
    model: Qwen3.5-VL-4B-Instruct-GGUF
    yield_to_object_vlm: true        # risk calls wait while the object-VLM queue is non-empty
    server: { ... }                  # flat llama.cpp block, started by rsg_risk_vlm_server
```

Launch with `start_risk_vlm:=true` (the default). The server can also be started manually, and `RISK_VLM_OPENAI_BASE_URL` / `RISK_VLM_MODEL` override the endpoint and model, as for the object VLM. Results go to `/rsg/objects/risk_result`. The fuser stores them per slot (`risk_result_topic` must match), writes them into the node metadata as `rsg_risk`, and exports them under `risk` in `graph_json`. The risk queue stores the crop itself, fixed at enqueue time, and drops the oldest task when it is full. A slow risk server therefore never blocks labelling.

On a single Jetson, two VLM servers compete for the same GPU and memory. That is why the evaluated configuration runs only the object VLM. The design is described in `debug/risk_assessment_feature/DESIGN.md`.

---

## 8. Adding a new dataset or sensor

A "profile" is a set of config files plus launch arguments. Launch files and code stay the same. The full checklist is in `experiments/PROFILE_DIFFERENCES_AND_NEW_SIMULATION_SETUP.md` §2. In summary:

1. **Inspect the source**: `ros2 topic list`, `ros2 run tf2_tools view_frames`. Note the RGB, depth, CameraInfo and odometry topics, the frame names, the depth encoding and the camera extrinsic.
2. **Pipeline config**: copy `rsg_pipeline.yaml` to `rsg_pipeline_<name>.yaml`. Set:
   - `preprocessing.topics.*`;
   - `preprocessing.frames.*`, including `base_to_camera` (translation in metres, RPY in radians, from the base frame to the camera optical frame);
   - `preprocessing.tf_output.publish_camera_tf` (true only if the bag has no TF chain to the camera);
   - `preprocessing.image.depth_scale_to_meter` and `validation.single_pass_depth_processing_enabled: true` for 16UC1 millimetre depth;
   - its own `session_persistence.state_path` and `rap.storage_path`.
3. **Hydra input**: copy `config/hydra/rsg_phase1_input_tesse.yaml`. Keep `min_range`/`max_range` equal to the Phase 1 depth bounds.
4. **Hydra dataset**: copy `src/hydra/config/datasets/uhumans2.yaml` to `<name>.yaml` (voxel size, `enable_node_merging`).
5. **Fuser**: copy `rsg_scene_graph_fuser.yaml` and scale the marker and text sizes to the scene.
6. **Bag replay**: copy `scripts/rsg_play_uhumans2` and a QoS override file if `/tf_static` or CameraInfo are published only once at the start of the bag. Add the new script to `CMakeLists.txt`.
7. **Rebuild** `rsg` (new files) and launch with `dataset:=<name>` plus the new config paths and frame arguments.

For a **live camera** (e.g. a RealSense D455), set `use_sim_time: false` in the pipeline config (`preprocessing.runtime` and `phase1.runtime`), in the fuser config and as a launch argument. Enable `preprocessing.latency_guard` so that the node drops frames when it falls behind. `preprocessing.runtime.source` is only a label copied into each `RsgFrame` (set it to `live` for clarity).

---

## 9. Consuming the scene graph and adding new annotations

### 9.1 Output interfaces

**The fused scene graph** is published as one JSON document on `/rsg/scene_graph/graph_json` every 5 s. How to save it as a JSON file, its format, and Python examples are in [SCENE_GRAPH_OUTPUT.md](SCENE_GRAPH_OUTPUT.md).

**Phase 1 → fuser events** (`std_msgs/String`, JSON). These topics are the extension points for new annotations:

| Topic | `event` | Main fields |
|---|---|---|
| `/rsg/objects/semantic_label_result` | `semantic_label_result` | `hydra_slot_id`, `persistent_track_id`, `internal_object_id`, `local_segment_id`, `label`, `label_confidence`/`confidence`, `mobility_class`, `mobility_confidence`, `mobility_source`, `object_detail`, `source` (`rap`/`vlm`/...), `centroid_3d`, `centroid_frame_id`, `timestamp_sec` |
| same topic | `track_deleted` | track and slot IDs of an expired dynamic track |
| `/rsg/objects/risk_result` | `risk_result` | `hydra_slot_id`, `persistent_track_id`, `risk_score`, `risk_factors`, `label`, `mobility_class`, `source`, `timestamp_sec`, `risk_delay_ms` |
| `/rsg/objects/active_local_segments` | `local_segment_observations` | per-frame list of observed slots (presence heartbeat) |

The fuser joins everything on **`hydra_slot_id`**, which equals the semantic label of the Hydra object node.

### 9.2 Adding a new per-object annotation (e.g. affordance, material, a second risk model)

Use the risk pipeline as the template, because it is the most recent addition built this way:

1. **Phase 1 producer.** Add a backend (`backends.py`, `make_*_backend`), a dispatch stage modelled on `phase1_pipeline/phase1_risk_vlm_dispatch.py` (queue, worker thread, publisher), config fields in `Phase1Config` and `from_yaml`, and a hook where labels become final. Risk is enqueued in `phase1_rap_dispatch.py` and `phase1_vlm_dispatch.py`. Publish JSON with `event`, `hydra_slot_id` and your fields.
2. **Fuser parameter and subscription.** In `fuser_core.cpp`, declare `<x>_topic`, create the subscription in the semantic callback group, and add the topic to the fuser YAML.
3. **Fuser ingestion.** In `fuser_ingestion.cpp`, add a `handle<X>()` callback modelled on `handleRiskResult()`: parse, validate the slot, store in a per-slot map under a mutex, and set `render_dirty_`. Declare the overlay struct in `fuser_types.hpp` and the members in `fuser.hpp`.
4. **Output.** Write it into the node metadata in `fuser_publishing.cpp` (`updateLocalGraphMetadata`, next to `rsg_risk`), export it in `fuser_json_export.cpp`, and draw it in `fuser_object_markers.cpp` if it should appear in RViz.
5. Rebuild `rsg`.

### 9.3 Adding a new relation type

Derived edges are computed in `fuser_relations.cpp` (contact and segment edges use a spatial hash over the main objects). Add an enumerator to `DisplayEdgeType` in `fuser_types.hpp`, a name in `edgeTypeName()` (`fuser_json_export.cpp`), a style in `fuser_edge_markers.cpp`, and a switch parameter in `fuser_core.cpp`. With `*_write_dsg_edges`-style options, the edge is also written into the fused DSG.

---

## 10. Tuning object tracking

The most important parameters are under `phase1.persistent_tracking` and are explained in [`CONFIGURATION.md` §5](CONFIGURATION.md#5-object-tracking-phase1persistent_tracking). Practical guidance from the tracking optimisation experiment (`experiments/object tracking optimisation experiment/`, `debug/object_tracking_experiment_part2/`):

- **Too many duplicates** (one object, several tracks): raise `global_centroid_pass_m` or `max_match_distance_m` slightly, or lower `global_recent_min_score` / `global_revisit_min_score`.
- **Merges of different objects** (e.g. a sofa and a wall): keep `global_min_independent_groups: 3` and `global_touch_gap_pass_m: -1`, raise `global_containment_threshold` (towards 0.935) or `global_historical_overlap_pass`. Keep `sam.mask_threshold` high (0.8).
- **Long surfaces split into too many slots**: raise `local_segment_max_xy_span_m`.
- Change **one** value at a time and compare runs with `diagnostics.enabled: true` and `log_tracking: true`. The association JSONL then records the vote of every evidence group for every decision.

---

## 11. Persistence across runs

- **Phase 1 tracker state**: `phase1.persistent_tracking.session_persistence.enabled: true` saves `state_path` at shutdown and restores it at startup. Timestamps are shifted back by `time_shift_sec` so that restored tracks use **revisit** association. Restored labels are republished to the fuser when the object is seen again.
- **Hydra map**: `rsg_all.launch.py` reads the same flag. When it is false, it forces `hydra_load_state_path:=none`, so one switch controls both.
- **RAP memory**: persists automatically in `storage_path` whenever RAP writes are on.
- **Clearing**: `python3 clear_memory.py [--tracker] [--hydra] [--rap] [--dry-run] [--force]`. It refuses to run while the pipeline is running.
- Note: at startup, Phase 1 also deletes `~/.hydra/uhumans2` (a legacy Hydra cache path).

Details: [`memory/README.md`](../memory/README.md).

---

## 12. Diagnostics, timing and tests

| What | How |
|---|---|
| All diagnostic writers (VLM/RAP/risk crops and CSVs, tracking JSONL, bbox logs, crop evolution, periodic crops, frame mask overlays) | `phase1.diagnostics.enabled: true` (master switch); `log_tracking` adds the tracking writers |
| Phase 1 per-frame stage timing (`frame_trace` rows, VLM queue rows) | `phase1.performance.measure_timing` + `write_timing_csv`; path `timing_excel_path` |
| Preprocessor timing workbook | `preprocessing.performance.write_timing_excel` |
| Analysing timing | `debug/revisit_experiment/analyze_stage_timing.py`, `debug/runtime_thor_experiment/scripts/analyze_runtime.py` (resource sampling: `monitor_resources.py`, `run_session.py`) |
| Fuser relation diagnostics | `ros2 param set /rsg_scene_graph_fuser object_contact_diagnostics_enabled true` |
| Live health | `ros2 topic echo /rsg/phase1/object_detection/status`, `/rsg/preprocessor/status`, `/rsg/hydra/rap_fuser/status` |
| Unit tests | `source install/setup.bash && cd src/rsg && python3 -m pytest tests -q` |
| Smoke test without SAM or VLM | `pipeline_config:=.../rsg_pipeline_no_semantics_test.yaml` |

---

### 12.1 Outputs of a run

| Output | Where |
|---|---|
| Fused scene graph in RViz | `/rsg/scene_graph/markers` (RViz config `config/rviz/rsg_hydra_rap_fused_scene_graph.rviz`) |
| **Fused scene graph (JSON)** | topic `/rsg/scene_graph/graph_json`; saving it as a file: [SCENE_GRAPH_OUTPUT.md](SCENE_GRAPH_OUTPUT.md) |
| Phase 1 per-frame timing | `phase1.performance.timing_excel_path` (CSV) |
| Preprocessor timing | `preprocessing.performance.timing_excel_path` (xlsx) |
| VLM / RAP / risk crops and CSVs, tracking logs | only when `phase1.diagnostics.enabled: true`, see [`CONFIGURATION.md`](CONFIGURATION.md) |
| Hydra map and logs | `memory/hydra/<dataset>/` |
| Tracker state (if persistence is on) | `memory/tracker/phase1_tracker_state*.json` |

---

## 13. Troubleshooting

| Symptom | Likely cause / fix |
|---|---|
| VLM replies are empty, `request_error` or HTTP 500 on the first calls | Reasoning model without `--reasoning off`; more than one llama.cpp slot (use `-np 1`); `max_tokens` too small |
| `NanoSAM backend requested but engine paths are missing / not found` | Build the engines on this device (`./install_rsg_dependencies.sh --steps onnx,engines`) and check `phase1.sam.nanosam.*_engine` |
| All RAP queries return unknown | Chroma not running or a different store (`RSG_RAP_STORAGE_PATH` ≠ `rap.storage_path`); CLIP on CUDA (`rap.device: cpu`); empty collection |
| Objects stay `object_unknown` in RViz | `vlm.enabled` false or server down; labels rejected by `min_label_confidence` (see `vlm_failure_reason` in the semantic events); fuser `semantic_label_topic` ≠ Phase 1 `semantic_labeling.result_topic` |
| Hydra integrates nothing | TF missing (`view_frames`); CameraInfo only published once at bag start (use the play scripts with QoS overrides and `rsg_camera_info_keepalive`); `use_sim_time` mismatch |
| A run "remembers" the previous run | Persistence on, or a leftover `memory/hydra/<dataset>`: run `clear_memory.py` |
| `Unknown phase1.vlm.active_profile` | The profile name is not a key of `phase1.vlm.profiles` |
| `persistent_tracking.enabled requires object_geometry.enabled=true` | Geometry is mandatory for tracking |
