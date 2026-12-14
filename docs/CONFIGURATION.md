# Configuration guide: the important parameters

This guide covers the parameters that decide how the pipeline behaves: which models run, how objects are tracked and labelled, and which values must stay in sync across files. Everything else in the YAML files is either explained by its inline comment or is a diagnostic or cosmetic setting. Step-by-step changes (new models, prompts, datasets) are in [`HOW_TO_USE.md`](HOW_TO_USE.md).

Values shown are those of the committed uHumans2 profile (`rsg_pipeline.yaml`, `rsg_scene_graph_fuser.yaml`). OpenLoRIS values are given where they differ.

---

## 1. Which file does what

| File | Controls |
|---|---|
| `src/rsg/config/rsg_pipeline.yaml` | Preprocessor (`preprocessing:`) and Phase 1 (`phase1:`): segmentation, tracking, labelling. It is also read by the VLM server scripts. |
| `src/rsg/config/rsg_pipeline_openloris.yaml` | Same content, tuned for OpenLoRIS |
| `src/rsg/config/rsg_scene_graph_fuser.yaml` | Fuser: what the final scene graph contains and how it is displayed |
| `src/rsg/config/hydra/rsg_phase1_input_*.yaml` | How Hydra reads the Phase 1 output |
| `src/hydra/config/datasets/<dataset>.yaml` | Hydra's own mapping parameters |

The YAML is read **when a node starts**. Editing an existing file needs no rebuild. Strings may use `~` and `${WORKSPACE_ROOT}`.

> Do not delete keys expecting the current behaviour to stay the same: the defaults in the code are often older development values.

---

## 2. Switching components on and off

| Parameter | Value | What it does |
|---|---|---|
| `phase1.sam.backend` | `nanosam` | Segmentation model: `nanosam` (TensorRT), `real` (original SAM), `custom` (placeholder for a new model, [HOW_TO_USE §3.3](HOW_TO_USE.md#33-a-completely-new-segmentation-model-eg-sam-2-efficientsam-fastsam-a-detector--sam)), `dummy` (test boxes) |
| `phase1.vlm.enabled` | `true` | Object labelling with the VLM |
| `phase1.vlm.active_profile` | `qwen3_5_4b_q4` | Which VLM model and server are used (one entry of `phase1.vlm.profiles`) |
| `phase1.rap.enabled` | `false` | Retrieval from the visual memory before the VLM. When `false`, every object goes straight to the VLM. |
| `phase1.risk_vlm.enabled` | `false` | Second VLM that scores the risk of each labelled object |
| `phase1.persistent_tracking.session_persistence.enabled` | `false` | Keep the tracker state and the Hydra map between runs |
| `phase1.diagnostics.enabled` | `false` | Master switch for all diagnostic output (crops, CSVs, tracking logs) |
| `phase1.deployment.allow_dummy_fallback` | `false` | If a model fails to load: `false` = stop the node, `true` = continue with a dummy backend |

The launch arguments `start_qwen`, `start_risk_vlm` and `start_chroma` start the corresponding server processes. `start_risk_vlm` and `start_chroma` default to `true` even though the risk VLM and RAP are disabled, so set them to `false` to save GPU memory.

---

## 3. Input: preprocessor (`preprocessing:`)

These parameters must match the dataset or sensor. They are the first thing to change for a new dataset.

| Parameter | Value | What it does |
|---|---|---|
| `topics.rgb / depth / camera_info / odom` | `/tesse/...` | Input topics. The depth image must be registered to the RGB image. |
| `frames.world_frame / base_frame / camera_frame` | `world` / `base_link_gt` / `left_cam` | Frame names. The odometry must go from `world_frame` to `base_frame`. |
| `frames.base_to_camera` | translation `[0, 0.05, 0]`, RPY `[-π/2, 0, -π/2]` | Fixed transform from the robot base to the camera optical frame |
| `tf_output.publish_camera_tf` | `false` | `true` only if the bag has no TF chain to the camera (OpenLoRIS: `true`) |
| `synchronization.rgb_depth_slop_sec` | `0.02` | Maximum time difference allowed between the RGB and depth images |
| `synchronization.odom_tolerance_sec` | `0.05` | Maximum time gap to the nearest odometry message; frames outside it are dropped (OpenLoRIS: `0.1`) |
| `validation.single_pass_depth_processing_enabled` | `false` | `true` converts 16-bit millimetre depth to metres (OpenLoRIS: `true`) |
| `image.min_depth_m / max_depth_m` | `0.30` / `5.0` | Valid depth range |
| `runtime.use_sim_time` | `true` | `true` for bag replay, `false` for a live camera |
| `latency_guard.enabled` | `false` | Drop late frames. Turn this on for a live camera. |

---

## 4. Segmentation (`phase1.sam`)

| Parameter | Value | What it does |
|---|---|---|
| `nanosam.image_encoder_engine`, `nanosam.mask_decoder_engine` | `~/rsg_models/nanosam/*.engine` | TensorRT engine files (build them on the target device) |
| `nanosam.points_per_side` | `3` | Grid of point prompts. **It also caps the number of masks** (3×3 = 9). OpenLoRIS: `4`. |
| `max_masks` | `8` | Maximum masks kept per frame (OpenLoRIS: `10`) |
| `min_mask_pixels` | `3500` | Smallest mask kept, in full-resolution pixels (OpenLoRIS: `6000`) |
| `input_scale_ratio` | `0.85` | The image is downscaled by this factor before SAM; this trades speed against small-object recall |
| `nanosam.mask_threshold` | `0.80` | Per-pixel mask threshold. Keep it high to avoid one mask covering two objects. |
| `nanosam.nms_iou` | `0.30` | Overlap above which duplicate masks are removed |

These values come from the SAM optimisation experiment (`experiments/SAM_optimisation_experiment/`).

---

## 5. Object tracking (`phase1.persistent_tracking`)

The tracker decides whether a new mask belongs to an existing object or is a new one. Each object gets a fixed Hydra slot ID. Association is a vote between independent kinds of evidence: 3D footprint overlap, centroid distance, vertical position and 2D image overlap. A match needs enough votes **and** a high enough weighted score.

| Parameter | Value | What it does |
|---|---|---|
| `global_min_independent_groups` | `3` | Number of evidence types that must agree. 3 prevents merges such as floor+sofa, at the cost of a little more fragmentation. |
| `global_centroid_pass_m` | `0.60` | Centroid distance that counts as a vote. **It is also the search radius for candidate objects.** OpenLoRIS: `0.5`. |
| `global_recent_min_score` / `global_revisit_min_score` | `0.30` / `0.30` | Minimum score for a match with a recently seen object / an object seen earlier |
| `continuation_max_age_sec` | `8.0` | Objects seen within this time are matched in "recent" mode, older ones in "revisit" mode |
| `global_containment_threshold` | `0.92` | Prevents small objects from being absorbed into large surfaces; raise it towards 0.935 if that happens |
| `global_touch_gap_pass_m` | `-1.0` | Disabled on purpose: otherwise any object standing on the floor gets a vote for matching the floor |
| `local_segment_max_xy_span_m` | `6.0` | Large objects (walls, floors) are split into segments of at most this length, each with its own Hydra slot |
| `max_vlm_attempts` | `3` | VLM attempts per object before it is marked as unclassified |
| `dynamic_track_expiry_half_life_sec` | `60.0` | People, animals and robots disappear from the tracker after not being seen for a while. Keep this equal to the fuser's `dynamic_presence_half_life_sec`. |
| `slots.count` | `10000` | Number of object slots. It must fit the Hydra label space (`rsg_slot_only_frozen_label_space.yaml`). |
| `session_persistence.state_path` | `memory/tracker/...json` | Use a separate file per dataset |

`phase1.object_geometry.enabled` must remain `true`: tracking needs 3D geometry. `object_geometry.reject_masks_fully_outside_depth_range: true` drops masks without valid depth before tracking.

Tracking was tuned in `experiments/object tracking optimisation experiment/`. Change one value at a time and compare runs with `diagnostics.enabled` and `log_tracking` turned on.

---

## 6. Labelling: when, and with which crop

| Parameter | Value | What it does |
|---|---|---|
| `phase1.semantic_labeling.settle_time_sec` | `5.0` | How long an object is observed before it is sent for labelling. Meanwhile the best crop keeps improving. |
| `phase1.semantic_labeling.min_observations` | `2` | Minimum number of observations before labelling |
| `phase1.vlm.min_crop_quality_score` | `0.28` | Minimum crop quality (size, sharpness, distance from the image edge) for sending a crop to the VLM (OpenLoRIS: `0.31`) |
| `phase1.vlm.quality_defer_max_wait_sec` | `5.0` | How long an object may wait for a better crop before the best available one is sent anyway |
| `phase1.vlm.crop_context_ratio` | `0.10` | Extra context around the object in the crop (OpenLoRIS: `0.25`) |
| `phase1.semantic_crop.target_contour_rgb` | `[0, 255, 255]` | Colour of the contour drawn around the object. **The prompt refers to a "cyan boundary"**, so change both together. |
| `phase1.semantic_crop.vlm_context_alpha` | `0.12` | Brightness of the background in the VLM crop (the object itself stays in full colour) |

---

## 7. Object VLM (`phase1.vlm`)

| Parameter | Value | What it does |
|---|---|---|
| `active_profile` | `qwen3_5_4b_q4` | Selects an entry in `profiles:`. Each profile sets `endpoint`, `model` and a `server:` block (llama.cpp binary, GGUF and vision-projector paths, port, GPU layers, extra flags). |
| `prompt` | P3 prompt + `object_detail` | The prompt, sent unchanged. The model must reply with JSON: `label`, `label_confidence`, `mobility_class`, `mobility_confidence`, `object_detail`. |
| `result_validation.min_label_confidence` | `0.80` | Labels below this confidence are rejected and the object is retried (OpenLoRIS: `0.76`) |
| `result_validation.min_mobility_confidence` | `0.70` | Below this, mobility becomes `unknown` (the label is kept) |
| `result_validation.dynamic_label_hints` / `static_label_hints` | `[]` (off) | Label lists that would override a contradictory mobility answer (e.g. a "person" is always dynamic). **Empty in the evaluated configuration**, so the VLM's own mobility class is used unchanged. The previous lists are kept as comments in the YAML. |
| `max_tokens` / `temperature` / `timeout_sec` | `512` / `0.0` / `60` | Generation settings |
| `server.extra_args` (in the profile) | `--reasoning off -np 1` | Required for Qwen3.5: otherwise the reply is empty, or the first calls fail |

The environment variables `OPENAI_BASE_URL` and `MODEL` override the endpoint and model, for example to use an external server.

---

## 8. RAP and risk VLM (both disabled in the evaluated setup)

| Parameter | Value | What it does |
|---|---|---|
| `phase1.rap.distance_threshold` | `0.10` | Maximum CLIP embedding distance for using a stored label |
| `phase1.rap.storage_path` | `memory/rap/chroma` | Visual memory. **Must equal the Chroma server path, set with the environment variable `RSG_RAP_STORAGE_PATH`.** |
| `phase1.rap.update_memory_from_vlm` | `false` | Store accepted VLM results in the memory |
| `phase1.rap.device` | `cpu` | Keep `cpu`: on the Jetson, CLIP on the GPU failed with memory errors |
| `phase1.risk_vlm.endpoint` | port `8100` | Separate server for risk assessment |
| `phase1.risk_vlm.prompt` | default in `phase1_config.py` | Uses the placeholders `{label}`, `{mobility_class}`, `{source}`. **Literal JSON braces must be doubled `{{ }}`.** |
| `phase1.risk_vlm.yield_to_object_vlm` | `true` | Risk calls wait while object labelling is busy |

---

## 9. Output: fuser (`rsg_scene_graph_fuser.yaml`)

| Parameter | Value | What it does |
|---|---|---|
| `input_dsg_topic` | `/hydra/backend/dsg` | Hydra scene graph input |
| `semantic_label_topic` / `risk_result_topic` | `/rsg/objects/...` | Must match `phase1.semantic_labeling.result_topic` and `phase1.risk_vlm.result_topic` |
| `static_presence_half_life_sec` / `dynamic_presence_half_life_sec` | `600` / `60` | How fast unseen objects fade (they are never deleted for static objects) |
| `object_slot_collapse_enabled` | `true` | Merge several Hydra nodes with the same slot into one object |
| `object_contact_edges_enabled` / `object_contact_tolerance_m` | `true` / `0.20` | Derive "touching" relations between objects |
| `room_place_completion_enabled` / `object_place_use_local_validated_fallback` | `true` | Add the room–place and object–place links that Hydra did not create, checked against the mesh |
| `graph_json_period_sec` | `5.0` (default) | How often the full scene graph is published as JSON on `/rsg/scene_graph/graph_json` |
| `semantic_refresh_rate_hz` | `1.0` | Rate of graph rebuilds and marker updates |

The remaining fuser parameters (`show_*`, sizes, colours, offsets) only affect the RViz display.

---

## 10. Values that must agree across files

| What | Where |
|---|---|
| Depth range `0.30–5.0 m` | `preprocessing.image`, `phase1.hydra_output.depth_range_filter`, `phase1.object_geometry`, Hydra input `min_range`/`max_range` |
| Hydra input topics `/rsg/hydra/*` | `phase1.topics.hydra_*` and `receiver.ns` / `sensor.ns` in the Hydra input file |
| Label and risk topics | `phase1.semantic_labeling.result_topic`, `phase1.risk_vlm.result_topic`, and the fuser topics |
| Dynamic-object half-life | `phase1.persistent_tracking.dynamic_track_expiry_half_life_sec` and the fuser `dynamic_presence_half_life_sec` |
| Slot count | `phase1.persistent_tracking.slots.count` and the Hydra label space |
| RAP store | `phase1.rap.storage_path` and `RSG_RAP_STORAGE_PATH` |
| Contour colour | `phase1.semantic_crop.target_contour_rgb` and the wording of the VLM prompt |
| Per-dataset state | `session_persistence.state_path`, `rap.storage_path`, and the launch argument `dataset` |

---

## 11. Known pitfalls in the YAML

- Some keys are never read: the top-level `debug:` block, `phase1.metadata.include_VLM_unknowns` (the code expects `include_unknown_objects`), and the `diagnostics.log_*` / `save_tracking_crops` sub-keys. Only `diagnostics.enabled` and `log_tracking` have an effect. Each of these keys is marked "Not read" in its inline comment.
- `phase1.persistent_tracking.continuation_max_age_sec` appears twice in the pipeline files (same value). YAML keeps the last occurrence.
- `phase1.rap.backend` silently falls back to the dummy backend for any unrecognised name.
- `phase1.vlm.border_penalty` is capped at 0.25 by the loader.
