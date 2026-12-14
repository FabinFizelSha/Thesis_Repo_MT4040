# Architecture and code map

How the RSG pipeline is structured, and which file implements what. Back to the [README](../README.md).

## 1. System overview

```text
                     ┌──────────────────────── rsg package ─────────────────────────┐
 RGB, depth,         │                                                              │
 CameraInfo, odom ──►│ rsg_preprocessor ──/rsg/preprocessed/frame──►                │
 (rosbag or camera)  │                         rsg_phase1_semantic_coordinator      │
                     │                           │  SAM → 3D geometry → tracking    │
                     │                           │  → slot images (every frame)     │
                     │                           │  RAP / VLM / risk-VLM workers    │
                     │                           │  (asynchronous, by track ID)     │
                     │            /rsg/hydra/{rgb,depth,semantic,...}               │
                     │                           ▼                                  │
                     │                      ┌─────────┐ /hydra/backend/dsg          │
                     │                      │  Hydra  │──────────────┐              │
                     │                      └─────────┘              ▼              │
                     │  /rsg/objects/semantic_label_result ──► rsg_scene_graph_fuser│
                     │  /rsg/objects/risk_result           ──►   (C++)            ──┼──► /rsg/scene_graph/markers (RViz)
                     │  /rsg/objects/active_local_segments ──►                      │──► /rsg/scene_graph/graph_json
                     └──────────────────────────────────────────────────────────────┘
 External processes started by the launch files: llama.cpp VLM server (:8000),
 risk-VLM server (:8100), ChromaDB (:8001), Hydra + Hydra visualiser + RViz.
```

### 1.1 The three project nodes

| Node | Language | Entry point | Responsibility |
|---|---|---|---|
| `rsg_preprocessor` | Python | `src/rsg/nodes/preprocessor.py` | Synchronises RGB and depth, caches CameraInfo, interpolates odometry to the RGB timestamp, composes the camera pose from the base pose and a fixed extrinsic, validates the frame and publishes one `RsgFrame`. |
| `rsg_phase1_semantic_coordinator` ("Phase 1") | Python | `src/rsg/nodes/phase1.py` | Segmentation, 3D geometry, persistent tracking, slot assignment, Hydra input images, and the asynchronous labelling (RAP, VLM, risk VLM) of each track. |
| `rsg_scene_graph_fuser` | C++ | `src/rsg/nodes/fuser_*.cpp` | Subscribes to Hydra's DSG. Attaches the final label, mobility, `object_detail`, presence decay and risk to each object node by slot ID. Derives contact and segment edges, room–place and object–place completion, and publishes markers, a status message and a periodic JSON export. |

### 1.2 Key design decisions (and where they live in the code)

| Decision | Implemented in |
|---|---|
| **Slot-only Hydra label space.** Hydra receives no class names, only stable slot IDs (`1..10000`, 16-bit image). Each slot belongs to exactly one physical object or local segment, and the label is attached later in the fuser, joined on slot ID. | `config/hydra/rsg_slot_only_frozen_label_space.yaml`, `support/phase1/persistent_object_tracker.py`, `support/phase1/label_map_builder.py`, `fuser_overlays.cpp` |
| **Mapping is never blocked by labelling.** Every frame reaches Hydra immediately with its slot images. RAP, VLM and risk VLM run in worker threads, and their queues hold only track IDs. | `phase1.py` (threads), `phase1_pipeline/phase1_*_dispatch.py` |
| **Best-crop scheduling.** A track keeps improving its representative crop during a settling window. A worker freezes a snapshot of the crop only at dequeue time. | `phase1_pipeline/phase1_track_crop_registry.py`, `phase1_semantic_label_dispatch.py`, `phase1_vlm_dispatch.py` |
| **Evidence-quorum association.** A new mask continues an existing track only when several independent groups of evidence agree (accumulated 3D footprint, recent overlap, centroid, vertical, image IoU). Recent and revisit modes use different weights. | `support/phase1/persistent_object_tracker.py` (`_find_match`), `tracker_*.py` |
| **Local segments.** Large objects (walls, floors) are split into local Hydra slots of bounded extent, all owned by one physical object. | `support/phase1/tracker_local_segments.py` |
| **Structured VLM output.** The VLM returns JSON with `label`, `label_confidence`, `mobility_class`, `mobility_confidence` and `object_detail`. Each field is validated, and weak results are rejected. | `support/phase1/vlm_result.py` |
| **Mobility-aware presence.** Static objects fade with a 10-minute half-life, dynamic ones with 60 s. Confirmed dynamic tracks are deleted once their presence confidence is low. | `support/phase1/persistent_object_tracker.py`, `fuser_presence.cpp` |
| **Map saving and multi-session resume.** The tracker state (objects, slots, labels) and Hydra's map are saved at shutdown and restored at the next start, so a revisited environment is recognised instead of being mapped again ([MAP_PERSISTENCE.md](MAP_PERSISTENCE.md)). | `support/phase1/tracker_state_store.py`, `src/hydra_ros/.../hydra_ros_pipeline.cpp`, Hydra changes in [HYDRA_MODIFICATIONS.md](HYDRA_MODIFICATIONS.md) |
| **Loop-closure re-anchoring.** Cached tracks are moved with the correction when `map→odom` jumps, so re-observed objects re-associate instead of duplicating. | `support/phase1/loop_closure.py`, `tracker_reanchor.py` |

## 2. Code map: what is implemented where

### 2.1 Workspace layout

All code is in one colcon workspace. `src/rsg` is the project package; Hydra and its dependencies are vendored next to it, and Hydra was modified (details in [HYDRA_MODIFICATIONS.md](HYDRA_MODIFICATIONS.md)).

```text
src/
├── rsg/                          the project package (tree below)
├── hydra/                        Hydra core (MIT-SPARK, v2.0.0), MODIFIED
│   ├── config/datasets/          uhumans2.yaml (retuned), openloris.yaml (new), uhumans2_apartment.yaml (new)
│   ├── config/label_spaces/      rsg_slot_only_frozen_label_space.yaml (slot-only label space)
│   ├── src/reconstruction/semantic_integrator.cpp   label 0 (unlabelled) is not integrated
│   ├── src/input/input_module.cpp                   bounded, non-blocking input queue
│   ├── src/backend/backend_module.cpp               resume: restore mesh + offsets
│   ├── src/backend/update_objects_functor.cpp       merge diagnostics (resume)
│   ├── src/frontend/graph_builder.cpp (+ mesh_segmenter, place_2d_segmenter, frontier_extractor)
│   │                                                resume: continue node IDs after restored ones
│   └── src/active_window/active_window_module.cpp   save the volumetric map at shutdown
├── hydra_ros/                    Hydra ROS 2 wrapper (MIT-SPARK, v1.0.0), MODIFIED
│   ├── hydra_ros/src/hydra_ros_pipeline.cpp         resume: load saved graph, archive nodes, seed mesh
│   ├── hydra_ros/include/hydra_ros/input/image_receiver.h   bounded, non-blocking receiver queue
│   ├── hydra_ros/launch/hydra.launch.yaml           resume/merging arguments, 120 s shutdown timeout
│   ├── hydra_msgs/, hydra_visualizer/               unmodified
├── ianvs/                        ROS utilities, small fix (shutdown race in lazy_publisher_group.h)
├── semantic_inference/           Jazzy include fix only (not used by the RSG launch files)
├── spark_dsg/, kimera_pgmo/, kimera_rpgo/, pose_graph_tools/, config_utilities/,
│   spatial_hash/, teaser_plusplus/          Hydra dependencies, unmodified
└── rsg_semantic_adapter/, rsg_dsg_visualizer_package/   legacy, not used by any launch file
```

The project package:

```text
src/rsg/
├── CMakeLists.txt, package.xml     ament_cmake package: builds the C++ fuser, the ROS messages,
│                                   installs the Python package "nodes" and the scripts
├── msg/                            RsgFrame, RsgHydraFrame, Phase1ClassificationResult, Phase1VlmResult
├── config/                         ALL runtime parameters (see CONFIGURATION.md)
│   ├── rsg_pipeline.yaml                    preprocessor + Phase 1, uHumans2 profile (default)
│   ├── rsg_pipeline_openloris.yaml          same, OpenLoRIS profile
│   ├── rsg_pipeline_no_semantics_test.yaml  SAM + VLM off, dummy fallback, diagnostics on
│   ├── rsg_scene_graph_fuser.yaml           fuser, uHumans2
│   ├── rsg_scene_graph_fuser_openloris.yaml fuser, OpenLoRIS
│   ├── rsg_pipeline_*_qos_overrides.yaml    rosbag replay QoS fixes (/tf_static, CameraInfo)
│   ├── hydra/rsg_phase1_input_*.yaml        Hydra ROS input wiring (reads Phase 1 outputs)
│   ├── hydra/rsg_slot_only_frozen_label_space.yaml   10 001-entry slot label space
│   └── rviz/rsg_hydra_rap_fused_scene_graph.rviz
├── launch/
│   ├── rsg_all.launch.py              everything: 3 nodes + VLM/risk/Chroma servers + Hydra + RViz
│   ├── rsg_full_stack.launch.py       3 nodes + VLM/risk/Chroma servers (no Hydra)
│   ├── rsg_hydra_from_phase1.launch.py Hydra, Hydra visualiser and RViz, fed by Phase 1
│   ├── RSG_pre_processor.launch.py, rsg_phase1.launch.py, rsg_fuser.launch.py   single nodes
├── scripts/                        installed executables
│   ├── rsg_preprocessor, rsg_phase1_semantic_coordinator   node entry points
│   ├── rsg_vlm_server               starts llama-server for phase1.vlm.active_profile
│   ├── rsg_risk_vlm_server          starts llama-server for phase1.risk_vlm.server
│   ├── rsg_play_uhumans2, rsg_play_openloris   ros2 bag play with --clock and QoS overrides
│   └── rsg_camera_info_keepalive    re-publishes a one-shot CameraInfo (OpenLoRIS)
├── nodes/                          all node source code (see 2.2–2.4)
├── tests/                          pure-Python unit tests (tracker, re-anchoring, crops, VLM validation, ...)
└── docs/                           design notes from development (see Section 3)
```

### 2.2 Preprocessor: `nodes/preprocessor.py` and `nodes/support/preprocessor/`

| File | Content |
|---|---|
| `preprocessor.py` | The node: subscriptions, RGB–depth `message_filters` synchronisation, pose association, frame validation, `RsgFrame` publication, optional camera TF broadcast |
| `config_loader.py` | `PreprocessorConfig.from_yaml()`: reads the `preprocessing:` block |
| `odom_buffer.py`, `imu_buffer.py` | Time-indexed buffers with nearest-sample or interpolated lookup |
| `transform_math.py` | RPY/quaternion/matrix helpers; base→camera extrinsic composition |
| `frame_validator.py`, `image_converter.py` | Resolution and depth checks; passthrough or single-pass depth conversion |
| `timing_excel_recorder.py`, `time_utils.py` | Timing workbook; stamp conversion |

### 2.3 Phase 1: `nodes/phase1.py`, `nodes/phase1_pipeline/`, `nodes/support/phase1/`

`phase1.py` contains the class `Phase1SemanticCoordinator`. It owns the queues and the worker threads, and it composes the stage objects listed below. The data flow inside one Phase 1 process is:

```text
frame_callback ─► frame FIFO ─► _segmentation_loop ─► 1-slot FIFO ─► _tracking_publish_loop
                                 (SAM backend)                       (geometry, association, slot images,
                                                                      Hydra publish, crop registry update,
                                                                      dispatch of settled tracks)
             settled track IDs ─► RAP queue ─► _rap_loop ─┬─ known  ─► semantic_label_result (+ risk queue)
                                  (only if rap.enabled)   └─ unknown ─► VLM queue
             (rap disabled) ─────────────────────────────────────────► VLM queue ─► _vlm_loop ─► semantic_label_result (+ risk queue)
                                                                                    risk queue ─► _risk_loop ─► risk_result
```

**Pipeline stages (`nodes/phase1_pipeline/`)**

| File | Class | Content |
|---|---|---|
| `phase1_segmentation.py` | `Phase1SegmentationStage` | Downscales the image, applies the optional depth filter and ROI crop, calls the SAM backend and scales the masks back to full resolution |
| `phase1_tracking.py` | `Phase1TrackingStage` | Wraps `PersistentObjectTracker` for one frame of masks |
| `phase1_publishing.py` | `Phase1PublishingStage` | Builds the Hydra RGB/depth/semantic/instance/CameraInfo messages and applies the depth-range filter |
| `phase1_track_crop_registry.py` | `Phase1TrackCropRegistry` | Keeps the best crop per unresolved track (quality scoring, revisions) |
| `phase1_semantic_label_dispatch.py` | `Phase1SemanticLabelDispatchStage` | Decides when a track is settled and sends it to RAP or VLM. Fans a final label out to every local segment of the track. Republishes restored labels. |
| `phase1_rap_dispatch.py` | `Phase1RapDispatchStage` | RAP queue and worker |
| `phase1_vlm_dispatch.py` | `Phase1VlmDispatchStage` | VLM queue and worker: crop-quality gate, retry pool (`max_vlm_attempts`), optional RAP memory write-back |
| `phase1_risk_vlm_dispatch.py` | `Phase1RiskVlmDispatchStage` | Risk queue and worker; yields to the object VLM |
| `phase1_local_segment_presence.py` | `Phase1LocalSegmentPresenceStage` | Per-frame heartbeat on `/rsg/objects/active_local_segments` |
| `phase1_semantics.py`, `phase1_crop_utils.py` | | Crop construction helpers |

**Support modules (`nodes/support/phase1/`)**

| Area | Files |
|---|---|
| Model backends (SAM, RAP, VLM, risk VLM) | `backends.py`: `DummySamBackend`, `RealSamBackend`, `NanoSamBackend`, `CustomSegBackend` (placeholder for a new segmentation model), `DummyRapBackend`, `RealRapBackend` / `_NativeVisualRAP`, `OpenAICompatibleVlmBackend`, `RiskVlmBackend`, and the factories `make_*_backend()` |
| Configuration | `phase1_config.py`: the `Phase1Config` dataclass (all defaults) and `from_yaml()` (YAML key → field mapping, profile merge) |
| VLM output validation | `vlm_result.py`: JSON extraction, confidence thresholds, mobility hints, risk-response validation |
| Crops shown to RAP and VLM | `semantic_crop.py`: target focus, dimmed grey context, cyan contour |
| 3D geometry | `object_geometry.py`: mask + depth + intrinsics + pose → centroid, AABB, volume |
| Persistent tracking | `persistent_object_tracker.py` (core, `_find_match`), `tracker_geometry.py`, `tracker_spatial_index.py`, `tracker_local_segments.py`, `tracker_semantic_evidence.py`, `tracker_labeling_lifecycle.py`, `tracker_reanchor.py`, `tracker_serialization.py` |
| Persistence and loop closure | `tracker_state_store.py`, `loop_closure.py` |
| Hydra label images | `label_map_builder.py` |
| RAP memory audit log | `rap_memory.py` |
| Legacy unknown-object tracker | `unknown_tracker.py` (only used on the old RAP-disabled path; inactive in the current dispatch) |
| Caches | `frame_cache.py` |
| Diagnostics (all gated by `phase1.diagnostics.enabled`) | `bbox_diagnostics.py`, `crop_evolution_tracker.py`, `tracking_quality_recorder.py`, `tracking_crop_manager.py`, `periodic_crop_diagnostics.py`, `frame_mask_overlay_diagnostics.py`, `vlm_test_diagnostics.py`, `rap_accuracy_diagnostics.py`, `risk_vlm_diagnostics.py` |
| Timing | `phase1_timing_recorder.py` (per-frame `frame_trace` CSV) |
| Offline analysis helpers | `bbox_analysis.py`, `analyze_tracking_overlaps.py` |

`nodes/support/workspace_paths.py` finds the workspace root at runtime and expands `${WORKSPACE_ROOT}` and `~` in every YAML string value.

### 2.4 Scene graph fuser: `nodes/fuser*.{hpp,cpp}`

| File | Content |
|---|---|
| `fuser.hpp`, `fuser_types.hpp` | Class declaration, shared types (overlays, presence, display model) |
| `fuser_core.cpp` | Constructor: all ROS parameters, subscriptions, publishers, render timer, `main()` |
| `fuser_ingestion.cpp` | Callbacks: Hydra `DsgUpdate`, semantic labels, active segments, risk results, `track_deleted` events |
| `fuser_model.cpp` | Builds a `SceneModel` snapshot from the local DSG clone |
| `fuser_overlays.cpp` | Matches cached labels to object nodes by slot ID (centroid tie-break when one slot has several labels) |
| `fuser_presence.cpp` | Presence-confidence decay (static/dynamic half-lives) |
| `fuser_spatial_index.cpp` | Place spatial hash and mesh wall index |
| `fuser_room_place.cpp` | Room–place completion by majority vote of the nearest visible rooms |
| `fuser_relations.cpp` | Object-contact and object-segment edges; their diagnostics dump |
| `fuser_projection.cpp` | Layered display projection (objects / places +10 m / rooms +20 m) |
| `fuser_object_markers.cpp`, `fuser_edge_markers.cpp` | RViz node and edge markers |
| `fuser_publishing.cpp` | Publishes markers, status and the optional fused DSG; writes `rsg_*` metadata (incl. `rsg_risk`) into the local graph |
| `fuser_json_export.cpp` | Periodic `/rsg/scene_graph/graph_json` snapshot |

### 2.5 Topics between the components

| Topic | Type | Producer → consumer |
|---|---|---|
| `/rsg/preprocessed/frame` | `rsg/RsgFrame` | preprocessor → Phase 1 |
| `/rsg/hydra/rgb/image_raw`, `/rsg/hydra/depth_registered/image_rect`, `/rsg/hydra/rgb/camera_info` | `sensor_msgs` | Phase 1 → Hydra |
| `/rsg/hydra/semantic/image_raw` | `Image` 16UC1 (slot IDs) | Phase 1 → Hydra |
| `/rsg/hydra/instance/image_raw` | `Image` 16UC1 | Phase 1 → Hydra |
| `/hydra/backend/dsg` | `hydra_msgs/DsgUpdate` | Hydra → fuser |
| `/rsg/objects/semantic_label_result` | `std_msgs/String` (JSON, reliable, depth 4096) | Phase 1 → fuser |
| `/rsg/objects/active_local_segments` | `std_msgs/String` (JSON) | Phase 1 → fuser |
| `/rsg/objects/risk_result` | `std_msgs/String` (JSON) | Phase 1 → fuser |
| `/rsg/scene_graph/markers` | `MarkerArray` | fuser → RViz |
| `/rsg/scene_graph/graph_json` | `std_msgs/String` (JSON, every 5 s) | fuser → downstream consumers ([SCENE_GRAPH_OUTPUT.md](SCENE_GRAPH_OUTPUT.md)), `debug/graph_json_viewer.py` |
| `/rsg/hydra/rap_fuser/status`, `/rsg/preprocessor/status`, `/rsg/phase1/object_detection/status` | `std_msgs/String` (JSON) | health and diagnostics |

The JSON payloads are described in [`HOW_TO_USE.md` §9](HOW_TO_USE.md#9-consuming-the-scene-graph-and-adding-new-annotations).

### 2.6 Other top-level folders

| Path | Content |
|---|---|
| `src/hydra`, `src/hydra_ros` (+ `hydra_msgs`, `hydra_visualizer`) | MIT-SPARK Hydra, **modified for this project**: see [HYDRA_MODIFICATIONS.md](HYDRA_MODIFICATIONS.md) |
| `src/spark_dsg`, `src/kimera_pgmo`, `src/kimera_rpgo`, `src/pose_graph_tools`, `src/config_utilities`, `src/spatial_hash`, `src/teaser_plusplus` | Upstream dependencies of Hydra, unmodified |
| `src/ianvs`, `src/semantic_inference` | Upstream dependencies of Hydra with small fixes ([HYDRA_MODIFICATIONS.md](HYDRA_MODIFICATIONS.md)) |
| `src/rsg_semantic_adapter`, `src/rsg_dsg_visualizer_package` | **Legacy** packages from an earlier architecture. They still build, but no current launch file uses them. |
| `memory/` | Data that persists across runs (tracker state, Hydra map, RAP Chroma store). Ignored by git; see `memory/README.md`. `clear_memory.py` empties it. |
| `debug/` | Experiment folders with scripts, reports and run outputs: `runtime_thor_experiment/` (Thor runtime benchmark), `prompt_optimisation_experiment/`, `object_detail_prompt_experiment/`, `revisit_experiment/`, `loop_closure_experiment/`, `fuser_object_relation_experiment/`, `risk_assessment_feature/DESIGN.md`, `graph_json_viewer.py`, ... |
| `experiments/` | Archived experiments: SAM optimisation, SAM backend PQ comparison, object-tracking optimisation (`FINAL_OPTIMIZED_CONFIG.yaml`), crop-scoring documentation, `PROFILE_DIFFERENCES_AND_NEW_SIMULATION_SETUP.md` |
| `VLM-Test-Session/`, `RAP-VLM crops/` | Crops and CSVs from VLM and RAP diagnostic sessions |
| `screen recordings/` | Demonstration videos |
| `ias_latex_template/` | Thesis report (LaTeX) |
| `Misc/` | Draw.io flow charts |
| `install_rsg_dependencies.sh`, `requirements-rsg.txt` | Installation of the pipeline-specific dependencies and models ([INSTALLATION.md](INSTALLATION.md)) |

## 3. Status of older documents in the repository

These files are development notes. Where they disagree with this document, the code and this document are correct.

| File | Status |
|---|---|
| `src/rsg/nodes/PHASE1_ARCHITECTURE.md`, `src/rsg/nodes/REFACTORING_GUIDE.md` | Written during the refactoring. File and class names are partly outdated (e.g. `segmentation.py` is now `phase1_segmentation.py`). |
| `src/rsg/docs/ARCHITECTURE.md` | Concept still correct. The dynamic half-life is now 60 s (it says two minutes), and `MOBILITY_AWARE_DECAY.md` no longer exists. |
| `src/rsg/docs/*` (others) | Notes on specific features (global assignment, lean preprocessor, Qwen3-VL-8B profile) |
| `DEPENDENCIES.md`, `install_system_dependencies.sh` | **Outdated.** They record the earlier development install on a Jetson AGX Orin (JetPack 6, ROS 2 Humble, CUDA 12.6). For the Thor setup, use [INSTALLATION.md](INSTALLATION.md). |
| `debug/**/README*.md`, `experiments/**` | Records of individual experiments |
