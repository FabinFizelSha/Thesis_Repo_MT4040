# Modifications to Hydra

The vendored Hydra packages in `src/` were changed for this project. This page lists every change and why it was made. Back to the [README](../README.md).

## Where the changes are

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

## What was changed


Hydra ([MIT-SPARK/Hydra](https://github.com/MIT-SPARK/Hydra), package `hydra` 2.0.0, and [MIT-SPARK/Hydra-ROS](https://github.com/MIT-SPARK/Hydra-ROS), package `hydra_ros` 1.0.0) is included in `src/` and was modified for this project as described below.

**Changes that affect every run (active in the evaluated configuration)**

| Change | Files | Reason |
|---|---|---|
| **Slot-only label space** | `src/hydra/config/label_spaces/rsg_slot_only_frozen_label_space.yaml` (identical copy in `src/rsg/config/hydra/`, which is the one the launch file passes) | 10 001 labels, IDs 1–10000 all object labels. Hydra receives physical-object slot IDs from Phase 1 instead of class IDs, so every tracked object becomes its own Hydra object node. |
| **Background label is not integrated into the TSDF** | `src/hydra/src/reconstruction/semantic_integrator.cpp` | Label 0 only means that Phase 1 has not (yet) tracked the pixel. Previously it accumulated "background" votes in the voxels, and since the votes never decay, an object segmented later (e.g. after 50 frames) could never out-vote them and never formed a node. Label 0 is now skipped; competition between real labels is unchanged. |
| **Bounded, non-blocking input queues** | `src/hydra/src/input/input_module.cpp`, `src/hydra_ros/hydra_ros/include/hydra_ros/input/image_receiver.h`; limits `active_window.max_input_queue_size` (dataset config) and `max_receiver_queue_size` (Hydra input config), both 5 | Upstream queues were unbounded with blocking `push()`. When reconstruction fell behind, a backlog built up for the whole run and shutdown time grew with run length. When a queue is full, the incoming input is now dropped with a warning instead of blocking, so Hydra keeps up in real time. |
| **Dataset configurations** | `src/hydra/config/datasets/uhumans2.yaml` (retuned), `openloris.yaml` (new), `uhumans2_apartment.yaml` (new) | uHumans2: voxel size 0.10 → 0.05 m, mesh resolution 0.02 → 0.005, `objects.min_cluster_size` 40 → 50, `full_update_separation_s` 0.2 → 0.4, `enable_node_merging` true. OpenLoRIS (based on `d455_outdoor.yaml`): voxel size 0.03 m, MLE semantic integrator, `min_cluster_size` 14, loop-closure optimisation on, indoor-scale place parameters. `uhumans2_apartment` is a copy of `uhumans2` with its own memory namespace. |
| **Longer shutdown timeout** | `src/hydra_ros/hydra_ros/launch/hydra.launch.yaml` (`sigterm_timeout: 120.0`) | Hydra saves its map only at shutdown. With the default 5 s, the process was killed before the save finished. |

**Map saving and multi-session resume** (see [MAP_PERSISTENCE.md](MAP_PERSISTENCE.md))

Upstream Hydra saves its output at shutdown, and its back end has a `loadState` function, but the ROS pipeline never loads a saved map. These changes make Hydra start from the map saved by a previous run. They are switched on together with Phase 1's tracker persistence (`phase1.persistent_tracking.session_persistence.enabled`; when it is `false`, the launch file passes `load_state_path:=none`). They were used in the revisit experiment and are off in the reported runs.

| Change | Files |
|---|---|
| New launch/config arguments `load_state_path`, `resume_reset_trajectory`, `enable_object_merging` | `hydra.launch.yaml`, `hydra_ros_pipeline.{h,cpp}` |
| Load the saved DSG, drop the old trajectory nodes, mark restored nodes as archived (so that re-observed objects merge into them), seed the front-end mesh | `src/hydra_ros/hydra_ros/src/hydra_ros_pipeline.cpp` |
| Restore the mesh with correct mesh-delta offsets, optionally without the deformation graph | `src/hydra/src/backend/backend_module.cpp` (`loadState`) |
| Continue node-ID counters after the restored IDs (a collision silently dropped new geometry) | `graph_builder.{h,cpp}`, `mesh_segmenter.{h,cpp}`, `place_2d_segmenter.{h,cpp}`, `frontier_extractor.{h,cpp}` |
| Save the volumetric map at shutdown | `active_window_module.{h,cpp}` |
| Log object-merge proposals at the default verbosity (diagnoses duplicates after a resume) | `src/hydra/src/backend/update_objects_functor.cpp` |

**Build and stability fixes**

| Change | Files |
|---|---|
| ROS 2 Jazzy port: `cv_bridge/cv_bridge.h` → `.hpp` | 2 files in `hydra_ros`, 7 in `semantic_inference_ros` |
| Executable bit on `odom_to_tf` | `src/hydra_ros/hydra_ros/app/odom_to_tf` |
| A marker publisher created during Ctrl-C raced ROS context shutdown and aborted the process; the publish is now skipped in that case | `src/ianvs/ianvs/include/ianvs/lazy_publisher_group.h` |
