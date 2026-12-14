# `rsg`: Risk Scene Graph ROS 2 package

This package contains everything written for the thesis:

- `rsg_preprocessor` (Python): RGB-D + CameraInfo + odometry → synchronised `RsgFrame`.
- `rsg_phase1_semantic_coordinator` (Python): NanoSAM segmentation, 3D geometry, persistent slot tracking, Hydra input images, and asynchronous VLM labelling (RAP and risk VLM optional).
- `rsg_scene_graph_fuser` (C++): fuses Hydra's DSG with the Phase 1 labels, mobility, presence and risk; publishes RViz markers and a JSON snapshot of the scene graph.

Hydra, the llama.cpp VLM servers and ChromaDB are external processes that the launch files start.

Documentation lives at the repository root:

- [`../../README.md`](../../README.md): overview and documentation index
- [`../../docs/ARCHITECTURE.md`](../../docs/ARCHITECTURE.md): architecture and what is implemented in which file
- [`../../docs/HOW_TO_USE.md`](../../docs/HOW_TO_USE.md): running and extending the pipeline (SAM, VLM, prompts, RAP, risk VLM, datasets)
- [`../../docs/CONFIGURATION.md`](../../docs/CONFIGURATION.md): the important configuration parameters

## Build and launch

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select rsg --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash

ros2 launch rsg rsg_all.launch.py           # 3 nodes + VLM/risk/Chroma servers + Hydra + RViz
ros2 launch rsg rsg_full_stack.launch.py    # same, without Hydra
ros2 run rsg rsg_play_uhumans2              # bag replay (separate terminal)
```

The notes in `docs/` and `nodes/*.md` were written during development; see Section 3 of [`docs/ARCHITECTURE.md`](../../docs/ARCHITECTURE.md) for how current they are.
