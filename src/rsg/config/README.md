# Runtime configuration

The important parameters in these files are explained in [`docs/CONFIGURATION.md`](../../../docs/CONFIGURATION.md) at the repository root.

| File | Content |
|---|---|
| `rsg_pipeline.yaml` | Preprocessor (`preprocessing:`) and Phase 1 (`phase1:`) for the uHumans2 profile (default) |
| `rsg_pipeline_openloris.yaml` | Same, for the OpenLoRIS profile |
| `rsg_pipeline_no_semantics_test.yaml` | SAM and VLM off, dummy fallback and diagnostics on: plumbing test |
| `rsg_scene_graph_fuser.yaml`, `rsg_scene_graph_fuser_openloris.yaml` | Fuser ROS parameters (I/O, layers, presence decay, relations, marker style) |
| `rsg_pipeline_{uhumans2,openloris}_qos_overrides.yaml` | QoS overrides used by `rsg_play_*` for bag replay |
| `hydra/rsg_phase1_input_*.yaml` | Hydra ROS input wiring (reads the Phase 1 `/rsg/hydra/*` topics) |
| `hydra/rsg_slot_only_frozen_label_space.yaml` | Hydra label space: background 0 plus 10 000 object slots |
| `rviz/` | RViz layout |

Do not put learned RAP/VLM class labels into the Hydra label space. Hydra receives only stable slot IDs, and the fuser attaches the current label to each Hydra object by slot ID.
