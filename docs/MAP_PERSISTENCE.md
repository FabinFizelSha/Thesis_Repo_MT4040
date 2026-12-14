# Saving the map and resuming a session

Back to the [README](../README.md).

The system can keep its map across runs. At shutdown it saves what it has built; at the next start it loads it again. A robot that returns to a known environment then continues the existing scene graph: already mapped objects keep their identity and label, and are not sent to the VLM again.

## What is saved

Everything is stored under `memory/` (ignored by git; see [`memory/README.md`](../memory/README.md)):

| Store | Content | Written by |
|---|---|---|
| `memory/tracker/phase1_tracker_state*.json` | Every Phase 1 track: 3D box, centroid, local segments with their Hydra slot IDs, label, confidence, accumulated label evidence, mobility, and the ID counters | Phase 1 at shutdown (`tracker_state_store.py`) |
| `memory/hydra/<dataset>/` | Hydra's scene graph with mesh (`backend/dsg_with_mesh.json`), deformation graph, volumetric map (TSDF + semantics) and logs | Hydra at shutdown |
| `memory/rap/` | RAP visual memory (Chroma) and its audit log | Phase 1 whenever RAP stores a VLM result |

## What happens on resume

- **Phase 1:** restores all tracks. Saved timestamps are shifted one day into the past, so restored objects are matched with the *revisit* association thresholds. Restored labels are not sent to the VLM again; they are republished to the fuser when the object is seen again.
- **Hydra:** loads the saved graph and mesh and marks the restored nodes as archived, so re-observed objects merge into them. It continues the node IDs after the restored ones, and by default drops the old trajectory (`hydra_resume_reset_trajectory`). See [HYDRA_MODIFICATIONS.md](HYDRA_MODIFICATIONS.md).
- **Fuser:** draws restored objects at full opacity until they are seen again, and collapses duplicate Hydra nodes that share a slot.

## How to use it

One switch in the pipeline config (`rsg_pipeline*.yaml`) controls both Phase 1 and Hydra:

```yaml
phase1:
  persistent_tracking:
    session_persistence:
      enabled: true
```

To start over from an empty map:

```bash
python3 clear_memory.py            # or --tracker / --hydra / --rap for one store; --dry-run to preview
```

`rsg_all.launch.py` reads the same switch: when it is `false`, Hydra is started with `load_state_path:=none`. The saved state is kept per dataset (`dataset:=` launch argument and a separate `state_path` per pipeline config), so one dataset's map is never loaded into another.

## Result

In the revisit experiment (uHumans2 office, five consecutive sessions, `debug/revisit_experiment/`), sessions 2–5 recognised 199 of 204 re-encountered objects as revisits (97.5 %), and VLM calls dropped from 28 in session 1 to 11, 5, 2 and 1 in sessions 2–5. The reported thesis runs keep the feature off so that every run starts from the same empty state.
