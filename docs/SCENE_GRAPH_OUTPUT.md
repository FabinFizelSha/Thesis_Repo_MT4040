# Using the scene graph output

The scene graph fuser produces the final result of the pipeline: Hydra's 3D scene graph (objects, places, rooms), combined with the label, mobility class, presence likelihood and risk of every object, and the relations between objects. This page explains how to obtain that result as a JSON file and how to use it. Back to the [README](../README.md).

## 1. Outputs of the fuser

| Output | Form | Use |
|---|---|---|
| **Scene graph JSON** | ROS topic `/rsg/scene_graph/graph_json` (`std_msgs/String`): the complete graph as one JSON document, published every 5 s | **Downstream use**: risk reasoning, analysis, archiving |
| RViz markers | `/rsg/scene_graph/markers` (`MarkerArray`) | Live visualisation |
| Fused DSG | `/rsg/hydra/fused_dsg` (`hydra_msgs/DsgUpdate`, binary), only if `publish_fused_dsg: true` | ROS programs built on Hydra's scene-graph library (`spark_dsg`) |

The JSON contains everything shown in RViz plus the metadata behind it. It is the interface intended for further use. The fuser publishes it on the topic; it does not write files itself. Section 2 shows how to save it.

The topic keeps its last message (QoS reliable, transient local, depth 1), so a program that subscribes later still receives the current graph immediately. The update period is the fuser parameter `graph_json_period_sec` (default 5.0 s; `0` switches the JSON off).

## 2. Saving the scene graph as a JSON file

### 2.1 The final graph of a run

While the pipeline is running, typically just before stopping it, save the current graph with this short Python script (ROS sourced, run from any folder):

```python
# save_scene_graph.py: write the current fused scene graph to scene_graph.json
import json
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

rclpy.init()
node = rclpy.create_node("scene_graph_snapshot")
qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                 durability=DurabilityPolicy.TRANSIENT_LOCAL)   # same QoS as the fuser
received = {}
node.create_subscription(String, "/rsg/scene_graph/graph_json",
                         lambda msg: received.setdefault("data", msg.data), qos)
while rclpy.ok() and "data" not in received:
    rclpy.spin_once(node, timeout_sec=1.0)

with open("scene_graph.json", "w") as f:
    json.dump(json.loads(received["data"]), f, indent=2)
print("saved scene_graph.json")
```

```bash
python3 save_scene_graph.py
```

Avoid `ros2 topic echo ... > file.json` for this: by default it shortens long strings to 128 characters, so the file would not be valid JSON.

### 2.2 The whole run (every update)

To keep the evolution of the graph, record the topic with a ROS 2 bag alongside the run:

```bash
ros2 bag record -o graph_run /rsg/scene_graph/graph_json
```

After the run, extract one JSON file per update with the `rosbags` library (installed by the install script):

```python
# extract_scene_graphs.py: one JSON file per scene-graph update from a recorded bag
import json
from pathlib import Path
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

bag = Path("graph_run")                        # folder created by ros2 bag record
out = Path("scene_graph_snapshots"); out.mkdir(exist_ok=True)

with AnyReader([bag], default_typestore=get_typestore(Stores.ROS2_JAZZY)) as reader:
    conns = [c for c in reader.connections if c.topic == "/rsg/scene_graph/graph_json"]
    for i, (conn, stamp_ns, raw) in enumerate(reader.messages(connections=conns), start=1):
        graph = json.loads(reader.deserialize(raw, conn.msgtype).data)
        (out / f"scene_graph_{i:05d}.json").write_text(json.dumps(graph, indent=2))

print(f"{i} snapshots written to {out}/ (the last one is the final scene graph)")
```

```bash
~/.venvs/rsg_thor/bin/python3 extract_scene_graphs.py
```

## 3. The JSON format

One document holds one complete scene graph:

```text
{
  "event": "hydra_rap_fuser_graph",
  "frame_id": "odom",                  coordinate frame of all positions (metres)
  "stamp": {"sec": ..., "nanosec": ...},
  "sequence_number": 412,              Hydra update the graph was built from
  "node_count": 85, "edge_count": 143,
  "nodes": [ ... ],
  "edges": [ ... ],
  "projection": { ... }                statistics of the place/room association (diagnostic)
}
```

### 3.1 Nodes

Every node has:

| Field | Meaning |
|---|---|
| `id` | Numeric node ID (as a string); used by `edges` and `neighbours` |
| `symbol` | Readable Hydra ID, e.g. `O12` for an object |
| `layer` | `object`, `place`, `room`, `building` |
| `position` | 3D position in `frame_id`, in metres |
| `display_position` | Position as drawn in RViz (places +10 m, rooms +20 m in z); use `position` for analysis |
| `bbox` | `center` and `size` of the bounding box, if available |
| `neighbours` | IDs of the nodes connected in Hydra's graph |
| `is_active` | `true` while the node is inside Hydra's active mapping window |
| `dsg_metadata` | All metadata stored on the node in the scene graph |

**Object nodes** additionally have:

| Field | Content |
|---|---|
| `semantic` | `label`, `confidence`, `mobility_class` (`static` / `dynamic` / `unknown`), `mobility_confidence`, `object_detail` (short description of the visible state, e.g. `display_on`), `source` (`vlm` or `rap`), `slot_id`, `centroid`, `bbox_min` / `bbox_max`. `null` if the object has no label yet. |
| `presence` | `confidence` (presence likelihood, 1 = observed now, decays while unobserved), `state`, `age_sec`, `last_observed_timestamp_sec`, `persistent_track_id`, `is_restored` (from a previous session) |
| `risk` | `risk_score` (−1 … 1) and `risk_factors`, only when the risk VLM is enabled |
| `parent_place` | ID of the place the object belongs to (`parent_place_origin`: from Hydra, or derived by the fuser) |
| `display` | Label text, colour and size used in RViz |

**Place nodes** have `parent_room` (and `parent_room_origin`); **room nodes** have a display label such as `Room1`.

### 3.2 Edges

| Field | Meaning |
|---|---|
| `source`, `target` | Node IDs |
| `type` | `room_place_hierarchy` (place in room), `place_object_membership` (object at place), `place_connectivity` (free-space link), `native_object_object`, `native_room_room` (Hydra adjacency), `derived_object_contact` (two objects touch), `derived_object_segment` (two segments of one large object) |
| `origin` | `native_hydra_edge`, or how the fuser derived it (`derived_mesh_validated_local_place`, `derived_visible_neighbour_room`) |
| `length_m` | Length of the edge in the display |

## 4. Examples

Load the graph and list the labelled objects:

```python
import json

graph = json.load(open("scene_graph.json"))
nodes = {n["id"]: n for n in graph["nodes"]}
objects = [n for n in graph["nodes"] if n["layer"] == "object" and n.get("semantic")]

for obj in objects:
    s, p = obj["semantic"], obj.get("presence") or {}
    print(f'{obj["symbol"]:6} {s["label"]:20} conf={s["confidence"]:.2f} '
          f'{s["mobility_class"]:8} presence={p.get("confidence", 0):.2f} at {obj["position"]}')
```

Objects that touch each other (e.g. as input for "object on table" reasoning):

```python
for e in graph["edges"]:
    if e["type"] == "derived_object_contact":
        a, b = nodes[e["source"]], nodes[e["target"]]
        label = lambda n: (n.get("semantic") or {}).get("label", "unlabelled")
        print(label(a), "<->", label(b))
```

Room of each object (object → place → room):

```python
def room_of(obj):
    place = nodes.get(obj.get("parent_place"))
    room = nodes.get(place.get("parent_room")) if place else None
    return room["display"]["label"] if room else None

for obj in objects:
    print(obj["semantic"]["label"], "in", room_of(obj))
```

Dynamic objects that are currently present:

```python
present_dynamic = [o for o in objects
                   if o["semantic"]["mobility_class"] == "dynamic"
                   and (o.get("presence") or {}).get("confidence", 0) > 0.5]
```

## 5. Viewing a saved file

A saved file can be displayed in RViz without running the pipeline:

```bash
python3 debug/graph_json_viewer.py scene_graph.json
```

Set RViz's fixed frame to `graph_json_view` and add the topic `/rsg/graph_json_viewer/markers`. With `--live`, the viewer follows the running pipeline instead of a file.

## 6. Notes

- **Geometry:** the JSON holds positions and bounding boxes of the nodes, not the reconstructed mesh.
- **Labels arrive later than geometry:** an object appears in the graph as soon as Hydra creates it, but its `semantic` field stays `null` until the VLM has labelled it. Save the graph at the end of a run to get the most labels.
- **Presence decays:** `presence.confidence` depends on the time of the snapshot. Objects are never removed because of decay; confirmed dynamic objects are removed once they have been unobserved for a while.
- **Only visible layers** are exported, as configured in the fuser (`show_objects`, `show_places`, `show_rooms`, ...).
