# era/viz: visual output

Only drawing: the control and the planning do not depend on it.

| File | Content |
|---|---|
| `scene.py` | `Scene`: the Swift window, lights, camera, the module on the ISS in the place of Nauka, fixtures (goal in green), cargo pads |
| `plots.py` | `save_map()`: map of the module (position along it, angle around it) with the walking graph, the planned steps and the cargo transfers |

## 3D parts

The arm and the module are drawn with the meshes of `meshes/` (made with the Blender script
in `blender/`).

## Open points
- plots of the experiments (time series, comparisons) will go in `plots.py`, with one style
  for all the figures of the report
