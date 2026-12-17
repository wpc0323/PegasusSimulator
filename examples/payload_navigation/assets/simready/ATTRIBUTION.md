# Attribution — SimReady assets used by `examples/payload_navigation`

The following OpenUSD assets are included **unmodified** (full package folders,
including materials, textures and metadata) for visual decoration only:

| Local folder | Asset | Source | License |
|---|---|---|---|
| `safety_cone/` | NdotLight SimReady `safety_cone` | https://huggingface.co/datasets/NdotLight/SimReady_Assets/tree/main/safety_cone | CC BY 4.0 |
| `container_box/` | NdotLight SimReady `container_box` | https://huggingface.co/datasets/NdotLight/SimReady_Assets/tree/main/container_box | CC BY 4.0 |

- Dataset: **NdotLight SimReady_Assets** — https://huggingface.co/datasets/NdotLight/SimReady_Assets
  (downloaded via the mirror `https://hf-mirror.com/datasets/NdotLight/SimReady_Assets`).
- Authors: **NdotLight** (dataset publisher). Each asset's own
  `com.nvidia.simready.packaging.json` and `.metadata/` validation files are kept
  inside its folder.
- License: Creative Commons Attribution 4.0 International (CC BY 4.0) —
  https://creativecommons.org/licenses/by/4.0/
- Modifications: none to the asset files. At runtime, `sim/scene_builder.py`
  references them, assigns bounding-box-derived transforms and (best effort)
  removes physics APIs from the referenced prims so they act as pure scenery.

## How they are used in this project

- `safety_cone.usd`: four ground cones around the start/goal corners.
- `container_box.usd`: two ground cargo crates near start and goal.
- Both stay outside the start↔goal flight corridor, so they do not change the
  obstacle geometry, planning maps or reported metrics.
