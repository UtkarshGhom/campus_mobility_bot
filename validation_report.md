# Inspection and validation report

## Source GLB
| Item | Value |
|---|---|
| Size / exporter | 4.19 MB, THREE.GLTFExporter, glTF 2.0 |
| Nodes / meshes / mesh nodes | 570 / 430 / 469 |
| Object names | none (all unnamed), so buildings cannot be identified by name |
| Triangles | about 25k unique; about 167k with instances expanded |
| Instancing | EXT_mesh_gpu_instancing: 9 nodes, 1,730 instances (trees, poles, bushes) |
| Materials / textures | 179 / 31 embedded PNG; KHR_texture_transform tiling; unlit materials |
| Lights | 31 (26 point, 4 spot, 1 directional) |
| Coordinates / origin | Y-up; origin near campus centre |
| Ground | 360 x 420 m campus ground inside a 1200 x 1200 m plane |
| Vegetation / roads / hills | separate meshes |

## Conversion
- (x, y, z) -> (x, -z, y). 1 unit = 1 m (plausible from object sizes, NOT surveyed). True compass heading unverified.
- Output: visual 166,482 triangles in 80 submeshes, 31 textures; collision 125,468 triangles + ground box.
- No mesh simplification. Instances expanded, texture tiling baked into UVs, colour tints baked into textures.
- Exact exclusion counts: conversion_stats.json.

## Deliberate differences from the website
- Sky dome shader and star points: replaced by Gazebo sky.
- 21 line outlines (fully transparent): omitted.
- 5 plain white unlit boxes: omitted as click-target proxies (inferred; they hid textured roofs).
- Metallic/roughness not carried by COLLADA; surfaces look matte.
- Website point/spot lights replaced by one daytime sun.
- Kerbs, flat layers, distant hills, canopies, lamp heads: visual only.
- One green building shares its footprint with the athletics track and covers it. This is in the GLB and was kept.

## Phase 6 status
| Check | Status |
|---|---|
| XML well-formed (SDF, DAE, config) | passed |
| 31 texture paths resolve | passed |
| Orientation / textures, via a custom software renderer reading the DAE (preview.png) | passed, not a Gazebo render |
| Spawn clearance >= 3 m on collision map | passed |
| gz sdf -k, mesh and texture loading in Gazebo | NOT RUN |
| Collision behaviour, frame rate, WSL GPU | NOT RUN |

Gazebo was not available where the conversion was done. Run ./validate.sh and keep validation_runtime.log.
Points to watch: colour brightness, glass transparency, shadow/frame-rate cost.
