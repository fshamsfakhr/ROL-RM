# Add a tabletop object

For the supplied plate, add **one model and one YAML entry**. Launch generates
the geometry and searches for a grasp. Leave [sim_env.usd](../sim_env.usd) unchanged.

## Try a bundled model

The default scene loads four objects. Three additional models are already in
this folder. To try one, copy its indented entry from
[optional_objects.yaml](../../config/optional_objects.yaml) under the existing
`objects` key in [bringup.yaml](../../config/bringup.yaml). Keep one `objects`
key. [Rebuild and launch](../../../../README.md#run-the-fr3-example), then send
a goal using the new entry’s name. The tracker generates the geometry and
grasp parameters at startup.

To import a model of your own, follow the three steps below.

## 1. Add the model

Create a folder named after the object under `src/isaac_bringup/sim/assets/`.
Use a letter or underscore first, then letters, digits or underscores.

```text
sample_can/
├── model.glb        # One model, also accepts model.usd, model.usda or model.usdc
├── textures/        # Optional external textures referenced by USD
├── collision.usda   # Optional custom collision shapes
└── cad/             # Optional original CAD and source files
```

- **GLB** — Use a self-contained file. Isaac converts it on first launch and
  caches the USD and textures under `$XDG_CACHE_HOME/rol-rm/glb` or
  `~/.cache/rol-rm/glb`. Changing the file triggers a new conversion.
- **USD** — Export a single static object with a default prim or one root prim.
  Set the up axis and metres per unit. Use relative texture paths. Bringup
  supplies the rigid body, so export without an articulation or nested rigid bodies.
- **CAD** — Keep the original STEP, STL or other design files in `cad/`.
  Export a USD or GLB for simulation. The loader ignores the source files.

The loader uses embedded collision shapes or decomposes a mesh into convex parts. The apple and orange include their colliders in `model.usd`.
For a hollow or stepped object, add `collision.usda` in the
model's local coordinates, with a default prim and enabled USD collision shapes.
It replaces embedded colliders. See the [cup](tea_cup/) and [dispenser](soap_dispenser/).

<details>
<summary>Try the workflow with a simple cylinder</summary>

Save the following as `src/isaac_bringup/sim/assets/sample_can/model.usda`.
This single file is enough to test placement, collision and profile generation.

```usda
#usda 1.0
(
    defaultPrim = "Cylinder"
    metersPerUnit = 1
    upAxis = "Z"
)
def Cylinder "Cylinder"
{
    double height = 0.10
    double radius = 0.03
    uniform token axis = "Z"
    color3f[] primvars:displayColor = [(0.10, 0.32, 0.45)]
}
```

</details>

## 2. Define the workspace

Keep [tabletop_objects.yaml](../../../rgb_tracking/config/tabletop_objects.yaml)
as supplied for the demo plate. For a different horizontal support, match
`plate_top_z_m` to the top of the surface. Set `workspace.center_xy_m` and
`half_size_m` to the centre and half the side length of the square search area.
Use world coordinates in metres.

`survey_z_m` and `verify_z_m` set the scan and confirmation heights of the
finger marker. Keep the verification height above the model top plus
`hover_clearance_m`. These settings guide the arm and leave the USD geometry unchanged.

## 3. Register the object

Add the following entry **inside the existing `objects` mapping** in
[bringup.yaml](../../config/bringup.yaml). Choose a free place on the plate.

```yaml
  sample_can:
    xy_m: [0.23, 0.04]
    physics: {mass_kg: 0.15}
```

**`xy_m` sets the object’s initial position in Isaac Sim. The tracker estimates the object’s position from RGB images.**

Use world coordinates in metres. The loader sets Z from the bottom of the model and the top of the plate.

| Optional field | Purpose |
| --- | --- |
| `scale` | Size multiplier, scalar or `[x, y, z]` before yaw. Defaults to 1. |
| `yaw_deg` | Initial rotation about the vertical axis. Defaults to 0. |
| `asset` | Another folder name to reuse the same model. |
| `physics.static_friction`, `physics.dynamic_friction` | Defaults are 0.8 and 0.6. |
| `grasp_force_n` | Override the simulated per-finger force estimated from mass and friction. |
| `tracking` | Label mapping or [manual overrides](../../../rgb_tracking/README.md#model-geometry-and-overrides). |

YOLOE turns object keys into text prompts automatically. For example,
`sample_can` becomes “sample can”.
To describe the object more precisely or add a shorter action name, include
this optional line under the object.

```yaml
    tracking: {detector_classes: [metal can], aliases: [tin]}
```

Send `sample_can` or `tin` as the goal. The detector uses “metal can”.
[Rebuild and launch](../../../../README.md#run-the-fr3-example) after edits.
Check for `Loaded /World/sample_can` and the name in `Motion profiles`.
In the second sourced terminal, request a hover before adding `pick: true`.

```bash
ros2 action send_goal /object_tracking rgb_tracking/action/ObjectTracking '{object: sample_can}' --feedback
```

The loader caches scaled local surfaces and generated profiles in
`${XDG_CACHE_HOME:-~/.cache}/rol-rm/geometry`. Geometry or scale changes
regenerate the relevant entries. Keep the asset in its modelled resting
orientation and leave room for the open fingers. Remove a YAML entry to stop
spawning the object. The plate and island belong to the base scene.

## Check the wrist view

For the first test, keep just the new entry under `objects`. Once the arm
can hover over it, add the other objects back with space for the open fingers.
Leave a clear line of sight from the tilted wrist camera.

<a href="../../../../readme_assets/banana/occluded.png"><img src="../../../../readme_assets/banana/occluded.png" width="49%" alt="Wrist RGB with the sugar box hiding part of the banana"></a>
<a href="../../../../readme_assets/banana/wrist.png"><img src="../../../../readme_assets/banana/wrist.png" width="49%" alt="Example with the full banana visible inside the detection"></a>

**Stuck at `confirm`?** On the left, YOLOE detected the banana but the sugar
box hid part of its outline. The tracker needs the full silhouette for this
shape. Move the obstruction or adjust its `xy_m` and relaunch. If the box
covers only a label or one panel, try a more descriptive `detector_classes`
entry, such as `[paper box of sugar]` for `sugarbox`.
