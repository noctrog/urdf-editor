---
name: urdf-editor
description: Inspect, edit, validate, analyze, and render URDF/Xacro robot models via the urdf-editor CLI and live GUI bridge. Use when creating, modifying, validating, checking self-collisions on, or rendering URDF/Xacro robots.
---

# URDF Editor Agent Workflow

`urdf-editor` has two explicit modes — do not mix them:
- **Headless CLI** (`urdf-editor <command> ...`): operates on `.urdf`/`.xacro` files on disk (or `--new`) without opening a visible window, including windowless PNG capture via `render`.
- **Live GUI Bridge** (`urdf-editor live <command> ...`): drives a running `urdf-editor` instance over local IPC with undoable edits and offscreen PNG renders (supports `--agent-bridge --headless` for a persistent hidden background session).

## Conventions & Semantics

- **Units & frames:** meters, radians, kg, kg*m^2, Z-up, URDF fixed-axis XYZ / intrinsic ZYX RPY. `--new` creates a root link named `base_link`. Joint position `q = 0` corresponds to the joint's `<origin>`.
- **Camera axes (`render`):** `front` looks from `+X` toward origin (screen-right is `+Y`); `back` from `-X` (screen-right `-Y`); `right` from `-Y` (screen-right `+X`); `left` from `+Y`; `top` from `+Z` (screen-right `+X`); `iso` from `(+1, -1, +1)`.
- **Pose files (`--pose`):** prefer JSON (`{"shoulder_joint": 0.4}` or `{"joints": {"shoulder_joint": 0.4}}`); strict flat YAML (`shoulder_joint: 0.4`) is also supported for ROS/GUI compatibility. Malformed values, duplicate keys, unknown, non-articulated, or mimic-driven joints are rejected (command the mimic leader joint instead, e.g. `left_finger: 0.02`); out-of-range values are clamped to joint limits with a warning in `warnings`. For `set-pose`, pass `--strict` / `"strict": true` to reject unknown, fixed, or mimic joints atomically.
- **Exit codes & JSON flags:**
  - `0`: command succeeded and semantic checks passed.
  - `1`: command error, IPC error, or semantic check failed (`validate` / `self-collision` return `ok: true, check_passed: false` with full JSON diagnostics on `stdout`, in both headless and `live` modes). Always inspect `stdout` JSON even on exit `1`.
  - `2`: CLI flag/usage error on `stderr`.
  - Headless document command JSON envelopes (including early `load_failed` / `pose_failed` errors) always include `output_written: true|false` reflecting actual disk writes (failed batches never write the final URDF, though earlier completed `render` steps may have written PNGs; `--dry-run` forbids all writes). Discovery commands (`capabilities`, `skill`) emit standalone outputs outside the document envelope.

## Workflow

1. **Discover exact schemas and instances:**
   - Run `urdf-editor capabilities` for complete nested `types` (`geometry`: `box|cylinder|sphere|mesh`; `compound_shape`: `capsule|rounded_box|label`; `visual_patch_op`: `append|update|remove`; `origin`; `link_patch`; `joint_patch`), `command_args`, `camera_axes`, and limits, or `urdf-editor skill` to print this workflow guide.
   - For a live bridge, launch with `urdf-editor --agent-bridge [--headless] [path/to/robot.urdf] &`, discover its PID with `urdf-editor live list [--pid <pid>]`, target explicitly with `--pid <pid>` (or `URDF_EDITOR_PID`), and stop a hidden background bridge with `kill -TERM <pid>` when done.

2. **Inspect before editing:**
   - Live: `live status`, `live tree`, `live get-link --link <name>`, `live get-joint --joint <name>`, `live get-transform --link <name>`, `live bounds`, `live get-pose`.
   - Headless: `tree <file>`, `get-robot <file>`, `get-transform <file> --link <name>`, `validate <file> --strict`, `self-collision <file>`.

3. **Apply minimal edits:**
   - **Pass `--expected-doc <document_id> --expected-rev <document_revision>`** on live mutations so concurrent user edits fail with `conflict`.
   - Use `batch` (`--file` or `--stdin`, add `--summary` / `"summary": true` on large batches to omit bulky per-step mutation echoes while keeping read-only, preview, and `clone-subtree`/`mirror-subtree` name maps): headless `batch` loads once and writes the final URDF atomically only if all steps and checks pass (`stop_on_check_failure` defaults to `true`); any `render` step publishes its PNG when reached.
   - Headless mutations require `-o <out.urdf>` (with `--overwrite` to replace), `--in-place` (`.urdf`/`.xml` only, never `.xacro`), or `--dry-run`.
   - Use `add-compound` to expand `capsule` (3 primitives along local Z; `length` is cylindrical length between sphere centers, total length is `length + 2*radius`), `rounded_box` (23 primitives matching exact outer `size`), or vector-stroke `label` (1–64 chars, ≤512 strokes, lowercase normalized to uppercase, A–Z/0–9/`- _ . : / +`, at least one visible char, in local XY with `+X` right, `+Y` up, `+Z` thickness, `visual` only) into standard URDF primitives as one atomic undoable command. Pass an existing global `--material` (create with `material-add` first).
   - Use `clone-subtree` to duplicate an authored limb under the same parent (pass optional `--find`/`--replace` and `--xyz`/`--rpy` or JSON `origin` to rename and position the clone in one step; otherwise appends `_copy`, and always returns `root_joint`, `root_link`, `link_map`, and `joint_map`) and `mirror-subtree` to reflect across `x`/`y`/`z` (reflects origins, joint axes, inertias, and returns explicit old→new name maps). For `continuous` joints, `<limit>` specifies only `effort` and `velocity` (`lower`/`upper` are omitted in exported XML and `null` in JSON; position bounds apply only to `revolute`/`prismatic`).
   - `compute-inertia` and `fit-collision` preview by default; pass `--apply` to write to the link. `compute-inertia` supports `--all` or `--indices 0,1,...` (with optional `--mass-fractions f0,f1,...` summing to 1.0) to combine non-overlapping shapes via the parallel-axis theorem. Potentially overlapping primitives (such as `capsule` or `rounded_box` expansions; cylinders/meshes use OBB bounds) set `overlap_detected: true` (and `overlap_is_approximate: true` for OBB bounds) with a warning because additive inertia double-counts overlapping volume — for exact mass properties use a closed mesh, non-overlapping parts, or analytical inertial values (`fit-collision` fits one visual as a bounding approximation).

4. **Verify numerically and visually:**
   - Run `validate --strict` and `self-collision` (pass `--min-tested-pairs N` / `"min_tested_pairs": N` to require at least `N` non-adjacent link pairs tested; cylinders and meshes use OBB bounds). `result.collision_free` reflects observed geometry (`pairs` empty and `complete: true`), `result.meets_min_tested_pairs` reflects coverage, and top-level `check_passed` combines both. Each colliding link pair reports its deepest overlapping shape contact in `result.contacts` (`collision_index_a`/`collision_index_b`, `penetration_depth` in meters, unit separation `normal` from `link_a -> link_b`, and `contact_point`).
   - Capture PNG screenshots via `urdf-editor render robot.urdf -o /tmp/check.png [--pose pose.json] [--overwrite] --view iso` (or `live render`). Offscreen renders auto-enable 2× supersampling (SSAA) when `2*tile <= 4096`; pass `--no-aa` / `"supersample": false` to disable or `--aa` / `"supersample": true` to require 2× (response JSON reports the applied integer factor `"supersample": 1 | 2`).
   - Multi-view capture in one pass: pass `--views iso,front,right,back` to render a labeled contact sheet (default `640x480` tiles, total sheet `<= 4096x4096`, shared orthographic scale with `--ortho`) or include `{view}` in `-o /tmp/check_{view}.png` to write separate per-view files.
   - Framing controls: `--ortho` (with optional `--ortho-height <m>`, which overrides `--margin` and emits `ortho_height` without `fovy` in `camera` JSON) or `--persp` (with optional `--fov <deg>`), `--margin` in `[0.0, 0.45)` (default `0.08`), `--bg <#RRGGBB[AA]|r,g,b[,a]>`, `--focus <link>`, `--eye x,y,z [--target x,y,z]`, `--overlays visuals,collisions,frames,inertials,grid,xray,self-collisions` (default: `visuals,frames,grid`; pass `--overlays visuals` for a clean render without grid/axes), `--size WxH` (64–4096). Check `result.framing` (or `result.views[i].framing`) `clipped`, `clipped_edges` (`left|right|top|bottom|near|far`), and `warnings` (missing meshes or ignored framing options) to detect cropped or missing geometry numerically.

5. **Save only when requested:**
   - Live edits stay unsaved (undoable with `Cmd/Ctrl+Z`) until `urdf-editor live save [path]`.
   - Never overwrite `.xacro` sources with expanded XML.

## Complete Minimal Batch Example (`urdf-editor batch --new bot --file build.json -o bot.urdf --summary`)

```json
{
  "summary": true,
  "commands": [
    {"cmd": "material-add", "args": {"name": "ivory", "rgba": [0.92, 0.91, 0.87, 1.0]}},
    {
      "cmd": "update-link",
      "args": {
        "link": "base_link",
        "patch": {
          "visuals": [{"op": "append", "geometry": {"type": "box", "size": [0.24, 0.30, 0.36]}, "material": "ivory"}],
          "collisions": [{"op": "append", "geometry": {"type": "box", "size": [0.24, 0.30, 0.36]}}]
        }
      }
    },
    {
      "cmd": "add-joint",
      "args": {
        "parent": "base_link",
        "name": "left_shoulder",
        "child_link": "left_arm",
        "type": "revolute",
        "origin": {"xyz": [0.0, 0.18, 0.12], "rpy": [0.0, 0.0, 0.0]},
        "axis": [0, 1, 0],
        "limit": {"lower": -1.57, "upper": 1.57, "effort": 25.0, "velocity": 2.0},
        "dynamics": {"damping": 0.2, "friction": 0.05},
        "child_visuals": [{"origin": {"xyz": [0.0, 0.0, -0.15]}, "geometry": {"type": "cylinder", "radius": 0.04, "length": 0.30}, "material": "ivory"}]
      }
    },
    {"cmd": "fit-collision", "args": {"link": "left_arm", "visual_index": 0, "shape": "copy", "apply": true}},
    {"cmd": "compute-inertia", "args": {"link": "base_link", "from": "collision", "index": 0, "mass": 8.0, "apply": true}},
    {"cmd": "compute-inertia", "args": {"link": "left_arm", "from": "collision", "index": 0, "mass": 1.5, "apply": true}},
    {"cmd": "mirror-subtree", "args": {"link": "left_arm", "axis": "y", "find": "left_", "replace": "right_"}},
    {"cmd": "validate", "args": {"strict": true}},
    {"cmd": "self-collision", "args": {}}
  ]
}
```

Run `urdf-editor --help`, `urdf-editor live --help`, or `urdf-editor capabilities` for all flags and nested schemas.
