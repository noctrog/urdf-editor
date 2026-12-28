---
name: urdf-editor
description: Inspect, edit, validate, analyze, and render URDF/Xacro robot models via the urdf-editor CLI and live GUI bridge. Use when creating, modifying, validating, checking self-collisions on, or rendering URDF/Xacro robots.
---

# URDF Editor Agent Workflow

`urdf-editor` has two explicit modes — do not mix them:
- **Headless CLI** (`urdf-editor <command> ...`): operates on `.urdf`/`.xacro` files on disk (or `--new`) without opening a visible window, including windowless PNG capture via `render`.
- **Live GUI Bridge** (`urdf-editor live <command> ...`): drives a running `urdf-editor` instance over local IPC with undoable edits and offscreen PNG renders (start a persistent hidden background session with `urdf-editor --headless [robot.urdf] &`, equivalent to `--agent-bridge --headless`).

## Conventions & Semantics

- **Units & frames:** meters, radians, kg, kg*m^2, Z-up, URDF fixed-axis XYZ / intrinsic ZYX RPY. `--new` creates a root link named `base_link`. Joint position `q = 0` corresponds to the joint's `<origin>`.
- **Camera axes (`render`):** `front` looks from `+X` (`az=0, el=0`, screen-right `+Y`); `back` from `-X` (`az=180, el=0`, screen-right `-Y`); `right` from `-Y` (`az=-90, el=0`, screen-right `+X`); `left` from `+Y` (`az=90, el=0`); `top` from `+Z` (`az=-90, el=90`, screen-right `+X`); `iso` from `(+1, -1, +1)` (`az=-45, el=35.26`).
- **Pose files (`--pose`):** prefer non-empty JSON (`{"shoulder_joint": 0.4}` or `{"joints": {"shoulder_joint": 0.4}}`); strict flat YAML (`shoulder_joint: 0.4`) is also supported for ROS/GUI compatibility. Pose files must contain at least one joint entry (empty `{}` or `{"joints": {}}` and mixing `"joints"` with sibling keys are rejected with `pose_failed`). Malformed values, duplicate keys, unknown, non-articulated, or mimic-driven joints are rejected (command the mimic leader joint instead, e.g. `left_finger: 0.02`); out-of-range values are clamped to joint limits with a warning in `warnings`. For `set-pose`, use `--args '{"joints":{...}}'` (or `--yaml` / `--set` for flat mappings; `--pose` is for loading an initial pose on headless commands) and pass `--strict` / `"strict": true` to reject unknown, fixed, or mimic joints atomically; `result.changed_joints` reports all articulated joints (including mimic followers) whose effective position changed, while `result.mimic_driven` lists any mimic-driven joint inputs ignored in non-strict mode.
- **Exit codes & JSON flags:**
  - `0`: command succeeded and semantic checks passed.
  - `1`: command error, IPC error, or semantic check failed (`validate`, `self-collision`, and `render --fail-on-clipping` return `ok: true, check_passed: false` with full JSON diagnostics on `stdout`, in both headless and `live` modes). Always inspect `stdout` JSON even on exit `1`.
  - `2`: CLI flag/usage error on `stderr`.
  - Headless document command JSON envelopes (including early `load_failed` / `pose_failed` errors) always include `output_written: true|false` and `written_paths: [...]` reflecting actual disk writes (failed batches never write the final URDF, though earlier completed `render` steps may have written PNGs; `--dry-run` forbids all writes). Discovery commands (`capabilities`, `skill`) emit standalone outputs outside the document envelope.

## Workflow

1. **Discover exact schemas and instances:**
   - Run `urdf-editor capabilities` for complete nested `types`, `command_args`, machine-readable Draft 2020-12 `json_schema`, `camera_axes`, and limits, or `urdf-editor skill` to print this workflow guide.
   - For a live bridge, launch with `urdf-editor --headless [path/to/robot.urdf] &` (or `--agent-bridge [--headless]`), discover its PID with `urdf-editor live list [--pid <pid>]`, target explicitly with `--pid <pid>` (or `URDF_EDITOR_PID`), and stop a hidden background bridge with `kill -TERM <pid>` when done.

2. **Inspect before editing:**
   - Live: `live status`, `live tree`, `live get-link --link <name>`, `live get-joint --joint <name>`, `live get-transform (--link L | --joint J | --links L1,L2 | --joints J1,J2)`, `live bounds`, `live get-pose`.
   - Headless: `tree <file>`, `get-robot <file>`, `get-transform <file> --links L1,L2`, `validate <file> --strict`, `self-collision <file> --require-full-coverage`.
   - Note on `get-transform`: duplicate target names deduplicate into a keyed object; `--joints` returns the **pre-motion** joint origin frame on the parent link, while `--links` returns the **posed** child-link world frame after applying joint motion (e.g., moving a prismatic gripper shifts the child jaw link, not the joint origin).

3. **Apply minimal edits:**
   - **Pass `--expected-doc <document_id> --expected-rev <document_revision>`** on live mutations so concurrent user edits fail with `conflict`.
   - Use `batch` (`--file` or `--stdin`; add `--summary` / `"summary": true` on large batches to omit bulky per-step mutation echoes while keeping read-only, preview, `add-compound` generated index ranges, and `clone-subtree`/`mirror-subtree` results; add `--group-undo` / `"group_undo": true` on live batches to collapse all undoable document edits in the batch into a single undo step and report `result.undo_steps` — note on mid-batch failure earlier edits remain applied as 1 undoable entry so a single `live undo` reverts them, and `set-pose` changes live outside undo history): headless `batch` loads once and writes the final URDF atomically only if all steps and checks pass (`stop_on_check_failure` defaults to `true`); any `render` step publishes its PNG when reached.
   - Headless mutations require `-o <out.urdf>` (with `--overwrite` to replace), `--in-place` (`.urdf`/`.xml` only, never `.xacro`), or `--dry-run`.
   - Use `add-compound` to expand `capsule` (3 primitives along local Z; `length` is cylindrical length between sphere centers, total length is `length + 2*radius`), `rounded_box` (23 primitives matching exact outer `size`), `tapered_cylinder` (2–32 non-overlapping coaxial cylinder slices from `bottom_radius` to `top_radius` along local Z; `0` at one end makes a cone), or vector-stroke `label` (1–64 chars, ≤512 strokes, lowercase normalized to uppercase, A–Z/0–9/`- _ . : / +`, at least one visible char, in local XY with `+X` right, `+Y` up, `+Z` thickness, `visual` only) into standard URDF primitives as one atomic undoable command. Pass an existing global `--material` (create with `material-add` first).
   - Use `clone-subtree` to duplicate an authored limb under the same parent (pass optional `--find`/`--replace` and `--xyz`/`--rpy` or JSON `origin` to rename and position the clone in one step; otherwise appends `_copy`, and always returns `root_joint`, `root_link`, `link_map`, and `joint_map`) and `mirror-subtree` to reflect across `x`/`y`/`z` (reflects origins, joint axes, inertias, and returns explicit old→new name maps plus `joint_axes`). For `continuous` joints, `<limit>` specifies only `effort` and `velocity` (`lower`/`upper` are omitted in exported XML and `null` in JSON; position bounds apply only to `revolute`/`prismatic`).
   - `compute-inertia` and `fit-collision` preview by default; pass `--apply` to write to the link. `compute-inertia` supports `--all` or `--indices 0,1,...` (with optional `--mass-fractions f0,f1,...` summing to 1.0) to combine non-overlapping shapes via the parallel-axis theorem. Potentially overlapping primitives (such as `capsule` or `rounded_box` expansions; cylinders/meshes use OBB bounds) set `overlap_detected: true` and list `{"indices":[a,b],"approximate":bool}` pairs in `overlapping_pairs` (`overlap_is_approximate` is `true` only when every flagged pair is OBB-approximate, `false` when at least one overlap is confirmed exact) with a warning identifying confirmed and/or suspected OBB pairs because additive inertia double-counts overlapping volume — for exact mass properties use a closed mesh, non-overlapping parts (such as `tapered_cylinder`), or analytical inertial values (`fit-collision` fits one visual as a bounding approximation).

4. **Verify numerically and visually:**
   - Run `validate --strict` and `self-collision` (two independent coverage gates: `--min-tested-pairs N` enforces `tested_pairs >= N`, while `--require-full-coverage` / `"require_full_coverage": true` enforces `links_without_collision == 0`, `tested_pairs == eligible_pairs`, and no skipped geometries; cylinders and meshes use OBB bounds). `result.collision_free` reflects observed geometry, `result.coverage` reports `total_links`, `links_without_collision`, `links_without_collision_names`, `eligible_pairs`, `tested_pairs`, and `full_coverage`, and top-level `check_passed` combines collision-freedom with requested coverage gates. Each colliding link pair reports its deepest overlapping shape contact in `result.contacts`.
   - Capture PNG screenshots via `urdf-editor render robot.urdf -o /tmp/check.png [--pose pose.json] [--overwrite] --view iso` (or `live render`). Offscreen renders auto-enable 2× supersampling (SSAA) when `2*tile <= 4096`; pass `--no-aa` / `"supersample": false` to disable or `--aa` / `"supersample": true` to require 2× (response JSON reports `"supersample": 1 | 2`).
   - Multi-view capture in one pass: pass `--views iso,front,az=-35:el=20,back` (up to 12 views; JSON `"views"` also accepts structured objects `{"name","azimuth_deg","elevation_deg"}` or `{"name","eye","target","auto_fit"}`) to render a labeled contact sheet with non-overlapping top label bars (`--no-labels` disables bars; default `640x480` tiles, total sheet `<= 4096x4096`, shared orthographic scale with `--ortho`) or include `{view}` in `-o /tmp/check_{view}.png` to write separate per-view files.
   - Framing & presentation controls: `--azimuth DEG --elevation DEG` (auto-framed custom spherical direction), `--eye x,y,z [--target x,y,z] [--auto-fit]` (with `--auto-fit`, keeps direction and computes standoff/ortho height from `--margin`), `--focus|--focus-link <link>` or `--focus-joint <joint>` (add `--focus-subtree` / `"focus_subtree": true` to include all descendant links, e.g. gripper fingers or camera heads), `--ortho [--ortho-height <m>]` or `--persp [--fov <deg>]`, `--margin` in `[0.0, 0.45)` (default `0.08`), `--bg <#RRGGBB[AA]|r,g,b[,a]>`, `--lighting default|studio`, `--ground-shadow` (reports `shadow_clipped` / `shadow_screen_min|max` in `framing` and `any_shadow_clipped`; add `--frame-shadow` / `"frame_shadow": true` to include the projected shadow in auto-fit and clipping gates), `--fail-on-clipping` (exits 1 with `check_passed: false` if any view clips or has no renderable geometry, while still writing the diagnostic PNG), `--overlays visuals,collisions,frames,inertials,grid,xray,self-collisions` (default: `visuals,grid`; pass `--overlays visuals` for a clean render), `--size WxH` (64–4096). Check `result.framing_scope`, `result.framing` (`valid`, `clipped`, `clipped_edges`, `shadow_clipped`, `recommended_ortho_height`), `result.any_clipped`, and `warnings` to verify framing numerically.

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
