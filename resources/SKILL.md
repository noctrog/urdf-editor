---
name: urdf-editor
description: Inspect, edit, validate, analyze, and render URDF/Xacro robot models via the urdf-editor CLI and live GUI bridge. Use when creating, modifying, validating, checking self-collisions on, or rendering URDF/Xacro robots.
---

# URDF Editor Agent Workflow

`urdf-editor` has two modes — do not mix them:
- **Headless CLI** (`urdf-editor <command> ...`): operates on `.urdf`/`.xacro` files (or `--new`) with no visible window, including offscreen PNG `render`.
- **Live Bridge** (`urdf-editor live <command> ...`): drives a running instance over local IPC with undoable edits and offscreen PNG renders. Launch a hidden background session with `urdf-editor --headless [robot.urdf] &` (or `--agent-bridge [robot.urdf]` for a visible GUI window), find its PID with `urdf-editor live list [--pid <pid>]`, target it via `--pid <pid>` (or `URDF_EDITOR_PID`), and stop a hidden session with `kill -TERM <pid>`.

## Conventions & Semantics

- **Units & frames:** meters, radians, kg, kg*m^2, Z-up, URDF fixed-axis XYZ / intrinsic ZYX RPY. `--new` creates root link `base_link`. Joint `q = 0` matches the joint `<origin>`. `continuous` joints take only `effort`/`velocity` limits (no `lower`/`upper`).
- **Camera axes (`render`):** `front` from `+X` (`az=0, el=0`, right `+Y`); `back` from `-X` (`az=180, el=0`, right `-Y`); `right` from `-Y` (`az=-90, el=0`, right `+X`); `left` from `+Y` (`az=90, el=0`); `top` from `+Z` (`az=-90, el=90`, right `+X`); `iso` from `(+1, -1, +1)` (`az=-45, el=35.26`).
- **Poses:**
  - `--pose <file>` (headless initial pose): non-empty JSON (`{"shoulder": 0.4}` or `{"joints": {...}}`) or flat YAML. Command mimic **leaders**, not followers; out-of-range values clamp with a warning.
  - `set-pose`: pass `--args '{"joints":{...}}'` (or `--yaml` / `--set` for flat mappings); add `--strict` to reject unknown, fixed, or mimic joints atomically.
- **Exit codes & persistence:**
  - `0`: succeeded and semantic checks passed.
  - `1`: error or semantic check failed (`validate`, `self-collision`, and `render --fail-on-clipping` return `ok: true, check_passed: false` with full JSON diagnostics on `stdout`). Always inspect `stdout` JSON on exit `1`.
  - `2`: CLI usage/flag error on `stderr`.
  - Document envelopes report `output_written` and `written_paths`. `--dry-run` forbids all writes; failed headless batches never write the final URDF (though earlier completed `render` steps may have written PNGs).

## Workflow

1. **Discover exact schemas:** run `urdf-editor capabilities` for complete nested `types`, `command_args`, Draft 2020-12 `json_schema`, and limits, or `urdf-editor <cmd> --help` for flags.

2. **Inspect before editing:**
   - Live: `live status`, `live tree`, `live get-link`, `live get-joint`, `live get-transform`, `live bounds`, `live get-pose`.
   - Headless: `tree <file>`, `get-robot <file>`, `get-transform <file> --links L1,L2`, `validate <file> --strict`, `self-collision <file> --require-full-coverage`.
   - `get-transform` gotcha: `--joints` returns the **pre-motion** joint origin on the parent link, while `--links` returns the **posed** child-link world frame after joint motion.

3. **Apply minimal edits:**
   - Pass `--expected-doc <document_id> --expected-rev <document_revision>` on live mutations to guard against concurrent edits.
   - **Headless writes** require `-o <out.urdf>` (`--overwrite` to replace), `--in-place` (`.urdf`/`.xml` only, never `.xacro`), or `--dry-run`.
   - **Batching (`batch --file | --stdin`):** headless batches load once and write the URDF atomically only if all steps and checks pass (`stop_on_check_failure` defaults to `true`). Add `--summary` on large batches to omit bulky echoes while keeping read-only, preview, `add-compound` index ranges, and `clone-subtree`/`mirror-subtree` maps. On live batches, add `--group-undo` to collapse document edits into one undo step (on mid-batch failure, one `live undo` reverts completed edits; `set-pose` is outside undo history).
   - **Compound shapes (`add-compound`):** atomically expands `capsule` (`length` is cylindrical span only; total = `length + 2*radius`), `rounded_box` (exact outer `size`), `tapered_cylinder` (`0` at one end makes a cone), or `label` (`visual`-only, local XY with `+X` right, `+Y` up) into standard URDF primitives. Create `--material` with `material-add` first.
   - **Subtree duplication (`clone-subtree` / `mirror-subtree`):** duplicate or reflect (`x`/`y`/`z`) an authored limb under the same parent with optional `--find`/`--replace` (and `--xyz`/`--rpy` on `clone-subtree`); both return old→new `link_map`/`joint_map` (plus `joint_axes` on mirror).
   - **Inertia & collisions (`compute-inertia` / `fit-collision`):** preview by default; pass `--apply` to write. `compute-inertia` supports `--all` or `--indices` (+ `--mass-fractions`) via the parallel-axis theorem and warns if primitives overlap — for exact inertia, use `tapered_cylinder`, closed meshes, or analytical values.

4. **Verify numerically and visually:**
   - **Validation & self-collision:** run `validate --strict` and `self-collision`. `--require-full-coverage` enforces collision geometry on every link (`links_without_collision == 0`) and every eligible pair tested; `--min-tested-pairs N` is an independent gate. Cylinders and meshes use OBB bounds.
   - **Offscreen renders (`render` / `live render`):** 2× SSAA auto-enables when `2*tile <= 4096` (`--no-aa` disables). Pass `--views iso,front,az=-35:el=20,back` for a labeled contact sheet (or include `{view}` in `-o` for separate files; JSON `views` also accepts structured camera objects).
   - **Framing & presentation:** prefer `--lighting studio` and `--overlays visuals` (default is `visuals,grid`) for clean visual inspection. Use `--focus <link>` or `--focus-joint <joint>` (+ `--focus-subtree` for descendants), `--azimuth`/`--elevation` or `--eye [--target] [--auto-fit]`, `--ortho`/`--persp`, `--ground-shadow` (+ `--frame-shadow` to include the shadow in auto-fit and clipping gates), and `--fail-on-clipping` (fails on clipped views or empty framing scopes while still writing diagnostic PNGs). Inspect `result.framing_scope`, `result.framing`, `result.any_clipped`, and `warnings`.

5. **Save only when requested:** live edits remain unsaved (undoable with `Cmd/Ctrl+Z`) until `urdf-editor live save [path]`. Never overwrite `.xacro` sources with expanded XML.

## Minimal Batch Example (`urdf-editor batch --new bot --file build.json -o bot.urdf --summary`)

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
    {"cmd": "self-collision", "args": {"require_full_coverage": true}}
  ]
}
```

Run `urdf-editor --help`, `urdf-editor live --help`, or `urdf-editor capabilities` for all flags and nested schemas.
