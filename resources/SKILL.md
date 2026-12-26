---
name: urdf-editor
description: Inspect, edit, validate, analyze, and render URDF/Xacro robot models via the urdf-editor CLI and live GUI bridge. Use when creating, modifying, validating, checking self-collisions on, or rendering URDF/Xacro robots.
---

# URDF Editor Agent Workflow

`urdf-editor` has two explicit modes — do not mix them:
- **Headless CLI** (`urdf-editor <command> ...`): operates on `.urdf`/`.xacro` files on disk (or `--new`) without opening a visible window, including windowless PNG capture via `render`.
- **Live GUI Bridge** (`urdf-editor live <command> ...`): drives a running `urdf-editor` instance over local IPC with undoable edits and offscreen PNG renders (supports `--agent-bridge --headless` for a persistent hidden background session).

## Workflow

1. **Discover capabilities and instances:**
   - Run `urdf-editor capabilities` for supported commands, units (meters, radians, kg, kg*m^2, URDF XYZ fixed-axis / intrinsic ZYX RPY), and protocol version.
   - For an open GUI window, run `urdf-editor live list` to get `pid`, `file`, and `robot_name`. Pass `--pid <pid>` (or set `URDF_EDITOR_PID`) if multiple windows are open.
   - Launch with the bridge enabled: `urdf-editor --agent-bridge [path/to/robot.urdf]` (add `--headless` for a persistent hidden background session with no visible window).

2. **Inspect before editing:**
   - Live: `live status`, `live tree`, `live get-link --link <name>`, `live get-joint --joint <name>`, `live get-transform --link <name>`, `live bounds`, `live get-pose`.
   - Headless: `tree <file>`, `get-robot <file>`, `get-transform <file> --link <name>`, `validate <file> --strict`, `self-collision <file>`.

3. **Apply minimal edits:**
   - **Pass `--expected-doc <document_id> --expected-rev <document_revision>`** on live mutations so concurrent user edits fail with `conflict`.
   - Use `batch` (`--file` or `--stdin`) for multi-step edits: headless `batch` loads and writes once atomically; live `batch` runs sequentially, halts on failed `validate`/`self-collision` (`stop_on_check_failure: true` by default), and reports `failed_index`.
   - Headless mutations require `-o <out.urdf>` (with `--overwrite` to replace), `--in-place` (`.urdf`/`.xml` only, never `.xacro`), or `--dry-run`.
   - Target links and joints explicitly with `--link <name>` / `--joint <name>` (separate URDF namespaces).
   - `compute-inertia` and `fit-collision` preview by default; pass `--apply` to write to the link.

4. **Verify numerically and visually:**
   - Run `validate --strict` and `self-collision`. Check `coverage.tested_pairs` on `self-collision` to confirm collision geometry was actually tested.
   - Use `get-transform` and `bounds` to check joint alignment and dimensions.
   - Capture offscreen PNG screenshots in headless mode (`urdf-editor render robot.urdf -o /tmp/check.png [--pose pose.yaml] [--overwrite] --view iso`) or live mode (`urdf-editor live render -o /tmp/check.png [--overwrite] --view iso`). Views: `iso`, `front`, `back`, `left`, `right`, `top`, `bottom`, or `--eye x,y,z --target x,y,z`; `--overlays visuals,collisions,frames,inertials,grid,xray,self-collisions`; `--focus <link>`; `--size WxH` in 64–4096. Rendering leaves the user's camera and overlays unchanged.

5. **Save only when requested:**
   - Live edits stay unsaved (undoable with `Cmd/Ctrl+Z`) until `urdf-editor live save [path]`.
   - Never overwrite `.xacro` sources with expanded XML.

## JSON Protocol Example (`batch` or `request`)

```json
{
  "commands": [
    {
      "cmd": "add-joint",
      "args": {
        "parent": "base_link",
        "name": "camera_joint",
        "child_link": "camera_link",
        "type": "fixed",
        "origin": {"xyz": [0.2, 0.0, 0.15], "rpy": [0.0, 0.0, 0.0]},
        "child_visuals": [
          {"geometry": {"type": "box", "size": [0.05, 0.08, 0.04]}}
        ]
      }
    },
    {
      "cmd": "compute-inertia",
      "args": {"link": "camera_link", "from": "visual", "index": 0, "mass": 0.25, "apply": true}
    },
    {
      "cmd": "fit-collision",
      "args": {"link": "camera_link", "visual_index": 0, "shape": "box", "apply": true}
    }
  ]
}
```

Run `urdf-editor --help` or `urdf-editor live --help` for the full command list and flags.
