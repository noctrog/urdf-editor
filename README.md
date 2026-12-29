# URDF Editor

[![CI](https://github.com/noctrog/urdf-editor/actions/workflows/ci.yml/badge.svg)](https://github.com/noctrog/urdf-editor/actions/workflows/ci.yml)
[![CodeQL](https://github.com/noctrog/urdf-editor/actions/workflows/codeql.yml/badge.svg)](https://github.com/noctrog/urdf-editor/actions/workflows/codeql.yml)
[![Codacy Badge](https://app.codacy.com/project/badge/Grade/a284b827b560421eb246702f630056a1)](https://app.codacy.com/gh/noctrog/urdf-editor/dashboard?utm_source=gh&utm_medium=referral&utm_content=&utm_campaign=Badge_grade)
[![Coverage](https://img.shields.io/endpoint?url=https://raw.githubusercontent.com/noctrog/urdf-editor/badges/coverage.json)](https://github.com/noctrog/urdf-editor/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/noctrog/urdf-editor)](https://github.com/noctrog/urdf-editor/releases/latest)
[![License](https://img.shields.io/github/license/noctrog/urdf-editor)](LICENSE)
![C++17](https://img.shields.io/badge/C%2B%2B-17-blue)

A cross-platform WYSIWYG [URDF](http://wiki.ros.org/urdf) editor for creating, modifying, validating, and visualizing robots **by hand or with agents** — with zero ROS dependencies. Works as a native desktop GUI (macOS, Linux, Windows), a headless JSON CLI with offscreen PNG rendering, or a live IPC-controlled GUI session via `--agent-bridge`.

![Editor screenshot](./resources/screenshot.png)

# Features

- Create new robots or load existing URDF / `.xacro` files (File dialog, drag-and-drop, or Open Recent; `.xacro` expands via the optional `xacro` CLI with `<xacro:arg>` overrides and saves safely as `.urdf`)
- Headless JSON CLI (`validate`, `stats`, `self-collision`, `tree`, `add-joint`, `update-link`, `update-joint`, `add-compound` for `capsule`/`rounded_box`/`tapered_cylinder`/`label`, `mirror-subtree`, `compute-inertia`, `fit-collision`, `render` with studio lighting, ground shadows, and multi-view contact sheets, `batch`, `export-urdf`) for scripts, CI, and agents
- Opt-in Live Agent Bridge (`--headless` for hidden background sessions, or `--agent-bridge` / `Tools -> Enable Agent Bridge` for a visible GUI) over local IPC for inspecting, editing (with undo/redo), and rendering offscreen PNGs, plus a bundled `SKILL.md` (`urdf-editor skill install`)
- Reload from disk (`Ctrl/Cmd+R`) and optional **Auto-Reload on Change** (preserves camera, joint poses, and selection while iterating on `.urdf` / `.xacro` files externally)
- Interactive robot tree with drag-and-drop to reparent joints, right-click context menu (`Create Joint`, `Duplicate`, `Mirror Subtree...`, `Delete`), subtree duplication, and Mirror Subtree across X/Y/Z with automatic naming (`left`↔`right`, etc.)
- 3D gizmo with optional grid/angle snapping (`Ctrl` or `View -> Gizmo Snap`) to position links and joints
- Viewport inspection overlays: toggle visuals, X-Ray mode, collisions, link XYZ frames, per-link/total Center of Mass with principal inertia boxes, and live self-collision highlighting
- Joint States pose panel with live sliders for all articulated joints (`Reset All`, `Randomize`, continuous **Sweep**, YAML Copy/Paste & named pose presets, live self-collision check), plus `View -> Display Angles in Degrees`
- Live URDF XML Preview panel (`View -> URDF XML Preview`) with one-click copy, and bottom robot summary status bar (links, joints, DOF, total mass, bounding box)
- Camera presets (Isometric, Front/Back/Left/Right/Top/Bottom) and Perspective/Orthographic toggle
- Edit joint properties: type, axis, dynamics, limits, mimic, calibration, safety controller
- Edit link properties: inertial (auto-compute inertia & CoM from primitive or mesh collision/visual), visual (one-click Copy to Collision or Fit Bounding Box/Cylinder/Sphere), collision
- Multiple visuals and collisions per link
- Geometry types: box, cylinder, sphere, mesh (`.dae`, `.stl`, `.obj`) preserving mesh-embedded `.dae`/`.obj` colors & textures when no URDF `<material>` overrides them
- Full undo/redo for all operations
- Save to URDF with built-in validation

# Install

## Prebuilt Binaries

Download the latest prebuilt archive for your platform from the [GitHub Releases](https://github.com/noctrog/urdf-editor/releases/latest) page:

- **Linux**: `urdf-editor-linux-x86_64.tar.gz` or `urdf-editor-linux-aarch64.tar.gz` (requires `libgtk-3-0`)
- **macOS**: `urdf-editor-macos-arm64.tar.gz` (Apple Silicon) or `urdf-editor-macos-x86_64.tar.gz` (Intel)
- **Windows**: `urdf-editor-windows-x86_64.zip`

You can launch the editor directly or pass a `.urdf`/`.xacro` file on the command line (`./urdf-editor path/to/robot.urdf`).

> **Optional `.xacro` support**: Loading `.xacro` files uses the external `xacro` CLI (`pip install xacro` or your ROS distro's `xacro` package). Everything else works with zero external tools.

## Build from Source

All C++ dependencies are automatically downloaded and compiled via CMake FetchContent. You only need a C++17 compiler and CMake 3.22+.

### Linux

Install the required system libraries first:

```bash
sudo apt install pkg-config libgtk-3-dev libxi-dev libxcursor-dev libxinerama-dev libxrandr-dev
```

Then build:

```bash
git clone https://github.com/noctrog/urdf-editor && cd urdf-editor
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
./build/urdf-editor
```

### macOS

No extra system libraries are needed. Just build with CMake:

```bash
git clone https://github.com/noctrog/urdf-editor && cd urdf-editor
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(sysctl -n hw.ncpu)
./build/urdf-editor
```

### Windows

With Visual Studio 2022 (MSVC) and CMake installed:

```powershell
git clone https://github.com/noctrog/urdf-editor
cd urdf-editor
cmake -B build -S .
cmake --build build --config Release --parallel
.\build\Release\urdf-editor.exe
```

# Use with Agents

`urdf-editor` ships with a bundled `SKILL.md` so any agent (Codex, Claude Code, Antigravity, etc.) can build, edit, validate, self-collision check, and visually inspect robots on its own:

1. **Install the skill** into `~/.agents/skills/urdf-editor/`:
   ```bash
   ./urdf-editor skill install
   ```
2. **Design headlessly or watch it live:**
   - **Headless (no window):** ask your agent to create or modify a robot from a prompt or reference image — it uses the headless CLI (`batch`, `add-compound`, `mirror-subtree`, `compute-inertia`, `validate --strict`, `self-collision --require-full-coverage`) and offscreen `render` contact sheets to inspect its own work.
   - **Live GUI:** launch `./urdf-editor --agent-bridge` and let your agent pilot the open desktop window in real time over local IPC (with full undo/redo).

See [Headless CLI & Live Agent Bridge](#headless-cli--live-agent-bridge) below for command examples.

# Usage

## Camera & Gizmo Controls

The top-right viewport HUD also provides one-click **Persp/Ortho**, **Iso**, **Front**, **Right**, and **Top** buttons, plus a **Focus Root** button whenever the camera is focused on a non-root link or joint.

| Input                                          | Action                             |
|------------------------------------------------|------------------------------------|
| Middle mouse drag / two-finger scroll          | Orbit                              |
| Shift + middle mouse drag / Shift + scroll     | Pan                                |
| Ctrl/Cmd + scroll                              | Zoom                               |
| Pinch (macOS trackpad)                         | Zoom                               |
| Two-finger twist (macOS trackpad)              | Rotate camera yaw                  |
| Two-finger double-tap (macOS trackpad)         | Focus selected / Reset camera      |
| Double-click link / joint (viewport or tree)   | Focus camera on link or joint      |
| F / Shift + F                                  | Focus selected / Focus root        |
| Home                                           | Reset camera                       |
| Numpad 0                                       | Isometric view                     |
| Numpad 1 / Ctrl/Cmd + Numpad 1                 | Front (+X) / Back (-X) view        |
| Numpad 3 / Ctrl/Cmd + Numpad 3                 | Right (-Y) / Left (+Y) view        |
| Numpad 7 / Ctrl/Cmd + Numpad 7                 | Top (+Z) / Bottom (-Z) view        |
| Numpad 5                                       | Toggle Perspective / Orthographic  |
| Hold Ctrl (while dragging gizmo)               | Snap to 0.05 m / 15° increments    |

## Robot Tree

Right-click any link or joint in the tree to access quick actions (**Create Joint**, **Duplicate**, **Mirror Subtree...**, **Delete**), or drag a joint onto another link to reparent it.

## Keyboard Shortcuts

| Shortcut             | Action                                |
|----------------------|---------------------------------------|
| Ctrl/Cmd + N         | New robot                             |
| Ctrl/Cmd + O         | Open URDF file                        |
| Ctrl/Cmd + R         | Reload active URDF / `.xacro` from disk |
| Ctrl/Cmd + S         | Save URDF file                        |
| Ctrl/Cmd + Shift + S | Save URDF file as...                  |
| Ctrl/Cmd + J         | Create joint (when a link is selected)|
| Ctrl/Cmd + D         | Duplicate selected link subtree       |
| Ctrl/Cmd + M         | Mirror selected link/joint subtree    |
| Delete / Backspace   | Delete selected joint or link         |
| Ctrl/Cmd + Z         | Undo                                  |
| Ctrl/Cmd + Y         | Redo                                  |
| Ctrl/Cmd + Shift + Z | Redo                                  |

## Headless CLI & Live Agent Bridge

Inspect, edit, validate, or batch-build URDF/Xacro files headlessly with JSON output, or connect an agent to a live GUI window over local IPC:

```bash
# Headless inspection, validation, and self-collision check (with optional JSON/YAML pose)
./build/urdf-editor validate --strict resources/r2d2.urdf
./build/urdf-editor stats resources/r2d2.urdf
./build/urdf-editor self-collision --require-full-coverage --pose pose.json robot.urdf

# Expand a .xacro file with overrides and export standalone URDF
./build/urdf-editor export-urdf --xacro-arg prefix=left_ robot.urdf.xacro -o out.urdf

# Headless editing, batching, and windowless PNG rendering (single view or multi-view contact sheet)
./build/urdf-editor add-joint robot.urdf --parent base_link --name cam_joint --child-link cam_link -o out.urdf
./build/urdf-editor batch --new my_bot --file build_robot.json -o my_bot.urdf --summary
./build/urdf-editor render resources/r2d2.urdf -o /tmp/sheet.png --views iso,front,right,back --ortho --lighting studio --ground-shadow --overlays visuals

# Live Agent Bridge (hidden background session via --headless, or visible GUI via --agent-bridge / Tools -> Enable Agent Bridge)
./build/urdf-editor --headless resources/r2d2.urdf &
./build/urdf-editor --agent-bridge resources/r2d2.urdf
./build/urdf-editor live list
./build/urdf-editor live status
./build/urdf-editor live render -o /tmp/check.png --view iso --overlays visuals,frames,grid

# Install the bundled agent SKILL.md into ~/.agents/skills/urdf-editor/
./build/urdf-editor skill install
```

Run `./build/urdf-editor --help`, `./build/urdf-editor live --help`, or `./build/urdf-editor capabilities` for the full command list and protocol schema.

# Mesh Path Resolution

URDF files often reference mesh geometries (`.dae`, `.stl`, `.obj`) using different
path styles. The editor resolves them as follows:

- **`package://` paths** (common in ROS): The editor matches the package name in
  the URI against `<name>` inside `package.xml`. It searches in order:
  1. Ancestor directories of the URDF file (same-package paths work without ROS installed).
  2. `ROS_PACKAGE_PATH` (ROS 1 package roots and parent directories).
  3. `AMENT_PREFIX_PATH` (ROS 2 `<prefix>/share/<package>` directories).
  4. Sibling packages along ancestor directories (unsourced multi-package workspaces).
  If no matching package is found, it falls back to resolving relative to the URDF directory.

- **Relative paths**: Resolved relative to the directory containing the URDF
  file.

- **Absolute paths**: Used as-is.

If you're working outside of a ROS workspace, the simplest approach is to place
your mesh files relative to the URDF file and use relative paths in the
`<mesh filename="..."/>` attribute. For cross-package `package://` URIs outside
a shared source tree, source your ROS 1 or ROS 2 workspace before launching the
editor.

You can also change the mesh file at runtime by clicking the `...` button next
to the filename in the Geometry section and selecting a new `.dae`, `.stl`, or
`.obj` file.

# Acknowledgements

- [raylib](https://github.com/raysan5/raylib) - A simple and easy-to-use library to enjoy videogames programming
- [raygizmo](https://github.com/alexeykarnachev/raygizmo) - A simple 3D transformation gizmo for raylib

# Contributing

Contributions are always welcome! Feel free to open an issue or create a merge
request :)
