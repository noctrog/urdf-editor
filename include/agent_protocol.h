#pragma once

#include <agent_ipc.h>
#include <robot_ops_api.h>

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace agent {

// Wire protocol version shared with the IPC framing layer.
constexpr int kProtocolVersion = ipc::kProtocolVersion;
// Upper bound in bytes for an incoming JSON request payload.
constexpr size_t kMaxRequestBytes = ipc::kMaxRequestBytes;
// Maximum number of sub-commands permitted in a single "batch" request.
constexpr size_t kMaxBatchSteps = 256;
// Minimum allowed width or height in pixels for an offscreen "render" request.
constexpr int kMinRenderDim = 64;
// Maximum allowed width or height in pixels for an offscreen "render" request.
constexpr int kMaxRenderDim = 4096;

// Typed, pre-validated request payloads passed from the protocol dispatcher to live GUI hooks.

// Pre-validated arguments for the "new" command, creating an empty robot document.
struct NewDocArgs {
    // Name assigned to the newly created robot element.
    std::string name = "robot";
    // When true, discards unsaved changes in the active document without failing.
    bool discard_unsaved = false;
};

// Pre-validated arguments for the "open" command, loading a URDF or .xacro file.
struct OpenDocArgs {
    // Filesystem path to the .urdf or .xacro document to open.
    std::string path;
    // Optional (name, value) xacro argument overrides applied during .xacro expansion.
    std::vector<std::pair<std::string, std::string>> xacro_args;
    // When true, discards unsaved changes in the active document without failing.
    bool discard_unsaved = false;
};

// Pre-validated arguments for the "reload" command, re-reading the active file from disk.
struct ReloadDocArgs {
    // When true, discards unsaved in-memory edits before reloading from disk.
    bool discard_unsaved = false;
};

// Pre-validated arguments for the "save" command, writing the active robot to disk.
struct SaveDocArgs {
    // Destination path for Save-As; unset overwrites the document's current file path.
    std::optional<std::string> path;
    // When true, allows saving even if robot validation reports warnings.
    bool ignore_warnings = false;
    // When true, permits replacing an existing file at a different destination path.
    bool overwrite = false;
};

// Pre-validated arguments for the "select" command; exactly one of clear, link, or joint is set.
struct SelectNodeArgs {
    // When true, clears the current viewport/tree selection.
    bool clear = false;
    // Link name to select when targeting a link (empty otherwise).
    std::string link;
    // Joint name to select when targeting a joint (empty otherwise).
    std::string joint;
    // When true, reframes the GUI camera onto the selected node.
    bool focus = false;
};

// Specification of one camera view inside a multi-view render request.
struct RenderViewSpec {
    // View label (preset name, caller-supplied name, or auto-generated token for '{view}').
    std::string name;
    // Standard preset name ("iso", "front", etc.) when using a preset; empty for custom cameras.
    std::string preset;
    // Optional Z-up spherical azimuth angle in degrees (0 = +X front, +90 = +Y left).
    std::optional<float> azimuth_deg;
    // Optional Z-up spherical elevation angle in degrees (0 = horizon, +90 = +Z top).
    std::optional<float> elevation_deg;
    // Optional explicit camera eye position in world coordinates (meters).
    std::optional<Vector3> eye;
    // Optional explicit camera look-at target in world coordinates (meters).
    std::optional<Vector3> target;
    // When true with explicit eye, auto-fits camera distance/ortho height along eye->target.
    bool auto_fit = false;
};

// Pre-validated arguments for the "render" command, capturing offscreen PNG image(s).
struct RenderSceneArgs {
    // Output PNG path (include "{view}" with views for per-view files, else contact sheet).
    std::string output;
    // Render width in pixels, validated within [kMinRenderDim, kMaxRenderDim].
    int width = 1024;
    // Render height in pixels, validated within [kMinRenderDim, kMaxRenderDim].
    int height = 768;
    // True if width or height was explicitly given (overrides default contact-sheet tile size).
    bool explicit_size = false;
    // Single camera preset ("iso", "front", "back", "left", "right", "top", or "bottom").
    std::string view = "iso";
    // True if the caller explicitly specified "view".
    bool explicit_view = false;
    // Optional list of 1..12 view names (presets or "az=<deg>:el=<deg>") rendered as a sheet/files.
    std::optional<std::vector<std::string>> views;
    // Optional structured multi-view specs (overrides `views` when populated from JSON objects).
    std::optional<std::vector<RenderViewSpec>> view_specs;
    // Camera projection mode: "persp" (perspective) or "ortho" (orthographic).
    std::string projection = "persp";
    // Optional link name whose bounds frame the camera instead of the full robot.
    std::optional<std::string> focus_link;
    // Optional joint name whose world origin and child link frame the camera.
    std::optional<std::string> focus_joint;
    // When true with focus_link or focus_joint, frames the target link plus all descendant links.
    bool focus_subtree = false;
    // Optional Z-up spherical azimuth angle in degrees (0 = +X front, +90 = +Y left).
    std::optional<float> azimuth_deg;
    // Optional Z-up spherical elevation angle in degrees (0 = horizon, +90 = +Z top).
    std::optional<float> elevation_deg;
    // Optional explicit camera eye position in world coordinates (meters).
    std::optional<Vector3> eye;
    // Optional explicit camera look-at target in world coordinates (meters).
    std::optional<Vector3> target;
    // When true with explicit eye, auto-fits distance/ortho height along eye->target using margin.
    bool auto_fit = false;
    // Optional overlay names (e.g. "visuals", "collisions", "frames", "grid", "xray").
    std::optional<std::vector<std::string>> overlays;
    // Fractional viewport padding around the auto-framed subject, in [0, 0.45).
    float margin = 0.08F;
    // Explicit orthographic view height in meters (valid only when projection == "ortho").
    std::optional<float> ortho_height;
    // Explicit vertical field of view in degrees (valid only when projection == "persp").
    std::optional<float> fov_deg;
    // Optional RGBA background color override; unset uses the renderer/lighting preset default.
    std::optional<Color> background;
    // Optional 2x SSAA override; unset enables SSAA automatically when 2*tile <= 4096.
    std::optional<bool> supersample;
    // When true, draws non-overlapping label header bars on contact-sheet tiles.
    bool show_labels = true;
    // When true, marks the render semantic check failed (check_passed=false) if any view clips or
    // has no renderable geometry in framing scope.
    bool fail_on_clipping = false;
    // When true, draws a planar projected ground shadow onto z = min(0, bounds.min.z).
    bool ground_shadow = false;
    // When true with ground_shadow, includes the projected shadow in auto-fit and clipping checks.
    bool frame_shadow = false;
    // Lighting preset: "default" or "studio" (bright balanced fill for side/rear clarity).
    std::string lighting = "default";
    // When true, allows overwriting an existing output PNG file on disk.
    bool overwrite = false;
};

// Result of a live-session hook (status, new, open, reload, save, select, render).
struct HookResult {
    // True when the hook succeeded; false populates error_code and error_message.
    bool ok = false;
    // True when the hook mutated document, robot, or viewport state.
    bool changed = false;
    bool wrote_files = false;  // True when the hook published at least one file to disk.
    std::string result_json;   // JSON object string serialized into "result" when ok == true.
    // Machine-readable error code (e.g. "invalid_argument", "io_error") when ok == false.
    std::string error_code;
    // Optional offending request field path associated with the error.
    std::string error_field;
    // Human-readable error description when ok == false.
    std::string error_message;
    // Non-fatal warnings surfaced in the response envelope's "warnings" array.
    std::vector<std::string> warnings;
    // Filesystem paths published to disk by this hook (e.g. rendered PNG paths).
    std::vector<std::string> written_paths;
};

// Optional callbacks connecting the protocol dispatcher to a live GUI App instance.
// Headless callers leave GUI-only callbacks empty; invoking them returns a structured error.
struct ExecutionHooks {
    // Returns the opaque identifier of the currently open document (empty in headless mode).
    std::function<std::string()> get_document_id;
    // Returns the monotonically increasing edit revision for optimistic concurrency checks.
    std::function<uint64_t()> get_document_revision;
    // Returns the active robot pointer so the dispatcher syncs ctx.robot after document swaps.
    std::function<urdf::RobotPtr()> get_active_robot;
    // Returns a busy reason string if an interactive GUI edit blocks mutating commands.
    std::function<std::optional<std::string>()> check_busy;
    // Invoked after a command mutates robot structure, geometry, materials, or undo history.
    std::function<void()> on_mutated;
    // Invoked after "set-pose" updates joint positions so the GUI refreshes viewport state.
    std::function<void()> on_pose_changed;

    // Handles "status" requests reporting live GUI document/session state.
    std::function<HookResult()> on_status;
    // Handles "new" requests to create a fresh robot document in the GUI.
    std::function<HookResult(const NewDocArgs&)> on_new;
    // Handles "open" requests to load a URDF or .xacro file in the GUI.
    std::function<HookResult(const OpenDocArgs&)> on_open;
    // Handles "reload" requests to re-read the active document from disk.
    std::function<HookResult(const ReloadDocArgs&)> on_reload;
    // Handles "save" requests to write the active document to disk.
    std::function<HookResult(const SaveDocArgs&)> on_save;
    // Handles "select" requests to update GUI link/joint selection and optional camera focus.
    std::function<HookResult(const SelectNodeArgs&)> on_select;
    // Handles "render" requests using an active OpenGL context (live GUI or headless offscreen).
    std::function<HookResult(const RenderSceneArgs&)> on_render;
};

// Serialized response produced by executeRequest().
struct DispatchResult {
    // True when the request parsed, passed guards, and succeeded.
    bool ok = false;
    // True when the request mutated robot, document, or view state.
    bool changed = false;
    // Serialized JSON response envelope (ok or error) ready to send over IPC or stdout.
    std::string json;
};

// Returns true if cmd mutates robot/document/view state and must be gated by busy/revision guards.
//
// Args:
//   cmd: Protocol command name (e.g. "add-joint", "set-pose", "tree").
//
// Returns:
//   True for mutating, session, and batch commands; false for read-only inspection commands.
bool isMutatingCommand(const std::string& cmd);

// Validates that input is well-formed strict JSON (size-bounded, depth-bounded, no duplicate keys,
// no raw or decoded NUL bytes, no numeric overflow).
//
// Args:
//   input: Raw JSON text to validate.
//   error_out: Populated with a human-readable diagnostic when validation fails.
//
// Returns:
//   True if input passes all strict JSON checks; false otherwise.
bool validateStrictJson(const std::string& input, std::string& error_out);

// Parses a JSON request object, checks protocol version, optional expected document_id/revision,
// and dispatches to typed ops::* operations or session hooks.
//
// Args:
//   request_json: Raw JSON request payload bounded by kMaxRequestBytes.
//   ctx: Mutable edit context holding the active robot and undo/redo history.
//   hooks: Optional live GUI / offscreen-render callbacks (empty for headless execution).
//   pretty: When true, formats the returned JSON response with 2-space indentation.
//
// Returns:
//   DispatchResult containing success/change flags and the serialized JSON response envelope.
DispatchResult executeRequest(const std::string& request_json, ops::EditContext& ctx,
                              const ExecutionHooks& hooks = {}, bool pretty = false);

// Returns a self-describing JSON payload listing supported protocol version, commands, and fields.
//
// Args:
//   pretty: When true, formats the returned JSON with 2-space indentation.
//
// Returns:
//   Serialized JSON string describing units, camera axes, limits, types, and command schemas.
std::string buildCapabilitiesJson(bool pretty = false);

// Formats a structured JSON error envelope without requiring a parsed request.
//
// Args:
//   id: Optional request correlation ID echoed into the envelope when non-empty.
//   cmd: Optional command name echoed into the envelope when non-empty.
//   code: Machine-readable error code (e.g. "invalid_json", "conflict", "internal_error").
//   message: Human-readable error description.
//   field: Optional offending request field path (omitted from JSON when empty).
//   document_id: Current document ID reported in the envelope.
//   document_revision: Current document revision reported in the envelope.
//   pose_revision: Current pose revision reported in the envelope.
//   pretty: When true, formats the returned JSON with 2-space indentation.
//
// Returns:
//   Serialized JSON error envelope string.
std::string makeErrorResponseJson(const std::string& id, const std::string& cmd,
                                  const std::string& code, const std::string& message,
                                  const std::string& field = "",
                                  const std::string& document_id = "",
                                  uint64_t document_revision = 0, uint64_t pose_revision = 0,
                                  bool pretty = false);

}  // namespace agent
