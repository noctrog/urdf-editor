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

constexpr int kProtocolVersion = ipc::kProtocolVersion;
constexpr size_t kMaxRequestBytes = ipc::kMaxRequestBytes;
constexpr size_t kMaxBatchSteps = 256;
constexpr int kMinRenderDim = 64;
constexpr int kMaxRenderDim = 4096;

// Typed, pre-validated request payloads passed from the protocol dispatcher to live GUI hooks.
struct NewDocArgs {
    std::string name = "robot";
    bool discard_unsaved = false;
};

struct OpenDocArgs {
    std::string path;
    std::vector<std::pair<std::string, std::string>> xacro_args;
    bool discard_unsaved = false;
};

struct ReloadDocArgs {
    bool discard_unsaved = false;
};

struct SaveDocArgs {
    std::optional<std::string> path;
    bool ignore_warnings = false;
    bool overwrite = false;
};

struct SelectNodeArgs {
    bool clear = false;
    std::string link;
    std::string joint;
    bool focus = false;
};

struct RenderSceneArgs {
    std::string output;
    int width = 1024;
    int height = 768;
    bool explicit_size = false;
    std::string view = "iso";
    bool explicit_view = false;
    std::optional<std::vector<std::string>> views;
    std::string projection = "persp";
    std::optional<std::string> focus_link;
    std::optional<Vector3> eye;
    std::optional<Vector3> target;
    std::optional<std::vector<std::string>> overlays;
    float margin = 0.08F;
    std::optional<float> ortho_height;
    std::optional<float> fov_deg;
    std::optional<Color> background;
    std::optional<bool> supersample;
    bool overwrite = false;
};

// Result of a live-session hook (status, new, open, reload, save, select, render).
struct HookResult {
    bool ok = false;
    bool changed = false;
    bool wrote_files = false;  // True when the hook published at least one file to disk.
    std::string result_json;   // JSON object string serialized into "result" when ok == true.
    std::string error_code;
    std::string error_field;
    std::string error_message;
    std::vector<std::string> warnings;
};

// Optional callbacks connecting the protocol dispatcher to a live GUI App instance.
// Headless callers leave GUI-only callbacks empty; invoking them returns a structured error.
struct ExecutionHooks {
    std::function<std::string()> get_document_id;
    std::function<uint64_t()> get_document_revision;
    std::function<urdf::RobotPtr()> get_active_robot;
    std::function<std::optional<std::string>()> check_busy;
    std::function<void()> on_mutated;
    std::function<void()> on_pose_changed;

    std::function<HookResult()> on_status;
    std::function<HookResult(const NewDocArgs&)> on_new;
    std::function<HookResult(const OpenDocArgs&)> on_open;
    std::function<HookResult(const ReloadDocArgs&)> on_reload;
    std::function<HookResult(const SaveDocArgs&)> on_save;
    std::function<HookResult(const SelectNodeArgs&)> on_select;
    std::function<HookResult(const RenderSceneArgs&)> on_render;
};

// Serialized response produced by executeRequest().
struct DispatchResult {
    bool ok = false;
    bool changed = false;
    std::string json;
};

// Returns true if cmd mutates robot/document/view state and must be gated by busy/revision guards.
bool isMutatingCommand(const std::string& cmd);

// Validates that input is well-formed strict JSON (size-bounded, depth-bounded, no duplicate keys,
// no raw or decoded NUL bytes, no numeric overflow).
bool validateStrictJson(const std::string& input, std::string& error_out);

// Parses a JSON request object, checks protocol version, optional expected document_id/revision,
// and dispatches to typed ops::* operations or session hooks.
DispatchResult executeRequest(const std::string& request_json, ops::EditContext& ctx,
                              const ExecutionHooks& hooks = {}, bool pretty = false);

// Returns a self-describing JSON payload listing supported protocol version, commands, and fields.
std::string buildCapabilitiesJson(bool pretty = false);

// Formats a structured JSON error envelope without requiring a parsed request.
std::string makeErrorResponseJson(const std::string& id, const std::string& cmd,
                                  const std::string& code, const std::string& message,
                                  const std::string& field = "",
                                  const std::string& document_id = "",
                                  uint64_t document_revision = 0, uint64_t pose_revision = 0,
                                  bool pretty = false);

}  // namespace agent
