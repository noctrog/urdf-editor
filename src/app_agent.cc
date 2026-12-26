#include <agent_protocol.h>
#include <app.h>
#include <editor_utils.h>
#include <fmt/format.h>
#include <robot_ops_api.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <loguru.hpp>
#include <nlohmann/json.hpp>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace {

using json = nlohmann::json;

bool pathsSameFile(const std::string& a, const std::string& b) {
    if (a.empty() || b.empty()) return false;
    std::error_code ec1;
    std::error_code ec2;
    const auto ca = std::filesystem::weakly_canonical(std::filesystem::path(a), ec1);
    const auto cb = std::filesystem::weakly_canonical(std::filesystem::path(b), ec2);
    if (!ec1 && !ec2) return ca == cb;
    return std::filesystem::path(a).lexically_normal() ==
           std::filesystem::path(b).lexically_normal();
}

bool hasPngExtension(const std::string& path) {
    std::string ext = std::filesystem::path(path).extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return ext == ".png";
}

agent::HookResult hookErr(std::string code, std::string msg, std::string field = "") {
    agent::HookResult hr;
    hr.ok = false;
    hr.error_code = std::move(code);
    hr.error_field = std::move(field);
    hr.error_message = std::move(msg);
    return hr;
}

agent::HookResult hookOk(const json& payload, bool changed = false,
                         std::vector<std::string> warnings = {}) {
    agent::HookResult hr;
    hr.ok = true;
    hr.changed = changed;
    hr.result_json = payload.dump();
    hr.warnings = std::move(warnings);
    return hr;
}

}  // namespace

uint64_t App::effectiveDocumentRevision() const {
    return command_buffer_.revision() + doc_meta_revision_;
}

void App::setAgentBridgeEnabled(bool enabled) {
    if (enabled) {
        if (agent_bridge_ && agent_bridge_->isRunning()) return;
        if (!agent_bridge_) {
            agent_bridge_ = std::make_unique<ipc::BridgeServer>();
        }
        std::string err;
        if (agent_bridge_->start(err)) {
            agent_bridge_error_.clear();
            // Keep the event loop running while minimized so local IPC requests don't stall.
            SetWindowState(FLAG_WINDOW_ALWAYS_RUN);
            (void)agent_bridge_->updateMetadata(doc_.file_path, doc_.xacro_source,
                                                robot_ ? robot_->getName() : "");
            LOG_F(INFO, "Agent Bridge enabled (pid=%lld, endpoint=%s)",
                  static_cast<long long>(agent_bridge_->pid()), agent_bridge_->endpoint().c_str());
        } else {
            agent_bridge_error_ = err;
            LOG_F(ERROR, "Failed to start Agent Bridge: %s", err.c_str());
        }
    } else {
        if (agent_bridge_ && agent_bridge_->isRunning()) {
            agent_bridge_->stop();
            ClearWindowState(FLAG_WINDOW_ALWAYS_RUN);
            LOG_F(INFO, "Agent Bridge disabled.");
        }
        agent_bridge_error_.clear();
    }
}

void App::pollAgentBridge() {
    if (!agent_bridge_ || !agent_bridge_->isRunning()) return;

    (void)agent_bridge_->updateMetadata(doc_.file_path, doc_.xacro_source,
                                        robot_ ? robot_->getName() : "");

    agent_bridge_->poll([this](const std::string& req) { return handleAgentRequest(req); },
                        /*max_requests=*/4);
}

std::string App::handleAgentRequest(const std::string& request_json) {
    ops::EditContext ctx{robot_, &command_buffer_, shader_};

    agent::ExecutionHooks hooks;
    hooks.get_document_id = [this]() { return document_id_; };
    hooks.get_document_revision = [this]() { return effectiveDocumentRevision(); };
    hooks.get_active_robot = [this]() { return robot_; };

    hooks.check_busy = [this]() -> std::optional<std::string> {
        if (hasOpenModal()) {
            return "Editor has an active modal dialog; dismiss it and retry.";
        }
        if (gui_popup_open_last_frame_) {
            return "Editor has an active popup menu; close it and retry.";
        }
        if (gizmo_.state >= RGIZMO_STATE_ACTIVE) {
            return "User is actively dragging a 3D gizmo; retry once released.";
        }
        if (pending_rename_.active() || gui_item_active_last_frame_) {
            return "User is actively editing an inspector widget; retry once finished.";
        }
        return std::nullopt;
    };

    hooks.on_mutated = [this]() {
        command_buffer_.breakMerge();
        reconcileSelection();
        xml_preview_.invalidate();
        updateWindowTitle();
        analysis_.refresh(robot_, command_buffer_.revision(), bCheckSelfCollisions_);
        if (agent_bridge_ && agent_bridge_->isRunning()) {
            (void)agent_bridge_->updateMetadata(doc_.file_path, doc_.xacro_source,
                                                robot_ ? robot_->getName() : "");
        }
    };

    hooks.on_pose_changed = [this]() {
        poses_.stopSweep();
        analysis_.refresh(robot_, command_buffer_.revision(), bCheckSelfCollisions_);
    };

    hooks.on_status = [this]() -> agent::HookResult {
        std::string sel_link;
        std::string sel_joint;
        if (auto l = std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_)) {
            sel_link = l->link.name;
        } else if (auto j = std::dynamic_pointer_cast<urdf::JointNode>(selected_node_)) {
            sel_joint = j->joint.name;
        }
        json status = {
            {"instance_id", agent_bridge_ ? agent_bridge_->instanceId() : ""},
            {"pid", agent_bridge_ ? agent_bridge_->pid() : 0},
            {"bridge_running", agent_bridge_ && agent_bridge_->isRunning()},
            {"has_robot", static_cast<bool>(robot_)},
            {"robot_name", robot_ ? robot_->getName() : ""},
            {"file", doc_.file_path},
            {"xacro_source", doc_.xacro_source},
            {"is_expanded_xacro", doc_.isExpandedXacro()},
            {"dirty", command_buffer_.isDirty()},
            {"can_undo", command_buffer_.canUndo()},
            {"can_redo", command_buffer_.canRedo()},
            {"undo_depth", command_buffer_.undoCount()},
            {"redo_depth", command_buffer_.redoCount()},
            {"selected_link", sel_link.empty() ? json(nullptr) : json(sel_link)},
            {"selected_joint", sel_joint.empty() ? json(nullptr) : json(sel_joint)},
            {"document_id", document_id_},
            {"document_revision", effectiveDocumentRevision()},
            {"pose_revision", robot_ ? robot_->poseRevision() : 0},
        };
        return hookOk(status);
    };

    auto checkUnsaved = [this](bool discard_unsaved) -> std::optional<agent::HookResult> {
        if (command_buffer_.isDirty() && !discard_unsaved) {
            return hookErr("unsaved_changes",
                           "Active document has unsaved changes; pass discard_unsaved=true to "
                           "discard them.");
        }
        return std::nullopt;
    };

    hooks.on_new = [this, checkUnsaved](const agent::NewDocArgs& args) -> agent::HookResult {
        if (args.name.empty()) {
            return hookErr("invalid_argument", "Robot name cannot be empty.", "name");
        }
        if (auto err = checkUnsaved(args.discard_unsaved)) return *err;
        newRobot();
        if (robot_) robot_->setName(args.name);
        updateWindowTitle();
        return hookOk(json{{"robot_name", args.name}, {"document_id", document_id_}},
                      /*changed=*/true);
    };

    hooks.on_open = [this, checkUnsaved](const agent::OpenDocArgs& args) -> agent::HookResult {
        if (args.path.empty()) {
            return hookErr("invalid_argument", "Missing required string field 'path'.", "path");
        }
        if (auto err = checkUnsaved(args.discard_unsaved)) return *err;
        const bool is_xacro = editor::isXacroPath(args.path);
        std::string load_err;
        if (!loadDocumentFromDisk(args.path, is_xacro, args.xacro_args, /*silent_errors=*/true,
                                  /*record_recent=*/true, &load_err)) {
            const std::string err_msg =
                load_err.empty() ? fmt::format("Failed to open '{}'.", args.path) : load_err;
            return hookErr("load_failed", err_msg, "path");
        }
        updateWindowTitle();
        return hookOk(json{{"file", doc_.file_path},
                           {"xacro_source", doc_.xacro_source},
                           {"robot_name", robot_ ? robot_->getName() : ""},
                           {"document_id", document_id_}},
                      /*changed=*/true);
    };

    hooks.on_reload = [this, checkUnsaved](const agent::ReloadDocArgs& args) -> agent::HookResult {
        if (doc_.activeDiskPath().empty()) {
            return hookErr("no_file_path", "Active document is not backed by a file on disk.");
        }
        if (auto err = checkUnsaved(args.discard_unsaved)) return *err;
        if (!reloadCurrentFile(/*silent_errors=*/true)) {
            return hookErr("load_failed", doc_.reload_status_msg.empty()
                                              ? "Failed to reload active file."
                                              : doc_.reload_status_msg);
        }
        updateWindowTitle();
        return hookOk(json{{"reloaded", doc_.activeDiskPath()}, {"document_id", document_id_}},
                      /*changed=*/true);
    };

    hooks.on_save = [this](const agent::SaveDocArgs& args) -> agent::HookResult {
        if (!robot_) return hookErr("no_robot", "No robot is loaded.");

        std::string target_path;
        const bool is_save_as = args.path.has_value();
        if (is_save_as) {
            if (args.path->empty()) {
                return hookErr("invalid_argument", "Save 'path' cannot be empty.", "path");
            }
            target_path = *args.path;
        } else {
            if (doc_.file_path.empty()) {
                return hookErr("no_file_path",
                               "Active document has no writable URDF path (expanded Xacro or "
                               "untitled); specify 'path' to Save As.",
                               "path");
            }
            target_path = doc_.file_path;
        }

        // Never overwrite an active .xacro source or any .xacro file with expanded URDF XML.
        if (editor::isXacroPath(target_path) ||
            (!doc_.xacro_source.empty() && pathsSameFile(target_path, doc_.xacro_source))) {
            return hookErr("invalid_argument",
                           "Refusing to overwrite a .xacro source with expanded URDF XML.", "path");
        }

        const bool same_as_current =
            !doc_.file_path.empty() && pathsSameFile(target_path, doc_.file_path);
        std::error_code ec;
        const bool dest_exists = std::filesystem::exists(target_path, ec);
        if (ec) {
            return hookErr(
                "write_failed",
                fmt::format("Could not inspect destination '{}': {}", target_path, ec.message()),
                "path");
        }
        if (!same_as_current && dest_exists && !args.overwrite) {
            return hookErr("file_exists",
                           fmt::format("Destination '{}' already exists; pass overwrite=true to "
                                       "replace it.",
                                       target_path),
                           "path");
        }

        // Guard against clobbering external disk edits, deleted files, or an unavailable baseline
        // timestamp on same-file save unless overwrite=true is explicitly passed.
        if (same_as_current && !args.overwrite) {
            const auto disk_mtime = editor::queryFileMtime(target_path);
            if (!doc_.disk_sync_mtime || !disk_mtime || *disk_mtime != *doc_.disk_sync_mtime) {
                return hookErr("external_conflict",
                               !doc_.disk_sync_mtime
                                   ? "Cannot verify disk modification time for active file; pass "
                                     "overwrite=true to save anyway."
                               : !disk_mtime
                                   ? "File on disk was removed or became unreadable since it was "
                                     "loaded; pass overwrite=true to recreate it."
                                   : "File on disk changed since it was loaded; reload first or "
                                     "pass overwrite=true.");
            }
        }

        const auto msgs = robot_->validate();
        size_t err_count = 0;
        size_t warn_count = 0;
        std::vector<std::string> warn_texts;
        std::string first_err;
        for (const auto& m : msgs) {
            if (m.level == urdf::ValidationMessage::kError) {
                ++err_count;
                if (first_err.empty()) first_err = m.message;
            } else {
                ++warn_count;
                warn_texts.push_back(m.message);
            }
        }
        if (err_count > 0) {
            return hookErr("validation_failed",
                           fmt::format("Cannot save: {} validation error(s) (first: {}).",
                                       err_count, first_err));
        }
        if (warn_count > 0 && !args.ignore_warnings) {
            return hookErr("validation_warnings",
                           fmt::format("Save blocked by {} validation warning(s); pass "
                                       "ignore_warnings=true to save anyway.",
                                       warn_count));
        }

        const bool allow_replace = same_as_current || args.overwrite;
        bool already_exists = false;
        if (!writeRobotToPathSilent(target_path, allow_replace, &already_exists)) {
            if (already_exists) {
                return hookErr("file_exists",
                               fmt::format("Destination '{}' already exists; pass overwrite=true "
                                           "to replace it.",
                                           target_path),
                               "path");
            }
            return hookErr("write_failed", fmt::format("Failed to write URDF '{}'.", target_path));
        }
        updateWindowTitle();
        return hookOk(json{{"saved", doc_.file_path}, {"dirty", command_buffer_.isDirty()}},
                      /*changed=*/true, std::move(warn_texts));
    };

    hooks.on_select = [this](const agent::SelectNodeArgs& args) -> agent::HookResult {
        if (!robot_) return hookErr("no_robot", "No robot is loaded.");
        if (args.clear) {
            assignSelectedNode(nullptr);
            return hookOk(json{{"selected", nullptr}});
        }
        if (!args.link.empty()) {
            auto found = ops::findLinkStrict(*robot_, args.link);
            if (!found.ok) return hookErr(found.error.code, found.error.message, found.error.field);
            assignSelectedNode(*found.value);
            if (args.focus) focusSelected();
            return hookOk(
                json{{"target_type", "link"}, {"target", args.link}, {"focused", args.focus}});
        }
        auto found = ops::findJointStrict(*robot_, args.joint);
        if (!found.ok) return hookErr(found.error.code, found.error.message, found.error.field);
        assignSelectedNode(*found.value);
        if (args.focus) focusSelected();
        return hookOk(
            json{{"target_type", "joint"}, {"target", args.joint}, {"focused", args.focus}});
    };

    hooks.on_render = [this](const agent::RenderSceneArgs& args) -> agent::HookResult {
        if (!robot_) return hookErr("no_robot", "No robot is loaded.");
        if (!hasPngExtension(args.output)) {
            return hookErr("invalid_argument", "Render 'output' must have a .png extension.",
                           "output");
        }
        if ((!doc_.file_path.empty() && pathsSameFile(args.output, doc_.file_path)) ||
            (!doc_.xacro_source.empty() && pathsSameFile(args.output, doc_.xacro_source))) {
            return hookErr("invalid_argument",
                           "Refusing to overwrite the active robot source file with a render.",
                           "output");
        }
        std::error_code ec;
        const bool out_exists = std::filesystem::exists(args.output, ec);
        if (ec) {
            return hookErr("render_failed",
                           fmt::format("Could not inspect render destination '{}': {}", args.output,
                                       ec.message()),
                           "output");
        }
        if (out_exists && !args.overwrite) {
            return hookErr("file_exists",
                           fmt::format("Render destination '{}' already exists; pass "
                                       "overwrite=true to replace it.",
                                       args.output),
                           "output");
        }

        // Compute deterministic target and framing radius from visible bounds.
        auto bounds_res = ops::computeBounds(*robot_, args.focus_link);
        if (!bounds_res.ok) {
            return hookErr(bounds_res.error.code, bounds_res.error.message, "focus");
        }
        const Vector3 center = bounds_res.value->valid ? bounds_res.value->center : Vector3Zero();
        const float radius = bounds_res.value->valid
                                 ? std::max(0.25F, Vector3Length(bounds_res.value->size) * 0.5F)
                                 : 1.0F;
        const float aspect =
            static_cast<float>(args.width) / static_cast<float>(std::max(args.height, 1));
        const float ortho_fovy = std::max(0.5F, (radius * 2.7F) / std::min(aspect, 1.0F));

        Camera cam{};
        cam.up = {0.0F, 0.0F, 1.0F};
        cam.fovy = 45.0F;
        cam.projection = (args.projection == "ortho") ? CAMERA_ORTHOGRAPHIC : CAMERA_PERSPECTIVE;

        if (args.eye) {
            const Vector3 eye = *args.eye;
            const Vector3 target = args.target.value_or(center);
            const Vector3 diff = Vector3Subtract(target, eye);
            const float dist = Vector3Length(diff);
            if (!std::isfinite(dist) || dist < 1e-4F) {
                return hookErr("invalid_argument", "'eye' and 'target' cannot be coincident.");
            }
            const Vector3 view_dir = Vector3Scale(diff, 1.0F / dist);
            if (std::abs(Vector3DotProduct(view_dir, cam.up)) > 0.9999F) {
                return hookErr("invalid_argument",
                               "Camera view direction cannot be parallel to the Z-up axis.", "eye");
            }
            cam.position = eye;
            cam.target = target;
            if (cam.projection == CAMERA_ORTHOGRAPHIC) {
                cam.fovy = ortho_fovy;
            }
        } else {
            auto parsePreset = [](const std::string& v) -> std::optional<CameraPreset> {
                if (v == "iso") return CameraPreset::kIsometric;
                if (v == "front") return CameraPreset::kFront;
                if (v == "back") return CameraPreset::kBack;
                if (v == "right") return CameraPreset::kRight;
                if (v == "left") return CameraPreset::kLeft;
                if (v == "top") return CameraPreset::kTop;
                if (v == "bottom") return CameraPreset::kBottom;
                return std::nullopt;
            };
            const auto preset = parsePreset(args.view);
            if (!preset) {
                return hookErr(
                    "invalid_argument",
                    "Unknown view preset. Use iso, front, back, left, right, top, or bottom.",
                    "view");
            }
            const Vector3 dir = cameraPresetDirection(*preset);
            const float half_fov_rad = (cam.fovy * DEG2RAD) * 0.5F;
            const float v_fit = radius / std::tan(half_fov_rad);
            const float h_fit = radius / (std::tan(half_fov_rad) * std::min(aspect, 1.0F));
            const float dist = std::max(v_fit, h_fit) * 1.35F;
            cam.target = center;
            cam.position = Vector3Add(center, Vector3Scale(dir, dist));
            if (cam.projection == CAMERA_ORTHOGRAPHIC) {
                cam.fovy = ortho_fovy;
                const float standoff = std::max(cam.fovy * 2.0F, 5.0F);
                cam.position = Vector3Add(center, Vector3Scale(dir, standoff));
            }
        }

        // Default offscreen overlays to visuals + grid unless caller specifies an explicit set.
        SceneRenderParams opts;
        opts.show_collisions = false;
        std::set<const urdf::LinkNode*> render_colliding;

        if (args.overlays) {
            opts.show_visuals = false;
            opts.show_grid = false;
            for (const std::string& s : *args.overlays) {
                if (s == "visuals") {
                    opts.show_visuals = true;
                } else if (s == "collisions") {
                    opts.show_collisions = true;
                } else if (s == "frames") {
                    opts.show_link_frames = true;
                } else if (s == "inertials") {
                    opts.show_inertials = true;
                } else if (s == "grid") {
                    opts.show_grid = true;
                } else if (s == "xray") {
                    opts.show_visuals = true;
                    opts.xray_visuals = true;
                } else if (s == "self-collisions") {
                    const auto rep = urdf::detectSelfCollisionsDetailed(*robot_);
                    for (const auto& pair : rep.pairs) {
                        if (pair.link_a) render_colliding.insert(pair.link_a.get());
                        if (pair.link_b) render_colliding.insert(pair.link_b.get());
                    }
                    opts.colliding_links = &render_colliding;
                } else {
                    return hookErr("invalid_argument", fmt::format("Unknown overlay '{}'.", s),
                                   "overlays");
                }
            }
        }

        std::string render_err;
        bool already_exists = false;
        if (!renderOffscreenPng(args.output, cam, args.width, args.height, opts, render_err,
                                args.overwrite, &already_exists)) {
            return hookErr(already_exists ? "file_exists" : "render_failed", render_err,
                           already_exists ? "output" : "");
        }

        json res = {
            {"output", args.output},
            {"width", args.width},
            {"height", args.height},
            {"camera",
             {{"eye", json::array({cam.position.x, cam.position.y, cam.position.z})},
              {"target", json::array({cam.target.x, cam.target.y, cam.target.z})},
              {"up", json::array({cam.up.x, cam.up.y, cam.up.z})},
              {"fovy", cam.fovy},
              {"projection", cam.projection == CAMERA_ORTHOGRAPHIC ? "ortho" : "persp"}}},
            {"skipped_bounds_geometries", bounds_res.value->skipped_geometries},
        };
        return hookOk(res);
    };

    return agent::executeRequest(request_json, ctx, hooks, /*pretty=*/false).json;
}
