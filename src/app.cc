#include <app.h>
#include <editor_utils.h>
#include <embedded_shaders.h>
#include <fmt/format.h>
#include <imgui.h>
#include <misc/cpp/imgui_stdlib.h>
#include <raygizmo.h>
#include <raymath.h>
#include <rlImGui.h>
#include <robot.h>
#include <scene_renderer.h>

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <functional>
#include <loguru.hpp>
#include <map>
#include <nfd.hpp>
#include <thread>

namespace {
// Set by POSIX termination signals to stop the headless event loop cleanly.
volatile std::sig_atomic_t g_headless_stop_requested = 0;
// Async-signal-safe SIGINT/SIGTERM handler requesting headless loop shutdown.
void handleHeadlessStopSignal(int /*signum*/) { g_headless_stop_requested = 1; }
}  // namespace

// Initial window dimensions (logical pixels), frame-rate cap, and SSAA scale factor.
constexpr int kDefaultScreenWidth = 1200;
constexpr int kDefaultScreenHeight = 800;
constexpr int kTargetFps = 120;
constexpr int kSupersamplingScale = 2;

// Platform-aware modifier label for menu shortcuts
#ifdef __APPLE__
constexpr const char* kModName = "Cmd";
#else
constexpr const char* kModName = "Ctrl";
#endif

App::App(int argc, char* argv[]) : bShowGrid_(true), document_id_(ipc::generateRandomId()) {
    loguru::init(argc, argv);
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "-v" && i + 1 < argc) {
            ++i;  // Skip loguru verbosity value.
            continue;
        }
        if (arg == "--agent-bridge") {
            start_agent_bridge_ = true;
            continue;
        }
        if (arg == "--headless") {
            headless_ = true;
            start_agent_bridge_ = true;
            continue;
        }
        if (!arg.empty() && arg[0] != '-' && initial_file_path_.empty()) {
            initial_file_path_ = std::move(arg);
        }
    }
}

void App::run() {
    setup();

    if (headless_) {
        while (!bWindowShouldClose_ && !g_headless_stop_requested) {
            PollInputEvents();
            pollAgentBridge();
            if (WindowShouldClose()) {
                bWindowShouldClose_ = true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    } else {
        while (!bWindowShouldClose_) {
            update();
            draw();
            if (WindowShouldClose()) {
                guardUnsavedChanges([this]() { bWindowShouldClose_ = true; });
            }
        }
    }

    cleanup();
}

void App::setup() {
    if (headless_) {
        g_headless_stop_requested = 0;
        std::signal(SIGINT, handleHeadlessStopSignal);
        std::signal(SIGTERM, handleHeadlessStopSignal);
        std::string init_err;
        if (!render::initHiddenGlWindow("URDF Editor (Headless)", LOG_WARNING, init_err)) {
            LOG_F(ERROR, "%s", init_err.c_str());
            exit_code_ = 1;
            bWindowShouldClose_ = true;
            return;
        }
        window_initialized_ = true;
        if (!render::createLightingShader(shader_, init_err)) {
            LOG_F(ERROR, "%s", init_err.c_str());
            exit_code_ = 1;
            bWindowShouldClose_ = true;
            return;
        }
        camera_ = {};
        resetCamera();
        bWindowShouldClose_ = false;
        if (!initial_file_path_.empty()) {
            std::string load_err;
            const bool is_xacro = editor::isXacroPath(initial_file_path_);
            if (!loadDocumentFromDisk(initial_file_path_, is_xacro, {}, /*silent_errors=*/true,
                                      /*record_recent=*/false, &load_err)) {
                LOG_F(ERROR, "Failed to load initial file '%s': %s", initial_file_path_.c_str(),
                      load_err.c_str());
                exit_code_ = 1;
                bWindowShouldClose_ = true;
                return;
            }
        }
        if (start_agent_bridge_) {
            setAgentBridgeEnabled(true);
            if (!agent_bridge_ || !agent_bridge_->isRunning()) {
                exit_code_ = 1;
                bWindowShouldClose_ = true;
                return;
            }
        }
        return;
    }

#if defined(__APPLE__)
    SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE | FLAG_WINDOW_HIGHDPI);
#else
    // Avoid FLAG_WINDOW_HIGHDPI on non-Apple GLFW backends: raylib computes
    // screenScale = fbSize / requestedSize during InitWindow() before registering
    // WindowSizeCallback, which misinterprets tiling-WM initial resizes as non-uniform DPI.
    SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE);
#endif
    InitWindow(kDefaultScreenWidth, kDefaultScreenHeight, "URDF Editor");
    window_initialized_ = IsWindowReady();
    if (!window_initialized_) {
        LOG_F(ERROR, "Failed to initialize editor window.");
        exit_code_ = 1;
        bWindowShouldClose_ = true;
        return;
    }

    // Flush immediate tiling-WM configure events and sync raylib if the WM resized
    // the window before raylib registered its WindowSizeCallback inside InitWindow().
    if (GLFWwindow* win = glfwGetCurrentContext()) {
        glfwPollEvents();
        int actual_w = 0;
        int actual_h = 0;
        glfwGetWindowSize(win, &actual_w, &actual_h);
        if (actual_w > 0 && actual_h > 0 &&
            (actual_w != GetScreenWidth() || actual_h != GetScreenHeight())) {
            GLFWwindowsizefun cb = glfwSetWindowSizeCallback(win, nullptr);
            glfwSetWindowSizeCallback(win, cb);
            if (cb) {
                cb(win, actual_w, actual_h);
            }
        }
    }

    std::string shader_err;
    if (!render::createLightingShader(shader_, shader_err)) {
        LOG_F(ERROR, "%s", shader_err.c_str());
        exit_code_ = 1;
        bWindowShouldClose_ = true;
        return;
    }

    // Define the camera to look into our 3d world
    camera_ = {};
    resetCamera();
    bWindowShouldClose_ = false;

    outline_shader_ =
        LoadShaderFromMemory(embedded_shaders::kOutlineVertex, embedded_shaders::kOutlineFragment);
    outline_loc_width_ = GetShaderLocation(outline_shader_, "outlineWidth");
    outline_loc_viewport_ = GetShaderLocation(outline_shader_, "viewportSize");
    outline_loc_color_ = GetShaderLocation(outline_shader_, "outlineColor");
    outline_loc_center_ = GetShaderLocation(outline_shader_, "objectCenter");

    gizmo_ = rgizmo_create();
    gizmo_initialized_ = true;

    SetExitKey(KEY_NULL);
    SetTargetFPS(kTargetFps);
    rlImGuiSetup(true);
    rlimgui_initialized_ = true;
    installPlatformGestures();
    gestures_installed_ = true;

    recent_files_path_ = editor::defaultRecentFilesPath();
    recent_files_ = editor::loadRecentFiles(recent_files_path_);

    if (!initial_file_path_.empty()) {
        loadFile(initial_file_path_);
    }
    if (start_agent_bridge_) {
        setAgentBridgeEnabled(true);
    }
    updateWindowTitle();
}

Rectangle App::getViewportRect() const {
    const float screen_w = static_cast<float>(GetScreenWidth());
    const float min_panel = std::min(kMinSidePanelWidth, std::max(1.0F, screen_w * 0.5F));
    const float max_panel = std::max(min_panel, screen_w - kMinViewportWidth);
    const float panel_w = std::clamp(side_panel_width_, min_panel, max_panel);
    const float vp_w = std::max(1.0F, screen_w - panel_w);
    const float vp_h = std::max(1.0F, static_cast<float>(GetScreenHeight()) -
                                          static_cast<float>(menubar_height_) - kStatusBarHeight);
    return {panel_w, static_cast<float>(menubar_height_), vp_w, vp_h};
}

void App::update() {
    const uint64_t rev_before = command_buffer_.revision();
    command_buffer_.execute();
    if (command_buffer_.revision() != rev_before) {
        reconcileSelection();
    }
    pollAgentBridge();
    updateJointSweep();
    updateWindowTitle();
    analysis_.refresh(robot_, command_buffer_.revision(), bCheckSelfCollisions_);

    // Always drain platform gestures each frame so gestures over the sidebar/modals don't queue.
    const PlatformGestureDelta gestures = consumePlatformGestures();

    // Suspend viewport camera controls and ray picking while any modal is active or pending so
    // clicks/scrolls/MMB drags cannot interact through the dialog.
    if (hasOpenModal()) {
        camera_mmb_dragging_ = false;
        hovered_node_.reset();
        return;
    }

    // Viewport hover & HUD check (guard HUD rect directly to avoid 1-frame lag).
    const Vector2 mouse = GetMousePosition();
    const bool over_hud = CheckCollisionPointRec(mouse, viewport_hud_rect_);

    // Update camera whenever hovered or an MMB drag is already active.
    if (viewport_hovered_ || camera_mmb_dragging_) {
        const PlatformGestureDelta empty_gestures{0.0F, 0.0F, 0};
        updateCamera((viewport_hovered_ && !over_hud) ? gestures : empty_gestures);
    }

    if (!viewport_hovered_ || over_hud) {
        hovered_node_.reset();
    } else if (gizmo_.state < RGIZMO_STATE_HOT && robot_) {
        const Rectangle vp = getViewportRect();
        Vector2 viewport_mouse = {mouse.x - vp.x, mouse.y - vp.y};
        Ray ray = GetScreenToWorldRayEx(viewport_mouse, camera_, static_cast<int>(vp.width),
                                        static_cast<int>(vp.height));

        auto hit = robot_->getLink(ray, bShowCollisions_, bShowVisuals_);

        hovered_node_ = hit ? hit->link : nullptr;

        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            if (!hit) {
                selectNode(nullptr);
                last_viewport_click_link_.reset();
                last_viewport_click_time_ = -1.0;
            } else {
                const double now = GetTime();
                constexpr double kDoubleClickSec = 0.35;
                constexpr float kDoubleClickDistPx = 6.0F;
                const bool is_double_click =
                    (last_viewport_click_time_ >= 0.0) &&
                    (now - last_viewport_click_time_ <= kDoubleClickSec) &&
                    (Vector2Distance(mouse, last_viewport_click_pos_) <= kDoubleClickDistPx) &&
                    (last_viewport_click_link_.lock() == hit->link);
                selectNode(hit->link);
                if (hit->type == urdf::HitResult::kVisual) {
                    pending_tab_ = hit->index;
                    selected_origin_ref_ = {urdf::OriginRef::Kind::kVisual,
                                            static_cast<size_t>(hit->index)};
                } else {
                    int num_visuals = static_cast<int>(hit->link->link.visual.size());
                    pending_tab_ = num_visuals + hit->index;
                    selected_origin_ref_ = {urdf::OriginRef::Kind::kCollision,
                                            static_cast<size_t>(hit->index)};
                }
                if (is_double_click) {
                    focusNode(hit->link);
                    last_viewport_click_link_.reset();
                    last_viewport_click_time_ = -1.0;
                } else {
                    last_viewport_click_time_ = now;
                    last_viewport_click_pos_ = mouse;
                    last_viewport_click_link_ = hit->link;
                }
            }
        }
    }

    //----------------------------------------------------------------------------------
}

void App::drawMenu() {
    rlImGuiBegin();

    // Handle OS drag-and-drop URDF opens here so we can ignore drops while a modal is open
    // (always draining raylib's drop buffer so ignored drops do not fire later).
    if (IsFileDropped()) {
        FilePathList dropped = LoadDroppedFiles();
        std::string dropped_urdf;
        if (!hasOpenModal() && !ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId)) {
            for (unsigned int i = 0; i < dropped.count; ++i) {
                if (dropped.paths[i] && editor::hasUrdfExtension(dropped.paths[i])) {
                    dropped_urdf = dropped.paths[i];
                    break;
                }
            }
        }
        UnloadDroppedFiles(dropped);
        if (!dropped_urdf.empty()) {
            guardUnsavedChanges([this, dropped_urdf]() { loadFile(dropped_urdf); });
        }
    }

    pollAutoReload();
    handleShortcuts();
    drawToolbar();
    pending_rename_.seen_this_frame = false;
    drawSideMenu();
    if (pending_rename_.active() && !pending_rename_.seen_this_frame) {
        flushPendingRename();
    }
    drawViewport();
    analysis_.refresh(robot_, command_buffer_.revision(), bCheckSelfCollisions_);
    drawValidationPanel();
    drawJointStatesPanel();
    drawXmlPreviewPanel();
    drawStatusBar();
    drawActiveModal();

    // Capture ImGui interaction state while the ImGui frame is live so App::update() (which runs
    // before rlImGuiBegin()) can guard live agent mutations without clobbering active edits.
    gui_item_active_last_frame_ = ImGui::IsAnyItemActive();
    gui_popup_open_last_frame_ = ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId);

    // Seal property-edit command coalescing once no widget, gizmo, or popup is actively editing.
    if (!gui_item_active_last_frame_ && gizmo_.state < RGIZMO_STATE_ACTIVE && !hasOpenModal() &&
        !gui_popup_open_last_frame_) {
        command_buffer_.breakMerge();
    }

    rlImGuiEnd();
}

void App::draw() {
    if (IsWindowMinimized()) {
        // Reconcile any active widget/gizmo edits before clearing cached ImGui flags so
        // minimizing cannot leave live agent mutations stuck as "busy" or drop in-flight edits.
        if (gui_item_active_last_frame_ || pending_rename_.active() ||
            gizmo_.state >= RGIZMO_STATE_ACTIVE) {
            commitActiveEdits();
            resetGizmoState();
        }
        gui_item_active_last_frame_ = false;
        gui_popup_open_last_frame_ = false;
        // Keep the loop responsive for the Agent Bridge while skipping 3D/UI rendering overhead.
        BeginDrawing();
        EndDrawing();
        return;
    }

    // Compute viewport rect (right of side panel, below menu bar)
    const Rectangle viewport = getViewportRect();
    const int vp_w = static_cast<int>(viewport.width);
    const int vp_h = static_cast<int>(viewport.height);

    // Render at 2x resolution when supersampling is enabled
    int scale = bSupersampling_ ? kSupersamplingScale : 1;
    int tex_w = vp_w * scale;
    int tex_h = vp_h * scale;

    // Recreate FBO if viewport size changed
    scene_fb_.ensureSize(tex_w, tex_h);

    // 1. Render 3D scene into texture
    if (scene_fb_.valid()) {
        BeginTextureMode(scene_fb_.target());
        drawScene(viewport);
        EndTextureMode();
    }

    // 2. Draw ImGui overlay (includes viewport image)
    BeginDrawing();
    ClearBackground(DARKGRAY);
    drawMenu();
    EndDrawing();
}

void App::flushPendingRename() {
    if (!pending_rename_.active()) return;
    RenameTarget target = std::move(pending_rename_.target);
    std::string draft = std::move(pending_rename_.draft);
    pending_rename_.clear();
    applyRename(target, draft);
}

void App::commitActiveEdits() {
    flushPendingRename();
    command_buffer_.execute();
    command_buffer_.breakMerge();
    reconcileSelection();
}

void App::guardUnsavedChanges(std::function<void()> action) {
    commitActiveEdits();
    if (command_buffer_.isDirty()) {
        openModal(DiscardModal{std::move(action)});
    } else {
        action();
    }
}

void App::resetGizmoState() {
    if (prev_gizmo_state_ >= RGIZMO_STATE_ACTIVE || gizmo_.state >= RGIZMO_STATE_ACTIVE) {
        command_buffer_.breakMerge();
    }
    gizmo_unsnapped_origin_.reset();
    prev_gizmo_state_ = RGIZMO_STATE_COLD;
    gizmo_.state = RGIZMO_STATE_COLD;
    gizmo_.update.angle = 0.0f;
    gizmo_.update.translation = Vector3Zero();
}

void App::dismissMirrorModal() {
    if (auto* mirror = std::get_if<MirrorModal>(&active_modal_)) {
        if (modal_needs_open_) {
            active_modal_.emplace<std::monostate>();
            modal_needs_open_ = false;
        } else {
            // Keep MirrorModal alive for one frame so drawActiveModal() can invoke
            // ImGui::CloseCurrentPopup() instead of orphaning it in g.OpenPopupStack.
            mirror->source_link.reset();
        }
    }
}

void App::assignSelectedNode(const urdf::TreeNodePtr& node) {
    selected_node_ = node;
    selected_origin_ref_.clear();
    resetGizmoState();
    pending_tab_ = -1;
    rename_error_.clear();
    inertial_error_.clear();
    inertial_warning_.clear();
}

void App::selectNode(const urdf::TreeNodePtr& node) {
    commitActiveEdits();
    assignSelectedNode(node);
}

void App::clearSelection() {
    pending_rename_.clear();
    assignSelectedNode(nullptr);
    hovered_node_.reset();
    focused_node_.reset();
    last_viewport_click_link_.reset();
    last_viewport_click_time_ = -1.0;
    dismissMirrorModal();
    material_rename_error_.clear();
}

void App::reconcileSelection() {
    if (!robot_) {
        clearSelection();
        return;
    }
    if (selected_node_ && !editor::robotContainsNode(*robot_, selected_node_)) {
        assignSelectedNode(nullptr);
    }
    if (hovered_node_ && !editor::robotContainsNode(*robot_, hovered_node_)) {
        hovered_node_.reset();
    }
    if (focused_node_ && !editor::robotContainsNode(*robot_, focused_node_)) {
        focused_node_.reset();
    }
    if (const auto* mirror = std::get_if<MirrorModal>(&active_modal_)) {
        if (!mirror->source_link || !editor::robotContainsNode(*robot_, mirror->source_link)) {
            dismissMirrorModal();
        }
    }
    if (selected_origin_ref_.isValid() &&
        !editor::isOriginRefValidForNode(selected_node_, selected_origin_ref_)) {
        selected_origin_ref_.clear();
        resetGizmoState();
    }
}

void App::performUndo() {
    pending_rename_.clear();
    command_buffer_.undo();
    reconcileSelection();
}

void App::performRedo() {
    pending_rename_.clear();
    command_buffer_.redo();
    reconcileSelection();
}

void App::newRobot() {
    clearSelection();
    analysis_.clear();
    xml_preview_.invalidate();
    command_buffer_.reset();
    urdf::LinkNodePtr root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
    robot_ = std::make_shared<urdf::Robot>(root);
    std::error_code cwd_ec;
    const auto cwd = std::filesystem::current_path(cwd_ec);
    if (!cwd_ec) {
        robot_->setUrdfDir(cwd.string());
    }
    robot_->setShader(shader_);
    document_id_ = ipc::generateRandomId();
    doc_meta_revision_ = 0;
    doc_ = {};
    poses_.resetForNewDocument();
}

void App::reportLoadError(std::string message, bool silent, bool missing_xacro) {
    if (silent) {
        doc_.setReloadError(std::move(message));
    } else {
        openModal(LoadErrorModal{std::move(message), missing_xacro, 0.0});
    }
}

void App::activateLoadedRobot(urdf::RobotPtr new_robot, const std::string& file_path,
                              const std::string& xacro_source,
                              std::vector<std::pair<std::string, std::string>> xacro_args,
                              std::optional<std::filesystem::file_time_type> loaded_mtime,
                              bool record_recent) {
    // Prepare the candidate robot before clearing history or swapping the active document.
    new_robot->setShader(shader_);
    new_robot->buildGeometry();
    new_robot->forwardKinematics();

    const std::string prev_disk_path = doc_.activeDiskPath();
    clearSelection();
    analysis_.clear();
    xml_preview_.invalidate();
    command_buffer_.reset();
    poses_.stopSweep();
    robot_ = std::move(new_robot);
    document_id_ = ipc::generateRandomId();
    doc_meta_revision_ = 0;

    auto normalizeAbsPath = [](const std::string& p) -> std::string {
        if (p.empty()) return {};
        std::error_code abs_ec;
        const auto abs = std::filesystem::absolute(std::filesystem::path(p), abs_ec);
        return abs_ec ? p : abs.lexically_normal().string();
    };

    DocumentState next_doc;
    next_doc.file_path = normalizeAbsPath(file_path);
    next_doc.xacro_source = normalizeAbsPath(xacro_source);
    if (!xacro_source.empty()) {
        next_doc.xacro_args = std::move(xacro_args);
    }
    const std::string& disk_path = next_doc.activeDiskPath();
    const auto sync_mtime = loaded_mtime ? loaded_mtime : editor::queryFileMtime(disk_path);
    next_doc.disk_sync_mtime = sync_mtime;
    next_doc.watched_mtime = sync_mtime;
    doc_ = std::move(next_doc);

    if (doc_.activeDiskPath() != prev_disk_path) {
        poses_.resetForNewDocument();
    }
    if (record_recent) {
        recordRecentFile(doc_.activeDiskPath());
    }
}

bool App::loadDocumentFromDisk(const std::string& path, bool is_xacro,
                               const std::vector<std::pair<std::string, std::string>>& xacro_args,
                               bool silent_errors, bool record_recent, std::string* error_out) {
    auto handleErr = [&](std::string msg, bool missing_xacro = false) {
        if (error_out) {
            *error_out = std::move(msg);
        } else {
            reportLoadError(std::move(msg), silent_errors, missing_xacro);
        }
    };
    const auto pre_load_mtime = editor::queryFileMtime(path);
    if (is_xacro) {
        const urdf::XacroResult xacro_res = urdf::expandXacroFile(path, xacro_args);
        if (!xacro_res.ok) {
            handleErr(xacro_res.error, xacro_res.executable_not_found);
            return false;
        }
        std::error_code dir_ec;
        const std::filesystem::path abs_path = std::filesystem::absolute(path, dir_ec);
        const std::string urdf_dir = (!dir_ec ? abs_path : std::filesystem::path(path))
                                         .parent_path()
                                         .lexically_normal()
                                         .string();
        auto res = urdf::buildRobotFromString(xacro_res.xml, urdf_dir);
        if (!res.value) {
            handleErr(res.error);
            return false;
        }
        // Keep current_file_path_ empty so Save prompts for a .urdf path instead of overwriting
        // .xacro.
        activateLoadedRobot(*res.value, "", path, xacro_args, pre_load_mtime, record_recent);
        return true;
    }

    auto res = urdf::buildRobot(path.c_str());
    if (!res.value) {
        handleErr(res.error);
        return false;
    }
    activateLoadedRobot(*res.value, path, "", {}, pre_load_mtime, record_recent);
    return true;
}

void App::loadFile(const std::string& path) {
    const bool is_xacro = editor::isXacroPath(path);
    if (is_xacro) {
        const std::vector<urdf::XacroArg> args = urdf::parseXacroArgs(path);
        if (!args.empty()) {
            XacroArgsModal modal;
            modal.path = path;
            modal.args.reserve(args.size());
            for (const auto& arg : args) {
                modal.args.push_back(
                    {arg.name, arg.default_value, arg.default_value, arg.has_default});
            }
            openModal(std::move(modal));
            return;
        }
    }
    loadDocumentFromDisk(path, is_xacro, {}, /*silent_errors=*/false, /*record_recent=*/true);
}

bool App::reloadCurrentFile(bool silent_errors) {
    const std::string path = doc_.activeDiskPath();
    if (path.empty()) return false;

    // Snapshot joint poses and current selection/focus by name so reloading keeps context.
    struct NodeIdentity {
        std::string name;
        bool is_link = false;
        bool is_joint = false;
    };
    auto captureNode = [](const urdf::TreeNodePtr& node) -> NodeIdentity {
        if (auto link = std::dynamic_pointer_cast<urdf::LinkNode>(node)) {
            return {link->link.name, true, false};
        }
        if (auto joint = std::dynamic_pointer_cast<urdf::JointNode>(node)) {
            return {joint->joint.name, false, true};
        }
        return {};
    };
    auto findNode = [&](const NodeIdentity& id) -> urdf::TreeNodePtr {
        urdf::TreeNodePtr found;
        if (id.is_link) {
            robot_->forEveryLink([&](const urdf::LinkNodePtr& l) {
                if (!found && l->link.name == id.name) found = l;
            });
        } else if (id.is_joint) {
            robot_->forEveryJoint([&](const urdf::JointNodePtr& j) {
                if (!found && j->joint.name == id.name) found = j;
            });
        }
        return found;
    };

    std::map<std::string, float> saved_q;
    NodeIdentity saved_selected;
    NodeIdentity saved_focused;
    if (robot_) {
        saved_q = editor::captureJointPositions(*robot_);
        saved_selected = captureNode(selected_node_);
        saved_focused = captureNode(focused_node_);
    }

    const bool is_xacro = doc_.isExpandedXacro();
    const auto saved_args = doc_.xacro_args;
    const bool loaded = loadDocumentFromDisk(path, is_xacro, saved_args, silent_errors,
                                             /*record_recent=*/false);

    if (loaded && robot_) {
        editor::applyJointPositions(*robot_, saved_q, true);
        if (auto sel = findNode(saved_selected)) selectNode(sel);
        if (auto foc = findNode(saved_focused)) focused_node_ = foc;
        doc_.setReloadSuccess(GetTime());
    }
    return loaded;
}

void App::pollAutoReload() {
    if (!bAutoReload_) return;
    const std::string& path = doc_.activeDiskPath();
    if (path.empty() || command_buffer_.isDirty()) return;
    if (hasOpenModal() || ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId)) return;
    if (gizmo_.state >= RGIZMO_STATE_ACTIVE || ImGui::IsAnyItemActive()) {
        return;
    }

    const double now = GetTime();
    constexpr double kPollIntervalSec = 0.5;
    if (now - doc_.last_auto_reload_poll < kPollIntervalSec) return;
    doc_.last_auto_reload_poll = now;

    const auto current_mtime = editor::queryFileMtime(path);
    if (!current_mtime) return;
    if (doc_.watched_mtime && *current_mtime == *doc_.watched_mtime) return;

    constexpr int kMaxAutoReloadRetries = 3;
    if (doc_.failed_reload_mtime && *current_mtime == *doc_.failed_reload_mtime) {
        if (doc_.failed_reload_attempts > kMaxAutoReloadRetries ||
            now < doc_.next_auto_reload_retry) {
            return;
        }
    } else {
        doc_.resetAutoReloadBackoff();
    }

    if (!reloadCurrentFile(/*silent_errors=*/true)) {
        // Retry with bounded exponential backoff on the same timestamp to recover from transient
        // partial writes or xacro include saves, without spamming disk forever on persistent
        // syntax errors. Compute deadline after the failed load so slow xacro failures do not
        // consume the backoff window.
        doc_.failed_reload_mtime = current_mtime;
        ++doc_.failed_reload_attempts;
        const double delay = std::min(
            4.0, 0.5 * static_cast<double>(1 << std::min(doc_.failed_reload_attempts - 1, 3)));
        const double finished = GetTime();
        doc_.last_auto_reload_poll = finished;
        doc_.next_auto_reload_retry = finished + delay;
    }
}

void App::openFile() {
    NFD::UniquePath out_path;
    nfdfilteritem_t filter_item[1] = {{"URDF / Xacro file", "urdf,xml,xacro"}};
    nfdresult_t result = NFD::OpenDialog(out_path, filter_item, 1);
    if (result == NFD_OKAY) {
        loadFile(out_path.get());
    } else if (result == NFD_CANCEL) {
        LOG_F(INFO, "User pressed cancel.");
    } else {
        LOG_F(ERROR, "Error: %s", NFD::GetError());
    }
}

bool App::writeRobotToPathSilent(const std::string& path, bool allow_replace,
                                 bool* already_exists_out) {
    if (already_exists_out) *already_exists_out = false;
    if (!robot_) return false;
    commitActiveEdits();

    // exportRobot() rebases relative asset paths non-destructively for path's directory, so a
    // failed write leaves robot_ completely untouched and undo/redo history stays intact.
    if (exportRobot(*robot_, path, allow_replace, already_exists_out)) {
        std::error_code dir_ec;
        const std::filesystem::path abs_path = std::filesystem::absolute(path, dir_ec);
        const std::string normalized_path =
            (!dir_ec ? abs_path : std::filesystem::path(path)).lexically_normal().string();
        const std::string target_dir =
            std::filesystem::path(normalized_path).parent_path().lexically_normal().string();
        if (!target_dir.empty()) {
            robot_->setUrdfDir(target_dir);
        }
        xml_preview_.invalidate();
        const bool path_changed = (doc_.file_path != normalized_path);
        DocumentState saved_doc;
        saved_doc.file_path = normalized_path;
        const auto saved_mtime = editor::queryFileMtime(normalized_path);
        saved_doc.disk_sync_mtime = saved_mtime;
        saved_doc.watched_mtime = saved_mtime;
        doc_ = std::move(saved_doc);
        if (path_changed) {
            ++doc_meta_revision_;
        }
        command_buffer_.setSavePoint();
        recordRecentFile(normalized_path);
        return true;
    }
    return false;
}

bool App::writeRobotToPath(const std::string& path) {
    if (writeRobotToPathSilent(path)) return true;
    openModal(SaveErrorModal{fmt::format("Could not write URDF file '{}'.", path)});
    return false;
}

void App::saveToPath(const std::string& path) {
    if (!robot_) return;
    commitActiveEdits();
    std::vector<urdf::ValidationMessage> messages = robot_->validate();
    if (messages.empty()) {
        if (writeRobotToPath(path)) {
            LOG_F(INFO, "Saved URDF: %s", path.c_str());
        }
    } else {
        openModal(ValidationModal{path, std::move(messages)});
    }
}

void App::saveFile() {
    if (!robot_) return;
    if (!doc_.file_path.empty()) {
        const std::string path = doc_.file_path;
        saveToPath(path);
    } else {
        saveFileAs();
    }
}

void App::saveFileAs() {
    if (!robot_) return;
    NFD::UniquePath out_path;
    nfdfilteritem_t filter_item[1] = {{"URDF file", "urdf"}};
    nfdresult_t result = NFD::SaveDialog(out_path, filter_item, 1);
    if (result == NFD_OKAY) {
        saveToPath(out_path.get());
    } else if (result == NFD_CANCEL) {
        LOG_F(INFO, "User pressed cancel.");
    } else {
        LOG_F(ERROR, "Error: %s", NFD::GetError());
    }
}

void App::recordRecentFile(const std::string& path) {
    editor::addRecentFile(recent_files_, path);
    editor::saveRecentFiles(recent_files_path_, recent_files_);
}

void App::resetAllJoints() {
    if (!robot_) return;
    poses_.stopSweep();
    robot_->forEveryJoint([](const urdf::JointNodePtr& j) {
        if (!j->joint.isArticulated()) {
            j->q = 0.0F;
            return;
        }
        const editor::JointRange range = editor::jointMotionRange(j->joint, kPrismaticDefaultRange);
        j->q = std::clamp(0.0F, range.min, range.max);
    });
    robot_->forwardKinematics();
}

void App::updateWindowTitle() {
    std::string title = "URDF Editor";
    if (robot_) {
        title = fmt::format("URDF Editor - {}{}", doc_.displayName(),
                            command_buffer_.isDirty() ? "*" : "");
    }
    if (title != last_window_title_) {
        SetWindowTitle(title.c_str());
        last_window_title_ = std::move(title);
    }
}

void App::handleShortcuts() {
    ImGuiIO& io = ImGui::GetIO();
    if (io.WantTextInput) return;
    if (hasOpenModal() || ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId)) return;
    if (gizmo_.state >= RGIZMO_STATE_ACTIVE || ImGui::IsAnyItemActive()) {
        return;
    }

    if (ImGui::IsKeyChordPressed(ImGuiMod_Shortcut | ImGuiKey_Z)) {
        performUndo();
    } else if (ImGui::IsKeyChordPressed(ImGuiMod_Shortcut | ImGuiKey_Y) ||
               ImGui::IsKeyChordPressed(ImGuiMod_Shortcut | ImGuiMod_Shift | ImGuiKey_Z)) {
        performRedo();
    } else if (ImGui::IsKeyChordPressed(ImGuiMod_Shortcut | ImGuiKey_O)) {
        guardUnsavedChanges([this]() { openFile(); });
    } else if (ImGui::IsKeyChordPressed(ImGuiMod_Shortcut | ImGuiKey_R)) {
        if (!doc_.activeDiskPath().empty()) {
            guardUnsavedChanges([this]() { reloadCurrentFile(); });
        }
    } else if (ImGui::IsKeyChordPressed(ImGuiMod_Shortcut | ImGuiMod_Shift | ImGuiKey_S)) {
        if (robot_) saveFileAs();
    } else if (ImGui::IsKeyChordPressed(ImGuiMod_Shortcut | ImGuiKey_S)) {
        if (robot_) saveFile();
    } else if (ImGui::IsKeyChordPressed(ImGuiMod_Shortcut | ImGuiKey_N)) {
        guardUnsavedChanges([this]() { newRobot(); });
    } else if (ImGui::IsKeyChordPressed(ImGuiMod_Shortcut | ImGuiKey_J)) {
        auto link_node = std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_);
        if (link_node) {
            createJoint(link_node);
        }
    } else if (ImGui::IsKeyChordPressed(ImGuiMod_Shortcut | ImGuiKey_D)) {
        auto link_node = std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_);
        if (link_node && !link_node->parent.expired()) {
            duplicateSubtree(link_node);
        }
    } else if (ImGui::IsKeyChordPressed(ImGuiMod_Shortcut | ImGuiKey_M)) {
        if (auto mirror_link = mirrorableLinkForSelection()) {
            openMirrorModal(mirror_link);
        }
    } else if (ImGui::IsKeyPressed(ImGuiKey_Delete) || ImGui::IsKeyPressed(ImGuiKey_Backspace)) {
        deleteSelectedJoint();
    }
    if (ImGui::IsKeyPressed(ImGuiKey_F, false) && !io.KeyCtrl && !io.KeySuper && !io.KeyAlt) {
        if (io.KeyShift) {
            focusRoot();
        } else {
            focusSelected();
        }
    }
    if (ImGui::IsKeyPressed(ImGuiKey_Home, false) && !io.KeyAlt && !io.KeyShift) {
        resetCamera();
    }
    const bool no_extra_mods = !io.KeyAlt && !io.KeyShift;
    const bool opposite_mod = io.KeyCtrl || io.KeySuper;
    if (no_extra_mods && !opposite_mod && ImGui::IsKeyPressed(ImGuiKey_Keypad0, false)) {
        setCameraPreset(CameraPreset::kIsometric);
    }
    if (no_extra_mods && ImGui::IsKeyPressed(ImGuiKey_Keypad1, false)) {
        setCameraPreset(opposite_mod ? CameraPreset::kBack : CameraPreset::kFront);
    }
    if (no_extra_mods && ImGui::IsKeyPressed(ImGuiKey_Keypad3, false)) {
        setCameraPreset(opposite_mod ? CameraPreset::kLeft : CameraPreset::kRight);
    }
    if (no_extra_mods && ImGui::IsKeyPressed(ImGuiKey_Keypad7, false)) {
        setCameraPreset(opposite_mod ? CameraPreset::kBottom : CameraPreset::kTop);
    }
    if (no_extra_mods && !opposite_mod && ImGui::IsKeyPressed(ImGuiKey_Keypad5, false)) {
        toggleCameraProjection();
    }
}

void App::createJoint(const urdf::LinkNodePtr& parent) {
    if (!parent || !robot_) return;
    command_buffer_.add(std::make_shared<CreateJointCommand>("new_joint", parent, robot_));
}

void App::duplicateSubtree(const urdf::LinkNodePtr& link) {
    if (!link || link->parent.expired() || !robot_) return;
    command_buffer_.add(std::make_shared<CloneSubtreeCommand>(link, robot_, shader_));
}

void App::deleteSelectedJoint() {
    if (auto joint_node = std::dynamic_pointer_cast<urdf::JointNode>(selected_node_)) {
        command_buffer_.add(std::make_shared<DeleteJointCommand>(joint_node, robot_));
    } else if (auto link_node = std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_)) {
        if (auto parent_joint = link_node->parent.lock()) {
            command_buffer_.add(std::make_shared<DeleteJointCommand>(parent_joint, robot_));
        }
    }
}

void App::drawToolbar() {
    if (ImGui::BeginMainMenuBar()) {
        if (ImGui::BeginMenu("File")) {
            if (ImGui::MenuItem("New Robot", fmt::format("{}+N", kModName).c_str())) {
                guardUnsavedChanges([this]() { newRobot(); });
            }
            if (ImGui::MenuItem("Open", fmt::format("{}+O", kModName).c_str())) {
                guardUnsavedChanges([this]() { openFile(); });
            }
            if (ImGui::BeginMenu("Open Recent", !recent_files_.empty())) {
                std::map<std::string, int> basename_counts;
                for (const std::string& p : recent_files_) {
                    basename_counts[std::filesystem::path(p).filename().string()]++;
                }

                std::string chosen_path;
                for (size_t i = 0; i < recent_files_.size(); ++i) {
                    const std::string& path = recent_files_[i];
                    const std::filesystem::path fs_path(path);
                    const std::string filename = fs_path.filename().string();
                    std::string display = filename.empty() ? path : filename;
                    if (!filename.empty() && basename_counts[filename] > 1) {
                        const std::string parent = fs_path.parent_path().filename().string();
                        if (!parent.empty()) {
                            display = fmt::format("{} ({})", filename, parent);
                        }
                    }
                    // Escape any '##' in filenames so ImGui does not truncate the label.
                    std::string safe_display = display;
                    size_t pos = 0;
                    while ((pos = safe_display.find("##", pos)) != std::string::npos) {
                        safe_display.replace(pos, 2, "# #");
                        pos += 2;
                    }
                    ImGui::PushID(static_cast<int>(i));
                    if (ImGui::MenuItem(safe_display.c_str())) {
                        chosen_path = path;
                    }
                    if (ImGui::IsItemHovered()) {
                        ImGui::SetTooltip("%s", path.c_str());
                    }
                    ImGui::PopID();
                }
                ImGui::Separator();
                if (ImGui::MenuItem("Clear Recent")) {
                    recent_files_.clear();
                    editor::saveRecentFiles(recent_files_path_, recent_files_);
                }
                ImGui::EndMenu();
                if (!chosen_path.empty()) {
                    guardUnsavedChanges([this, chosen_path]() {
                        std::error_code ec;
                        if (!std::filesystem::exists(chosen_path, ec)) {
                            recent_files_.erase(std::remove(recent_files_.begin(),
                                                            recent_files_.end(), chosen_path),
                                                recent_files_.end());
                            editor::saveRecentFiles(recent_files_path_, recent_files_);
                        }
                        loadFile(chosen_path);
                    });
                }
            }

            if (ImGui::MenuItem("Reload", fmt::format("{}+R", kModName).c_str(), false,
                                !doc_.activeDiskPath().empty())) {
                guardUnsavedChanges([this]() { reloadCurrentFile(); });
            }
            if (ImGui::MenuItem("Auto-Reload on Change", nullptr, &bAutoReload_)) {
                if (bAutoReload_) {
                    doc_.watched_mtime = editor::queryFileMtime(doc_.activeDiskPath());
                    doc_.resetAutoReloadBackoff();
                    doc_.last_auto_reload_poll = GetTime();
                }
            }
            ImGui::Separator();
            if (ImGui::MenuItem("Save", fmt::format("{}+S", kModName).c_str(), false,
                                static_cast<bool>(robot_))) {
                saveFile();
            }
            if (ImGui::MenuItem("Save As...", fmt::format("{}+Shift+S", kModName).c_str(), false,
                                static_cast<bool>(robot_))) {
                saveFileAs();
            }
            ImGui::Separator();
            if (ImGui::MenuItem("Exit", "Alt+F4")) {
                guardUnsavedChanges([this]() { bWindowShouldClose_ = true; });
            }

            ImGui::EndMenu();
        }

        if (ImGui::BeginMenu("Edit")) {
            if (ImGui::MenuItem("Undo", fmt::format("{}+Z", kModName).c_str(), false,
                                command_buffer_.canUndo())) {
                performUndo();
            }
            if (ImGui::MenuItem("Redo", fmt::format("{}+Y", kModName).c_str(), false,
                                command_buffer_.canRedo())) {
                performRedo();
            }
            ImGui::Separator();
            if (ImGui::MenuItem("New Robot", fmt::format("{}+N", kModName).c_str())) {
                guardUnsavedChanges([this]() { newRobot(); });
            }
            auto link_node = std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_);
            if (ImGui::MenuItem("Create Joint", fmt::format("{}+J", kModName).c_str(), false,
                                link_node != nullptr)) {
                createJoint(link_node);
            }
            bool can_duplicate = link_node && !link_node->parent.expired();
            if (ImGui::MenuItem("Duplicate", fmt::format("{}+D", kModName).c_str(), false,
                                can_duplicate)) {
                duplicateSubtree(link_node);
            }
            auto mirror_link = mirrorableLinkForSelection();
            if (ImGui::MenuItem("Mirror Subtree...", fmt::format("{}+M", kModName).c_str(), false,
                                mirror_link != nullptr)) {
                openMirrorModal(mirror_link);
            }
            // Enable delete when a joint is selected, or a non-root link
            bool is_joint = std::dynamic_pointer_cast<urdf::JointNode>(selected_node_) != nullptr;
            bool can_delete = is_joint || (link_node && !link_node->parent.expired());
            if (ImGui::MenuItem("Delete", "Del", false, can_delete)) {
                deleteSelectedJoint();
            }
            ImGui::EndMenu();
        }

        if (ImGui::BeginMenu("View")) {
            ImGui::MenuItem("Show Grid", nullptr, &bShowGrid_);
            ImGui::MenuItem("Gizmo Snap (0.05m / 15 deg)", "Hold Ctrl", &bGizmoSnap_);
            ImGui::MenuItem("Display Angles in Degrees", nullptr, &bDisplayDegrees_);
            ImGui::MenuItem("Supersampling AA", nullptr, &bSupersampling_);
            ImGui::Separator();
            ImGui::MenuItem("Show Visuals", nullptr, &bShowVisuals_);
            ImGui::MenuItem("X-Ray Visuals", nullptr, &bXRayVisuals_, bShowVisuals_);
            ImGui::MenuItem("Show Collisions", nullptr, &bShowCollisions_);
            ImGui::MenuItem("Show Link Frames", nullptr, &bShowLinkFrames_);
            ImGui::MenuItem("Show Inertials / CoM", nullptr, &bShowInertials_);
            ImGui::MenuItem("Check Self-Collisions", nullptr, &bCheckSelfCollisions_,
                            robot_ != nullptr);
            ImGui::Separator();
            if (ImGui::BeginMenu("Camera")) {
                const bool is_ortho = (camera_.projection == CAMERA_ORTHOGRAPHIC);
                if (ImGui::MenuItem("Orthographic", "Num 5", is_ortho)) {
                    toggleCameraProjection();
                }
                ImGui::Separator();
                if (ImGui::MenuItem("Isometric", "Num 0")) {
                    setCameraPreset(CameraPreset::kIsometric);
                }
                if (ImGui::MenuItem("Front (+X)", "Num 1")) {
                    setCameraPreset(CameraPreset::kFront);
                }
                if (ImGui::MenuItem("Back (-X)", "Ctrl+Num 1")) {
                    setCameraPreset(CameraPreset::kBack);
                }
                if (ImGui::MenuItem("Right (-Y)", "Num 3")) {
                    setCameraPreset(CameraPreset::kRight);
                }
                if (ImGui::MenuItem("Left (+Y)", "Ctrl+Num 3")) {
                    setCameraPreset(CameraPreset::kLeft);
                }
                if (ImGui::MenuItem("Top (+Z)", "Num 7")) {
                    setCameraPreset(CameraPreset::kTop);
                }
                if (ImGui::MenuItem("Bottom (-Z)", "Ctrl+Num 7")) {
                    setCameraPreset(CameraPreset::kBottom);
                }
                ImGui::Separator();
                if (ImGui::MenuItem("Focus Selected", "F", false, selected_node_ != nullptr)) {
                    focusSelected();
                }
                if (ImGui::MenuItem("Focus Root", "Shift+F", false, robot_ != nullptr)) {
                    focusRoot();
                }
                if (ImGui::MenuItem("Reset Camera", "Home")) {
                    resetCamera();
                }
                ImGui::EndMenu();
            }
            if (ImGui::MenuItem("Reset All Joints", nullptr, false, robot_ != nullptr)) {
                resetAllJoints();
            }
            ImGui::Separator();
            ImGui::MenuItem("Validation Panel", nullptr, &bShowValidation_, robot_ != nullptr);
            ImGui::MenuItem("Joint States Panel", nullptr, &bShowJointStates_, robot_ != nullptr);
            ImGui::MenuItem("URDF XML Preview", nullptr, &bShowXmlPreview_, robot_ != nullptr);
            ImGui::EndMenu();
        }

        if (ImGui::BeginMenu("Tools")) {
            bool bridge_on = agent_bridge_ && agent_bridge_->isRunning();
            if (ImGui::MenuItem("Enable Agent Bridge", nullptr, &bridge_on)) {
                setAgentBridgeEnabled(bridge_on);
            }
            if (bridge_on && agent_bridge_) {
                ImGui::Separator();
                ImGui::TextDisabled("PID: %lld", static_cast<long long>(agent_bridge_->pid()));
                ImGui::TextDisabled("CLI: urdf-editor live status --pid %lld",
                                    static_cast<long long>(agent_bridge_->pid()));
            } else if (!agent_bridge_error_.empty()) {
                ImGui::Separator();
                ImGui::TextColored(ImVec4(1.0F, 0.35F, 0.35F, 1.0F), "%s",
                                   agent_bridge_error_.c_str());
            }
            ImGui::EndMenu();
        }

        if (ImGui::BeginMenu("Help")) {
            if (ImGui::MenuItem("About")) {
                openModal(AboutModal{});
            }
            ImGui::EndMenu();
        }
    }

    menubar_height_ = static_cast<int>(ImGui::GetWindowSize().y);
    ImGui::EndMainMenuBar();
}

void App::AnalysisCache::clear() {
    stats = {};
    self_collisions.clear();
    skipped_collision_geometries.clear();
    colliding_links.clear();
    robot = nullptr;
    cmd_rev = 0;
    pose_rev = 0;
    checked_collisions = false;
}

void App::AnalysisCache::refresh(const urdf::RobotPtr& active_robot, uint64_t command_revision,
                                 bool check_self_collisions) {
    if (!active_robot) {
        clear();
        return;
    }
    const uint64_t cur_pose_rev = active_robot->poseRevision();
    const bool robot_or_state_changed = (robot != active_robot.get()) ||
                                        (cmd_rev != command_revision) || (pose_rev != cur_pose_rev);
    if (robot_or_state_changed) {
        stats = urdf::computeRobotStats(*active_robot);
    }
    if (check_self_collisions) {
        if (robot_or_state_changed || !checked_collisions) {
            auto report = urdf::detectSelfCollisionsDetailed(*active_robot);
            self_collisions = std::move(report.pairs);
            skipped_collision_geometries = std::move(report.skipped_geometries);
            colliding_links.clear();
            for (const auto& pair : self_collisions) {
                if (pair.link_a) colliding_links.insert(pair.link_a.get());
                if (pair.link_b) colliding_links.insert(pair.link_b.get());
            }
        }
    } else if (!self_collisions.empty() || !skipped_collision_geometries.empty() ||
               !colliding_links.empty()) {
        self_collisions.clear();
        skipped_collision_geometries.clear();
        colliding_links.clear();
    }
    robot = active_robot.get();
    cmd_rev = command_revision;
    pose_rev = cur_pose_rev;
    checked_collisions = check_self_collisions;
}

void App::cleanup() {
    setAgentBridgeEnabled(false);
    agent_bridge_.reset();
    // Release commands, modals, cached link handles, and robot GPU resources while the OpenGL
    // context is still alive.
    clearSelection();
    analysis_.clear();
    xml_preview_.invalidate();
    active_modal_.emplace<std::monostate>();
    modal_needs_open_ = false;
    command_buffer_.reset();
    robot_.reset();
    if (gestures_installed_) {
        removePlatformGestures();
        gestures_installed_ = false;
    }
    capture_fb_.reset();
    scene_fb_.reset();
    if (shader_.id != 0) {
        UnloadShader(shader_);
        shader_ = {};
    }
    if (outline_shader_.id != 0) {
        UnloadShader(outline_shader_);
        outline_shader_ = {};
    }
    if (gizmo_initialized_) {
        rgizmo_unload();
        gizmo_initialized_ = false;
    }
    if (rlimgui_initialized_) {
        rlImGuiShutdown();
        rlimgui_initialized_ = false;
    }
    if (window_initialized_) {
        CloseWindow();
        window_initialized_ = false;
    }
}
