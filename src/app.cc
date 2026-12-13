#include <app.h>
#include <editor_utils.h>
#include <embedded_shaders.h>
#include <fmt/format.h>
#include <imgui.h>
#include <misc/cpp/imgui_stdlib.h>
#include <raygizmo.h>
#include <raymath.h>
#include <rlImGui.h>
#define RLIGHTS_IMPLEMENTATION
#include <rlights.h>
#include <robot.h>

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#include <algorithm>
#include <array>
#include <deque>
#include <filesystem>
#include <functional>
#include <loguru.hpp>
#include <map>
#include <nfd.hpp>
#include <set>

// Window defaults
constexpr int kDefaultScreenWidth = 1200;
constexpr int kDefaultScreenHeight = 800;
constexpr int kTargetFps = 120;

// Lighting & camera
constexpr float kAmbientLightIntensity = 3.0F;
const Vector3 kLightDirection = {1.0F, 1.0F, 1.0F};
constexpr int kSupersamplingScale = 2;

// Platform-aware modifier label for menu shortcuts
#ifdef __APPLE__
constexpr const char* kModName = "Cmd";
#else
constexpr const char* kModName = "Ctrl";
#endif

// Render a single validation message with appropriate color (red for errors, yellow for warnings).
static void drawValidationMessage(const urdf::ValidationMessage& msg) {
    if (msg.level == urdf::ValidationMessage::kError) {
        ImGui::TextColored(ImVec4(1, 0.2f, 0.2f, 1), "Error: %s", msg.message.c_str());
    } else {
        ImGui::TextColored(ImVec4(1, 0.8f, 0, 1), "Warning: %s", msg.message.c_str());
    }
}

static std::pair<std::string, std::string> suggestMirrorNamingForLink(const urdf::LinkNodePtr& link,
                                                                      urdf::MirrorAxis axis) {
    auto suggested = urdf::suggestMirrorNaming(link->link.name, axis);
    if (suggested.first.empty()) {
        if (auto p_joint = link->parent.lock()) {
            suggested = urdf::suggestMirrorNaming(p_joint->joint.name, axis);
        }
    }
    return suggested;
}

static bool subtreeContainsNode(const urdf::JointNodePtr& root_joint,
                                const urdf::TreeNodePtr& target) {
    if (!root_joint || !target) return false;
    if (root_joint == target) return true;
    std::deque<urdf::LinkNodePtr> q;
    if (root_joint->child) q.push_back(root_joint->child);
    while (!q.empty()) {
        auto link = q.front();
        q.pop_front();
        if (link == target) return true;
        for (const auto& child_j : link->children) {
            if (child_j == target) return true;
            if (child_j && child_j->child) q.push_back(child_j->child);
        }
    }
    return false;
}

App::App(int argc, char* argv[]) : bShowGrid_(true) {
    loguru::init(argc, argv);
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "-v" && i + 1 < argc) {
            ++i;  // Skip loguru verbosity value.
            continue;
        }
        if (!arg.empty() && arg[0] != '-') {
            initial_file_path_ = std::move(arg);
            break;
        }
    }
}

void App::run() {
    setup();

    while (!bWindowShouldClose_) {
        update();
        draw();
        if (WindowShouldClose()) {
            guardUnsavedChanges([this]() { bWindowShouldClose_ = true; });
        }
    }

    cleanup();
}

void App::setup() {
#if defined(__APPLE__)
    SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE | FLAG_WINDOW_HIGHDPI);
#else
    // Avoid FLAG_WINDOW_HIGHDPI on non-Apple GLFW backends: raylib computes
    // screenScale = fbSize / requestedSize during InitWindow() before registering
    // WindowSizeCallback, which misinterprets tiling-WM initial resizes as non-uniform DPI.
    SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE);
#endif
    InitWindow(kDefaultScreenWidth, kDefaultScreenHeight, "URDF Editor");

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

    shader_ = LoadShaderFromMemory(embedded_shaders::kLightingVertex,
                                   embedded_shaders::kLightingFragment);
    shader_.locs[SHADER_LOC_VECTOR_VIEW] = GetShaderLocation(shader_, "viewPos");
    shader_.locs[SHADER_LOC_COLOR_DIFFUSE] = GetShaderLocation(shader_, "colDiffuse");
    shader_.locs[SHADER_LOC_COLOR_AMBIENT] = GetShaderLocation(shader_, "ambient");

    SetShaderValue(shader_, shader_.locs[SHADER_LOC_COLOR_AMBIENT],
                   std::array<float, 4>({kAmbientLightIntensity, kAmbientLightIntensity,
                                         kAmbientLightIntensity, 1.0F})
                       .data(),
                   SHADER_UNIFORM_VEC4);

    // Create lights
    std::array<Light, MAX_LIGHTS> lights{};
    lights[0] = CreateLight(LIGHT_DIRECTIONAL, kLightDirection, Vector3Zero(), WHITE, shader_);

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

    SetExitKey(KEY_NULL);
    SetTargetFPS(kTargetFps);
    rlImGuiSetup(true);
    installPlatformGestures();

    recent_files_path_ = editor::defaultRecentFilesPath();
    recent_files_ = editor::loadRecentFiles(recent_files_path_);

    if (!initial_file_path_.empty()) {
        loadFile(initial_file_path_);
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
    command_buffer_.execute();
    updateWindowTitle();
    refreshAnalysisCaches();

    // Always drain platform gestures each frame so gestures over the sidebar/modals don't queue.
    const PlatformGestureDelta gestures = consumePlatformGestures();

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
            } else if (hit->type == urdf::HitResult::kVisual) {
                selectNode(hit->link);
                pending_tab_ = hit->index;
                selected_origin_ref_ = {urdf::OriginRef::Kind::kVisual,
                                        static_cast<size_t>(hit->index)};
            } else {
                selectNode(hit->link);
                int num_visuals = static_cast<int>(hit->link->link.visual.size());
                pending_tab_ = num_visuals + hit->index;
                selected_origin_ref_ = {urdf::OriginRef::Kind::kCollision,
                                        static_cast<size_t>(hit->index)};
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
        if (!ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId)) {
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

    handleShortcuts();
    drawToolbar();
    drawSideMenu();
    drawViewport();
    refreshAnalysisCaches();
    drawValidationPanel();
    drawJointStatesPanel();
    drawXmlPreviewPanel();
    drawStatusBar();
    drawMirrorModal();
    drawXacroArgsModal();

    // Validation popup (triggered by saveFile)
    if (pending_save_) {
        ImGui::OpenPopup("Validation");
        pending_save_ = false;
    }
    if (ImGui::BeginPopupModal("Validation", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        bool has_errors = false;
        for (const auto& msg : validation_results_) {
            if (msg.level == urdf::ValidationMessage::kError) has_errors = true;
            drawValidationMessage(msg);
        }
        ImGui::Separator();
        if (has_errors) {
            ImGui::Text("Errors must be fixed before saving.");
            if (ImGui::Button("OK")) {
                ImGui::CloseCurrentPopup();
            }
        } else {
            if (ImGui::Button("Save anyway")) {
                if (writeRobotToPath(pending_save_path_)) {
                    LOG_F(INFO, "Saved with warnings: %s", pending_save_path_.c_str());
                }
                ImGui::CloseCurrentPopup();
            }
            ImGui::SameLine();
            if (ImGui::Button("Cancel")) {
                ImGui::CloseCurrentPopup();
            }
        }
        ImGui::EndPopup();
    }

    // Unsaved-changes confirmation modal
    if (pending_discard_) {
        ImGui::OpenPopup("Unsaved Changes");
        pending_discard_ = false;
    }
    if (ImGui::BeginPopupModal("Unsaved Changes", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::Text("You have unsaved changes. Discard them?");
        ImGui::Separator();
        if (ImGui::Button("Discard")) {
            if (discard_action_) discard_action_();
            discard_action_ = nullptr;
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) {
            discard_action_ = nullptr;
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }

    // Load error modal (triggered when opening an invalid URDF or missing xacro fails)
    if (pending_load_error_) {
        ImGui::OpenPopup("Load Error");
        pending_load_error_ = false;
    }
    if (ImGui::BeginPopupModal("Load Error", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        if (load_error_missing_xacro_) {
            ImGui::TextColored(ImVec4(1.0F, 0.72F, 0.25F, 1.0F), "Xacro tool not found:");
        } else {
            ImGui::TextColored(ImVec4(1.0F, 0.3F, 0.3F, 1.0F), "Failed to load URDF file:");
        }
        ImGui::Spacing();
        const float wrap_w = ImGui::GetFontSize() * 38.0F;
        const ImVec2 text_sz =
            ImGui::CalcTextSize(load_error_message_.c_str(), nullptr, false, wrap_w);
        const float box_h = std::min(300.0F, std::max(40.0F, text_sz.y + 12.0F));
        if (ImGui::BeginChild("##LoadErrorMsg", ImVec2(wrap_w + 20.0F, box_h), false)) {
            ImGui::PushTextWrapPos(wrap_w);
            ImGui::TextUnformatted(load_error_message_.c_str());
            ImGui::PopTextWrapPos();
        }
        ImGui::EndChild();
        ImGui::Separator();
        if (load_error_missing_xacro_) {
            const std::string install_cmd = urdf::xacroInstallCommand();
            if (ImGui::Button(fmt::format("Copy '{}'", install_cmd).c_str())) {
                ImGui::SetClipboardText(install_cmd.c_str());
                xacro_cmd_copied_until_ = GetTime() + 1.5;
            }
            if (GetTime() < xacro_cmd_copied_until_) {
                ImGui::SameLine();
                ImGui::TextColored(ImVec4(0.25F, 0.9F, 0.35F, 1.0F), "Copied!");
            }
            ImGui::SameLine();
        }
        if (ImGui::Button("OK") || ImGui::IsKeyPressed(ImGuiKey_Escape)) {
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }

    // Save error modal (triggered when writing a URDF file fails)
    if (pending_save_error_) {
        ImGui::OpenPopup("Save Error");
        pending_save_error_ = false;
    }
    if (ImGui::BeginPopupModal("Save Error", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::TextColored(ImVec4(1.0F, 0.3F, 0.3F, 1.0F), "Failed to save URDF file:");
        ImGui::Spacing();
        ImGui::PushTextWrapPos(ImGui::GetFontSize() * 35.0F);
        ImGui::TextWrapped("%s", save_error_message_.c_str());
        ImGui::PopTextWrapPos();
        ImGui::Separator();
        if (ImGui::Button("OK")) {
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }

    // About modal (triggered by Help -> About)
    if (pending_about_) {
        ImGui::OpenPopup("About URDF Editor");
        pending_about_ = false;
    }
    if (ImGui::BeginPopupModal("About URDF Editor", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::Text("URDF Editor");
        ImGui::TextDisabled("Platform-agnostic WYSIWYG editor for ROS URDF robot descriptions.");
        ImGui::Separator();
        ImGui::Text("Built with: raylib, Dear ImGui, raygizmo, pugixml, Assimp, NFD.");
        ImGui::Spacing();
        ImGui::Text(
            "Camera: MMB or two-finger scroll to orbit, Shift to pan, Ctrl+scroll to zoom.");
        ImGui::Separator();
        if (ImGui::Button("Close")) {
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }

    rlImGuiEnd();
}

void App::draw() {
    // Compute viewport rect (right of side panel, below menu bar)
    const Rectangle viewport = getViewportRect();
    const int vp_w = static_cast<int>(viewport.width);
    const int vp_h = static_cast<int>(viewport.height);

    // Render at 2x resolution when supersampling is enabled
    int scale = bSupersampling_ ? kSupersamplingScale : 1;
    int tex_w = vp_w * scale;
    int tex_h = vp_h * scale;

    // Recreate FBO if viewport size changed
    if (tex_w != scene_texture_.texture.width || tex_h != scene_texture_.texture.height) {
        recreateSceneTexture(tex_w, tex_h);
    }

    // 1. Render 3D scene into texture
    BeginTextureMode(scene_texture_);
    drawScene(viewport);
    EndTextureMode();

    // 2. Draw ImGui overlay (includes viewport image)
    BeginDrawing();
    ClearBackground(DARKGRAY);
    drawMenu();
    EndDrawing();
}

void App::guardUnsavedChanges(std::function<void()> action) {
    if (command_buffer_.isDirty()) {
        discard_action_ = std::move(action);
        pending_discard_ = true;
    } else {
        action();
    }
}

void App::selectNode(const urdf::TreeNodePtr& node) {
    selected_node_ = node;
    selected_origin_ref_.clear();
    gizmo_drag_resolver_ = nullptr;
    gizmo_drag_opt_resolver_ = nullptr;
    snapshot_gizmo_origin_.reset();
    snapshot_gizmo_opt_origin_.reset();
    gizmo_unsnapped_origin_.reset();
    gizmo_drag_active_ = false;
    prev_gizmo_state_ = RGIZMO_STATE_COLD;
    gizmo_.state = RGIZMO_STATE_COLD;
    gizmo_.update.angle = 0.0f;
    gizmo_.update.translation = Vector3Zero();
    pending_tab_ = -1;
    rename_error_.clear();
    inertial_error_.clear();
    widget_snapshot_ = std::monostate{};
}

void App::clearSelection() {
    selectNode(nullptr);
    hovered_node_.reset();
    mirror_source_link_.reset();
    pending_mirror_ = false;
    material_rename_error_.clear();
}

void App::clearSelectionIfInSubtree(const urdf::JointNodePtr& detached_root) {
    if (subtreeContainsNode(detached_root, selected_node_)) {
        selectNode(nullptr);
    }
    if (subtreeContainsNode(detached_root, hovered_node_)) {
        hovered_node_.reset();
    }
    if (mirror_source_link_ && subtreeContainsNode(detached_root, mirror_source_link_)) {
        mirror_source_link_.reset();
        pending_mirror_ = false;
    }
}

std::function<urdf::Origin*()> App::originResolverForSelection() const {
    if (auto link = std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_)) {
        if (!selected_origin_ref_.isValid()) return nullptr;
        const urdf::OriginRef ref = selected_origin_ref_;
        return [link, ref]() -> urdf::Origin* { return ref.resolve(link); };
    }
    if (auto joint = std::dynamic_pointer_cast<urdf::JointNode>(selected_node_)) {
        if (joint->joint.origin) {
            return [joint]() -> urdf::Origin* {
                return joint->joint.origin ? &*joint->joint.origin : nullptr;
            };
        }
    }
    return nullptr;
}

void App::newRobot() {
    clearSelection();
    command_buffer_.reset();
    urdf::LinkNodePtr root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    robot_ = std::make_shared<urdf::Robot>(root);
    robot_->setShader(shader_);
    current_file_path_.clear();
    loaded_xacro_source_.clear();
}

void App::queueLoadError(std::string message, bool missing_xacro) {
    load_error_missing_xacro_ = missing_xacro;
    xacro_cmd_copied_until_ = 0.0;
    load_error_message_ = std::move(message);
    pending_load_error_ = true;
}

void App::activateLoadedRobot(urdf::RobotPtr new_robot, const std::string& file_path,
                              const std::string& xacro_source) {
    clearSelection();
    command_buffer_.reset();
    robot_ = std::move(new_robot);
    robot_->buildGeometry();
    robot_->forwardKinematics();
    robot_->setShader(shader_);
    current_file_path_ = file_path;
    loaded_xacro_source_ = xacro_source;
    recordRecentFile(!file_path.empty() ? file_path : xacro_source);
}

void App::loadFile(const std::string& path) {
    if (editor::isXacroPath(path)) {
        const std::vector<urdf::XacroArg> args = urdf::parseXacroArgs(path);
        if (!args.empty()) {
            pending_xacro_path_ = path;
            pending_xacro_args_list_.clear();
            pending_xacro_args_list_.reserve(args.size());
            for (const auto& arg : args) {
                pending_xacro_args_list_.push_back(
                    {arg.name, arg.default_value, arg.default_value, arg.has_default});
            }
            pending_xacro_args_ = true;
            return;
        }
        loadXacroFile(path);
        return;
    }

    auto res = urdf::buildRobot(path.c_str());
    if (!res) {
        queueLoadError(res.error);
        return;
    }
    activateLoadedRobot(*res.value, path, "");
}

void App::loadXacroFile(const std::string& path,
                        const std::vector<std::pair<std::string, std::string>>& args) {
    const urdf::XacroResult xacro_res = urdf::expandXacroFile(path, args);
    if (!xacro_res.ok) {
        queueLoadError(xacro_res.error, xacro_res.executable_not_found);
        return;
    }

    const std::string urdf_dir = std::filesystem::path(path).parent_path().string();
    auto res = urdf::buildRobotFromString(xacro_res.xml, urdf_dir);
    if (!res) {
        queueLoadError(res.error);
        return;
    }

    // Keep current_file_path_ empty so Save prompts for a .urdf path instead of overwriting .xacro.
    activateLoadedRobot(*res.value, "", path);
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

bool App::writeRobotToPath(const std::string& path) {
    if (!robot_) return false;
    if (exportRobot(*robot_, path)) {
        current_file_path_ = path;
        loaded_xacro_source_.clear();
        command_buffer_.setSavePoint();
        recordRecentFile(path);
        return true;
    }
    save_error_message_ = fmt::format("Could not write URDF file '{}'.", path);
    pending_save_error_ = true;
    return false;
}

void App::saveToPath(const std::string& path) {
    if (!robot_) return;
    validation_results_ = robot_->validate();
    if (validation_results_.empty()) {
        if (writeRobotToPath(path)) {
            LOG_F(INFO, "Saved URDF: %s", path.c_str());
        }
    } else {
        pending_save_ = true;
        pending_save_path_ = path;
    }
}

void App::saveFile() {
    if (!robot_) return;
    if (!current_file_path_.empty()) {
        saveToPath(current_file_path_);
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
    robot_->forEveryJoint([](const urdf::JointNodePtr& j) { j->q = 0.0F; });
    robot_->forwardKinematics();
}

void App::updateWindowTitle() {
    std::string title = "URDF Editor";
    if (robot_) {
        std::string display_name;
        if (!current_file_path_.empty()) {
            display_name = std::filesystem::path(current_file_path_).filename().string();
        } else if (!loaded_xacro_source_.empty()) {
            display_name = fmt::format(
                "{} (expanded)", std::filesystem::path(loaded_xacro_source_).filename().string());
        } else {
            display_name = "Untitled";
        }
        title =
            fmt::format("URDF Editor - {}{}", display_name, command_buffer_.isDirty() ? "*" : "");
    }
    if (title != last_window_title_) {
        SetWindowTitle(title.c_str());
        last_window_title_ = std::move(title);
    }
}

void App::handleShortcuts() {
    ImGuiIO& io = ImGui::GetIO();
    if (io.WantTextInput) return;
    if (ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId)) return;
    if (gizmo_.state >= RGIZMO_STATE_ACTIVE || gizmo_drag_active_) return;

    if (ImGui::IsKeyChordPressed(ImGuiMod_Shortcut | ImGuiKey_Z)) {
        command_buffer_.undo();
    }
    if (ImGui::IsKeyChordPressed(ImGuiMod_Shortcut | ImGuiKey_Y)) {
        command_buffer_.redo();
    }
    if (ImGui::IsKeyChordPressed(ImGuiMod_Shortcut | ImGuiMod_Shift | ImGuiKey_Z)) {
        command_buffer_.redo();
    }
    if (ImGui::IsKeyChordPressed(ImGuiMod_Shortcut | ImGuiKey_O)) {
        guardUnsavedChanges([this]() { openFile(); });
    }
    if (ImGui::IsKeyChordPressed(ImGuiMod_Shortcut | ImGuiMod_Shift | ImGuiKey_S)) {
        if (robot_) saveFileAs();
    } else if (ImGui::IsKeyChordPressed(ImGuiMod_Shortcut | ImGuiKey_S)) {
        if (robot_) saveFile();
    }
    if (ImGui::IsKeyChordPressed(ImGuiMod_Shortcut | ImGuiKey_N)) {
        guardUnsavedChanges([this]() { newRobot(); });
    }
    if (ImGui::IsKeyChordPressed(ImGuiMod_Shortcut | ImGuiKey_J)) {
        auto link_node = std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_);
        if (link_node) {
            command_buffer_.add(
                std::make_shared<CreateJointCommand>("new_joint", link_node, robot_));
        }
    }
    if (ImGui::IsKeyChordPressed(ImGuiMod_Shortcut | ImGuiKey_D)) {
        auto link_node = std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_);
        if (link_node && !link_node->parent.expired()) {
            duplicateSubtree(link_node);
        }
    }
    if (ImGui::IsKeyChordPressed(ImGuiMod_Shortcut | ImGuiKey_M)) {
        if (auto mirror_link = mirrorableLinkForSelection()) {
            openMirrorModal(mirror_link);
        }
    }
    if (ImGui::IsKeyPressed(ImGuiKey_Delete) || ImGui::IsKeyPressed(ImGuiKey_Backspace)) {
        deleteSelectedJoint();
    }
    if (ImGui::IsKeyPressed(ImGuiKey_F, false) && !io.KeyCtrl && !io.KeySuper && !io.KeyAlt) {
        focusSelected();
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

void App::duplicateSubtree(const urdf::LinkNodePtr& link) {
    if (!link || link->parent.expired() || !robot_) return;
    command_buffer_.add(std::make_shared<CloneSubtreeCommand>(
        link, robot_, shader_,
        [this](const urdf::JointNodePtr& detached) { clearSelectionIfInSubtree(detached); }));
}

void App::deleteSelectedJoint() {
    if (auto joint_node = std::dynamic_pointer_cast<urdf::JointNode>(selected_node_)) {
        command_buffer_.add(std::make_shared<DeleteJointCommand>(joint_node, robot_, selected_node_,
                                                                 selected_origin_ref_));
    } else if (auto link_node = std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_)) {
        if (auto parent_joint = link_node->parent.lock()) {
            command_buffer_.add(std::make_shared<DeleteJointCommand>(
                parent_joint, robot_, selected_node_, selected_origin_ref_));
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
                command_buffer_.undo();
            }
            if (ImGui::MenuItem("Redo", fmt::format("{}+Y", kModName).c_str(), false,
                                command_buffer_.canRedo())) {
                command_buffer_.redo();
            }
            ImGui::Separator();
            if (ImGui::MenuItem("New Robot", fmt::format("{}+N", kModName).c_str())) {
                guardUnsavedChanges([this]() { newRobot(); });
            }
            auto link_node = std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_);
            if (ImGui::MenuItem("Create Joint", fmt::format("{}+J", kModName).c_str(), false,
                                link_node != nullptr)) {
                command_buffer_.add(
                    std::make_shared<CreateJointCommand>("new_joint", link_node, robot_));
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

        if (ImGui::BeginMenu("Help")) {
            if (ImGui::MenuItem("About")) {
                pending_about_ = true;
            }
            ImGui::EndMenu();
        }
    }

    menubar_height_ = static_cast<int>(ImGui::GetWindowSize().y);
    ImGui::EndMainMenuBar();
}

void App::drawValidationPanel() {
    if (!bShowValidation_ || !robot_) return;

    const auto panel_results = robot_->validate();

    ImGui::SetNextWindowSize(ImVec2(400, 200), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("Validation", &bShowValidation_)) {
        if (panel_results.empty()) {
            ImGui::TextColored(ImVec4(0.2f, 1.0f, 0.2f, 1.0f), "No issues found.");
        } else {
            for (const auto& msg : panel_results) {
                drawValidationMessage(msg);
            }
        }
    }
    ImGui::End();
}

void App::drawXmlPreviewPanel() {
    if (!bShowXmlPreview_ || !robot_) return;

    const uint64_t rev = command_buffer_.revision();
    auto refreshXml = [&]() {
        xml_preview_cache_ = urdf::exportRobotToString(*robot_);
        xml_preview_robot_ = robot_.get();
        xml_preview_revision_ = rev;
        xml_preview_lines_ =
            static_cast<size_t>(
                std::count(xml_preview_cache_.begin(), xml_preview_cache_.end(), '\n')) +
            (!xml_preview_cache_.empty() && xml_preview_cache_.back() != '\n' ? 1 : 0);
    };

    if (xml_preview_robot_ != robot_.get() || xml_preview_revision_ != rev) {
        refreshXml();
    }

    ImGui::SetNextWindowSize(ImVec2(560, 460), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("URDF XML Preview", &bShowXmlPreview_)) {
        if (ImGui::Button("Copy XML")) {
            ImGui::SetClipboardText(xml_preview_cache_.c_str());
            xml_copied_until_ = GetTime() + 1.5;
        }
        ImGui::SameLine();
        if (ImGui::Button("Refresh")) {
            refreshXml();
        }
        if (GetTime() < xml_copied_until_) {
            ImGui::SameLine();
            ImGui::TextColored(ImVec4(0.25F, 0.9F, 0.35F, 1.0F), "Copied!");
        }
        const std::string stats =
            fmt::format("{} lines  |  {:.1f} KB", xml_preview_lines_,
                        static_cast<double>(xml_preview_cache_.size()) / 1024.0);
        const float stats_w = ImGui::CalcTextSize(stats.c_str()).x;
        const float left_edge = ImGui::GetItemRectMax().x - ImGui::GetWindowPos().x;
        const float start_x = ImGui::GetWindowContentRegionMax().x - stats_w;
        if (start_x > left_edge + 12.0F) {
            ImGui::SameLine(start_x);
            ImGui::TextDisabled("%s", stats.c_str());
        }

        ImGui::Separator();
        ImGui::InputTextMultiline("##UrdfXmlPreview", xml_preview_cache_.data(),
                                  xml_preview_cache_.size() + 1, ImVec2(-1.0F, -1.0F),
                                  ImGuiInputTextFlags_ReadOnly);
    }
    ImGui::End();
}

void App::refreshAnalysisCaches() {
    if (!robot_) {
        robot_stats_ = {};
        self_collisions_.clear();
        colliding_links_.clear();
        analysis_robot_ = nullptr;
        return;
    }
    const uint64_t cmd_rev = command_buffer_.revision();
    const uint64_t pose_rev = robot_->poseRevision();
    const bool robot_or_state_changed = (analysis_robot_ != robot_.get()) ||
                                        (analysis_cmd_rev_ != cmd_rev) ||
                                        (analysis_pose_rev_ != pose_rev);
    if (robot_or_state_changed) {
        robot_stats_ = urdf::computeRobotStats(*robot_);
    }
    if (bCheckSelfCollisions_) {
        if (robot_or_state_changed || !analysis_checked_collisions_) {
            self_collisions_ = urdf::detectSelfCollisions(*robot_);
            colliding_links_.clear();
            for (const auto& pair : self_collisions_) {
                if (pair.link_a) colliding_links_.insert(pair.link_a.get());
                if (pair.link_b) colliding_links_.insert(pair.link_b.get());
            }
        }
    } else if (!self_collisions_.empty() || !colliding_links_.empty()) {
        self_collisions_.clear();
        colliding_links_.clear();
    }
    analysis_robot_ = robot_.get();
    analysis_cmd_rev_ = cmd_rev;
    analysis_pose_rev_ = pose_rev;
    analysis_checked_collisions_ = bCheckSelfCollisions_;
}

void App::drawStatusBar() {
    const float screen_w = static_cast<float>(GetScreenWidth());
    const float screen_h = static_cast<float>(GetScreenHeight());

    ImGui::SetNextWindowPos(ImVec2(0.0F, screen_h - kStatusBarHeight), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(screen_w, kStatusBarHeight), ImGuiCond_Always);

    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(8.0F, 3.0F));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1.0F, 1.0F));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0F);
    if (ImGui::Begin("##StatusBar", nullptr,
                     ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                         ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar |
                         ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoNavFocus)) {
        if (robot_) {
            std::string summary = fmt::format(
                "Links: {}  |  Joints: {} ({} DOF)  |  Mass: {:.2f} kg", robot_stats_.link_count,
                robot_stats_.joint_count, robot_stats_.dof_count, robot_stats_.total_mass);
            if (robot_stats_.has_bounds) {
                summary += fmt::format("  |  Bounds: {:.2f} x {:.2f} x {:.2f} m",
                                       robot_stats_.bounds_size.x, robot_stats_.bounds_size.y,
                                       robot_stats_.bounds_size.z);
            }
            ImGui::TextUnformatted(summary.c_str());
            const float left_edge = ImGui::GetItemRectMax().x - ImGui::GetWindowPos().x;

            // Right-aligned quick mode indicators.
            const char* proj_str = (camera_.projection == CAMERA_ORTHOGRAPHIC) ? "Ortho" : "Persp";
            const char* unit_str = bDisplayDegrees_ ? "Deg" : "Rad";
            std::string col_str;
            if (bCheckSelfCollisions_) {
                col_str = self_collisions_.empty()
                              ? "0 collisions"
                              : fmt::format("{} self-collision{}", self_collisions_.size(),
                                            self_collisions_.size() == 1 ? "" : "s");
            }
            const float pad_x = ImGui::GetStyle().FramePadding.x * 2.0F;
            const float item_sp = ImGui::GetStyle().ItemSpacing.x;
            float right_w = ImGui::CalcTextSize(proj_str).x + pad_x +
                            ImGui::CalcTextSize(unit_str).x + pad_x + item_sp;
            if (bGizmoSnap_) {
                right_w += ImGui::CalcTextSize("Snap").x + item_sp;
            }
            if (bCheckSelfCollisions_) {
                right_w += ImGui::CalcTextSize(col_str.c_str()).x + pad_x + item_sp;
            }
            const float start_x = ImGui::GetWindowContentRegionMax().x - right_w;
            if (start_x > left_edge + 12.0F) {
                ImGui::SameLine(start_x);
                if (bCheckSelfCollisions_) {
                    const ImVec4 col = self_collisions_.empty() ? ImVec4(0.25F, 0.85F, 0.35F, 1.0F)
                                                                : ImVec4(1.0F, 0.3F, 0.35F, 1.0F);
                    ImGui::PushStyleColor(ImGuiCol_Text, col);
                    if (ImGui::SmallButton(fmt::format("{}###status_col", col_str).c_str())) {
                        bShowJointStates_ = true;
                    }
                    ImGui::PopStyleColor();
                    ImGui::SameLine();
                }
                if (bGizmoSnap_) {
                    ImGui::TextDisabled("Snap");
                    ImGui::SameLine();
                }
                if (ImGui::SmallButton(fmt::format("{}###status_unit", unit_str).c_str())) {
                    bDisplayDegrees_ = !bDisplayDegrees_;
                }
                ImGui::SameLine();
                if (ImGui::SmallButton(fmt::format("{}###status_proj", proj_str).c_str())) {
                    toggleCameraProjection();
                }
            }
        } else {
            ImGui::TextDisabled("No robot loaded");
        }
    }
    ImGui::End();
    ImGui::PopStyleVar(3);
}

urdf::LinkNodePtr App::mirrorableLinkForSelection() const {
    if (auto link = std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_)) {
        return !link->parent.expired() ? link : nullptr;
    }
    if (auto joint = std::dynamic_pointer_cast<urdf::JointNode>(selected_node_)) {
        return (joint->child && !joint->child->parent.expired()) ? joint->child : nullptr;
    }
    return nullptr;
}

void App::openMirrorModal(const urdf::LinkNodePtr& link) {
    if (!link || link->parent.expired()) return;
    mirror_source_link_ = link;
    mirror_axis_ = urdf::MirrorAxis::kY;
    mirror_mesh_scale_ = true;
    mirror_custom_naming_ = false;

    const auto suggested = suggestMirrorNamingForLink(link, mirror_axis_);
    mirror_find_ = suggested.first;
    mirror_replace_ = suggested.second;
    pending_mirror_ = true;
}

void App::drawMirrorModal() {
    if (pending_mirror_) {
        ImGui::OpenPopup("Mirror Subtree");
        pending_mirror_ = false;
    }

    if (ImGui::BeginPopupModal("Mirror Subtree", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        if (!mirror_source_link_ || mirror_source_link_->parent.expired() || !robot_) {
            mirror_source_link_.reset();
            ImGui::CloseCurrentPopup();
            ImGui::EndPopup();
            return;
        }

        ImGui::Text("Source subtree: %s", mirror_source_link_->link.name.c_str());
        ImGui::Separator();

        ImGui::Text("Mirror plane (in parent link frame):");
        int axis_idx = static_cast<int>(mirror_axis_);
        bool axis_changed = false;
        axis_changed |= ImGui::RadioButton("Y (Left <-> Right)", &axis_idx,
                                           static_cast<int>(urdf::MirrorAxis::kY));
        axis_changed |= ImGui::RadioButton("X (Front <-> Back)", &axis_idx,
                                           static_cast<int>(urdf::MirrorAxis::kX));
        axis_changed |= ImGui::RadioButton("Z (Top <-> Bottom)", &axis_idx,
                                           static_cast<int>(urdf::MirrorAxis::kZ));
        if (axis_changed) {
            mirror_axis_ = static_cast<urdf::MirrorAxis>(axis_idx);
            if (!mirror_custom_naming_) {
                const auto suggested =
                    suggestMirrorNamingForLink(mirror_source_link_, mirror_axis_);
                mirror_find_ = suggested.first;
                mirror_replace_ = suggested.second;
            }
        }

        ImGui::Spacing();
        ImGui::Text("Name replacement (applied to all mirrored links & joints):");
        if (ImGui::InputText("Find##mirror_find", &mirror_find_)) {
            mirror_custom_naming_ = true;
        }
        if (ImGui::InputText("Replace##mirror_replace", &mirror_replace_)) {
            mirror_custom_naming_ = true;
        }

        // Live rename preview using the exact same deduplication logic as mirrorSubtree().
        std::set<std::string> existing_links;
        std::set<std::string> existing_joints;
        robot_->forEveryLink(
            [&](const urdf::LinkNodePtr& l) { existing_links.insert(l->link.name); });
        robot_->forEveryJoint(
            [&](const urdf::JointNodePtr& j) { existing_joints.insert(j->joint.name); });

        const std::string link_preview = urdf::uniqueMirrorName(
            mirror_source_link_->link.name, mirror_find_, mirror_replace_, existing_links);
        ImGui::TextDisabled("Preview: %s -> %s", mirror_source_link_->link.name.c_str(),
                            link_preview.c_str());
        if (auto p_joint = mirror_source_link_->parent.lock()) {
            const std::string joint_preview = urdf::uniqueMirrorName(
                p_joint->joint.name, mirror_find_, mirror_replace_, existing_joints);
            ImGui::TextDisabled("  joint: %s -> %s", p_joint->joint.name.c_str(),
                                joint_preview.c_str());
        }

        ImGui::Spacing();
        ImGui::Checkbox("Mirror mesh scale", &mirror_mesh_scale_);
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip(
                "Negates mesh scale along the mirror axis.\n"
                "Uncheck if you plan to assign a separate mirrored mesh file.");
        }

        ImGui::Separator();
        if (ImGui::Button("Mirror")) {
            urdf::MirrorOptions opts;
            opts.axis = mirror_axis_;
            opts.find_str = mirror_find_;
            opts.replace_str = mirror_replace_;
            opts.mirror_mesh_scale = mirror_mesh_scale_;
            command_buffer_.add(
                std::make_shared<MirrorSubtreeCommand>(mirror_source_link_, robot_, shader_, opts,
                                                       [this](const urdf::JointNodePtr& detached) {
                                                           clearSelectionIfInSubtree(detached);
                                                       }));
            mirror_source_link_.reset();
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) {
            mirror_source_link_.reset();
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }
}

void App::drawXacroArgsModal() {
    if (pending_xacro_args_) {
        ImGui::OpenPopup("Xacro Arguments");
        pending_xacro_args_ = false;
    }

    if (ImGui::BeginPopupModal("Xacro Arguments", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        const std::string filename = std::filesystem::path(pending_xacro_path_).filename().string();
        ImGui::Text("Expand %s", filename.c_str());
        ImGui::TextDisabled(
            "Override <xacro:arg> values if needed. Saving later writes a new .urdf file.");
        ImGui::Separator();

        const float row_h = ImGui::GetFrameHeightWithSpacing();
        const float list_h =
            std::min(260.0F, static_cast<float>(pending_xacro_args_list_.size()) * row_h + 12.0F);
        if (ImGui::BeginTable("##XacroArgsTable", 2,
                              ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingStretchProp,
                              ImVec2(460.0F, list_h))) {
            ImGui::TableSetupColumn("Arg", ImGuiTableColumnFlags_WidthStretch, 0.45F);
            ImGui::TableSetupColumn("Value", ImGuiTableColumnFlags_WidthStretch, 0.55F);
            for (size_t i = 0; i < pending_xacro_args_list_.size(); ++i) {
                ImGui::PushID(static_cast<int>(i));
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::AlignTextToFramePadding();
                ImGui::TextUnformatted(pending_xacro_args_list_[i].name.c_str());
                ImGui::TableNextColumn();
                ImGui::SetNextItemWidth(-1.0F);
                const char* hint = pending_xacro_args_list_[i].has_default ? nullptr : "(unset)";
                ImGui::InputTextWithHint("##val", hint ? hint : "",
                                         &pending_xacro_args_list_[i].current_value);
                ImGui::PopID();
            }
            ImGui::EndTable();
        }

        ImGui::Separator();
        if (ImGui::Button("Expand & Open")) {
            // Only forward arguments the user explicitly modified (or filled in when unset) so
            // expression defaults like "$(find pkg)/..." or "${2*pi}" still evaluate in xacro.
            std::vector<std::pair<std::string, std::string>> overrides;
            for (const auto& arg : pending_xacro_args_list_) {
                const bool changed = arg.has_default ? (arg.current_value != arg.original_default)
                                                     : !arg.current_value.empty();
                if (changed) {
                    overrides.emplace_back(arg.name, arg.current_value);
                }
            }
            const std::string path = std::move(pending_xacro_path_);
            pending_xacro_path_.clear();
            pending_xacro_args_list_.clear();
            ImGui::CloseCurrentPopup();
            loadXacroFile(path, overrides);
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel") || ImGui::IsKeyPressed(ImGuiKey_Escape)) {
            pending_xacro_path_.clear();
            pending_xacro_args_list_.clear();
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }
}

void App::cleanup() {
    removePlatformGestures();
    unloadSceneTexture();
    UnloadShader(shader_);
    UnloadShader(outline_shader_);
    rgizmo_unload();
    rlImGuiShutdown();
    CloseWindow();
}
