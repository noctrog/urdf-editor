#include <app.h>
#include <embedded_shaders.h>
#include <fmt/format.h>
#include <glad.h>
#include <imgui.h>
#include <misc/cpp/imgui_stdlib.h>
#include <raygizmo.h>
#include <raymath.h>
#include <rcamera.h>
#include <rlImGui.h>
#include <rlgl.h>
#define RLIGHTS_IMPLEMENTATION
#include <rlights.h>
#include <robot.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <filesystem>
#include <functional>
#include <loguru.hpp>
#include <nfd.hpp>
#include <pugixml.hpp>
#include <set>

// Camera control speeds
constexpr float kCameraRotSpeed = 0.003F;
constexpr float kCameraMoveSpeed = 0.01F;
constexpr float kCameraZoomSpeed = 1.0F;

// Window defaults
constexpr int kDefaultScreenWidth = 1200;
constexpr int kDefaultScreenHeight = 800;
constexpr int kTargetFps = 120;

// Lighting
constexpr float kAmbientLightIntensity = 3.0F;
constexpr float kDefaultCameraFov = 45.0F;
const Vector3 kDefaultCameraPosition = {0.0F, 1.5F, 2.5F};
const Vector3 kDefaultCameraTarget = {0.0F, 0.0F, 0.0F};
const Vector3 kDefaultCameraUp = {0.0F, 0.0F, 1.0F};
const Vector3 kLightDirection = {1.0F, 1.0F, 1.0F};

// Grid
constexpr int kGridSlices = 10;
constexpr float kGridSpacing = 1.0F;
constexpr float kGridAxisColor = 0.5F;
constexpr float kGridLineColor = 0.75F;
constexpr float kWorldAxesLength = 0.5F;

// UI
constexpr float kMinSidePanelWidth = 220.0F;
constexpr float kMinViewportWidth = 100.0F;
constexpr float kSplitterWidth = 5.0F;
constexpr float kRobotTableHeight = 300.0F;
constexpr float kMaterialEditorReserveHeight = 200.0F;
constexpr float kMinPropertiesHeight = 80.0F;
constexpr int kSupersamplingScale = 2;
constexpr float kMinGeometryDim = 0.001F;

// Selection outline
constexpr float kOutlineWidthPx = 5.0F;
constexpr float kOutlineColor[4] = {1.0F, 0.65F, 0.0F, 1.0F};

// Joint axis visualization
constexpr float kAxisLength = 0.3F;
constexpr float kAxisTipLength = 0.04F;
constexpr float kAxisTipRadius = 0.015F;
constexpr float kAxisSphereRadius = 0.015F;
constexpr float kPrismaticDefaultRange = 1.0F;
const Vector3 kUrdfDefaultAxis = {1.0F, 0.0F, 0.0F};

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

void drawGridZUp(int slices, float spacing) {
    int half_slices = slices / 2;

    rlBegin(RL_LINES);
    for (int i = -half_slices; i <= half_slices; i++) {
        if (i == 0) {
            rlColor3f(kGridAxisColor, kGridAxisColor, kGridAxisColor);
            rlColor3f(kGridAxisColor, kGridAxisColor, kGridAxisColor);
            rlColor3f(kGridAxisColor, kGridAxisColor, kGridAxisColor);
            rlColor3f(kGridAxisColor, kGridAxisColor, kGridAxisColor);
        } else {
            rlColor3f(kGridLineColor, kGridLineColor, kGridLineColor);
            rlColor3f(kGridLineColor, kGridLineColor, kGridLineColor);
            rlColor3f(kGridLineColor, kGridLineColor, kGridLineColor);
            rlColor3f(kGridLineColor, kGridLineColor, kGridLineColor);
        }

        rlVertex3f(static_cast<float>(i) * spacing, static_cast<float>(-half_slices) * spacing,
                   0.0F);
        rlVertex3f(static_cast<float>(i) * spacing, static_cast<float>(half_slices) * spacing,
                   0.0F);

        rlVertex3f(static_cast<float>(-half_slices) * spacing, static_cast<float>(i) * spacing,
                   0.0F);
        rlVertex3f(static_cast<float>(half_slices) * spacing, static_cast<float>(i) * spacing,
                   0.0F);
    }
    rlEnd();
}

static void drawWorldAxes(float length) {
    DrawLine3D(Vector3Zero(), {length, 0.0F, 0.0F}, RED);
    DrawLine3D(Vector3Zero(), {0.0F, length, 0.0F}, GREEN);
    DrawLine3D(Vector3Zero(), {0.0F, 0.0F, length}, BLUE);
}

// Pan the camera right and up by the given amounts, keeping the target in sync.
static void cameraPan(Camera3D* camera, float dx, float dy) {
    CameraMoveRight(camera, dx, true);
    Vector3 right = GetCameraRight(camera);
    Vector3 up = Vector3CrossProduct(Vector3Subtract(camera->position, camera->target), right);
    up = Vector3Scale(Vector3Normalize(up), dy);
    camera->position = Vector3Add(camera->position, up);
    camera->target = Vector3Add(camera->target, up);
}

// Orbit the camera around its target by yaw and pitch deltas.
static void cameraOrbit(Camera3D* camera, float dx, float dy) {
    CameraYaw(camera, dx, true);
    CameraPitch(camera, dy, true, true, false);
}

// Compute the center of the combined bounding box of all meshes in a model.
static Vector3 getModelBoundingBoxCenter(const Model& model) {
    BoundingBox bbox = GetMeshBoundingBox(model.meshes[0]);
    for (int i = 1; i < model.meshCount; i++) {
        BoundingBox mb = GetMeshBoundingBox(model.meshes[i]);
        if (mb.min.x < bbox.min.x) bbox.min.x = mb.min.x;
        if (mb.min.y < bbox.min.y) bbox.min.y = mb.min.y;
        if (mb.min.z < bbox.min.z) bbox.min.z = mb.min.z;
        if (mb.max.x > bbox.max.x) bbox.max.x = mb.max.x;
        if (mb.max.y > bbox.max.y) bbox.max.y = mb.max.y;
        if (mb.max.z > bbox.max.z) bbox.max.z = mb.max.z;
    }
    return {(bbox.min.x + bbox.max.x) * 0.5F, (bbox.min.y + bbox.max.y) * 0.5F,
            (bbox.min.z + bbox.max.z) * 0.5F};
}

static void updateCamera(Camera3D* camera) {
    bool is_mmb_down = IsMouseButtonDown(MOUSE_BUTTON_MIDDLE);
    bool is_shift_down = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);

    // MMB controls (mouse users)
    if (is_mmb_down) {
        Vector2 mouse_delta = GetMouseDelta();
        if (mouse_delta.x != 0.0F || mouse_delta.y != 0.0F) {
            if (is_shift_down) {
                cameraPan(camera, -kCameraMoveSpeed * mouse_delta.x,
                          -kCameraMoveSpeed * mouse_delta.y);
            } else {
                cameraOrbit(camera, -kCameraRotSpeed * mouse_delta.x,
                            -kCameraRotSpeed * mouse_delta.y);
            }
        }
    }

    // Scroll-based controls (trackpad + mouse wheel)
    Vector2 wheel = Vector2Scale(GetMouseWheelMoveV(), 3.0F);
    if (wheel.x != 0.0F || wheel.y != 0.0F) {
        bool is_ctrl_down = IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL);
        if (is_ctrl_down) {
            CameraMoveToTarget(camera, -wheel.y * kCameraZoomSpeed);
        } else if (is_shift_down) {
            cameraPan(camera, -wheel.x * kCameraMoveSpeed, wheel.y * kCameraMoveSpeed);
        } else {
            cameraOrbit(camera, -wheel.x * kCameraRotSpeed, -wheel.y * kCameraRotSpeed);
        }
    }
}

App::App(int argc, char* argv[]) : bShowGrid_(true), selected_link_origin_{nullptr} {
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

    while (not bWindowShouldClose_) {
        update();
        draw();
        if (WindowShouldClose()) {
            guardUnsavedChanges([this]() { bWindowShouldClose_ = true; });
        }
    }

    cleanup();
}

void App::setup() {
    SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE | FLAG_WINDOW_HIGHDPI);
    InitWindow(kDefaultScreenWidth, kDefaultScreenHeight, "URDF Editor");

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
    camera_ = {kDefaultCameraPosition, kDefaultCameraTarget, kDefaultCameraUp, kDefaultCameraFov,
               0};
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

    if (!initial_file_path_.empty()) {
        loadFile(initial_file_path_);
    }
    updateWindowTitle();
}

Rectangle App::getViewportRect() const {
    const float max_panel =
        std::max(kMinSidePanelWidth, static_cast<float>(GetScreenWidth()) - kMinViewportWidth);
    const float panel_w = std::clamp(side_panel_width_, kMinSidePanelWidth, max_panel);
    const float vp_w = std::max(1.0F, static_cast<float>(GetScreenWidth()) - panel_w);
    const float vp_h =
        std::max(1.0F, static_cast<float>(GetScreenHeight()) - static_cast<float>(menubar_height_));
    return {panel_w, static_cast<float>(menubar_height_), vp_w, vp_h};
}

void App::update() {
    command_buffer_.execute();
    updateWindowTitle();

    // Update camera only when mouse is over the viewport
    if (viewport_hovered_) {
        updateCamera(&camera_);
    }

    // Viewport hover & click-to-select
    if (viewport_hovered_ && gizmo_.state < RGIZMO_STATE_HOT && robot_) {
        const Rectangle vp = getViewportRect();
        Vector2 mouse = GetMousePosition();
        Vector2 viewport_mouse = {mouse.x - vp.x, mouse.y - vp.y};
        Ray ray = GetScreenToWorldRayEx(viewport_mouse, camera_, static_cast<int>(vp.width),
                                        static_cast<int>(vp.height));

        auto hit = robot_->getLink(ray, bShowCollisions_);

        hovered_node_ = hit ? hit->link : nullptr;

        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            if (!hit) {
                selected_node_ = nullptr;
                selected_link_origin_ = nullptr;
                selected_optional_origin_resolver_ = nullptr;
                pending_tab_ = -1;
            } else if (hit->type == urdf::HitResult::kVisual) {
                selected_node_ = hit->link;
                pending_tab_ = hit->index;
                auto link_node = hit->link;
                const size_t idx = static_cast<size_t>(hit->index);
                auto& origin = link_node->link.visual[idx].origin;
                selected_link_origin_ = origin ? &*origin : nullptr;
                selected_optional_origin_resolver_ = [link_node,
                                                      idx]() -> std::optional<urdf::Origin>* {
                    return idx < link_node->link.visual.size() ? &link_node->link.visual[idx].origin
                                                               : nullptr;
                };
            } else {
                selected_node_ = hit->link;
                int num_visuals = static_cast<int>(hit->link->link.visual.size());
                pending_tab_ = num_visuals + hit->index;
                auto link_node = hit->link;
                const size_t idx = static_cast<size_t>(hit->index);
                auto& origin = link_node->link.collision[idx].origin;
                selected_link_origin_ = origin ? &*origin : nullptr;
                selected_optional_origin_resolver_ = [link_node,
                                                      idx]() -> std::optional<urdf::Origin>* {
                    return idx < link_node->link.collision.size()
                               ? &link_node->link.collision[idx].origin
                               : nullptr;
                };
            }
        }
    }

    //----------------------------------------------------------------------------------
}

void App::drawViewport() {
    const Rectangle vp = getViewportRect();
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    ImGui::SetNextWindowPos(ImVec2(vp.x, vp.y), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(vp.width, vp.height), ImGuiCond_Always);

    ImGui::Begin("##Viewport", nullptr,
                 ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                     ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse |
                     ImGuiWindowFlags_NoBringToFrontOnFocus);

    rlImGuiImageRect(&scene_texture_.texture, static_cast<int>(vp.width),
                     static_cast<int>(vp.height),
                     {0, 0, static_cast<float>(scene_texture_.texture.width),
                      -static_cast<float>(scene_texture_.texture.height)});
    viewport_hovered_ = ImGui::IsWindowHovered();

    ImGui::End();
    ImGui::PopStyleVar();
}

void App::drawMenu() {
    rlImGuiBegin();

    handleShortcuts();
    drawToolbar();
    drawSideMenu();
    drawViewport();
    drawValidationPanel();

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
                if (exportRobot(*robot_, pending_save_path_)) {
                    current_file_path_ = pending_save_path_;
                    command_buffer_.setSavePoint();
                    LOG_F(INFO, "Saved with warnings: %s", pending_save_path_.c_str());
                } else {
                    save_error_message_ =
                        fmt::format("Could not write URDF file '{}'.", pending_save_path_);
                    pending_save_error_ = true;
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

    // Load error modal (triggered when opening an invalid URDF fails)
    if (pending_load_error_) {
        ImGui::OpenPopup("Load Error");
        pending_load_error_ = false;
    }
    if (ImGui::BeginPopupModal("Load Error", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::TextColored(ImVec4(1.0F, 0.3F, 0.3F, 1.0F), "Failed to load URDF file:");
        ImGui::Spacing();
        ImGui::PushTextWrapPos(ImGui::GetFontSize() * 35.0F);
        ImGui::TextWrapped("%s", load_error_message_.c_str());
        ImGui::PopTextWrapPos();
        ImGui::Separator();
        if (ImGui::Button("OK")) {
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

void App::drawSelectionOutline(const std::shared_ptr<urdf::LinkNode>& link, Rectangle viewport) {
    if (link->visual_models.empty()) return;

    rlDrawRenderBatchActive();

    // Pass 1: Fill stencil buffer with 1 where the selected meshes are drawn
    glEnable(GL_STENCIL_TEST);
    glDisable(GL_DEPTH_TEST);
    glStencilFunc(GL_ALWAYS, 1, 0xFF);
    glStencilOp(GL_KEEP, GL_KEEP, GL_REPLACE);
    glStencilMask(0xFF);
    glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
    glDepthMask(GL_FALSE);

    rlDrawRenderBatchActive();
    for (const Model& vm : link->visual_models) {
        if (vm.meshCount <= 0) continue;
        DrawModel(vm, Vector3Zero(), 1.0F, WHITE);
    }
    rlDrawRenderBatchActive();

    // Pass 2: Draw expanded mesh only where stencil != 1 (the border region)
    glStencilFunc(GL_NOTEQUAL, 1, 0xFF);
    glStencilMask(0x00);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);

    for (Model& vm : link->visual_models) {
        if (vm.meshCount <= 0) continue;

        // Set outline shader uniforms (locations cached at load time)
        float vp_size[2] = {viewport.width, viewport.height};
        Vector3 center = getModelBoundingBoxCenter(vm);

        SetShaderValue(outline_shader_, outline_loc_width_, &kOutlineWidthPx, SHADER_UNIFORM_FLOAT);
        SetShaderValue(outline_shader_, outline_loc_viewport_, vp_size, SHADER_UNIFORM_VEC2);
        SetShaderValue(outline_shader_, outline_loc_color_, kOutlineColor, SHADER_UNIFORM_VEC4);
        SetShaderValue(outline_shader_, outline_loc_center_, &center, SHADER_UNIFORM_VEC3);

        // Temporarily swap to outline shader while preserving original per-material shaders
        std::vector<Shader> prev_shaders;
        prev_shaders.reserve(static_cast<size_t>(vm.materialCount));
        for (int i = 0; i < vm.materialCount; i++) {
            prev_shaders.push_back(vm.materials[i].shader);
            vm.materials[i].shader = outline_shader_;
        }

        DrawModel(vm, Vector3Zero(), 1.0F, WHITE);

        for (int i = 0; i < vm.materialCount; i++) {
            vm.materials[i].shader = prev_shaders[static_cast<size_t>(i)];
        }
    }

    rlDrawRenderBatchActive();

    // Restore GL state
    glDepthMask(GL_TRUE);
    glEnable(GL_DEPTH_TEST);
    glDisable(GL_STENCIL_TEST);
    glStencilMask(0xFF);

    rlDrawRenderBatchActive();
}

void App::drawJointAxis(const urdf::JointNodePtr& joint) {
    if (!joint->joint.isArticulated()) return;

    // Compute world-space joint transform: w_T_j = w_T_p * p_T_j
    auto parent_link = joint->parent.lock();
    if (!parent_link) return;
    const Matrix& w_t_p = parent_link->w_T_l;
    Matrix p_t_j = joint->joint.origin ? joint->joint.origin->toMatrix() : MatrixIdentity();
    Matrix w_t_j = MatrixMultiply(p_t_j, w_t_p);

    Vector3 origin = urdf::PosFromMatrix(w_t_j);

    // Rotate local axis into world space (strip translation to get rotation only)
    Vector3 local_axis = joint->joint.axis ? joint->joint.axis->xyz : kUrdfDefaultAxis;
    Matrix w_rot_j = w_t_j;
    w_rot_j.m12 = 0.0F;
    w_rot_j.m13 = 0.0F;
    w_rot_j.m14 = 0.0F;
    Vector3 world_axis = Vector3Normalize(Vector3Transform(local_axis, w_rot_j));

    // Draw on top of everything (like gizmos)
    rlDrawRenderBatchActive();
    rlDisableDepthTest();

    switch (joint->joint.type) {
        case urdf::Joint::kRevolute:
        case urdf::Joint::kContinuous: {
            // Arrow: line + cone tip
            float line_len = kAxisLength - kAxisTipLength;
            Vector3 line_end = Vector3Add(origin, Vector3Scale(world_axis, line_len));
            Vector3 tip_end = Vector3Add(origin, Vector3Scale(world_axis, kAxisLength));

            DrawLine3D(origin, line_end, YELLOW);
            DrawCylinderEx(line_end, tip_end, kAxisTipRadius, 0.0F, 8, YELLOW);

            // For revolute joints with finite limits, draw an angular limit arc and current q tick.
            if (joint->joint.type == urdf::Joint::kRevolute && joint->joint.limit &&
                joint->joint.limit->upper > joint->joint.limit->lower) {
                const float lower = joint->joint.limit->lower;
                const float upper = joint->joint.limit->upper;
                const float span = std::min(upper - lower, 2.0F * PI);
                const float arc_r = kAxisLength * 0.6F;

                Vector3 ref = (std::fabs(Vector3DotProduct(world_axis, {1.0F, 0.0F, 0.0F})) < 0.9F)
                                  ? Vector3{1.0F, 0.0F, 0.0F}
                                  : Vector3{0.0F, 1.0F, 0.0F};
                Vector3 u = Vector3Normalize(Vector3CrossProduct(world_axis, ref));
                Vector3 v = Vector3CrossProduct(world_axis, u);

                auto arcPoint = [&](float angle) -> Vector3 {
                    return Vector3Add(origin, Vector3Add(Vector3Scale(u, std::cos(angle) * arc_r),
                                                         Vector3Scale(v, std::sin(angle) * arc_r)));
                };

                constexpr int kArcSegments = 24;
                Vector3 prev = arcPoint(lower);
                DrawLine3D(origin, prev, ORANGE);
                for (int s = 1; s <= kArcSegments; ++s) {
                    float a =
                        lower + span * (static_cast<float>(s) / static_cast<float>(kArcSegments));
                    Vector3 cur = arcPoint(a);
                    DrawLine3D(prev, cur, ORANGE);
                    prev = cur;
                }
                DrawLine3D(origin, prev, ORANGE);
                DrawLine3D(origin, arcPoint(joint->q), LIME);
            }
            break;
        }
        case urdf::Joint::kPrismatic: {
            // Line segment along axis between lower/upper limits, with spheres at endpoints
            float lower = -kPrismaticDefaultRange;
            float upper = kPrismaticDefaultRange;
            if (joint->joint.limit && joint->joint.limit->upper > joint->joint.limit->lower) {
                lower = joint->joint.limit->lower;
                upper = joint->joint.limit->upper;
            }

            Vector3 start = Vector3Add(origin, Vector3Scale(world_axis, lower));
            Vector3 end = Vector3Add(origin, Vector3Scale(world_axis, upper));

            DrawLine3D(start, end, YELLOW);
            DrawSphere(start, kAxisSphereRadius, YELLOW);
            DrawSphere(end, kAxisSphereRadius, YELLOW);
            break;
        }
        default:
            break;
    }

    rlDrawRenderBatchActive();
    rlEnableDepthTest();
}

void App::drawScene(Rectangle viewport) {
    ClearBackground(LIGHTGRAY);
    glClear(GL_STENCIL_BUFFER_BIT);

    // Keep the lighting shader's view position synchronized with the camera.
    float camera_pos[3] = {camera_.position.x, camera_.position.y, camera_.position.z};
    SetShaderValue(shader_, shader_.locs[SHADER_LOC_VECTOR_VIEW], camera_pos, SHADER_UNIFORM_VEC3);

    // Skip the gizmo picking FBO readback unless the cursor is over the viewport or dragging.
    const bool allow_gizmo_update = viewport_hovered_ || gizmo_.state >= RGIZMO_STATE_ACTIVE;
    if (!allow_gizmo_update) {
        gizmo_.state = RGIZMO_STATE_COLD;
    }

    const auto selected_link = std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_);
    std::optional<urdf::Origin>* link_opt_origin =
        (selected_link && selected_optional_origin_resolver_) ? selected_optional_origin_resolver_()
                                                              : nullptr;
    const bool has_link_gizmo =
        selected_link && (selected_link_origin_ != nullptr || link_opt_origin != nullptr);

    std::optional<urdf::Origin> pre_gizmo_origin;
    bool pre_gizmo_had_origin = false;
    if (allow_gizmo_update && has_link_gizmo) {
        pre_gizmo_had_origin =
            link_opt_origin ? link_opt_origin->has_value() : (selected_link_origin_ != nullptr);
        pre_gizmo_origin =
            link_opt_origin ? link_opt_origin->value_or(urdf::Origin{}) : *selected_link_origin_;

        // Compose world-frame origin transform: w_T_o = w_T_l * l_T_o
        const Matrix& w_t_l = selected_link->w_T_l;
        Matrix l_t_o = pre_gizmo_origin->toMatrix();
        Matrix w_t_o = MatrixMultiply(l_t_o, w_t_l);

        const Vector3 position{urdf::PosFromMatrix(w_t_o)};
        if (rgizmo_update(&gizmo_, camera_, position, viewport)) {
            // Apply gizmo delta in world space, then recover local origin:
            // l_T_o = w_T_o' * inv(w_T_l)
            w_t_o = MatrixMultiply(w_t_o, rgizmo_get_transform(gizmo_, position));
            l_t_o = MatrixMultiply(w_t_o, MatrixInvert(w_t_l));

            urdf::Origin updated({l_t_o.m12, l_t_o.m13, l_t_o.m14}, urdf::MatrixToXYZ(l_t_o));
            if (link_opt_origin) {
                *link_opt_origin = updated;
                selected_link_origin_ = &**link_opt_origin;
            } else {
                *selected_link_origin_ = updated;
            }

            // Update the robot
            robot_->forwardKinematics();
        }
        // Re-bind scene FBO after rgizmo_update's internal picking pass
        rlEnableFramebuffer(scene_texture_.id);
        rlViewport(0, 0, scene_texture_.texture.width, scene_texture_.texture.height);
    }

    const auto selected_joint = std::dynamic_pointer_cast<urdf::JointNode>(selected_node_);
    if (allow_gizmo_update && selected_joint) {
        if (auto parent_link = selected_joint->parent.lock()) {
            pre_gizmo_had_origin = selected_joint->joint.origin.has_value();
            pre_gizmo_origin = selected_joint->joint.origin.value_or(urdf::Origin{});

            // Compose world-frame joint transform: w_T_j = w_T_parent * p_T_j
            const Matrix& w_t_p = parent_link->w_T_l;
            Matrix p_t_j = pre_gizmo_origin->toMatrix();
            Matrix w_t_j = MatrixMultiply(p_t_j, w_t_p);

            const Vector3 position{urdf::PosFromMatrix(w_t_j)};
            if (rgizmo_update(&gizmo_, camera_, position, viewport)) {
                // Apply gizmo delta in world space, then recover local joint origin:
                // p_T_j = w_T_j' * inv(w_T_parent)
                w_t_j = MatrixMultiply(w_t_j, rgizmo_get_transform(gizmo_, position));
                p_t_j = MatrixMultiply(w_t_j, MatrixInvert(w_t_p));

                // Lazily create joint <origin> if it was previously omitted.
                selected_joint->joint.origin =
                    urdf::Origin({p_t_j.m12, p_t_j.m13, p_t_j.m14}, urdf::MatrixToXYZ(p_t_j));

                // Update the robot
                robot_->forwardKinematics();
            }
            // Re-bind scene FBO after rgizmo_update's internal picking pass
            rlEnableFramebuffer(scene_texture_.id);
            rlViewport(0, 0, scene_texture_.texture.width, scene_texture_.texture.height);
        }
    }

    bool was_active = prev_gizmo_state_ >= RGIZMO_STATE_ACTIVE;
    bool is_active = gizmo_.state >= RGIZMO_STATE_ACTIVE;

    if (!was_active && is_active) {
        // Drag just started — snapshot the pre-update origin and a container-safe resolver
        if (has_link_gizmo) {
            if (link_opt_origin) {
                gizmo_drag_opt_resolver_ = selected_optional_origin_resolver_;
                gizmo_drag_resolver_ = nullptr;
                snapshot_gizmo_opt_origin_ = pre_gizmo_had_origin ? pre_gizmo_origin : std::nullopt;
                gizmo_drag_active_ = true;
            } else if (selected_link_origin_) {
                gizmo_drag_origin_ = selected_link_origin_;
                gizmo_drag_resolver_ = originResolverForSelection();
                gizmo_drag_opt_resolver_ = nullptr;
                snapshot_gizmo_origin_ = pre_gizmo_origin.value_or(*selected_link_origin_);
                gizmo_drag_active_ = true;
            }
        } else if (selected_joint) {
            auto joint = selected_joint;
            gizmo_drag_opt_resolver_ = [joint]() -> std::optional<urdf::Origin>* {
                return &joint->joint.origin;
            };
            gizmo_drag_resolver_ = nullptr;
            snapshot_gizmo_opt_origin_ = pre_gizmo_had_origin ? pre_gizmo_origin : std::nullopt;
            gizmo_drag_active_ = true;
        }
    }

    if (was_active && !is_active && gizmo_drag_active_) {
        // Drag just ended — create undo command
        auto fk = [this]() {
            if (robot_) robot_->forwardKinematics();
        };
        if (gizmo_drag_opt_resolver_) {
            if (auto* cur_opt = gizmo_drag_opt_resolver_(); cur_opt && cur_opt->has_value()) {
                auto opt_resolver = gizmo_drag_opt_resolver_;
                auto post = [this, opt_resolver]() {
                    if (auto* cur = opt_resolver ? opt_resolver() : nullptr) {
                        if (std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_)) {
                            selected_link_origin_ = cur->has_value() ? &**cur : nullptr;
                        }
                    }
                    if (robot_) robot_->forwardKinematics();
                };
                command_buffer_.add(
                    std::make_shared<UpdatePropertyCommand<std::optional<urdf::Origin>>>(
                        opt_resolver, snapshot_gizmo_opt_origin_, *cur_opt, post));
            }
        } else if (gizmo_drag_resolver_ && snapshot_gizmo_origin_) {
            if (auto* cur = gizmo_drag_resolver_()) {
                command_buffer_.add(std::make_shared<UpdatePropertyCommand<urdf::Origin>>(
                    gizmo_drag_resolver_, *snapshot_gizmo_origin_, *cur, fk));
            }
        }
        gizmo_drag_origin_ = nullptr;
        gizmo_drag_resolver_ = nullptr;
        gizmo_drag_opt_resolver_ = nullptr;
        snapshot_gizmo_origin_.reset();
        snapshot_gizmo_opt_origin_.reset();
        gizmo_drag_active_ = false;
    }

    prev_gizmo_state_ = gizmo_.state;

    BeginMode3D(camera_);

    if (bShowGrid_) {
        drawGridZUp(kGridSlices, kGridSpacing);
        drawWorldAxes(kWorldAxesLength);
    }

    if (robot_) {
        const auto hovered_node = std::dynamic_pointer_cast<urdf::LinkNode>(hovered_node_);
        robot_->draw(hovered_node, selected_link, bShowCollisions_);
    }

    if (selected_link) {
        drawSelectionOutline(selected_link, viewport);
    }

    if (selected_joint) {
        drawJointAxis(selected_joint);
    }

    if (has_link_gizmo) {
        const Matrix& w_t_l = selected_link->w_T_l;
        const urdf::Origin cur_origin =
            link_opt_origin ? link_opt_origin->value_or(urdf::Origin{}) : *selected_link_origin_;
        Matrix l_t_o = cur_origin.toMatrix();
        Matrix w_t_o = MatrixMultiply(l_t_o, w_t_l);

        const Vector3 position{urdf::PosFromMatrix(w_t_o)};
        rgizmo_draw(gizmo_, camera_, position, viewport);
    }

    if (selected_joint) {
        if (auto parent_link = selected_joint->parent.lock()) {
            const Matrix& w_t_p = parent_link->w_T_l;
            const Matrix p_t_j = selected_joint->joint.origin
                                     ? selected_joint->joint.origin->toMatrix()
                                     : MatrixIdentity();
            const Matrix w_t_j = MatrixMultiply(p_t_j, w_t_p);

            const Vector3 position{urdf::PosFromMatrix(w_t_j)};
            rgizmo_draw(gizmo_, camera_, position, viewport);
        }
    }

    EndMode3D();
}

void App::recreateSceneTexture(int width, int height) {
    // Clean up existing resources
    if (scene_texture_.id != 0) {
        rlUnloadTexture(scene_texture_.texture.id);
        rlUnloadFramebuffer(scene_texture_.id);
    }
    if (depth_stencil_rbo_ != 0) {
        glDeleteRenderbuffers(1, &depth_stencil_rbo_);
    }

    scene_texture_ = {};
    depth_stencil_rbo_ = 0;

    scene_texture_.id = rlLoadFramebuffer();
    if (scene_texture_.id > 0) {
        rlEnableFramebuffer(scene_texture_.id);

        // Color texture
        scene_texture_.texture.id =
            rlLoadTexture(nullptr, width, height, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8, 1);
        scene_texture_.texture.width = width;
        scene_texture_.texture.height = height;
        scene_texture_.texture.format = PIXELFORMAT_UNCOMPRESSED_R8G8B8A8;
        scene_texture_.texture.mipmaps = 1;

        // Combined depth-stencil renderbuffer (required for stencil outline pass)
        glGenRenderbuffers(1, &depth_stencil_rbo_);
        glBindRenderbuffer(GL_RENDERBUFFER, depth_stencil_rbo_);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, width, height);
        glBindRenderbuffer(GL_RENDERBUFFER, 0);

        rlFramebufferAttach(scene_texture_.id, scene_texture_.texture.id,
                            RL_ATTACHMENT_COLOR_CHANNEL0, RL_ATTACHMENT_TEXTURE2D, 0);
        rlFramebufferAttach(scene_texture_.id, depth_stencil_rbo_, RL_ATTACHMENT_DEPTH,
                            RL_ATTACHMENT_RENDERBUFFER, 0);
        rlFramebufferAttach(scene_texture_.id, depth_stencil_rbo_, RL_ATTACHMENT_STENCIL,
                            RL_ATTACHMENT_RENDERBUFFER, 0);

        scene_texture_.depth.id = depth_stencil_rbo_;
        scene_texture_.depth.width = width;
        scene_texture_.depth.height = height;

        rlFramebufferComplete(scene_texture_.id);
        rlDisableFramebuffer();
    }

    SetTextureFilter(scene_texture_.texture, TEXTURE_FILTER_BILINEAR);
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

void App::clearSelection() {
    selected_node_.reset();
    hovered_node_.reset();
    selected_link_origin_ = nullptr;
    selected_optional_origin_resolver_ = nullptr;
    gizmo_drag_origin_ = nullptr;
    gizmo_drag_resolver_ = nullptr;
    gizmo_drag_opt_resolver_ = nullptr;
    snapshot_gizmo_origin_.reset();
    snapshot_gizmo_opt_origin_.reset();
    gizmo_drag_active_ = false;
    rename_error_.clear();
    material_rename_error_.clear();
    snapshot_gizmo_origin_.reset();
    prev_gizmo_state_ = RGIZMO_STATE_COLD;
    gizmo_.state = RGIZMO_STATE_COLD;
    gizmo_.update.angle = 0.0f;
    gizmo_.update.translation = Vector3Zero();
    pending_tab_ = -1;
    snapshot_float_.reset();
    snapshot_vec3_.reset();
    snapshot_string_.reset();
    snapshot_origin_.reset();
    snapshot_vec4_.reset();
}

std::function<urdf::Origin*()> App::originResolverForSelection() const {
    if (auto link = std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_)) {
        if (!selected_link_origin_) return nullptr;
        if (link->link.inertial && &link->link.inertial->origin == selected_link_origin_) {
            return [link]() -> urdf::Origin* {
                return link->link.inertial ? &link->link.inertial->origin : nullptr;
            };
        }
        for (size_t i = 0; i < link->link.visual.size(); ++i) {
            if (link->link.visual[i].origin &&
                &*link->link.visual[i].origin == selected_link_origin_) {
                return [link, i]() -> urdf::Origin* {
                    return (i < link->link.visual.size() && link->link.visual[i].origin)
                               ? &*link->link.visual[i].origin
                               : nullptr;
                };
            }
        }
        for (size_t i = 0; i < link->link.collision.size(); ++i) {
            if (link->link.collision[i].origin &&
                &*link->link.collision[i].origin == selected_link_origin_) {
                return [link, i]() -> urdf::Origin* {
                    return (i < link->link.collision.size() && link->link.collision[i].origin)
                               ? &*link->link.collision[i].origin
                               : nullptr;
                };
            }
        }
        return nullptr;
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
}

void App::loadFile(const std::string& path) {
    auto res = urdf::buildRobot(path.c_str());
    if (!res) {
        load_error_message_ = res.error;
        pending_load_error_ = true;
        return;
    }
    clearSelection();
    command_buffer_.reset();
    robot_ = *res.value;
    robot_->buildGeometry();
    robot_->forwardKinematics();
    robot_->setShader(shader_);
    current_file_path_ = path;
}

void App::openFile() {
    NFD::UniquePath out_path;
    nfdfilteritem_t filter_item[1] = {{"URDF file", "urdf,xml"}};
    nfdresult_t result = NFD::OpenDialog(out_path, filter_item, 1);
    if (result == NFD_OKAY) {
        loadFile(out_path.get());
    } else if (result == NFD_CANCEL) {
        LOG_F(INFO, "User pressed cancel.");
    } else {
        LOG_F(ERROR, "Error: %s", NFD::GetError());
    }
}

void App::saveToPath(const std::string& path) {
    if (!robot_) return;
    validation_results_ = robot_->validate();
    if (validation_results_.empty()) {
        if (exportRobot(*robot_, path)) {
            current_file_path_ = path;
            LOG_F(INFO, "Saved URDF: %s", path.c_str());
            command_buffer_.setSavePoint();
        } else {
            save_error_message_ = fmt::format("Could not write URDF file '{}'.", path);
            pending_save_error_ = true;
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

void App::updateWindowTitle() {
    std::string title = "URDF Editor";
    if (robot_) {
        std::string display_name =
            current_file_path_.empty()
                ? "Untitled"
                : std::filesystem::path(current_file_path_).filename().string();
        title =
            fmt::format("URDF Editor - {}{}", display_name, command_buffer_.isDirty() ? "*" : "");
    }
    if (title != last_window_title_) {
        SetWindowTitle(title.c_str());
        last_window_title_ = std::move(title);
    }
}

void App::resetCamera() {
    camera_.position = kDefaultCameraPosition;
    camera_.target = kDefaultCameraTarget;
    camera_.up = kDefaultCameraUp;
}

void App::focusSelected() {
    if (!selected_node_) return;
    Vector3 target = Vector3Zero();
    if (auto link = std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_)) {
        if (selected_link_origin_) {
            Matrix w_t_o = MatrixMultiply(selected_link_origin_->toMatrix(), link->w_T_l);
            target = urdf::PosFromMatrix(w_t_o);
        } else {
            target = urdf::PosFromMatrix(link->w_T_l);
        }
    } else if (auto joint = std::dynamic_pointer_cast<urdf::JointNode>(selected_node_)) {
        if (auto parent_link = joint->parent.lock()) {
            Matrix p_t_j = joint->joint.origin ? joint->joint.origin->toMatrix() : MatrixIdentity();
            target = urdf::PosFromMatrix(MatrixMultiply(p_t_j, parent_link->w_T_l));
        }
    }
    Vector3 offset = Vector3Subtract(camera_.position, camera_.target);
    if (Vector3Length(offset) < 0.1F) {
        offset = Vector3Subtract(kDefaultCameraPosition, kDefaultCameraTarget);
    }
    camera_.target = target;
    camera_.position = Vector3Add(target, offset);
}

void App::handleShortcuts() {
    ImGuiIO& io = ImGui::GetIO();
    if (io.WantTextInput) return;
    if (ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId)) return;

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
            command_buffer_.add(std::make_shared<CloneSubtreeCommand>(link_node, robot_, shader_));
        }
    }
    if (ImGui::IsKeyPressed(ImGuiKey_Delete) || ImGui::IsKeyPressed(ImGuiKey_Backspace)) {
        deleteSelectedJoint();
    }
    if (ImGui::IsKeyPressed(ImGuiKey_F) && !io.KeyCtrl && !io.KeySuper && !io.KeyAlt) {
        focusSelected();
    }
    if (ImGui::IsKeyPressed(ImGuiKey_Home)) {
        resetCamera();
    }
}

void App::deleteSelectedJoint() {
    if (auto joint_node = std::dynamic_pointer_cast<urdf::JointNode>(selected_node_)) {
        command_buffer_.add(std::make_shared<DeleteJointCommand>(joint_node, robot_, selected_node_,
                                                                 selected_link_origin_));
    } else if (auto link_node = std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_)) {
        if (auto parent_joint = link_node->parent.lock()) {
            command_buffer_.add(std::make_shared<DeleteJointCommand>(
                parent_joint, robot_, selected_node_, selected_link_origin_));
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
                command_buffer_.add(
                    std::make_shared<CloneSubtreeCommand>(link_node, robot_, shader_));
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
            ImGui::MenuItem("Supersampling AA", nullptr, &bSupersampling_);
            ImGui::MenuItem("Show Collisions", nullptr, &bShowCollisions_);
            ImGui::Separator();
            if (ImGui::MenuItem("Focus Selected", "F", false, selected_node_ != nullptr)) {
                focusSelected();
            }
            if (ImGui::MenuItem("Reset Camera", "Home")) {
                resetCamera();
            }
            if (ImGui::MenuItem("Reset All Joints", nullptr, false, robot_ != nullptr)) {
                robot_->forEveryJoint([](const urdf::JointNodePtr& j) { j->q = 0.0f; });
                robot_->forwardKinematics();
            }
            ImGui::Separator();
            ImGui::MenuItem("Validation Panel", nullptr, &bShowValidation_);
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

void App::drawRobotTree() {
    if (robot_) {
        auto robot = robot_;
        inputTextUndoableWithResolver("Robot##robot_name", robot->getMutableName(),
                                      [robot]() { return &robot->getMutableName(); });
    }
    ImGui::InputTextWithHint("##tree_filter", "Search...", tree_filter_, sizeof(tree_filter_));

    // Build visibility set when filtering
    bool filtering = tree_filter_[0] != '\0';
    std::set<void*> visible;
    if (filtering && robot_) {
        auto toLower = [](std::string s) -> std::string {
            std::transform(s.begin(), s.end(), s.begin(),
                           [](unsigned char c) { return std::tolower(c); });
            return s;
        };

        std::string filter_lower = toLower(tree_filter_);

        std::function<bool(const urdf::LinkNodePtr&)> mark =
            [&](const urdf::LinkNodePtr& link) -> bool {
            bool self_match = toLower(link->link.name).find(filter_lower) != std::string::npos;
            bool child_match = false;
            for (const auto& joint : link->children) {
                bool joint_match =
                    toLower(joint->joint.name).find(filter_lower) != std::string::npos;
                bool subtree_match = mark(joint->child);
                if (joint_match || subtree_match) {
                    visible.insert(joint.get());
                    child_match = true;
                }
            }
            if (self_match || child_match) {
                visible.insert(link.get());
                return true;
            }
            return false;
        };
        mark(robot_->getRoot());
    }

    ImGuiTableFlags table_flags = ImGuiTableFlags_BordersV | ImGuiTableFlags_BordersOuterH |
                                  ImGuiTableFlags_RowBg | ImGuiTableFlags_Resizable |
                                  ImGuiTableFlags_Hideable | ImGuiTableFlags_NoBordersInBody |
                                  ImGuiTableFlags_ScrollY;

    if (ImGui::BeginTable("robot table", 2, table_flags, ImVec2(0, kRobotTableHeight))) {
        ImGui::TableSetupColumn(
            "Name", ImGuiTableColumnFlags_NoHide | ImGuiTableColumnFlags_WidthStretch, 0.75F);
        ImGui::TableSetupColumn(
            "Type", ImGuiTableColumnFlags_NoHide | ImGuiTableColumnFlags_WidthStretch, 0.25F);
        ImGui::TableHeadersRow();

        if (not robot_) {
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::Text("--");
            ImGui::TableNextColumn();
            ImGui::Text("--");
        } else {
            ImGuiTreeNodeFlags tree_flags = ImGuiTreeNodeFlags_DefaultOpen |
                                            ImGuiTreeNodeFlags_OpenOnArrow |
                                            ImGuiTreeNodeFlags_SpanAllColumns;

            float orig_indent = ImGui::GetStyle().IndentSpacing;
            ImGui::GetStyle().IndentSpacing = 10.0F;

            urdf::LinkNodePtr current_link = robot_->getRoot();

            std::function<void(const urdf::LinkNodePtr&)> recursion = [&](auto link) {
                if (not link) return;
                if (filtering && visible.find(link.get()) == visible.end()) return;

                ImGui::TableNextRow();
                ImGui::TableNextColumn();

                ImGuiTreeNodeFlags link_flags =
                    tree_flags | (link->children.empty() ? ImGuiTreeNodeFlags_Leaf : 0) |
                    (link.get() == selected_node_.get() ? ImGuiTreeNodeFlags_Selected : 0);
                if (filtering) {
                    ImGui::SetNextItemOpen(true);
                }

                bool open =
                    ImGui::TreeNodeEx(link.get(), link_flags, "%s", link->link.name.c_str());

                if (ImGui::IsItemHovered()) {
                    hovered_node_ = link;
                }

                if (ImGui::IsItemClicked() and selected_node_ != link) {
                    selected_node_ = link;
                    selected_link_origin_ = nullptr;
                    selected_optional_origin_resolver_ = nullptr;
                    rename_error_.clear();
                }

                // Drop target for joint node
                if (ImGui::BeginDragDropTarget()) {
                    if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload("JOINT_NODE")) {
                        if (payload->DataSize == sizeof(urdf::JointNode*)) {
                            urdf::JointNode* raw_joint =
                                *static_cast<urdf::JointNode* const*>(payload->Data);
                            urdf::JointNodePtr dropped_joint_node;
                            robot_->forEveryJoint([&](const urdf::JointNodePtr& j) {
                                if (j.get() == raw_joint) dropped_joint_node = j;
                            });
                            if (dropped_joint_node && dropped_joint_node->parent.lock() != link) {
                                LOG_F(INFO, "Dropped joint %s onto link %s",
                                      dropped_joint_node->joint.name.c_str(),
                                      link->link.name.c_str());
                                command_buffer_.add(std::make_shared<JointChangeParentCommand>(
                                    dropped_joint_node, link, robot_));
                            }
                        }
                    }
                    ImGui::EndDragDropTarget();
                }

                ImGui::TableNextColumn();
                ImGui::Text("Link");

                if (open) {
                    for (urdf::JointNodePtr& joint : link->children) {
                        if (filtering && visible.find(joint.get()) == visible.end()) continue;

                        ImGui::TableNextRow();
                        ImGui::TableNextColumn();

                        ImGuiTreeNodeFlags joint_flags =
                            tree_flags |
                            (joint.get() == selected_node_.get() ? ImGuiTreeNodeFlags_Selected : 0);
                        if (filtering) {
                            ImGui::SetNextItemOpen(true);
                        }

                        bool open = ImGui::TreeNodeEx(joint.get(), joint_flags, "%s",
                                                      joint->joint.name.c_str());

                        if (ImGui::IsItemHovered()) {
                            hovered_node_ = nullptr;
                        }

                        if (ImGui::IsItemClicked()) {
                            selected_node_ = joint;
                            selected_link_origin_ = nullptr;
                            selected_optional_origin_resolver_ = nullptr;
                            rename_error_.clear();
                        }

                        // Drag source for joint node
                        if (ImGui::BeginDragDropSource(ImGuiDragDropFlags_None)) {
                            urdf::JointNode* joint_ptr = joint.get();
                            ImGui::SetDragDropPayload("JOINT_NODE", &joint_ptr, sizeof(joint_ptr));
                            ImGui::Text("Moving %s", joint->joint.name.c_str());
                            ImGui::EndDragDropSource();
                        }

                        ImGui::TableNextColumn();
                        ImGui::Text("Joint");

                        if (open) {
                            recursion(joint->child);
                            ImGui::TreePop();
                        }
                    }
                    ImGui::TreePop();
                }
            };

            recursion(current_link);

            ImGui::GetStyle().IndentSpacing = orig_indent;
        }

        ImGui::EndTable();
    }
}

void App::drawSideMenu() {
    const Rectangle vp = getViewportRect();
    const float panel_w = vp.x;
    const float panel_h = vp.height;

    ImGui::SetNextWindowPos(ImVec2(0, static_cast<float>(menubar_height_)), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(panel_w, panel_h), ImGuiCond_Always);

    ImGui::Begin("Robot Tree", nullptr,
                 ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoTitleBar);

    drawRobotTree();
    ImGui::Separator();

    // Scrollable properties region that fills space above the material editor
    float avail = ImGui::GetContentRegionAvail().y;
    float props_height = std::max(avail - kMaterialEditorReserveHeight, kMinPropertiesHeight);

    if (ImGui::BeginChild("Properties", ImVec2(0, props_height))) {
        drawNodeProperties();
    }
    ImGui::EndChild();

    ImGui::Separator();
    drawMaterialEditor();

    ImGui::End();

    // Draggable vertical splitter along the right edge of the side panel.
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1, 1));
    ImGui::SetNextWindowPos(ImVec2(panel_w - kSplitterWidth * 0.5F, vp.y), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(kSplitterWidth, panel_h), ImGuiCond_Always);
    ImGui::Begin("##SidePanelSplitterWin", nullptr,
                 ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                     ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoBackground);
    ImGui::InvisibleButton("##SidePanelSplitter", ImVec2(kSplitterWidth, panel_h));
    if (ImGui::IsItemHovered() || ImGui::IsItemActive()) {
        ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
    }
    if (ImGui::IsItemActive()) {
        const float max_panel =
            std::max(kMinSidePanelWidth, static_cast<float>(GetScreenWidth()) - kMinViewportWidth);
        side_panel_width_ = std::clamp(side_panel_width_ + ImGui::GetIO().MouseDelta.x,
                                       kMinSidePanelWidth, max_panel);
    }
    ImGui::End();
    ImGui::PopStyleVar(2);
}

void App::menuPropertiesInertial(urdf::LinkNodePtr link_node) {
    selected_optional_origin_resolver_ = nullptr;
    if (auto& inertial = link_node->link.inertial) {
        selected_link_origin_ = &inertial->origin;

        inputFloatUndoable("Mass", inertial->mass);

        bool has_collision = !link_node->link.collision.empty();
        bool is_primitive = has_collision && !std::dynamic_pointer_cast<urdf::Mesh>(
                                                 link_node->link.collision[0].geometry.type);
        bool can_compute = is_primitive && inertial->mass > 0.0f;

        if (!can_compute) ImGui::BeginDisabled();
        if (ImGui::Button("Compute from collision")) {
            urdf::Inertia new_inertia =
                urdf::computeInertia(inertial->mass, link_node->link.collision[0].geometry.type);
            command_buffer_.add(std::make_shared<UpdatePropertyCommand<urdf::Inertia>>(
                inertial->inertia, inertial->inertia, new_inertia));
        }
        if (!can_compute) ImGui::EndDisabled();

        if (!has_collision) {
            ImGui::SameLine();
            ImGui::TextDisabled("(no collision)");
        } else if (!is_primitive) {
            ImGui::SameLine();
            ImGui::TextDisabled("(mesh geometry)");
        }

        originGui(inertial->origin, [link_node]() -> urdf::Origin* {
            return link_node->link.inertial ? &link_node->link.inertial->origin : nullptr;
        });

        if (ImGui::TreeNode("Inertia")) {
            inputFloatUndoable("ixx", inertial->inertia.ixx);
            inputFloatUndoable("iyy", inertial->inertia.iyy);
            inputFloatUndoable("izz", inertial->inertia.izz);
            inputFloatUndoable("ixy", inertial->inertia.ixy);
            inputFloatUndoable("ixz", inertial->inertia.ixz);
            inputFloatUndoable("iyz", inertial->inertia.iyz);
            ImGui::TreePop();
        }
        if (ImGui::Button("Delete inertial")) {
            auto old_inertial = inertial;
            auto resolver = [link_node]() -> std::optional<urdf::Inertial>* {
                return &link_node->link.inertial;
            };
            auto post = [this, link_node]() {
                selected_link_origin_ =
                    link_node->link.inertial ? &link_node->link.inertial->origin : nullptr;
            };
            command_buffer_.add(
                std::make_shared<UpdatePropertyCommand<std::optional<urdf::Inertial>>>(
                    resolver, old_inertial, std::nullopt, post));
        }
    } else {
        selected_link_origin_ = nullptr;
        if (ImGui::Button("Create inertial component")) {
            auto resolver = [link_node]() -> std::optional<urdf::Inertial>* {
                return &link_node->link.inertial;
            };
            auto post = [this, link_node]() {
                selected_link_origin_ =
                    link_node->link.inertial ? &link_node->link.inertial->origin : nullptr;
            };
            command_buffer_.add(
                std::make_shared<UpdatePropertyCommand<std::optional<urdf::Inertial>>>(
                    resolver, std::nullopt, urdf::Inertial(), post));
        }
    }
}

void App::menuPropertiesCollisions(urdf::LinkNodePtr link_node, int i) {
    urdf::Collision& col = link_node->link.collision[i];
    const size_t idx = static_cast<size_t>(i);

    selected_link_origin_ = col.origin.has_value() ? &col.origin.value() : nullptr;

    auto name_resolver = [link_node, idx]() -> std::optional<std::string>* {
        return idx < link_node->link.collision.size() ? &link_node->link.collision[idx].name
                                                      : nullptr;
    };
    auto origin_resolver = [link_node, idx]() -> std::optional<urdf::Origin>* {
        return idx < link_node->link.collision.size() ? &link_node->link.collision[idx].origin
                                                      : nullptr;
    };
    selected_optional_origin_resolver_ = origin_resolver;

    menuName(col.name, name_resolver);
    menuOrigin(col.origin, origin_resolver);
    menuGeometry(ModelTarget{link_node, false, idx});
}

void App::drawNodeProperties() {
    if (not selected_node_ or not robot_) return;

    if (auto link_node = std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_)) {
        // Link name (with rename command that cascades to joints)
        static char link_name_buf[256];
        strncpy(link_name_buf, link_node->link.name.c_str(), sizeof(link_name_buf) - 1);
        link_name_buf[sizeof(link_name_buf) - 1] = '\0';
        if (ImGui::InputText("Name##link", link_name_buf, sizeof(link_name_buf),
                             ImGuiInputTextFlags_EnterReturnsTrue)) {
            std::string new_name(link_name_buf);
            if (new_name.empty()) {
                rename_error_ = "Link name cannot be empty.";
            } else if (new_name != link_node->link.name) {
                bool duplicate = false;
                robot_->forEveryLink([&](const urdf::LinkNodePtr& l) {
                    if (l != link_node && l->link.name == new_name) duplicate = true;
                });
                if (duplicate) {
                    rename_error_ = fmt::format("Link '{}' already exists.", new_name);
                } else {
                    rename_error_.clear();
                    command_buffer_.add(std::make_shared<RenameLinkCommand>(
                        robot_, link_node, link_node->link.name, new_name));
                }
            } else {
                rename_error_.clear();
            }
        }
        if (!rename_error_.empty()) {
            ImGui::TextColored(ImVec4(1.0F, 0.3F, 0.3F, 1.0F), "%s", rename_error_.c_str());
        }

        if (ImGui::BeginTabBar("PropertiesBar",
                               ImGuiTabBarFlags_FittingPolicyScroll |
                                   ImGuiTabBarFlags_NoCloseWithMiddleMouseButton)) {
            if (ImGui::BeginTabItem("Inertial##PropMenuInertial")) {
                menuPropertiesInertial(link_node);
                ImGui::EndTabItem();
            }

            // "+" button for adding visuals and collisions
            if (ImGui::TabItemButton("+##AddVisCol", ImGuiTabItemFlags_Trailing)) {
                ImGui::OpenPopup("AddVisColPopup");
            }
            if (ImGui::BeginPopup("AddVisColPopup")) {
                if (ImGui::MenuItem("Add Visual")) {
                    command_buffer_.add(std::make_shared<CreateVisualCommand>(
                        link_node, robot_, shader_, selected_link_origin_));
                }
                if (ImGui::MenuItem("Add Collision")) {
                    command_buffer_.add(
                        std::make_shared<AddCollisionCommand>(link_node, selected_link_origin_));
                }
                ImGui::EndPopup();
            }

            int num_visuals = static_cast<int>(link_node->link.visual.size());
            for (int i = 0; i < num_visuals; ++i) {
                bool open = true;
                char name_buffer[256];
                snprintf(name_buffer, 256, "Vis %d##VisTabItem%d", i, i);
                ImGuiTabItemFlags vis_flags =
                    (pending_tab_ == i) ? ImGuiTabItemFlags_SetSelected : 0;
                if (ImGui::BeginTabItem(name_buffer, &open, vis_flags)) {
                    urdf::Visual& vis = link_node->link.visual[i];
                    const size_t idx = static_cast<size_t>(i);
                    selected_link_origin_ = vis.origin.has_value() ? &*vis.origin : nullptr;
                    auto name_resolver = [link_node, idx]() -> std::optional<std::string>* {
                        return idx < link_node->link.visual.size()
                                   ? &link_node->link.visual[idx].name
                                   : nullptr;
                    };
                    auto origin_resolver = [link_node, idx]() -> std::optional<urdf::Origin>* {
                        return idx < link_node->link.visual.size()
                                   ? &link_node->link.visual[idx].origin
                                   : nullptr;
                    };
                    selected_optional_origin_resolver_ = origin_resolver;
                    menuName(vis.name, name_resolver);
                    menuOrigin(vis.origin, origin_resolver);
                    menuGeometry(ModelTarget{link_node, true, idx});
                    menuMaterial(link_node, idx);
                    ImGui::EndTabItem();
                }

                if (not open) {
                    command_buffer_.add(std::make_shared<DeleteVisualCommand>(
                        link_node, i, robot_, selected_link_origin_));
                }
            }

            int num_collisions = static_cast<int>(link_node->link.collision.size());
            for (int i = 0; i < num_collisions; ++i) {
                bool open = true;
                char name_buffer[256];
                snprintf(name_buffer, 256, "Col %d##ColTabItem%d", i, i);
                ImGuiTabItemFlags col_flags =
                    (pending_tab_ == num_visuals + i) ? ImGuiTabItemFlags_SetSelected : 0;
                if (ImGui::BeginTabItem(name_buffer, &open, col_flags)) {
                    menuPropertiesCollisions(link_node, i);
                    ImGui::EndTabItem();
                }

                if (not open) {
                    command_buffer_.add(std::make_shared<DeleteCollisionCommand>(
                        link_node, i, selected_link_origin_));
                }
            }

            ImGui::EndTabBar();
            pending_tab_ = -1;
        }

        // Non-root links can be deleted or duplicated
        if (!link_node->parent.expired()) {
            ImGui::Separator();
            if (ImGui::Button("Delete link")) {
                deleteSelectedJoint();
            }
            ImGui::SameLine();
            if (ImGui::Button("Duplicate link")) {
                command_buffer_.add(
                    std::make_shared<CloneSubtreeCommand>(link_node, robot_, shader_));
            }
        }
    } else if (auto joint_node = std::dynamic_pointer_cast<urdf::JointNode>(selected_node_)) {
        static char joint_name_buf[256];
        strncpy(joint_name_buf, joint_node->joint.name.c_str(), sizeof(joint_name_buf) - 1);
        joint_name_buf[sizeof(joint_name_buf) - 1] = '\0';
        if (ImGui::InputText("Name##joint", joint_name_buf, sizeof(joint_name_buf),
                             ImGuiInputTextFlags_EnterReturnsTrue)) {
            std::string new_name(joint_name_buf);
            if (new_name.empty()) {
                rename_error_ = "Joint name cannot be empty.";
            } else if (new_name != joint_node->joint.name) {
                bool duplicate = false;
                robot_->forEveryJoint([&](const urdf::JointNodePtr& j) {
                    if (j != joint_node && j->joint.name == new_name) duplicate = true;
                });
                if (duplicate) {
                    rename_error_ = fmt::format("Joint '{}' already exists.", new_name);
                } else {
                    rename_error_.clear();
                    command_buffer_.add(std::make_shared<RenameJointCommand>(
                        robot_, joint_node, joint_node->joint.name, new_name));
                }
            } else {
                rename_error_.clear();
            }
        }
        if (!rename_error_.empty()) {
            ImGui::TextColored(ImVec4(1.0F, 0.3F, 0.3F, 1.0F), "%s", rename_error_.c_str());
        }

        static const char* joint_types[] = {"revolute", "continuous", "prismatic",
                                            "fixed",    "floating",   "planar"};
        int choice = joint_node->joint.type;
        urdf::Joint::Type old_type = joint_node->joint.type;
        if (ImGui::Combo("Type", &choice, joint_types, IM_ARRAYSIZE(joint_types),
                         urdf::Joint::kNumJointTypes)) {
            joint_node->joint.type = static_cast<urdf::Joint::Type>(choice);
            command_buffer_.add(std::make_shared<UpdatePropertyCommand<urdf::Joint::Type>>(
                joint_node->joint.type, old_type, joint_node->joint.type));
        }

        if (joint_node->joint.isArticulated()) {
            float min_val, max_val;
            if (joint_node->joint.type == urdf::Joint::kPrismatic) {
                min_val = -kPrismaticDefaultRange;
                max_val = kPrismaticDefaultRange;
            } else {
                min_val = -PI;
                max_val = PI;
            }
            if (joint_node->joint.limit && joint_node->joint.type != urdf::Joint::kContinuous) {
                min_val = joint_node->joint.limit->lower;
                max_val = joint_node->joint.limit->upper;
            }
            bool is_mimic = joint_node->joint.mimic && !joint_node->joint.mimic->joint.empty();
            if (is_mimic) ImGui::BeginDisabled();
            // Preview-only pose slider (not serialized to URDF, so it does not mark dirty).
            if (ImGui::SliderFloat("Position##joint_q", &joint_node->q, min_val, max_val, "%.3f")) {
                robot_->forwardKinematics();
            }
            if (is_mimic) {
                ImGui::EndDisabled();
                ImGui::TextDisabled("(driven by mimic '%s')",
                                    joint_node->joint.mimic->joint.c_str());
            }
        }

        auto parent_link = joint_node->parent.lock();
        ImGui::Text("Parent link: %s", parent_link ? parent_link->link.name.c_str() : "(none)");
        ImGui::Text("Child link: %s", joint_node->child->link.name.c_str());

        menuOrigin(joint_node->joint.origin, [joint_node]() -> std::optional<urdf::Origin>* {
            return &joint_node->joint.origin;
        });
        if (choice != urdf::Joint::kFixed) {
            menuAxis(joint_node->joint.axis);
            menuDynamics(joint_node->joint.dynamics);
            menuLimit(joint_node->joint.limit);
            menuMimic(joint_node->joint.mimic);
            menuCalibration(joint_node->joint.calibration);
            menuSafetyController(joint_node->joint.safety_controller);
        }

        ImGui::Separator();
        if (ImGui::Button("Delete joint")) {
            deleteSelectedJoint();
        }
    }
}

void App::originGui(urdf::Origin& origin, std::function<urdf::Origin*()> resolver) {
    if (ImGui::TreeNode("Origin")) {
        auto fk = [this]() {
            if (robot_) robot_->forwardKinematics();
        };

        auto originField = [&](const char* label, Vector3& vec) {
            Vector3 pre = vec;
            ImGui::InputFloat3(label, &vec.x);
            if (ImGui::IsItemActivated()) snapshot_origin_ = origin;
            if (ImGui::IsItemDeactivatedAfterEdit() && snapshot_origin_) {
                command_buffer_.add(std::make_shared<UpdatePropertyCommand<urdf::Origin>>(
                    resolver, *snapshot_origin_, origin, fk));
                snapshot_origin_.reset();
            }
            if (pre.x != vec.x || pre.y != vec.y || pre.z != vec.z) robot_->forwardKinematics();
        };

        originField("Position", origin.xyz);
        originField("Orientation", origin.rpy);

        if (ImGui::IsItemClicked() && std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_)) {
            selected_link_origin_ = &origin;
        }

        ImGui::TreePop();
    }
}

void App::menuName(std::optional<std::string>& name,
                   std::function<std::optional<std::string>*()> resolver) {
    if (name) {
        auto str_resolver = [resolver]() -> std::string* {
            auto* opt = resolver ? resolver() : nullptr;
            return (opt && opt->has_value()) ? &(**opt) : nullptr;
        };
        inputTextUndoableWithResolver("Name", *name, str_resolver);
        if (ImGui::Button("Delete name")) {
            auto old_name = name;
            command_buffer_.add(std::make_shared<UpdatePropertyCommand<std::optional<std::string>>>(
                resolver, old_name, std::nullopt));
        }
    } else {
        if (ImGui::Button("Create name")) {
            command_buffer_.add(std::make_shared<UpdatePropertyCommand<std::optional<std::string>>>(
                resolver, std::nullopt, std::string()));
        }
    }
}

void App::menuOrigin(std::optional<urdf::Origin>& origin,
                     std::function<std::optional<urdf::Origin>*()> resolver) {
    auto origin_post = [this, resolver]() {
        auto* opt = resolver ? resolver() : nullptr;
        selected_link_origin_ = (opt && opt->has_value()) ? &(**opt) : nullptr;
        if (robot_) robot_->forwardKinematics();
    };
    if (origin) {
        auto origin_resolver = [resolver]() -> urdf::Origin* {
            auto* opt = resolver ? resolver() : nullptr;
            return (opt && opt->has_value()) ? &(**opt) : nullptr;
        };
        originGui(*origin, origin_resolver);
        if (ImGui::Button("Delete origin")) {
            auto old_origin = origin;
            command_buffer_.add(
                std::make_shared<UpdatePropertyCommand<std::optional<urdf::Origin>>>(
                    resolver, old_origin, std::nullopt, origin_post));
        }
    } else {
        if (ImGui::Button("Create origin")) {
            command_buffer_.add(
                std::make_shared<UpdatePropertyCommand<std::optional<urdf::Origin>>>(
                    resolver, std::nullopt, urdf::Origin(), origin_post));
        }
    }
}

void App::menuMaterial(const urdf::LinkNodePtr& link, size_t visual_index) {
    if (!robot_ || !link || visual_index >= link->link.visual.size()) return;

    std::optional<std::string>& material_name = link->link.visual[visual_index].material_name;
    const auto& materials = robot_->getMaterials();

    // Build list: index 0 = "(None)", then one entry per material
    std::vector<std::string> names;
    names.reserve(materials.size() + 1);
    names.emplace_back("(None)");
    for (const auto& [k, _] : materials) names.push_back(k);

    int current = 0;
    if (material_name) {
        for (int i = 1; i < static_cast<int>(names.size()); ++i) {
            if (names[i] == *material_name) {
                current = i;
                break;
            }
        }
    }

    auto post = [this, link]() {
        if (robot_) robot_->updateMaterial(link);
    };
    auto resolver = [link, visual_index]() -> std::optional<std::string>* {
        return visual_index < link->link.visual.size()
                   ? &link->link.visual[visual_index].material_name
                   : nullptr;
    };

    if (ImGui::Combo(
            "Material", &current,
            [](void* data, int idx) -> const char* {
                return (*static_cast<std::vector<std::string>*>(data))[idx].c_str();
            },
            &names, static_cast<int>(names.size()))) {
        auto old_val = material_name;
        if (current == 0) {
            material_name = std::nullopt;
        } else {
            material_name = names[current];
        }
        robot_->updateMaterial(link);
        command_buffer_.add(std::make_shared<UpdatePropertyCommand<std::optional<std::string>>>(
            resolver, old_val, material_name, post));
    }
}

void App::menuAxis(std::optional<urdf::Axis>& axis) {
    if (axis) {
        if (ImGui::TreeNode("Axis")) {
            inputFloat3Undoable("xyz", axis->xyz);
            if (ImGui::Button("Delete axis")) {
                auto old_axis = *axis;
                axis = std::nullopt;
                command_buffer_.add(
                    std::make_shared<UpdatePropertyCommand<std::optional<urdf::Axis>>>(
                        axis, old_axis, std::nullopt));
            }
            ImGui::TreePop();
        }
    } else {
        if (ImGui::Button("Create axis")) {
            command_buffer_.add(std::make_shared<UpdatePropertyCommand<std::optional<urdf::Axis>>>(
                axis, std::nullopt, urdf::Axis()));
        }
    }
}

void App::menuDynamics(std::optional<urdf::Dynamics>& dynamics) {
    if (dynamics) {
        if (ImGui::TreeNode("Dynamics")) {
            inputFloatUndoable("Damping", dynamics->damping);
            inputFloatUndoable("Friction", dynamics->friction);
            if (ImGui::Button("Delete dynamics")) {
                auto old_dynamics = *dynamics;
                dynamics = std::nullopt;
                command_buffer_.add(
                    std::make_shared<UpdatePropertyCommand<std::optional<urdf::Dynamics>>>(
                        dynamics, old_dynamics, std::nullopt));
            }
            ImGui::TreePop();
        }
    } else {
        if (ImGui::Button("Create dynamics")) {
            command_buffer_.add(
                std::make_shared<UpdatePropertyCommand<std::optional<urdf::Dynamics>>>(
                    dynamics, std::nullopt, urdf::Dynamics()));
        }
    }
}

void App::menuLimit(std::optional<urdf::Limit>& limit) {
    if (limit) {
        if (ImGui::TreeNode("Limit")) {
            inputFloatUndoable("Lower", limit->lower);
            inputFloatUndoable("Upper", limit->upper);
            inputFloatUndoable("Effort", limit->effort);
            inputFloatUndoable("Velocity", limit->velocity);
            if (ImGui::Button("Delete limit")) {
                auto old_limit = *limit;
                limit = std::nullopt;
                command_buffer_.add(
                    std::make_shared<UpdatePropertyCommand<std::optional<urdf::Limit>>>(
                        limit, old_limit, std::nullopt));
            }
            ImGui::TreePop();
        }
    } else {
        if (ImGui::Button("Create limit")) {
            command_buffer_.add(std::make_shared<UpdatePropertyCommand<std::optional<urdf::Limit>>>(
                limit, std::nullopt, urdf::Limit(0.0F, 1.0F, 1.0F, 1.0F)));
        }
    }
}

void App::menuMimic(std::optional<urdf::Mimic>& mimic) {
    if (mimic) {
        if (ImGui::TreeNode("Mimic")) {
            inputTextUndoable("Joint##mimic", mimic->joint);
            inputFloatUndoable("Multiplier", mimic->multiplier);
            inputFloatUndoable("Offset", mimic->offset);
            if (ImGui::Button("Delete mimic")) {
                auto old_mimic = *mimic;
                mimic = std::nullopt;
                command_buffer_.add(
                    std::make_shared<UpdatePropertyCommand<std::optional<urdf::Mimic>>>(
                        mimic, old_mimic, std::nullopt));
            }
            ImGui::TreePop();
        }
    } else {
        if (ImGui::Button("Create mimic")) {
            command_buffer_.add(std::make_shared<UpdatePropertyCommand<std::optional<urdf::Mimic>>>(
                mimic, std::nullopt, urdf::Mimic()));
        }
    }
}

void App::menuCalibration(std::optional<urdf::Calibration>& calibration) {
    if (calibration) {
        if (ImGui::TreeNode("Calibration")) {
            inputFloatUndoable("Rising", calibration->rising);
            inputFloatUndoable("Falling", calibration->falling);
            if (ImGui::Button("Delete calibration")) {
                auto old_cal = *calibration;
                calibration = std::nullopt;
                command_buffer_.add(
                    std::make_shared<UpdatePropertyCommand<std::optional<urdf::Calibration>>>(
                        calibration, old_cal, std::nullopt));
            }
            ImGui::TreePop();
        }
    } else {
        if (ImGui::Button("Create calibration")) {
            command_buffer_.add(
                std::make_shared<UpdatePropertyCommand<std::optional<urdf::Calibration>>>(
                    calibration, std::nullopt, urdf::Calibration()));
        }
    }
}

void App::menuSafetyController(std::optional<urdf::SafetyController>& safety_controller) {
    if (safety_controller) {
        if (ImGui::TreeNode("Safety Controller")) {
            inputFloatUndoable("k_velocity", safety_controller->k_velocity);
            inputFloatUndoable("k_position", safety_controller->k_position);
            inputFloatUndoable("soft_lower_limit", safety_controller->soft_lower_limit);
            inputFloatUndoable("soft_upper_limit", safety_controller->soft_upper_limit);
            if (ImGui::Button("Delete safety controller")) {
                auto old_sc = *safety_controller;
                safety_controller = std::nullopt;
                command_buffer_.add(
                    std::make_shared<UpdatePropertyCommand<std::optional<urdf::SafetyController>>>(
                        safety_controller, old_sc, std::nullopt));
            }
            ImGui::TreePop();
        }
    } else {
        if (ImGui::Button("Create safety controller")) {
            command_buffer_.add(
                std::make_shared<UpdatePropertyCommand<std::optional<urdf::SafetyController>>>(
                    safety_controller, std::nullopt, urdf::SafetyController()));
        }
    }
}

void App::menuGeometry(const ModelTarget& target) {
    urdf::Geometry* geom_ptr = target.geometry();
    Model* model_ptr = target.model();
    if (!geom_ptr || !model_ptr) return;

    urdf::Geometry& geometry = *geom_ptr;

    if (ImGui::TreeNode("Geometry")) {
        if (urdf::GeometryTypePtr& type = geometry.type) {
            static const char* geom_types[] = {"Box", "Cylinder", "Sphere", "Mesh"};

            int choice = 0;
            if (std::dynamic_pointer_cast<urdf::Box>(type)) {
                choice = 0;
            } else if (std::dynamic_pointer_cast<urdf::Cylinder>(type)) {
                choice = 1;
            } else if (std::dynamic_pointer_cast<urdf::Sphere>(type)) {
                choice = 2;
            } else if (std::dynamic_pointer_cast<urdf::Mesh>(type)) {
                choice = 3;
            }

            if (ImGui::Combo("Shape", &choice, geom_types, IM_ARRAYSIZE(geom_types), 4)) {
                switch (choice) {
                    case 0:
                        command_buffer_.add(std::make_shared<ChangeGeometryCommand>(
                            type, std::make_shared<urdf::Box>(), target, robot_, shader_));
                        break;
                    case 1:
                        command_buffer_.add(std::make_shared<ChangeGeometryCommand>(
                            type, std::make_shared<urdf::Cylinder>(), target, robot_, shader_));
                        break;
                    case 2:
                        command_buffer_.add(std::make_shared<ChangeGeometryCommand>(
                            type, std::make_shared<urdf::Sphere>(), target, robot_, shader_));
                        break;
                    case 3:
                        command_buffer_.add(std::make_shared<ChangeGeometryCommand>(
                            type, std::make_shared<urdf::Mesh>(""), target, robot_, shader_));
                        break;
                    default:
                        LOG_F(ERROR, "Invalid geometry type");
                }
            }

            auto rebuild = [type, target, shader = shader_]() {
                rebuildPrimitiveModel(target, shader, type);
            };
            switch (choice) {
                case 0:
                    if (auto box = std::dynamic_pointer_cast<urdf::Box>(type)) {
                        Vector3 pre = box->size;
                        ImGui::InputFloat3("Size", &box->size.x, "%.3f");
                        if (ImGui::IsItemActivated()) snapshot_vec3_ = pre;
                        if (ImGui::IsItemDeactivatedAfterEdit() && snapshot_vec3_) {
                            box->size.x = std::max(box->size.x, kMinGeometryDim);
                            box->size.y = std::max(box->size.y, kMinGeometryDim);
                            box->size.z = std::max(box->size.z, kMinGeometryDim);
                            command_buffer_.add(std::make_shared<UpdatePropertyCommand<Vector3>>(
                                [box]() { return &box->size; }, *snapshot_vec3_, box->size,
                                rebuild));
                            snapshot_vec3_.reset();
                        }
                    }
                    break;
                case 1:
                    if (auto cylinder = std::dynamic_pointer_cast<urdf::Cylinder>(type)) {
                        float pre_r = cylinder->radius;
                        ImGui::InputFloat("Radius", &cylinder->radius, 0.01F, 0.1F, "%.3f");
                        if (ImGui::IsItemActivated()) {
                            snapshot_float_ = pre_r;
                        }
                        if (ImGui::IsItemDeactivatedAfterEdit() && snapshot_float_) {
                            cylinder->radius = std::max(cylinder->radius, kMinGeometryDim);
                            command_buffer_.add(std::make_shared<UpdatePropertyCommand<float>>(
                                [cylinder]() { return &cylinder->radius; }, *snapshot_float_,
                                cylinder->radius, rebuild));
                            snapshot_float_.reset();
                        }

                        float pre_l = cylinder->length;
                        ImGui::InputFloat("Length", &cylinder->length, 0.01F, 0.1F, "%.3f");
                        if (ImGui::IsItemActivated()) {
                            snapshot_float_ = pre_l;
                        }
                        if (ImGui::IsItemDeactivatedAfterEdit() && snapshot_float_) {
                            cylinder->length = std::max(cylinder->length, kMinGeometryDim);
                            command_buffer_.add(std::make_shared<UpdatePropertyCommand<float>>(
                                [cylinder]() { return &cylinder->length; }, *snapshot_float_,
                                cylinder->length, rebuild));
                            snapshot_float_.reset();
                        }
                    }
                    break;
                case 2:
                    if (auto sphere = std::dynamic_pointer_cast<urdf::Sphere>(type)) {
                        float pre_r = sphere->radius;
                        ImGui::InputFloat("Radius", &sphere->radius, 0.01F, 0.1F, "%.3f");
                        if (ImGui::IsItemActivated()) {
                            snapshot_float_ = pre_r;
                        }
                        if (ImGui::IsItemDeactivatedAfterEdit() && snapshot_float_) {
                            sphere->radius = std::max(sphere->radius, kMinGeometryDim);
                            command_buffer_.add(std::make_shared<UpdatePropertyCommand<float>>(
                                [sphere]() { return &sphere->radius; }, *snapshot_float_,
                                sphere->radius, rebuild));
                            snapshot_float_.reset();
                        }
                    }
                    break;
                case 3:
                    if (auto gmesh = std::dynamic_pointer_cast<urdf::Mesh>(type)) {
                        ImGui::Text("Filename: %s", gmesh->filename.c_str());
                        ImGui::SameLine();
                        if (ImGui::Button("...")) {
                            NFD::UniquePath out_path;

                            // prepare filters for the dialog
                            nfdfilteritem_t filter_item[1] = {{"Mesh filename", "dae,stl,obj"}};

                            // show the dialog
                            nfdresult_t result = NFD::OpenDialog(out_path, filter_item, 1);
                            if (result == NFD_OKAY) {
                                command_buffer_.add(std::make_shared<UpdateGeometryMeshCommand>(
                                    gmesh, out_path.get(), target, robot_, shader_));
                            } else if (result == NFD_CANCEL) {
                                LOG_F(INFO, "User pressed cancel.");
                            } else {
                                LOG_F(WARNING, "Warn: %s", NFD::GetError());
                            }
                        }
                        {
                            std::string pre = gmesh->filename;
                            ImGui::InputText("Filename", &gmesh->filename,
                                             ImGuiInputTextFlags_EnterReturnsTrue);
                            if (ImGui::IsItemActivated()) snapshot_string_ = pre;
                            if (ImGui::IsItemDeactivatedAfterEdit() && snapshot_string_) {
                                std::string new_name = gmesh->filename;
                                gmesh->filename = *snapshot_string_;
                                command_buffer_.add(std::make_shared<UpdateGeometryMeshCommand>(
                                    gmesh, new_name, target, robot_, shader_));
                                snapshot_string_.reset();
                            }
                        }
                        auto regen = [gmesh, target, this]() {
                            Model* mod = target.model();
                            if (!mod) return;
                            const bool has_mat_map = mod->materialCount > 0 &&
                                                     mod->materials != nullptr &&
                                                     mod->materials[0].maps != nullptr;
                            MaterialMap mat_map{};
                            if (has_mat_map) {
                                mat_map = mod->materials[0].maps[MATERIAL_MAP_DIFFUSE];
                            }
                            UnloadModel(*mod);
                            *mod = Model{};
                            if (!gmesh->resolved_path.empty() &&
                                std::filesystem::is_regular_file(gmesh->resolved_path)) {
                                *mod = gmesh->generateGeometry();
                            }
                            if (target.is_visual && mod->materialCount > 0 &&
                                mod->materials != nullptr) {
                                mod->materials[0].shader = shader_;
                                if (has_mat_map && mod->materials[0].maps != nullptr) {
                                    mod->materials[0].maps[MATERIAL_MAP_DIFFUSE] = mat_map;
                                }
                            }
                            if (target.is_visual && robot_) {
                                robot_->updateMaterial(target.link);
                            }
                            if (robot_) {
                                robot_->forwardKinematics();
                            }
                        };
                        inputFloat3UndoableWithResolver(
                            "Scale", gmesh->scale, [gmesh]() { return &gmesh->scale; }, "%.3f",
                            regen);
                    }
                    break;
                default:
                    LOG_F(ERROR, "Invalid geometry type");
            }
        } else {
            if (ImGui::Button("Create geometry")) {
                command_buffer_.add(std::make_shared<ChangeGeometryCommand>(
                    nullptr, std::make_shared<urdf::Box>(), target, robot_, shader_));
            }
        }
        ImGui::TreePop();
    }
}

void App::inputFloatUndoable(const char* label, float& value, float step, float step_fast,
                             const char* fmt, std::function<void()> post_action) {
    float pre = value;
    ImGui::InputFloat(label, &value, step, step_fast, fmt);
    if (ImGui::IsItemActivated()) snapshot_float_ = pre;
    if (ImGui::IsItemDeactivatedAfterEdit() && snapshot_float_) {
        command_buffer_.add(std::make_shared<UpdatePropertyCommand<float>>(value, *snapshot_float_,
                                                                           value, post_action));
        snapshot_float_.reset();
    }
}

void App::inputFloat3Undoable(const char* label, Vector3& vec, const char* fmt,
                              std::function<void()> post_action) {
    inputFloat3UndoableWithResolver(
        label, vec, [&vec]() { return &vec; }, fmt, std::move(post_action));
}

void App::inputFloat3UndoableWithResolver(const char* label, Vector3& vec,
                                          std::function<Vector3*()> resolver, const char* fmt,
                                          std::function<void()> post_action) {
    Vector3 pre = vec;
    ImGui::InputFloat3(label, &vec.x, fmt);
    if (ImGui::IsItemActivated()) snapshot_vec3_ = pre;
    if (ImGui::IsItemDeactivatedAfterEdit() && snapshot_vec3_) {
        command_buffer_.add(std::make_shared<UpdatePropertyCommand<Vector3>>(
            std::move(resolver), *snapshot_vec3_, vec, std::move(post_action)));
        snapshot_vec3_.reset();
    }
}

void App::inputTextUndoable(const char* label, std::string& str,
                            std::function<void()> post_action) {
    inputTextUndoableWithResolver(label, str, [&str]() { return &str; }, std::move(post_action));
}

void App::inputTextUndoableWithResolver(const char* label, std::string& str,
                                        std::function<std::string*()> resolver,
                                        std::function<void()> post_action) {
    std::string pre = str;
    ImGui::InputText(label, &str);
    if (ImGui::IsItemActivated()) snapshot_string_ = pre;
    if (ImGui::IsItemDeactivatedAfterEdit() && snapshot_string_) {
        command_buffer_.add(std::make_shared<UpdatePropertyCommand<std::string>>(
            std::move(resolver), *snapshot_string_, str, std::move(post_action)));
        snapshot_string_.reset();
    }
}

void App::inputColorEdit4Undoable(const char* label, Vector4& color,
                                  std::function<void()> post_action) {
    inputColorEdit4UndoableWithResolver(
        label, color, [&color]() { return &color; }, std::move(post_action));
}

void App::inputColorEdit4UndoableWithResolver(const char* label, Vector4& color,
                                              std::function<Vector4*()> resolver,
                                              std::function<void()> post_action) {
    const Vector4 pre = color;
    float c[4] = {color.x, color.y, color.z, color.w};
    if (ImGui::ColorEdit4(label, c, ImGuiColorEditFlags_Float)) {
        color = Vector4{c[0], c[1], c[2], c[3]};
        if (post_action) post_action();
    }
    if (ImGui::IsItemActivated()) snapshot_vec4_ = pre;
    if (ImGui::IsItemDeactivatedAfterEdit() && snapshot_vec4_) {
        command_buffer_.add(std::make_shared<UpdatePropertyCommand<Vector4>>(
            std::move(resolver), *snapshot_vec4_, color, std::move(post_action)));
        snapshot_vec4_.reset();
    }
}

void App::updateLinksUsingMaterial(const std::string& material_name) {
    robot_->forEveryLink([&](const urdf::LinkNodePtr& link) {
        for (const auto& vis : link->link.visual) {
            if (vis.material_name && *vis.material_name == material_name) {
                robot_->updateMaterial(link);
                break;
            }
        }
    });
}

std::function<void()> App::materialUpdateAction(const std::string& material_name) {
    return [this, material_name]() { updateLinksUsingMaterial(material_name); };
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

void App::drawMaterialEditor() {
    if (!robot_) return;

    if (!ImGui::CollapsingHeader("Materials", ImGuiTreeNodeFlags_DefaultOpen)) return;

    auto& materials = robot_->getMutableMaterials();

    if (ImGui::Button("+ New Material")) {
        int idx = 0;
        std::string name;
        do {
            name = fmt::format("Material_{}", idx++);
        } while (materials.count(name) > 0);
        urdf::Material mat;
        mat.name = name;
        mat.rgba = Vector4{0.5f, 0.5f, 0.5f, 1.0f};
        command_buffer_.add(std::make_shared<AddMaterialCommand>(robot_, mat));
    }
    if (!material_rename_error_.empty()) {
        ImGui::TextColored(ImVec4(1.0F, 0.3F, 0.3F, 1.0F), "%s", material_rename_error_.c_str());
    }

    ImGui::Separator();

    if (!ImGui::BeginChild("MaterialsList", ImVec2(0, 0), false)) {
        ImGui::EndChild();
        return;
    }

    // Snapshot keys to iterate safely (commands may modify the map)
    std::vector<std::string> keys;
    keys.reserve(materials.size());
    for (const auto& [k, _] : materials) keys.push_back(k);

    for (const auto& key : keys) {
        auto it = materials.find(key);
        if (it == materials.end()) continue;
        urdf::Material& mat = it->second;

        ImGui::PushID(key.c_str());

        bool want_delete = false;
        bool header_open = ImGui::CollapsingHeader("##mat", ImGuiTreeNodeFlags_AllowOverlap);

        ImGui::SameLine();
        ImGui::Text("%s", key.c_str());

        const float del_w =
            ImGui::CalcTextSize("Delete").x + ImGui::GetStyle().FramePadding.x * 2.0F;
        const float target_x =
            std::max(ImGui::GetCursorPosX(), ImGui::GetWindowContentRegionMax().x - del_w);
        ImGui::SameLine(target_x);
        if (ImGui::SmallButton("Delete")) {
            want_delete = true;
        }

        if (header_open) {
            // --- Name (rename)
            static char name_buf[256];
            strncpy(name_buf, mat.name.c_str(), sizeof(name_buf) - 1);
            name_buf[sizeof(name_buf) - 1] = '\0';
            if (ImGui::InputText("Name", name_buf, sizeof(name_buf),
                                 ImGuiInputTextFlags_EnterReturnsTrue)) {
                std::string new_name(name_buf);
                if (new_name.empty()) {
                    material_rename_error_ = "Material name cannot be empty.";
                } else if (new_name != mat.name) {
                    if (materials.count(new_name) > 0) {
                        material_rename_error_ =
                            fmt::format("Material '{}' already exists.", new_name);
                    } else {
                        material_rename_error_.clear();
                        command_buffer_.add(
                            std::make_shared<RenameMaterialCommand>(robot_, mat.name, new_name));
                    }
                } else {
                    material_rename_error_.clear();
                }
            }

            // --- Color
            auto update_action = materialUpdateAction(key);
            auto rgba_val_resolver = [robot = robot_, key]() -> Vector4* {
                if (!robot) return nullptr;
                auto& mats = robot->getMutableMaterials();
                auto mat_it = mats.find(key);
                if (mat_it == mats.end() || !mat_it->second.rgba) return nullptr;
                return &*mat_it->second.rgba;
            };
            auto rgba_opt_resolver = [robot = robot_, key]() -> std::optional<Vector4>* {
                if (!robot) return nullptr;
                auto& mats = robot->getMutableMaterials();
                auto mat_it = mats.find(key);
                return mat_it != mats.end() ? &mat_it->second.rgba : nullptr;
            };
            if (mat.rgba) {
                inputColorEdit4UndoableWithResolver("Color", *mat.rgba, rgba_val_resolver,
                                                    update_action);

                if (ImGui::Button("Remove Color")) {
                    auto old_rgba = mat.rgba;
                    mat.rgba = std::nullopt;
                    command_buffer_.add(
                        std::make_shared<UpdatePropertyCommand<std::optional<Vector4>>>(
                            rgba_opt_resolver, old_rgba, std::nullopt, update_action));
                }
            } else {
                if (ImGui::Button("Add Color")) {
                    mat.rgba = Vector4{0.5f, 0.5f, 0.5f, 1.0f};
                    command_buffer_.add(
                        std::make_shared<UpdatePropertyCommand<std::optional<Vector4>>>(
                            rgba_opt_resolver, std::nullopt, mat.rgba, update_action));
                }
            }

            // --- Texture
            auto openTextureDialog = [&]() -> std::optional<std::string> {
                NFD::UniquePath out_path;
                nfdfilteritem_t filter_item[1] = {{"Image", "png,jpg,jpeg,bmp,tga"}};
                nfdresult_t result = NFD::OpenDialog(out_path, filter_item, 1);
                if (result == NFD_OKAY) return std::string(out_path.get());
                return std::nullopt;
            };

            auto tex_action = [this, key]() {
                if (!robot_) return;
                robot_->reloadTexture(key);
                updateLinksUsingMaterial(key);
            };
            auto tex_opt_resolver = [robot = robot_, key]() -> std::optional<std::string>* {
                if (!robot) return nullptr;
                auto& mats = robot->getMutableMaterials();
                auto mat_it = mats.find(key);
                return mat_it != mats.end() ? &mat_it->second.texture_file : nullptr;
            };

            if (mat.texture_file) {
                ImGui::Text("Texture: %s", mat.texture_file->c_str());
                ImGui::SameLine();
                if (ImGui::SmallButton("...##tex")) {
                    if (auto path = openTextureDialog()) {
                        auto old_tex = mat.texture_file;
                        mat.texture_file = *path;
                        tex_action();
                        command_buffer_.add(
                            std::make_shared<UpdatePropertyCommand<std::optional<std::string>>>(
                                tex_opt_resolver, old_tex, mat.texture_file, tex_action));
                    }
                }
                ImGui::SameLine();
                if (ImGui::SmallButton("x##tex")) {
                    auto old_tex = mat.texture_file;
                    mat.texture_file = std::nullopt;
                    tex_action();
                    command_buffer_.add(
                        std::make_shared<UpdatePropertyCommand<std::optional<std::string>>>(
                            tex_opt_resolver, old_tex, std::nullopt, tex_action));
                }
            } else {
                if (ImGui::Button("Add Texture")) {
                    if (auto path = openTextureDialog()) {
                        mat.texture_file = *path;
                        tex_action();
                        command_buffer_.add(
                            std::make_shared<UpdatePropertyCommand<std::optional<std::string>>>(
                                tex_opt_resolver, std::nullopt, mat.texture_file, tex_action));
                    }
                }
            }

            // --- Used by
            std::vector<std::string> used_by;
            robot_->forEveryLink([&](const urdf::LinkNodePtr& link) {
                for (const auto& vis : link->link.visual) {
                    if (vis.material_name && *vis.material_name == key) {
                        used_by.push_back(link->link.name);
                        break;
                    }
                }
            });
            if (!used_by.empty()) {
                std::string usage = "Used by: ";
                for (size_t i = 0; i < used_by.size(); ++i) {
                    if (i > 0) usage += ", ";
                    usage += used_by[i];
                }
                ImGui::TextWrapped("%s", usage.c_str());
            }
        }

        if (want_delete) {
            command_buffer_.add(std::make_shared<DeleteMaterialCommand>(robot_, key));
        }

        ImGui::PopID();
    }
    ImGui::EndChild();
}

void App::cleanup() {
    if (scene_texture_.id != 0) {
        rlUnloadTexture(scene_texture_.texture.id);
        rlUnloadFramebuffer(scene_texture_.id);
    }
    if (depth_stencil_rbo_ != 0) {
        glDeleteRenderbuffers(1, &depth_stencil_rbo_);
    }
    UnloadShader(shader_);
    UnloadShader(outline_shader_);
    rgizmo_unload();
    rlImGuiShutdown();
    CloseWindow();
}
