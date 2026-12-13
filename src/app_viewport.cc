#include <app.h>
#include <editor_utils.h>
#include <glad.h>
#include <imgui.h>
#include <raygizmo.h>
#include <raymath.h>
#include <rcamera.h>
#include <rlImGui.h>
#include <rlgl.h>
#include <robot.h>

#include <algorithm>
#include <cmath>

namespace {

// Camera control speeds
constexpr float kCameraRotSpeed = 0.003F;
constexpr float kCameraMoveSpeed = 0.01F;
constexpr float kCameraZoomSpeed = 1.0F;
constexpr float kPinchZoomSensitivity = 1.5F;
constexpr float kCameraPerspFov = 45.0F;
constexpr float kMinPerspDistance = 0.15F;
constexpr float kMaxPerspDistance = 200.0F;
constexpr float kMinOrthoSize = 0.1F;
constexpr float kMaxOrthoSize = 100.0F;
const Vector3 kDefaultCameraPosition = {0.0F, 1.5F, 2.5F};
const Vector3 kDefaultCameraTarget = {0.0F, 0.0F, 0.0F};
const Vector3 kDefaultCameraUp = {0.0F, 0.0F, 1.0F};

// Grid
constexpr int kGridSlices = 10;
constexpr float kGridSpacing = 1.0F;
constexpr float kGridAxisColor = 0.5F;
constexpr float kGridLineColor = 0.75F;
constexpr float kWorldAxesLength = 0.5F;

// Selection outline
constexpr float kOutlineWidthPx = 5.0F;
constexpr float kOutlineColor[4] = {1.0F, 0.65F, 0.0F, 1.0F};

// Joint axis & inspection overlays
constexpr float kAxisLength = 0.3F;
constexpr float kAxisTipLength = 0.04F;
constexpr float kAxisTipRadius = 0.015F;
constexpr float kAxisSphereRadius = 0.015F;
constexpr float kLinkFrameLength = 0.15F;
constexpr float kLinkComRadius = 0.025F;
constexpr float kTotalComRadius = 0.04F;
const Vector3 kUrdfDefaultAxis = {1.0F, 0.0F, 0.0F};

// Gizmo snapping increments (hold Ctrl or toggle View -> Gizmo Snap)
constexpr float kGizmoSnapTranslation = 0.05F;
constexpr float kGizmoSnapRotationRad = 15.0F * DEG2RAD;

// Draws a Z-up ground reference grid on the XY plane centered at the origin.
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

// Draws RGB world coordinate axes of the given length from the origin (+X red, +Y green, +Z blue).
void drawWorldAxes(float length) {
    DrawLine3D(Vector3Zero(), {length, 0.0F, 0.0F}, RED);
    DrawLine3D(Vector3Zero(), {0.0F, length, 0.0F}, GREEN);
    DrawLine3D(Vector3Zero(), {0.0F, 0.0F, length}, BLUE);
}

// Pans the camera right and up in the camera's screen plane, keeping the target in sync.
void cameraPan(Camera3D* camera, float dx, float dy) {
    const Vector3 right = GetCameraRight(camera);
    const Vector3 up = Vector3Normalize(
        Vector3CrossProduct(Vector3Subtract(camera->position, camera->target), right));
    const Vector3 delta = Vector3Add(Vector3Scale(right, dx), Vector3Scale(up, dy));
    camera->position = Vector3Add(camera->position, delta);
    camera->target = Vector3Add(camera->target, delta);
}

// Orbits the camera around its target by yaw and pitch deltas in radians.
void cameraOrbit(Camera3D* camera, float dx, float dy) {
    CameraYaw(camera, dx, true);
    CameraPitch(camera, dy, true, true, false);
}

// Keeps orthographic camera_.position far enough from target to avoid near-plane clipping.
void syncOrthoStandoff(Camera3D* camera) {
    if (camera->projection != CAMERA_ORTHOGRAPHIC) return;
    const Vector3 offset = Vector3Subtract(camera->position, camera->target);
    const Vector3 dir =
        (Vector3Length(offset) > 1e-4F)
            ? Vector3Normalize(offset)
            : Vector3Normalize(Vector3Subtract(kDefaultCameraPosition, kDefaultCameraTarget));
    const float standoff = std::clamp(camera->fovy * 2.0F, 50.0F, 400.0F);
    camera->position = Vector3Add(camera->target, Vector3Scale(dir, standoff));
}

// RAII guard for depth-test-disabled viewport overlays.
struct ScopedNoDepthTest {
    ScopedNoDepthTest() {
        rlDrawRenderBatchActive();
        rlDisableDepthTest();
    }
    ~ScopedNoDepthTest() {
        rlDrawRenderBatchActive();
        rlEnableDepthTest();
    }
    ScopedNoDepthTest(const ScopedNoDepthTest&) = delete;
    ScopedNoDepthTest& operator=(const ScopedNoDepthTest&) = delete;
};

// Draws model solid, temporarily flipping backface culling when its transform has negative det.
void drawModelWithCull(const Model& model, Color tint) {
    if (model.meshCount <= 0) return;
    const bool flipped = MatrixDeterminant(model.transform) < 0.0F;
    if (flipped) {
        rlDrawRenderBatchActive();
        rlSetCullFace(RL_CULL_FACE_FRONT);
    }
    DrawModel(model, Vector3Zero(), 1.0F, tint);
    if (flipped) {
        rlDrawRenderBatchActive();
        rlSetCullFace(RL_CULL_FACE_BACK);
    }
}

// Computes the center of the combined local bounding box across all meshes in model.
Vector3 getModelBoundingBoxCenter(const Model& model) {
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

}  // namespace

void App::updateCamera(const PlatformGestureDelta& gestures) {
    Camera3D* camera = &camera_;
    const bool is_mmb_down = IsMouseButtonDown(MOUSE_BUTTON_MIDDLE);
    const bool is_shift_down = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
    const float pan_scale =
        (camera->projection == CAMERA_ORTHOGRAPHIC) ? (camera->fovy * 0.25F) : 1.0F;

    if (!is_mmb_down) {
        camera_mmb_dragging_ = false;
    } else if (viewport_hovered_ && IsMouseButtonPressed(MOUSE_BUTTON_MIDDLE)) {
        camera_mmb_dragging_ = true;
    }

    // MMB controls (keep active once started even if cursor crosses the viewport HUD)
    if (camera_mmb_dragging_) {
        Vector2 mouse_delta = GetMouseDelta();
        if (mouse_delta.x != 0.0F || mouse_delta.y != 0.0F) {
            if (is_shift_down) {
                cameraPan(camera, -kCameraMoveSpeed * pan_scale * mouse_delta.x,
                          -kCameraMoveSpeed * pan_scale * mouse_delta.y);
            } else {
                cameraOrbit(camera, -kCameraRotSpeed * mouse_delta.x,
                            -kCameraRotSpeed * mouse_delta.y);
            }
        }
    }

    if (!viewport_hovered_) return;

    // Native trackpad gestures (macOS pinch-to-zoom, two-finger twist, Smart Zoom double-tap).
    if (gestures.pinch_zoom != 0.0F) {
        const float scale = std::exp(-gestures.pinch_zoom * kPinchZoomSensitivity);
        if (camera->projection == CAMERA_ORTHOGRAPHIC) {
            camera->fovy = std::clamp(camera->fovy * scale, kMinOrthoSize, kMaxOrthoSize);
            syncOrthoStandoff(camera);
        } else {
            const Vector3 offset = Vector3Subtract(camera->position, camera->target);
            const float dist = Vector3Length(offset);
            if (dist > 1e-4F) {
                const float new_dist =
                    std::clamp(dist * scale, kMinPerspDistance, kMaxPerspDistance);
                camera->position =
                    Vector3Add(camera->target, Vector3Scale(Vector3Normalize(offset), new_dist));
            }
        }
    }
    if (gestures.twist_deg != 0.0F) {
        CameraYaw(camera, -gestures.twist_deg * DEG2RAD, true);
    }
    if (gestures.smart_zoom != 0) {
        if (selected_node_) {
            focusSelected();
        } else {
            resetCamera();
        }
    }

    // Scroll-based controls (trackpad + mouse wheel)
    Vector2 wheel = Vector2Scale(GetMouseWheelMoveV(), 3.0F);
    if (wheel.x != 0.0F || wheel.y != 0.0F) {
        const bool is_zoom_mod = IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL) ||
                                 IsKeyDown(KEY_LEFT_SUPER) || IsKeyDown(KEY_RIGHT_SUPER);
        if (is_zoom_mod) {
            if (camera->projection == CAMERA_ORTHOGRAPHIC) {
                const float zoom_factor = std::pow(1.06F, -wheel.y);
                camera->fovy = std::clamp(camera->fovy * zoom_factor, kMinOrthoSize, kMaxOrthoSize);
                syncOrthoStandoff(camera);
            } else {
                CameraMoveToTarget(camera, -wheel.y * kCameraZoomSpeed);
            }
        } else if (is_shift_down) {
            cameraPan(camera, -wheel.x * kCameraMoveSpeed * pan_scale,
                      wheel.y * kCameraMoveSpeed * pan_scale);
        } else {
            cameraOrbit(camera, -wheel.x * kCameraRotSpeed, -wheel.y * kCameraRotSpeed);
        }
    }
}

void App::resetCamera() {
    camera_.position = kDefaultCameraPosition;
    camera_.target = kDefaultCameraTarget;
    camera_.up = kDefaultCameraUp;
    camera_.fovy = kCameraPerspFov;
    camera_.projection = CAMERA_PERSPECTIVE;
}

void App::setCameraPreset(CameraPreset preset) {
    float dist = Vector3Distance(camera_.position, camera_.target);
    if (dist < 0.2F) {
        dist = Vector3Distance(kDefaultCameraPosition, kDefaultCameraTarget);
    }

    // Slight horizontal offset for top/bottom avoids gimbal lock with Z-up while keeping +X right.
    constexpr float kPoleEps = 0.001F;
    Vector3 dir = {0.0F, 1.0F, 0.0F};
    switch (preset) {
        case CameraPreset::kIsometric:
            dir = Vector3Normalize({1.0F, -1.0F, 1.0F});
            break;
        case CameraPreset::kFront:
            dir = {1.0F, 0.0F, 0.0F};
            break;
        case CameraPreset::kBack:
            dir = {-1.0F, 0.0F, 0.0F};
            break;
        case CameraPreset::kRight:
            dir = {0.0F, -1.0F, 0.0F};
            break;
        case CameraPreset::kLeft:
            dir = {0.0F, 1.0F, 0.0F};
            break;
        case CameraPreset::kTop:
            dir = Vector3Normalize({0.0F, -kPoleEps, 1.0F});
            break;
        case CameraPreset::kBottom:
            dir = Vector3Normalize({0.0F, -kPoleEps, -1.0F});
            break;
    }

    camera_.position = Vector3Add(camera_.target, Vector3Scale(dir, dist));
    camera_.up = kDefaultCameraUp;
    syncOrthoStandoff(&camera_);
}

void App::toggleCameraProjection() {
    const float half_fov_tan = std::tan(kCameraPerspFov * DEG2RAD * 0.5F);
    if (camera_.projection == CAMERA_PERSPECTIVE) {
        const float dist = std::max(Vector3Distance(camera_.position, camera_.target), 0.1F);
        camera_.fovy = std::clamp(2.0F * dist * half_fov_tan, kMinOrthoSize, kMaxOrthoSize);
        camera_.projection = CAMERA_ORTHOGRAPHIC;
        syncOrthoStandoff(&camera_);
    } else {
        Vector3 offset = Vector3Subtract(camera_.position, camera_.target);
        Vector3 dir =
            (Vector3Length(offset) > 1e-4F)
                ? Vector3Normalize(offset)
                : Vector3Normalize(Vector3Subtract(kDefaultCameraPosition, kDefaultCameraTarget));
        const float max_persp_dist = kMaxOrthoSize / (2.0F * half_fov_tan);
        const float dist = std::clamp(camera_.fovy / (2.0F * half_fov_tan), 0.2F, max_persp_dist);
        camera_.position = Vector3Add(camera_.target, Vector3Scale(dir, dist));
        camera_.fovy = kCameraPerspFov;
        camera_.projection = CAMERA_PERSPECTIVE;
    }
}

void App::focusSelected() {
    if (!selected_node_) return;
    Vector3 target = Vector3Zero();
    if (auto link = std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_)) {
        if (const urdf::Origin* link_origin = selected_origin_ref_.resolve(link)) {
            Matrix w_t_o = MatrixMultiply(link_origin->toMatrix(), link->w_T_l);
            target = urdf::PosFromMatrix(w_t_o);
        } else {
            target = urdf::PosFromMatrix(link->w_T_l);
        }
    } else if (auto joint = std::dynamic_pointer_cast<urdf::JointNode>(selected_node_)) {
        if (auto parent_link = joint->parent.lock()) {
            const auto& joint_origin = joint->joint.origin;
            Matrix p_t_j = joint_origin ? joint_origin->toMatrix() : MatrixIdentity();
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

    // Compact camera projection & preset HUD in the top-right corner of the viewport.
    bool hud_interacted = false;
    {
        struct PresetButton {
            const char* label;
            CameraPreset preset;
        };
        static constexpr PresetButton kPresetButtons[] = {
            {"Iso", CameraPreset::kIsometric},
            {"Front", CameraPreset::kFront},
            {"Right", CameraPreset::kRight},
            {"Top", CameraPreset::kTop},
        };

        const bool is_ortho = (camera_.projection == CAMERA_ORTHOGRAPHIC);
        constexpr float kHudMargin = 8.0F;
        constexpr float kBtnSpacing = 4.0F;
        const ImVec2 pad = ImGui::GetStyle().FramePadding;
        auto btnWidth = [&](const char* label) {
            return ImGui::CalcTextSize(label).x + pad.x * 2.0F;
        };
        // Fixed projection button width prevents the HUD from shifting when toggled.
        const float proj_w = std::max(btnWidth("Persp"), btnWidth("Ortho"));
        float total_w = proj_w;
        for (const auto& b : kPresetButtons) {
            total_w += kBtnSpacing + btnWidth(b.label);
        }
        const float hud_h = ImGui::GetTextLineHeight() + pad.y * 2.0F;
        const float local_x = std::max(kHudMargin, vp.width - total_w - kHudMargin);
        viewport_hud_rect_ = {vp.x + local_x, vp.y + kHudMargin, total_w, hud_h};

        ImGui::SetCursorPos(ImVec2(local_x, kHudMargin));
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(kBtnSpacing, kBtnSpacing));
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.14F, 0.14F, 0.16F, 0.72F));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.26F, 0.36F, 0.52F, 0.88F));
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.20F, 0.45F, 0.72F, 0.95F));

        if (ImGui::Button(is_ortho ? "Ortho###CamProj" : "Persp###CamProj",
                          ImVec2(proj_w, hud_h))) {
            toggleCameraProjection();
        }
        hud_interacted |= ImGui::IsItemHovered() || ImGui::IsItemActive();

        for (const auto& b : kPresetButtons) {
            ImGui::SameLine();
            if (ImGui::Button(b.label, ImVec2(0.0F, hud_h))) {
                setCameraPreset(b.preset);
            }
            hud_interacted |= ImGui::IsItemHovered() || ImGui::IsItemActive();
        }

        ImGui::PopStyleColor(3);
        ImGui::PopStyleVar();

        const ImVec2 hud_min(viewport_hud_rect_.x, viewport_hud_rect_.y);
        const ImVec2 hud_max(viewport_hud_rect_.x + viewport_hud_rect_.width,
                             viewport_hud_rect_.y + viewport_hud_rect_.height);
        hud_interacted |= ImGui::IsMouseHoveringRect(hud_min, hud_max, false);
    }

    viewport_hovered_ = ImGui::IsWindowHovered() && !hud_interacted;

    ImGui::End();
    ImGui::PopStyleVar();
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
        drawModelWithCull(vm, WHITE);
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

        drawModelWithCull(vm, WHITE);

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
    const auto& joint_origin = joint->joint.origin;
    Matrix p_t_j = joint_origin ? joint_origin->toMatrix() : MatrixIdentity();
    Matrix w_t_j = MatrixMultiply(p_t_j, w_t_p);

    Vector3 origin = urdf::PosFromMatrix(w_t_j);

    // Rotate local axis into world space (strip translation to get rotation only)
    const auto& joint_axis = joint->joint.axis;
    Vector3 local_axis = joint_axis ? joint_axis->xyz : kUrdfDefaultAxis;
    Matrix w_rot_j = w_t_j;
    w_rot_j.m12 = 0.0F;
    w_rot_j.m13 = 0.0F;
    w_rot_j.m14 = 0.0F;
    Vector3 world_axis = Vector3Normalize(Vector3Transform(local_axis, w_rot_j));

    // Draw on top of everything (like gizmos)
    ScopedNoDepthTest no_depth;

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
            if (const auto& lim = joint->joint.limit;
                joint->joint.type == urdf::Joint::kRevolute && lim && lim->upper > lim->lower) {
                const float lower = lim->lower;
                const float upper = lim->upper;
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
            if (const auto& lim = joint->joint.limit; lim && lim->upper > lim->lower) {
                lower = lim->lower;
                upper = lim->upper;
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
}

void App::drawLinkFrames() const {
    if (!robot_) return;

    ScopedNoDepthTest no_depth;

    robot_->forEveryLink([](const urdf::LinkNodePtr& link) {
        const Vector3 origin = urdf::PosFromMatrix(link->w_T_l);
        const Vector3 x_end = Vector3Transform({kLinkFrameLength, 0.0F, 0.0F}, link->w_T_l);
        const Vector3 y_end = Vector3Transform({0.0F, kLinkFrameLength, 0.0F}, link->w_T_l);
        const Vector3 z_end = Vector3Transform({0.0F, 0.0F, kLinkFrameLength}, link->w_T_l);
        DrawLine3D(origin, x_end, RED);
        DrawLine3D(origin, y_end, GREEN);
        DrawLine3D(origin, z_end, BLUE);
    });
}

void App::drawInertials() const {
    if (!robot_) return;

    ScopedNoDepthTest no_depth;

    static constexpr int kBoxEdges[12][2] = {
        {0, 1}, {1, 3}, {3, 2}, {2, 0},  // -z face
        {4, 5}, {5, 7}, {7, 6}, {6, 4},  // +z face
        {0, 4}, {1, 5}, {2, 6}, {3, 7},  // vertical edges
    };

    robot_->forEveryLink([](const urdf::LinkNodePtr& link) {
        if (!link->link.inertial) return;
        const urdf::Inertial& in = *link->link.inertial;
        if (!(in.mass > 0.0F) || !std::isfinite(in.mass)) return;
        const Matrix w_t_c = MatrixMultiply(in.origin.toMatrix(), link->w_T_l);
        const Vector3 com = urdf::PosFromMatrix(w_t_c);

        DrawSphere(com, kLinkComRadius, MAGENTA);

        const urdf::PrincipalInertiaBox box = urdf::computeInertiaBox(in.mass, in.inertia);
        if (!box.valid) return;

        const Matrix w_t_box = MatrixMultiply(box.rotation, w_t_c);
        const float hx = box.dimensions.x * 0.5F;
        const float hy = box.dimensions.y * 0.5F;
        const float hz = box.dimensions.z * 0.5F;

        Vector3 corners[8];
        for (int i = 0; i < 8; ++i) {
            const float sx = (i & 1) ? hx : -hx;
            const float sy = (i & 2) ? hy : -hy;
            const float sz = (i & 4) ? hz : -hz;
            corners[i] = Vector3Transform({sx, sy, sz}, w_t_box);
        }
        for (const auto& edge : kBoxEdges) {
            DrawLine3D(corners[edge[0]], corners[edge[1]], SKYBLUE);
        }
    });

    const urdf::Robot::CenterOfMass total_com = robot_->computeCenterOfMass();
    if (total_com.total_mass > 0.0F) {
        DrawSphere(total_com.position, kTotalComRadius, GOLD);
        const Vector3 ground{total_com.position.x, total_com.position.y, 0.0F};
        DrawLine3D(total_com.position, ground, GOLD);
        constexpr float kCrossSize = 0.06F;
        DrawLine3D({ground.x - kCrossSize, ground.y, 0.0F}, {ground.x + kCrossSize, ground.y, 0.0F},
                   GOLD);
        DrawLine3D({ground.x, ground.y - kCrossSize, 0.0F}, {ground.x, ground.y + kCrossSize, 0.0F},
                   GOLD);
    }
}

void App::drawScene(Rectangle viewport) {
    ClearBackground(LIGHTGRAY);
    glClear(GL_STENCIL_BUFFER_BIT);

    // Keep the lighting shader's view position synchronized with the camera.
    float camera_pos[3] = {camera_.position.x, camera_.position.y, camera_.position.z};
    SetShaderValue(shader_, shader_.locs[SHADER_LOC_VECTOR_VIEW], camera_pos, SHADER_UNIFORM_VEC3);

    // Skip the gizmo picking FBO readback unless the cursor is over the viewport (and off the HUD)
    // or a gizmo drag is already active.
    const bool over_hud = CheckCollisionPointRec(GetMousePosition(), viewport_hud_rect_);
    const bool allow_gizmo_update =
        (viewport_hovered_ && !over_hud) || gizmo_.state >= RGIZMO_STATE_ACTIVE;
    if (!allow_gizmo_update) {
        gizmo_.state = RGIZMO_STATE_COLD;
    }

    const auto selected_link = std::dynamic_pointer_cast<urdf::LinkNode>(selected_node_);
    const auto selected_joint = std::dynamic_pointer_cast<urdf::JointNode>(selected_node_);
    std::optional<urdf::Origin>* link_opt_origin =
        selected_link ? selected_origin_ref_.resolveOptional(selected_link) : nullptr;
    urdf::Origin* link_origin =
        selected_link ? selected_origin_ref_.resolve(selected_link) : nullptr;

    // Resolve the single active gizmo target (either a link origin or a joint origin).
    struct GizmoTarget {
        bool valid = false;
        Matrix parent_world = MatrixIdentity();
        urdf::Origin current_origin;
        bool had_origin = false;
        std::function<void(const urdf::Origin&)> write_origin;
        Vector3 worldPos(const urdf::Origin& local) const {
            return urdf::PosFromMatrix(MatrixMultiply(local.toMatrix(), parent_world));
        }
    };
    GizmoTarget gizmo_target;
    if (selected_link && (link_origin != nullptr || link_opt_origin != nullptr)) {
        gizmo_target.valid = true;
        gizmo_target.parent_world = selected_link->w_T_l;
        gizmo_target.had_origin =
            link_opt_origin ? link_opt_origin->has_value() : (link_origin != nullptr);
        gizmo_target.current_origin =
            link_opt_origin ? link_opt_origin->value_or(urdf::Origin{}) : *link_origin;
        gizmo_target.write_origin = [link_opt_origin, link_origin](const urdf::Origin& updated) {
            if (link_opt_origin) {
                *link_opt_origin = updated;
            } else if (link_origin) {
                *link_origin = updated;
            }
        };
    } else if (selected_joint) {
        if (auto parent_link = selected_joint->parent.lock()) {
            gizmo_target.valid = true;
            gizmo_target.parent_world = parent_link->w_T_l;
            gizmo_target.had_origin = selected_joint->joint.origin.has_value();
            gizmo_target.current_origin = selected_joint->joint.origin.value_or(urdf::Origin{});
            gizmo_target.write_origin = [selected_joint](const urdf::Origin& updated) {
                // Lazily create joint <origin> if it was previously omitted.
                selected_joint->joint.origin = updated;
            };
        }
    }

    const bool gizmo_snap =
        bGizmoSnap_ || IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL);
    const urdf::Origin pre_gizmo_origin = gizmo_target.current_origin;

    if (allow_gizmo_update && gizmo_target.valid) {
        // Use the unsnapped world position while dragging so ray/screen projections never skew.
        const Vector3 update_pos = gizmo_unsnapped_origin_
                                       ? gizmo_target.worldPos(*gizmo_unsnapped_origin_)
                                       : gizmo_target.worldPos(gizmo_target.current_origin);
        const bool moved = rgizmo_update(&gizmo_, camera_, update_pos, viewport);
        const bool snap_toggled = (gizmo_.state >= RGIZMO_STATE_ACTIVE) &&
                                  gizmo_unsnapped_origin_.has_value() &&
                                  (gizmo_snap != prev_gizmo_snap_);
        if (moved || snap_toggled) {
            if (!gizmo_unsnapped_origin_) {
                gizmo_unsnapped_origin_ = gizmo_target.current_origin;
            }
            if (moved) {
                Matrix raw_w_t_o =
                    MatrixMultiply(gizmo_unsnapped_origin_->toMatrix(), gizmo_target.parent_world);
                const Vector3 raw_pos = urdf::PosFromMatrix(raw_w_t_o);
                raw_w_t_o = MatrixMultiply(raw_w_t_o, rgizmo_get_transform(gizmo_, raw_pos));
                const Matrix raw_local =
                    MatrixMultiply(raw_w_t_o, MatrixInvert(gizmo_target.parent_world));
                gizmo_unsnapped_origin_ =
                    urdf::Origin(urdf::PosFromMatrix(raw_local), urdf::MatrixToXYZ(raw_local));
            }

            // Snap only the active channel (translation vs rotation) so drags never corrupt the
            // other.
            const bool is_rot = (gizmo_.state == RGIZMO_STATE_ACTIVE_ROT);
            const float pos_step = is_rot ? 0.0F : kGizmoSnapTranslation;
            const float rot_step = is_rot ? kGizmoSnapRotationRad : 0.0F;
            const urdf::Origin updated =
                gizmo_snap ? editor::snapOrigin(*gizmo_unsnapped_origin_, pos_step, rot_step)
                           : *gizmo_unsnapped_origin_;
            gizmo_target.write_origin(updated);
            gizmo_target.current_origin = updated;
            robot_->forwardKinematics();
        }
        // Re-bind scene FBO after rgizmo_update's internal picking pass
        rlEnableFramebuffer(scene_texture_.id);
        rlViewport(0, 0, scene_texture_.texture.width, scene_texture_.texture.height);
    }

    const bool was_active = prev_gizmo_state_ >= RGIZMO_STATE_ACTIVE;
    const bool is_active = gizmo_.state >= RGIZMO_STATE_ACTIVE;

    if (!was_active && is_active && gizmo_target.valid) {
        // Drag just started — snapshot the pre-update origin and a container-safe resolver.
        if (selected_link) {
            const urdf::OriginRef ref = selected_origin_ref_;
            if (link_opt_origin) {
                gizmo_drag_opt_resolver_ = [selected_link, ref]() -> std::optional<urdf::Origin>* {
                    return ref.resolveOptional(selected_link);
                };
                gizmo_drag_resolver_ = nullptr;
                snapshot_gizmo_opt_origin_ = gizmo_target.had_origin
                                                 ? std::optional<urdf::Origin>(pre_gizmo_origin)
                                                 : std::nullopt;
                gizmo_drag_active_ = true;
            } else if (link_origin) {
                gizmo_drag_resolver_ = originResolverForSelection();
                gizmo_drag_opt_resolver_ = nullptr;
                snapshot_gizmo_origin_ = pre_gizmo_origin;
                gizmo_drag_active_ = true;
            }
        } else if (selected_joint) {
            gizmo_drag_opt_resolver_ = [selected_joint]() -> std::optional<urdf::Origin>* {
                return &selected_joint->joint.origin;
            };
            gizmo_drag_resolver_ = nullptr;
            snapshot_gizmo_opt_origin_ = gizmo_target.had_origin
                                             ? std::optional<urdf::Origin>(pre_gizmo_origin)
                                             : std::nullopt;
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
                command_buffer_.add(
                    std::make_shared<UpdatePropertyCommand<std::optional<urdf::Origin>>>(
                        gizmo_drag_opt_resolver_, snapshot_gizmo_opt_origin_, *cur_opt, fk));
            }
        } else if (gizmo_drag_resolver_ && snapshot_gizmo_origin_) {
            if (auto* cur = gizmo_drag_resolver_()) {
                command_buffer_.add(std::make_shared<UpdatePropertyCommand<urdf::Origin>>(
                    gizmo_drag_resolver_, *snapshot_gizmo_origin_, *cur, fk));
            }
        }
        gizmo_drag_resolver_ = nullptr;
        gizmo_drag_opt_resolver_ = nullptr;
        snapshot_gizmo_origin_.reset();
        snapshot_gizmo_opt_origin_.reset();
        gizmo_drag_active_ = false;
    }

    if (!is_active) {
        gizmo_unsnapped_origin_.reset();
    }

    prev_gizmo_state_ = gizmo_.state;
    prev_gizmo_snap_ = gizmo_snap;

    BeginMode3D(camera_);

    if (bShowGrid_) {
        drawGridZUp(kGridSlices, kGridSpacing);
        drawWorldAxes(kWorldAxesLength);
    }

    if (robot_) {
        const auto hovered_node = std::dynamic_pointer_cast<urdf::LinkNode>(hovered_node_);
        urdf::Robot::DrawOptions draw_opts;
        draw_opts.show_visuals = bShowVisuals_;
        draw_opts.xray_visuals = bXRayVisuals_;
        draw_opts.show_collisions = bShowCollisions_;
        draw_opts.colliding_links = bCheckSelfCollisions_ ? &colliding_links_ : nullptr;
        robot_->draw(hovered_node, selected_link, draw_opts);
    }

    if (selected_link && bShowVisuals_) {
        drawSelectionOutline(selected_link, viewport);
    }

    if (bShowLinkFrames_) {
        drawLinkFrames();
    }

    if (bShowInertials_) {
        drawInertials();
    }

    if (selected_joint) {
        drawJointAxis(selected_joint);
    }

    if (gizmo_target.valid) {
        rgizmo_draw(gizmo_, camera_, gizmo_target.worldPos(gizmo_target.current_origin), viewport);
    }

    EndMode3D();
}

void App::unloadSceneTexture() {
    if (scene_texture_.id != 0) {
        rlUnloadTexture(scene_texture_.texture.id);
        rlUnloadFramebuffer(scene_texture_.id);
    }
    if (depth_stencil_rbo_ != 0) {
        glDeleteRenderbuffers(1, &depth_stencil_rbo_);
    }
    scene_texture_ = {};
    depth_stencil_rbo_ = 0;
}

void App::recreateSceneTexture(int width, int height) {
    unloadSceneTexture();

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
