#include <agent_protocol.h>
#include <app.h>
#include <editor_utils.h>
#include <fmt/format.h>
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
#include <cstdint>

namespace {

// Camera interaction sensitivities, projection bounds (meters/degrees), and default Z-up pose.
constexpr float kCameraRotSpeed = 0.003F;      // Orbit speed in radians per pixel.
constexpr float kCameraMoveSpeed = 0.01F;      // Pan speed in meters per pixel.
constexpr float kCameraZoomSpeed = 1.0F;       // Perspective dolly multiplier per wheel unit.
constexpr float kPinchZoomSensitivity = 1.5F;  // Exponential gain for trackpad pinch zoom.
constexpr float kCameraPerspFov = 45.0F;       // Perspective vertical FOV in degrees.
constexpr float kMinPerspDistance = 0.15F;     // Minimum perspective orbit radius in meters.
constexpr float kMaxPerspDistance = 200.0F;    // Maximum perspective orbit radius in meters.
constexpr float kMinOrthoSize = 0.1F;          // Minimum orthographic frustum height in meters.
constexpr float kMaxOrthoSize = 100.0F;        // Maximum orthographic frustum height in meters.
const Vector3 kDefaultCameraPosition = {0.0F, 1.5F, 2.5F};
const Vector3 kDefaultCameraTarget = {0.0F, 0.0F, 0.0F};
const Vector3 kDefaultCameraUp = {0.0F, 0.0F, 1.0F};

// Selection outline thickness (pixels) and RGBA highlight color.
constexpr float kOutlineWidthPx = 5.0F;
constexpr float kOutlineColor[4] = {1.0F, 0.65F, 0.0F, 1.0F};

// Joint axis overlay dimensions (meters) and URDF specification default axis (+X).
constexpr float kAxisLength = 0.3F;
constexpr float kAxisTipLength = 0.04F;
constexpr float kAxisTipRadius = 0.015F;
constexpr float kAxisSphereRadius = 0.015F;
const Vector3 kUrdfDefaultAxis = {1.0F, 0.0F, 0.0F};

// Gizmo snapping increments in meters and radians (hold Ctrl or toggle View -> Gizmo Snap).
constexpr float kGizmoSnapTranslation = 0.05F;
constexpr float kGizmoSnapRotationRad = 15.0F * DEG2RAD;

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

// Reframes camera onto target while preserving its current viewing direction, scaling distance
// or orthographic height to fit desired_radius across both viewport axes when available.
void applyCameraFocus(Camera3D& camera, Vector3 target, std::optional<float> desired_radius,
                      float aspect, float ortho_radius_scale, float persp_padding) {
    const Vector3 offset = Vector3Subtract(camera.position, camera.target);
    const float current_dist = Vector3Length(offset);
    const Vector3 dir =
        (current_dist > 1e-4F)
            ? Vector3Scale(offset, 1.0F / current_dist)
            : Vector3Normalize(Vector3Subtract(kDefaultCameraPosition, kDefaultCameraTarget));
    const float safe_aspect = std::max(aspect, 0.1F);

    camera.target = target;
    if (desired_radius && std::isfinite(*desired_radius) && *desired_radius > 1e-4F) {
        const float r = *desired_radius;
        if (camera.projection == CAMERA_ORTHOGRAPHIC) {
            const float needed_h =
                std::max(r * ortho_radius_scale, (r * ortho_radius_scale) / safe_aspect);
            camera.fovy = std::clamp(needed_h, kMinOrthoSize, kMaxOrthoSize);
            camera.position = Vector3Add(target, Vector3Scale(dir, std::max(current_dist, 1.0F)));
            syncOrthoStandoff(&camera);
        } else {
            const float tan_v = std::tan(kCameraPerspFov * DEG2RAD * 0.5F);
            const float tan_h = tan_v * safe_aspect;
            const float sin_v = tan_v / std::sqrt(1.0F + tan_v * tan_v);
            const float sin_h = tan_h / std::sqrt(1.0F + tan_h * tan_h);
            const float sin_eff = std::min(sin_v, sin_h);
            const float needed_d = (r / sin_eff) * persp_padding;
            const float dist = std::clamp(needed_d, kMinPerspDistance * 2.0F, kMaxPerspDistance);
            camera.position = Vector3Add(target, Vector3Scale(dir, dist));
        }
        return;
    }

    const float dist = (current_dist < 0.1F)
                           ? Vector3Distance(kDefaultCameraPosition, kDefaultCameraTarget)
                           : current_dist;
    camera.position = Vector3Add(target, Vector3Scale(dir, dist));
    syncOrthoStandoff(&camera);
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
    focused_node_.reset();
}

void App::setCameraPreset(CameraPreset preset) {
    float dist = Vector3Distance(camera_.position, camera_.target);
    if (dist < 0.2F) {
        dist = Vector3Distance(kDefaultCameraPosition, kDefaultCameraTarget);
    }

    const Vector3 dir = render::cameraPresetDirection(preset);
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

bool App::isFocusedOnNonRoot() const {
    if (!robot_ || !focused_node_) return false;
    const urdf::LinkNodePtr root = robot_->getRoot();
    return !root || focused_node_.get() != root.get();
}

void App::focusNode(const urdf::TreeNodePtr& node, bool use_sub_origin) {
    if (!node || !robot_) return;

    const urdf::LinkNodePtr root = robot_->getRoot();
    if (root && node.get() == root.get() && !use_sub_origin) {
        focusRoot();
        return;
    }

    Vector3 target = Vector3Zero();
    std::optional<float> desired_radius;
    if (auto link = std::dynamic_pointer_cast<urdf::LinkNode>(node)) {
        const urdf::Origin* sub_origin = (use_sub_origin && node == selected_node_)
                                             ? selected_origin_ref_.resolve(link)
                                             : nullptr;
        if (sub_origin) {
            target = urdf::PosFromMatrix(MatrixMultiply(sub_origin->toMatrix(), link->w_T_l));
        } else {
            if (root && link.get() == root.get()) {
                focusRoot();
                return;
            }
            const auto bounds = ops::computeBounds(*robot_, link->link.name);
            if (bounds.ok && bounds.value && bounds.value->valid) {
                target = bounds.value->center;
                desired_radius = 0.5F * Vector3Length(bounds.value->size);
            } else {
                target = urdf::PosFromMatrix(link->w_T_l);
            }
        }
    } else if (auto joint = std::dynamic_pointer_cast<urdf::JointNode>(node)) {
        if (auto parent_link = joint->parent.lock()) {
            const auto& joint_origin = joint->joint.origin;
            const Matrix p_t_j = joint_origin ? joint_origin->toMatrix() : MatrixIdentity();
            target = urdf::PosFromMatrix(MatrixMultiply(p_t_j, parent_link->w_T_l));
        }
        if (joint->child) {
            const auto child_bounds = ops::computeBounds(*robot_, joint->child->link.name);
            if (child_bounds.ok && child_bounds.value && child_bounds.value->valid) {
                const float r_to_center = Vector3Distance(target, child_bounds.value->center);
                desired_radius =
                    std::max(0.15F, r_to_center + 0.5F * Vector3Length(child_bounds.value->size));
            }
        }
    }

    const Rectangle vp = getViewportRect();
    const float aspect = std::max(vp.width, 1.0F) / std::max(vp.height, 1.0F);
    applyCameraFocus(camera_, target, desired_radius, aspect, /*ortho_radius_scale=*/2.6F,
                     /*persp_padding=*/1.35F);
    focused_node_ = node;
}

void App::focusSelected() {
    if (!selected_node_) return;
    focusNode(selected_node_, /*use_sub_origin=*/true);
}

void App::focusRoot() {
    focused_node_.reset();
    if (!robot_) {
        resetCamera();
        return;
    }

    Vector3 target = Vector3Zero();
    std::optional<float> desired_radius;
    const auto bounds = ops::computeBounds(*robot_);
    if (bounds.ok && bounds.value && bounds.value->valid) {
        target = bounds.value->center;
        desired_radius = 0.5F * Vector3Length(bounds.value->size);
    } else if (const urdf::LinkNodePtr root = robot_->getRoot()) {
        target = urdf::PosFromMatrix(root->w_T_l);
    }

    const Rectangle vp = getViewportRect();
    const float aspect = std::max(vp.width, 1.0F) / std::max(vp.height, 1.0F);
    applyCameraFocus(camera_, target, desired_radius, aspect, /*ortho_radius_scale=*/2.4F,
                     /*persp_padding=*/1.25F);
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

    if (scene_fb_.valid()) {
        rlImGuiImageRect(
            &scene_fb_.colorTexture(), static_cast<int>(vp.width), static_cast<int>(vp.height),
            {0, 0, static_cast<float>(scene_fb_.width()), -static_cast<float>(scene_fb_.height())});
    }

    // Compact camera projection & preset HUD in the top-right corner of the viewport.
    bool hud_interacted = false;
    {
        // Maps a top-right viewport HUD button label to its camera viewing preset.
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
        const bool show_focus_root = isFocusedOnNonRoot();
        constexpr float kHudMargin = 8.0F;
        constexpr float kBtnSpacing = 4.0F;
        const ImVec2 pad = ImGui::GetStyle().FramePadding;
        auto btnWidth = [&](const char* label) {
            return ImGui::CalcTextSize(label).x + pad.x * 2.0F;
        };
        // Fixed projection button width prevents the HUD from shifting when toggled.
        const float proj_w = std::max(btnWidth("Persp"), btnWidth("Ortho"));
        const float focus_root_w = show_focus_root ? btnWidth("Focus Root") : 0.0F;
        float total_w = proj_w + (show_focus_root ? (focus_root_w + kBtnSpacing) : 0.0F);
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

        if (show_focus_root) {
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.20F, 0.36F, 0.54F, 0.85F));
            if (ImGui::Button("Focus Root###FocusRootBtn", ImVec2(focus_root_w, hud_h))) {
                focusRoot();
            }
            ImGui::PopStyleColor();
            if (ImGui::IsItemHovered()) {
                std::string focused_name;
                if (auto fl = std::dynamic_pointer_cast<urdf::LinkNode>(focused_node_)) {
                    focused_name = fl->link.name;
                } else if (auto fj = std::dynamic_pointer_cast<urdf::JointNode>(focused_node_)) {
                    focused_name = fj->joint.name;
                }
                const std::string root_name =
                    (robot_ && robot_->getRoot()) ? robot_->getRoot()->link.name : "root";
                ImGui::SetTooltip("Return camera focus to %s (Shift+F)\nFocused: %s",
                                  root_name.c_str(), focused_name.c_str());
            }
            hud_interacted |= ImGui::IsItemHovered() || ImGui::IsItemActive();
            ImGui::SameLine();
        }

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
    for (const OwnedModel& vm : link->visual_models) {
        urdf::drawModelWithCull(vm.raw(), WHITE);
    }
    rlDrawRenderBatchActive();

    // Pass 2: Draw expanded mesh only where stencil != 1 (the border region)
    glStencilFunc(GL_NOTEQUAL, 1, 0xFF);
    glStencilMask(0x00);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);

    for (OwnedModel& owned_vm : link->visual_models) {
        Model& vm = owned_vm.raw();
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

        urdf::drawModelWithCull(vm, WHITE);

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

void App::renderSceneOnly(const SceneRenderParams& params) {
    render::renderScene(robot_, shader_, params, [&]() {
        if (params.selected_link && params.show_visuals) {
            drawSelectionOutline(params.selected_link, params.viewport);
        }
        if (params.selected_joint) {
            drawJointAxis(params.selected_joint);
        }
    });
}

void App::drawScene(Rectangle viewport) {
    // Skip the gizmo picking FBO readback while a modal is active, or unless the cursor is over
    // the viewport (and off the HUD) or a gizmo drag is already active.
    const bool over_hud = CheckCollisionPointRec(GetMousePosition(), viewport_hud_rect_);
    const bool allow_gizmo_update = !hasOpenModal() && ((viewport_hovered_ && !over_hud) ||
                                                        gizmo_.state >= RGIZMO_STATE_ACTIVE);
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
        // Identifies which entity's local origin the active gizmo manipulates.
        enum class Kind { kNone, kLinkOptional, kLinkInertial, kJoint };
        Kind kind = Kind::kNone;
        Matrix parent_world = MatrixIdentity();  // World transform of the target's parent frame.
        urdf::Origin current_origin;             // Current local origin relative to parent_world.
        bool valid() const { return kind != Kind::kNone; }
        // Converts a local origin in parent_world into its world-space translation.
        Vector3 worldPos(const urdf::Origin& local) const {
            return urdf::PosFromMatrix(MatrixMultiply(local.toMatrix(), parent_world));
        }
    };
    GizmoTarget gizmo_target;
    if (selected_link && link_opt_origin != nullptr) {
        gizmo_target.kind = GizmoTarget::Kind::kLinkOptional;
        gizmo_target.parent_world = selected_link->w_T_l;
        gizmo_target.current_origin = link_opt_origin->value_or(urdf::Origin{});
    } else if (selected_link && link_origin != nullptr) {
        gizmo_target.kind = GizmoTarget::Kind::kLinkInertial;
        gizmo_target.parent_world = selected_link->w_T_l;
        gizmo_target.current_origin = *link_origin;
    } else if (selected_joint) {
        if (auto parent_link = selected_joint->parent.lock()) {
            gizmo_target.kind = GizmoTarget::Kind::kJoint;
            gizmo_target.parent_world = parent_link->w_T_l;
            gizmo_target.current_origin = selected_joint->joint.origin.value_or(urdf::Origin{});
        }
    }

    const bool gizmo_snap =
        bGizmoSnap_ || IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL);
    const urdf::Origin pre_gizmo_origin = gizmo_target.current_origin;

    if (allow_gizmo_update && gizmo_target.valid()) {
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
            if (!propertyValuesEqual(updated, pre_gizmo_origin)) {
                // Target-scoped merge key with bit 63 set so it never collides with ImGui's
                // 32-bit widget IDs or with gizmo drags targeting a different node/slot.
                uint64_t gizmo_merge_id = 14695981039346656037ULL;
                auto mix = [&gizmo_merge_id](uint64_t v) {
                    gizmo_merge_id ^= v;
                    gizmo_merge_id *= 1099511628211ULL;
                };
                mix(reinterpret_cast<std::uintptr_t>(selected_node_.get()));
                mix(static_cast<uint64_t>(selected_origin_ref_.kind));
                mix(static_cast<uint64_t>(selected_origin_ref_.index));
                gizmo_merge_id |= (1ULL << 63);
                auto fk = [robot = robot_]() {
                    if (robot) robot->forwardKinematics();
                };
                if (gizmo_target.kind == GizmoTarget::Kind::kLinkOptional) {
                    const urdf::OriginRef ref = selected_origin_ref_;
                    auto resolver = [selected_link, ref]() -> std::optional<urdf::Origin>* {
                        return ref.resolveOptional(selected_link);
                    };
                    command_buffer_.add(
                        std::make_shared<UpdatePropertyCommand<std::optional<urdf::Origin>>>(
                            resolver, *link_opt_origin, std::optional<urdf::Origin>(updated), fk,
                            gizmo_merge_id));
                } else if (gizmo_target.kind == GizmoTarget::Kind::kLinkInertial) {
                    const urdf::OriginRef ref = selected_origin_ref_;
                    auto resolver = [selected_link, ref]() -> urdf::Origin* {
                        return ref.resolve(selected_link);
                    };
                    command_buffer_.add(std::make_shared<UpdatePropertyCommand<urdf::Origin>>(
                        resolver, pre_gizmo_origin, updated, fk, gizmo_merge_id));
                } else if (gizmo_target.kind == GizmoTarget::Kind::kJoint) {
                    auto resolver = [selected_joint]() -> std::optional<urdf::Origin>* {
                        return &selected_joint->joint.origin;
                    };
                    command_buffer_.add(
                        std::make_shared<UpdatePropertyCommand<std::optional<urdf::Origin>>>(
                            resolver, selected_joint->joint.origin,
                            std::optional<urdf::Origin>(updated), fk, gizmo_merge_id));
                }
                command_buffer_.execute();
                gizmo_target.current_origin = updated;
            }
        }
        // Re-bind scene FBO after rgizmo_update's internal picking pass
        rlEnableFramebuffer(scene_fb_.id());
        rlViewport(0, 0, scene_fb_.width(), scene_fb_.height());
    }

    const bool was_active = prev_gizmo_state_ >= RGIZMO_STATE_ACTIVE;
    const bool is_active = gizmo_.state >= RGIZMO_STATE_ACTIVE;

    if (!is_active) {
        gizmo_unsnapped_origin_.reset();
        if (was_active) {
            command_buffer_.breakMerge();
        }
    }

    prev_gizmo_state_ = gizmo_.state;
    prev_gizmo_snap_ = gizmo_snap;

    SceneRenderParams params;
    params.camera = camera_;
    params.viewport = viewport;
    params.show_grid = bShowGrid_;
    params.show_visuals = bShowVisuals_;
    params.xray_visuals = bXRayVisuals_;
    params.show_collisions = bShowCollisions_;
    params.show_link_frames = bShowLinkFrames_;
    params.show_inertials = bShowInertials_;
    params.hovered_link = std::dynamic_pointer_cast<urdf::LinkNode>(hovered_node_);
    params.selected_link = selected_link;
    params.selected_joint = selected_joint;
    params.colliding_links = bCheckSelfCollisions_ ? &analysis_.colliding_links : nullptr;
    params.background = LIGHTGRAY;
    renderSceneOnly(params);

    if (gizmo_target.valid()) {
        BeginMode3D(camera_);
        rgizmo_draw(gizmo_, camera_, gizmo_target.worldPos(gizmo_target.current_origin), viewport);
        EndMode3D();
    }
}
