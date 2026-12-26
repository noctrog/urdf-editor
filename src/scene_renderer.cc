// clang-format off
#include <raylib.h>
#include <raymath.h>
#include <rlgl.h>
#include <glad.h>
#define RLIGHTS_IMPLEMENTATION
#include <rlights.h>
// clang-format on

#include <agent_ipc.h>
#include <embedded_shaders.h>
#include <fmt/format.h>
#include <robot_ops_api.h>
#include <scene_renderer.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>

namespace render {

namespace {

using json = nlohmann::json;

constexpr float kAmbientLightIntensity = 3.0F;
const Vector3 kLightDirection = {1.0F, 1.0F, 1.0F};

constexpr int kGridSlices = 10;
constexpr float kGridSpacing = 1.0F;
constexpr float kGridAxisColor = 0.5F;
constexpr float kGridLineColor = 0.75F;
constexpr float kWorldAxesLength = 0.5F;

constexpr float kLinkFrameLength = 0.15F;
constexpr float kLinkComRadius = 0.025F;
constexpr float kTotalComRadius = 0.04F;

struct ScopedNoDepthTest {
    ScopedNoDepthTest() {
        rlDrawRenderBatchActive();
        rlDisableDepthTest();
    }
    ~ScopedNoDepthTest() {
        rlDrawRenderBatchActive();
        rlEnableDepthTest();
    }
};

agent::HookResult hookOk(const json& payload) {
    agent::HookResult hr;
    hr.ok = true;
    hr.result_json = payload.dump();
    return hr;
}

agent::HookResult hookErr(const std::string& code, const std::string& msg,
                          const std::string& field = "") {
    agent::HookResult hr;
    hr.ok = false;
    hr.error_code = code;
    hr.error_field = field;
    hr.error_message = msg;
    return hr;
}

std::optional<CameraPreset> parsePresetName(const std::string& v) {
    if (v == "iso") return CameraPreset::kIsometric;
    if (v == "front") return CameraPreset::kFront;
    if (v == "back") return CameraPreset::kBack;
    if (v == "right") return CameraPreset::kRight;
    if (v == "left") return CameraPreset::kLeft;
    if (v == "top") return CameraPreset::kTop;
    if (v == "bottom") return CameraPreset::kBottom;
    return std::nullopt;
}

}  // namespace

Vector3 cameraPresetDirection(CameraPreset preset) {
    // Slight horizontal offset for top/bottom avoids gimbal lock with Z-up while keeping +X right.
    constexpr float kPoleEps = 0.001F;
    switch (preset) {
        case CameraPreset::kIsometric:
            return Vector3Normalize({1.0F, -1.0F, 1.0F});
        case CameraPreset::kFront:
            return {1.0F, 0.0F, 0.0F};
        case CameraPreset::kBack:
            return {-1.0F, 0.0F, 0.0F};
        case CameraPreset::kRight:
            return {0.0F, -1.0F, 0.0F};
        case CameraPreset::kLeft:
            return {0.0F, 1.0F, 0.0F};
        case CameraPreset::kTop:
            return Vector3Normalize({0.0F, -kPoleEps, 1.0F});
        case CameraPreset::kBottom:
            return Vector3Normalize({0.0F, -kPoleEps, -1.0F});
    }
    return Vector3Normalize({1.0F, -1.0F, 1.0F});
}

SceneFramebuffer::~SceneFramebuffer() { reset(); }

void SceneFramebuffer::ensureSize(int width, int height) {
    if (width != this->width() || height != this->height()) {
        recreate(width, height);
    }
}

void SceneFramebuffer::reset() {
    if (render_texture_.texture.id != 0) {
        rlUnloadTexture(render_texture_.texture.id);
    }
    if (render_texture_.id != 0) {
        // rlUnloadFramebuffer() also deletes attached depth/stencil renderbuffers.
        rlUnloadFramebuffer(render_texture_.id);
    } else if (depth_stencil_rbo_ != 0) {
        glDeleteRenderbuffers(1, &depth_stencil_rbo_);
    }
    render_texture_ = {};
    depth_stencil_rbo_ = 0;
}

void SceneFramebuffer::recreate(int width, int height) {
    reset();
    if (width <= 0 || height <= 0) return;

    render_texture_.id = rlLoadFramebuffer();
    if (render_texture_.id == 0) return;

    rlEnableFramebuffer(render_texture_.id);

    render_texture_.texture.id =
        rlLoadTexture(nullptr, width, height, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8, 1);
    if (render_texture_.texture.id == 0) {
        rlDisableFramebuffer();
        reset();
        return;
    }
    render_texture_.texture.width = width;
    render_texture_.texture.height = height;
    render_texture_.texture.format = PIXELFORMAT_UNCOMPRESSED_R8G8B8A8;
    render_texture_.texture.mipmaps = 1;

    glGenRenderbuffers(1, &depth_stencil_rbo_);
    glBindRenderbuffer(GL_RENDERBUFFER, depth_stencil_rbo_);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, width, height);
    glBindRenderbuffer(GL_RENDERBUFFER, 0);

    rlFramebufferAttach(render_texture_.id, render_texture_.texture.id,
                        RL_ATTACHMENT_COLOR_CHANNEL0, RL_ATTACHMENT_TEXTURE2D, 0);
    rlFramebufferAttach(render_texture_.id, depth_stencil_rbo_, RL_ATTACHMENT_DEPTH,
                        RL_ATTACHMENT_RENDERBUFFER, 0);
    rlFramebufferAttach(render_texture_.id, depth_stencil_rbo_, RL_ATTACHMENT_STENCIL,
                        RL_ATTACHMENT_RENDERBUFFER, 0);

    render_texture_.depth.id = depth_stencil_rbo_;
    render_texture_.depth.width = width;
    render_texture_.depth.height = height;

    const bool complete = rlFramebufferComplete(render_texture_.id);
    rlDisableFramebuffer();
    if (!complete) {
        reset();
        return;
    }

    SetTextureFilter(render_texture_.texture, TEXTURE_FILTER_BILINEAR);
}

Shader createLightingShader() {
    Shader shader = LoadShaderFromMemory(embedded_shaders::kLightingVertex,
                                         embedded_shaders::kLightingFragment);
    shader.locs[SHADER_LOC_VECTOR_VIEW] = GetShaderLocation(shader, "viewPos");
    shader.locs[SHADER_LOC_COLOR_DIFFUSE] = GetShaderLocation(shader, "colDiffuse");
    shader.locs[SHADER_LOC_COLOR_AMBIENT] = GetShaderLocation(shader, "ambient");

    const std::array<float, 4> ambient = {kAmbientLightIntensity, kAmbientLightIntensity,
                                          kAmbientLightIntensity, 1.0F};
    SetShaderValue(shader, shader.locs[SHADER_LOC_COLOR_AMBIENT], ambient.data(),
                   SHADER_UNIFORM_VEC4);

    // Reset rlights' global counter so repeated shader creations (e.g. headless sessions) bind
    // light 0 consistently.
    lightsCount = 0;
    (void)CreateLight(LIGHT_DIRECTIONAL, kLightDirection, Vector3Zero(), WHITE, shader);
    return shader;
}

void drawGridZUp(int slices, float spacing) {
    const int half_slices = slices / 2;

    rlBegin(RL_LINES);
    for (int i = -half_slices; i <= half_slices; ++i) {
        const float c = (i == 0) ? kGridAxisColor : kGridLineColor;
        rlColor3f(c, c, c);
        rlColor3f(c, c, c);
        rlColor3f(c, c, c);
        rlColor3f(c, c, c);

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

void drawWorldAxes(float length) {
    DrawLine3D(Vector3Zero(), {length, 0.0F, 0.0F}, RED);
    DrawLine3D(Vector3Zero(), {0.0F, length, 0.0F}, GREEN);
    DrawLine3D(Vector3Zero(), {0.0F, 0.0F, length}, BLUE);
}

void drawLinkFrames(const urdf::Robot& robot) {
    ScopedNoDepthTest no_depth;

    robot.forEveryLink([](const urdf::LinkNodePtr& link) {
        const Vector3 origin = urdf::PosFromMatrix(link->w_T_l);
        const Vector3 x_end = Vector3Transform({kLinkFrameLength, 0.0F, 0.0F}, link->w_T_l);
        const Vector3 y_end = Vector3Transform({0.0F, kLinkFrameLength, 0.0F}, link->w_T_l);
        const Vector3 z_end = Vector3Transform({0.0F, 0.0F, kLinkFrameLength}, link->w_T_l);
        DrawLine3D(origin, x_end, RED);
        DrawLine3D(origin, y_end, GREEN);
        DrawLine3D(origin, z_end, BLUE);
    });
}

void drawInertials(const urdf::Robot& robot) {
    ScopedNoDepthTest no_depth;

    static constexpr int kBoxEdges[12][2] = {
        {0, 1}, {1, 3}, {3, 2}, {2, 0},  // -z face
        {4, 5}, {5, 7}, {7, 6}, {6, 4},  // +z face
        {0, 4}, {1, 5}, {2, 6}, {3, 7},  // vertical edges
    };

    robot.forEveryLink([](const urdf::LinkNodePtr& link) {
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

    const urdf::Robot::CenterOfMass total_com = robot.computeCenterOfMass();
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

void renderScene(const urdf::RobotPtr& robot, Shader lighting_shader,
                 const SceneRenderParams& params, const std::function<void()>& extra_3d_overlays) {
    ClearBackground(params.background);
    glClear(GL_STENCIL_BUFFER_BIT);

    float camera_pos[3] = {params.camera.position.x, params.camera.position.y,
                           params.camera.position.z};
    SetShaderValue(lighting_shader, lighting_shader.locs[SHADER_LOC_VECTOR_VIEW], camera_pos,
                   SHADER_UNIFORM_VEC3);

    BeginMode3D(params.camera);

    if (params.show_grid) {
        drawGridZUp(kGridSlices, kGridSpacing);
        drawWorldAxes(kWorldAxesLength);
    }

    if (robot) {
        urdf::Robot::DrawOptions draw_opts;
        draw_opts.show_visuals = params.show_visuals;
        draw_opts.xray_visuals = params.xray_visuals;
        draw_opts.show_collisions = params.show_collisions;
        draw_opts.colliding_links = params.colliding_links;
        robot->draw(params.hovered_link, params.selected_link, draw_opts);

        if (params.show_link_frames) {
            drawLinkFrames(*robot);
        }
        if (params.show_inertials) {
            drawInertials(*robot);
        }
    }

    if (extra_3d_overlays) {
        extra_3d_overlays();
    }

    EndMode3D();
}

bool renderOffscreenPng(SceneFramebuffer& capture_fb, const urdf::RobotPtr& robot,
                        Shader lighting_shader, const std::string& output_path, const Camera& cam,
                        int width, int height, const SceneRenderParams& overlay_opts,
                        std::string& error_out, bool allow_replace, bool* already_exists_out,
                        const Vector3* restore_camera_pos) {
    if (already_exists_out) *already_exists_out = false;
    if (width < agent::kMinRenderDim || height < agent::kMinRenderDim ||
        width > agent::kMaxRenderDim || height > agent::kMaxRenderDim) {
        error_out = fmt::format("Render dimensions must be between {} and {} pixels.",
                                agent::kMinRenderDim, agent::kMaxRenderDim);
        return false;
    }
    capture_fb.ensureSize(width, height);
    if (!capture_fb.valid()) {
        error_out = "Failed to allocate offscreen capture framebuffer.";
        return false;
    }

    SceneRenderParams params = overlay_opts;
    params.camera = cam;
    params.viewport = {0.0F, 0.0F, static_cast<float>(width), static_cast<float>(height)};

    BeginTextureMode(capture_fb.target());
    renderScene(robot, lighting_shader, params);
    EndTextureMode();

    if (restore_camera_pos) {
        float restore_pos[3] = {restore_camera_pos->x, restore_camera_pos->y,
                                restore_camera_pos->z};
        SetShaderValue(lighting_shader, lighting_shader.locs[SHADER_LOC_VECTOR_VIEW], restore_pos,
                       SHADER_UNIFORM_VEC3);
    }

    struct ScopedImage {
        Image img{};
        ~ScopedImage() {
            if (img.data != nullptr) UnloadImage(img);
        }
    } captured{LoadImageFromTexture(capture_fb.colorTexture())};
    if (captured.img.data == nullptr || captured.img.width <= 0 || captured.img.height <= 0) {
        error_out = "Failed to read pixels from offscreen framebuffer.";
        return false;
    }
    ImageFlipVertical(&captured.img);

    // Encode PNG in memory and publish via the checked atomic writer.
    int png_size = 0;
    struct ScopedMem {
        unsigned char* ptr = nullptr;
        ~ScopedMem() {
            if (ptr != nullptr) MemFree(ptr);
        }
    } encoded{ExportImageToMemory(captured.img, ".png", &png_size)};
    if (encoded.ptr == nullptr || png_size <= 0) {
        error_out = fmt::format("Failed to encode PNG '{}'.", output_path);
        return false;
    }

    const std::filesystem::path dest(output_path);
    std::error_code ec;
    if (dest.has_parent_path()) {
        std::filesystem::create_directories(dest.parent_path(), ec);
        if (ec) {
            error_out = fmt::format("Failed to create output directory: {}", ec.message());
            return false;
        }
    }

    const std::string png_bytes(reinterpret_cast<const char*>(encoded.ptr),
                                static_cast<size_t>(png_size));
    bool already_exists = false;
    std::string write_err;
    if (!ipc::writeFileAtomically(dest, png_bytes, allow_replace, already_exists, write_err)) {
        if (already_exists_out) *already_exists_out = already_exists;
        error_out = write_err;
        return false;
    }
    return true;
}

namespace {

struct PreparedRender {
    Camera cam{};
    SceneRenderParams opts;
    std::set<const urdf::LinkNode*> colliding_links;
    size_t skipped_bounds_geometries = 0;
};

// Pure-CPU validation and camera/overlay preparation for 'render' (runs before touching OpenGL).
std::optional<agent::HookResult> prepareRenderRequest(const urdf::RobotPtr& robot,
                                                      const agent::RenderSceneArgs& args,
                                                      PreparedRender& out) {
    if (!robot) return hookErr("no_robot", "No robot is loaded.");

    if (args.width < agent::kMinRenderDim || args.height < agent::kMinRenderDim ||
        args.width > agent::kMaxRenderDim || args.height > agent::kMaxRenderDim) {
        return hookErr("invalid_argument",
                       fmt::format("Render dimensions must be between {} and {} pixels.",
                                   agent::kMinRenderDim, agent::kMaxRenderDim));
    }

    std::error_code ec;
    const bool out_exists = std::filesystem::exists(args.output, ec);
    if (ec) {
        return hookErr(
            "render_failed",
            fmt::format("Could not inspect render destination '{}': {}", args.output, ec.message()),
            "output");
    }
    if (out_exists && !args.overwrite) {
        return hookErr("file_exists",
                       fmt::format("Render destination '{}' already exists; pass overwrite=true "
                                   "to replace it.",
                                   args.output),
                       "output");
    }

    auto bounds_res = ops::computeBounds(*robot, args.focus_link);
    if (!bounds_res.ok) {
        return hookErr(bounds_res.error.code, bounds_res.error.message, "focus");
    }
    out.skipped_bounds_geometries = bounds_res.value->skipped_geometries;
    const Vector3 center = bounds_res.value->valid ? bounds_res.value->center : Vector3Zero();
    const float radius = bounds_res.value->valid
                             ? std::max(0.25F, Vector3Length(bounds_res.value->size) * 0.5F)
                             : 1.0F;
    const float aspect =
        static_cast<float>(args.width) / static_cast<float>(std::max(args.height, 1));
    const float ortho_fovy = std::max(0.5F, (radius * 2.7F) / std::min(aspect, 1.0F));

    out.cam = {};
    out.cam.up = {0.0F, 0.0F, 1.0F};
    out.cam.fovy = 45.0F;
    out.cam.projection = (args.projection == "ortho") ? CAMERA_ORTHOGRAPHIC : CAMERA_PERSPECTIVE;

    if (args.eye) {
        const Vector3 eye = *args.eye;
        const Vector3 target = args.target.value_or(center);
        const Vector3 diff = Vector3Subtract(target, eye);
        const float dist = Vector3Length(diff);
        if (!std::isfinite(dist) || dist < 1e-4F) {
            return hookErr("invalid_argument", "'eye' and 'target' cannot be coincident.");
        }
        const Vector3 view_dir = Vector3Scale(diff, 1.0F / dist);
        if (std::abs(Vector3DotProduct(view_dir, out.cam.up)) > 0.9999F) {
            return hookErr("invalid_argument",
                           "Camera view direction cannot be parallel to the Z-up axis.", "eye");
        }
        out.cam.position = eye;
        out.cam.target = target;
        if (out.cam.projection == CAMERA_ORTHOGRAPHIC) {
            out.cam.fovy = ortho_fovy;
        }
    } else {
        const auto preset = parsePresetName(args.view);
        if (!preset) {
            return hookErr(
                "invalid_argument",
                "Unknown view preset. Use iso, front, back, left, right, top, or bottom.", "view");
        }
        const Vector3 dir = cameraPresetDirection(*preset);
        const float half_fov_rad = (out.cam.fovy * DEG2RAD) * 0.5F;
        const float v_fit = radius / std::tan(half_fov_rad);
        const float h_fit = radius / (std::tan(half_fov_rad) * std::min(aspect, 1.0F));
        const float dist = std::max(v_fit, h_fit) * 1.35F;
        out.cam.target = center;
        out.cam.position = Vector3Add(center, Vector3Scale(dir, dist));
        if (out.cam.projection == CAMERA_ORTHOGRAPHIC) {
            out.cam.fovy = ortho_fovy;
            const float standoff = std::max(out.cam.fovy * 2.0F, 5.0F);
            out.cam.position = Vector3Add(center, Vector3Scale(dir, standoff));
        }
    }

    // Default offscreen overlays to visuals + grid unless caller specifies an explicit set.
    out.opts = SceneRenderParams{};
    out.opts.show_collisions = false;
    out.colliding_links.clear();

    if (args.overlays) {
        out.opts.show_visuals = false;
        out.opts.show_grid = false;
        for (const std::string& s : *args.overlays) {
            if (s == "visuals") {
                out.opts.show_visuals = true;
            } else if (s == "collisions") {
                out.opts.show_collisions = true;
            } else if (s == "frames") {
                out.opts.show_link_frames = true;
            } else if (s == "inertials") {
                out.opts.show_inertials = true;
            } else if (s == "grid") {
                out.opts.show_grid = true;
            } else if (s == "xray") {
                out.opts.show_visuals = true;
                out.opts.xray_visuals = true;
            } else if (s == "self-collisions") {
                const auto rep = urdf::detectSelfCollisionsDetailed(*robot);
                for (const auto& pair : rep.pairs) {
                    if (pair.link_a) out.colliding_links.insert(pair.link_a.get());
                    if (pair.link_b) out.colliding_links.insert(pair.link_b.get());
                }
                out.opts.colliding_links = &out.colliding_links;
            } else {
                return hookErr("invalid_argument", fmt::format("Unknown overlay '{}'.", s),
                               "overlays");
            }
        }
    }
    return std::nullopt;
}

agent::HookResult runPreparedRender(SceneFramebuffer& capture_fb, const urdf::RobotPtr& robot,
                                    Shader lighting_shader, const agent::RenderSceneArgs& args,
                                    const PreparedRender& prep, const Vector3* restore_camera_pos) {
    std::string render_err;
    bool already_exists = false;
    if (!renderOffscreenPng(capture_fb, robot, lighting_shader, args.output, prep.cam, args.width,
                            args.height, prep.opts, render_err, args.overwrite, &already_exists,
                            restore_camera_pos)) {
        return hookErr(already_exists ? "file_exists" : "render_failed", render_err,
                       already_exists ? "output" : "");
    }

    json res = {
        {"output", args.output},
        {"width", args.width},
        {"height", args.height},
        {"camera",
         {{"eye", json::array({prep.cam.position.x, prep.cam.position.y, prep.cam.position.z})},
          {"target", json::array({prep.cam.target.x, prep.cam.target.y, prep.cam.target.z})},
          {"up", json::array({prep.cam.up.x, prep.cam.up.y, prep.cam.up.z})},
          {"fovy", prep.cam.fovy},
          {"projection", prep.cam.projection == CAMERA_ORTHOGRAPHIC ? "ortho" : "persp"}}},
        {"skipped_bounds_geometries", prep.skipped_bounds_geometries},
    };
    return hookOk(res);
}

}  // namespace

agent::HookResult executeRenderCommand(SceneFramebuffer& capture_fb, const urdf::RobotPtr& robot,
                                       Shader lighting_shader, const agent::RenderSceneArgs& args,
                                       const Vector3* restore_camera_pos) {
    PreparedRender prep;
    if (auto err = prepareRenderRequest(robot, args, prep)) {
        return *err;
    }
    return runPreparedRender(capture_fb, robot, lighting_shader, args, prep, restore_camera_pos);
}

HeadlessRenderSession::~HeadlessRenderSession() { shutdown(); }

bool HeadlessRenderSession::ensureReady(const urdf::RobotPtr& robot, Shader& out_shader,
                                        std::string& error_out) {
    if (!window_open_) {
        // Silence raylib stdout logging so headless CLI stdout stays pure JSON.
        SetTraceLogLevel(LOG_NONE);
        SetConfigFlags(FLAG_WINDOW_HIDDEN | FLAG_MSAA_4X_HINT);
        InitWindow(64, 64, "urdf-editor-headless");
        if (!IsWindowReady()) {
            SetTraceLogLevel(LOG_INFO);
            error_out =
                "Failed to initialize hidden OpenGL context for rendering (on a displayless Linux "
                "server, run under xvfb-run).";
            return false;
        }
        window_open_ = true;
        shader_ = createLightingShader();
    }

    if (robot && gpu_robot_.lock() != robot) {
        robot->setShader(shader_);
        robot->buildGeometry();
        robot->forwardKinematics();
        gpu_robot_ = robot;
    }

    out_shader = shader_;
    return true;
}

agent::HookResult HeadlessRenderSession::render(const urdf::RobotPtr& robot,
                                                const agent::RenderSceneArgs& args,
                                                Shader* sync_shader_out) {
    PreparedRender prep;
    if (auto err = prepareRenderRequest(robot, args, prep)) {
        return *err;
    }

    Shader sh{};
    std::string init_err;
    if (!ensureReady(robot, sh, init_err)) {
        return hookErr("render_failed", init_err);
    }
    if (sync_shader_out) {
        *sync_shader_out = sh;
    }
    return runPreparedRender(capture_fb_, robot, sh, args, prep, nullptr);
}

void HeadlessRenderSession::shutdown() {
    if (!window_open_) return;
    capture_fb_.reset();
    if (shader_.id != 0) {
        UnloadShader(shader_);
        shader_ = {};
    }
    gpu_robot_.reset();
    CloseWindow();
    window_open_ = false;
    SetTraceLogLevel(LOG_INFO);
}

}  // namespace render
