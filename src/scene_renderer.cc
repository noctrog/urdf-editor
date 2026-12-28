// clang-format off
#include <raylib.h>
#include <raymath.h>
#include <rlgl.h>
#include <glad.h>
#include <GLFW/glfw3.h>
// clang-format on

#include <agent_ipc.h>
#include <editor_utils.h>
#include <embedded_shaders.h>
#include <fmt/format.h>
#include <robot_ops_api.h>
#include <scene_renderer.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cfloat>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <limits>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <sstream>
#include <vector>

namespace render {

namespace {

using json = nlohmann::json;

// Default three-point lighting rig parameters used by createLightingShader().
constexpr float kAmbientLightIntensity = 2.6F;
const Vector3 kKeyLightDirection = {1.2F, 0.8F, 1.5F};
const Vector3 kFillLightDirection = {-1.2F, -1.0F, 0.7F};
const Vector3 kRimLightDirection = {0.3F, -1.2F, -0.6F};
constexpr Color kKeyLightColor = {195, 195, 195, 255};
constexpr Color kFillLightColor = {115, 120, 130, 255};
constexpr Color kRimLightColor = {65, 68, 72, 255};

// Studio four-point balanced lighting rig parameters for high-clarity agent inspection renders.
constexpr float kStudioAmbientIntensity = 3.8F;
const Vector3 kStudioKeyDirection = {1.2F, -1.0F, 1.8F};
const Vector3 kStudioFillDirection = {-1.4F, 1.2F, 1.0F};
const Vector3 kStudioRimDirection = {-0.8F, -1.4F, 0.8F};
const Vector3 kStudioBounceDirection = {0.2F, 1.3F, 1.4F};
constexpr Color kStudioKeyColor = {215, 212, 206, 255};
constexpr Color kStudioFillColor = {155, 162, 175, 255};
constexpr Color kStudioRimColor = {135, 140, 148, 255};
constexpr Color kStudioBounceColor = {100, 104, 112, 255};
constexpr Color kStudioDefaultBackground = {232, 236, 240, 255};

// Configures the lighting shader's ambient and 4 directional light uniforms for default or studio
// lighting.
void applyLightingRig(Shader shader, bool studio) {
    if (shader.id == 0 || shader.locs == nullptr) return;
    const float amb = studio ? kStudioAmbientIntensity : kAmbientLightIntensity;
    const std::array<float, 4> ambient = {amb, amb, amb, 1.0F};
    SetShaderValue(shader, shader.locs[SHADER_LOC_COLOR_AMBIENT], ambient.data(),
                   SHADER_UNIFORM_VEC4);

    auto setLight = [&](int idx, bool enabled, Vector3 pos, Color col) {
        const std::string base = fmt::format("lights[{}]", idx);
        const int loc_en = GetShaderLocation(shader, (base + ".enabled").c_str());
        const int loc_type = GetShaderLocation(shader, (base + ".type").c_str());
        const int loc_pos = GetShaderLocation(shader, (base + ".position").c_str());
        const int loc_tgt = GetShaderLocation(shader, (base + ".target").c_str());
        const int loc_col = GetShaderLocation(shader, (base + ".color").c_str());
        const int en_val = enabled ? 1 : 0;
        const int type_val = 0;  // LIGHT_DIRECTIONAL in resources/shaders/lighting.fs.
        const float p[3] = {pos.x, pos.y, pos.z};
        const float t[3] = {0.0F, 0.0F, 0.0F};
        const float c[4] = {static_cast<float>(col.r) / 255.0F, static_cast<float>(col.g) / 255.0F,
                            static_cast<float>(col.b) / 255.0F, static_cast<float>(col.a) / 255.0F};
        if (loc_en >= 0) SetShaderValue(shader, loc_en, &en_val, SHADER_UNIFORM_INT);
        if (loc_type >= 0) SetShaderValue(shader, loc_type, &type_val, SHADER_UNIFORM_INT);
        if (loc_pos >= 0) SetShaderValue(shader, loc_pos, p, SHADER_UNIFORM_VEC3);
        if (loc_tgt >= 0) SetShaderValue(shader, loc_tgt, t, SHADER_UNIFORM_VEC3);
        if (loc_col >= 0) SetShaderValue(shader, loc_col, c, SHADER_UNIFORM_VEC4);
    };

    if (studio) {
        setLight(0, true, kStudioKeyDirection, kStudioKeyColor);
        setLight(1, true, kStudioFillDirection, kStudioFillColor);
        setLight(2, true, kStudioRimDirection, kStudioRimColor);
        setLight(3, true, kStudioBounceDirection, kStudioBounceColor);
    } else {
        setLight(0, true, kKeyLightDirection, kKeyLightColor);
        setLight(1, true, kFillLightDirection, kFillLightColor);
        setLight(2, true, kRimLightDirection, kRimLightColor);
        setLight(3, false, Vector3Zero(), BLACK);
    }
}

// RAII guard saving and restoring GL stencil (front/back + clear value), depth-write, culling,
// blend state, and temporary material for drawGroundShadow().
struct ScopedShadowGlState {
    GLboolean stencil_test = GL_FALSE;
    GLint stencil_clear_value = 0;
    GLint stencil_func = GL_ALWAYS;
    GLint stencil_ref = 0;
    GLint stencil_value_mask = 0xFF;
    GLint stencil_fail = GL_KEEP;
    GLint stencil_zfail = GL_KEEP;
    GLint stencil_zpass = GL_KEEP;
    GLint stencil_writemask = 0xFF;
    GLint stencil_back_func = GL_ALWAYS;
    GLint stencil_back_ref = 0;
    GLint stencil_back_value_mask = 0xFF;
    GLint stencil_back_fail = GL_KEEP;
    GLint stencil_back_zfail = GL_KEEP;
    GLint stencil_back_zpass = GL_KEEP;
    GLint stencil_back_writemask = 0xFF;
    GLboolean depth_writemask = GL_TRUE;
    GLboolean cull_face = GL_TRUE;
    GLboolean blend_enabled = GL_FALSE;
    GLint blend_src_rgb = GL_SRC_ALPHA;
    GLint blend_dst_rgb = GL_ONE_MINUS_SRC_ALPHA;
    GLint blend_src_alpha = GL_SRC_ALPHA;
    GLint blend_dst_alpha = GL_ONE_MINUS_SRC_ALPHA;
    GLint blend_eq_rgb = GL_FUNC_ADD;
    GLint blend_eq_alpha = GL_FUNC_ADD;
    Material shadow_mat{};

    ScopedShadowGlState() {
        glGetBooleanv(GL_STENCIL_TEST, &stencil_test);
        glGetIntegerv(GL_STENCIL_CLEAR_VALUE, &stencil_clear_value);
        glGetIntegerv(GL_STENCIL_FUNC, &stencil_func);
        glGetIntegerv(GL_STENCIL_REF, &stencil_ref);
        glGetIntegerv(GL_STENCIL_VALUE_MASK, &stencil_value_mask);
        glGetIntegerv(GL_STENCIL_FAIL, &stencil_fail);
        glGetIntegerv(GL_STENCIL_PASS_DEPTH_FAIL, &stencil_zfail);
        glGetIntegerv(GL_STENCIL_PASS_DEPTH_PASS, &stencil_zpass);
        glGetIntegerv(GL_STENCIL_WRITEMASK, &stencil_writemask);
        glGetIntegerv(GL_STENCIL_BACK_FUNC, &stencil_back_func);
        glGetIntegerv(GL_STENCIL_BACK_REF, &stencil_back_ref);
        glGetIntegerv(GL_STENCIL_BACK_VALUE_MASK, &stencil_back_value_mask);
        glGetIntegerv(GL_STENCIL_BACK_FAIL, &stencil_back_fail);
        glGetIntegerv(GL_STENCIL_BACK_PASS_DEPTH_FAIL, &stencil_back_zfail);
        glGetIntegerv(GL_STENCIL_BACK_PASS_DEPTH_PASS, &stencil_back_zpass);
        glGetIntegerv(GL_STENCIL_BACK_WRITEMASK, &stencil_back_writemask);
        glGetBooleanv(GL_DEPTH_WRITEMASK, &depth_writemask);
        glGetBooleanv(GL_CULL_FACE, &cull_face);
        glGetBooleanv(GL_BLEND, &blend_enabled);
        glGetIntegerv(GL_BLEND_SRC_RGB, &blend_src_rgb);
        glGetIntegerv(GL_BLEND_DST_RGB, &blend_dst_rgb);
        glGetIntegerv(GL_BLEND_SRC_ALPHA, &blend_src_alpha);
        glGetIntegerv(GL_BLEND_DST_ALPHA, &blend_dst_alpha);
        glGetIntegerv(GL_BLEND_EQUATION_RGB, &blend_eq_rgb);
        glGetIntegerv(GL_BLEND_EQUATION_ALPHA, &blend_eq_alpha);
    }
    ~ScopedShadowGlState() {
        rlDrawRenderBatchActive();
        if (blend_enabled) {
            glEnable(GL_BLEND);
        } else {
            glDisable(GL_BLEND);
        }
        glBlendFuncSeparate(static_cast<GLenum>(blend_src_rgb), static_cast<GLenum>(blend_dst_rgb),
                            static_cast<GLenum>(blend_src_alpha),
                            static_cast<GLenum>(blend_dst_alpha));
        glBlendEquationSeparate(static_cast<GLenum>(blend_eq_rgb),
                                static_cast<GLenum>(blend_eq_alpha));
        glStencilMask(0xFF);
        glClearStencil(0);
        glClear(GL_STENCIL_BUFFER_BIT);
        glClearStencil(stencil_clear_value);
        glStencilFuncSeparate(GL_FRONT, static_cast<GLenum>(stencil_func), stencil_ref,
                              static_cast<GLuint>(stencil_value_mask));
        glStencilFuncSeparate(GL_BACK, static_cast<GLenum>(stencil_back_func), stencil_back_ref,
                              static_cast<GLuint>(stencil_back_value_mask));
        glStencilOpSeparate(GL_FRONT, static_cast<GLenum>(stencil_fail),
                            static_cast<GLenum>(stencil_zfail), static_cast<GLenum>(stencil_zpass));
        glStencilOpSeparate(GL_BACK, static_cast<GLenum>(stencil_back_fail),
                            static_cast<GLenum>(stencil_back_zfail),
                            static_cast<GLenum>(stencil_back_zpass));
        glStencilMaskSeparate(GL_FRONT, static_cast<GLuint>(stencil_writemask));
        glStencilMaskSeparate(GL_BACK, static_cast<GLuint>(stencil_back_writemask));
        if (stencil_test) {
            glEnable(GL_STENCIL_TEST);
        } else {
            glDisable(GL_STENCIL_TEST);
        }
        if (cull_face) {
            rlEnableBackfaceCulling();
        } else {
            rlDisableBackfaceCulling();
        }
        if (depth_writemask) {
            rlEnableDepthMask();
        } else {
            rlDisableDepthMask();
        }
        if (shadow_mat.maps != nullptr) {
            UnloadMaterial(shadow_mat);
        }
    }
};

// Draws a stencil-masked planar shadow of the robot's geometry projected onto z = z_plane along
// the active key light direction so each ground pixel is darkened at most once.
void drawGroundShadow(const urdf::Robot& robot, float z_plane, bool studio_lighting,
                      bool show_visuals, bool show_collisions) {
    const Vector3 light_dir =
        Vector3Normalize(studio_lighting ? kStudioKeyDirection : kKeyLightDirection);
    if (light_dir.z <= 0.05F) return;

    const float kx = -light_dir.x / light_dir.z;
    const float ky = -light_dir.y / light_dir.z;
    const Matrix shadow_proj = {
        1.0F, 0.0F, kx,   -kx * z_plane,      //
        0.0F, 1.0F, ky,   -ky * z_plane,      //
        0.0F, 0.0F, 0.0F, z_plane + 0.0005F,  //
        0.0F, 0.0F, 0.0F, 1.0F,
    };

    rlDrawRenderBatchActive();
    ScopedShadowGlState gl_guard;
    gl_guard.shadow_mat = LoadMaterialDefault();
    if (gl_guard.shadow_mat.maps == nullptr) return;
    gl_guard.shadow_mat.maps[MATERIAL_MAP_DIFFUSE].color =
        studio_lighting ? Color{24, 28, 36, 56} : Color{20, 24, 30, 68};

    rlDisableDepthMask();
    rlDisableBackfaceCulling();
    glStencilMask(0xFF);
    glClearStencil(0);
    glClear(GL_STENCIL_BUFFER_BIT);
    glEnable(GL_STENCIL_TEST);
    glStencilFunc(GL_EQUAL, 0, 0xFF);
    glStencilOp(GL_KEEP, GL_KEEP, GL_INCR);
    // Configure GL blending directly after flushing rlgl so raylib's internal blend-mode cache
    // is never desynchronized and shadows still blend if GL_BLEND was disabled on entry.
    glEnable(GL_BLEND);
    glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
    glBlendEquationSeparate(GL_FUNC_ADD, GL_FUNC_ADD);

    const bool use_visuals = show_visuals || !show_collisions;
    robot.forEveryLink([&](const urdf::LinkNodePtr& link) {
        const auto& models = use_visuals ? link->visual_models : link->collision_models;
        for (const OwnedModel& om : models) {
            const Model& m = om.raw();
            if (m.meshes == nullptr || m.meshCount <= 0) continue;
            const Matrix proj_mat = MatrixMultiply(m.transform, shadow_proj);
            for (int i = 0; i < m.meshCount; ++i) {
                DrawMesh(m.meshes[i], gl_guard.shadow_mat, proj_mat);
            }
        }
    });
}

// Default ground grid dimensions (meters), grayscale intensities, and world axes length (meters).
constexpr int kGridSlices = 10;
constexpr float kGridSpacing = 1.0F;
constexpr float kGridAxisColor = 0.5F;
constexpr float kGridLineColor = 0.75F;
constexpr float kWorldAxesLength = 0.5F;

// Visual overlay sizes in meters for link coordinate frames and center-of-mass markers.
constexpr float kLinkFrameLength = 0.15F;
constexpr float kLinkComRadius = 0.025F;
constexpr float kTotalComRadius = 0.04F;

// RAII guard that flushes the active render batch and disables depth testing for 3D overlays.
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

// Builds a successful HookResult wrapping a serialized JSON payload.
agent::HookResult hookOk(const json& payload, bool wrote_files = false,
                         std::vector<std::string> warnings = {},
                         std::vector<std::string> written_paths = {}) {
    agent::HookResult hr;
    hr.ok = true;
    hr.wrote_files = wrote_files;
    hr.written_paths = std::move(written_paths);
    hr.result_json = payload.dump();
    hr.warnings = std::move(warnings);
    return hr;
}

// Builds a failed HookResult with structured error code, message, and optional field name.
agent::HookResult hookErr(const std::string& code, const std::string& msg,
                          const std::string& field = "", bool wrote_files = false,
                          std::vector<std::string> written_paths = {}) {
    agent::HookResult hr;
    hr.ok = false;
    hr.wrote_files = wrote_files;
    hr.written_paths = std::move(written_paths);
    hr.error_code = code;
    hr.error_field = field;
    hr.error_message = msg;
    return hr;
}

// Returns true if path has a ".png" extension (case-insensitive).
bool hasPngExtension(const std::string& path) {
    std::string ext = std::filesystem::path(path).extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return ext == ".png";
}

// Replaces every non-overlapping occurrence of needle in s with replacement.
std::string replaceAll(std::string s, const std::string& needle, const std::string& replacement) {
    size_t pos = 0;
    while ((pos = s.find(needle, pos)) != std::string::npos) {
        s.replace(pos, needle.size(), replacement);
        pos += replacement.size();
    }
    return s;
}

// Move-disabled RAII wrapper around a raylib CPU Image that unloads pixel memory on destruction.
struct ScopedImage {
    // Owned raylib image buffer (img.data == nullptr when empty).
    Image img{};
    ~ScopedImage() { reset(); }
    ScopedImage() = default;
    ScopedImage(const ScopedImage&) = delete;
    ScopedImage& operator=(const ScopedImage&) = delete;

    // Unloads any currently held image and takes ownership of next.
    void reset(Image next = {}) {
        if (img.data != nullptr) UnloadImage(img);
        img = next;
    }
};

// RAII guard that restores lighting_shader's viewPos uniform (and default lighting rig if studio
// lighting was applied) on scope exit.
struct ScopedViewPosGuard {
    // Shader whose viewPos and lighting uniforms are restored.
    Shader shader{};
    // Non-owning pointer to the camera position to restore (nullable for no-op).
    const Vector3* restore_pos = nullptr;
    // True when studio lighting was applied and must be reset back to default lighting on exit.
    bool restore_default_lighting = false;
    ~ScopedViewPosGuard() {
        if (restore_default_lighting) {
            applyLightingRig(shader, /*studio=*/false);
        }
        if (!restore_pos) return;
        float pos[3] = {restore_pos->x, restore_pos->y, restore_pos->z};
        SetShaderValue(shader, shader.locs[SHADER_LOC_VECTOR_VIEW], pos, SHADER_UNIFORM_VEC3);
    }
};

// RAII guard that temporarily overrides rlgl's near and far depth clip planes (in meters).
struct ScopedClipPlanesGuard {
    // Previous near and far clip distances saved at construction.
    double prev_near = 0.01;
    double prev_far = 1000.0;
    ScopedClipPlanesGuard(double near_plane, double far_plane)
        : prev_near(rlGetCullDistanceNear()), prev_far(rlGetCullDistanceFar()) {
        rlSetClipPlanes(near_plane, far_plane);
    }
    ~ScopedClipPlanesGuard() { rlSetClipPlanes(prev_near, prev_far); }
};

// Converts premultiplied RGBA framebuffer bytes to straight-alpha RGBA for PNG export.
void unpremultiplyRgbaImage(Image& img) {
    if (img.data == nullptr || img.format != PIXELFORMAT_UNCOMPRESSED_R8G8B8A8) return;
    auto* px = static_cast<unsigned char*>(img.data);
    const size_t count = static_cast<size_t>(img.width) * static_cast<size_t>(img.height);
    for (size_t i = 0; i < count; ++i) {
        unsigned char* p = px + i * 4;
        const unsigned int a = p[3];
        if (a == 0) {
            p[0] = 0;
            p[1] = 0;
            p[2] = 0;
        } else if (a < 255) {
            p[0] = static_cast<unsigned char>(
                std::min<unsigned int>(255U, (p[0] * 255U + a / 2U) / a));
            p[1] = static_cast<unsigned char>(
                std::min<unsigned int>(255U, (p[1] * 255U + a / 2U) / a));
            p[2] = static_cast<unsigned char>(
                std::min<unsigned int>(255U, (p[2] * 255U + a / 2U) / a));
        }
    }
}

// Downsamples a 2x premultiplied RGBA image by 2x2 box averaging. When unpremultiply is true,
// computes straight-alpha RGB directly from the exact 4-sample integer sums to avoid intermediate
// 8-bit quantization error on low-alpha edges.
bool downsampleRgba2x(const Image& src, ScopedImage& dst, bool unpremultiply) {
    if (src.data == nullptr || src.format != PIXELFORMAT_UNCOMPRESSED_R8G8B8A8 || src.width < 2 ||
        src.height < 2 || (src.width % 2) != 0 || (src.height % 2) != 0) {
        return false;
    }
    const int dst_w = src.width / 2;
    const int dst_h = src.height / 2;
    dst.reset(GenImageColor(dst_w, dst_h, BLANK));
    if (dst.img.data == nullptr || dst.img.format != PIXELFORMAT_UNCOMPRESSED_R8G8B8A8) {
        return false;
    }
    const auto* s = static_cast<const unsigned char*>(src.data);
    auto* d = static_cast<unsigned char*>(dst.img.data);
    const size_t src_stride = static_cast<size_t>(src.width) * 4;
    for (int y = 0; y < dst_h; ++y) {
        const unsigned char* row0 = s + static_cast<size_t>(y * 2) * src_stride;
        const unsigned char* row1 = row0 + src_stride;
        unsigned char* out_row = d + static_cast<size_t>(y * dst_w) * 4;
        for (int x = 0; x < dst_w; ++x) {
            const size_t sx = static_cast<size_t>(x * 2) * 4;
            unsigned char* op = out_row + static_cast<size_t>(x) * 4;
            unsigned int sums[4] = {};
            for (size_t c = 0; c < 4; ++c) {
                sums[c] = static_cast<unsigned int>(row0[sx + c]) +
                          static_cast<unsigned int>(row0[sx + 4 + c]) +
                          static_cast<unsigned int>(row1[sx + c]) +
                          static_cast<unsigned int>(row1[sx + 4 + c]);
            }
            const unsigned char out_a = static_cast<unsigned char>((sums[3] + 2U) / 4U);
            op[3] = out_a;
            if (!unpremultiply || sums[3] == 1020U) {
                for (size_t c = 0; c < 3; ++c) {
                    op[c] = static_cast<unsigned char>((sums[c] + 2U) / 4U);
                }
            } else if (out_a == 0) {
                op[0] = 0;
                op[1] = 0;
                op[2] = 0;
            } else {
                const unsigned int half_a = sums[3] / 2U;
                for (size_t c = 0; c < 3; ++c) {
                    op[c] = static_cast<unsigned char>(
                        std::min<unsigned int>(255U, (sums[c] * 255U + half_a) / sums[3]));
                }
            }
        }
    }
    return true;
}

// Temporarily scales GL line width for supersampled offscreen captures, clamped to the driver's
// supported GL_ALIASED_LINE_WIDTH_RANGE so OpenGL 3.3 Core Profile (e.g. macOS) never raises
// GL_INVALID_VALUE.
struct ScopedLineWidthGuard {
    // Previous rlgl line width saved before applying the clamped override.
    float prev = 1.0F;
    // True if the GL line width was modified and must be restored on destruction.
    bool changed = false;

    explicit ScopedLineWidthGuard(float target_width) {
        if (target_width <= 1.0F) return;
        GLfloat range[2] = {1.0F, 1.0F};
        glGetFloatv(GL_ALIASED_LINE_WIDTH_RANGE, range);
        const float clamped = std::clamp(target_width, range[0], range[1]);
        prev = rlGetLineWidth();
        if (clamped != prev) {
            rlDrawRenderBatchActive();
            rlSetLineWidth(clamped);
            changed = true;
        }
    }

    ~ScopedLineWidthGuard() {
        if (changed) {
            rlDrawRenderBatchActive();
            rlSetLineWidth(prev);
        }
    }
};

// Renders pv into capture_fb, flips the OpenGL pixel buffer vertically, applies 2x box
// downsampling when supersample_factor == 2, and unpremultiplies straight alpha if transparent.
bool captureOffscreenImage(SceneFramebuffer& capture_fb, const urdf::RobotPtr& robot,
                           Shader lighting_shader, const PreparedView& pv, int width, int height,
                           int supersample_factor, const SceneRenderParams& overlay_opts,
                           ScopedImage& out_img, std::string& error_out) {
    const int cap_w = width * supersample_factor;
    const int cap_h = height * supersample_factor;
    capture_fb.ensureSize(cap_w, cap_h);
    if (!capture_fb.valid()) {
        error_out = "Failed to allocate offscreen capture framebuffer.";
        return false;
    }

    SceneRenderParams params = overlay_opts;
    params.camera = pv.cam;
    params.viewport = {0.0F, 0.0F, static_cast<float>(cap_w), static_cast<float>(cap_h)};
    const bool transparent_bg = (params.background.a < 255);
    if (transparent_bg) {
        // Clear with premultiplied background so SRC_OVER blending yields exact premultiplied
        // RGBA in the FBO before downsampling and un-premultiplying for straight-alpha PNG output.
        const unsigned int a = params.background.a;
        params.background.r = static_cast<unsigned char>((params.background.r * a + 127U) / 255U);
        params.background.g = static_cast<unsigned char>((params.background.g * a + 127U) / 255U);
        params.background.b = static_cast<unsigned char>((params.background.b * a + 127U) / 255U);
    }

    {
        const ScopedClipPlanesGuard clip_guard(pv.near_clip, pv.far_clip);
        BeginTextureMode(capture_fb.target());
        {
            const ScopedLineWidthGuard line_guard(static_cast<float>(supersample_factor));
            renderScene(robot, lighting_shader, params);
        }
        EndTextureMode();
    }

    ScopedImage raw;
    raw.reset(LoadImageFromTexture(capture_fb.colorTexture()));
    if (raw.img.data == nullptr || raw.img.width != cap_w || raw.img.height != cap_h) {
        error_out = "Failed to read pixels from offscreen framebuffer.";
        return false;
    }
    ImageFlipVertical(&raw.img);

    if (supersample_factor == 2) {
        if (!downsampleRgba2x(raw.img, out_img, /*unpremultiply=*/transparent_bg)) {
            error_out = "Failed to downsample supersampled offscreen image.";
            return false;
        }
    } else {
        out_img.reset(raw.img);
        raw.img = {};
        if (transparent_bg) {
            unpremultiplyRgbaImage(out_img.img);
        }
    }
    return true;
}

// Encodes img to an in-memory PNG byte buffer; populates error_out on encoding failure.
bool encodePngBytes(const Image& img, const std::string& label, std::string& out_bytes,
                    std::string& error_out) {
    int png_size = 0;
    struct ScopedMem {
        unsigned char* ptr = nullptr;
        ~ScopedMem() {
            if (ptr != nullptr) MemFree(ptr);
        }
    } encoded{ExportImageToMemory(img, ".png", &png_size)};
    if (encoded.ptr == nullptr || png_size <= 0) {
        error_out = fmt::format("Failed to encode PNG '{}'.", label);
        return false;
    }
    out_bytes.assign(reinterpret_cast<const char*>(encoded.ptr), static_cast<size_t>(png_size));
    return true;
}

// Ensures parent directories exist and atomically writes png_bytes to output_path.
bool publishPngBytesAtomically(const std::string& png_bytes, const std::string& output_path,
                               bool allow_replace, std::string& error_out,
                               bool& already_exists_out) {
    already_exists_out = false;
    const std::filesystem::path dest(output_path);
    std::error_code ec;
    if (dest.has_parent_path()) {
        std::filesystem::create_directories(dest.parent_path(), ec);
        if (ec) {
            error_out = fmt::format("Failed to create output directory: {}", ec.message());
            return false;
        }
    }
    return ipc::writeFileAtomically(dest, png_bytes, allow_replace, already_exists_out, error_out);
}

// Copies src RGBA pixels verbatim into dst at (dst_x, dst_y), preserving straight alpha without
// compositing against dst's background.
bool copyRgbaTileVerbatim(Image& dst, const Image& src, int dst_x, int dst_y) {
    if (dst.data == nullptr || src.data == nullptr ||
        dst.format != PIXELFORMAT_UNCOMPRESSED_R8G8B8A8 ||
        src.format != PIXELFORMAT_UNCOMPRESSED_R8G8B8A8 || dst_x < 0 || dst_y < 0 ||
        dst_x + src.width > dst.width || dst_y + src.height > dst.height) {
        return false;
    }
    auto* dst_bytes = static_cast<unsigned char*>(dst.data);
    const auto* src_bytes = static_cast<const unsigned char*>(src.data);
    const size_t row_bytes = static_cast<size_t>(src.width) * 4;
    const size_t dst_stride = static_cast<size_t>(dst.width) * 4;
    for (int y = 0; y < src.height; ++y) {
        const size_t dst_off =
            static_cast<size_t>(dst_y + y) * dst_stride + static_cast<size_t>(dst_x) * 4;
        std::memcpy(dst_bytes + dst_off, src_bytes + static_cast<size_t>(y) * row_bytes, row_bytes);
    }
    return true;
}

// Invokes fn on all 8 corners of the axis-aligned bounding box bounds.
template <typename Fn>
void forEachBoundsCorner(const ops::BoundsInfo& bounds, Fn&& fn) {
    const float xs[2] = {bounds.min_pt.x, bounds.max_pt.x};
    const float ys[2] = {bounds.min_pt.y, bounds.max_pt.y};
    const float zs[2] = {bounds.min_pt.z, bounds.max_pt.z};
    for (float x : xs) {
        for (float y : ys) {
            for (float z : zs) {
                fn(Vector3{x, y, z});
            }
        }
    }
}

// Computes camera-to-target distance in meters for orthographic views so geometry stays in front
// of the near clip plane.
float orthoStandoff(float fovy, float half_d) {
    return std::max({fovy * 2.0F, half_d * 2.0F + 2.0F, 5.0F});
}

}  // namespace

std::optional<CameraPreset> parseCameraPreset(const std::string& name) {
    if (name == "iso") return CameraPreset::kIsometric;
    if (name == "front") return CameraPreset::kFront;
    if (name == "back") return CameraPreset::kBack;
    if (name == "right") return CameraPreset::kRight;
    if (name == "left") return CameraPreset::kLeft;
    if (name == "top") return CameraPreset::kTop;
    if (name == "bottom") return CameraPreset::kBottom;
    return std::nullopt;
}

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

Vector3 sphericalViewDirection(float azimuth_deg, float elevation_deg) {
    constexpr float kPoleEps = 0.001F;
    const float az = azimuth_deg * DEG2RAD;
    const float clamped_el = std::clamp(elevation_deg, -90.0F, 90.0F);
    const float el = clamped_el * DEG2RAD;
    float ce = std::cos(el);
    const float se = std::sin(el);
    if (std::abs(ce) < kPoleEps) {
        ce = kPoleEps;
    }
    return Vector3Normalize({ce * std::cos(az), ce * std::sin(az), se});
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

bool initHiddenGlWindow(const char* title, int trace_log_level, std::string& error_out) {
#if defined(__APPLE__)
    glfwInitHint(GLFW_COCOA_CHDIR_RESOURCES, GLFW_FALSE);
#endif
    if (glfwInit() != GLFW_TRUE) {
        error_out =
            "Failed to initialize GLFW display backend (on a displayless Linux server, "
            "run under xvfb-run).";
        return false;
    }
    // Raylib 5.5's InitPlatform() aborts when glfwGetMonitors() returns 0 (e.g. sleeping macOS
    // display or displayless host) and InitWindow() ignores that failure before calling rlglInit().
    int monitor_count = 0;
    GLFWmonitor** monitors = glfwGetMonitors(&monitor_count);
    if (monitors == nullptr || monitor_count <= 0) {
        glfwTerminate();
        error_out =
            "No active display monitor detected for hidden OpenGL window (wake the display or "
            "run under xvfb-run on displayless Linux).";
        return false;
    }
    // Probe hidden OpenGL 3.3 context creation before calling raylib 5.5's InitWindow(), which
    // ignores InitPlatform() failure and proceeds into rlglInit() with NULL GL pointers.
    glfwDefaultWindowHints();
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#if defined(__APPLE__)
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
#endif
    GLFWwindow* probe = glfwCreateWindow(16, 16, "", nullptr, nullptr);
    if (probe == nullptr) {
        glfwTerminate();
        error_out =
            "Failed to create hidden OpenGL 3.3 context (on a displayless Linux server, "
            "run under xvfb-run).";
        return false;
    }
    glfwDestroyWindow(probe);

    SetTraceLogLevel(trace_log_level);
    SetConfigFlags(FLAG_WINDOW_HIDDEN);
    InitWindow(64, 64, title);
    if (!IsWindowReady()) {
        SetTraceLogLevel(LOG_WARNING);
        error_out =
            "Failed to initialize hidden OpenGL window for rendering (on a displayless Linux "
            "server, run under xvfb-run).";
        return false;
    }
    return true;
}

bool createLightingShader(Shader& out_shader, std::string& error_out) {
    out_shader = {};
    Shader shader = LoadShaderFromMemory(embedded_shaders::kLightingVertex,
                                         embedded_shaders::kLightingFragment);
    if (shader.id == 0 || shader.locs == nullptr || shader.id == rlGetShaderIdDefault()) {
        if (shader.id != 0 && shader.id != rlGetShaderIdDefault()) {
            UnloadShader(shader);
        } else if (shader.locs != nullptr) {
            // Raylib's UnloadShader skips freeing locs when id == rlGetShaderIdDefault().
            MemFree(shader.locs);
        }
        error_out = "Failed to compile embedded Phong lighting shader.";
        return false;
    }
    const int loc_view = GetShaderLocation(shader, "viewPos");
    const int loc_diffuse = GetShaderLocation(shader, "colDiffuse");
    const int loc_ambient = GetShaderLocation(shader, "ambient");
    if (loc_view < 0 || loc_diffuse < 0 || loc_ambient < 0) {
        UnloadShader(shader);
        error_out = "Embedded Phong lighting shader is missing required uniform locations.";
        return false;
    }
    shader.locs[SHADER_LOC_VECTOR_VIEW] = loc_view;
    shader.locs[SHADER_LOC_COLOR_DIFFUSE] = loc_diffuse;
    shader.locs[SHADER_LOC_COLOR_AMBIENT] = loc_ambient;

    applyLightingRig(shader, /*studio=*/false);
    out_shader = shader;
    return true;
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
        if (params.ground_shadow) {
            drawGroundShadow(*robot, params.ground_shadow_z, params.studio_lighting,
                             params.show_visuals, params.show_collisions);
        }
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

namespace {

// Parses a compact angle view token of the form "az=<deg>:el=<deg>" (or "el=<deg>:az=<deg>").
bool parseCompactAngleView(const std::string& token, float& az_out, float& el_out) {
    const size_t colon = token.find(':');
    if (colon == std::string::npos || token.find(':', colon + 1) != std::string::npos) {
        return false;
    }
    auto parsePart = [](const std::string& part, std::string& key_out, float& val_out) -> bool {
        const size_t eq = part.find('=');
        if (eq == std::string::npos || eq == 0 || eq + 1 >= part.size()) return false;
        key_out = part.substr(0, eq);
        std::transform(key_out.begin(), key_out.end(), key_out.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        std::istringstream iss(part.substr(eq + 1));
        iss.imbue(std::locale::classic());
        double d = 0.0;
        char extra = '\0';
        if (!(iss >> d) || (iss >> extra) || !std::isfinite(d) ||
            std::abs(d) > static_cast<double>(FLT_MAX)) {
            return false;
        }
        val_out = static_cast<float>(d);
        return true;
    };
    std::string k0;
    std::string k1;
    float v0 = 0.0F;
    float v1 = 0.0F;
    if (!parsePart(token.substr(0, colon), k0, v0) || !parsePart(token.substr(colon + 1), k1, v1)) {
        return false;
    }
    if (k0 == "az" && k1 == "el") {
        az_out = v0;
        el_out = v1;
    } else if (k0 == "el" && k1 == "az") {
        el_out = v0;
        az_out = v1;
    } else {
        return false;
    }
    return el_out >= -90.0F && el_out <= 90.0F;
}

// Maximum byte length permitted for a custom view name in render requests.
constexpr size_t kMaxCustomViewNameBytes = 64;

// Formats a filesystem-safe, readable view token for a spherical (azimuth, elevation) view.
std::string formatAngleViewName(float az_deg, float el_deg) {
    auto fmtNum = [](float v) {
        if (v == 0.0F) v = 0.0F;  // Normalize -0.0f.
        std::string s = fmt::format("{:.6g}", v);
        // Strip '+' from scientific exponents (e.g. 1e+06 -> 1e06) so the token always satisfies
        // isSafeViewFileToken().
        s.erase(std::remove(s.begin(), s.end(), '+'), s.end());
        return s;
    };
    return fmt::format("az{}_el{}", fmtNum(az_deg), fmtNum(el_deg));
}

// Returns true when name is 1..64 printable ASCII bytes (preventing empty headers and
// cross-platform Unicode filename aliasing).
bool isValidViewDisplayName(const std::string& name) {
    if (name.empty() || name.size() > kMaxCustomViewNameBytes) return false;
    for (unsigned char c : name) {
        if (c < 0x20 || c > 0x7E) return false;
    }
    return true;
}

// Returns true when name is a portable ASCII filename token safe to substitute into '{view}'.
bool isSafeViewFileToken(const std::string& name) {
    if (!isValidViewDisplayName(name) || name == "." || name == ".." ||
        name.find("..") != std::string::npos) {
        return false;
    }
    for (unsigned char c : name) {
        const bool ok = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
                        (c >= '0' && c <= '9') || c == '.' || c == '_' || c == '-';
        if (!ok) return false;
    }
    return true;
}

// Returns a copy of s with ASCII uppercase converted to lowercase for portable case-insensitive
// multi-view output collision checks across all platforms.
std::string toLowerAscii(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

// Draws an uppercased ASCII contact-sheet header label clipped strictly inside
// [x, x + max_width_px) x [y, y + max_height_px), truncating with "..." using the exact rendered
// ImageTextEx pixel width so labels never bleed across tile boundaries.
void drawContactSheetLabel(Image& sheet, const std::string& raw_name, int x, int y, int font_size,
                           int max_width_px, int max_height_px, Color color) {
    if (max_width_px <= 0 || max_height_px <= 0) return;
    std::string label;
    label.reserve(std::min(raw_name.size(), kMaxCustomViewNameBytes));
    for (unsigned char c : raw_name) {
        if (label.size() >= kMaxCustomViewNameBytes) break;
        if (c >= 0x20 && c <= 0x7E) {
            label.push_back(static_cast<char>(std::toupper(c)));
        }
    }
    if (label.empty()) return;

    const Font font = GetFontDefault();
    const float fsize = static_cast<float>(font_size);
    ScopedImage text_img;
    text_img.reset(ImageTextEx(font, label.c_str(), fsize, 1.0F, color));
    if (text_img.img.data == nullptr) return;
    if (text_img.img.width > max_width_px) {
        // Estimate a close starting prefix from the rendered ratio, then refine against the exact
        // ImageTextEx width so we never iterate through every single character.
        ScopedImage ellipsis_img;
        ellipsis_img.reset(ImageTextEx(font, "...", fsize, 1.0F, color));
        const bool use_ellipsis =
            (ellipsis_img.img.data != nullptr && ellipsis_img.img.width <= max_width_px);
        const int target_w =
            use_ellipsis ? std::max(0, max_width_px - ellipsis_img.img.width) : max_width_px;
        size_t keep = std::min<size_t>(
            label.size(), static_cast<size_t>((static_cast<double>(label.size()) * target_w) /
                                              std::max(1, text_img.img.width)) +
                              2);
        while (keep > 0) {
            const std::string cand =
                use_ellipsis ? (label.substr(0, keep) + "...") : label.substr(0, keep);
            text_img.reset(ImageTextEx(font, cand.c_str(), fsize, 1.0F, color));
            if (text_img.img.data != nullptr && text_img.img.width <= max_width_px) {
                break;
            }
            --keep;
        }
        if (keep == 0) {
            if (!use_ellipsis) return;
            text_img.reset(ImageTextEx(font, "...", fsize, 1.0F, color));
        }
    }
    if (text_img.img.data == nullptr || text_img.img.width <= 0 || text_img.img.height <= 0) {
        return;
    }
    const int draw_w = std::min(text_img.img.width, max_width_px);
    const int draw_h = std::min(text_img.img.height, max_height_px);
    const Rectangle src_rec{0.0F, 0.0F, static_cast<float>(draw_w), static_cast<float>(draw_h)};
    const Rectangle dst_rec{static_cast<float>(x), static_cast<float>(y),
                            static_cast<float>(draw_w), static_cast<float>(draw_h)};
    ImageDraw(&sheet, text_img.img, src_rec, dst_rec, WHITE);
}

// Resolves args.view_specs or args.views into a normalized vector of RenderViewSpec entries.
// Returns false on any invalid view spec and populates error_out.
bool resolveMultiViewSpecs(const agent::RenderSceneArgs& args,
                           std::vector<agent::RenderViewSpec>& out_specs, std::string& error_out) {
    out_specs.clear();
    if (!args.view_specs && !args.views) return true;

    constexpr size_t kMaxViews = 12;
    std::vector<agent::RenderViewSpec> raw_specs;
    if (args.view_specs) {
        raw_specs = *args.view_specs;
    } else {
        raw_specs.reserve(args.views->size());
        for (const std::string& s : *args.views) {
            agent::RenderViewSpec spec;
            spec.preset = s;
            raw_specs.push_back(std::move(spec));
        }
    }

    if (raw_specs.empty()) {
        error_out = "'views' must be a non-empty array of view names or view specs.";
        return false;
    }
    if (raw_specs.size() > kMaxViews) {
        error_out = fmt::format("'views' supports at most {} views.", kMaxViews);
        return false;
    }

    std::set<std::string> seen;
    out_specs.reserve(raw_specs.size());
    for (size_t i = 0; i < raw_specs.size(); ++i) {
        agent::RenderViewSpec spec = std::move(raw_specs[i]);
        const bool explicit_name = !spec.name.empty();
        if (explicit_name && !isValidViewDisplayName(spec.name)) {
            error_out = fmt::format("views[{}].name must be 1..{} printable ASCII bytes.", i,
                                    kMaxCustomViewNameBytes);
            return false;
        }
        const bool has_preset = !spec.preset.empty();
        const bool has_angles = spec.azimuth_deg.has_value() || spec.elevation_deg.has_value();
        const bool has_eye = spec.eye.has_value();
        const int mode_count = (has_preset ? 1 : 0) + (has_angles ? 1 : 0) + (has_eye ? 1 : 0);
        if (mode_count != 1) {
            error_out = fmt::format(
                "views[{}] must specify exactly one of preset 'view', 'azimuth_deg'/"
                "'elevation_deg', or 'eye'.",
                i);
            return false;
        }
        if (spec.target && !has_eye) {
            error_out = fmt::format("views[{}]: 'target' requires 'eye'.", i);
            return false;
        }
        if (spec.auto_fit && !has_eye) {
            error_out = fmt::format("views[{}]: 'auto_fit' requires 'eye'.", i);
            return false;
        }
        bool auto_angle_name = false;
        if (has_preset) {
            if (!parseCameraPreset(spec.preset).has_value()) {
                float az = 0.0F;
                float el = 0.0F;
                if (!parseCompactAngleView(spec.preset, az, el)) {
                    error_out = fmt::format(
                        "Unknown view preset '{}' in 'views'. Use iso, front, back, left, right, "
                        "top, bottom, or 'az=<deg>:el=<deg>'.",
                        spec.preset);
                    return false;
                }
                spec.azimuth_deg = az;
                spec.elevation_deg = el;
                if (spec.name.empty()) {
                    spec.name = formatAngleViewName(az, el);
                    auto_angle_name = true;
                }
                spec.preset.clear();
            } else if (spec.name.empty()) {
                spec.name = spec.preset;
            }
        } else if (has_angles) {
            const float az = spec.azimuth_deg.value_or(0.0F);
            const float el = spec.elevation_deg.value_or(0.0F);
            if (!std::isfinite(az) || !std::isfinite(el) || el < -90.0F || el > 90.0F) {
                error_out = fmt::format(
                    "views[{}]: 'azimuth_deg' must be finite and 'elevation_deg' must be in "
                    "[-90, 90].",
                    i);
                return false;
            }
            spec.azimuth_deg = az;
            spec.elevation_deg = el;
            if (spec.name.empty()) {
                spec.name = formatAngleViewName(az, el);
                auto_angle_name = true;
            }
        } else if (spec.name.empty()) {
            spec.name = fmt::format("custom_{}", i);
        }
        // Disambiguate auto-generated angle names when distinct angles format identically, while
        // still rejecting duplicate presets or duplicate caller-supplied names.
        if (auto_angle_name && seen.count(spec.name) > 0) {
            bool duplicate_same_angles = false;
            for (const auto& prev : out_specs) {
                if (prev.azimuth_deg && prev.elevation_deg &&
                    *prev.azimuth_deg == *spec.azimuth_deg &&
                    *prev.elevation_deg == *spec.elevation_deg) {
                    duplicate_same_angles = true;
                    break;
                }
            }
            if (!duplicate_same_angles) {
                const std::string base = spec.name;
                for (int suffix = 2;; ++suffix) {
                    const std::string cand = fmt::format("{}_{}", base, suffix);
                    if (seen.count(cand) == 0) {
                        spec.name = cand;
                        break;
                    }
                }
            }
        }
        if (!seen.insert(spec.name).second) {
            error_out = fmt::format("Duplicate view name '{}' in 'views'.", spec.name);
            return false;
        }
        out_specs.push_back(std::move(spec));
    }
    return true;
}

}  // namespace

std::vector<std::string> expandRenderOutputPaths(const agent::RenderSceneArgs& args) {
    if ((!args.views && !args.view_specs) || args.output.find("{view}") == std::string::npos) {
        return {args.output};
    }
    std::vector<agent::RenderViewSpec> specs;
    std::string err;
    if (!resolveMultiViewSpecs(args, specs, err) || specs.empty()) {
        return {};
    }
    std::vector<std::string> paths;
    paths.reserve(specs.size());
    for (const auto& s : specs) {
        if (!isSafeViewFileToken(s.name)) {
            return {};
        }
        paths.push_back(replaceAll(args.output, "{view}", s.name));
    }
    return paths;
}

namespace {

// Computes clip planes for an auto-framed preset view so large models or large ortho heights are
// never silently clipped by raylib's default 1000 m far plane.
void computeAutoClipPlanes(PreparedView& pv, const ops::BoundsInfo& bounds) {
    constexpr double kDefaultNear = 0.01;
    constexpr double kDefaultFar = 1000.0;
    pv.near_clip = kDefaultNear;
    pv.far_clip = kDefaultFar;
    if (!bounds.valid) return;
    const Vector3 forward = Vector3Normalize(Vector3Subtract(pv.cam.target, pv.cam.position));
    double min_z = std::numeric_limits<double>::max();
    double max_z = 0.0;
    forEachBoundsCorner(bounds, [&](const Vector3& corner) {
        const Vector3 rel = Vector3Subtract(corner, pv.cam.position);
        const double z = static_cast<double>(Vector3DotProduct(rel, forward));
        min_z = std::min(min_z, z);
        max_z = std::max(max_z, z);
    });
    if (max_z > kDefaultFar * 0.9) {
        pv.far_clip = max_z * 1.25 + 10.0;
        if (pv.cam.projection == CAMERA_PERSPECTIVE) {
            const double safe_near_cap =
                (min_z > kDefaultNear * 2.0) ? (min_z * 0.5) : kDefaultNear;
            pv.near_clip = std::clamp(pv.far_clip / 100000.0, kDefaultNear, safe_near_cap);
        }
    }
}

// Tight camera-projectable geometry samples collected from visible robot links.
struct FramingSamples {
    // Exact world-space sphere projected analytically during framing and clipping checks.
    struct WorldSphere {
        // World-space sphere center in meters.
        Vector3 center{};
        // Effective world-space sphere radius in meters.
        float radius = 0.0F;
    };
    // Exact world-space cylinder (basis columns + radius/half-length) for analytical ortho
    // support extents and 32-slice + axis-aligned radial cap sampling in perspective views.
    struct WorldCylinder {
        // World-space cylinder center in meters.
        Vector3 center{};
        // Transformed local +X, +Y, and +Z columns of the cylinder's world transform.
        Vector3 axis_x{};
        Vector3 axis_y{};
        Vector3 axis_z{};
        // Cylinder radius in meters.
        float radius = 0.0F;
        // Cylinder half-length along local Z in meters.
        float half_length = 0.0F;
    };
    // Exact world-space spheres from Sphere geometries.
    std::vector<WorldSphere> spheres;
    // Exact world-space cylinders from Cylinder geometries.
    std::vector<WorldCylinder> cylinders;
    // Tight world-space sample points (box and mesh OBB corners).
    std::vector<Vector3> points;
    // Number of active-overlay geometries skipped because local bounds could not be computed.
    size_t skipped_geometries = 0;
    // True if any valid active-overlay geometry overflowed finite float coordinates.
    bool overflowed = false;

    // Returns true when no projectable points, spheres, or cylinders were collected.
    bool empty() const { return spheres.empty() && cylinders.empty() && points.empty(); }
};

// Returns the exact support half-extent of a world-space cylinder along unit direction dir.
double cylinderSupport(const FramingSamples::WorldCylinder& cyl, Vector3 dir) {
    const double dz = std::abs(static_cast<double>(Vector3DotProduct(cyl.axis_z, dir)));
    const double dx = static_cast<double>(Vector3DotProduct(cyl.axis_x, dir));
    const double dy = static_cast<double>(Vector3DotProduct(cyl.axis_y, dir));
    return static_cast<double>(cyl.half_length) * dz +
           static_cast<double>(cyl.radius) * std::hypot(dx, dy);
}

// Collects a link and all of its descendants in the kinematic tree into out.
void collectSubtreeLinks(const urdf::LinkNode* root, std::set<const urdf::LinkNode*>& out) {
    if (!root || !out.insert(root).second) return;
    for (const auto& j : root->children) {
        if (j && j->child) {
            collectSubtreeLinks(j->child.get(), out);
        }
    }
}

// Collects tight per-geometry framing samples from links matching filter_links (or all links when
// null) and active overlays (including self-collision highlighted links' collision geometry).
// When fallback_when_hidden is false, disabling both visuals and collisions produces an empty set
// (reflecting what is actually drawn); when true, falls back to collecting both for camera aim.
FramingSamples collectFramingSamples(const urdf::Robot& robot,
                                     const std::set<const urdf::LinkNode*>* filter_links,
                                     bool show_visuals, bool show_collisions,
                                     const std::set<const urdf::LinkNode*>* colliding_links,
                                     bool fallback_when_hidden = false) {
    FramingSamples out;
    const bool neither_overlay =
        fallback_when_hidden && !show_visuals && !show_collisions && (colliding_links == nullptr);
    const bool use_vis = show_visuals || neither_overlay;
    const bool use_col = show_collisions || neither_overlay;

    auto addGeom = [&](const urdf::Geometry& geom, const std::optional<urdf::Origin>& origin,
                       const Model* loaded, const Matrix& link_world) {
        const Matrix local_mat = origin ? origin->toMatrix() : MatrixIdentity();
        const Matrix world_mat = MatrixMultiply(local_mat, link_world);
        if (const auto* sph = geom.as<urdf::Sphere>()) {
            if (!std::isfinite(sph->radius) || sph->radius <= 0.0F) {
                ++out.skipped_geometries;
                return;
            }
            const Vector3 c = {world_mat.m12, world_mat.m13, world_mat.m14};
            if (!std::isfinite(c.x) || !std::isfinite(c.y) || !std::isfinite(c.z)) {
                out.overflowed = true;
                return;
            }
            const float sx = std::sqrt(world_mat.m0 * world_mat.m0 + world_mat.m1 * world_mat.m1 +
                                       world_mat.m2 * world_mat.m2);
            const float sy = std::sqrt(world_mat.m4 * world_mat.m4 + world_mat.m5 * world_mat.m5 +
                                       world_mat.m6 * world_mat.m6);
            const float sz = std::sqrt(world_mat.m8 * world_mat.m8 + world_mat.m9 * world_mat.m9 +
                                       world_mat.m10 * world_mat.m10);
            const float r = sph->radius * std::max({sx, sy, sz});
            if (std::isfinite(r) && r > 0.0F) {
                out.spheres.push_back({c, r});
            } else {
                out.overflowed = true;
            }
            return;
        }
        if (const auto* cyl = geom.as<urdf::Cylinder>()) {
            if (!std::isfinite(cyl->radius) || cyl->radius <= 0.0F || !std::isfinite(cyl->length) ||
                cyl->length <= 0.0F) {
                ++out.skipped_geometries;
                return;
            }
            const Vector3 c = {world_mat.m12, world_mat.m13, world_mat.m14};
            const Vector3 ax = {world_mat.m0, world_mat.m1, world_mat.m2};
            const Vector3 ay = {world_mat.m4, world_mat.m5, world_mat.m6};
            const Vector3 az = {world_mat.m8, world_mat.m9, world_mat.m10};
            auto finiteV = [](Vector3 v) {
                return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
            };
            if (!finiteV(c) || !finiteV(ax) || !finiteV(ay) || !finiteV(az)) {
                out.overflowed = true;
                return;
            }
            out.cylinders.push_back({c, ax, ay, az, cyl->radius, cyl->length * 0.5F});
            return;
        }
        const urdf::LocalBounds local = urdf::computeGeometryLocalBounds(geom, loaded);
        if (!local.valid) {
            ++out.skipped_geometries;
            return;
        }
        const float xs[2] = {local.min_pt.x, local.max_pt.x};
        const float ys[2] = {local.min_pt.y, local.max_pt.y};
        const float zs[2] = {local.min_pt.z, local.max_pt.z};
        std::array<Vector3, 8> corners{};
        size_t idx = 0;
        for (float x : xs) {
            for (float y : ys) {
                for (float z : zs) {
                    const Vector3 p = Vector3Transform({x, y, z}, world_mat);
                    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
                        out.overflowed = true;
                        return;
                    }
                    corners[idx++] = p;
                }
            }
        }
        out.points.insert(out.points.end(), corners.begin(), corners.end());
    };

    robot.forEveryLink([&](const urdf::LinkNodePtr& link) {
        if (filter_links != nullptr && filter_links->count(link.get()) == 0) return;
        if (use_vis) {
            for (size_t i = 0; i < link->link.visual.size(); ++i) {
                addGeom(link->link.visual[i].geometry, link->link.visual[i].origin,
                        link->visualModel(i), link->w_T_l);
            }
        }
        const bool link_is_highlighted =
            colliding_links != nullptr && colliding_links->count(link.get()) > 0;
        if (use_col || link_is_highlighted) {
            for (size_t i = 0; i < link->link.collision.size(); ++i) {
                addGeom(link->link.collision[i].geometry, link->link.collision[i].origin,
                        link->collisionModel(i), link->w_T_l);
            }
        }
    });
    return out;
}

// Projects framed geometry samples onto the planar ground shadow plane z = z_plane along the
// active key light direction (matching drawGroundShadow) using exact linear projection of boxes,
// meshes, spheres, and cylinders onto WorldCylinder ellipses/cylinders so analytical support
// extents never underestimate the rendered silhouette at any rotation angle.
FramingSamples projectShadowSamples(const FramingSamples& src, float z_plane,
                                    bool studio_lighting) {
    FramingSamples out;
    const Vector3 light_dir =
        Vector3Normalize(studio_lighting ? kStudioKeyDirection : kKeyLightDirection);
    if (light_dir.z <= 0.05F) return out;
    const float kx = -light_dir.x / light_dir.z;
    const float ky = -light_dir.y / light_dir.z;
    const float z_out = z_plane + 0.0005F;
    auto finiteV = [](Vector3 v) {
        return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
    };
    auto projPoint = [&](Vector3 p) -> Vector3 {
        const float dz = p.z - z_plane;
        return {p.x + kx * dz, p.y + ky * dz, z_out};
    };
    auto projVec = [&](Vector3 v) -> Vector3 { return {v.x + kx * v.z, v.y + ky * v.z, 0.0F}; };

    out.points.reserve(src.points.size());
    for (const Vector3& p : src.points) {
        const Vector3 q = projPoint(p);
        if (finiteV(q)) {
            out.points.push_back(q);
        } else {
            out.overflowed = true;
        }
    }

    // Orthonormal basis perpendicular to light_dir spans each sphere's exact silhouette circle;
    // projecting that circle onto z = z_plane gives an exact flat ellipse (WorldCylinder with
    // half_len = 0).
    const Vector3 ref =
        (std::abs(light_dir.z) < 0.9F) ? Vector3{0.0F, 0.0F, 1.0F} : Vector3{1.0F, 0.0F, 0.0F};
    const Vector3 lu = Vector3Normalize(Vector3CrossProduct(light_dir, ref));
    const Vector3 lu_p = projVec(lu);
    const Vector3 lv_p = projVec(Vector3CrossProduct(light_dir, lu));
    out.cylinders.reserve(src.spheres.size() + src.cylinders.size());
    for (const auto& sph : src.spheres) {
        const Vector3 cp = projPoint(sph.center);
        if (finiteV(cp) && finiteV(lu_p) && finiteV(lv_p)) {
            out.cylinders.push_back({cp, lu_p, lv_p, {0.0F, 0.0F, 0.0F}, sph.radius, 0.0F});
        } else {
            out.overflowed = true;
        }
    }
    for (const auto& cyl : src.cylinders) {
        const Vector3 cp = projPoint(cyl.center);
        const Vector3 axp = projVec(cyl.axis_x);
        const Vector3 ayp = projVec(cyl.axis_y);
        const Vector3 azp = projVec(cyl.axis_z);
        if (finiteV(cp) && finiteV(axp) && finiteV(ayp) && finiteV(azp)) {
            out.cylinders.push_back({cp, axp, ayp, azp, cyl.radius, cyl.half_length});
        } else {
            out.overflowed = true;
        }
    }
    return out;
}

// Computes an overflow-safe double-precision AABB (BoundsInfo) from collected framing samples.
ops::BoundsInfo framingSamplesBounds(const FramingSamples& samples) {
    ops::BoundsInfo out;
    out.skipped_geometries = samples.skipped_geometries;
    if (samples.empty()) return out;
    double mn_x = std::numeric_limits<double>::infinity();
    double mn_y = std::numeric_limits<double>::infinity();
    double mn_z = std::numeric_limits<double>::infinity();
    double mx_x = -std::numeric_limits<double>::infinity();
    double mx_y = -std::numeric_limits<double>::infinity();
    double mx_z = -std::numeric_limits<double>::infinity();
    auto expand = [&](double lo_x, double lo_y, double lo_z, double hi_x, double hi_y,
                      double hi_z) {
        mn_x = std::min(mn_x, lo_x);
        mn_y = std::min(mn_y, lo_y);
        mn_z = std::min(mn_z, lo_z);
        mx_x = std::max(mx_x, hi_x);
        mx_y = std::max(mx_y, hi_y);
        mx_z = std::max(mx_z, hi_z);
    };
    for (const Vector3& p : samples.points) {
        expand(p.x, p.y, p.z, p.x, p.y, p.z);
    }
    for (const auto& sph : samples.spheres) {
        const double r = sph.radius;
        expand(static_cast<double>(sph.center.x) - r, static_cast<double>(sph.center.y) - r,
               static_cast<double>(sph.center.z) - r, static_cast<double>(sph.center.x) + r,
               static_cast<double>(sph.center.y) + r, static_cast<double>(sph.center.z) + r);
    }
    for (const auto& cyl : samples.cylinders) {
        const double hx = cylinderSupport(cyl, {1.0F, 0.0F, 0.0F});
        const double hy = cylinderSupport(cyl, {0.0F, 1.0F, 0.0F});
        const double hz = cylinderSupport(cyl, {0.0F, 0.0F, 1.0F});
        expand(static_cast<double>(cyl.center.x) - hx, static_cast<double>(cyl.center.y) - hy,
               static_cast<double>(cyl.center.z) - hz, static_cast<double>(cyl.center.x) + hx,
               static_cast<double>(cyl.center.y) + hy, static_cast<double>(cyl.center.z) + hz);
    }
    const double cx = 0.5 * (mn_x + mx_x);
    const double cy = 0.5 * (mn_y + mx_y);
    const double cz = 0.5 * (mn_z + mx_z);
    const double sx = mx_x - mn_x;
    const double sy = mx_y - mn_y;
    const double sz = mx_z - mn_z;
    auto fitsFloat = [](double v) {
        return std::isfinite(v) && std::abs(v) <= static_cast<double>(FLT_MAX);
    };
    if (!fitsFloat(mn_x) || !fitsFloat(mn_y) || !fitsFloat(mn_z) || !fitsFloat(mx_x) ||
        !fitsFloat(mx_y) || !fitsFloat(mx_z) || !fitsFloat(cx) || !fitsFloat(cy) ||
        !fitsFloat(cz) || !fitsFloat(sx) || !fitsFloat(sy) || !fitsFloat(sz)) {
        return out;
    }
    out.min_pt = {static_cast<float>(mn_x), static_cast<float>(mn_y), static_cast<float>(mn_z)};
    out.max_pt = {static_cast<float>(mx_x), static_cast<float>(mx_y), static_cast<float>(mx_z)};
    out.center = {static_cast<float>(cx), static_cast<float>(cy), static_cast<float>(cz)};
    out.size = {static_cast<float>(sx), static_cast<float>(sy), static_cast<float>(sz)};
    out.valid = true;
    return out;
}

// Projects per-geometry tight samples into normalized viewport coordinates [0, 1] x [0, 1]
// (origin top-left) and detects viewport-edge, near-plane, and far-plane clipping without
// whole-robot AABB corner inflation.
FramingReport computeFramingReport(const Camera& cam, float aspect, const FramingSamples& samples,
                                   double near_clip, double far_clip) {
    FramingReport rep;
    if (samples.empty()) return rep;

    const Vector3 forward_raw = Vector3Subtract(cam.target, cam.position);
    const float forward_len = Vector3Length(forward_raw);
    if (!std::isfinite(forward_len) || forward_len <= 1e-6F) {
        rep.clipped_edges.emplace_back("unprojectable");
        rep.clipped = true;
        return rep;
    }
    const Vector3 forward = Vector3Scale(forward_raw, 1.0F / forward_len);
    const Vector3 right_raw = Vector3CrossProduct(forward, cam.up);
    const float right_len = Vector3Length(right_raw);
    if (!std::isfinite(right_len) || right_len <= 1e-6F) {
        rep.clipped_edges.emplace_back("unprojectable");
        rep.clipped = true;
        return rep;
    }
    const Vector3 right = Vector3Scale(right_raw, 1.0F / right_len);
    const Vector3 cam_up = Vector3CrossProduct(right, forward);

    bool any_projected = false;
    bool clipped_near = false;
    bool clipped_far = false;
    const double aspect_d = static_cast<double>(aspect);
    const double tan_half_fov = std::tan((static_cast<double>(cam.fovy) * DEG2RAD) * 0.5);
    const double ortho_half_h = static_cast<double>(cam.fovy) * 0.5;
    const double ortho_half_w = ortho_half_h * aspect_d;
    constexpr double kMinHalfExtent = 1e-12;

    auto expandUv = [&](float u0, float u1, float v0, float v1) {
        if (!any_projected) {
            rep.u_min = u0;
            rep.u_max = u1;
            rep.v_min = v0;
            rep.v_max = v1;
            any_projected = true;
        } else {
            rep.u_min = std::min(rep.u_min, u0);
            rep.u_max = std::max(rep.u_max, u1);
            rep.v_min = std::min(rep.v_min, v0);
            rep.v_max = std::max(rep.v_max, v1);
        }
    };

    auto projectPoint = [&](const Vector3& pt) {
        const Vector3 rel = Vector3Subtract(pt, cam.position);
        const double x_cam = static_cast<double>(Vector3DotProduct(rel, right));
        const double y_cam = static_cast<double>(Vector3DotProduct(rel, cam_up));
        const double z_cam = static_cast<double>(Vector3DotProduct(rel, forward));
        if (z_cam <= near_clip) {
            clipped_near = true;
            return;
        }
        if (z_cam >= far_clip) {
            clipped_far = true;
        }
        const double half_h =
            (cam.projection == CAMERA_ORTHOGRAPHIC) ? ortho_half_h : (z_cam * tan_half_fov);
        const double half_w =
            (cam.projection == CAMERA_ORTHOGRAPHIC) ? ortho_half_w : (half_h * aspect_d);
        if (half_h <= kMinHalfExtent || half_w <= kMinHalfExtent) return;
        const float su = static_cast<float>(0.5 + 0.5 * (x_cam / half_w));
        const float sv = static_cast<float>(0.5 - 0.5 * (y_cam / half_h));
        if (!std::isfinite(su) || !std::isfinite(sv)) return;
        expandUv(su, su, sv, sv);
    };

    for (const Vector3& pt : samples.points) {
        projectPoint(pt);
    }

    for (const auto& cyl : samples.cylinders) {
        if (cam.projection == CAMERA_ORTHOGRAPHIC) {
            const Vector3 rel = Vector3Subtract(cyl.center, cam.position);
            const double xc = static_cast<double>(Vector3DotProduct(rel, right));
            const double yc = static_cast<double>(Vector3DotProduct(rel, cam_up));
            const double zc = static_cast<double>(Vector3DotProduct(rel, forward));
            const double rx = cylinderSupport(cyl, right);
            const double ry = cylinderSupport(cyl, cam_up);
            const double rz = cylinderSupport(cyl, forward);
            if (zc - rz <= near_clip) {
                clipped_near = true;
                if (zc + rz <= near_clip) continue;
            }
            if (zc + rz >= far_clip) {
                clipped_far = true;
            }
            if (ortho_half_h <= kMinHalfExtent || ortho_half_w <= kMinHalfExtent) continue;
            const float u0 = static_cast<float>(0.5 + 0.5 * ((xc - rx) / ortho_half_w));
            const float u1 = static_cast<float>(0.5 + 0.5 * ((xc + rx) / ortho_half_w));
            const float v0 = static_cast<float>(0.5 - 0.5 * ((yc + ry) / ortho_half_h));
            const float v1 = static_cast<float>(0.5 - 0.5 * ((yc - ry) / ortho_half_h));
            if (!std::isfinite(u0) || !std::isfinite(u1) || !std::isfinite(v0) ||
                !std::isfinite(v1)) {
                continue;
            }
            expandUv(u0, u1, v0, v1);
        } else {
            // Exact analytical perspective bounds for a WorldCylinder (both 3D cylinders and
            // flat projected shadow ellipses): linear-fractional extrema x/z and y/z on each
            // cap ellipse P(t) = c + u*cos(t) + v*sin(t) satisfy A*cos(t) + B*sin(t) + D = 0.
            const Vector3 rel_c = Vector3Subtract(cyl.center, cam.position);
            const double zc = static_cast<double>(Vector3DotProduct(rel_c, forward));
            const double rz = cylinderSupport(cyl, forward);
            if (zc - rz <= near_clip) {
                clipped_near = true;
                if (zc + rz <= near_clip) continue;
            }
            if (zc + rz >= far_clip) {
                clipped_far = true;
            }
            const double th_y = tan_half_fov;
            const double th_x = th_y * aspect_d;
            if (th_y <= kMinHalfExtent || th_x <= kMinHalfExtent) continue;

            const double r_d = static_cast<double>(cyl.radius);
            const double hl_d = static_cast<double>(cyl.half_length);
            const double ux = r_d * static_cast<double>(Vector3DotProduct(cyl.axis_x, right));
            const double uy = r_d * static_cast<double>(Vector3DotProduct(cyl.axis_x, cam_up));
            const double uz = r_d * static_cast<double>(Vector3DotProduct(cyl.axis_x, forward));
            const double vx = r_d * static_cast<double>(Vector3DotProduct(cyl.axis_y, right));
            const double vy = r_d * static_cast<double>(Vector3DotProduct(cyl.axis_y, cam_up));
            const double vz = r_d * static_cast<double>(Vector3DotProduct(cyl.axis_y, forward));
            const double zx = hl_d * static_cast<double>(Vector3DotProduct(cyl.axis_z, right));
            const double zy = hl_d * static_cast<double>(Vector3DotProduct(cyl.axis_z, cam_up));
            const double zz = hl_d * static_cast<double>(Vector3DotProduct(cyl.axis_z, forward));
            const double base_x = static_cast<double>(Vector3DotProduct(rel_c, right));
            const double base_y = static_cast<double>(Vector3DotProduct(rel_c, cam_up));
            const double z_rad = std::hypot(uz, vz);

            auto projectCamCoord = [&](double x_c, double y_c, double z_c) {
                if (z_c < near_clip - 1e-9) return;
                const double z_eff = std::max(z_c, near_clip);
                const float su = static_cast<float>(0.5 + 0.5 * (x_c / (z_eff * th_x)));
                const float sv = static_cast<float>(0.5 - 0.5 * (y_c / (z_eff * th_y)));
                if (std::isfinite(su) && std::isfinite(sv)) {
                    expandUv(su, su, sv, sv);
                }
            };

            const int cap_count = (cyl.half_length > 0.0F) ? 2 : 1;
            for (int ci = 0; ci < cap_count; ++ci) {
                const double s = (cap_count == 1) ? 0.0 : ((ci == 0) ? -1.0 : 1.0);
                const double cx = base_x + s * zx;
                const double cy = base_y + s * zy;
                const double cz = zc + s * zz;
                if (cz + z_rad < near_clip - 1e-9) continue;

                auto evalAngle = [&](double theta) {
                    const double ct = std::cos(theta);
                    const double st = std::sin(theta);
                    projectCamCoord(cx + ux * ct + vx * st, cy + uy * ct + vy * st,
                                    cz + uz * ct + vz * st);
                };
                auto evalAxisExtrema = [&](double ca, double ua, double va) {
                    const double a_coef = va * cz - ca * vz;
                    const double b_coef = ca * uz - ua * cz;
                    const double d_coef = va * uz - ua * vz;
                    const double r_coef = std::hypot(a_coef, b_coef);
                    if (r_coef > 1e-12 && std::abs(d_coef) <= r_coef + 1e-12) {
                        const double phi = std::atan2(b_coef, a_coef);
                        const double alpha = std::acos(std::clamp(-d_coef / r_coef, -1.0, 1.0));
                        evalAngle(phi + alpha);
                        evalAngle(phi - alpha);
                    }
                };
                evalAngle(0.0);
                evalAxisExtrema(cx, ux, vx);
                evalAxisExtrema(cy, uy, vy);
                if (cz - z_rad < near_clip && z_rad > 1e-12) {
                    const double phi_z = std::atan2(vz, uz);
                    const double alpha_z =
                        std::acos(std::clamp((near_clip - cz) / z_rad, -1.0, 1.0));
                    evalAngle(phi_z + alpha_z);
                    evalAngle(phi_z - alpha_z);
                }
            }
            // When a 3D cylinder straddles the near plane, evaluate the exact analytical X and Y
            // extrema of the barrel cross-section at z = near_clip (constrained to |s(theta)| <=
            // 1; the boundary endpoints s(theta) = +/-1 are already evaluated by the cap loop).
            if (cyl.half_length > 0.0F && zc - rz <= near_clip && zc + rz > near_clip &&
                std::abs(zz) > 1e-12) {
                auto evalBarrelAngle = [&](double theta) {
                    const double ct = std::cos(theta);
                    const double st = std::sin(theta);
                    const double z_mid = zc + uz * ct + vz * st;
                    const double s = (near_clip - z_mid) / zz;
                    if (s >= -1.0 - 1e-9 && s <= 1.0 + 1e-9) {
                        const double sc = std::clamp(s, -1.0, 1.0);
                        projectCamCoord(base_x + ux * ct + vx * st + sc * zx,
                                        base_y + uy * ct + vy * st + sc * zy, near_clip);
                    }
                };
                const double ax = ux - (uz / zz) * zx;
                const double bx = vx - (vz / zz) * zx;
                const double ay = uy - (uz / zz) * zy;
                const double by = vy - (vz / zz) * zy;
                evalBarrelAngle(0.0);
                if (std::hypot(ax, bx) > 1e-12) {
                    const double tx = std::atan2(bx, ax);
                    evalBarrelAngle(tx);
                    evalBarrelAngle(tx + PI);
                }
                if (std::hypot(ay, by) > 1e-12) {
                    const double ty = std::atan2(by, ay);
                    evalBarrelAngle(ty);
                    evalBarrelAngle(ty + PI);
                }
            }
        }
    }

    for (const auto& sph : samples.spheres) {
        const Vector3 rel = Vector3Subtract(sph.center, cam.position);
        const double xc = static_cast<double>(Vector3DotProduct(rel, right));
        const double yc = static_cast<double>(Vector3DotProduct(rel, cam_up));
        const double zc = static_cast<double>(Vector3DotProduct(rel, forward));
        const double r = static_cast<double>(sph.radius);
        if (zc - r <= near_clip) {
            clipped_near = true;
            if (zc + r <= near_clip) continue;
        }
        if (zc + r >= far_clip) {
            clipped_far = true;
        }
        if (cam.projection == CAMERA_ORTHOGRAPHIC) {
            if (ortho_half_h <= kMinHalfExtent || ortho_half_w <= kMinHalfExtent) continue;
            const float u0 = static_cast<float>(0.5 + 0.5 * ((xc - r) / ortho_half_w));
            const float u1 = static_cast<float>(0.5 + 0.5 * ((xc + r) / ortho_half_w));
            const float v0 = static_cast<float>(0.5 - 0.5 * ((yc + r) / ortho_half_h));
            const float v1 = static_cast<float>(0.5 - 0.5 * ((yc - r) / ortho_half_h));
            if (!std::isfinite(u0) || !std::isfinite(u1) || !std::isfinite(v0) ||
                !std::isfinite(v1)) {
                continue;
            }
            expandUv(u0, u1, v0, v1);
        } else {
            const double th_y = tan_half_fov;
            const double th_x = th_y * aspect_d;
            if (th_y <= kMinHalfExtent || th_x <= kMinHalfExtent) continue;
            // Computes the exact tangent slopes x/z (or y/z) of the two lines from the origin
            // tangent to a 2D circle at (c, z) with radius rad; requires the sphere to lie
            // strictly in front of the camera plane (z > rad) and outside the camera origin.
            auto sphereTanBounds = [](double c, double z, double rad, double& t_min,
                                      double& t_max) -> bool {
                const double d2 = c * c + z * z;
                const double r2 = rad * rad;
                if (z <= rad || d2 <= r2) return false;
                const double denom = z * z - r2;
                const double disc = rad * std::sqrt(d2 - r2);
                t_min = (c * z - disc) / denom;
                t_max = (c * z + disc) / denom;
                return true;
            };
            double tx0 = 0.0;
            double tx1 = 0.0;
            double ty0 = 0.0;
            double ty1 = 0.0;
            if (sphereTanBounds(xc, zc, r, tx0, tx1) && sphereTanBounds(yc, zc, r, ty0, ty1)) {
                const float u0 = static_cast<float>(0.5 + 0.5 * (tx0 / th_x));
                const float u1 = static_cast<float>(0.5 + 0.5 * (tx1 / th_x));
                const float v0 = static_cast<float>(0.5 - 0.5 * (ty1 / th_y));
                const float v1 = static_cast<float>(0.5 - 0.5 * (ty0 / th_y));
                if (std::isfinite(u0) && std::isfinite(u1) && std::isfinite(v0) &&
                    std::isfinite(v1)) {
                    expandUv(u0, u1, v0, v1);
                }
            }
        }
    }

    rep.has_screen_bounds = any_projected;
    rep.valid = any_projected || clipped_near || clipped_far;
    constexpr float kClipEps = 1e-4F;
    if (any_projected) {
        if (rep.u_min < -kClipEps) rep.clipped_edges.emplace_back("left");
        if (rep.u_max > 1.0F + kClipEps) rep.clipped_edges.emplace_back("right");
        if (rep.v_min < -kClipEps) rep.clipped_edges.emplace_back("top");
        if (rep.v_max > 1.0F + kClipEps) rep.clipped_edges.emplace_back("bottom");
    }
    if (clipped_near) rep.clipped_edges.emplace_back("near");
    if (clipped_far) rep.clipped_edges.emplace_back("far");
    if (!rep.valid) {
        // Non-empty scene could not be projected (e.g. degenerate extreme scale): never certify it
        // as unclipped.
        rep.clipped_edges.emplace_back("unprojectable");
    }
    rep.clipped = !rep.clipped_edges.empty();
    return rep;
}

// Validates that all output paths end with .png, do not alias each other (including case-folded
// collisions on case-insensitive platforms), are not directories, and obey the overwrite flag.
std::optional<agent::HookResult> validateRenderOutputPaths(
    const std::vector<std::string>& output_paths, bool overwrite) {
    auto normalizedForCollision = [](const std::string& p) -> std::string {
        std::error_code ec;
        std::filesystem::path fp = std::filesystem::absolute(std::filesystem::path(p), ec);
        std::string norm = (ec ? std::filesystem::path(p) : fp).lexically_normal().string();
        return toLowerAscii(std::move(norm));
    };
    std::vector<std::string> norm_paths;
    norm_paths.reserve(output_paths.size());
    for (size_t i = 0; i < output_paths.size(); ++i) {
        const std::string& p = output_paths[i];
        if (!hasPngExtension(p)) {
            return hookErr("invalid_argument", "Render 'output' must have a .png extension.",
                           "output");
        }
        const std::string norm_p = normalizedForCollision(p);
        for (size_t j = 0; j < i; ++j) {
            if (editor::pathsReferToSameFile(output_paths[j], p) || norm_paths[j] == norm_p) {
                return hookErr(
                    "invalid_argument",
                    fmt::format("Multiple views resolve to the same output path '{}'.", p),
                    "output");
            }
        }
        norm_paths.push_back(norm_p);
        std::error_code ec;
        const bool out_exists = std::filesystem::exists(p, ec);
        if (ec) {
            return hookErr(
                "render_failed",
                fmt::format("Could not inspect render destination '{}': {}", p, ec.message()),
                "output");
        }
        if (out_exists) {
            if (std::filesystem::is_directory(p, ec) && !ec) {
                return hookErr("invalid_argument",
                               fmt::format("Render destination '{}' is a directory.", p), "output");
            }
            if (!overwrite) {
                return hookErr("file_exists",
                               fmt::format("Render destination '{}' already exists; pass "
                                           "overwrite=true to replace it.",
                                           p),
                               "output");
            }
        }
    }
    return std::nullopt;
}

// Translates requested overlay names and background color into SceneRenderParams and computes
// self-collision link highlights when "self-collisions" is requested.
std::optional<agent::HookResult> configureRenderOverlays(const urdf::Robot& robot,
                                                         const agent::RenderSceneArgs& args,
                                                         PreparedRender& out) {
    out.opts = SceneRenderParams{};
    out.opts.show_collisions = false;
    out.opts.studio_lighting = (args.lighting == "studio");
    out.opts.ground_shadow = args.ground_shadow;
    if (args.background) {
        out.opts.background = *args.background;
    } else if (out.opts.studio_lighting) {
        out.opts.background = kStudioDefaultBackground;
    }
    out.highlight_self_collisions = false;
    out.colliding_links.clear();
    if (!args.overlays) return std::nullopt;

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
            const auto rep = urdf::detectSelfCollisionsDetailed(robot);
            for (const auto& pair : rep.pairs) {
                if (pair.link_a) out.colliding_links.insert(pair.link_a.get());
                if (pair.link_b) out.colliding_links.insert(pair.link_b.get());
            }
            out.highlight_self_collisions = true;
        } else {
            return hookErr("invalid_argument", fmt::format("Unknown overlay '{}'.", s), "overlays");
        }
    }
    return std::nullopt;
}

}  // namespace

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
    if (!std::isfinite(args.margin) || args.margin < 0.0F || args.margin >= 0.45F) {
        return hookErr("invalid_argument", "'margin' must be a finite number in [0.0, 0.45).",
                       "margin");
    }
    if (args.ortho_height && (!std::isfinite(*args.ortho_height) || *args.ortho_height <= 0.0F)) {
        return hookErr("invalid_argument", "'ortho_height' must be a positive finite number.",
                       "ortho_height");
    }
    if (args.fov_deg &&
        (!std::isfinite(*args.fov_deg) || *args.fov_deg <= 1.0F || *args.fov_deg >= 170.0F)) {
        return hookErr("invalid_argument", "'fov_deg' must be between 1 and 170 degrees.",
                       "fov_deg");
    }
    if (args.ortho_height && args.projection != "ortho") {
        return hookErr("invalid_argument", "'ortho_height' requires orthographic projection.",
                       "ortho_height");
    }
    if (args.fov_deg && args.projection != "persp") {
        return hookErr("invalid_argument", "'fov_deg' requires perspective projection.", "fov_deg");
    }
    if (args.lighting != "default" && args.lighting != "studio") {
        return hookErr("invalid_argument", "'lighting' must be 'default' or 'studio'.", "lighting");
    }
    if (args.focus_link && args.focus_joint) {
        return hookErr("invalid_argument", "'focus' and 'focus_joint' cannot both be specified.",
                       "focus_joint");
    }
    if (args.focus_subtree && !args.focus_link && !args.focus_joint) {
        return hookErr("invalid_argument", "'focus_subtree' requires 'focus' or 'focus_joint'.",
                       "focus_subtree");
    }
    if (args.frame_shadow && !args.ground_shadow) {
        return hookErr("invalid_argument", "'frame_shadow' requires 'ground_shadow' to be true.",
                       "frame_shadow");
    }
    const bool has_angles = args.azimuth_deg.has_value() || args.elevation_deg.has_value();
    if (has_angles) {
        const float az = args.azimuth_deg.value_or(0.0F);
        const float el = args.elevation_deg.value_or(0.0F);
        if (!std::isfinite(az)) {
            return hookErr("invalid_argument", "'azimuth_deg' must be a finite number.",
                           "azimuth_deg");
        }
        if (!std::isfinite(el) || el < -90.0F || el > 90.0F) {
            return hookErr("invalid_argument", "'elevation_deg' must be in [-90, 90] degrees.",
                           "elevation_deg");
        }
        if (args.eye) {
            return hookErr("invalid_argument",
                           "'azimuth_deg'/'elevation_deg' cannot be combined with 'eye'.",
                           "azimuth_deg");
        }
        if (args.explicit_view) {
            return hookErr("invalid_argument",
                           "'azimuth_deg'/'elevation_deg' cannot be combined with 'view'.", "view");
        }
    }
    if (args.target && !args.eye) {
        return hookErr("invalid_argument", "'target' requires 'eye'.", "target");
    }
    if (args.auto_fit && !args.eye) {
        return hookErr("invalid_argument", "'auto_fit' requires 'eye'.", "auto_fit");
    }
    if (args.explicit_view && args.eye) {
        return hookErr("invalid_argument", "'view' cannot be combined with 'eye'.", "view");
    }

    out.views.clear();
    out.warnings.clear();
    out.grid_cols = 1;
    out.grid_rows = 1;
    out.tile_width = args.width;
    out.tile_height = args.height;
    out.label_bar_height = 0;
    out.render_tile_height = args.height;
    out.mode = RenderMode::kSingle;

    std::vector<agent::RenderViewSpec> requested_views;
    const bool is_multi_view = args.views.has_value() || args.view_specs.has_value();
    if (is_multi_view) {
        if (args.eye) {
            return hookErr("invalid_argument", "'views' cannot be combined with 'eye'.", "views");
        }
        if (has_angles) {
            return hookErr(
                "invalid_argument",
                "'views' cannot be combined with top-level 'azimuth_deg'/'elevation_deg'.",
                "views");
        }
        if (args.explicit_view) {
            return hookErr("invalid_argument", "'views' cannot be combined with 'view'.", "views");
        }
        std::string view_err;
        if (!resolveMultiViewSpecs(args, requested_views, view_err)) {
            return hookErr("invalid_argument", view_err, "views");
        }

        if (args.output.find("{view}") != std::string::npos) {
            for (const auto& spec : requested_views) {
                if (!isSafeViewFileToken(spec.name)) {
                    return hookErr("invalid_argument",
                                   fmt::format("View name '{}' is not a valid filename token for "
                                               "'{{view}}' output.",
                                               spec.name),
                                   "views");
                }
            }
            out.mode = RenderMode::kFiles;
        } else {
            out.mode = RenderMode::kContactSheet;
            if (!args.explicit_size) {
                out.tile_width = 640;
                out.tile_height = 480;
            }
            const int n = static_cast<int>(requested_views.size());
            out.grid_cols = (n <= 3) ? n : (n <= 4 ? 2 : (n <= 6 ? 3 : 4));
            out.grid_rows = (n + out.grid_cols - 1) / out.grid_cols;
            const int sheet_w = out.grid_cols * out.tile_width;
            const int sheet_h = out.grid_rows * out.tile_height;
            if (sheet_w > agent::kMaxRenderDim || sheet_h > agent::kMaxRenderDim) {
                return hookErr(
                    "invalid_argument",
                    fmt::format("Contact sheet dimensions {}x{} exceed maximum {}x{}; reduce "
                                "tile width/height or include '{{view}}' in output for separate "
                                "files.",
                                sheet_w, sheet_h, agent::kMaxRenderDim, agent::kMaxRenderDim),
                    "width");
            }
            if (args.show_labels) {
                const int font_size = std::clamp(out.tile_height / 24, 10, 22);
                const int pad_y = std::max(2, font_size / 5);
                out.label_bar_height = font_size + 2 * pad_y;
            }
            out.render_tile_height = out.tile_height - out.label_bar_height;
        }
    }

    const bool can_ssaa = (out.tile_width * 2 <= agent::kMaxRenderDim &&
                           out.render_tile_height * 2 <= agent::kMaxRenderDim);
    if (args.supersample.has_value()) {
        if (*args.supersample && !can_ssaa) {
            return hookErr(
                "invalid_argument",
                fmt::format("2x supersampling requires tile dimensions <= {}x{} (got {}x{}).",
                            agent::kMaxRenderDim / 2, agent::kMaxRenderDim / 2, out.tile_width,
                            out.tile_height),
                "supersample");
        }
        out.supersample_factor = *args.supersample ? 2 : 1;
    } else {
        out.supersample_factor = can_ssaa ? 2 : 1;
    }

    const std::vector<std::string> output_paths = expandRenderOutputPaths(args);
    if (auto err = validateRenderOutputPaths(output_paths, args.overwrite)) {
        return err;
    }

    if (auto err = configureRenderOverlays(*robot, args, out)) {
        return err;
    }

    std::set<const urdf::LinkNode*> filter_links;
    const std::set<const urdf::LinkNode*>* filter_ptr = nullptr;
    std::optional<Vector3> joint_focus_origin;
    out.framing_scope = "robot";
    out.focus_link.reset();
    out.focus_joint.reset();
    if (args.focus_link) {
        auto focus_res = ops::findLinkStrict(*robot, *args.focus_link);
        if (!focus_res.ok || !focus_res.value) {
            return hookErr(focus_res.error.code, focus_res.error.message, "focus");
        }
        const urdf::LinkNode* target_link = focus_res.value->get();
        if (args.focus_subtree) {
            collectSubtreeLinks(target_link, filter_links);
            out.framing_scope = "link_subtree";
        } else {
            filter_links.insert(target_link);
            out.framing_scope = "link";
        }
        filter_ptr = &filter_links;
        out.focus_link = target_link->link.name;
    } else if (args.focus_joint) {
        auto j_res = ops::findJointStrict(*robot, *args.focus_joint);
        if (!j_res.ok || !j_res.value) {
            return hookErr(j_res.error.code, j_res.error.message, "focus_joint");
        }
        auto j_tf = ops::getJointTransform(*robot, *args.focus_joint);
        if (!j_tf.ok || !j_tf.value) {
            return hookErr(j_tf.error.code, j_tf.error.message, "focus_joint");
        }
        joint_focus_origin = j_tf.value->xyz;
        const urdf::LinkNode* child_link = (*j_res.value)->child.get();
        if (child_link) {
            if (args.focus_subtree) {
                collectSubtreeLinks(child_link, filter_links);
                out.framing_scope = "joint_subtree";
            } else {
                filter_links.insert(child_link);
                out.framing_scope = "joint_child";
            }
            out.focus_link = child_link->link.name;
        } else {
            out.framing_scope = args.focus_subtree ? "joint_subtree" : "joint_child";
        }
        filter_ptr = &filter_links;
        out.focus_joint = (*j_res.value)->joint.name;
    }
    // Visible geometry actually drawn in the framed scope (used for clipping & validity gates).
    FramingSamples geom_samples =
        collectFramingSamples(*robot, filter_ptr, out.opts.show_visuals, out.opts.show_collisions,
                              out.highlight_self_collisions ? &out.colliding_links : nullptr,
                              /*fallback_when_hidden=*/false);
    FramingSamples samples = geom_samples;

    // Camera-placement samples may fall back to hidden geometry (e.g. overlays=["frames"]) or a
    // synthetic box around an empty joint pivot without falsely certifying visible geometry.
    FramingSamples fit_samples = samples;
    if (fit_samples.empty() && !out.opts.show_visuals && !out.opts.show_collisions &&
        !out.highlight_self_collisions) {
        fit_samples = collectFramingSamples(*robot, filter_ptr, /*show_visuals=*/true,
                                            /*show_collisions=*/true, nullptr,
                                            /*fallback_when_hidden=*/false);
    }
    if (joint_focus_origin) {
        const bool joint_needs_fallback_box = fit_samples.empty();
        fit_samples.points.push_back(*joint_focus_origin);
        if (joint_needs_fallback_box) {
            constexpr float kJointFallbackHalf = 0.15F;
            const float signs[2] = {-kJointFallbackHalf, kJointFallbackHalf};
            for (float dx : signs) {
                for (float dy : signs) {
                    for (float dz : signs) {
                        fit_samples.points.push_back({joint_focus_origin->x + dx,
                                                      joint_focus_origin->y + dy,
                                                      joint_focus_origin->z + dz});
                    }
                }
            }
        }
    }
    const ops::BoundsInfo robot_scope_bounds = framingSamplesBounds(fit_samples);
    if (samples.overflowed || fit_samples.overflowed ||
        (!fit_samples.empty() && !robot_scope_bounds.valid)) {
        return hookErr("invalid_argument", "Framed scene bounds overflow finite float range.");
    }
    FramingSamples shadow_samples;
    if (out.opts.ground_shadow) {
        // Compute ground plane consistently from the full-scene geometry that drawGroundShadow()
        // actually projects (never mixing in hidden collision boxes during focused renders).
        const bool shadow_use_vis = out.opts.show_visuals || !out.opts.show_collisions;
        const bool geom_matches_full_shadow =
            (filter_ptr == nullptr && shadow_use_vis == out.opts.show_visuals &&
             !out.opts.show_collisions && !out.highlight_self_collisions);
        const FramingSamples full_shadow_src =
            geom_matches_full_shadow
                ? geom_samples
                : collectFramingSamples(*robot, /*filter_links=*/nullptr, shadow_use_vis,
                                        !shadow_use_vis, nullptr, /*fallback_when_hidden=*/false);
        const ops::BoundsInfo full_shadow_bounds = framingSamplesBounds(full_shadow_src);
        if (full_shadow_src.overflowed || (!full_shadow_src.empty() && !full_shadow_bounds.valid)) {
            return hookErr("invalid_argument", "Ground shadow bounds overflow finite float range.");
        }
        out.opts.ground_shadow_z =
            full_shadow_bounds.valid ? std::min(0.0F, full_shadow_bounds.min_pt.z) : 0.0F;

        const FramingSamples shadow_src =
            (filter_ptr == nullptr)
                ? full_shadow_src
                : collectFramingSamples(*robot, filter_ptr, shadow_use_vis, !shadow_use_vis,
                                        nullptr, /*fallback_when_hidden=*/false);
        shadow_samples =
            projectShadowSamples(shadow_src, out.opts.ground_shadow_z, out.opts.studio_lighting);
        if (shadow_samples.overflowed) {
            return hookErr("invalid_argument",
                           "Projected ground shadow bounds overflow finite float range.");
        }
        if (args.frame_shadow && !shadow_samples.empty()) {
            fit_samples.points.insert(fit_samples.points.end(), shadow_samples.points.begin(),
                                      shadow_samples.points.end());
            fit_samples.cylinders.insert(fit_samples.cylinders.end(),
                                         shadow_samples.cylinders.begin(),
                                         shadow_samples.cylinders.end());
        }
    }
    const ops::BoundsInfo bounds = (args.frame_shadow && !shadow_samples.empty())
                                       ? framingSamplesBounds(fit_samples)
                                       : robot_scope_bounds;
    if (args.frame_shadow && !shadow_samples.empty() && !bounds.valid) {
        return hookErr("invalid_argument",
                       "Projected ground shadow bounds overflow finite float range.");
    }
    out.skipped_bounds_geometries = samples.skipped_geometries;
    if (out.skipped_bounds_geometries > 0) {
        if (!bounds.valid || samples.empty()) {
            if (out.framing_scope == "robot") {
                out.warnings.push_back(
                    fmt::format("All {} requested geometry element(s) failed to load or had "
                                "invalid bounds; output contains only background/overlays.",
                                out.skipped_bounds_geometries));
            } else {
                out.warnings.push_back(
                    fmt::format("All {} geometry element(s) in framing scope '{}' failed to load "
                                "or had invalid bounds.",
                                out.skipped_bounds_geometries, out.framing_scope));
            }
        } else {
            out.warnings.push_back(fmt::format(
                "Skipped {} geometry element(s) with missing or unreadable meshes during bounds "
                "calculation.",
                out.skipped_bounds_geometries));
        }
    } else if (samples.empty()) {
        if (out.framing_scope == "robot") {
            out.warnings.push_back(
                "No renderable geometry in framing scope; rendered image contains only "
                "background/overlays.");
        } else {
            out.warnings.push_back(
                fmt::format("No renderable geometry found in requested framing scope '{}'.",
                            out.framing_scope));
        }
    }
    const int proj_mode = (args.projection == "ortho") ? CAMERA_ORTHOGRAPHIC : CAMERA_PERSPECTIVE;
    if (std::abs(args.margin - 0.08F) > 1e-5F) {
        if (args.ortho_height) {
            out.warnings.push_back(
                "'margin' is ignored when explicit 'ortho_height' is specified.");
        } else if (args.eye && !args.auto_fit && proj_mode == CAMERA_PERSPECTIVE) {
            out.warnings.push_back(
                "'margin' is ignored when explicit 'eye' is specified in perspective projection "
                "(pass auto_fit=true to fit distance from margin).");
        }
    }
    const Vector3 center =
        joint_focus_origin ? *joint_focus_origin : (bounds.valid ? bounds.center : Vector3Zero());
    const float aspect = static_cast<float>(out.tile_width) /
                         static_cast<float>(std::max(out.render_tile_height, 1));
    const float fill = std::clamp(1.0F - 2.0F * args.margin, 0.1F, 1.0F);
    const float persp_fov = args.fov_deg.value_or(45.0F);
    const Vector3 world_up{0.0F, 0.0F, 1.0F};

    auto projectedExtents = [&](const Vector3& view_dir, const Vector3& ref_center, float& half_w,
                                float& half_h, float& half_d) {
        const Vector3 right = Vector3Normalize(Vector3CrossProduct(view_dir, world_up));
        const Vector3 cam_up = Vector3CrossProduct(right, view_dir);
        half_w = 0.0F;
        half_h = 0.0F;
        half_d = 0.0F;
        if (fit_samples.empty()) {
            half_w = half_h = half_d = 0.5F;
            return;
        }
        for (const Vector3& pt : fit_samples.points) {
            const Vector3 d = Vector3Subtract(pt, ref_center);
            half_w = std::max(half_w, std::abs(Vector3DotProduct(d, right)));
            half_h = std::max(half_h, std::abs(Vector3DotProduct(d, cam_up)));
            half_d = std::max(half_d, std::abs(Vector3DotProduct(d, view_dir)));
        }
        for (const auto& sph : fit_samples.spheres) {
            const Vector3 d = Vector3Subtract(sph.center, ref_center);
            half_w = std::max(half_w, std::abs(Vector3DotProduct(d, right)) + sph.radius);
            half_h = std::max(half_h, std::abs(Vector3DotProduct(d, cam_up)) + sph.radius);
            half_d = std::max(half_d, std::abs(Vector3DotProduct(d, view_dir)) + sph.radius);
        }
        for (const auto& cyl : fit_samples.cylinders) {
            const Vector3 d = Vector3Subtract(cyl.center, ref_center);
            half_w = std::max(half_w, std::abs(Vector3DotProduct(d, right)) +
                                          static_cast<float>(cylinderSupport(cyl, right)));
            half_h = std::max(half_h, std::abs(Vector3DotProduct(d, cam_up)) +
                                          static_cast<float>(cylinderSupport(cyl, cam_up)));
            half_d = std::max(half_d, std::abs(Vector3DotProduct(d, view_dir)) +
                                          static_cast<float>(cylinderSupport(cyl, view_dir)));
        }
    };

    auto recommendedOrthoHeightFor = [&](const Vector3& view_dir, const Vector3& ref_center,
                                         float& out_hd) -> float {
        float hw = 0.0F;
        float hh = 0.0F;
        float hd = 0.0F;
        projectedExtents(view_dir, ref_center, hw, hh, hd);
        out_hd = hd;
        return std::max(0.05F, std::max(2.0F * hh, (2.0F * hw) / aspect) / fill);
    };

    auto buildDirectedView = [&](const std::string& view_name, const Vector3& unit_dir,
                                 const Vector3& target_center,
                                 const std::string& out_path) -> PreparedView {
        PreparedView pv;
        pv.name = view_name;
        pv.output = out_path;
        pv.dir = unit_dir;
        const Vector3 view_dir = Vector3Negate(pv.dir);
        float hd = 0.0F;
        const float auto_h = recommendedOrthoHeightFor(view_dir, target_center, hd);
        pv.half_d = hd;
        pv.cam.up = world_up;
        pv.cam.fovy = persp_fov;
        pv.cam.projection = proj_mode;
        pv.cam.target = target_center;

        if (proj_mode == CAMERA_ORTHOGRAPHIC) {
            pv.cam.fovy = args.ortho_height.value_or(auto_h);
            pv.cam.position =
                Vector3Add(target_center, Vector3Scale(pv.dir, orthoStandoff(pv.cam.fovy, hd)));
            pv.framing.recommended_ortho_height = auto_h;
        } else {
            const Vector3 right = Vector3Normalize(Vector3CrossProduct(view_dir, world_up));
            const Vector3 cam_up = Vector3CrossProduct(right, view_dir);
            const float tan_y = std::tan((persp_fov * DEG2RAD) * 0.5F) * fill;
            const float tan_x = tan_y * aspect;
            const float sin_y = tan_y / std::sqrt(1.0F + tan_y * tan_y);
            const float sin_x = tan_x / std::sqrt(1.0F + tan_x * tan_x);
            float dist = !fit_samples.empty() ? 0.25F : 1.5F;
            auto fitPoint = [&](const Vector3& pt) {
                const Vector3 d = Vector3Subtract(pt, target_center);
                const float u = std::abs(Vector3DotProduct(d, right));
                const float v = std::abs(Vector3DotProduct(d, cam_up));
                const float w = Vector3DotProduct(d, view_dir);
                dist = std::max({dist, u / tan_x - w, v / tan_y - w, 0.05F - w});
            };
            for (const Vector3& pt : fit_samples.points) {
                fitPoint(pt);
            }
            const Vector3 inv_tx = Vector3Scale(right, 1.0F / tan_x);
            const Vector3 inv_ty = Vector3Scale(cam_up, 1.0F / tan_y);
            const Vector3 neg_vd = Vector3Negate(view_dir);
            const Vector3 frustum_normals[4] = {
                Vector3Add(inv_tx, neg_vd),
                Vector3Add(Vector3Negate(inv_tx), neg_vd),
                Vector3Add(inv_ty, neg_vd),
                Vector3Add(Vector3Negate(inv_ty), neg_vd),
            };
            for (const auto& cyl : fit_samples.cylinders) {
                const Vector3 rel = Vector3Subtract(cyl.center, target_center);
                for (const Vector3& n : frustum_normals) {
                    const double req =
                        static_cast<double>(Vector3DotProduct(rel, n)) + cylinderSupport(cyl, n);
                    if (std::isfinite(req)) {
                        dist = std::max(dist, static_cast<float>(req));
                    }
                }
                const double req_near = 0.05 + static_cast<double>(Vector3DotProduct(rel, neg_vd)) +
                                        cylinderSupport(cyl, neg_vd);
                if (std::isfinite(req_near)) {
                    dist = std::max(dist, static_cast<float>(req_near));
                }
            }
            for (const auto& sph : fit_samples.spheres) {
                const Vector3 d = Vector3Subtract(sph.center, target_center);
                const float u = std::abs(Vector3DotProduct(d, right));
                const float v = std::abs(Vector3DotProduct(d, cam_up));
                const float w = Vector3DotProduct(d, view_dir);
                dist = std::max({dist, u / tan_x + sph.radius / sin_x - w,
                                 v / tan_y + sph.radius / sin_y - w, sph.radius + 0.05F - w});
            }
            pv.cam.position = Vector3Add(target_center, Vector3Scale(pv.dir, dist));
        }
        return pv;
    };

    auto buildExplicitEyeView =
        [&](const std::string& view_name, const Vector3& eye,
            const std::optional<Vector3>& opt_target, bool auto_fit, const std::string& out_path,
            PreparedView& pv_out,
            const std::string& err_field) -> std::optional<agent::HookResult> {
        const Vector3 target = opt_target.value_or(center);
        const Vector3 diff = Vector3Subtract(target, eye);
        const float dist = Vector3Length(diff);
        if (!std::isfinite(dist) || dist < 1e-4F) {
            return hookErr("invalid_argument", "'eye' and 'target' cannot be coincident.",
                           err_field);
        }
        const Vector3 view_dir = Vector3Scale(diff, 1.0F / dist);
        if (std::abs(Vector3DotProduct(view_dir, world_up)) > 0.9999F) {
            return hookErr("invalid_argument",
                           "Camera view direction cannot be parallel to the Z-up axis.", err_field);
        }
        if (auto_fit) {
            pv_out = buildDirectedView(view_name, Vector3Negate(view_dir), target, out_path);
            return std::nullopt;
        }
        PreparedView pv;
        pv.name = view_name;
        pv.output = out_path;
        pv.dir = Vector3Negate(view_dir);
        pv.cam.up = world_up;
        pv.cam.fovy = persp_fov;
        pv.cam.projection = proj_mode;
        pv.cam.position = eye;
        pv.cam.target = target;
        if (proj_mode == CAMERA_ORTHOGRAPHIC) {
            float hd = 0.0F;
            const float auto_h = recommendedOrthoHeightFor(view_dir, target, hd);
            pv.half_d = hd;
            pv.cam.fovy = args.ortho_height.value_or(auto_h);
            pv.framing.recommended_ortho_height = auto_h;
        }
        pv_out = std::move(pv);
        return std::nullopt;
    };

    auto finalizeFraming = [&](PreparedView& pv, bool auto_clips) {
        // Guard against float32 rounding collapsing a tiny pole offset at extreme target
        // coordinates (e.g. X=131072, el=90): pick an orthogonal horizontal up vector when
        // (target - position) becomes parallel to world_up so MatrixLookAt stays well-conditioned.
        const Vector3 fwd_raw = Vector3Subtract(pv.cam.target, pv.cam.position);
        const float fwd_len = Vector3Length(fwd_raw);
        if (std::isfinite(fwd_len) && fwd_len > 1e-6F) {
            const Vector3 fwd = Vector3Scale(fwd_raw, 1.0F / fwd_len);
            if (Vector3Length(Vector3CrossProduct(fwd, pv.cam.up)) < 1e-4F) {
                const float horiz_len = std::hypot(pv.dir.x, pv.dir.y);
                const float sign = (fwd.z < 0.0F) ? 1.0F : -1.0F;
                if (horiz_len > 1e-9F) {
                    pv.cam.up = Vector3{-sign * (pv.dir.x / horiz_len),
                                        -sign * (pv.dir.y / horiz_len), 0.0F};
                } else {
                    pv.cam.up = Vector3{0.0F, 1.0F, 0.0F};
                }
            }
        }
        if (auto_clips) {
            computeAutoClipPlanes(pv, bounds);
        }
        const std::optional<float> saved_rec_h = pv.framing.recommended_ortho_height;
        pv.framing = computeFramingReport(pv.cam, aspect, samples, pv.near_clip, pv.far_clip);
        pv.framing.recommended_ortho_height = saved_rec_h;
        if (out.opts.ground_shadow && !shadow_samples.empty()) {
            const FramingReport sh_rep =
                computeFramingReport(pv.cam, aspect, shadow_samples, pv.near_clip, pv.far_clip);
            pv.framing.has_shadow_bounds = sh_rep.has_screen_bounds;
            pv.framing.shadow_u_min = sh_rep.u_min;
            pv.framing.shadow_v_min = sh_rep.v_min;
            pv.framing.shadow_u_max = sh_rep.u_max;
            pv.framing.shadow_v_max = sh_rep.v_max;
            pv.framing.shadow_clipped = sh_rep.clipped;
            pv.framing.shadow_clipped_edges = sh_rep.clipped_edges;
        }
    };

    if (is_multi_view) {
        out.views.reserve(requested_views.size());
        std::vector<bool> auto_positioned;
        auto_positioned.reserve(requested_views.size());
        for (size_t i = 0; i < requested_views.size(); ++i) {
            const auto& spec = requested_views[i];
            const std::string& out_path =
                (out.mode == RenderMode::kFiles) ? output_paths[i] : args.output;
            if (!spec.preset.empty()) {
                const auto preset = parseCameraPreset(spec.preset);
                out.views.push_back(
                    buildDirectedView(spec.name, cameraPresetDirection(*preset), center, out_path));
                auto_positioned.push_back(true);
            } else if (spec.azimuth_deg.has_value() || spec.elevation_deg.has_value()) {
                const Vector3 dir = sphericalViewDirection(spec.azimuth_deg.value_or(0.0F),
                                                           spec.elevation_deg.value_or(0.0F));
                out.views.push_back(buildDirectedView(spec.name, dir, center, out_path));
                auto_positioned.push_back(true);
            } else {
                PreparedView pv;
                if (auto err =
                        buildExplicitEyeView(spec.name, *spec.eye, spec.target, spec.auto_fit,
                                             out_path, pv, fmt::format("views[{}].eye", i))) {
                    return err;
                }
                out.views.push_back(std::move(pv));
                auto_positioned.push_back(spec.auto_fit);
            }
        }
        // Keep one consistent orthographic scale (meters per pixel) across all views.
        if (proj_mode == CAMERA_ORTHOGRAPHIC && !args.ortho_height) {
            float shared_h = 0.05F;
            for (const auto& pv : out.views) {
                shared_h = std::max(shared_h, pv.cam.fovy);
            }
            for (size_t i = 0; i < out.views.size(); ++i) {
                auto& pv = out.views[i];
                pv.cam.fovy = shared_h;
                if (auto_positioned[i]) {
                    pv.cam.position = Vector3Add(
                        pv.cam.target, Vector3Scale(pv.dir, orthoStandoff(shared_h, pv.half_d)));
                }
            }
        }
        for (size_t i = 0; i < out.views.size(); ++i) {
            finalizeFraming(out.views[i], auto_positioned[i]);
        }
    } else if (args.eye) {
        PreparedView pv;
        if (auto err = buildExplicitEyeView("custom", *args.eye, args.target, args.auto_fit,
                                            args.output, pv, "eye")) {
            return err;
        }
        finalizeFraming(pv, args.auto_fit);
        out.views.push_back(std::move(pv));
    } else if (has_angles) {
        const float az = args.azimuth_deg.value_or(0.0F);
        const float el = args.elevation_deg.value_or(0.0F);
        PreparedView pv = buildDirectedView(formatAngleViewName(az, el),
                                            sphericalViewDirection(az, el), center, args.output);
        finalizeFraming(pv, /*auto_clips=*/true);
        out.views.push_back(std::move(pv));
    } else {
        const auto preset = parseCameraPreset(args.view);
        if (!preset) {
            return hookErr(
                "invalid_argument",
                "Unknown view preset. Use iso, front, back, left, right, top, or bottom.", "view");
        }
        PreparedView pv =
            buildDirectedView(args.view, cameraPresetDirection(*preset), center, args.output);
        finalizeFraming(pv, /*auto_clips=*/true);
        out.views.push_back(std::move(pv));
    }

    auto isFiniteVec = [](Vector3 v) {
        return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
    };
    for (const auto& pv : out.views) {
        const float cam_dist = Vector3Distance(pv.cam.position, pv.cam.target);
        if (!isFiniteVec(pv.cam.position) || !isFiniteVec(pv.cam.target) ||
            !isFiniteVec(pv.cam.up) || !std::isfinite(pv.cam.fovy) || pv.cam.fovy <= 0.0F ||
            !std::isfinite(cam_dist) || cam_dist < 1e-4F) {
            return hookErr("invalid_argument",
                           "Derived camera parameters overflow finite float range or collapse to "
                           "a degenerate view.");
        }
    }

    return std::nullopt;
}

namespace {

// Serializes a raylib Camera to the agent protocol JSON camera representation.
json cameraToJson(const Camera& cam) {
    const bool is_ortho = (cam.projection == CAMERA_ORTHOGRAPHIC);
    json cam_json = {
        {"eye", json::array({cam.position.x, cam.position.y, cam.position.z})},
        {"target", json::array({cam.target.x, cam.target.y, cam.target.z})},
        {"up", json::array({cam.up.x, cam.up.y, cam.up.z})},
        {"projection", is_ortho ? "ortho" : "persp"},
    };
    if (is_ortho) {
        cam_json["ortho_height"] = cam.fovy;
    } else {
        cam_json["fov_deg"] = cam.fovy;
        cam_json["fovy"] = cam.fovy;
    }
    return cam_json;
}

// Serializes a FramingReport to the agent protocol JSON framing representation.
json framingToJson(const FramingReport& framing) {
    json framing_json = {
        {"valid", framing.valid},
        {"clipped", framing.clipped},
        {"clipped_edges", framing.clipped_edges},
    };
    if (framing.has_screen_bounds) {
        framing_json["screen_min"] = json::array({framing.u_min, framing.v_min});
        framing_json["screen_max"] = json::array({framing.u_max, framing.v_max});
    }
    if (framing.recommended_ortho_height) {
        framing_json["recommended_ortho_height"] = *framing.recommended_ortho_height;
    }
    if (framing.has_shadow_bounds || framing.shadow_clipped) {
        framing_json["shadow_clipped"] = framing.shadow_clipped;
        framing_json["shadow_clipped_edges"] = framing.shadow_clipped_edges;
        if (framing.has_shadow_bounds) {
            framing_json["shadow_screen_min"] =
                json::array({framing.shadow_u_min, framing.shadow_v_min});
            framing_json["shadow_screen_max"] =
                json::array({framing.shadow_u_max, framing.shadow_v_max});
        }
    }
    return framing_json;
}

// Executes a validated PreparedRender on the GPU, capturing views, compositing contact sheets,
// and atomically writing all PNG outputs.
agent::HookResult runPreparedRender(SceneFramebuffer& capture_fb, const urdf::RobotPtr& robot,
                                    Shader lighting_shader, const agent::RenderSceneArgs& args,
                                    const PreparedRender& prep, const Vector3* restore_camera_pos) {
    const ScopedViewPosGuard view_pos_guard{lighting_shader, restore_camera_pos,
                                            prep.opts.studio_lighting};
    if (prep.opts.studio_lighting) {
        applyLightingRig(lighting_shader, /*studio=*/true);
    }
    SceneRenderParams render_opts = prep.opts;
    render_opts.colliding_links = prep.highlight_self_collisions ? &prep.colliding_links : nullptr;
    auto writeErr = [](bool already_exists, const std::string& msg, bool wrote_any = false,
                       std::vector<std::string> partial_paths = {}) {
        return hookErr(already_exists ? "file_exists" : "render_failed", msg,
                       already_exists ? "output" : "", wrote_any, std::move(partial_paths));
    };

    bool any_clipped = false;
    bool any_shadow_clipped = false;
    bool any_invalid_framing = false;
    std::optional<float> max_recommended_ortho_h;
    for (const PreparedView& pv : prep.views) {
        if (pv.framing.clipped) any_clipped = true;
        if (pv.framing.shadow_clipped) any_shadow_clipped = true;
        if (!pv.framing.valid) any_invalid_framing = true;
        if (pv.framing.recommended_ortho_height) {
            max_recommended_ortho_h =
                max_recommended_ortho_h
                    ? std::max(*max_recommended_ortho_h, *pv.framing.recommended_ortho_height)
                    : *pv.framing.recommended_ortho_height;
        }
    }
    const bool framing_check_passed =
        !any_clipped && !any_invalid_framing && (!args.frame_shadow || !any_shadow_clipped);
    auto attachScopeFields = [&](json& payload) {
        payload["framing_scope"] = prep.framing_scope;
        if (prep.focus_link) payload["focus_link"] = *prep.focus_link;
        if (prep.focus_joint) payload["focus_joint"] = *prep.focus_joint;
        payload["any_clipped"] = any_clipped;
        if (args.ground_shadow) payload["any_shadow_clipped"] = any_shadow_clipped;
    };

    ScopedImage captured;
    std::string io_err;
    bool already_exists = false;

    if (prep.mode == RenderMode::kSingle || prep.mode == RenderMode::kFiles) {
        // Stage all captures and PNG encodings in memory before publishing any file to disk.
        std::vector<std::string> staged_pngs;
        staged_pngs.reserve(prep.views.size());
        for (const PreparedView& pv : prep.views) {
            if (!captureOffscreenImage(capture_fb, robot, lighting_shader, pv, prep.tile_width,
                                       prep.render_tile_height, prep.supersample_factor,
                                       render_opts, captured, io_err)) {
                return hookErr("render_failed", io_err);
            }
            std::string png_bytes;
            if (!encodePngBytes(captured.img, pv.output, png_bytes, io_err)) {
                return hookErr("render_failed", io_err);
            }
            staged_pngs.push_back(std::move(png_bytes));
        }

        std::vector<std::string> written_paths;
        written_paths.reserve(prep.views.size());
        for (size_t i = 0; i < prep.views.size(); ++i) {
            const PreparedView& pv = prep.views[i];
            if (!publishPngBytesAtomically(staged_pngs[i], pv.output, args.overwrite, io_err,
                                           already_exists)) {
                if (!written_paths.empty()) {
                    std::string joined;
                    for (size_t k = 0; k < written_paths.size(); ++k) {
                        if (k > 0) joined += ", ";
                        joined += written_paths[k];
                    }
                    io_err += fmt::format(" (already written: {})", joined);
                }
                const bool wrote_any = !written_paths.empty();
                return writeErr(already_exists, io_err, wrote_any, std::move(written_paths));
            }
            written_paths.push_back(pv.output);
        }

        if (prep.mode == RenderMode::kSingle) {
            const PreparedView& pv = prep.views[0];
            json payload = {
                {"output", pv.output},
                {"width", prep.tile_width},
                {"height", prep.tile_height},
                {"supersample", prep.supersample_factor},
                {"camera", cameraToJson(pv.cam)},
                {"framing", framingToJson(pv.framing)},
                {"skipped_bounds_geometries", prep.skipped_bounds_geometries},
            };
            attachScopeFields(payload);
            if (args.fail_on_clipping) {
                payload["check_passed"] = framing_check_passed;
            }
            return hookOk(payload, /*wrote_files=*/true, prep.warnings, std::move(written_paths));
        }

        json views_json = json::array();
        for (const PreparedView& pv : prep.views) {
            views_json.push_back({
                {"view", pv.name},
                {"output", pv.output},
                {"width", prep.tile_width},
                {"height", prep.tile_height},
                {"camera", cameraToJson(pv.cam)},
                {"framing", framingToJson(pv.framing)},
            });
        }
        json payload = {
            {"mode", "files"},
            {"width", prep.tile_width},
            {"height", prep.tile_height},
            {"supersample", prep.supersample_factor},
            {"views", std::move(views_json)},
            {"skipped_bounds_geometries", prep.skipped_bounds_geometries},
        };
        attachScopeFields(payload);
        if (max_recommended_ortho_h) {
            payload["recommended_ortho_height"] = *max_recommended_ortho_h;
        }
        if (args.fail_on_clipping) {
            payload["check_passed"] = framing_check_passed;
        }
        return hookOk(payload, /*wrote_files=*/true, prep.warnings, std::move(written_paths));
    }

    const int sheet_w = prep.grid_cols * prep.tile_width;
    const int sheet_h = prep.grid_rows * prep.tile_height;
    const Color empty_cell_bg =
        (args.background && args.background->a == 0) ? *args.background : Color{42, 46, 52, 255};
    ScopedImage sheet;
    sheet.reset(GenImageColor(sheet_w, sheet_h, empty_cell_bg));
    if (sheet.img.data == nullptr) {
        return hookErr("render_failed", "Failed to allocate contact sheet image buffer.");
    }

    json views_json = json::array();
    const int font_size = std::clamp(prep.tile_height / 24, 10, 22);
    const int pad_x = std::max(6, font_size / 2);
    const int pad_y = std::max(2, font_size / 5);

    for (size_t i = 0; i < prep.views.size(); ++i) {
        const PreparedView& pv = prep.views[i];
        if (!captureOffscreenImage(capture_fb, robot, lighting_shader, pv, prep.tile_width,
                                   prep.render_tile_height, prep.supersample_factor, render_opts,
                                   captured, io_err)) {
            return hookErr("render_failed", io_err);
        }

        const int tx = (static_cast<int>(i) % prep.grid_cols) * prep.tile_width;
        const int ty = (static_cast<int>(i) / prep.grid_cols) * prep.tile_height;
        if (prep.label_bar_height > 0) {
            ImageDrawRectangle(&sheet.img, tx, ty, prep.tile_width, prep.label_bar_height,
                               Color{24, 28, 34, 235});
            drawContactSheetLabel(sheet.img, pv.name, tx + pad_x, ty + pad_y, font_size,
                                  std::max(0, prep.tile_width - 2 * pad_x),
                                  std::max(0, prep.label_bar_height - pad_y),
                                  Color{245, 247, 250, 255});
        }
        if (!copyRgbaTileVerbatim(sheet.img, captured.img, tx, ty + prep.label_bar_height)) {
            return hookErr("render_failed", "Failed to composite tile onto contact sheet.");
        }
        const Rectangle dst_rec{static_cast<float>(tx), static_cast<float>(ty),
                                static_cast<float>(prep.tile_width),
                                static_cast<float>(prep.tile_height)};
        ImageDrawRectangleLines(&sheet.img, dst_rec, 1, Color{80, 86, 96, 255});

        views_json.push_back({
            {"view", pv.name},
            {"tile", json::array({tx, ty, prep.tile_width, prep.tile_height})},
            {"camera", cameraToJson(pv.cam)},
            {"framing", framingToJson(pv.framing)},
        });
    }

    std::string sheet_png;
    if (!encodePngBytes(sheet.img, args.output, sheet_png, io_err)) {
        return hookErr("render_failed", io_err);
    }
    if (!publishPngBytesAtomically(sheet_png, args.output, args.overwrite, io_err,
                                   already_exists)) {
        return writeErr(already_exists, io_err);
    }

    json payload = {
        {"mode", "contact_sheet"},
        {"output", args.output},
        {"width", sheet_w},
        {"height", sheet_h},
        {"tile_width", prep.tile_width},
        {"tile_height", prep.tile_height},
        {"labels", args.show_labels},
        {"label_bar_height", prep.label_bar_height},
        {"supersample", prep.supersample_factor},
        {"grid", json::array({prep.grid_cols, prep.grid_rows})},
        {"views", std::move(views_json)},
        {"skipped_bounds_geometries", prep.skipped_bounds_geometries},
    };
    attachScopeFields(payload);
    if (max_recommended_ortho_h) {
        payload["recommended_ortho_height"] = *max_recommended_ortho_h;
    }
    if (args.fail_on_clipping) {
        payload["check_passed"] = framing_check_passed;
    }
    return hookOk(payload, /*wrote_files=*/true, prep.warnings, {args.output});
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
                                        std::string& error_code_out, std::string& error_out) {
    if (!window_open_) {
        // Silence raylib stdout logging so headless CLI stdout stays pure JSON.
        if (!initHiddenGlWindow("urdf-editor-headless", LOG_NONE, error_out)) {
            error_code_out = "gl_unavailable";
            return false;
        }
        window_open_ = true;
        if (!createLightingShader(shader_, error_out)) {
            error_code_out = "render_failed";
            shutdown();
            return false;
        }
    }

    if (robot && gpu_robot_.lock() != robot) {
        robot->setShader(shader_);
        robot->buildGeometry();
        robot->syncModelTransforms();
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
    std::string init_code = "render_failed";
    std::string init_err;
    if (!ensureReady(robot, sh, init_code, init_err)) {
        return hookErr(init_code, init_err);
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
    SetTraceLogLevel(LOG_WARNING);
}

}  // namespace render
