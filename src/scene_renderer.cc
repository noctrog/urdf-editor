// clang-format off
#include <raylib.h>
#include <raymath.h>
#include <rlgl.h>
#include <glad.h>
#include <GLFW/glfw3.h>
#define RLIGHTS_IMPLEMENTATION
#include <rlights.h>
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
#include <vector>

namespace render {

namespace {

using json = nlohmann::json;

// Three-point studio lighting rig parameters used by createLightingShader().
constexpr float kAmbientLightIntensity = 2.6F;
const Vector3 kKeyLightDirection = {1.2F, 0.8F, 1.5F};
const Vector3 kFillLightDirection = {-1.2F, -1.0F, 0.7F};
const Vector3 kRimLightDirection = {0.3F, -1.2F, -0.6F};
constexpr Color kKeyLightColor = {195, 195, 195, 255};
constexpr Color kFillLightColor = {115, 120, 130, 255};
constexpr Color kRimLightColor = {65, 68, 72, 255};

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
                         std::vector<std::string> warnings = {}) {
    agent::HookResult hr;
    hr.ok = true;
    hr.wrote_files = wrote_files;
    hr.result_json = payload.dump();
    hr.warnings = std::move(warnings);
    return hr;
}

// Builds a failed HookResult with structured error code, message, and optional field name.
agent::HookResult hookErr(const std::string& code, const std::string& msg,
                          const std::string& field = "", bool wrote_files = false) {
    agent::HookResult hr;
    hr.ok = false;
    hr.wrote_files = wrote_files;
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

// Returns a copy of s with ASCII letters converted to uppercase.
std::string toUpperAscii(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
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

// RAII guard that restores lighting_shader's viewPos uniform on scope exit when restore_pos is set.
struct ScopedViewPosGuard {
    // Shader whose viewPos uniform is restored.
    Shader shader{};
    // Non-owning pointer to the camera position to restore (nullable for no-op).
    const Vector3* restore_pos = nullptr;
    ~ScopedViewPosGuard() {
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

    const std::array<float, 4> ambient = {kAmbientLightIntensity, kAmbientLightIntensity,
                                          kAmbientLightIntensity, 1.0F};
    SetShaderValue(shader, shader.locs[SHADER_LOC_COLOR_AMBIENT], ambient.data(),
                   SHADER_UNIFORM_VEC4);

    // Reset rlights' global counter so repeated shader creations (e.g. headless sessions) bind
    // three-point studio lights consistently (key + fill + rim).
    lightsCount = 0;
    (void)CreateLight(LIGHT_DIRECTIONAL, kKeyLightDirection, Vector3Zero(), kKeyLightColor, shader);
    (void)CreateLight(LIGHT_DIRECTIONAL, kFillLightDirection, Vector3Zero(), kFillLightColor,
                      shader);
    (void)CreateLight(LIGHT_DIRECTIONAL, kRimLightDirection, Vector3Zero(), kRimLightColor, shader);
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

std::vector<std::string> expandRenderOutputPaths(const agent::RenderSceneArgs& args) {
    if (!args.views || args.views->empty() || args.output.find("{view}") == std::string::npos) {
        return {args.output};
    }
    std::vector<std::string> paths;
    paths.reserve(args.views->size());
    for (const std::string& v : *args.views) {
        if (!parseCameraPreset(v).has_value()) {
            return {};
        }
        paths.push_back(replaceAll(args.output, "{view}", v));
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

// Evaluates a point on the cylinder cap ring at direction (cos_a, sin_a) and cap sign z_sign
// (-1/+1).
Vector3 cylinderCapPoint(const FramingSamples::WorldCylinder& cyl, float cos_a, float sin_a,
                         float z_sign) {
    const float rx = cyl.radius * cos_a;
    const float ry = cyl.radius * sin_a;
    const float hz = z_sign * cyl.half_length;
    return {
        cyl.center.x + rx * cyl.axis_x.x + ry * cyl.axis_y.x + hz * cyl.axis_z.x,
        cyl.center.y + rx * cyl.axis_x.y + ry * cyl.axis_y.y + hz * cyl.axis_z.y,
        cyl.center.z + rx * cyl.axis_x.z + ry * cyl.axis_y.z + hz * cyl.axis_z.z,
    };
}

// Invokes fn for the 32 rendered cap vertices on both ends of cyl plus camera-aligned radial
// cap extremes along right and cam_up for perspective framing and clipping checks.
template <typename Fn>
void forEachCylinderPerspectivePoint(const FramingSamples::WorldCylinder& cyl, Vector3 right,
                                     Vector3 cam_up, Fn&& fn) {
    constexpr int kCylinderSlices = 32;
    for (int k = 0; k < kCylinderSlices; ++k) {
        const float ang = (2.0F * PI * static_cast<float>(k)) / static_cast<float>(kCylinderSlices);
        const float ca = std::cos(ang);
        const float sa = std::sin(ang);
        fn(cylinderCapPoint(cyl, ca, sa, -1.0F));
        fn(cylinderCapPoint(cyl, ca, sa, 1.0F));
    }
    const Vector3 dirs[2] = {right, cam_up};
    for (const Vector3& d : dirs) {
        const double dx = static_cast<double>(Vector3DotProduct(cyl.axis_x, d));
        const double dy = static_cast<double>(Vector3DotProduct(cyl.axis_y, d));
        const double norm = std::hypot(dx, dy);
        if (norm > 1e-8) {
            const float ca = static_cast<float>(dx / norm);
            const float sa = static_cast<float>(dy / norm);
            fn(cylinderCapPoint(cyl, ca, sa, -1.0F));
            fn(cylinderCapPoint(cyl, ca, sa, 1.0F));
            fn(cylinderCapPoint(cyl, -ca, -sa, -1.0F));
            fn(cylinderCapPoint(cyl, -ca, -sa, 1.0F));
        }
    }
}

// Collects tight per-geometry framing samples from links matching focus_link and active overlays
// (including self-collision highlighted links' collision geometry).
FramingSamples collectFramingSamples(const urdf::Robot& robot,
                                     const std::optional<std::string>& focus_link,
                                     bool show_visuals, bool show_collisions,
                                     const std::set<const urdf::LinkNode*>* colliding_links) {
    FramingSamples out;
    const bool neither_overlay = !show_visuals && !show_collisions && (colliding_links == nullptr);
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
        if (focus_link && link->link.name != *focus_link) return;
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

    const Vector3 forward = Vector3Normalize(Vector3Subtract(cam.target, cam.position));
    const Vector3 right = Vector3Normalize(Vector3CrossProduct(forward, cam.up));
    const Vector3 cam_up = Vector3CrossProduct(right, forward);

    bool any_projected = false;
    bool clipped_near = false;
    bool clipped_far = false;
    const float tan_half_fov = std::tan((cam.fovy * DEG2RAD) * 0.5F);
    const float ortho_half_h = cam.fovy * 0.5F;
    const float ortho_half_w = ortho_half_h * aspect;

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
        const float x_cam = Vector3DotProduct(rel, right);
        const float y_cam = Vector3DotProduct(rel, cam_up);
        const float z_cam = Vector3DotProduct(rel, forward);
        if (static_cast<double>(z_cam) <= near_clip) {
            clipped_near = true;
            return;
        }
        if (static_cast<double>(z_cam) >= far_clip) {
            clipped_far = true;
        }
        const float half_h =
            (cam.projection == CAMERA_ORTHOGRAPHIC) ? ortho_half_h : (z_cam * tan_half_fov);
        const float half_w =
            (cam.projection == CAMERA_ORTHOGRAPHIC) ? ortho_half_w : (half_h * aspect);
        if (half_h <= 1e-6F || half_w <= 1e-6F) return;
        const float su = 0.5F + 0.5F * (x_cam / half_w);
        const float sv = 0.5F - 0.5F * (y_cam / half_h);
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
            if (ortho_half_h <= 1e-6F || ortho_half_w <= 1e-6F) continue;
            const float u0 = static_cast<float>(0.5 + 0.5 * ((xc - rx) / ortho_half_w));
            const float u1 = static_cast<float>(0.5 + 0.5 * ((xc + rx) / ortho_half_w));
            const float v0 = static_cast<float>(0.5 - 0.5 * ((yc + ry) / ortho_half_h));
            const float v1 = static_cast<float>(0.5 - 0.5 * ((yc - ry) / ortho_half_h));
            expandUv(u0, u1, v0, v1);
        } else {
            forEachCylinderPerspectivePoint(cyl, right, cam_up, projectPoint);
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
            if (ortho_half_h <= 1e-6F || ortho_half_w <= 1e-6F) continue;
            const float u0 = static_cast<float>(0.5 + 0.5 * ((xc - r) / ortho_half_w));
            const float u1 = static_cast<float>(0.5 + 0.5 * ((xc + r) / ortho_half_w));
            const float v0 = static_cast<float>(0.5 - 0.5 * ((yc + r) / ortho_half_h));
            const float v1 = static_cast<float>(0.5 - 0.5 * ((yc - r) / ortho_half_h));
            expandUv(u0, u1, v0, v1);
        } else {
            const double th_y = static_cast<double>(tan_half_fov);
            const double th_x = th_y * static_cast<double>(aspect);
            if (th_y <= 1e-6 || th_x <= 1e-6) continue;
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
                expandUv(u0, u1, v0, v1);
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
    rep.clipped = !rep.clipped_edges.empty();
    return rep;
}

// Validates that all output paths end with .png, do not alias each other, are not directories,
// and obey the overwrite flag.
std::optional<agent::HookResult> validateRenderOutputPaths(
    const std::vector<std::string>& output_paths, bool overwrite) {
    for (size_t i = 0; i < output_paths.size(); ++i) {
        const std::string& p = output_paths[i];
        if (!hasPngExtension(p)) {
            return hookErr("invalid_argument", "Render 'output' must have a .png extension.",
                           "output");
        }
        for (size_t j = 0; j < i; ++j) {
            if (editor::pathsReferToSameFile(output_paths[j], p)) {
                return hookErr(
                    "invalid_argument",
                    fmt::format("Multiple views resolve to the same output path '{}'.", p),
                    "output");
            }
        }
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
    if (args.background) {
        out.opts.background = *args.background;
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
    if (args.target && !args.eye) {
        return hookErr("invalid_argument", "'target' requires 'eye'.", "target");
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
    out.mode = RenderMode::kSingle;

    std::vector<std::pair<std::string, CameraPreset>> requested_presets;
    if (args.views) {
        if (args.views->empty()) {
            return hookErr("invalid_argument", "'views' must be a non-empty array of view names.",
                           "views");
        }
        if (args.eye) {
            return hookErr("invalid_argument", "'views' cannot be combined with 'eye'.", "views");
        }
        if (args.explicit_view) {
            return hookErr("invalid_argument", "'views' cannot be combined with 'view'.", "views");
        }
        std::set<std::string> seen;
        requested_presets.reserve(args.views->size());
        for (const std::string& name : *args.views) {
            const auto preset = parseCameraPreset(name);
            if (!preset) {
                return hookErr("invalid_argument",
                               fmt::format("Unknown view preset '{}' in 'views'. Use iso, front, "
                                           "back, left, right, top, or bottom.",
                                           name),
                               "views");
            }
            if (!seen.insert(name).second) {
                return hookErr("invalid_argument",
                               fmt::format("Duplicate view preset '{}' in 'views'.", name),
                               "views");
            }
            requested_presets.emplace_back(name, *preset);
        }

        if (args.output.find("{view}") != std::string::npos) {
            out.mode = RenderMode::kFiles;
        } else {
            out.mode = RenderMode::kContactSheet;
            if (!args.explicit_size) {
                out.tile_width = 640;
                out.tile_height = 480;
            }
            const int n = static_cast<int>(requested_presets.size());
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
        }
    }

    const bool can_ssaa =
        (out.tile_width * 2 <= agent::kMaxRenderDim && out.tile_height * 2 <= agent::kMaxRenderDim);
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

    if (args.focus_link) {
        auto focus_res = ops::findLinkStrict(*robot, *args.focus_link);
        if (!focus_res.ok || !focus_res.value) {
            return hookErr(focus_res.error.code, focus_res.error.message, "focus");
        }
    }
    const FramingSamples samples = collectFramingSamples(
        *robot, args.focus_link, out.opts.show_visuals, out.opts.show_collisions,
        out.highlight_self_collisions ? &out.colliding_links : nullptr);
    const ops::BoundsInfo bounds = framingSamplesBounds(samples);
    if (samples.overflowed || (!samples.empty() && !bounds.valid)) {
        return hookErr("invalid_argument", "Framed scene bounds overflow finite float range.");
    }
    out.skipped_bounds_geometries = samples.skipped_geometries;
    if (out.skipped_bounds_geometries > 0) {
        if (!bounds.valid || samples.empty()) {
            out.warnings.push_back(fmt::format(
                "All {} requested geometry element(s) failed to load or had invalid bounds; output "
                "contains only background/overlays.",
                out.skipped_bounds_geometries));
        } else {
            out.warnings.push_back(fmt::format(
                "Skipped {} geometry element(s) with missing or unreadable meshes during bounds "
                "calculation.",
                out.skipped_bounds_geometries));
        }
    }
    const int proj_mode = (args.projection == "ortho") ? CAMERA_ORTHOGRAPHIC : CAMERA_PERSPECTIVE;
    if (std::abs(args.margin - 0.08F) > 1e-5F) {
        if (args.ortho_height) {
            out.warnings.push_back(
                "'margin' is ignored when explicit 'ortho_height' is specified.");
        } else if (args.eye && proj_mode == CAMERA_PERSPECTIVE) {
            out.warnings.push_back(
                "'margin' is ignored when explicit 'eye' is specified in perspective projection.");
        }
    }
    const Vector3 center = bounds.valid ? bounds.center : Vector3Zero();
    const float aspect =
        static_cast<float>(out.tile_width) / static_cast<float>(std::max(out.tile_height, 1));
    const float fill = std::clamp(1.0F - 2.0F * args.margin, 0.1F, 1.0F);
    const float persp_fov = args.fov_deg.value_or(45.0F);
    const Vector3 world_up{0.0F, 0.0F, 1.0F};

    auto projectedExtents = [&](const Vector3& view_dir, float& half_w, float& half_h,
                                float& half_d) {
        const Vector3 right = Vector3Normalize(Vector3CrossProduct(view_dir, world_up));
        const Vector3 cam_up = Vector3CrossProduct(right, view_dir);
        half_w = 0.0F;
        half_h = 0.0F;
        half_d = 0.0F;
        if (samples.empty()) {
            half_w = half_h = half_d = 0.5F;
            return;
        }
        for (const Vector3& pt : samples.points) {
            const Vector3 d = Vector3Subtract(pt, center);
            half_w = std::max(half_w, std::abs(Vector3DotProduct(d, right)));
            half_h = std::max(half_h, std::abs(Vector3DotProduct(d, cam_up)));
            half_d = std::max(half_d, std::abs(Vector3DotProduct(d, view_dir)));
        }
        for (const auto& sph : samples.spheres) {
            const Vector3 d = Vector3Subtract(sph.center, center);
            half_w = std::max(half_w, std::abs(Vector3DotProduct(d, right)) + sph.radius);
            half_h = std::max(half_h, std::abs(Vector3DotProduct(d, cam_up)) + sph.radius);
            half_d = std::max(half_d, std::abs(Vector3DotProduct(d, view_dir)) + sph.radius);
        }
        for (const auto& cyl : samples.cylinders) {
            const Vector3 d = Vector3Subtract(cyl.center, center);
            half_w = std::max(half_w, std::abs(Vector3DotProduct(d, right)) +
                                          static_cast<float>(cylinderSupport(cyl, right)));
            half_h = std::max(half_h, std::abs(Vector3DotProduct(d, cam_up)) +
                                          static_cast<float>(cylinderSupport(cyl, cam_up)));
            half_d = std::max(half_d, std::abs(Vector3DotProduct(d, view_dir)) +
                                          static_cast<float>(cylinderSupport(cyl, view_dir)));
        }
    };

    auto buildPresetView = [&](const std::string& preset_name, CameraPreset preset,
                               const std::string& out_path) -> PreparedView {
        PreparedView pv;
        pv.name = preset_name;
        pv.output = out_path;
        pv.dir = cameraPresetDirection(preset);
        const Vector3 view_dir = Vector3Negate(pv.dir);
        float hw = 0.0F;
        float hh = 0.0F;
        float hd = 0.0F;
        projectedExtents(view_dir, hw, hh, hd);
        pv.half_d = hd;
        pv.cam.up = world_up;
        pv.cam.fovy = persp_fov;
        pv.cam.projection = proj_mode;
        pv.cam.target = center;

        if (proj_mode == CAMERA_ORTHOGRAPHIC) {
            const float auto_h = std::max(0.05F, std::max(2.0F * hh, (2.0F * hw) / aspect) / fill);
            pv.cam.fovy = args.ortho_height.value_or(auto_h);
            pv.cam.position =
                Vector3Add(center, Vector3Scale(pv.dir, orthoStandoff(pv.cam.fovy, hd)));
        } else {
            const Vector3 right = Vector3Normalize(Vector3CrossProduct(view_dir, world_up));
            const Vector3 cam_up = Vector3CrossProduct(right, view_dir);
            const float tan_y = std::tan((persp_fov * DEG2RAD) * 0.5F) * fill;
            const float tan_x = tan_y * aspect;
            const float sin_y = tan_y / std::sqrt(1.0F + tan_y * tan_y);
            const float sin_x = tan_x / std::sqrt(1.0F + tan_x * tan_x);
            float dist = !samples.empty() ? 0.25F : 1.5F;
            auto fitPoint = [&](const Vector3& pt) {
                const Vector3 d = Vector3Subtract(pt, center);
                const float u = std::abs(Vector3DotProduct(d, right));
                const float v = std::abs(Vector3DotProduct(d, cam_up));
                const float w = Vector3DotProduct(d, view_dir);
                dist = std::max({dist, u / tan_x - w, v / tan_y - w, 0.05F - w});
            };
            for (const Vector3& pt : samples.points) {
                fitPoint(pt);
            }
            for (const auto& cyl : samples.cylinders) {
                forEachCylinderPerspectivePoint(cyl, right, cam_up, fitPoint);
            }
            for (const auto& sph : samples.spheres) {
                const Vector3 d = Vector3Subtract(sph.center, center);
                const float u = std::abs(Vector3DotProduct(d, right));
                const float v = std::abs(Vector3DotProduct(d, cam_up));
                const float w = Vector3DotProduct(d, view_dir);
                dist = std::max({dist, u / tan_x + sph.radius / sin_x - w,
                                 v / tan_y + sph.radius / sin_y - w, sph.radius + 0.05F - w});
            }
            pv.cam.position = Vector3Add(center, Vector3Scale(pv.dir, dist));
        }
        return pv;
    };

    if (args.views) {
        out.views.reserve(requested_presets.size());
        for (size_t i = 0; i < requested_presets.size(); ++i) {
            const std::string& out_path =
                (out.mode == RenderMode::kFiles) ? output_paths[i] : args.output;
            out.views.push_back(
                buildPresetView(requested_presets[i].first, requested_presets[i].second, out_path));
        }
        // Keep one consistent orthographic scale (meters per pixel) across all views.
        if (proj_mode == CAMERA_ORTHOGRAPHIC && !args.ortho_height) {
            float shared_h = 0.05F;
            for (const auto& pv : out.views) {
                shared_h = std::max(shared_h, pv.cam.fovy);
            }
            for (auto& pv : out.views) {
                pv.cam.fovy = shared_h;
                pv.cam.position =
                    Vector3Add(center, Vector3Scale(pv.dir, orthoStandoff(shared_h, pv.half_d)));
            }
        }
        for (auto& pv : out.views) {
            computeAutoClipPlanes(pv, bounds);
            pv.framing = computeFramingReport(pv.cam, aspect, samples, pv.near_clip, pv.far_clip);
        }
    } else if (args.eye) {
        const Vector3 eye = *args.eye;
        const Vector3 target = args.target.value_or(center);
        const Vector3 diff = Vector3Subtract(target, eye);
        const float dist = Vector3Length(diff);
        if (!std::isfinite(dist) || dist < 1e-4F) {
            return hookErr("invalid_argument", "'eye' and 'target' cannot be coincident.");
        }
        const Vector3 view_dir = Vector3Scale(diff, 1.0F / dist);
        if (std::abs(Vector3DotProduct(view_dir, world_up)) > 0.9999F) {
            return hookErr("invalid_argument",
                           "Camera view direction cannot be parallel to the Z-up axis.", "eye");
        }
        PreparedView pv;
        pv.name = "custom";
        pv.output = args.output;
        pv.cam.up = world_up;
        pv.cam.fovy = persp_fov;
        pv.cam.projection = proj_mode;
        pv.cam.position = eye;
        pv.cam.target = target;
        if (proj_mode == CAMERA_ORTHOGRAPHIC) {
            if (args.ortho_height) {
                pv.cam.fovy = *args.ortho_height;
            } else {
                float hw = 0.0F;
                float hh = 0.0F;
                float hd = 0.0F;
                projectedExtents(view_dir, hw, hh, hd);
                pv.cam.fovy = std::max(0.05F, std::max(2.0F * hh, (2.0F * hw) / aspect) / fill);
            }
        }
        pv.framing = computeFramingReport(pv.cam, aspect, samples, pv.near_clip, pv.far_clip);
        out.views.push_back(std::move(pv));
    } else {
        const auto preset = parseCameraPreset(args.view);
        if (!preset) {
            return hookErr(
                "invalid_argument",
                "Unknown view preset. Use iso, front, back, left, right, top, or bottom.", "view");
        }
        PreparedView pv = buildPresetView(args.view, *preset, args.output);
        computeAutoClipPlanes(pv, bounds);
        pv.framing = computeFramingReport(pv.cam, aspect, samples, pv.near_clip, pv.far_clip);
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
    return framing_json;
}

// Executes a validated PreparedRender on the GPU, capturing views, compositing contact sheets,
// and atomically writing all PNG outputs.
agent::HookResult runPreparedRender(SceneFramebuffer& capture_fb, const urdf::RobotPtr& robot,
                                    Shader lighting_shader, const agent::RenderSceneArgs& args,
                                    const PreparedRender& prep, const Vector3* restore_camera_pos) {
    const ScopedViewPosGuard view_pos_guard{lighting_shader, restore_camera_pos};
    SceneRenderParams render_opts = prep.opts;
    render_opts.colliding_links = prep.highlight_self_collisions ? &prep.colliding_links : nullptr;
    auto writeErr = [](bool already_exists, const std::string& msg, bool wrote_any = false) {
        return hookErr(already_exists ? "file_exists" : "render_failed", msg,
                       already_exists ? "output" : "", wrote_any);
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
                                       prep.tile_height, prep.supersample_factor, render_opts,
                                       captured, io_err)) {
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
                return writeErr(already_exists, io_err, !written_paths.empty());
            }
            written_paths.push_back(pv.output);
        }

        if (prep.mode == RenderMode::kSingle) {
            const PreparedView& pv = prep.views[0];
            return hookOk(
                {
                    {"output", pv.output},
                    {"width", prep.tile_width},
                    {"height", prep.tile_height},
                    {"supersample", prep.supersample_factor},
                    {"camera", cameraToJson(pv.cam)},
                    {"framing", framingToJson(pv.framing)},
                    {"skipped_bounds_geometries", prep.skipped_bounds_geometries},
                },
                /*wrote_files=*/true, prep.warnings);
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
        return hookOk(
            {
                {"mode", "files"},
                {"width", prep.tile_width},
                {"height", prep.tile_height},
                {"supersample", prep.supersample_factor},
                {"views", std::move(views_json)},
                {"skipped_bounds_geometries", prep.skipped_bounds_geometries},
            },
            /*wrote_files=*/true, prep.warnings);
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
    const int font_size = std::clamp(prep.tile_height / 24, 10, 24);
    const int pad_x = std::max(6, font_size / 2);
    const int pad_y = std::max(4, font_size / 4);

    for (size_t i = 0; i < prep.views.size(); ++i) {
        const PreparedView& pv = prep.views[i];
        if (!captureOffscreenImage(capture_fb, robot, lighting_shader, pv, prep.tile_width,
                                   prep.tile_height, prep.supersample_factor, render_opts, captured,
                                   io_err)) {
            return hookErr("render_failed", io_err);
        }

        const int tx = (static_cast<int>(i) % prep.grid_cols) * prep.tile_width;
        const int ty = (static_cast<int>(i) / prep.grid_cols) * prep.tile_height;
        if (!copyRgbaTileVerbatim(sheet.img, captured.img, tx, ty)) {
            return hookErr("render_failed", "Failed to composite tile onto contact sheet.");
        }
        const Rectangle dst_rec{static_cast<float>(tx), static_cast<float>(ty),
                                static_cast<float>(prep.tile_width),
                                static_cast<float>(prep.tile_height)};
        ImageDrawRectangleLines(&sheet.img, dst_rec, 1, Color{80, 86, 96, 255});

        const std::string label = toUpperAscii(pv.name);
        const int text_w = MeasureText(label.c_str(), font_size);
        ImageDrawRectangle(&sheet.img, tx + 8, ty + 8, text_w + 2 * pad_x, font_size + 2 * pad_y,
                           Color{24, 28, 34, 210});
        ImageDrawText(&sheet.img, label.c_str(), tx + 8 + pad_x, ty + 8 + pad_y, font_size,
                      Color{245, 247, 250, 255});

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

    return hookOk(
        {
            {"mode", "contact_sheet"},
            {"output", args.output},
            {"width", sheet_w},
            {"height", sheet_h},
            {"tile_width", prep.tile_width},
            {"tile_height", prep.tile_height},
            {"supersample", prep.supersample_factor},
            {"grid", json::array({prep.grid_cols, prep.grid_rows})},
            {"views", std::move(views_json)},
            {"skipped_bounds_geometries", prep.skipped_bounds_geometries},
        },
        /*wrote_files=*/true, prep.warnings);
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
