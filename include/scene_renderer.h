#pragma once

#include <agent_protocol.h>
#include <raylib.h>
#include <robot.h>

#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace render {

// Standard camera viewpoints selectable via menu, shortcuts, or agent render presets.
enum class CameraPreset { kIsometric, kFront, kBack, kLeft, kRight, kTop, kBottom };

// Parses a camera preset name ("iso", "front", "back", "left", "right", "top", "bottom").
std::optional<CameraPreset> parseCameraPreset(const std::string& name);

// Returns the unit viewing direction from target toward camera for preset.
Vector3 cameraPresetDirection(CameraPreset preset);

// Non-copyable RAII wrapper for an off-screen RGBA + depth-stencil framebuffer.
// Call reset() while the OpenGL context is still active.
class SceneFramebuffer {
   public:
    SceneFramebuffer() = default;
    ~SceneFramebuffer();
    SceneFramebuffer(const SceneFramebuffer&) = delete;
    SceneFramebuffer& operator=(const SceneFramebuffer&) = delete;

    // Recreates the framebuffer attachments if width or height differs from the current size.
    void ensureSize(int width, int height);
    // Releases existing attachments and allocates fresh color and depth-stencil buffers.
    void recreate(int width, int height);
    // Releases all GPU attachments and zeroes handles (safe to call repeatedly).
    void reset();

    const RenderTexture2D& target() const { return render_texture_; }
    Texture2D& colorTexture() { return render_texture_.texture; }
    unsigned int id() const { return render_texture_.id; }
    int width() const { return render_texture_.texture.width; }
    int height() const { return render_texture_.texture.height; }
    bool valid() const {
        return render_texture_.id != 0 && render_texture_.texture.id != 0 && width() > 0 &&
               height() > 0;
    }

   private:
    RenderTexture2D render_texture_{};
    unsigned int depth_stencil_rbo_ = 0;
};

// Parameters for a pure, side-effect-free 3D scene render pass.
struct SceneRenderParams {
    Camera camera{};
    Rectangle viewport{};
    bool show_grid = true;
    bool show_visuals = true;
    bool xray_visuals = false;
    bool show_collisions = true;
    bool show_link_frames = false;
    bool show_inertials = false;
    urdf::LinkNodePtr hovered_link;
    urdf::LinkNodePtr selected_link;
    urdf::JointNodePtr selected_joint;
    const std::set<const urdf::LinkNode*>* colliding_links = nullptr;
    Color background = LIGHTGRAY;
};

// Initializes a hidden OpenGL 3.3 window after pre-probing GLFW so displayless hosts fail
// cleanly instead of crashing inside raylib 5.5's InitWindow() -> rlglInit().
bool initHiddenGlWindow(const char* title, int trace_log_level, std::string& error_out);

// Loads and validates the embedded 3-point Phong lighting shader.
bool createLightingShader(Shader& out_shader, std::string& error_out);

// Draws a Z-up ground reference grid on the XY plane centered at the origin.
void drawGridZUp(int slices, float spacing);

// Draws RGB world coordinate axes of the given length from the origin (+X red, +Y green, +Z blue).
void drawWorldAxes(float length);

// Draws RGB XYZ coordinate frames at every link's world transform.
void drawLinkFrames(const urdf::Robot& robot);

// Draws per-link centers of mass, principal inertia boxes, and the total robot CoM.
void drawInertials(const urdf::Robot& robot);

// Renders robot into the currently bound framebuffer without mutating UI or robot state.
// Optional extra_3d_overlays runs inside BeginMode3D() after robot/frame/inertial overlays.
void renderScene(const urdf::RobotPtr& robot, Shader lighting_shader,
                 const SceneRenderParams& params,
                 const std::function<void()>& extra_3d_overlays = nullptr);

// Projected 8-corner AABB viewport framing diagnostics (normalized [0,1]x[0,1], origin top-left).
struct FramingReport {
    bool valid = false;
    float u_min = 0.0F;
    float v_min = 0.0F;
    float u_max = 0.0F;
    float v_max = 0.0F;
    bool clipped = false;
    std::vector<std::string> clipped_edges;
};

enum class RenderMode { kSingle, kContactSheet, kFiles };

struct PreparedView {
    std::string name;
    std::string output;
    Camera cam{};
    double near_clip = 0.01;
    double far_clip = 1000.0;
    FramingReport framing;
    Vector3 dir{};
    float half_d = 0.0F;
};

struct PreparedRender {
    RenderMode mode = RenderMode::kSingle;
    int tile_width = 0;
    int tile_height = 0;
    int supersample_factor = 1;
    int grid_cols = 1;
    int grid_rows = 1;
    std::vector<PreparedView> views;
    SceneRenderParams opts;
    bool highlight_self_collisions = false;
    std::set<const urdf::LinkNode*> colliding_links;
    size_t skipped_bounds_geometries = 0;
};

// Pure-CPU validation, destination checks, camera fitting, clip-plane selection, and framing
// diagnostics for a render request (runs without requiring an OpenGL context).
std::optional<agent::HookResult> prepareRenderRequest(const urdf::RobotPtr& robot,
                                                      const agent::RenderSceneArgs& args,
                                                      PreparedRender& out);

// Expands args.output into all paths a render command will write ('{view}' per preset, else
// {args.output}).
std::vector<std::string> expandRenderOutputPaths(const agent::RenderSceneArgs& args);

// Validates destination, computes camera framing/overlays, renders PNG(s), and returns the
// structured HookResult payload. Restores lighting_shader's viewPos when restore_camera_pos is set.
agent::HookResult executeRenderCommand(SceneFramebuffer& capture_fb, const urdf::RobotPtr& robot,
                                       Shader lighting_shader, const agent::RenderSceneArgs& args,
                                       const Vector3* restore_camera_pos = nullptr);

// Lazily initializes a hidden OpenGL window (FLAG_WINDOW_HIDDEN) for headless CLI PNG rendering.
// Declare BEFORE RobotPtr / CommandBuffer so all robot GPU resources are released before
// CloseWindow() runs on destruction.
class HeadlessRenderSession {
   public:
    HeadlessRenderSession() = default;
    ~HeadlessRenderSession();
    HeadlessRenderSession(const HeadlessRenderSession&) = delete;
    HeadlessRenderSession& operator=(const HeadlessRenderSession&) = delete;

    // Executes one headless 'render' command on robot using the hidden GL context.
    // When sync_shader_out is non-null, writes the active lighting shader so subsequent mutations
    // in the same batch build GPU models with matching lighting.
    agent::HookResult render(const urdf::RobotPtr& robot, const agent::RenderSceneArgs& args,
                             Shader* sync_shader_out = nullptr);

    // Releases framebuffer, shader, and hidden window resources (safe to call repeatedly).
    void shutdown();

   private:
    bool ensureReady(const urdf::RobotPtr& robot, Shader& out_shader, std::string& error_code_out,
                     std::string& error_out);

    bool window_open_ = false;
    Shader shader_{};
    SceneFramebuffer capture_fb_;
    std::weak_ptr<urdf::Robot> gpu_robot_;
};

}  // namespace render
