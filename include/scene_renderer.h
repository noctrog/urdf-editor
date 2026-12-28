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
//
// Returns:
//   Matching CameraPreset, or std::nullopt if name is not a recognized preset.
std::optional<CameraPreset> parseCameraPreset(const std::string& name);

// Returns the unit viewing direction from target toward camera for preset.
Vector3 cameraPresetDirection(CameraPreset preset);

// Returns the unit viewing direction from target toward camera for Z-up spherical angles
// (azimuth_deg = 0 -> +X front, +90 -> +Y left; elevation_deg = 0 -> horizon, +90 -> +Z top).
Vector3 sphericalViewDirection(float azimuth_deg, float elevation_deg);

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

    // Accessors for the underlying raylib framebuffer, color texture, GL handle, and pixel size.
    const RenderTexture2D& target() const { return render_texture_; }
    Texture2D& colorTexture() { return render_texture_.texture; }
    unsigned int id() const { return render_texture_.id; }
    int width() const { return render_texture_.texture.width; }
    int height() const { return render_texture_.texture.height; }
    // Returns true when both FBO and color texture handles are allocated with positive dimensions.
    bool valid() const {
        return render_texture_.id != 0 && render_texture_.texture.id != 0 && width() > 0 &&
               height() > 0;
    }

   private:
    // Underlying raylib FBO and RGBA8 color attachment.
    RenderTexture2D render_texture_{};
    // OpenGL renderbuffer ID for combined 24-bit depth and 8-bit stencil storage.
    unsigned int depth_stencil_rbo_ = 0;
};

// Parameters for a pure, side-effect-free 3D scene render pass.
struct SceneRenderParams {
    // Active 3D camera (position, target, up, fovy/ortho height, and projection mode).
    Camera camera{};
    // Target viewport rectangle in pixels.
    Rectangle viewport{};
    // Draw the Z-up ground grid and world RGB axes.
    bool show_grid = true;
    // Draw link visual geometry.
    bool show_visuals = true;
    // Render visual meshes semi-transparently to reveal internal geometry.
    bool xray_visuals = false;
    // Draw link collision geometry.
    bool show_collisions = true;
    // Draw RGB XYZ axes at each link's world transform.
    bool show_link_frames = false;
    // Draw per-link CoM spheres, principal inertia boxes, and total robot CoM.
    bool show_inertials = false;
    // Link currently under the pointer (highlighted when non-null).
    urdf::LinkNodePtr hovered_link;
    // Currently selected link (outlined when non-null).
    urdf::LinkNodePtr selected_link;
    // Currently selected joint (reserved for joint-level overlays).
    urdf::JointNodePtr selected_joint;
    // Non-owning set of links to highlight as self-colliding (nullable).
    const std::set<const urdf::LinkNode*>* colliding_links = nullptr;
    // Clear color for the framebuffer (alpha < 255 enables transparent PNG export).
    Color background = LIGHTGRAY;
    // Draw a planar projected shadow of the robot onto the ground plane z = ground_shadow_z.
    bool ground_shadow = false;
    // World Z coordinate of the ground shadow receiver plane in meters.
    float ground_shadow_z = 0.0F;
    // Use balanced bright studio 4-point lighting instead of the default 3-point rig.
    bool studio_lighting = false;
};

// Initializes a hidden OpenGL 3.3 window after pre-probing GLFW so displayless hosts fail
// cleanly instead of crashing inside raylib 5.5's InitWindow() -> rlglInit().
//
// Args:
//   title: Window title passed to raylib's InitWindow().
//   trace_log_level: Raylib trace log level (e.g. LOG_NONE for headless JSON CLI output).
//   error_out: Populated with a diagnostic message on failure.
//
// Returns:
//   True if the hidden OpenGL window was initialized and is ready for rendering.
bool initHiddenGlWindow(const char* title, int trace_log_level, std::string& error_out);

// Loads and validates the embedded 3-point Phong lighting shader.
//
// Args:
//   out_shader: Receives the compiled shader with uniform locations and studio lights configured.
//   error_out: Populated with a diagnostic message on failure.
//
// Returns:
//   True on success; false if shader compilation or required uniform lookups failed.
bool createLightingShader(Shader& out_shader, std::string& error_out);

// Draws a Z-up ground reference grid on the XY plane centered at the origin.
//
// Args:
//   slices: Total number of grid cells spanning each axis.
//   spacing: Distance between adjacent grid lines in meters.
void drawGridZUp(int slices, float spacing);

// Draws RGB world coordinate axes of the given length from the origin (+X red, +Y green, +Z blue).
void drawWorldAxes(float length);

// Draws RGB XYZ coordinate frames at every link's world transform.
void drawLinkFrames(const urdf::Robot& robot);

// Draws per-link centers of mass, principal inertia boxes, and the total robot CoM.
void drawInertials(const urdf::Robot& robot);

// Renders robot into the currently bound framebuffer without mutating UI or robot state.
//
// Args:
//   robot: Robot to draw (may be null to render only background, grid, and extra overlays).
//   lighting_shader: Active Phong lighting shader whose viewPos uniform is updated.
//   params: Camera, overlay flags, selection highlights, and background color for this pass.
//   extra_3d_overlays: Optional callback invoked inside BeginMode3D() after robot overlays.
void renderScene(const urdf::RobotPtr& robot, Shader lighting_shader,
                 const SceneRenderParams& params,
                 const std::function<void()>& extra_3d_overlays = nullptr);

// Projected per-geometry viewport framing diagnostics (normalized [0,1]x[0,1], origin top-left).
struct FramingReport {
    // True if at least one geometry sample was evaluated against the camera frustum.
    bool valid = false;
    // True if at least one geometry sample projected onto the image plane (u/v bounds are valid).
    bool has_screen_bounds = false;
    // Minimum projected horizontal and vertical coordinates (top-left of screen-space bounds).
    float u_min = 0.0F;
    float v_min = 0.0F;
    // Maximum projected horizontal and vertical coordinates (bottom-right of screen-space bounds).
    float u_max = 0.0F;
    float v_max = 0.0F;
    // True if any geometry sample falls outside the viewport or beyond the near/far clip planes.
    bool clipped = false;
    // Names of clipped boundaries ("left", "right", "top", "bottom", "near", "far").
    std::vector<std::string> clipped_edges;
    // Auto-fit orthographic height in meters for this view (populated when projection == "ortho").
    std::optional<float> recommended_ortho_height;
    // Projected ground-shadow framing diagnostics (populated when ground_shadow is enabled).
    bool has_shadow_bounds = false;
    float shadow_u_min = 0.0F;
    float shadow_v_min = 0.0F;
    float shadow_u_max = 0.0F;
    float shadow_v_max = 0.0F;
    bool shadow_clipped = false;
    std::vector<std::string> shadow_clipped_edges;
};

// Output layout mode for a render command.
enum class RenderMode { kSingle, kContactSheet, kFiles };

// Resolved camera, clip planes, output path, and framing diagnostics for a single view.
struct PreparedView {
    // View preset name ("iso", "front", etc.) or "custom" for explicit eye/target cameras.
    std::string name;
    // Destination PNG file path for this view (or the shared contact sheet path).
    std::string output;
    // Configured raylib camera positioned to frame the target geometry samples.
    Camera cam{};
    // Near and far depth clip planes in meters applied during offscreen capture.
    double near_clip = 0.01;
    double far_clip = 1000.0;
    // Projected viewport coverage and clipping diagnostics for this view.
    FramingReport framing;
    // Unit direction from target toward camera (used for shared-scale ortho standoffs).
    Vector3 dir{};
    // Half-extent of the framed geometry samples along the view direction, in meters.
    float half_d = 0.0F;
};

// Validated, CPU-computed render plan produced by prepareRenderRequest().
struct PreparedRender {
    // Selected single-image, contact-sheet, or multi-file output layout.
    RenderMode mode = RenderMode::kSingle;
    // Dimensions of each rendered view tile in pixels.
    int tile_width = 0;
    int tile_height = 0;
    // Height in pixels reserved for the non-overlapping top label bar on contact-sheet tiles.
    int label_bar_height = 0;
    // 3D viewport height in pixels inside each tile (tile_height - label_bar_height).
    int render_tile_height = 0;
    // Offscreen supersampling factor (1 = native resolution, 2 = 2x SSAA).
    int supersample_factor = 1;
    // Contact-sheet grid dimensions (1x1 for single-image and multi-file modes).
    int grid_cols = 1;
    int grid_rows = 1;
    // Ordered list of prepared views to capture.
    std::vector<PreparedView> views;
    // Shared overlay flags and background settings for all views.
    SceneRenderParams opts;
    // True when the "self-collisions" overlay was requested.
    bool highlight_self_collisions = false;
    // Non-owning link pointers flagged as self-colliding (valid while robot stays unchanged).
    std::set<const urdf::LinkNode*> colliding_links;
    // Count of geometries skipped during AABB calculation (e.g. missing mesh files).
    size_t skipped_bounds_geometries = 0;
    // Framing scope evaluated for auto-fit and clipping diagnostics:
    // "robot", "link", "link_subtree", "joint_child", or "joint_subtree".
    std::string framing_scope = "robot";
    // Resolved focused link name when framing a single link, subtree, or joint child.
    std::optional<std::string> focus_link;
    // Resolved focused joint name when focus_joint was specified.
    std::optional<std::string> focus_joint;
    // Non-fatal warnings surfaced in the render response envelope (e.g. missing meshes).
    std::vector<std::string> warnings;
};

// Pure-CPU validation, destination checks, camera fitting, clip-plane selection, and framing
// diagnostics for a render request (runs without requiring an OpenGL context).
//
// Args:
//   robot: Loaded robot to inspect for bounds and self-collisions.
//   args: Parsed agent render command arguments.
//   out: Populated with the validated render plan on success.
//
// Returns:
//   std::nullopt on success, or an error HookResult describing the validation failure.
std::optional<agent::HookResult> prepareRenderRequest(const urdf::RobotPtr& robot,
                                                      const agent::RenderSceneArgs& args,
                                                      PreparedRender& out);

// Expands args.output into all file paths a render command will write.
//
// Args:
//   args: Render command arguments containing output template and optional view list.
//
// Returns:
//   Expanded per-view paths when '{view}' is used with args.views, {args.output} otherwise,
//   or an empty vector if any view name is unrecognized.
std::vector<std::string> expandRenderOutputPaths(const agent::RenderSceneArgs& args);

// Validates destination, computes camera framing/overlays, renders PNG(s), and returns the
// structured HookResult payload.
//
// Args:
//   capture_fb: Reusable offscreen framebuffer for capturing each view.
//   robot: Loaded robot to render.
//   lighting_shader: Active Phong lighting shader.
//   args: Parsed agent render command arguments.
//   restore_camera_pos: Optional interactive camera position to restore in lighting_shader on exit.
//
// Returns:
//   Structured HookResult with output metadata on success or error details on failure.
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
    //
    // Args:
    //   robot: Loaded robot to render.
    //   args: Parsed agent render command arguments.
    //   sync_shader_out: If non-null, receives the active lighting shader so subsequent mutations
    //                    in the same batch build GPU models with matching lighting.
    //
    // Returns:
    //   Structured HookResult with rendered output metadata or an error payload.
    agent::HookResult render(const urdf::RobotPtr& robot, const agent::RenderSceneArgs& args,
                             Shader* sync_shader_out = nullptr);

    // Releases framebuffer, shader, and hidden window resources (safe to call repeatedly).
    void shutdown();

   private:
    // Lazily opens the hidden GL window, compiles the lighting shader, and uploads robot geometry
    // when rendering a new Robot instance.
    bool ensureReady(const urdf::RobotPtr& robot, Shader& out_shader, std::string& error_code_out,
                     std::string& error_out);

    // True while the hidden GLFW/raylib OpenGL context is open.
    bool window_open_ = false;
    // Embedded 3-point Phong lighting shader owned by this session.
    Shader shader_{};
    // Reusable offscreen framebuffer for PNG captures.
    SceneFramebuffer capture_fb_;
    // Last Robot instance whose GPU models were built against shader_.
    std::weak_ptr<urdf::Robot> gpu_robot_;
};

}  // namespace render
