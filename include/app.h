#pragma once

#include <command.h>
#include <platform_gestures.h>
#include <raygizmo.h>
#include <raylib.h>
#include <robot.h>
#include <xacro.h>

#include <filesystem>
#include <functional>
#include <memory>
#include <nfd.hpp>
#include <optional>
#include <set>
#include <variant>
#include <vector>

// Owns the editor window, UI state, rendering resources, and active robot.
//
// The application coordinates input, the undo/redo command buffer, and the
// off-screen scene render used by the ImGui viewport.
class App {
   public:
    // Creates an application configured from the process command-line arguments.
    App(int argc, char* argv[]);
    ~App() = default;

    // Runs the application event loop until the user closes the window.
    void run();

   private:
    // Initializes the window, renderer, UI integration, and initial robot.
    void setup();
    // Processes one frame of input and updates editor state.
    void update();
    // Renders one complete editor frame.
    void draw();
    // Draws the menu bar and any modal dialogs it owns.
    void drawMenu();
    // Draws the robot scene into the supplied viewport rectangle.
    void drawScene(Rectangle viewport);
    // Draws a stencil-based outline around a selected link.
    void drawSelectionOutline(const std::shared_ptr<urdf::LinkNode>& link, Rectangle viewport);
    // Draws the selected joint's axis and, when applicable, its motion limits.
    void drawJointAxis(const urdf::JointNodePtr& joint);
    // Draws RGB XYZ coordinate frames at every link's world transform.
    void drawLinkFrames() const;
    // Draws per-link centers of mass, principal inertia boxes, and the total robot CoM.
    void drawInertials() const;
    // Draws the scene texture and handles viewport-specific interactions.
    void drawViewport();
    // Recreates the off-screen color and depth-stencil attachments at the given size.
    void recreateSceneTexture(int width, int height);
    // Releases the off-screen scene color texture, framebuffer, and depth-stencil renderbuffer.
    void unloadSceneTexture();
    // Releases graphics and UI resources before the window closes.
    void cleanup();

    // Draws the primary editing controls.
    void drawToolbar();
    // Draws the searchable link/joint hierarchy and drag-and-drop targets.
    void drawRobotTree();
    // Draws properties for the currently selected tree node.
    void drawNodeProperties();
    // Draws the sidebar containing properties and materials.
    void drawSideMenu();
    // Draws the material list and editor.
    void drawMaterialEditor();
    // Draws validation results before a pending save.
    void drawValidationPanel();
    // Renders a single color-coded validation error/warning line.
    static void drawValidationMessage(const urdf::ValidationMessage& msg);
    // Draws a floating pose panel with sliders for every articulated joint.
    void drawJointStatesPanel();
    // Draws a preview-only joint position slider using the active Rad/Deg display unit.
    void drawJointPoseSlider(const urdf::JointNodePtr& joint, const char* label,
                             bool full_width = false);
    // Draws a read-only floating window displaying live exported URDF XML.
    void drawXmlPreviewPanel();
    // Draws the bottom robot summary and mode status bar.
    void drawStatusBar();
    // Refreshes cached robot stats and (when enabled) self-collision pairs when state changes.
    void refreshAnalysisCaches();
    // Draws the Mirror Subtree modal dialog.
    void drawMirrorModal();
    // Draws the Xacro Arguments modal dialog when opening a .xacro with <xacro:arg> declarations.
    void drawXacroArgsModal();
    // Opens the Mirror Subtree dialog targeting the supplied non-root link.
    void openMirrorModal(const urdf::LinkNodePtr& link);
    // Returns the non-root link targeted by Mirror Subtree for the current selection, if any.
    urdf::LinkNodePtr mirrorableLinkForSelection() const;

    // Updates visual materials on links that reference a material.
    //
    // Args:
    //   material_name: Name of the material whose GPU-backed visuals changed.
    void updateLinksUsingMaterial(const std::string& material_name);
    // Creates a callback that refreshes links using a material after an edit.
    //
    // Args:
    //   material_name: Name captured by the returned callback.
    //
    // Returns:
    //   A post-edit callback suitable for an undoable property widget.
    std::function<void()> materialUpdateAction(const std::string& material_name);

    // Standard camera viewpoints selectable via menu or numpad shortcuts.
    enum class CameraPreset { kIsometric, kFront, kBack, kLeft, kRight, kTop, kBottom };

    // Updates camera orbit, pan, zoom, and trackpad gestures from viewport input.
    void updateCamera(const PlatformGestureDelta& gestures);
    // Resets the camera to its default perspective position and target.
    void resetCamera();
    // Moves the camera to a standard orthographic-friendly viewing angle around the current target.
    void setCameraPreset(CameraPreset preset);
    // Toggles between perspective and orthographic camera projections.
    void toggleCameraProjection();
    // Centers the camera target on the currently selected link or joint.
    void focusSelected();
    // Handles application-wide keyboard shortcuts.
    void handleShortcuts();
    // Creates a new empty robot document with a clean undo history.
    void newRobot();
    // Loads a URDF or .xacro file from path, showing an error modal without clobbering state.
    void loadFile(const std::string& path);
    // Parses (and optionally xacro-expands) a document from disk and activates it on success.
    bool loadDocumentFromDisk(
        const std::string& path, bool is_xacro,
        const std::vector<std::pair<std::string, std::string>>& xacro_args = {},
        bool silent_errors = false, bool record_recent = true);
    // Reloads the active URDF or .xacro file from disk, preserving camera, pose, and selection.
    bool reloadCurrentFile(bool silent_errors = false);
    // Polls the active disk file's mtime when Auto-Reload is enabled and reloads on change.
    void pollAutoReload();
    // Resets auto-reload failure tracking and retry backoff state.
    void resetAutoReloadBackoff();
    // Returns the active on-disk source path (current URDF or expanded .xacro source).
    const std::string& activeDiskPath() const;
    // Activates a newly parsed robot, builds GPU geometry/FK, updates paths, and records history.
    void activateLoadedRobot(
        urdf::RobotPtr new_robot, const std::string& file_path, const std::string& xacro_source,
        std::vector<std::pair<std::string, std::string>> xacro_args = {},
        std::optional<std::filesystem::file_time_type> loaded_mtime = std::nullopt,
        bool record_recent = true);
    // Queues the Load Error modal with the given message and optional missing-xacro hint state.
    void queueLoadError(std::string message, bool missing_xacro = false);
    // Reports a load/reload error either silently in the status bar or via the Load Error modal.
    void reportLoadError(std::string message, bool silent, bool missing_xacro = false);
    // Clears any transient reload status badge/error message.
    void clearReloadStatus();
    // Opens a URDF file after confirming that unsaved work can be discarded.
    void openFile();
    // Saves to the current file path, or delegates to Save As if none is set.
    void saveFile();
    // Prompts for a destination path and exports the active robot.
    void saveFileAs();
    // Validates and exports the active robot to path, or opens validation results.
    void saveToPath(const std::string& path);
    // Writes the active robot to path, updating file state or queueing the save-error modal.
    bool writeRobotToPath(const std::string& path);
    // Updates the OS window title with the active filename and dirty marker.
    void updateWindowTitle();
    // Records a successfully opened or saved file in the persisted recent-files list.
    void recordRecentFile(const std::string& path);
    // Resets every joint position q to 0 and recomputes forward kinematics.
    void resetAllJoints();
    // Advances continuous joint-limit sweep animation when enabled.
    void updateJointSweep();
    // Deletes the selected joint or the parent joint of a selected non-root link.
    void deleteSelectedJoint();
    // Clones a non-root link subtree via CloneSubtreeCommand with undo selection cleanup.
    void duplicateSubtree(const urdf::LinkNodePtr& link);
    // Computes the clamped viewport rectangle to the right of the sidebar and below the menu bar.
    Rectangle getViewportRect() const;
    // Selects a tree node and resets transient origin/gizmo/error state.
    void selectNode(const urdf::TreeNodePtr& node);
    // Clears selection, hover, origin, gizmo, and active widget snapshot state.
    void clearSelection();
    // Clears selection/hover if they reference any node inside the detached subtree.
    void clearSelectionIfInSubtree(const urdf::JointNodePtr& detached_root);
    // Returns a container-safe resolver for the currently selected origin, if any.
    std::function<urdf::Origin*()> originResolverForSelection() const;
    // Runs an action immediately or after confirmation when the document is dirty.
    void guardUnsavedChanges(std::function<void()> action);

    // Draws position and Euler-angle controls for an origin.
    void originGui(urdf::Origin& origin, std::function<urdf::Origin*()> resolver);

    // Draws create/edit/delete controls for an optional visual or collision name.
    void menuName(std::optional<std::string>& name,
                  const std::function<std::optional<std::string>*()>& resolver);
    // Draws create/edit/delete controls for an optional visual or collision origin.
    void menuOrigin(std::optional<urdf::Origin>& origin,
                    const std::function<std::optional<urdf::Origin>*()>& resolver);
    // Draws material assignment controls for one visual element on link.
    void menuMaterial(const urdf::LinkNodePtr& link, size_t visual_index);
    // Draws geometry type selector and dimension/mesh controls for a visual or collision slot.
    void menuGeometry(const ModelTarget& target);

    // Draws inertial mass, origin, inertia tensor, and geometry-based auto-compute controls.
    void menuPropertiesInertial(const urdf::LinkNodePtr& link_node);
    // Draws inspector controls for collision element i on link_node.
    void menuPropertiesCollisions(const urdf::LinkNodePtr& link_node, int i);

    static constexpr float kMinSidePanelWidth = 220.0F;
    static constexpr float kMinViewportWidth = 100.0F;
    static constexpr float kStatusBarHeight = 24.0F;
    static constexpr float kPrismaticDefaultRange = 1.0F;

    // Declare robot_ before command_buffer_ so commands referencing robot_ destroy first.
    std::shared_ptr<urdf::Robot> robot_;
    CommandBuffer command_buffer_;

    Camera camera_;
    Shader shader_;
    Shader outline_shader_;
    int outline_loc_width_ = -1;
    int outline_loc_viewport_ = -1;
    int outline_loc_color_ = -1;
    int outline_loc_center_ = -1;

    NFD::Guard nfdguard_;

    RenderTexture2D scene_texture_{};
    unsigned int depth_stencil_rbo_ = 0;
    bool viewport_hovered_{false};
    bool camera_mmb_dragging_{false};
    Rectangle viewport_hud_rect_{};

    bool bShowGrid_;
    bool bGizmoSnap_{false};
    bool bSupersampling_{true};
    bool bShowVisuals_{true};
    bool bXRayVisuals_{false};
    bool bShowCollisions_{true};
    bool bShowLinkFrames_{false};
    bool bShowInertials_{false};
    bool bShowValidation_{false};
    bool bShowJointStates_{false};
    bool bShowXmlPreview_{false};
    bool bDisplayDegrees_{false};
    bool bCheckSelfCollisions_{false};
    bool bWindowShouldClose_;
    int menubar_height_{0};
    float side_panel_width_{350.0F};
    bool pending_about_{false};
    std::string rename_error_;
    std::string material_rename_error_;
    std::string inertial_error_;

    char tree_filter_[128] = {};

    urdf::TreeNodePtr hovered_node_;
    urdf::TreeNodePtr selected_node_;
    urdf::OriginRef selected_origin_ref_;

    // Encodes a requested properties tab: -1 is none, 0..N-1 are visuals,
    // and subsequent values are collision indices offset by the visual count.
    int pending_tab_ = -1;

    // Tracks validation that must be acknowledged before a save proceeds.
    std::vector<urdf::ValidationMessage> validation_results_;
    bool pending_save_ = false;
    std::string pending_save_path_;

    // Stores an action deferred until the user confirms discarding unsaved work.
    bool pending_discard_ = false;
    std::function<void()> discard_action_;

    // Tracks a URDF/xacro load failure to display in the Load Error modal.
    bool pending_load_error_ = false;
    bool load_error_missing_xacro_ = false;
    double xacro_cmd_copied_until_ = 0.0;
    std::string load_error_message_;

    // Tracks pending .xacro argument overrides before invoking the xacro CLI.
    struct PendingXacroArgRow {
        std::string name;
        std::string original_default;
        std::string current_value;
        bool has_default = false;
    };
    bool pending_xacro_args_ = false;
    std::string pending_xacro_path_;
    std::vector<PendingXacroArgRow> pending_xacro_args_list_;

    // Tracks a URDF save failure to display in the Save Error modal.
    bool pending_save_error_ = false;
    std::string save_error_message_;

    // Mirror Subtree modal state.
    bool pending_mirror_ = false;
    urdf::LinkNodePtr mirror_source_link_;
    urdf::MirrorAxis mirror_axis_ = urdf::MirrorAxis::kY;
    std::string mirror_find_;
    std::string mirror_replace_;
    bool mirror_mesh_scale_ = true;
    bool mirror_custom_naming_ = false;

    // Cached live URDF XML preview state.
    std::string xml_preview_cache_;
    const urdf::Robot* xml_preview_robot_ = nullptr;
    uint64_t xml_preview_revision_ = 0;
    size_t xml_preview_lines_ = 0;
    double xml_copied_until_ = 0.0;

    // Cached robot summary statistics and self-collision results.
    urdf::RobotStats robot_stats_;
    std::vector<urdf::SelfCollisionPair> self_collisions_;
    std::vector<std::string> skipped_collision_geometries_;
    std::set<const urdf::LinkNode*> colliding_links_;
    const urdf::Robot* analysis_robot_ = nullptr;
    uint64_t analysis_cmd_rev_ = 0;
    uint64_t analysis_pose_rev_ = 0;
    bool analysis_checked_collisions_ = false;

    // Joint motion sweep & named pose presets state.
    bool bJointSweepActive_ = false;
    float joint_sweep_phase_ = 0.0F;
    float joint_sweep_speed_ = 1.0F;
    std::map<std::string, std::map<std::string, float>> saved_poses_;
    std::string new_pose_name_;
    std::string pose_feedback_msg_;
    double pose_feedback_until_ = 0.0;

    // Tracks startup CLI path, active file path for Save/Save As, and cached window title.
    std::string initial_file_path_;
    std::string current_file_path_;
    std::string loaded_xacro_source_;
    std::vector<std::pair<std::string, std::string>> loaded_xacro_args_;
    bool bAutoReload_{false};
    std::optional<std::filesystem::file_time_type> watched_file_mtime_;
    std::optional<std::filesystem::file_time_type> failed_reload_mtime_;
    int failed_reload_attempts_ = 0;
    double next_auto_reload_retry_ = 0.0;
    double last_auto_reload_poll_ = 0.0;
    std::string reload_status_msg_;
    bool reload_status_is_error_ = false;
    double reload_status_until_ = 0.0;
    std::string last_window_title_;
    std::vector<std::string> recent_files_;
    std::filesystem::path recent_files_path_;

    RGizmo gizmo_;

    // Captures the origin once per gizmo drag so the complete drag is undoable.
    RGizmoState prev_gizmo_state_ = RGIZMO_STATE_COLD;
    std::function<urdf::Origin*()> gizmo_drag_resolver_;
    std::function<std::optional<urdf::Origin>*()> gizmo_drag_opt_resolver_;
    std::optional<urdf::Origin> snapshot_gizmo_origin_;
    std::optional<urdf::Origin> snapshot_gizmo_opt_origin_;
    std::optional<urdf::Origin> gizmo_unsnapped_origin_;
    bool prev_gizmo_snap_ = false;
    bool gizmo_drag_active_ = false;

    // Captures an ImGui widget's value on activation; only one widget is active at a time.
    using WidgetSnapshot =
        std::variant<std::monostate, float, Vector3, std::string, urdf::Origin, Vector4>;
    WidgetSnapshot widget_snapshot_;

    // Draws an undoable numeric input and invokes post_action after each committed edit.
    void inputFloatUndoable(const char* label, float& value, float step = 0, float step_fast = 0,
                            const char* fmt = "%.3f", std::function<void()> post_action = nullptr);
    // Draws an undoable scalar input that converts radians <-> degrees when is_angular and
    // bDisplayDegrees_ are both true, using stable "###id" ImGui labels.
    void inputAngleUndoable(const char* base_label, const char* id, float& rad_value,
                            bool is_angular, const char* deg_suffix = "deg", float step = 0,
                            float step_fast = 0, std::function<void()> post_action = nullptr);
    // Draws an undoable three-component floating-point input bound to a stable Vector3 reference.
    void inputFloat3Undoable(const char* label, Vector3& vec, const char* fmt = "%.3f",
                             std::function<void()> post_action = nullptr);
    // Draws an undoable three-component input backed by a container-safe Vector3* resolver.
    void inputFloat3UndoableWithResolver(const char* label, Vector3& vec,
                                         std::function<Vector3*()> resolver,
                                         const char* fmt = "%.3f",
                                         std::function<void()> post_action = nullptr);
    // Draws an undoable text input bound to a stable std::string reference.
    void inputTextUndoable(const char* label, std::string& str,
                           std::function<void()> post_action = nullptr);
    // Draws an undoable text input backed by a container-safe std::string* resolver and optional
    // hint.
    void inputTextUndoableWithResolver(const char* label, std::string& str,
                                       std::function<std::string*()> resolver,
                                       std::function<void()> post_action = nullptr,
                                       const char* hint = nullptr);
    // Draws an undoable RGBA color editor.
    void inputColorEdit4UndoableWithResolver(const char* label, Vector4& color,
                                             std::function<Vector4*()> resolver,
                                             std::function<void()> post_action = nullptr);
};
