#pragma once

#include <agent_ipc.h>
#include <command.h>
#include <platform_gestures.h>
#include <raygizmo.h>
#include <raylib.h>
#include <robot.h>
#include <scene_renderer.h>
#include <xacro.h>

#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <nfd.hpp>
#include <optional>
#include <set>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

// Owns the editor window, UI state, rendering resources, and active robot.
//
// The application coordinates input, the undo/redo command buffer, and the
// off-screen scene render used by the ImGui viewport.
class App {
   public:
    // Creates an application configured from the process command-line arguments.
    //
    // Args:
    //   argc: Argument count passed to main().
    //   argv: Argument vector supporting an optional file path, --agent-bridge, --headless, and -v.
    App(int argc, char* argv[]);
    ~App() = default;

    // Runs the application event loop until the user closes the window.
    void run();

    // Process exit code (non-zero if headless initialization or agent bridge startup fails).
    int exitCode() const { return exit_code_; }

   private:
    // Initializes the window, renderer, UI integration, and initial robot.
    void setup();
    // Processes one frame of input and updates editor state.
    void update();
    // Renders one complete editor frame.
    void draw();
    // Draws the menu bar and any modal dialogs it owns.
    void drawMenu();
    // Draws the robot scene into the supplied viewport rectangle (interactive viewport pass).
    void drawScene(Rectangle viewport);
    // Local aliases for scene renderer types used by viewport and capture passes.
    using SceneRenderParams = render::SceneRenderParams;
    using CameraPreset = render::CameraPreset;
    using SceneFramebuffer = render::SceneFramebuffer;
    // Pure scene rendering pass with no input reads, gizmo mutations, or framebuffer rebinding.
    void renderSceneOnly(const SceneRenderParams& params);
    // Draws a stencil-based outline around a selected link.
    void drawSelectionOutline(const std::shared_ptr<urdf::LinkNode>& link, Rectangle viewport);
    // Draws the selected joint's axis and, when applicable, its motion limits.
    void drawJointAxis(const urdf::JointNodePtr& joint);
    // Draws the scene texture and handles viewport-specific interactions.
    void drawViewport();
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
    // Identifies which entity a validated rename InputText targets without allocating callbacks.
    using RenameTarget =
        std::variant<std::monostate, urdf::LinkNodePtr, urdf::JointNodePtr, std::string>;

    // Validates candidate for target, updates rename error state, and queues a Rename*Command.
    void applyRename(const RenameTarget& target, const std::string& candidate);
    // Draws a validated std::string rename InputText that commits on Enter, blur, or unmount.
    void drawValidatedRenameInput(const char* label, RenameTarget target,
                                  bool show_inline_error = true);
    // Validates and commits any in-progress rename draft before a selection/document/unmount
    // change.
    void flushPendingRename();
    // Draws the bottom robot summary and mode status bar.
    void drawStatusBar();
    // Draws whichever modal dialog is currently held by active_modal_.
    void drawActiveModal();
    // Returns true if a modal dialog is active or queued to open.
    bool hasOpenModal() const { return !std::holds_alternative<std::monostate>(active_modal_); }
    // Dismisses an active MirrorModal safely without orphaning an open ImGui popup.
    void dismissMirrorModal();
    // Replaces active_modal_ with modal and flags ImGui to open it on the next draw pass.
    template <typename ModalT>
    void openModal(ModalT&& modal) {
        active_modal_.emplace<std::decay_t<ModalT>>(std::forward<ModalT>(modal));
        modal_needs_open_ = true;
    }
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

    // Updates camera orbit, pan, zoom, and trackpad gestures from viewport input.
    void updateCamera(const PlatformGestureDelta& gestures);
    // Resets the camera to its default perspective position and target.
    void resetCamera();
    // Moves the camera to a standard orthographic-friendly viewing angle around the current target.
    void setCameraPreset(CameraPreset preset);
    // Toggles between perspective and orthographic camera projections.
    void toggleCameraProjection();
    // Centers and frames the camera on the currently selected link or joint.
    void focusSelected();
    // Centers and frames the camera on a specific link or joint node (recording focused_node_).
    // When use_sub_origin is true and node matches selected_node_, centers on the active visual/
    // collision/inertial sub-origin instead of the link's full bounds.
    void focusNode(const urdf::TreeNodePtr& node, bool use_sub_origin = false);
    // Returns camera focus to the robot root / full robot bounds and clears non-root focus state.
    void focusRoot();
    // Returns true when camera focus is currently locked onto a non-root link or joint.
    bool isFocusedOnNonRoot() const;
    // Handles application-wide keyboard shortcuts.
    void handleShortcuts();
    // Creates a new empty robot document with a clean undo history.
    void newRobot();
    // Loads a URDF or .xacro file from path, showing an error modal without clobbering state.
    void loadFile(const std::string& path);
    // Parses (and optionally xacro-expands) a document from disk and activates it on success.
    //
    // Args:
    //   path: Filesystem path to the .urdf/.xml or .xacro file.
    //   is_xacro: When true, runs xacro expansion before parsing the resulting URDF XML.
    //   xacro_args: Optional (name, value) overrides forwarded to xacro.
    //   silent_errors: When true, records errors in the status bar instead of opening a modal.
    //   record_recent: When true, adds the loaded path to the persisted recent-files list.
    //   error_out: Optional destination for error text; suppresses GUI banners/modals when set.
    //
    // Returns:
    //   True if the document loaded and became active, false otherwise.
    bool loadDocumentFromDisk(
        const std::string& path, bool is_xacro,
        const std::vector<std::pair<std::string, std::string>>& xacro_args = {},
        bool silent_errors = false, bool record_recent = true, std::string* error_out = nullptr);
    // Reloads the active URDF or .xacro file from disk, preserving camera, pose, and selection.
    bool reloadCurrentFile(bool silent_errors = false);
    // Polls the active disk file's mtime when Auto-Reload is enabled and reloads on change.
    void pollAutoReload();
    // Activates a newly parsed robot, builds GPU geometry/FK, updates paths, and records history.
    void activateLoadedRobot(
        urdf::RobotPtr new_robot, const std::string& file_path, const std::string& xacro_source,
        std::vector<std::pair<std::string, std::string>> xacro_args = {},
        std::optional<std::filesystem::file_time_type> loaded_mtime = std::nullopt,
        bool record_recent = true);
    // Reports a load/reload error either silently in the status bar or via the Load Error modal.
    void reportLoadError(std::string message, bool silent, bool missing_xacro = false);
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
    // Creates a new fixed joint and child link beneath parent.
    void createJoint(const urdf::LinkNodePtr& parent);
    // Deletes the selected joint or the parent joint of a selected non-root link.
    void deleteSelectedJoint();
    // Clones a non-root link subtree via CloneSubtreeCommand.
    void duplicateSubtree(const urdf::LinkNodePtr& link);
    // Undoes the last command and reconciles UI selection against the updated tree.
    void performUndo();
    // Redoes the next command and reconciles UI selection against the updated tree.
    void performRedo();
    // Computes the clamped viewport rectangle to the right of the sidebar and below the menu bar.
    Rectangle getViewportRect() const;
    // Commits any active widget/gizmo edit transaction and executes queued commands.
    void commitActiveEdits();
    // Resets transient gizmo drag/snap state to cold.
    void resetGizmoState();
    // Applies a new selected node and resets transient origin/gizmo/error state without committing.
    void assignSelectedNode(const urdf::TreeNodePtr& node);
    // Selects a tree node after committing active edits.
    void selectNode(const urdf::TreeNodePtr& node);
    // Clears selection, hover, origin, gizmo, and modal target state.
    void clearSelection();
    // Drops selection/hover/origin/modal references that are no longer attached to robot_.
    void reconcileSelection();
    // Runs an action immediately or after confirmation when the document is dirty.
    void guardUnsavedChanges(std::function<void()> action);

    // Draws material assignment controls for one visual element on link.
    void menuMaterial(const urdf::LinkNodePtr& link, size_t visual_index);
    // Draws geometry type selector and dimension/mesh controls for a visual or collision slot.
    void menuGeometry(const ModelTarget& target);

    // Draws inertial mass, origin, inertia tensor, and geometry-based auto-compute controls.
    void menuPropertiesInertial(const urdf::LinkNodePtr& link_node);
    // Draws inspector controls for collision element i on link_node.
    void menuPropertiesCollisions(const urdf::LinkNodePtr& link_node, int i);

    // Layout and widget bounds (logical pixels, except kPrismaticDefaultRange in meters).
    static constexpr float kMinSidePanelWidth = 220.0F;
    static constexpr float kMinViewportWidth = 100.0F;
    static constexpr float kStatusBarHeight = 24.0F;
    // Default half-range in meters for unbounded prismatic joint sliders and axis overlays.
    static constexpr float kPrismaticDefaultRange = 1.0F;

    // Active robot model (declared before command_buffer_ so commands referencing robot_ destroy
    // first).
    std::shared_ptr<urdf::Robot> robot_;
    // Undo/redo command history and dirty save-point state for robot_.
    CommandBuffer command_buffer_;

    // Active 3D viewport camera (Z-up, perspective or orthographic).
    Camera camera_{};
    // Shared lighting shader bound to visual and collision geometry models.
    Shader shader_{};
    // Screen-space stencil outline shader highlighting the selected link.
    Shader outline_shader_{};
    // Cached uniform locations in outline_shader_ (-1 if not found).
    int outline_loc_width_ = -1;
    int outline_loc_viewport_ = -1;
    int outline_loc_color_ = -1;
    int outline_loc_center_ = -1;

    // RAII guard initializing Native File Dialog for the application lifetime.
    NFD::Guard nfdguard_;

    // Off-screen framebuffer for the interactive 3D viewport (optionally 2x supersampled).
    SceneFramebuffer scene_fb_;
    // Dedicated off-screen framebuffer for Agent IPC headless and snapshot renders.
    SceneFramebuffer capture_fb_;
    // True when the mouse cursor is over the 3D viewport and outside its overlay HUD.
    bool viewport_hovered_{false};
    // True while a middle-mouse-button camera orbit or pan drag is active.
    bool camera_mmb_dragging_{false};
    // Screen-space bounding rectangle of the top-right viewport camera HUD for hit masking.
    Rectangle viewport_hud_rect_{};

    // Viewport display, panel visibility, and interaction toggles.
    bool bShowGrid_;                // Draws the reference ground grid.
    bool bGizmoSnap_{false};        // Snaps gizmo translation/rotation to fixed increments.
    bool bSupersampling_{true};     // Renders the 3D viewport at 2x resolution for AA.
    bool bShowVisuals_{true};       // Renders link visual geometry meshes.
    bool bXRayVisuals_{false};      // Draws link visuals semi-transparently.
    bool bShowCollisions_{true};    // Renders link collision geometry meshes.
    bool bShowLinkFrames_{false};   // Draws RGB coordinate axes at each link's world frame.
    bool bShowInertials_{false};    // Draws center-of-mass markers and inertia ellipsoids.
    bool bShowValidation_{false};   // Shows the floating Validation window.
    bool bShowJointStates_{false};  // Shows the floating Joint States / Pose window.
    bool bShowXmlPreview_{false};   // Shows the floating live URDF XML Preview window.
    bool bDisplayDegrees_{false};   // Displays angles in degrees (internal state stays radians).
    bool bCheckSelfCollisions_{false};  // Enables live self-collision detection and highlighting.
    bool bWindowShouldClose_;           // Signals the main event loop to terminate cleanly.
    // Measured height of the main menu bar in logical pixels, updated each frame.
    int menubar_height_{0};
    // Current width of the drag-resizable left sidebar in logical pixels.
    float side_panel_width_{350.0F};
    // Inline validation error for the active link/joint rename input.
    std::string rename_error_;
    // Validation error shown in the Materials editor for invalid material renames.
    std::string material_rename_error_;
    // Error message from the most recent failed auto-inertia calculation.
    std::string inertial_error_;
    // Non-fatal warning (e.g. overlapping geometries) from the last auto-inertia calculation.
    std::string inertial_warning_;

    // Tracks an active rename InputText draft so unmounting it (clicking another tree node,
    // clicking the 3D viewport, collapsing a material header, or saving/closing) still commits.
    struct PendingRename {
        // ImGui item ID of the active rename widget (0 when no rename is tracked).
        uint32_t widget_id = 0;
        // Entity (link, joint, or material name) targeted by the in-progress rename.
        RenameTarget target;
        // Latest uncommitted text buffer contents.
        std::string draft;
        // Set during drawSideMenu() to detect when the active widget unmounts mid-edit.
        bool seen_this_frame = false;

        // Returns true if an uncommitted rename edit is currently tracked.
        bool active() const { return widget_id != 0; }
        // Discards any tracked rename state and resets widget_id to 0.
        void clear() {
            widget_id = 0;
            target.emplace<std::monostate>();
            draft.clear();
            seen_this_frame = false;
        }
    };
    // In-progress rename draft waiting for commit on Enter, blur, or widget unmount.
    PendingRename pending_rename_;

    // Null-terminated case-insensitive substring filter for the robot hierarchy tree.
    char tree_filter_[128] = {};

    // Tree node currently hovered in the 3D viewport or robot tree, if any.
    urdf::TreeNodePtr hovered_node_;
    // Currently selected link or joint node in the editor, if any.
    urdf::TreeNodePtr selected_node_;
    // Link or joint node currently focused by the viewport camera (null or root = root focus).
    urdf::TreeNodePtr focused_node_;
    // Last left-click timestamp, screen position, and hit link for viewport double-click focus.
    double last_viewport_click_time_{-1.0};
    Vector2 last_viewport_click_pos_{0.0F, 0.0F};
    std::weak_ptr<urdf::LinkNode> last_viewport_click_link_;
    // Selected link sub-element origin (visual, collision, or inertial) targeted by the 3D gizmo.
    urdf::OriginRef selected_origin_ref_;

    // Encodes a requested properties tab: -1 is none, 0..N-1 are visuals,
    // and subsequent values are collision indices offset by the visual count.
    int pending_tab_ = -1;

    // Modal dialog payloads; at most one modal may be active at a time.
    // Displays validation errors/warnings before completing a pending save.
    struct ValidationModal {
        static constexpr const char* kTitle = "Validation###ValidationModal";
        std::string save_path;                          // Target path for "Save anyway".
        std::vector<urdf::ValidationMessage> messages;  // Errors and warnings to display.
    };
    // Confirms discarding unsaved document edits before executing a deferred action.
    struct DiscardModal {
        static constexpr const char* kTitle = "Unsaved Changes";
        std::function<void()> action;  // Deferred callback run if the user confirms Discard.
    };
    // Displays a URDF or xacro load failure, with an optional xacro install command copy button.
    struct LoadErrorModal {
        static constexpr const char* kTitle = "Load Error";
        std::string message;         // Human-readable load or expansion error details.
        bool missing_xacro = false;  // True when xacro was not found in PATH.
        double copied_until = 0.0;   // GetTime() deadline for the "Copied!" feedback badge.
    };
    // Displays an I/O failure message when exporting a URDF file fails.
    struct SaveErrorModal {
        static constexpr const char* kTitle = "Save Error";
        std::string message;  // Human-readable write error details.
    };
    // Editable state for one <xacro:arg> row inside XacroArgsModal.
    struct XacroArgRow {
        std::string name;              // Argument name from <xacro:arg name="..."/>.
        std::string original_default;  // Default string parsed from the .xacro file.
        std::string current_value;     // User-edited override value.
        bool has_default = false;      // True if the declaration specified a default attribute.
    };
    // Prompts for <xacro:arg> overrides before expanding and opening a .xacro file.
    struct XacroArgsModal {
        static constexpr const char* kTitle = "Xacro Arguments";
        std::string path;               // Path to the .xacro file pending expansion.
        std::vector<XacroArgRow> args;  // Discovered arguments and their editable values.
    };
    // Configures mirror plane and name replacement options for MirrorSubtreeCommand.
    struct MirrorModal {
        static constexpr const char* kTitle = "Mirror Subtree";
        urdf::LinkNodePtr source_link;                 // Non-root subtree root to mirror.
        urdf::MirrorAxis axis = urdf::MirrorAxis::kY;  // Mirror plane normal in parent link frame.
        std::string find_str;                          // Substring matched in link/joint names.
        std::string replace_str;                       // Replacement string for mirrored names.
        bool mirror_mesh_scale = true;                 // Negates mesh scale along the mirror axis.
        bool custom_naming = false;                    // Suppresses auto-suggested find/replace.
    };
    // Displays application description, credits, and viewport camera controls.
    struct AboutModal {
        static constexpr const char* kTitle = "About URDF Editor";
    };

    // Variant holding the active modal payload, or std::monostate when no modal is open.
    using ModalState = std::variant<std::monostate, ValidationModal, DiscardModal, LoadErrorModal,
                                    SaveErrorModal, XacroArgsModal, MirrorModal, AboutModal>;
    // Active modal dialog state rendered by drawActiveModal().
    ModalState active_modal_;
    // True on the frame a modal is queued so ImGui::OpenPopup() is called once.
    bool modal_needs_open_ = false;

    // Cached live URDF XML preview state invalidated on robot/revision/Save-As changes.
    struct XmlPreviewCache {
        std::string xml;                     // Cached exported URDF XML document.
        const urdf::Robot* robot = nullptr;  // Non-owning pointer to the source robot instance.
        uint64_t revision = 0;               // Command revision at which xml was exported.
        size_t line_count = 0;               // Line count of xml shown in the preview header.
        double copied_until = 0.0;           // GetTime() deadline for the "Copied!" feedback badge.

        // Re-exports XML and recounts lines immediately for active_robot at command_revision.
        void refresh(const urdf::Robot& active_robot, uint64_t command_revision);
        // Re-exports only when active_robot or command_revision differs from the cached snapshot.
        void refreshIfNeeded(const urdf::Robot& active_robot, uint64_t command_revision);
        // Drops cached XML so the next draw re-exports from scratch.
        void invalidate();
    };

    // Cached robot summary statistics and self-collision results keyed by robot and revisions.
    struct AnalysisCache {
        urdf::RobotStats stats;                                // Link/joint/DOF/mass/bounds stats.
        std::vector<urdf::SelfCollisionPair> self_collisions;  // Intersecting link pairs.
        // Labels of collision geometries that could not be evaluated during self-collision checks.
        std::vector<std::string> skipped_collision_geometries;
        // Non-owning link pointers currently participating in at least one self-collision.
        std::set<const urdf::LinkNode*> colliding_links;
        const urdf::Robot* robot = nullptr;  // Non-owning pointer to the analyzed robot instance.
        uint64_t cmd_rev = 0;                // Command revision at last refresh.
        uint64_t pose_rev = 0;               // Robot pose revision at last refresh.
        bool checked_collisions = false;     // True if self-collision data is up to date.

        // Clears cached stats, self-collision pairs, and colliding link handles.
        void clear();
        // Recomputes stats and (when enabled) self-collisions if robot or revisions changed.
        void refresh(const urdf::RobotPtr& active_robot, uint64_t command_revision,
                     bool check_self_collisions);
    };

    // Joint sweep animation and named pose presets state for the active document.
    struct PoseSessionState {
        bool sweep_active = false;  // True while sinusoidal joint-limit sweep is running.
        float sweep_phase = 0.0F;   // Current sweep phase angle in radians, wrapped to [0, 2*pi).
        float sweep_speed = 1.0F;   // Animation speed multiplier for joint sweep.
        // In-session named pose presets mapping pose name -> (joint name -> joint position q).
        std::map<std::string, std::map<std::string, float>> saved_poses;
        std::string new_pose_name;    // Input buffer for saving a new named pose preset.
        std::string feedback_msg;     // Transient feedback text for YAML/preset operations.
        double feedback_until = 0.0;  // GetTime() deadline until which feedback_msg is shown.

        // Halts any active joint-limit sweep animation.
        void stopSweep() { sweep_active = false; }
        // Clears sweep state, saved pose presets, and transient feedback for a new document.
        void resetForNewDocument() {
            sweep_active = false;
            sweep_phase = 0.0F;
            saved_poses.clear();
            new_pose_name.clear();
            feedback_msg.clear();
            feedback_until = 0.0;
        }
        // Records a transient status message visible until now + duration_sec.
        void setFeedback(std::string msg, double now, double duration_sec = 2.0) {
            feedback_msg = std::move(msg);
            feedback_until = now + duration_sec;
        }
        // Returns true if feedback_msg is non-empty and has not expired at timestamp now.
        bool hasVisibleFeedback(double now) const {
            return !feedback_msg.empty() && now < feedback_until;
        }
    };

    // Cached XML preview, robot analysis metrics, and interactive pose session state.
    XmlPreviewCache xml_preview_;
    AnalysisCache analysis_;
    PoseSessionState poses_;

    // Active document paths, xacro origin, file-watch state, and reload status grouped so
    // document transitions (New / Open / Reload / Save As) reset or update state atomically.
    struct DocumentState {
        // Normalized absolute path of the active writable .urdf file (empty if untitled/xacro).
        std::string file_path;
        // Normalized absolute path of the source .xacro file when loaded via xacro expansion.
        std::string xacro_source;
        // (name, value) overrides forwarded to xacro when expanding xacro_source.
        std::vector<std::pair<std::string, std::string>> xacro_args;

        // Timestamp of the version last loaded into or saved from this editor (used for save
        // conflict detection; never modified merely by toggling Auto-Reload).
        std::optional<std::filesystem::file_time_type> disk_sync_mtime;
        // Timestamp last observed by the Auto-Reload file watcher.
        std::optional<std::filesystem::file_time_type> watched_mtime;
        // File timestamp that last failed auto-reload (scopes bounded retry backoff).
        std::optional<std::filesystem::file_time_type> failed_reload_mtime;
        // Number of consecutive failed auto-reload attempts for failed_reload_mtime.
        int failed_reload_attempts = 0;
        // Earliest GetTime() timestamp allowed for the next retry on failed_reload_mtime.
        double next_auto_reload_retry = 0.0;
        // Last GetTime() timestamp when pollAutoReload() queried the file's mtime.
        double last_auto_reload_poll = 0.0;

        // Status or error message for the most recent reload attempt.
        std::string reload_status_msg;
        // True when reload_status_msg is a persistent error rather than a transient notice.
        bool reload_status_is_error = false;
        // GetTime() deadline for transient reload success notices (0 for persistent errors).
        double reload_status_until = 0.0;

        // Returns file_path if set, otherwise xacro_source (empty for unsaved untitled robots).
        const std::string& activeDiskPath() const {
            return !file_path.empty() ? file_path : xacro_source;
        }
        // Returns true if the document was expanded from a .xacro file and not yet saved as .urdf.
        bool isExpandedXacro() const { return !xacro_source.empty() && file_path.empty(); }
        // Clears auto-reload failure tracking and retry backoff timers.
        void resetAutoReloadBackoff() {
            failed_reload_mtime.reset();
            failed_reload_attempts = 0;
            next_auto_reload_retry = 0.0;
        }
        // Displays a transient "Reloaded" status badge until now + duration_sec.
        void setReloadSuccess(double now, double duration_sec = 2.5) {
            reload_status_msg = "Reloaded";
            reload_status_is_error = false;
            reload_status_until = now + duration_sec;
        }
        // Records a persistent reload error message shown until cleared by a successful load.
        void setReloadError(std::string message) {
            reload_status_msg = std::move(message);
            reload_status_is_error = true;
            reload_status_until = 0.0;
        }
        // Returns true if a reload status or error badge should be displayed at timestamp now.
        bool hasVisibleReloadStatus(double now) const {
            return !reload_status_msg.empty() &&
                   (reload_status_is_error || now < reload_status_until);
        }
        // Returns a human-readable document label for the window title bar.
        std::string displayName() const {
            if (!file_path.empty()) {
                return std::filesystem::path(file_path).filename().string();
            }
            if (!xacro_source.empty()) {
                return std::filesystem::path(xacro_source).filename().string() + " (expanded)";
            }
            return "Untitled";
        }
    };

    // Startup CLI path, runtime initialization flags, IPC bridge, document state, and MRU history.
    std::string initial_file_path_;    // Optional file path passed on the CLI to open at boot.
    bool start_agent_bridge_{false};   // Starts the local Agent IPC bridge on startup if true.
    bool headless_{false};             // Runs hidden GL context + IPC loop without GUI/ImGui.
    int exit_code_{0};                 // Process exit code (non-zero on startup failure).
    bool window_initialized_{false};   // True once raylib/GLFW window creation succeeded.
    bool rlimgui_initialized_{false};  // True once rlImGuiSetup() succeeded.
    bool gizmo_initialized_{false};    // True once rgizmo_create() succeeded.
    bool gestures_installed_{false};   // True while native platform gesture monitors are active.
    std::unique_ptr<ipc::BridgeServer> agent_bridge_;  // Local NDJSON IPC server when enabled.
    std::string agent_bridge_error_;                   // Last startup error from agent_bridge_.
    std::string document_id_;         // Random ID regenerated on every new/loaded document.
    uint64_t doc_meta_revision_ = 0;  // Incremented on Save As path changes for IPC revisions.
    // ImGui interaction snapshots captured during drawMenu() to guard IPC mutations in update().
    bool gui_item_active_last_frame_{false};
    bool gui_popup_open_last_frame_{false};
    DocumentState doc_;              // Active document paths, watch state, and reload status.
    bool bAutoReload_{false};        // Auto-reloads active file on disk changes when clean.
    std::string last_window_title_;  // Cached title to skip redundant SetWindowTitle() calls.
    std::vector<std::string> recent_files_;    // MRU list of opened/saved URDF/xacro paths.
    std::filesystem::path recent_files_path_;  // Disk location persisting recent_files_.

    // Interactive 3D translation/rotation gizmo instance.
    RGizmo gizmo_{};

    // Tracks active gizmo drag and snap state across frames.
    RGizmoState prev_gizmo_state_ = RGIZMO_STATE_COLD;    // Previous frame's gizmo state.
    std::optional<urdf::Origin> gizmo_unsnapped_origin_;  // Continuous local origin during drag.
    bool prev_gizmo_snap_ = false;                        // Snap active state from previous frame.

    // Enables or disables the local live Agent IPC bridge.
    void setAgentBridgeEnabled(bool enabled);
    // Polls the live Agent IPC bridge on the main thread and dispatches pending requests.
    void pollAgentBridge();
    // Handles one NDJSON request string from the live Agent IPC bridge.
    //
    // Args:
    //   request_json: Single NDJSON request payload received over the IPC bridge.
    //
    // Returns:
    //   Serialized NDJSON response payload.
    std::string handleAgentRequest(const std::string& request_json);
    // Returns the active document's combined monotonic revision (command history + Save As
    // changes).
    uint64_t effectiveDocumentRevision() const;
    // Writes the active robot to path without opening GUI modals.
    //
    // Args:
    //   path: Destination .urdf filesystem path.
    //   allow_replace: When false, fails atomically if path already exists on disk.
    //   already_exists_out: Optional flag set to true if write failed due to an existing file.
    //
    // Returns:
    //   True if export succeeded and document/save-point state was updated.
    bool writeRobotToPathSilent(const std::string& path, bool allow_replace = true,
                                bool* already_exists_out = nullptr);

    // Draws an undoable RGBA color editor backed by an owning Vector4* resolver.
    void inputColorEdit4Undoable(const char* label, Vector4& color,
                                 std::function<Vector4*()> resolver,
                                 std::function<void()> post_action = nullptr);
};
