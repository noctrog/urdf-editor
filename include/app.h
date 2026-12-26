#pragma once

#include <agent_ipc.h>
#include <command.h>
#include <platform_gestures.h>
#include <raygizmo.h>
#include <raylib.h>
#include <robot.h>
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
    // Draws the robot scene into the supplied viewport rectangle (interactive viewport pass).
    void drawScene(Rectangle viewport);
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
    // Pure scene rendering pass with no input reads, gizmo mutations, or framebuffer rebinding.
    void renderSceneOnly(const SceneRenderParams& params);
    // Renders the active robot into capture_fb_ and exports an atomic PNG without mutating UI
    // state or user camera/overlays. When allow_replace is false, fails atomically if output_path
    // already exists and sets *already_exists_out = true.
    bool renderOffscreenPng(const std::string& output_path, const Camera& cam, int width,
                            int height, const SceneRenderParams& overlay_opts,
                            std::string& error_out, bool allow_replace = true,
                            bool* already_exists_out = nullptr);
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

    // Standard camera viewpoints selectable via menu or numpad shortcuts.
    enum class CameraPreset { kIsometric, kFront, kBack, kLeft, kRight, kTop, kBottom };
    // Returns the unit viewing direction from target toward camera for preset.
    static Vector3 cameraPresetDirection(CameraPreset preset);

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
    // When error_out is non-null, load errors are written to *error_out without touching GUI
    // reload-status banners or opening error modals.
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

    // Non-copyable RAII wrapper for the off-screen scene framebuffer and depth-stencil RBO.
    // Call reset() while the OpenGL context is still active (e.g. in App::cleanup()).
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

    SceneFramebuffer scene_fb_;
    SceneFramebuffer capture_fb_;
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
    std::string rename_error_;
    std::string material_rename_error_;
    std::string inertial_error_;

    // Tracks an active rename InputText draft so unmounting it (clicking another tree node,
    // clicking the 3D viewport, collapsing a material header, or saving/closing) still commits.
    struct PendingRename {
        uint32_t widget_id = 0;
        RenameTarget target;
        std::string draft;
        bool seen_this_frame = false;

        bool active() const { return widget_id != 0; }
        void clear() {
            widget_id = 0;
            target.emplace<std::monostate>();
            draft.clear();
            seen_this_frame = false;
        }
    };
    PendingRename pending_rename_;

    char tree_filter_[128] = {};

    urdf::TreeNodePtr hovered_node_;
    urdf::TreeNodePtr selected_node_;
    urdf::OriginRef selected_origin_ref_;

    // Encodes a requested properties tab: -1 is none, 0..N-1 are visuals,
    // and subsequent values are collision indices offset by the visual count.
    int pending_tab_ = -1;

    // Modal dialog payloads; at most one modal may be active at a time.
    struct ValidationModal {
        static constexpr const char* kTitle = "Validation###ValidationModal";
        std::string save_path;
        std::vector<urdf::ValidationMessage> messages;
    };
    struct DiscardModal {
        static constexpr const char* kTitle = "Unsaved Changes";
        std::function<void()> action;
    };
    struct LoadErrorModal {
        static constexpr const char* kTitle = "Load Error";
        std::string message;
        bool missing_xacro = false;
        double copied_until = 0.0;
    };
    struct SaveErrorModal {
        static constexpr const char* kTitle = "Save Error";
        std::string message;
    };
    struct XacroArgRow {
        std::string name;
        std::string original_default;
        std::string current_value;
        bool has_default = false;
    };
    struct XacroArgsModal {
        static constexpr const char* kTitle = "Xacro Arguments";
        std::string path;
        std::vector<XacroArgRow> args;
    };
    struct MirrorModal {
        static constexpr const char* kTitle = "Mirror Subtree";
        urdf::LinkNodePtr source_link;
        urdf::MirrorAxis axis = urdf::MirrorAxis::kY;
        std::string find_str;
        std::string replace_str;
        bool mirror_mesh_scale = true;
        bool custom_naming = false;
    };
    struct AboutModal {
        static constexpr const char* kTitle = "About URDF Editor";
    };

    using ModalState = std::variant<std::monostate, ValidationModal, DiscardModal, LoadErrorModal,
                                    SaveErrorModal, XacroArgsModal, MirrorModal, AboutModal>;
    ModalState active_modal_;
    bool modal_needs_open_ = false;

    // Cached live URDF XML preview state invalidated on robot/revision/Save-As changes.
    struct XmlPreviewCache {
        std::string xml;
        const urdf::Robot* robot = nullptr;
        uint64_t revision = 0;
        size_t line_count = 0;
        double copied_until = 0.0;

        // Re-exports XML and recounts lines immediately for active_robot at command_revision.
        void refresh(const urdf::Robot& active_robot, uint64_t command_revision);
        // Re-exports only when active_robot or command_revision differs from the cached snapshot.
        void refreshIfNeeded(const urdf::Robot& active_robot, uint64_t command_revision);
        // Drops cached XML so the next draw re-exports from scratch.
        void invalidate();
    };

    // Cached robot summary statistics and self-collision results keyed by robot and revisions.
    struct AnalysisCache {
        urdf::RobotStats stats;
        std::vector<urdf::SelfCollisionPair> self_collisions;
        std::vector<std::string> skipped_collision_geometries;
        std::set<const urdf::LinkNode*> colliding_links;
        const urdf::Robot* robot = nullptr;
        uint64_t cmd_rev = 0;
        uint64_t pose_rev = 0;
        bool checked_collisions = false;

        // Clears cached stats, self-collision pairs, and colliding link handles.
        void clear();
        // Recomputes stats and (when enabled) self-collisions if robot or revisions changed.
        void refresh(const urdf::RobotPtr& active_robot, uint64_t command_revision,
                     bool check_self_collisions);
    };

    // Joint sweep animation and named pose presets state for the active document.
    struct PoseSessionState {
        bool sweep_active = false;
        float sweep_phase = 0.0F;
        float sweep_speed = 1.0F;
        std::map<std::string, std::map<std::string, float>> saved_poses;
        std::string new_pose_name;
        std::string feedback_msg;
        double feedback_until = 0.0;

        void stopSweep() { sweep_active = false; }
        void resetForNewDocument() {
            sweep_active = false;
            sweep_phase = 0.0F;
            saved_poses.clear();
            new_pose_name.clear();
            feedback_msg.clear();
            feedback_until = 0.0;
        }
        void setFeedback(std::string msg, double now, double duration_sec = 2.0) {
            feedback_msg = std::move(msg);
            feedback_until = now + duration_sec;
        }
        bool hasVisibleFeedback(double now) const {
            return !feedback_msg.empty() && now < feedback_until;
        }
    };

    XmlPreviewCache xml_preview_;
    AnalysisCache analysis_;
    PoseSessionState poses_;

    // Active document paths, xacro origin, file-watch state, and reload status grouped so
    // document transitions (New / Open / Reload / Save As) reset or update state atomically.
    struct DocumentState {
        std::string file_path;
        std::string xacro_source;
        std::vector<std::pair<std::string, std::string>> xacro_args;

        // Timestamp of the version last loaded into or saved from this editor (used for save
        // conflict detection; never modified merely by toggling Auto-Reload).
        std::optional<std::filesystem::file_time_type> disk_sync_mtime;
        // Timestamp last observed by the Auto-Reload file watcher.
        std::optional<std::filesystem::file_time_type> watched_mtime;
        std::optional<std::filesystem::file_time_type> failed_reload_mtime;
        int failed_reload_attempts = 0;
        double next_auto_reload_retry = 0.0;
        double last_auto_reload_poll = 0.0;

        std::string reload_status_msg;
        bool reload_status_is_error = false;
        double reload_status_until = 0.0;

        const std::string& activeDiskPath() const {
            return !file_path.empty() ? file_path : xacro_source;
        }
        bool isExpandedXacro() const { return !xacro_source.empty() && file_path.empty(); }
        void resetAutoReloadBackoff() {
            failed_reload_mtime.reset();
            failed_reload_attempts = 0;
            next_auto_reload_retry = 0.0;
        }
        void setReloadSuccess(double now, double duration_sec = 2.5) {
            reload_status_msg = "Reloaded";
            reload_status_is_error = false;
            reload_status_until = now + duration_sec;
        }
        void setReloadError(std::string message) {
            reload_status_msg = std::move(message);
            reload_status_is_error = true;
            reload_status_until = 0.0;
        }
        bool hasVisibleReloadStatus(double now) const {
            return !reload_status_msg.empty() &&
                   (reload_status_is_error || now < reload_status_until);
        }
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

    // Tracks startup CLI path, active document state, user auto-reload preference, and history.
    std::string initial_file_path_;
    bool start_agent_bridge_{false};
    std::unique_ptr<ipc::BridgeServer> agent_bridge_;
    std::string agent_bridge_error_;
    std::string document_id_;
    uint64_t doc_meta_revision_ = 0;
    bool gui_item_active_last_frame_{false};
    bool gui_popup_open_last_frame_{false};
    DocumentState doc_;
    bool bAutoReload_{false};
    std::string last_window_title_;
    std::vector<std::string> recent_files_;
    std::filesystem::path recent_files_path_;

    RGizmo gizmo_;

    // Tracks active gizmo snap state across drag frames.
    RGizmoState prev_gizmo_state_ = RGIZMO_STATE_COLD;
    std::optional<urdf::Origin> gizmo_unsnapped_origin_;
    bool prev_gizmo_snap_ = false;

    // Enables or disables the local live Agent IPC bridge.
    void setAgentBridgeEnabled(bool enabled);
    // Polls the live Agent IPC bridge on the main thread and dispatches pending requests.
    void pollAgentBridge();
    // Handles one NDJSON request string from the live Agent IPC bridge.
    std::string handleAgentRequest(const std::string& request_json);
    // Returns the active document's combined monotonic revision (command history + Save As
    // changes).
    uint64_t effectiveDocumentRevision() const;
    // Writes the active robot to path without opening GUI modals; returns false on failure.
    bool writeRobotToPathSilent(const std::string& path, bool allow_replace = true,
                                bool* already_exists_out = nullptr);

    // Draws an undoable RGBA color editor backed by an owning Vector4* resolver.
    void inputColorEdit4Undoable(const char* label, Vector4& color,
                                 std::function<Vector4*()> resolver,
                                 std::function<void()> post_action = nullptr);
};
