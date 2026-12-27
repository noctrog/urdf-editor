#pragma once

#include <import_mesh.h>
#include <robot.h>

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>

namespace detail {

template <typename T>
struct IsOptional : std::false_type {};

template <typename T>
struct IsOptional<std::optional<T>> : std::true_type {};

template <typename T, typename = void>
struct HasEqualityOp : std::false_type {};

template <typename T>
struct HasEqualityOp<T, std::void_t<decltype(std::declval<const T&>() == std::declval<const T&>())>>
    : std::true_type {};

}  // namespace detail

// Compares two editable property values for exact equality (supporting raylib vector/Origin types).
template <typename T>
inline bool propertyValuesEqual(const T& a, const T& b) {
    if constexpr (std::is_same_v<T, Vector3>) {
        return a.x == b.x && a.y == b.y && a.z == b.z;
    } else if constexpr (std::is_same_v<T, Vector4>) {
        return a.x == b.x && a.y == b.y && a.z == b.z && a.w == b.w;
    } else if constexpr (std::is_same_v<T, urdf::Origin>) {
        return propertyValuesEqual(a.xyz, b.xyz) && propertyValuesEqual(a.rpy, b.rpy);
    } else if constexpr (detail::IsOptional<T>::value) {
        if (!a && !b) return true;
        if (!a || !b) return false;
        return propertyValuesEqual(*a, *b);
    } else if constexpr (detail::HasEqualityOp<T>::value) {
        return a == b;
    } else {
        return false;
    }
}

// Outcome of executing a Command.
enum class CommandStatus {
    // State changed; the command should be recorded in history and bump the revision.
    kApplied,
    // Preconditions held, but the command was a no-op; history and revision stay untouched.
    kUnchanged,
    // Preconditions failed; no document mutation occurred and history stays untouched.
    kRejected,
};

// Structured result returned by Command::execute() and CommandBuffer::executeNow().
struct CommandResult {
    CommandStatus status = CommandStatus::kApplied;
    std::string code;
    std::string message;

    bool applied() const { return status == CommandStatus::kApplied; }
    bool ok() const { return status != CommandStatus::kRejected; }

    static CommandResult Applied() { return {CommandStatus::kApplied, {}, {}}; }
    static CommandResult Unchanged() { return {CommandStatus::kUnchanged, {}, {}}; }
    static CommandResult Rejected(std::string error_code, std::string error_message) {
        return {CommandStatus::kRejected, std::move(error_code), std::move(error_message)};
    }
};

// Represents a reversible editor operation.
//
// Implementations must make execute() safe to call again after undo() so the
// command buffer can redo the operation. Failed executions must leave document
// state untouched and return CommandStatus::kRejected.
class Command {
   public:
    virtual ~Command() = default;
    // Applies this operation and reports whether state changed or preconditions failed.
    virtual CommandResult execute() = 0;
    // Restores the state that existed before execute().
    virtual void undo() = 0;
    // Attempts to absorb a consecutive compatible edit into this command; returns true if merged.
    virtual bool mergeWith(const Command& /*other*/) { return false; }
    // Returns true if this command has no net effect (e.g., after coalescing back to its initial
    // value) and can be dropped from history.
    virtual bool isNoOp() const { return false; }
};

using CommandPtr = std::shared_ptr<Command>;

// Executes a sequence of sub-commands as one atomic, single-undo-step operation.
// If any sub-command returns kRejected or throws, previously applied sub-commands are undone in
// reverse order. An optional post_action runs once after commit or undo (never on rollback).
class CompoundCommand : public Command {
   public:
    explicit CompoundCommand(std::vector<CommandPtr> commands,
                             std::function<void()> post_action = nullptr);
    CommandResult execute() override;
    void undo() override;

   private:
    std::vector<CommandPtr> commands_;
    std::vector<size_t> applied_indices_;
    std::function<void()> post_action_;
};

// Updates a joint's <mimic> setting while preserving and restoring its independent position q on
// undo (since forwardKinematics overwrites q with the mimic-driven effective position).
class SetJointMimicCommand : public Command {
   public:
    SetJointMimicCommand(urdf::JointNodePtr joint, std::optional<urdf::Mimic> old_mimic,
                         std::optional<urdf::Mimic> new_mimic, urdf::RobotPtr robot,
                         bool run_fk = true);
    CommandResult execute() override;
    void undo() override;

   private:
    urdf::JointNodePtr joint_;
    std::optional<urdf::Mimic> old_mimic_;
    std::optional<urdf::Mimic> new_mimic_;
    urdf::RobotPtr robot_;
    bool run_fk_ = true;
    float saved_q_ = 0.0F;
    bool applied_ = false;
};

// Identifies a visual or collision geometry/model slot via stable owner + index.
struct ModelTarget {
    urdf::LinkNodePtr link;
    bool is_visual = true;
    size_t index = 0;

    // Resolves the targeted URDF Geometry pointer, or nullptr if out of bounds.
    urdf::Geometry* geometry() const;
    // Resolves the targeted RAII render-model slot, or nullptr if out of bounds.
    OwnedModel* model() const;
};

// Rebuilds a visual or collision primitive model while preserving visual shader and material state.
void rebuildPrimitiveModel(const ModelTarget& target, const Shader& shader,
                           urdf::Robot* robot = nullptr);

// Changes one value and optionally refreshes dependent state after each change.
//
// Args:
//   T: Value type copied into the command's before and after snapshots.
template <typename T>
class UpdatePropertyCommand : public Command {
   public:
    using TargetResolver = std::function<T*()>;

    // Constructs a command using a dynamic resolver safe across container reallocations.
    // A non-zero merge_id enables coalescing consecutive edits to the same property into one undo
    // entry while the merge window is open.
    UpdatePropertyCommand(TargetResolver resolve_target, T old_value, T new_value,
                          std::function<void()> post_action = nullptr, uint64_t merge_id = 0)
        : resolve_target_(std::move(resolve_target)),
          old_value_(std::move(old_value)),
          new_value_(std::move(new_value)),
          post_action_(std::move(post_action)),
          merge_id_(merge_id) {}

    // Constructs a command binding directly to a stable target reference.
    UpdatePropertyCommand(T& target, T old_value, T new_value,
                          std::function<void()> post_action = nullptr, uint64_t merge_id = 0)
        : UpdatePropertyCommand([&target]() { return &target; }, std::move(old_value),
                                std::move(new_value), std::move(post_action), merge_id) {}

    CommandResult execute() override {
        T* target = resolve_target_ ? resolve_target_() : nullptr;
        if (!target) {
            return CommandResult::Rejected("not_found", "Property target is no longer valid.");
        }
        if (merge_id_ == 0 && propertyValuesEqual(old_value_, new_value_) &&
            propertyValuesEqual(*target, new_value_)) {
            return CommandResult::Unchanged();
        }
        T prev_value = *target;
        *target = new_value_;
        if (post_action_) {
            try {
                post_action_();
            } catch (...) {
                *target = std::move(prev_value);
                throw;
            }
        }
        return CommandResult::Applied();
    }
    void undo() override {
        if (T* target = resolve_target_ ? resolve_target_() : nullptr) {
            *target = old_value_;
            if (post_action_) post_action_();
        }
    }
    bool mergeWith(const Command& other) override {
        if (merge_id_ == 0) return false;
        const auto* next = dynamic_cast<const UpdatePropertyCommand<T>*>(&other);
        if (!next || next->merge_id_ != merge_id_) return false;
        new_value_ = next->new_value_;
        if (next->post_action_) {
            post_action_ = next->post_action_;
        }
        return true;
    }
    bool isNoOp() const override {
        return merge_id_ != 0 && propertyValuesEqual(old_value_, new_value_);
    }

   private:
    TargetResolver resolve_target_;
    T old_value_;
    T new_value_;
    std::function<void()> post_action_;
    uint64_t merge_id_ = 0;
};

// Maintains the undo/redo history and the document's saved-state marker.
//
// Commands before current_command_ have been applied; later entries can be
// redone. Adding a command after undo discards that redo branch.
class CommandBuffer {
   public:
    CommandBuffer();

    // Queues a command to be applied by execute().
    void add(CommandPtr command);
    // Executes all queued commands and records each applied command in history.
    void execute();
    // Executes a single command synchronously and returns its definitive result.
    // Rejected or unchanged commands leave history, redo stack, save point, and revision intact.
    CommandResult executeNow(CommandPtr command);
    // Reverts the most recently executed command, if any.
    void undo();
    // Reapplies the next reverted command, if any, and returns its execution outcome.
    CommandResult redo();

    // Returns whether there is an applied command to undo.
    bool canUndo() const;
    // Returns whether there is a reverted command to redo.
    bool canRedo() const;
    // Returns the number of applied commands that can currently be undone.
    size_t undoCount() const;
    // Returns the number of reverted commands that can currently be redone.
    size_t redoCount() const;

    // Returns whether there are pending edits or the history position differs from the save point.
    bool isDirty() const;
    // Marks the current history position as the saved document state.
    void setSavePoint();
    // Drops all command history and marks the result as saved.
    void reset();
    // Seals the current coalescing window so future edits start a separate undo entry.
    // If commands are already queued, they still coalesce on the next execute() before sealing.
    void breakMerge();
    // Returns a monotonic revision counter incremented whenever history mutates state.
    uint64_t revision() const;

   private:
    // Commits a command that has already returned kApplied into history and bumps revision_.
    void recordApplied(CommandPtr command);

    std::vector<CommandPtr> executed_commands_;
    std::vector<CommandPtr> new_commands_;
    size_t current_command_;
    // Unset when an edit branches off after undoing past the last save point.
    std::optional<size_t> save_point_{0};
    bool merge_open_ = false;
    bool seal_merge_after_execute_ = false;
    uint64_t revision_ = 0;
};

// Reparents a joint and its child subtree to a different link.
class JointChangeParentCommand : public Command {
   public:
    JointChangeParentCommand(urdf::JointNodePtr node, urdf::LinkNodePtr new_parent,
                             urdf::RobotPtr robot);
    CommandResult execute() override;
    void undo() override;

   private:
    urdf::JointNodePtr joint_;
    urdf::LinkNodePtr new_parent_;
    urdf::LinkNodePtr old_parent_;
    urdf::RobotPtr robot_;
    size_t old_position_ = 0;
    bool applied_ = false;
};

// Adds a joint and child link beneath a parent link (either auto-named or from a pre-built
// detached JointNode subtree).
class CreateJointCommand : public Command {
   public:
    CreateJointCommand(const char* joint_name, urdf::LinkNodePtr parent, urdf::RobotPtr robot);
    CreateJointCommand(urdf::JointNodePtr prebuilt_joint, urdf::LinkNodePtr parent,
                       urdf::RobotPtr robot, Shader shader = {});
    CommandResult execute() override;
    void undo() override;

    // Returns the created/attached joint node (populated after execute()).
    urdf::JointNodePtr createdJoint() const { return new_joint_; }

   private:
    std::string joint_name_;
    urdf::LinkNodePtr parent_;
    urdf::JointNodePtr new_joint_;
    urdf::RobotPtr robot_;
    Shader shader_{};
    // Pre-attach positions of mimic joints so undo restores previously dangling mimics' q.
    std::vector<std::pair<urdf::JointNodePtr, float>> saved_mimic_q_;
    bool gpu_built_ = false;
    bool attached_ = false;
};

// Deletes a joint and its entire child subtree from the tree.
class DeleteJointCommand : public Command {
   public:
    DeleteJointCommand(urdf::JointNodePtr joint, urdf::RobotPtr robot);
    CommandResult execute() override;
    void undo() override;

   private:
    urdf::JointNodePtr joint_;
    urdf::LinkNodePtr parent_;
    urdf::RobotPtr robot_;
    // Index used to restore the joint to its original sibling order on undo.
    int position_;
    bool deleted_ = false;
};

// Replaces a visual or collision geometry and regenerates its render model.
class ChangeGeometryCommand : public Command {
   public:
    ChangeGeometryCommand(urdf::Geometry old_geometry, urdf::Geometry new_geometry,
                          ModelTarget target, urdf::RobotPtr robot, Shader shader = {},
                          bool skip_initial_cpu_mesh_validation = false);
    CommandResult execute() override;
    void undo() override;

   private:
    // Generates and swaps the render model for geom (when GPU sync is active) and refreshes FK.
    CommandResult applyGeometry(const urdf::Geometry& geom, bool validate_mesh,
                                bool skip_cpu_mesh_validation = false);

    urdf::Geometry old_geometry_;
    urdf::Geometry new_geometry_;
    ModelTarget target_;
    urdf::RobotPtr robot_;
    Shader shader_;
    bool skip_initial_cpu_mesh_validation_ = false;
};

// Appends a visual element to a link and creates its render model (when GPU sync is active).
class CreateVisualCommand : public Command {
   public:
    CreateVisualCommand(urdf::LinkNodePtr link, urdf::RobotPtr robot, const Shader& shader = {},
                        std::optional<urdf::Visual> initial_visual = std::nullopt,
                        bool defer_refresh = false);
    CommandResult execute() override;
    void undo() override;

   private:
    urdf::LinkNodePtr link_;
    urdf::RobotPtr robot_;
    const Shader shader_;
    std::optional<urdf::Visual> initial_visual_;
    // Retained across undo/redo so geometry object identity and edits survive replay.
    std::optional<urdf::Visual> saved_visual_;
    bool defer_refresh_ = false;
};

// Removes a visual element while retaining its data for undo.
class DeleteVisualCommand : public Command {
   public:
    DeleteVisualCommand(urdf::LinkNodePtr link, int i, urdf::RobotPtr robot, Shader shader = {});
    CommandResult execute() override;
    void undo() override;

   private:
    urdf::LinkNodePtr link_;
    int i_;
    Shader shader_{};
    urdf::Visual old_visual_;
    urdf::RobotPtr robot_;
    bool had_model_ = false;
    bool deleted_ = false;
};

// Appends a collision element to a link (default unit Box when initial_collision is omitted).
class AddCollisionCommand : public Command {
   public:
    AddCollisionCommand(urdf::LinkNodePtr link, urdf::RobotPtr robot,
                        std::optional<urdf::Collision> initial_collision = std::nullopt,
                        bool defer_refresh = false);
    CommandResult execute() override;
    void undo() override;

   private:
    urdf::LinkNodePtr link_;
    urdf::RobotPtr robot_;
    std::optional<urdf::Collision> initial_collision_;
    // Retained across undo/redo so geometry value and edits survive replay.
    std::optional<urdf::Collision> saved_collision_;
    bool defer_refresh_ = false;
};

// Removes a collision element while retaining its data for undo.
class DeleteCollisionCommand : public Command {
   public:
    DeleteCollisionCommand(urdf::LinkNodePtr link, int i, urdf::RobotPtr robot);
    CommandResult execute() override;
    void undo() override;

   private:
    urdf::LinkNodePtr link_;
    int i_;
    urdf::RobotPtr robot_;
    urdf::Collision old_collision_;
    bool had_model_ = false;
    bool deleted_ = false;
};

// Adds a global material definition to the active robot.
class AddMaterialCommand : public Command {
   public:
    AddMaterialCommand(urdf::RobotPtr robot, urdf::Material material);
    CommandResult execute() override;
    void undo() override;

   private:
    urdf::RobotPtr robot_;
    urdf::Material material_;
    bool added_ = false;
};

// Removes a material definition and refreshes visuals that reference it.
class DeleteMaterialCommand : public Command {
   public:
    DeleteMaterialCommand(urdf::RobotPtr robot, const std::string& name);
    CommandResult execute() override;
    void undo() override;

   private:
    urdf::RobotPtr robot_;
    std::string name_;
    urdf::Material saved_material_;
    bool deleted_ = false;
};

// Renames a link and updates parent/child references in every joint.
class RenameLinkCommand : public Command {
   public:
    RenameLinkCommand(urdf::RobotPtr robot, urdf::LinkNodePtr link, const std::string& old_name,
                      const std::string& new_name);
    CommandResult execute() override;
    void undo() override;

   private:
    struct ModifiedJointRef {
        urdf::JointNodePtr joint;
        bool parent_changed = false;
        bool child_changed = false;
    };

    urdf::RobotPtr robot_;
    urdf::LinkNodePtr link_;
    std::string old_name_;
    std::string new_name_;
    std::vector<ModifiedJointRef> modified_joints_;
    bool applied_ = false;
};

// Renames a joint and cascades the update to any <mimic> references.
class RenameJointCommand : public Command {
   public:
    RenameJointCommand(urdf::RobotPtr robot, urdf::JointNodePtr joint, const std::string& old_name,
                       const std::string& new_name);
    CommandResult execute() override;
    void undo() override;

   private:
    urdf::RobotPtr robot_;
    urdf::JointNodePtr joint_;
    std::string old_name_;
    std::string new_name_;
    std::vector<urdf::JointNodePtr> modified_mimics_;
    // Pre-rename positions of mimic joints so undo restores previously dangling mimics' q.
    std::vector<std::pair<urdf::JointNodePtr, float>> saved_mimic_q_;
    bool applied_ = false;
};

// Updates a global material's texture_file and resolved_texture_file atomically so undo/redo
// remains valid across Save As directory changes.
class UpdateMaterialTextureCommand : public Command {
   public:
    UpdateMaterialTextureCommand(urdf::RobotPtr robot, std::string material_name,
                                 std::optional<std::string> old_file,
                                 std::optional<std::string> old_resolved,
                                 std::optional<std::string> new_file,
                                 std::optional<std::string> new_resolved,
                                 std::function<void()> post_action = nullptr);
    CommandResult execute() override;
    void undo() override;

   private:
    // Applies file/resolved to the named material, reloads its GPU texture, and runs post_action_.
    CommandResult apply(const std::optional<std::string>& file,
                        const std::optional<std::string>& resolved);

    urdf::RobotPtr robot_;
    std::string material_name_;
    std::optional<std::string> old_file_;
    std::optional<std::string> old_resolved_;
    std::optional<std::string> new_file_;
    std::optional<std::string> new_resolved_;
    std::function<void()> post_action_;
};

// Renames a global material and updates visual references to it.
class RenameMaterialCommand : public Command {
   public:
    RenameMaterialCommand(urdf::RobotPtr robot, const std::string& old_name,
                          const std::string& new_name);
    CommandResult execute() override;
    void undo() override;

   private:
    // Snapshotted (link, visual_index) pairs whose material_name was rewritten during execute().
    std::vector<std::pair<urdf::LinkNodePtr, size_t>> modified_visuals_;
    urdf::RobotPtr robot_;
    std::string old_name_;
    std::string new_name_;
    bool applied_ = false;
};

// Shared undo/redo lifecycle for commands that attach a newly created subtree beside a source link.
class AttachSubtreeCommand : public Command {
   public:
    AttachSubtreeCommand(urdf::LinkNodePtr source, urdf::RobotPtr robot, const Shader& shader);
    CommandResult execute() override;
    void undo() override;

    // Returns the created root joint and old->new link/joint name maps (populated after execute()).
    urdf::JointNodePtr createdJoint() const { return created_joint_; }
    const urdf::SubtreeCloneResult& cloneResult() const { return clone_result_; }

   protected:
    // Builds the detached new subtree beneath attach_parent; implemented by subclasses.
    virtual urdf::SubtreeCloneResult buildSubtree(const urdf::LinkNodePtr& source,
                                                  const urdf::LinkNodePtr& attach_parent,
                                                  const urdf::RobotPtr& robot) = 0;

   private:
    urdf::LinkNodePtr source_;
    urdf::RobotPtr robot_;
    Shader shader_;
    urdf::SubtreeCloneResult clone_result_;
    urdf::JointNodePtr created_joint_;
    urdf::LinkNodePtr attach_parent_;
    // Pre-attach positions of mimic joints so undo restores previously dangling mimics' q.
    std::vector<std::pair<urdf::JointNodePtr, float>> saved_mimic_q_;
    bool attached_ = false;
};

// Clones a non-root link subtree and attaches the clone beside its source.
class CloneSubtreeCommand : public AttachSubtreeCommand {
   public:
    CloneSubtreeCommand(urdf::LinkNodePtr source, urdf::RobotPtr robot, const Shader& shader);

   protected:
    urdf::SubtreeCloneResult buildSubtree(const urdf::LinkNodePtr& source,
                                          const urdf::LinkNodePtr& attach_parent,
                                          const urdf::RobotPtr& robot) override;
};

// Mirrors a non-root link subtree across a coordinate plane and attaches it beside its source.
class MirrorSubtreeCommand : public AttachSubtreeCommand {
   public:
    MirrorSubtreeCommand(urdf::LinkNodePtr source, urdf::RobotPtr robot, const Shader& shader,
                         urdf::MirrorOptions options = {});

   protected:
    urdf::SubtreeCloneResult buildSubtree(const urdf::LinkNodePtr& source,
                                          const urdf::LinkNodePtr& attach_parent,
                                          const urdf::RobotPtr& robot) override;

   private:
    urdf::MirrorOptions options_;
};

// Replaces a mesh file reference and reloads the render model (or validates CPU meshes headlessly).
// Keeps the existing model and metadata intact if the initial replacement file cannot be loaded,
// and restores target metadata symmetrically during undo/redo even if a mesh file disappears.
class UpdateGeometryMeshCommand : public Command {
   public:
    using ModelLoader =
        std::function<OwnedModel(const std::string& resolved_path, const Vector3& scale)>;

    UpdateGeometryMeshCommand(const std::string& new_filename, ModelTarget target,
                              urdf::RobotPtr robot, const Shader& shader,
                              ModelLoader loader = nullptr);
    CommandResult execute() override;
    void undo() override;

   private:
    // Loads and swaps the render model for resolved_path; returns false without mutating on error.
    bool replaceMesh(const std::string& filename, const std::string& resolved_path);
    // Unloads the current model and writes filename/resolved_path when replay cannot load from
    // disk.
    void restoreMetadataAndClearModel(const std::string& filename,
                                      const std::string& resolved_path);

    std::string new_filename_;
    std::string new_resolved_path_;
    std::string old_filename_;
    std::string old_resolved_path_;
    ModelTarget target_;
    urdf::RobotPtr robot_;
    Shader shader_;
    ModelLoader loader_;
    bool applied_ = false;
    bool ever_applied_ = false;
};
