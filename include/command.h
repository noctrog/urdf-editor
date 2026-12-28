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

// Type trait detecting std::optional specializations.
template <typename T>
struct IsOptional : std::false_type {};

template <typename T>
struct IsOptional<std::optional<T>> : std::true_type {};

// Type trait detecting whether const T supports operator==.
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
    // Execution outcome (kApplied, kUnchanged, or kRejected).
    CommandStatus status = CommandStatus::kApplied;
    // Machine-readable error code when status == kRejected (empty otherwise).
    std::string code;
    // Human-readable diagnostic when status == kRejected (empty otherwise).
    std::string message;

    // Returns true if the command mutated document state.
    bool applied() const { return status == CommandStatus::kApplied; }
    // Returns true if the command was not rejected (kApplied or kUnchanged).
    bool ok() const { return status != CommandStatus::kRejected; }

    // Constructs a result indicating state was mutated.
    static CommandResult Applied() { return {CommandStatus::kApplied, {}, {}}; }
    // Constructs a result indicating the command was a valid no-op.
    static CommandResult Unchanged() { return {CommandStatus::kUnchanged, {}, {}}; }
    // Constructs a rejection result with a machine-readable code and diagnostic message.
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

// Shared ownership handle for queued and recorded commands.
using CommandPtr = std::shared_ptr<Command>;

// Executes a sequence of sub-commands as one atomic, single-undo-step operation.
// If any sub-command returns kRejected or throws, previously applied sub-commands are undone in
// reverse order. An optional post_action runs once after commit or undo (never on rollback).
class CompoundCommand : public Command {
   public:
    // Creates a compound command running commands in order with an optional post-commit/undo hook.
    explicit CompoundCommand(std::vector<CommandPtr> commands,
                             std::function<void()> post_action = nullptr);
    CommandResult execute() override;
    void undo() override;

   private:
    // Ordered sub-commands executed atomically as a single undo step.
    std::vector<CommandPtr> commands_;
    // Indices in commands_ that returned kApplied during execute(), undone in reverse.
    std::vector<size_t> applied_indices_;
    // Optional callback invoked once after commit or undo (never on rollback).
    std::function<void()> post_action_;
};

// Wraps an ordered list of already-applied commands into a single undo/redo history entry
// (used by CommandBuffer::collapseTail for grouped batch undo).
class CommandGroup : public Command {
   public:
    // Takes ownership of commands that have already been applied in forward order.
    explicit CommandGroup(std::vector<CommandPtr> applied_commands);
    CommandResult execute() override;
    void undo() override;

   private:
    // Sub-commands in forward execution order.
    std::vector<CommandPtr> commands_;
    // Indices in commands_ that are currently applied and must be undone in reverse order.
    std::vector<size_t> applied_indices_;
    // True while this group is currently applied.
    bool applied_ = true;
};

// Updates a joint's <mimic> setting while preserving and restoring its independent position q on
// undo (since forwardKinematics overwrites q with the mimic-driven effective position).
class SetJointMimicCommand : public Command {
   public:
    // Configures replacing joint's mimic setting, optionally re-running forward kinematics.
    SetJointMimicCommand(urdf::JointNodePtr joint, std::optional<urdf::Mimic> old_mimic,
                         std::optional<urdf::Mimic> new_mimic, urdf::RobotPtr robot,
                         bool run_fk = true);
    CommandResult execute() override;
    void undo() override;

   private:
    // Target joint whose mimic configuration is edited.
    urdf::JointNodePtr joint_;
    // Previous mimic configuration restored on undo.
    std::optional<urdf::Mimic> old_mimic_;
    // Replacement mimic configuration applied on execute.
    std::optional<urdf::Mimic> new_mimic_;
    // Owning robot used for mimic cycle validation and optional FK refresh.
    urdf::RobotPtr robot_;
    // When true, calls robot_->forwardKinematics() after execute and undo.
    bool run_fk_ = true;
    // Joint position captured before execute() so undo restores independent q.
    float saved_q_ = 0.0F;
    // True while this command's change is currently applied.
    bool applied_ = false;
};

// Identifies a visual or collision geometry/model slot via stable owner + index.
struct ModelTarget {
    // Owning link node.
    urdf::LinkNodePtr link;
    // True to target link->link.visual / visual_models; false for collision.
    bool is_visual = true;
    // Element index within the link's visual or collision vector.
    size_t index = 0;

    // Resolves the targeted URDF Geometry pointer, or nullptr if out of bounds.
    urdf::Geometry* geometry() const;
    // Resolves the targeted RAII render-model slot, or nullptr if out of bounds.
    OwnedModel* model() const;
};

// Rebuilds a visual or collision primitive model while preserving visual shader and material state.
//
// Args:
//   target: Owner link, visual/collision kind, and element index to rebuild.
//   shader: Visual shader applied when rebuilding a visual model.
//   robot: Optional owning robot used to reapply URDF material bindings.
void rebuildPrimitiveModel(const ModelTarget& target, const Shader& shader,
                           urdf::Robot* robot = nullptr);

// Changes one value and optionally refreshes dependent state after each change.
//
// Args:
//   T: Value type copied into the command's before and after snapshots.
template <typename T>
class UpdatePropertyCommand : public Command {
   public:
    // Callback resolving the mutable target address on demand (nullptr if no longer valid).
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
    // Resolver locating the property being edited.
    TargetResolver resolve_target_;
    // Snapshot of the initial value restored on undo.
    T old_value_;
    // Target value written on execute (updated during mergeWith).
    T new_value_;
    // Optional callback run after mutating the target on execute and undo.
    std::function<void()> post_action_;
    // Non-zero coalescing key shared by consecutive edits to the same property.
    uint64_t merge_id_ = 0;
};

// Maintains the undo/redo history and the document's saved-state marker.
//
// Commands before current_command_ have been applied; later entries can be
// redone. Adding a command after undo discards that redo branch.
class CommandBuffer {
   public:
    // Creates an empty history buffer with the save point at index 0.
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
    // Collapses applied commands in [start_index, current_command_) into a single CommandGroup
    // undo entry (no-op when fewer than two entries are in that range). Preserves save_point_
    // consistency and seals the merge window.
    void collapseTail(size_t start_index);
    // Returns a monotonic revision counter incremented whenever history mutates state.
    uint64_t revision() const;

   private:
    // Commits a command that has already returned kApplied into history and bumps revision_.
    void recordApplied(CommandPtr command);

    // History stack of applied commands; indices < current_command_ are currently active.
    std::vector<CommandPtr> executed_commands_;
    // Deferred commands queued by add() awaiting the next execute() flush.
    std::vector<CommandPtr> new_commands_;
    // Cursor into executed_commands_ separating undoable and redoable entries.
    size_t current_command_;
    // Unset when an edit branches off after undoing past the last save point.
    std::optional<size_t> save_point_{0};
    // True while the top history entry may absorb the next compatible command.
    bool merge_open_ = false;
    // Deferred breakMerge() flag applied after draining new_commands_.
    bool seal_merge_after_execute_ = false;
    // Monotonic counter bumped whenever history mutates document state.
    uint64_t revision_ = 0;
};

// Reparents a joint and its child subtree to a different link.
class JointChangeParentCommand : public Command {
   public:
    // Configures reparenting node from its current parent link to new_parent.
    JointChangeParentCommand(urdf::JointNodePtr node, urdf::LinkNodePtr new_parent,
                             urdf::RobotPtr robot);
    CommandResult execute() override;
    void undo() override;

   private:
    // Joint being reparented.
    urdf::JointNodePtr joint_;
    // Destination parent link.
    urdf::LinkNodePtr new_parent_;
    // Original parent link restored on undo.
    urdf::LinkNodePtr old_parent_;
    // Owning robot refreshed via forwardKinematics() after reparenting.
    urdf::RobotPtr robot_;
    // Original sibling index in old_parent_->children restored on undo.
    size_t old_position_ = 0;
    // True while joint_ is attached to new_parent_.
    bool applied_ = false;
};

// Adds a joint and child link beneath a parent link (either auto-named or from a pre-built
// detached JointNode subtree).
class CreateJointCommand : public Command {
   public:
    // Creates a command that spawns a new fixed joint and child link under parent.
    CreateJointCommand(const char* joint_name, urdf::LinkNodePtr parent, urdf::RobotPtr robot);
    // Creates a command that attaches a pre-built detached joint subtree under parent.
    CreateJointCommand(urdf::JointNodePtr prebuilt_joint, urdf::LinkNodePtr parent,
                       urdf::RobotPtr robot, Shader shader = {});
    CommandResult execute() override;
    void undo() override;

    // Returns the created/attached joint node (populated after execute()).
    urdf::JointNodePtr createdJoint() const { return new_joint_; }

   private:
    // Base name for auto-generated joints (deduplicated on execute).
    std::string joint_name_;
    // Parent link receiving the new child joint.
    urdf::LinkNodePtr parent_;
    // Created or pre-built joint attached to parent_.
    urdf::JointNodePtr new_joint_;
    // Owning robot updated on attach and undo.
    urdf::RobotPtr robot_;
    // Optional shader override applied when building pre-built subtree visuals.
    Shader shader_{};
    // Pre-attach positions of mimic joints so undo restores previously dangling mimics' q.
    std::vector<std::pair<urdf::JointNodePtr, float>> saved_mimic_q_;
    // True once GPU models have been generated for a pre-built subtree.
    bool gpu_built_ = false;
    // True while new_joint_ is currently attached under parent_.
    bool attached_ = false;
};

// Deletes a joint and its entire child subtree from the tree.
class DeleteJointCommand : public Command {
   public:
    // Configures deletion of joint and its child subtree from robot.
    DeleteJointCommand(urdf::JointNodePtr joint, urdf::RobotPtr robot);
    CommandResult execute() override;
    void undo() override;

   private:
    // Joint (and owned child subtree) removed by this command.
    urdf::JointNodePtr joint_;
    // Parent link from which joint_ is detached and re-inserted on undo.
    urdf::LinkNodePtr parent_;
    // Owning robot refreshed after detach and undo.
    urdf::RobotPtr robot_;
    // Index used to restore the joint to its original sibling order on undo.
    int position_;
    // True while joint_ is detached from parent_.
    bool deleted_ = false;
};

// Replaces a visual or collision geometry and regenerates its render model.
class ChangeGeometryCommand : public Command {
   public:
    // Configures replacing target's geometry from old_geometry to new_geometry.
    ChangeGeometryCommand(urdf::Geometry old_geometry, urdf::Geometry new_geometry,
                          ModelTarget target, urdf::RobotPtr robot, Shader shader = {},
                          bool skip_initial_cpu_mesh_validation = false);
    CommandResult execute() override;
    void undo() override;

   private:
    // Generates and swaps the render model for geom (when GPU sync is active) and refreshes FK.
    CommandResult applyGeometry(const urdf::Geometry& geom, bool validate_mesh,
                                bool skip_cpu_mesh_validation = false);

    // Previous geometry value restored on undo.
    urdf::Geometry old_geometry_;
    // Replacement geometry value applied on execute.
    urdf::Geometry new_geometry_;
    // Stable owner + index reference to the edited visual or collision slot.
    ModelTarget target_;
    // Owning robot refreshed after geometry/model replacement.
    urdf::RobotPtr robot_;
    // Visual shader applied to newly generated visual models.
    Shader shader_;
    // One-shot flag skipping redundant headless mesh validation when already verified.
    bool skip_initial_cpu_mesh_validation_ = false;
};

// Appends a visual element to a link and creates its render model (when GPU sync is active).
class CreateVisualCommand : public Command {
   public:
    // Configures appending a visual (default unit Box if omitted) to link.
    CreateVisualCommand(urdf::LinkNodePtr link, urdf::RobotPtr robot, const Shader& shader = {},
                        std::optional<urdf::Visual> initial_visual = std::nullopt,
                        bool defer_refresh = false);
    CommandResult execute() override;
    void undo() override;

   private:
    // Link receiving the appended visual.
    urdf::LinkNodePtr link_;
    // Owning robot refreshed unless defer_refresh_ is true.
    urdf::RobotPtr robot_;
    // Visual shader applied to the generated visual model.
    const Shader shader_;
    // Optional template visual used on first execute().
    std::optional<urdf::Visual> initial_visual_;
    // Retained across undo/redo so geometry object identity and edits survive replay.
    std::optional<urdf::Visual> saved_visual_;
    // When true, skips per-command updateMaterial()/forwardKinematics() for batching.
    bool defer_refresh_ = false;
};

// Removes a visual element while retaining its data for undo.
class DeleteVisualCommand : public Command {
   public:
    // Configures removing visual index i from link.
    DeleteVisualCommand(urdf::LinkNodePtr link, int i, urdf::RobotPtr robot, Shader shader = {});
    CommandResult execute() override;
    void undo() override;

   private:
    // Link owning the visual element to remove.
    urdf::LinkNodePtr link_;
    // Zero-based index into link_->link.visual.
    int i_;
    // Visual shader restored onto the rebuilt model during undo.
    Shader shader_{};
    // Snapshot of the removed visual restored on undo.
    urdf::Visual old_visual_;
    // Owning robot refreshed after delete and undo.
    urdf::RobotPtr robot_;
    // True if a visual_models slot existed at i_ before deletion.
    bool had_model_ = false;
    // True while the visual is currently removed.
    bool deleted_ = false;
};

// Appends a collision element to a link (default unit Box when initial_collision is omitted).
class AddCollisionCommand : public Command {
   public:
    // Configures appending a collision (default unit Box if omitted) to link.
    AddCollisionCommand(urdf::LinkNodePtr link, urdf::RobotPtr robot,
                        std::optional<urdf::Collision> initial_collision = std::nullopt,
                        bool defer_refresh = false);
    CommandResult execute() override;
    void undo() override;

   private:
    // Link receiving the appended collision.
    urdf::LinkNodePtr link_;
    // Owning robot refreshed unless defer_refresh_ is true.
    urdf::RobotPtr robot_;
    // Optional template collision used on first execute().
    std::optional<urdf::Collision> initial_collision_;
    // Retained across undo/redo so geometry value and edits survive replay.
    std::optional<urdf::Collision> saved_collision_;
    // When true, skips per-command forwardKinematics() for batching.
    bool defer_refresh_ = false;
};

// Removes a collision element while retaining its data for undo.
class DeleteCollisionCommand : public Command {
   public:
    // Configures removing collision index i from link.
    DeleteCollisionCommand(urdf::LinkNodePtr link, int i, urdf::RobotPtr robot);
    CommandResult execute() override;
    void undo() override;

   private:
    // Link owning the collision element to remove.
    urdf::LinkNodePtr link_;
    // Zero-based index into link_->link.collision.
    int i_;
    // Owning robot refreshed after delete and undo.
    urdf::RobotPtr robot_;
    // Snapshot of the removed collision restored on undo.
    urdf::Collision old_collision_;
    // True if a collision_models slot existed at i_ before deletion.
    bool had_model_ = false;
    // True while the collision is currently removed.
    bool deleted_ = false;
};

// Adds a global material definition to the active robot.
class AddMaterialCommand : public Command {
   public:
    // Configures inserting material into robot's global material table.
    AddMaterialCommand(urdf::RobotPtr robot, urdf::Material material);
    CommandResult execute() override;
    void undo() override;

   private:
    // Owning robot whose global material table is modified.
    urdf::RobotPtr robot_;
    // Material definition inserted on execute.
    urdf::Material material_;
    // True while material_ is currently present due to this command.
    bool added_ = false;
};

// Removes a material definition and refreshes visuals that reference it.
class DeleteMaterialCommand : public Command {
   public:
    // Configures removing the named global material from robot.
    DeleteMaterialCommand(urdf::RobotPtr robot, const std::string& name);
    CommandResult execute() override;
    void undo() override;

   private:
    // Owning robot whose global material table is modified.
    urdf::RobotPtr robot_;
    // Key of the material to delete.
    std::string name_;
    // Snapshot of the deleted material restored on undo.
    urdf::Material saved_material_;
    // True while the material is currently removed.
    bool deleted_ = false;
};

// Renames a link and updates parent/child references in every joint.
class RenameLinkCommand : public Command {
   public:
    // Configures renaming link from old_name to new_name and updating joint endpoints.
    RenameLinkCommand(urdf::RobotPtr robot, urdf::LinkNodePtr link, const std::string& old_name,
                      const std::string& new_name);
    CommandResult execute() override;
    void undo() override;

   private:
    // Records which endpoint references on a joint were rewritten during execute().
    struct ModifiedJointRef {
        // Joint whose parent and/or child link name was updated.
        urdf::JointNodePtr joint;
        // True if joint->joint.parent was rewritten.
        bool parent_changed = false;
        // True if joint->joint.child was rewritten.
        bool child_changed = false;
    };

    // Owning robot searched for duplicate names and referencing joints.
    urdf::RobotPtr robot_;
    // Link node being renamed.
    urdf::LinkNodePtr link_;
    // Original link name restored on undo.
    std::string old_name_;
    // Replacement link name applied on execute.
    std::string new_name_;
    // Joint endpoints rewritten during execute(), reverted on undo.
    std::vector<ModifiedJointRef> modified_joints_;
    // True while the rename is currently applied.
    bool applied_ = false;
};

// Renames a joint and cascades the update to any <mimic> references.
class RenameJointCommand : public Command {
   public:
    // Configures renaming joint from old_name to new_name and updating mimic targets.
    RenameJointCommand(urdf::RobotPtr robot, urdf::JointNodePtr joint, const std::string& old_name,
                       const std::string& new_name);
    CommandResult execute() override;
    void undo() override;

   private:
    // Owning robot validated for name uniqueness and mimic cycles.
    urdf::RobotPtr robot_;
    // Joint node being renamed.
    urdf::JointNodePtr joint_;
    // Original joint name restored on undo.
    std::string old_name_;
    // Replacement joint name applied on execute.
    std::string new_name_;
    // Mimic joints whose target name was rewritten during execute().
    std::vector<urdf::JointNodePtr> modified_mimics_;
    // Pre-rename positions of mimic joints so undo restores previously dangling mimics' q.
    std::vector<std::pair<urdf::JointNodePtr, float>> saved_mimic_q_;
    // True while the rename is currently applied.
    bool applied_ = false;
};

// Updates a global material's texture_file and resolved_texture_file atomically so undo/redo
// remains valid across Save As directory changes.
class UpdateMaterialTextureCommand : public Command {
   public:
    // Configures atomically updating a material's texture URI and resolved path.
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

    // Owning robot whose material entry and GPU texture cache are updated.
    urdf::RobotPtr robot_;
    // Key of the global material being modified.
    std::string material_name_;
    // Previous URDF texture_file restored on undo.
    std::optional<std::string> old_file_;
    // Previous resolved_texture_file restored on undo.
    std::optional<std::string> old_resolved_;
    // Replacement URDF texture_file applied on execute.
    std::optional<std::string> new_file_;
    // Replacement resolved_texture_file applied on execute.
    std::optional<std::string> new_resolved_;
    // Optional callback invoked after texture reload on execute and undo.
    std::function<void()> post_action_;
};

// Renames a global material and updates visual references to it.
class RenameMaterialCommand : public Command {
   public:
    // Configures renaming a global material and updating referencing visuals.
    RenameMaterialCommand(urdf::RobotPtr robot, const std::string& old_name,
                          const std::string& new_name);
    CommandResult execute() override;
    void undo() override;

   private:
    // Snapshotted (link, visual_index) pairs whose material_name was rewritten during execute().
    std::vector<std::pair<urdf::LinkNodePtr, size_t>> modified_visuals_;
    // Owning robot whose material table, texture cache, and visuals are updated.
    urdf::RobotPtr robot_;
    // Original material name restored on undo.
    std::string old_name_;
    // Replacement material name applied on execute.
    std::string new_name_;
    // True while the rename is currently applied.
    bool applied_ = false;
};

// Shared undo/redo lifecycle for commands that attach a newly created subtree beside a source link.
class AttachSubtreeCommand : public Command {
   public:
    // Configures attaching a derived subtree beside source under source's parent link.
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
    // Source non-root link whose subtree is cloned or mirrored.
    urdf::LinkNodePtr source_;
    // Owning robot validated and refreshed on attach/undo.
    urdf::RobotPtr robot_;
    // Visual shader applied when building the new subtree's GPU models.
    Shader shader_;
    // Root joint and old->new name mappings produced by buildSubtree().
    urdf::SubtreeCloneResult clone_result_;
    // Cached root joint of the built subtree reused across undo/redo.
    urdf::JointNodePtr created_joint_;
    // Parent link of source_ receiving created_joint_.
    urdf::LinkNodePtr attach_parent_;
    // Pre-attach positions of mimic joints so undo restores previously dangling mimics' q.
    std::vector<std::pair<urdf::JointNodePtr, float>> saved_mimic_q_;
    // True while created_joint_ is attached under attach_parent_.
    bool attached_ = false;
};

// Clones a non-root link subtree and attaches the clone beside its source.
class CloneSubtreeCommand : public AttachSubtreeCommand {
   public:
    // Configures cloning source's subtree and attaching it under source's parent link.
    CloneSubtreeCommand(urdf::LinkNodePtr source, urdf::RobotPtr robot, const Shader& shader,
                        urdf::CloneOptions options = {});

   protected:
    urdf::SubtreeCloneResult buildSubtree(const urdf::LinkNodePtr& source,
                                          const urdf::LinkNodePtr& attach_parent,
                                          const urdf::RobotPtr& robot) override;

   private:
    // Optional find/replace naming rules and root joint origin override.
    urdf::CloneOptions options_;
};

// Mirrors a non-root link subtree across a coordinate plane and attaches it beside its source.
class MirrorSubtreeCommand : public AttachSubtreeCommand {
   public:
    // Configures mirroring source's subtree according to options.
    MirrorSubtreeCommand(urdf::LinkNodePtr source, urdf::RobotPtr robot, const Shader& shader,
                         urdf::MirrorOptions options = {});

   protected:
    urdf::SubtreeCloneResult buildSubtree(const urdf::LinkNodePtr& source,
                                          const urdf::LinkNodePtr& attach_parent,
                                          const urdf::RobotPtr& robot) override;

   private:
    // Mirroring plane, find/replace naming rules, and mesh-scale flip setting.
    urdf::MirrorOptions options_;
};

// Replaces a mesh file reference and reloads the render model (or validates CPU meshes headlessly).
// Keeps the existing model and metadata intact if the initial replacement file cannot be loaded,
// and restores target metadata symmetrically during undo/redo even if a mesh file disappears.
class UpdateGeometryMeshCommand : public Command {
   public:
    // Custom loader callback overriding default mesh model loading (used in tests).
    using ModelLoader =
        std::function<OwnedModel(const std::string& resolved_path, const Vector3& scale)>;

    // Configures replacing the mesh filename on target and reloading its model.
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

    // Replacement URDF mesh filename or URI.
    std::string new_filename_;
    // Filesystem path resolved from new_filename_ on first execute().
    std::string new_resolved_path_;
    // Original URDF mesh filename restored on undo.
    std::string old_filename_;
    // Original resolved filesystem path restored on undo.
    std::string old_resolved_path_;
    // Stable owner + index reference to the targeted Mesh geometry slot.
    ModelTarget target_;
    // Owning robot providing urdf_dir and material/FK refreshes.
    urdf::RobotPtr robot_;
    // Visual shader applied to the newly loaded visual model.
    Shader shader_;
    // Optional model loader override (null uses generateGeometryModel).
    ModelLoader loader_;
    // True while the replacement mesh is currently active.
    bool applied_ = false;
    // True once execute() has succeeded at least once (enables symmetric redo).
    bool ever_applied_ = false;
};
