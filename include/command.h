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

// Represents a reversible editor operation.
//
// Implementations must make execute() safe to call again after undo() so the
// command buffer can redo the operation.
class Command {
   public:
    virtual ~Command() = default;
    // Applies this operation.
    virtual void execute() = 0;
    // Restores the state that existed before execute().
    virtual void undo() = 0;
    // Attempts to absorb a consecutive compatible edit into this command; returns true if merged.
    virtual bool mergeWith(const Command& /*other*/) { return false; }
    // Returns true if this command has no net effect (e.g., after coalescing back to its initial
    // value) and can be dropped from history.
    virtual bool isNoOp() const { return false; }
};

using CommandPtr = std::shared_ptr<Command>;

// Identifies a visual or collision geometry/model slot via stable owner + index.
struct ModelTarget {
    urdf::LinkNodePtr link;
    bool is_visual = true;
    size_t index = 0;

    // Resolves the targeted URDF Geometry pointer, or nullptr if out of bounds.
    urdf::Geometry* geometry() const;
    // Resolves the targeted raylib Model pointer, or nullptr if out of bounds.
    Model* model() const;
};

// Rebuilds a visual or collision primitive model while preserving visual shader and material state.
void rebuildPrimitiveModel(const ModelTarget& target, const Shader& shader,
                           const urdf::GeometryTypePtr& geom, urdf::Robot* robot = nullptr);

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

    void execute() override {
        if (T* target = resolve_target_ ? resolve_target_() : nullptr) {
            *target = new_value_;
            if (post_action_) post_action_();
        }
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
    // Executes the next queued command and records it in history.
    void execute();
    // Reverts the most recently executed command, if any.
    void undo();
    // Reapplies the next reverted command, if any.
    void redo();

    // Returns whether there is an applied command to undo.
    bool canUndo() const;
    // Returns whether there is a reverted command to redo.
    bool canRedo() const;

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
    JointChangeParentCommand(const urdf::JointNodePtr& node, const urdf::LinkNodePtr& new_parent,
                             const urdf::RobotPtr& robot);
    void execute() override;
    void undo() override;

   private:
    urdf::JointNodePtr joint_;
    urdf::LinkNodePtr new_parent_;
    urdf::LinkNodePtr old_parent_;
    urdf::RobotPtr robot_;
    size_t old_position_ = 0;
    bool applied_ = false;
};

// Adds a uniquely named fixed joint and child link beneath a parent link.
class CreateJointCommand : public Command {
   public:
    using DetachCallback = std::function<void(const urdf::JointNodePtr&)>;

    CreateJointCommand(const char* joint_name, urdf::LinkNodePtr& parent, urdf::RobotPtr& robot,
                       DetachCallback on_detach = nullptr);
    // Releases GPU models for the created subtree if it is detached when the command is destroyed.
    ~CreateJointCommand() override;
    void execute() override;
    void undo() override;

   private:
    std::string joint_name_;
    urdf::LinkNodePtr parent_;
    urdf::JointNodePtr new_joint_;
    urdf::RobotPtr& robot_;
    DetachCallback on_detach_;
    bool attached_ = false;
};

// Deletes a joint and its entire child subtree from the tree.
class DeleteJointCommand : public Command {
   public:
    DeleteJointCommand(urdf::JointNodePtr joint, urdf::RobotPtr& robot,
                       urdf::TreeNodePtr& selected_node, urdf::OriginRef& selected_origin);
    // Releases GPU models for the deleted subtree if it remains detached at destruction time.
    ~DeleteJointCommand() override;
    void execute() override;
    void undo() override;

   private:
    urdf::JointNodePtr joint_;
    urdf::LinkNodePtr parent_;
    urdf::RobotPtr& robot_;
    urdf::TreeNodePtr& selected_node_;
    urdf::OriginRef& selected_origin_;
    // Index used to restore the joint to its original sibling order on undo.
    int position_;
    bool deleted_ = false;
};

// Replaces a visual or collision geometry and regenerates its render model.
class ChangeGeometryCommand : public Command {
   public:
    ChangeGeometryCommand(urdf::GeometryTypePtr old_geometry, urdf::GeometryTypePtr new_geometry,
                          ModelTarget target, urdf::RobotPtr robot, Shader shader = {});
    void execute() override;
    void undo() override;

   private:
    // Generates and swaps the render model for geom, refreshing materials and FK.
    void applyGeometry(const urdf::GeometryTypePtr& geom);

    urdf::GeometryTypePtr old_geometry_;
    urdf::GeometryTypePtr new_geometry_;
    ModelTarget target_;
    urdf::RobotPtr robot_;
    Shader shader_;
};

// Appends a visual element to a link and creates its render model.
class CreateVisualCommand : public Command {
   public:
    CreateVisualCommand(urdf::LinkNodePtr& link, const urdf::RobotPtr& robot, const Shader& shader,
                        urdf::OriginRef& selected_origin);
    void execute() override;
    void undo() override;

   private:
    urdf::LinkNodePtr link_;
    const urdf::RobotPtr robot_;
    const Shader shader_;
    urdf::OriginRef& selected_origin_;
    // Retained across undo/redo so geometry object identity and edits survive replay.
    std::optional<urdf::Visual> saved_visual_;
};

// Removes a visual element while retaining its data for undo.
class DeleteVisualCommand : public Command {
   public:
    DeleteVisualCommand(urdf::LinkNodePtr& link, int i, urdf::RobotPtr& robot,
                        urdf::OriginRef& selected_origin);
    void execute() override;
    void undo() override;

   private:
    urdf::LinkNodePtr link_;
    int i_;
    Shader shader_{};
    urdf::Visual old_visual_;
    const urdf::RobotPtr robot_;
    urdf::OriginRef& selected_origin_;
};

// Appends a collision element to a link (default unit Box when initial_collision is omitted).
class AddCollisionCommand : public Command {
   public:
    AddCollisionCommand(urdf::LinkNodePtr& link, urdf::OriginRef& selected_origin,
                        std::optional<urdf::Collision> initial_collision = std::nullopt);
    void execute() override;
    void undo() override;

   private:
    urdf::LinkNodePtr link_;
    urdf::OriginRef& selected_origin_;
    std::optional<urdf::Collision> initial_collision_;
    // Retained across undo/redo so geometry object identity and edits survive replay.
    std::optional<urdf::Collision> saved_collision_;
};

// Removes a collision element while retaining its data for undo.
class DeleteCollisionCommand : public Command {
   public:
    DeleteCollisionCommand(urdf::LinkNodePtr& link, int i, urdf::OriginRef& selected_origin);
    void execute() override;
    void undo() override;

   private:
    urdf::LinkNodePtr link_;
    int i_;
    urdf::Collision old_collision_;
    urdf::OriginRef& selected_origin_;
};

// Adds a global material definition to the active robot.
class AddMaterialCommand : public Command {
   public:
    AddMaterialCommand(urdf::RobotPtr& robot, urdf::Material material);
    void execute() override;
    void undo() override;

   private:
    urdf::RobotPtr& robot_;
    urdf::Material material_;
};

// Removes a material definition and refreshes visuals that reference it.
class DeleteMaterialCommand : public Command {
   public:
    DeleteMaterialCommand(urdf::RobotPtr& robot, const std::string& name);
    void execute() override;
    void undo() override;

   private:
    urdf::RobotPtr& robot_;
    std::string name_;
    urdf::Material saved_material_;
    bool deleted_ = false;
};

// Renames a link and updates parent/child references in every joint.
class RenameLinkCommand : public Command {
   public:
    RenameLinkCommand(urdf::RobotPtr& robot, urdf::LinkNodePtr link, const std::string& old_name,
                      const std::string& new_name);
    void execute() override;
    void undo() override;

   private:
    // Applies the link rename from -> to and updates all incident joint parent/child references.
    void renameLink(const std::string& from, const std::string& to);

    urdf::RobotPtr& robot_;
    urdf::LinkNodePtr link_;
    std::string old_name_;
    std::string new_name_;
};

// Renames a joint and cascades the update to any <mimic> references.
class RenameJointCommand : public Command {
   public:
    RenameJointCommand(urdf::RobotPtr& robot, urdf::JointNodePtr joint, const std::string& old_name,
                       const std::string& new_name);
    void execute() override;
    void undo() override;

   private:
    // Applies the joint rename from -> to and cascades it to any <mimic> references.
    void renameJoint(const std::string& from, const std::string& to);

    urdf::RobotPtr& robot_;
    urdf::JointNodePtr joint_;
    std::string old_name_;
    std::string new_name_;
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
    void execute() override;
    void undo() override;

   private:
    // Applies file/resolved to the named material, reloads its GPU texture, and runs post_action_.
    void apply(const std::optional<std::string>& file, const std::optional<std::string>& resolved);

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
    RenameMaterialCommand(urdf::RobotPtr& robot, const std::string& old_name,
                          const std::string& new_name);
    void execute() override;
    void undo() override;

   private:
    // Applies the material rename from -> to across global materials, textures, and link visuals.
    void renameMaterial(const std::string& from, const std::string& to);

    urdf::RobotPtr& robot_;
    std::string old_name_;
    std::string new_name_;
};

// Shared undo/redo lifecycle for commands that attach a newly created subtree beside a source link.
class AttachSubtreeCommand : public Command {
   public:
    using DetachCallback = std::function<void(const urdf::JointNodePtr&)>;

    AttachSubtreeCommand(urdf::LinkNodePtr source, urdf::RobotPtr& robot, const Shader& shader,
                         DetachCallback on_detach = nullptr);
    // Releases GPU models for the created subtree if it is detached when the command is destroyed.
    ~AttachSubtreeCommand() override;
    void execute() override;
    void undo() override;

   protected:
    // Builds and attaches the new subtree beneath attach_parent; implemented by subclasses.
    virtual urdf::JointNodePtr buildSubtree(const urdf::LinkNodePtr& source,
                                            const urdf::LinkNodePtr& attach_parent,
                                            const urdf::RobotPtr& robot) = 0;

   private:
    urdf::LinkNodePtr source_;
    urdf::RobotPtr& robot_;
    Shader shader_;
    DetachCallback on_detach_;
    urdf::JointNodePtr created_joint_;
    urdf::LinkNodePtr attach_parent_;
    bool attached_ = false;
};

// Clones a non-root link subtree and attaches the clone beside its source.
class CloneSubtreeCommand : public AttachSubtreeCommand {
   public:
    CloneSubtreeCommand(urdf::LinkNodePtr source, urdf::RobotPtr& robot, const Shader& shader,
                        DetachCallback on_detach = nullptr);

   protected:
    urdf::JointNodePtr buildSubtree(const urdf::LinkNodePtr& source,
                                    const urdf::LinkNodePtr& attach_parent,
                                    const urdf::RobotPtr& robot) override;
};

// Mirrors a non-root link subtree across a coordinate plane and attaches it beside its source.
class MirrorSubtreeCommand : public AttachSubtreeCommand {
   public:
    MirrorSubtreeCommand(urdf::LinkNodePtr source, urdf::RobotPtr& robot, const Shader& shader,
                         urdf::MirrorOptions options = {}, DetachCallback on_detach = nullptr);

   protected:
    urdf::JointNodePtr buildSubtree(const urdf::LinkNodePtr& source,
                                    const urdf::LinkNodePtr& attach_parent,
                                    const urdf::RobotPtr& robot) override;

   private:
    urdf::MirrorOptions options_;
};

// Replaces a mesh file reference and reloads the render model.
// Keeps the existing model and metadata intact if the initial replacement file cannot be loaded,
// and restores target metadata symmetrically during undo/redo even if a mesh file disappears.
class UpdateGeometryMeshCommand : public Command {
   public:
    using ModelLoader =
        std::function<Model(const std::string& resolved_path, const Vector3& scale)>;

    UpdateGeometryMeshCommand(std::shared_ptr<urdf::Mesh>& mesh, const std::string& new_filename,
                              ModelTarget target, urdf::RobotPtr robot, const Shader& shader,
                              ModelLoader loader = nullptr);
    void execute() override;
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
    std::shared_ptr<urdf::Mesh> mesh_;
    ModelTarget target_;
    urdf::RobotPtr robot_;
    Shader shader_;
    ModelLoader loader_;
    bool applied_ = false;
    bool ever_applied_ = false;
};
