#pragma once

#include <command.h>
#include <editor_utils.h>
#include <robot.h>

#include <cstddef>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace ops {

// Structured error returned by typed robot operations.
struct OpError {
    std::string code;
    std::string field;
    std::string message;
};

// Generic outcome wrapper for typed robot queries and mutations.
template <typename T>
struct OpResult {
    bool ok = false;
    bool changed = false;
    std::optional<T> value;
    OpError error;
    std::vector<std::string> warnings;

    static OpResult<T> Success(T val, bool did_change = false,
                               std::vector<std::string> warns = {}) {
        OpResult<T> res;
        res.ok = true;
        res.changed = did_change;
        res.value = std::move(val);
        res.warnings = std::move(warns);
        return res;
    }

    static OpResult<T> Failure(std::string code, std::string message, std::string field = "") {
        OpResult<T> res;
        res.ok = false;
        res.error = {std::move(code), std::move(field), std::move(message)};
        return res;
    }
};

// Specialization for operations with no structured return payload.
template <>
struct OpResult<void> {
    bool ok = false;
    bool changed = false;
    OpError error;
    std::vector<std::string> warnings;

    static OpResult<void> Success(bool did_change = false, std::vector<std::string> warns = {}) {
        OpResult<void> res;
        res.ok = true;
        res.changed = did_change;
        res.warnings = std::move(warns);
        return res;
    }

    static OpResult<void> Failure(std::string code, std::string message, std::string field = "") {
        OpResult<void> res;
        res.ok = false;
        res.error = {std::move(code), std::move(field), std::move(message)};
        return res;
    }
};

// Tri-state patch field distinguishing omitted (kKeep), explicit null (kClear), and value (kSet).
template <typename T>
struct OptionalPatch {
    enum class Mode { kKeep, kClear, kSet };
    Mode mode = Mode::kKeep;
    std::optional<T> value;

    static OptionalPatch<T> Keep() { return {Mode::kKeep, std::nullopt}; }
    static OptionalPatch<T> Clear() { return {Mode::kClear, std::nullopt}; }
    static OptionalPatch<T> Set(T v) { return {Mode::kSet, std::move(v)}; }

    bool isKeep() const { return mode == Mode::kKeep; }
    bool isClear() const { return mode == Mode::kClear; }
    bool isSet() const { return mode == Mode::kSet && value.has_value(); }
    const T* getIfSet() const { return (mode == Mode::kSet && value) ? &(*value) : nullptr; }
};

// Execution context shared by headless CLI and live GUI callers.
struct EditContext {
    urdf::RobotPtr robot;
    CommandBuffer* history = nullptr;
    Shader shader{};
};

// World-space transform reported by transform queries.
struct TransformInfo {
    Vector3 xyz{};
    Vector3 rpy{};
    Matrix matrix = MatrixIdentity();
};

// World-space axis-aligned bounding box for a robot or a single link.
struct BoundsInfo {
    bool valid = false;
    Vector3 min_pt{};
    Vector3 max_pt{};
    Vector3 size{};
    Vector3 center{};
    size_t skipped_geometries = 0;
};

// Snapshot of one articulated joint's current state and limits.
struct JointPoseEntry {
    std::string name;
    urdf::Joint::Type type = urdf::Joint::kFixed;
    float q = 0.0F;
    bool is_mimic = false;
    std::string mimic_joint;
    std::optional<float> lower;
    std::optional<float> upper;
};

// Detailed report of applying target joint positions.
struct PoseApplyResult {
    std::map<std::string, float> applied;
    std::map<std::string, float> clamped;
    std::vector<std::string> unknown;
    std::vector<std::string> mimic_driven;
    std::map<std::string, std::string> rejected;
    std::map<std::string, float> effective;
};

// Specification for atomically adding a new joint + child link + optional child elements.
struct AddJointSpec {
    std::string parent_link;
    std::string joint_name;
    std::string child_link;
    urdf::Joint::Type type = urdf::Joint::kFixed;
    std::optional<urdf::Origin> origin;
    std::optional<urdf::Axis> axis;
    std::optional<urdf::Limit> limit;
    std::optional<urdf::Dynamics> dynamics;
    std::optional<urdf::Mimic> mimic;
    std::optional<urdf::Calibration> calibration;
    std::optional<urdf::SafetyController> safety_controller;
    std::optional<urdf::Inertial> child_inertial;
    std::vector<urdf::Visual> child_visuals;
    std::vector<urdf::Collision> child_collisions;
};

// Names of the created joint and child link returned by addJoint().
struct AddJointResult {
    std::string joint_name;
    std::string child_link;
};

// Summary of links and joints removed by deleteLink() or deleteJoint().
struct DeleteResult {
    std::string root_joint;
    std::vector<std::string> deleted_links;
    std::vector<std::string> deleted_joints;
};

// Partial update for a link's inertial properties.
struct InertialPatch {
    std::optional<urdf::Origin> origin;
    std::optional<float> mass;
    std::optional<urdf::Inertia> inertia;
};

// One explicit visual mutation (append, update by index, or remove by index).
struct VisualPatchOp {
    enum class Kind { kAppend, kUpdate, kRemove };
    Kind kind = Kind::kUpdate;
    size_t index = 0;
    OptionalPatch<std::string> name;
    OptionalPatch<urdf::Origin> origin;
    std::optional<urdf::Geometry> geometry;
    OptionalPatch<std::string> material_name;
};

// One explicit collision mutation (append, update by index, or remove by index).
struct CollisionPatchOp {
    enum class Kind { kAppend, kUpdate, kRemove };
    Kind kind = Kind::kUpdate;
    size_t index = 0;
    OptionalPatch<std::string> name;
    OptionalPatch<urdf::Origin> origin;
    std::optional<urdf::Geometry> geometry;
};

// Domain-specific typed patch for updateLink().
struct LinkPatch {
    OptionalPatch<InertialPatch> inertial;
    std::vector<VisualPatchOp> visuals;
    std::vector<CollisionPatchOp> collisions;
};

// Domain-specific typed patch for updateJoint().
struct JointPatch {
    std::optional<urdf::Joint::Type> type;
    OptionalPatch<urdf::Origin> origin;
    OptionalPatch<urdf::Axis> axis;
    OptionalPatch<urdf::Limit> limit;
    OptionalPatch<urdf::Dynamics> dynamics;
    OptionalPatch<urdf::Mimic> mimic;
    OptionalPatch<urdf::Calibration> calibration;
    OptionalPatch<urdf::SafetyController> safety_controller;
};

// Result of computeLinkInertia() (applied is true only when written to the link).
struct ComputeInertiaResult {
    urdf::ComputedInertial inertial;
    float mass = 0.0F;
    bool applied = false;
    std::vector<size_t> used_indices;
    std::string weighting = "volume";
};

// Result of fitLinkCollision() (applied is true only when written to the link).
struct FitCollisionResult {
    urdf::Collision collision;
    bool applied = false;
    std::optional<size_t> collision_index;
};

// Shared limits for persisted URDF names, addCompoundToLink() expansion, and capabilities.
inline constexpr size_t kMaxPersistedNameBytes = editor::kMaxPersistedNameBytes;
inline constexpr size_t kMaxCompoundNamePrefixBytes = 256;
inline constexpr size_t kMaxLabelChars = 64;
inline constexpr size_t kMaxLabelPrimitives = 512;

// Specification for expanding a compound helper shape into standard URDF Box/Cylinder/Sphere
// primitives on a link.
struct CompoundShapeSpec {
    enum class Kind { kCapsule, kRoundedBox, kLabel };
    Kind kind = Kind::kCapsule;
    float radius = 0.0F;
    float length = 0.0F;
    Vector3 size{0.0F, 0.0F, 0.0F};
    std::string text;
    float height = 0.05F;
    float thickness = 0.002F;
    std::optional<float> stroke_width;  // Optional; omitted defaults to 0.14 * height.
    std::string align = "center";
};

// Indices and primitive count created by addCompoundToLink().
struct AddCompoundResult {
    std::vector<size_t> visual_indices;
    std::vector<size_t> collision_indices;
    size_t primitive_count = 0;
};

// Parses a URDF joint type string ("revolute", "continuous", "prismatic", "fixed", "floating",
// "planar") into urdf::Joint::Type.
std::optional<urdf::Joint::Type> parseJointType(const std::string& type_str);
// Converts urdf::Joint::Type to its canonical URDF attribute string.
const char* jointTypeToString(urdf::Joint::Type type);

// Looks up a link by name, failing with "not_found" or "ambiguous" if count != 1.
OpResult<urdf::LinkNodePtr> findLinkStrict(const urdf::Robot& robot, const std::string& name);
// Looks up a joint by name, failing with "not_found" or "ambiguous" if count != 1.
OpResult<urdf::JointNodePtr> findJointStrict(const urdf::Robot& robot, const std::string& name);

// Queries world-space transform of a link or joint frame (joint frame = w_T_parent * p_T_joint).
OpResult<TransformInfo> getLinkTransform(const urdf::Robot& robot, const std::string& link_name);
OpResult<TransformInfo> getJointTransform(const urdf::Robot& robot, const std::string& joint_name);

// Computes world-space bounds for the whole robot or one specific link.
OpResult<BoundsInfo> computeBounds(const urdf::Robot& robot,
                                   const std::optional<std::string>& link_name = std::nullopt);

// Captures current articulated joint states (including effective mimic positions).
std::vector<JointPoseEntry> getPose(const urdf::Robot& robot);

// Applies joint positions (optionally resetting all joints first) and reports exact outcomes.
OpResult<PoseApplyResult> applyPose(urdf::Robot& robot, const std::map<std::string, float>& targets,
                                    bool reset_first = false, bool clamp_to_limits = true);

// Renames the <robot name="..."> attribute via an undoable command.
OpResult<void> renameRobot(EditContext& ctx, const std::string& new_name);

// Atomically creates and attaches a joint + child link + optional visuals/collisions/inertial.
OpResult<AddJointResult> addJoint(EditContext& ctx, const AddJointSpec& spec);

// Deletes a non-root link (via its parent joint) or a joint and its entire descendant subtree.
OpResult<DeleteResult> deleteLink(EditContext& ctx, const std::string& link_name);
OpResult<DeleteResult> deleteJoint(EditContext& ctx, const std::string& joint_name);

// Reparents a joint to a new parent link, optionally preserving its world-space transform.
OpResult<void> reparentJoint(EditContext& ctx, const std::string& joint_name,
                             const std::string& new_parent_link,
                             bool preserve_world_transform = false);

// Renames a link or joint, checking uniqueness and warning about opaque XML references.
OpResult<void> renameLink(EditContext& ctx, const std::string& old_name,
                          const std::string& new_name);
OpResult<void> renameJoint(EditContext& ctx, const std::string& old_name,
                           const std::string& new_name);

// Clones or mirrors a non-root link subtree and returns the created joint and name maps.
OpResult<urdf::SubtreeCloneResult> cloneSubtree(EditContext& ctx, const std::string& link_name);
OpResult<urdf::SubtreeCloneResult> mirrorSubtree(EditContext& ctx, const std::string& link_name,
                                                 const urdf::MirrorOptions& options);

// Applies a validated domain patch to a link or joint as one atomic undoable command.
OpResult<void> updateLink(EditContext& ctx, const std::string& link_name, const LinkPatch& patch);
OpResult<void> updateJoint(EditContext& ctx, const std::string& joint_name,
                           const JointPatch& patch);

// Computes mass properties from one or more visual or collision geometries on link_name using the
// parallel-axis theorem (applies only when requested).
OpResult<ComputeInertiaResult> computeLinkInertia(EditContext& ctx, const std::string& link_name,
                                                  bool from_visual,
                                                  const std::vector<size_t>& indices, float mass,
                                                  bool apply,
                                                  const std::vector<float>& mass_fractions = {});

// Single-index overload forwarding to computeLinkInertia(..., {index}, ...).
OpResult<ComputeInertiaResult> computeLinkInertia(EditContext& ctx, const std::string& link_name,
                                                  bool from_visual, size_t index, float mass,
                                                  bool apply);

// Fits a collision shape to a link's visual geometry (applies only when requested).
OpResult<FitCollisionResult> fitLinkCollision(EditContext& ctx, const std::string& link_name,
                                              size_t visual_index, urdf::FitCollisionShape shape,
                                              bool apply,
                                              std::optional<size_t> replace_index = std::nullopt);

// Expands a compound shape (capsule, rounded_box, or stroke label) into standard URDF primitives
// and appends them to link_name as one atomic undoable command.
OpResult<AddCompoundResult> addCompoundToLink(EditContext& ctx, const std::string& link_name,
                                              const CompoundShapeSpec& spec,
                                              const std::string& target,
                                              const std::optional<urdf::Origin>& origin,
                                              const std::optional<std::string>& material_name,
                                              const std::string& name_prefix = "");

// Global material operations (add, update color/texture, rename, delete).
OpResult<void> addMaterial(EditContext& ctx, urdf::Material material);
OpResult<void> updateMaterial(EditContext& ctx, const std::string& name,
                              const OptionalPatch<Vector4>& rgba,
                              const OptionalPatch<std::string>& texture_file);
OpResult<void> renameMaterial(EditContext& ctx, const std::string& old_name,
                              const std::string& new_name);
OpResult<void> deleteMaterial(EditContext& ctx, const std::string& name);

// Undoes or redoes up to `steps` entries in ctx.history, returning the actual step count performed.
OpResult<size_t> undoSteps(EditContext& ctx, size_t steps = 1);
OpResult<size_t> redoSteps(EditContext& ctx, size_t steps = 1);

}  // namespace ops
