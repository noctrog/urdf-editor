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
    // Machine-readable error code (e.g. "not_found", "invalid_argument", "cycle").
    std::string code;
    // Dotted path of the offending input field, or empty if not field-specific.
    std::string field;
    // Human-readable explanation of the failure.
    std::string message;
};

// Generic outcome wrapper for typed robot queries and mutations.
template <typename T>
struct OpResult {
    // True when the operation succeeded and `value` is populated; false on error.
    bool ok = false;
    // True when a mutation actually altered the robot state.
    bool changed = false;
    // Operation payload, present iff `ok` is true.
    std::optional<T> value;
    // Structured failure details, populated when `ok` is false.
    OpError error;
    // Non-fatal advisory messages emitted during execution.
    std::vector<std::string> warnings;

    // Builds a successful result carrying `val` and optional change/warning metadata.
    //
    // Args:
    //   val: Result value to move into the outcome.
    //   did_change: Whether the operation mutated robot state.
    //   warns: Optional non-fatal warnings to attach.
    //
    // Returns:
    //   OpResult with `ok == true` and `value` populated.
    static OpResult<T> Success(T val, bool did_change = false,
                               std::vector<std::string> warns = {}) {
        OpResult<T> res;
        res.ok = true;
        res.changed = did_change;
        res.value = std::move(val);
        res.warnings = std::move(warns);
        return res;
    }

    // Builds a failed result with a structured OpError.
    //
    // Args:
    //   code: Machine-readable error code.
    //   message: Human-readable failure description.
    //   field: Optional offending input field name or path.
    //
    // Returns:
    //   OpResult with `ok == false` and `error` populated.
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
    // True when the operation succeeded; false on error.
    bool ok = false;
    // True when the operation actually altered the robot state.
    bool changed = false;
    // Structured failure details, populated when `ok` is false.
    OpError error;
    // Non-fatal advisory messages emitted during execution.
    std::vector<std::string> warnings;

    // Builds a successful void result with optional change and warning metadata.
    //
    // Args:
    //   did_change: Whether the operation mutated robot state.
    //   warns: Optional non-fatal warnings to attach.
    //
    // Returns:
    //   OpResult<void> with `ok == true`.
    static OpResult<void> Success(bool did_change = false, std::vector<std::string> warns = {}) {
        OpResult<void> res;
        res.ok = true;
        res.changed = did_change;
        res.warnings = std::move(warns);
        return res;
    }

    // Builds a failed void result with a structured OpError.
    //
    // Args:
    //   code: Machine-readable error code.
    //   message: Human-readable failure description.
    //   field: Optional offending input field name or path.
    //
    // Returns:
    //   OpResult<void> with `ok == false` and `error` populated.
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
    // Patch action: preserve the current value, clear to std::nullopt, or overwrite with `value`.
    enum class Mode { kKeep, kClear, kSet };
    // Selected patch mode; defaults to kKeep.
    Mode mode = Mode::kKeep;
    // Replacement value, meaningful only when `mode == Mode::kSet`.
    std::optional<T> value;

    // Creates a no-op patch that preserves the existing field value.
    static OptionalPatch<T> Keep() { return {Mode::kKeep, std::nullopt}; }
    // Creates a patch that clears the target optional field to std::nullopt.
    static OptionalPatch<T> Clear() { return {Mode::kClear, std::nullopt}; }
    // Creates a patch that replaces the target field with `v`.
    static OptionalPatch<T> Set(T v) { return {Mode::kSet, std::move(v)}; }

    // Returns true if the target field should remain unchanged.
    bool isKeep() const { return mode == Mode::kKeep; }
    // Returns true if the target field should be cleared.
    bool isClear() const { return mode == Mode::kClear; }
    // Returns true if a replacement value is present.
    bool isSet() const { return mode == Mode::kSet && value.has_value(); }
    // Returns a pointer to the replacement value when set, or nullptr otherwise.
    const T* getIfSet() const { return (mode == Mode::kSet && value) ? &(*value) : nullptr; }
};

// Execution context shared by headless CLI and live GUI callers.
struct EditContext {
    // Target robot to inspect or mutate (must be non-null for mutations).
    urdf::RobotPtr robot;
    // Optional non-owning undo/redo buffer; when null, commands execute directly without recording.
    CommandBuffer* history = nullptr;
    // Shader applied to newly uploaded GPU visual models (zero-initialized in headless mode).
    Shader shader{};
};

// World-space transform reported by transform queries.
struct TransformInfo {
    // World-space position in meters.
    Vector3 xyz{};
    // World-space extrinsic XYZ Euler angles (roll, pitch, yaw) in radians.
    Vector3 rpy{};
    // Full 4x4 homogeneous world transform matrix.
    Matrix matrix = MatrixIdentity();
};

// World-space axis-aligned bounding box for a robot or a single link.
struct BoundsInfo {
    // True when at least one geometry contributed finite bounds.
    bool valid = false;
    // Minimum corner of the world-space AABB in meters.
    Vector3 min_pt{};
    // Maximum corner of the world-space AABB in meters.
    Vector3 max_pt{};
    // Box dimensions (`max_pt - min_pt`) in meters.
    Vector3 size{};
    // Center point of the world-space AABB in meters.
    Vector3 center{};
    // Number of geometries omitted because local bounds could not be determined.
    size_t skipped_geometries = 0;
};

// Snapshot of one articulated joint's current state and limits.
struct JointPoseEntry {
    // Unique URDF joint name.
    std::string name;
    // Articulated joint kind (revolute, continuous, or prismatic).
    urdf::Joint::Type type = urdf::Joint::kFixed;
    // Effective joint position (radians for angular joints, meters for prismatic).
    float q = 0.0F;
    // True when this joint's position is driven by another joint via <mimic>.
    bool is_mimic = false;
    // Target joint name referenced by <mimic> when `is_mimic` is true.
    std::string mimic_joint;
    // Optional lower motion limit (radians or meters).
    std::optional<float> lower;
    // Optional upper motion limit (radians or meters).
    std::optional<float> upper;
};

// Detailed report of applying target joint positions.
struct PoseApplyResult {
    // Joint names and values accepted (after optional limit clamping).
    std::map<std::string, float> applied;
    // Subset of `applied` whose requested targets were clamped to joint limits.
    std::map<std::string, float> clamped;
    // Articulated joints whose effective position changed relative to the pre-update pose.
    std::map<std::string, float> changed_joints;
    // Requested joint names not found in the robot.
    std::vector<std::string> unknown;
    // Requested joint names skipped because they are driven by <mimic>.
    std::vector<std::string> mimic_driven;
    // Requested joint names rejected with a reason (e.g. fixed joint or non-finite value).
    std::map<std::string, std::string> rejected;
    // Post-FK coordinates for every articulated joint, including mimic-driven joints.
    std::map<std::string, float> effective;
};

// Specification for atomically adding a new joint + child link + optional child elements.
struct AddJointSpec {
    // Existing parent link name to attach the new joint to.
    std::string parent_link;
    // Unique name for the new joint.
    std::string joint_name;
    // Unique name for the new child link created with the joint.
    std::string child_link;
    // URDF joint type (revolute and prismatic joints require `limit`).
    urdf::Joint::Type type = urdf::Joint::kFixed;
    // Optional parent-to-joint transform.
    std::optional<urdf::Origin> origin;
    // Optional non-zero joint motion axis in the joint frame.
    std::optional<urdf::Axis> axis;
    // Optional motion/effort/velocity limits (required for revolute and prismatic joints).
    std::optional<urdf::Limit> limit;
    // Optional damping and friction parameters.
    std::optional<urdf::Dynamics> dynamics;
    // Optional mimic coupling referencing an existing joint.
    std::optional<urdf::Mimic> mimic;
    // Optional calibration rising/falling edge positions.
    std::optional<urdf::Calibration> calibration;
    // Optional safety controller soft limits and gains.
    std::optional<urdf::SafetyController> safety_controller;
    // Optional inertial properties assigned to the new child link.
    std::optional<urdf::Inertial> child_inertial;
    // Optional visual elements attached to the new child link.
    std::vector<urdf::Visual> child_visuals;
    // Optional collision elements attached to the new child link.
    std::vector<urdf::Collision> child_collisions;
};

// Names of the created joint and child link returned by addJoint().
struct AddJointResult {
    // Name of the newly created joint.
    std::string joint_name;
    // Name of the newly created child link.
    std::string child_link;
};

// Summary of links and joints removed by deleteLink() or deleteJoint().
struct DeleteResult {
    // Top-level joint detached by the deletion.
    std::string root_joint;
    // Names of all links removed in the deleted subtree.
    std::vector<std::string> deleted_links;
    // Names of all joints removed in the deleted subtree (including `root_joint`).
    std::vector<std::string> deleted_joints;
};

// Partial update for a link's inertial properties.
struct InertialPatch {
    // Optional replacement inertial origin relative to the link frame.
    std::optional<urdf::Origin> origin;
    // Optional replacement mass in kilograms (must be positive finite).
    std::optional<float> mass;
    // Optional replacement symmetric inertia tensor components (kg*m^2).
    std::optional<urdf::Inertia> inertia;
};

// One explicit visual mutation (append, update by index, or remove by index).
struct VisualPatchOp {
    // Mutation action applied sequentially to the link's visual list.
    enum class Kind { kAppend, kUpdate, kRemove };
    // Action kind (defaults to in-place update).
    Kind kind = Kind::kUpdate;
    // Zero-based visual index targeted by kUpdate or kRemove (ignored by kAppend).
    size_t index = 0;
    // Tri-state update for the visual's optional name attribute.
    OptionalPatch<std::string> name;
    // Tri-state update for the visual's local origin transform.
    OptionalPatch<urdf::Origin> origin;
    // Optional replacement geometry (defaults to a unit box on kAppend when omitted).
    std::optional<urdf::Geometry> geometry;
    // Tri-state update for the visual's referenced material name.
    OptionalPatch<std::string> material_name;
};

// One explicit collision mutation (append, update by index, or remove by index).
struct CollisionPatchOp {
    // Mutation action applied sequentially to the link's collision list.
    enum class Kind { kAppend, kUpdate, kRemove };
    // Action kind (defaults to in-place update).
    Kind kind = Kind::kUpdate;
    // Zero-based collision index targeted by kUpdate or kRemove (ignored by kAppend).
    size_t index = 0;
    // Tri-state update for the collision's optional name attribute.
    OptionalPatch<std::string> name;
    // Tri-state update for the collision's local origin transform.
    OptionalPatch<urdf::Origin> origin;
    // Optional replacement geometry (defaults to a unit box on kAppend when omitted).
    std::optional<urdf::Geometry> geometry;
};

// Domain-specific typed patch for updateLink().
struct LinkPatch {
    // Tri-state patch for the link's <inertial> block.
    OptionalPatch<InertialPatch> inertial;
    // Ordered visual operations applied sequentially against the link's visual list.
    std::vector<VisualPatchOp> visuals;
    // Ordered collision operations applied sequentially against the link's collision list.
    std::vector<CollisionPatchOp> collisions;
};

// Domain-specific typed patch for updateJoint().
struct JointPatch {
    // Optional replacement URDF joint type.
    std::optional<urdf::Joint::Type> type;
    // Tri-state update for the parent-to-joint <origin>.
    OptionalPatch<urdf::Origin> origin;
    // Tri-state update for the joint motion <axis>.
    OptionalPatch<urdf::Axis> axis;
    // Tri-state update for the joint <limit>.
    OptionalPatch<urdf::Limit> limit;
    // Tri-state update for the joint <dynamics>.
    OptionalPatch<urdf::Dynamics> dynamics;
    // Tri-state update for the joint <mimic> coupling.
    OptionalPatch<urdf::Mimic> mimic;
    // Tri-state update for the joint <calibration>.
    OptionalPatch<urdf::Calibration> calibration;
    // Tri-state update for the joint <safety_controller>.
    OptionalPatch<urdf::SafetyController> safety_controller;
};

// Result of computeLinkInertia() (applied is true only when written to the link).
struct ComputeInertiaResult {
    // Computed center of mass, inertia tensor, and overlap diagnostics.
    urdf::ComputedInertial inertial;
    // Total mass in kilograms used to scale the computed tensor.
    float mass = 0.0F;
    // True when the computed inertial block was written to the link.
    bool applied = false;
    // Visual or collision indices combined in the calculation.
    std::vector<size_t> used_indices;
    // Link visual/collision index pairs suspected or confirmed overlapping (mapped from
    // `used_indices`, preserving per-pair OBB approximation provenance).
    std::vector<urdf::InertiaOverlapPair> overlapping_pairs;
    // Weighting scheme used to split mass across parts ("volume" or "mass_fractions").
    std::string weighting = "volume";
};

// Result of fitLinkCollision() (applied is true only when written to the link).
struct FitCollisionResult {
    // Fitted collision element containing the computed origin and primitive geometry.
    urdf::Collision collision;
    // True when the fitted collision was applied to the link.
    bool applied = false;
    // Index of the appended or replaced collision element when `applied` is true.
    std::optional<size_t> collision_index;
};

// Maximum UTF-8 byte length permitted for persisted URDF element names.
inline constexpr size_t kMaxPersistedNameBytes = editor::kMaxPersistedNameBytes;
// Maximum UTF-8 byte length permitted for addCompoundToLink() name prefixes.
inline constexpr size_t kMaxCompoundNamePrefixBytes = 256;
// Maximum number of characters allowed in a stroke-font label compound shape.
inline constexpr size_t kMaxLabelChars = 64;
// Maximum number of box primitives emitted by a single stroke-font label expansion.
inline constexpr size_t kMaxLabelPrimitives = 512;
// Maximum number of stepped cylinder segments allowed in a tapered_cylinder compound shape.
inline constexpr size_t kMaxTaperedSegments = 32;

// Specification for expanding a compound helper shape into standard URDF Box/Cylinder/Sphere
// primitives on a link.
struct CompoundShapeSpec {
    // Supported compound helper geometries expanded into standard URDF primitives.
    enum class Kind { kCapsule, kRoundedBox, kLabel, kTaperedCylinder };
    // Compound shape variant to expand.
    Kind kind = Kind::kCapsule;
    // Capsule radius or rounded-box fillet radius in meters.
    float radius = 0.0F;
    // Capsule cylindrical body length or tapered_cylinder total height along local Z (meters).
    float length = 0.0F;
    // Bottom radius (z = -length/2) and top radius (z = +length/2) for kTaperedCylinder (meters).
    float bottom_radius = 0.0F;
    float top_radius = 0.0F;
    // Number of stepped coaxial cylinder segments for kTaperedCylinder (2..kMaxTaperedSegments).
    size_t segments = 8;
    // Outer X/Y/Z extents of a rounded box in meters.
    Vector3 size{0.0F, 0.0F, 0.0F};
    // Text string rendered by kLabel using the built-in uppercase vector stroke font.
    std::string text;
    // Character height for kLabel in meters.
    float height = 0.05F;
    // Extrusion thickness along Z for kLabel stroke segments in meters.
    float thickness = 0.002F;
    // Optional stroke width in meters for kLabel; omitted defaults to 0.14 * height.
    std::optional<float> stroke_width;
    // Horizontal text alignment for kLabel ("left", "center", or "right").
    std::string align = "center";
};

// Indices and primitive count created by addCompoundToLink().
struct AddCompoundResult {
    // Zero-based indices of appended visual primitives on the target link.
    std::vector<size_t> visual_indices;
    // Zero-based indices of appended collision primitives on the target link.
    std::vector<size_t> collision_indices;
    // Number of URDF primitives produced by expanding the compound shape.
    size_t primitive_count = 0;
};

// Parses a URDF joint type string ("revolute", "continuous", "prismatic", "fixed", "floating",
// "planar") into urdf::Joint::Type.
//
// Args:
//   type_str: Canonical lowercase URDF joint type attribute value.
//
// Returns:
//   Matching urdf::Joint::Type, or std::nullopt if unrecognized.
std::optional<urdf::Joint::Type> parseJointType(const std::string& type_str);

// Converts urdf::Joint::Type to its canonical URDF attribute string.
//
// Args:
//   type: Enumerated joint type.
//
// Returns:
//   Null-terminated static string literal (defaults to "fixed" for sentinel values).
const char* jointTypeToString(urdf::Joint::Type type);

// Looks up a link by name, failing with "not_found" or "ambiguous" if count != 1.
//
// Args:
//   robot: Robot tree to search.
//   name: Non-empty target link name.
//
// Returns:
//   Matching LinkNodePtr on success, or OpError ("invalid_argument", "not_found", "ambiguous").
OpResult<urdf::LinkNodePtr> findLinkStrict(const urdf::Robot& robot, const std::string& name);

// Looks up a joint by name, failing with "not_found" or "ambiguous" if count != 1.
//
// Args:
//   robot: Robot tree to search.
//   name: Non-empty target joint name.
//
// Returns:
//   Matching JointNodePtr on success, or OpError ("invalid_argument", "not_found", "ambiguous").
OpResult<urdf::JointNodePtr> findJointStrict(const urdf::Robot& robot, const std::string& name);

// Queries the world-space transform of a link frame from cached forward kinematics.
//
// Args:
//   robot: Robot whose kinematic tree is queried.
//   link_name: Unique name of the target link.
//
// Returns:
//   World-space TransformInfo on success, or OpError if missing, ambiguous, or non-finite.
OpResult<TransformInfo> getLinkTransform(const urdf::Robot& robot, const std::string& link_name);

// Queries the world-space transform of a joint frame (w_T_parent * p_T_joint).
//
// Args:
//   robot: Robot whose kinematic tree is queried.
//   joint_name: Unique name of the target joint.
//
// Returns:
//   World-space TransformInfo on success, or OpError if missing, ambiguous, or non-finite.
OpResult<TransformInfo> getJointTransform(const urdf::Robot& robot, const std::string& joint_name);

// Computes world-space axis-aligned bounds for the whole robot or one specific link.
//
// Args:
//   robot: Robot whose visual and collision geometries are bounded.
//   link_name: Optional link name to restrict bounds; omits to bound the entire robot.
//
// Returns:
//   World-space BoundsInfo, or OpError if `link_name` is invalid or bounds overflow float32.
OpResult<BoundsInfo> computeBounds(const urdf::Robot& robot,
                                   const std::optional<std::string>& link_name = std::nullopt);

// Captures current articulated joint states (including effective mimic positions).
//
// Args:
//   robot: Robot whose articulated joints are inspected.
//
// Returns:
//   Vector of JointPoseEntry records in tree traversal order.
std::vector<JointPoseEntry> getPose(const urdf::Robot& robot);

// Applies joint positions (optionally resetting all joints first) and reports exact outcomes.
// Rejects the entire update without mutating `robot` if prospective mimic/FK evaluation overflows,
// or if `strict` is true and any requested joint is unknown, mimic-driven, or rejected.
//
// Args:
//   robot: Robot to pose and update via forwardKinematics().
//   targets: Map of joint name to target coordinate (radians or meters).
//   reset_first: When true, resets all non-mimic articulated joints toward 0 before applying.
//   clamp_to_limits: When true, clamps revolute and prismatic targets to declared <limit> bounds.
//   strict: When true, fails atomically if any requested joint is unknown, mimic-driven, or
//     non-articulated/non-finite.
//
// Returns:
//   PoseApplyResult detailing applied, clamped, skipped, rejected, and effective coordinates.
OpResult<PoseApplyResult> applyPose(urdf::Robot& robot, const std::map<std::string, float>& targets,
                                    bool reset_first = false, bool clamp_to_limits = true,
                                    bool strict = false);

// Renames the <robot name="..."> attribute via an undoable command.
//
// Args:
//   ctx: Execution context providing the target robot and optional history buffer.
//   new_name: Validated non-empty robot name.
//
// Returns:
//   OpResult<void> with `changed == true` when the name was modified.
OpResult<void> renameRobot(EditContext& ctx, const std::string& new_name);

// Atomically creates and attaches a joint + child link + optional visuals/collisions/inertial.
//
// Args:
//   ctx: Execution context providing the target robot, optional history buffer, and shader.
//   spec: Full specification of the parent link, new joint, and child link elements.
//
// Returns:
//   AddJointResult naming the created joint and child link, or OpError on validation failure.
OpResult<AddJointResult> addJoint(EditContext& ctx, const AddJointSpec& spec);

// Deletes a non-root link (via its parent joint) and its entire descendant subtree.
//
// Args:
//   ctx: Execution context providing the target robot and optional history buffer.
//   link_name: Unique name of the non-root link to delete.
//
// Returns:
//   DeleteResult listing removed links and joints, plus warnings for broken mimics or opaque XML.
OpResult<DeleteResult> deleteLink(EditContext& ctx, const std::string& link_name);

// Deletes a joint and its entire descendant subtree.
//
// Args:
//   ctx: Execution context providing the target robot and optional history buffer.
//   joint_name: Unique name of the joint to delete.
//
// Returns:
//   DeleteResult listing removed links and joints, plus warnings for broken mimics or opaque XML.
OpResult<DeleteResult> deleteJoint(EditContext& ctx, const std::string& joint_name);

// Reparents a joint to a new parent link, optionally preserving its world-space transform.
//
// Args:
//   ctx: Execution context providing the target robot and optional history buffer.
//   joint_name: Unique name of the joint to move.
//   new_parent_link: Unique name of the destination parent link (must not create a cycle).
//   preserve_world_transform: When true, rewrites the joint origin to keep its world pose fixed.
//
// Returns:
//   OpResult<void> indicating whether reparenting succeeded and modified the tree.
OpResult<void> reparentJoint(EditContext& ctx, const std::string& joint_name,
                             const std::string& new_parent_link,
                             bool preserve_world_transform = false);

// Renames a link, enforcing uniqueness and warning about opaque XML references.
//
// Args:
//   ctx: Execution context providing the target robot and optional history buffer.
//   old_name: Existing unique link name.
//   new_name: Validated replacement link name.
//
// Returns:
//   OpResult<void> with advisory warnings if opaque XML blocks mention `old_name`.
OpResult<void> renameLink(EditContext& ctx, const std::string& old_name,
                          const std::string& new_name);

// Renames a joint, enforcing uniqueness and warning about opaque XML references.
//
// Args:
//   ctx: Execution context providing the target robot and optional history buffer.
//   old_name: Existing unique joint name.
//   new_name: Validated replacement joint name.
//
// Returns:
//   OpResult<void> with advisory warnings if opaque XML blocks mention `old_name`.
OpResult<void> renameJoint(EditContext& ctx, const std::string& old_name,
                           const std::string& new_name);

// Clones a non-root link subtree under the same parent link.
//
// Args:
//   ctx: Execution context providing the target robot, optional history buffer, and shader.
//   link_name: Unique name of the non-root link rooting the subtree to clone.
//   options: Optional find/replace naming rules and cloned root joint origin override.
//
// Returns:
//   SubtreeCloneResult containing the new root joint and old-to-new name maps.
OpResult<urdf::SubtreeCloneResult> cloneSubtree(EditContext& ctx, const std::string& link_name,
                                                const urdf::CloneOptions& options = {});

// Mirrors a non-root link subtree across a plane and attaches it under the same parent link.
//
// Args:
//   ctx: Execution context providing the target robot, optional history buffer, and shader.
//   link_name: Unique name of the non-root link rooting the subtree to mirror.
//   options: Mirror plane, naming search/replace rule, and joint axis inversion settings.
//
// Returns:
//   SubtreeCloneResult containing the new root joint and old-to-new name maps.
OpResult<urdf::SubtreeCloneResult> mirrorSubtree(EditContext& ctx, const std::string& link_name,
                                                 const urdf::MirrorOptions& options);

// Applies a validated domain patch to a link as one atomic undoable command.
//
// Args:
//   ctx: Execution context providing the target robot, optional history buffer, and shader.
//   link_name: Unique name of the link to update.
//   patch: Inertial, visual, and collision mutations to validate and apply.
//
// Returns:
//   OpResult<void> with `changed == true` when at least one mutation took effect.
OpResult<void> updateLink(EditContext& ctx, const std::string& link_name, const LinkPatch& patch);

// Applies a validated domain patch to a joint as one atomic undoable command.
//
// Args:
//   ctx: Execution context providing the target robot and optional history buffer.
//   joint_name: Unique name of the joint to update.
//   patch: Joint type, transform, axis, limit, dynamics, mimic, and controller mutations.
//
// Returns:
//   OpResult<void> with `changed == true` when at least one mutation took effect.
OpResult<void> updateJoint(EditContext& ctx, const std::string& joint_name,
                           const JointPatch& patch);

// Computes mass properties from one or more visual or collision geometries on `link_name` using
// the parallel-axis theorem, optionally writing the result to the link's <inertial> block.
//
// Args:
//   ctx: Execution context providing the target robot and optional history buffer.
//   link_name: Unique name of the link whose geometries are measured.
//   from_visual: True to read visual geometries; false to read collision geometries.
//   indices: Distinct zero-based indices of geometries to combine.
//   mass: Positive finite total mass in kilograms.
//   apply: When true, writes the computed inertial properties to the link via undoable command.
//   mass_fractions: Optional per-part positive fractions summing to 1.0 (empty = volume-weighted).
//
// Returns:
//   ComputeInertiaResult with computed tensor, weighting mode, and optional overlap warnings.
OpResult<ComputeInertiaResult> computeLinkInertia(EditContext& ctx, const std::string& link_name,
                                                  bool from_visual,
                                                  const std::vector<size_t>& indices, float mass,
                                                  bool apply,
                                                  const std::vector<float>& mass_fractions = {});

// Single-index overload forwarding to computeLinkInertia(..., {index}, ...).
//
// Args:
//   ctx: Execution context providing the target robot and optional history buffer.
//   link_name: Unique name of the link whose geometry is measured.
//   from_visual: True to read a visual geometry; false to read a collision geometry.
//   index: Zero-based index of the geometry to measure.
//   mass: Positive finite total mass in kilograms.
//   apply: When true, writes the computed inertial properties to the link.
//
// Returns:
//   ComputeInertiaResult with computed tensor and application status.
OpResult<ComputeInertiaResult> computeLinkInertia(EditContext& ctx, const std::string& link_name,
                                                  bool from_visual, size_t index, float mass,
                                                  bool apply);

// Fits a bounding primitive collision shape to a link's visual geometry.
//
// Args:
//   ctx: Execution context providing the target robot and optional history buffer.
//   link_name: Unique name of the target link.
//   visual_index: Zero-based index of the source visual geometry.
//   shape: Target primitive family to fit (box, cylinder, or sphere).
//   apply: When true, appends or replaces the fitted collision on the link.
//   replace_index: Optional existing collision index to overwrite when `apply` is true.
//
// Returns:
//   FitCollisionResult containing the fitted collision and resulting index when applied.
OpResult<FitCollisionResult> fitLinkCollision(EditContext& ctx, const std::string& link_name,
                                              size_t visual_index, urdf::FitCollisionShape shape,
                                              bool apply,
                                              std::optional<size_t> replace_index = std::nullopt);

// Expands a compound shape (capsule, rounded_box, or stroke label) into standard URDF primitives
// and appends them to `link_name` as one atomic undoable command.
//
// Args:
//   ctx: Execution context providing the target robot, optional history buffer, and shader.
//   link_name: Unique name of the link receiving the primitives.
//   spec: Compound shape kind and geometric parameters.
//   target: Destination element list ("visual", "collision", or "both"; labels require "visual").
//   origin: Optional outer transform composed onto every generated primitive.
//   material_name: Optional existing global material name (invalid when `target == "collision"`).
//   name_prefix: Optional base prefix; primitives are named "<prefix>_<i>" when non-empty.
//
// Returns:
//   AddCompoundResult with created visual/collision indices and total primitive count.
OpResult<AddCompoundResult> addCompoundToLink(EditContext& ctx, const std::string& link_name,
                                              const CompoundShapeSpec& spec,
                                              const std::string& target,
                                              const std::optional<urdf::Origin>& origin,
                                              const std::optional<std::string>& material_name,
                                              const std::string& name_prefix = "");

// Adds a new global URDF material definition to the robot.
//
// Args:
//   ctx: Execution context providing the target robot and optional history buffer.
//   material: Material definition with unique name, optional RGBA in [0, 1], and optional texture.
//
// Returns:
//   OpResult<void> with `changed == true` when the material was added.
OpResult<void> addMaterial(EditContext& ctx, urdf::Material material);

// Updates color and/or texture file on an existing global URDF material and refreshes users.
//
// Args:
//   ctx: Execution context providing the target robot and optional history buffer.
//   name: Existing global material name.
//   rgba: Tri-state update for RGBA color channels in [0, 1].
//   texture_file: Tri-state update for the material texture path.
//
// Returns:
//   OpResult<void> with `changed == true` when any material attribute changed.
OpResult<void> updateMaterial(EditContext& ctx, const std::string& name,
                              const OptionalPatch<Vector4>& rgba,
                              const OptionalPatch<std::string>& texture_file);

// Renames an existing global URDF material and updates referencing visuals.
//
// Args:
//   ctx: Execution context providing the target robot and optional history buffer.
//   old_name: Existing material name.
//   new_name: Validated replacement material name.
//
// Returns:
//   OpResult<void> with `changed == true` when the material was renamed.
OpResult<void> renameMaterial(EditContext& ctx, const std::string& old_name,
                              const std::string& new_name);

// Deletes a global URDF material definition, warning if any visuals still reference it.
//
// Args:
//   ctx: Execution context providing the target robot and optional history buffer.
//   name: Name of the global material to remove.
//
// Returns:
//   OpResult<void> with advisory warnings for any dangling visual material references.
OpResult<void> deleteMaterial(EditContext& ctx, const std::string& name);

// Undoes up to `steps` entries in `ctx.history`.
//
// Args:
//   ctx: Execution context with a non-null `history` buffer.
//   steps: Maximum number of undo steps to perform.
//
// Returns:
//   Actual count of undone commands (with `changed == (count > 0)`).
OpResult<size_t> undoSteps(EditContext& ctx, size_t steps = 1);

// Redoes up to `steps` entries in `ctx.history`, stopping early if a command fails to reapply.
//
// Args:
//   ctx: Execution context with a non-null `history` buffer.
//   steps: Maximum number of redo steps to perform.
//
// Returns:
//   Actual count of redone commands, or OpError if the first redo step fails.
OpResult<size_t> redoSteps(EditContext& ctx, size_t steps = 1);

}  // namespace ops
