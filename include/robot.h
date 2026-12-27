#pragma once

#include <import_mesh.h>
#include <raylib.h>
#include <raymath.h>

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <ostream>
#include <set>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace urdf {

// Extracts URDF fixed-axis roll-pitch-yaw Euler angles from a rotation matrix.
//
// The rotation convention is R = Rz(yaw) * Ry(pitch) * Rx(roll). At gimbal
// lock (pitch of +/-90 degrees), roll is set to 0 and the coupled rotation is
// placed in yaw so the reconstructed rotation matrix matches m.
//
// Args:
//   m: Matrix whose rotational components are converted to Euler angles.
//
// Returns:
//   Roll, pitch, and yaw in radians.
inline Vector3 MatrixToXYZ(const Matrix& m) {
    Vector3 xyz{Vector3Zero()};
    const float cy = std::sqrt(m.m0 * m.m0 + m.m1 * m.m1);

    if (cy > 1e-6f) {
        xyz.x = std::atan2(m.m6, m.m10);
        xyz.y = std::atan2(-m.m2, cy);
        xyz.z = std::atan2(m.m1, m.m0);
    } else {
        xyz.x = 0.0f;
        xyz.y = std::atan2(-m.m2, cy);
        xyz.z = std::atan2(-m.m4, m.m5);
    }

    return xyz;
}

// Extracts the translation component of a homogeneous transform.
inline Vector3 PosFromMatrix(const Matrix& m) { return Vector3{m.m12, m.m13, m.m14}; }

// Stores a URDF pose as position and roll-pitch-yaw Euler angles.
struct Origin {
    // Creates the identity pose.
    Origin();
    // Parses space-separated URDF xyz and rpy attributes.
    Origin(const char* xyz, const char* rpy);
    // Creates a pose from position and roll-pitch-yaw radians.
    Origin(const Vector3& xyz, const Vector3& rpy);

    // Converts this pose to a homogeneous transform.
    Matrix toMatrix(void) const;

    bool operator==(const Origin& other) const {
        return xyz.x == other.xyz.x && xyz.y == other.xyz.y && xyz.z == other.xyz.z &&
               rpy.x == other.rpy.x && rpy.y == other.rpy.y && rpy.z == other.rpy.z;
    }
    bool operator!=(const Origin& other) const { return !(*this == other); }

    Vector3 xyz;
    Vector3 rpy;
};

// Represents a URDF box with dimensions along the local X, Y, and Z axes.
struct Box {
    // Creates a unit cube (1 x 1 x 1 m).
    Box();
    // Parses space-separated "x y z" box dimensions in meters.
    explicit Box(const char* size);
    // Creates a box with the given X, Y, and Z dimensions in meters.
    explicit Box(const Vector3& size);

    bool operator==(const Box& other) const {
        return size.x == other.size.x && size.y == other.size.y && size.z == other.size.z;
    }
    bool operator!=(const Box& other) const { return !(*this == other); }

    Vector3 size;
};

// Represents a URDF cylinder aligned with its local Z axis.
struct Cylinder {
    // Creates a default cylinder (radius 1.0 m, length 1.0 m).
    Cylinder();
    // Parses string radius and length attributes in meters.
    Cylinder(const char* radius, const char* length);
    // Creates a cylinder with the given radius and length in meters.
    Cylinder(float radius, float length);

    bool operator==(const Cylinder& other) const {
        return radius == other.radius && length == other.length;
    }
    bool operator!=(const Cylinder& other) const { return !(*this == other); }

    float radius;
    float length;
};

// Represents a URDF sphere centered at its local origin.
struct Sphere {
    // Creates a default sphere (radius 1.0 m).
    Sphere();
    // Parses a string radius attribute in meters.
    explicit Sphere(const char* radius);
    // Creates a sphere with the given radius in meters.
    explicit Sphere(float radius);

    bool operator==(const Sphere& other) const { return radius == other.radius; }
    bool operator!=(const Sphere& other) const { return !(*this == other); }

    float radius;
};

// Represents externally stored mesh geometry and its URDF scale.
struct Mesh {
    Mesh() = default;
    // Creates a mesh reference with its URDF filename, resolved filesystem path, and scale.
    explicit Mesh(const char* filename, const std::string& resolved_path = "",
                  const Vector3& scale = {1.0f, 1.0f, 1.0f});

    bool operator==(const Mesh& other) const {
        return filename == other.filename && resolved_path == other.resolved_path &&
               scale.x == other.scale.x && scale.y == other.scale.y && scale.z == other.scale.z;
    }
    bool operator!=(const Mesh& other) const { return !(*this == other); }

    std::string filename;
    std::string resolved_path;
    Vector3 scale{1.0f, 1.0f, 1.0f};
};

// Value-type sum of all supported URDF geometry shapes (std::monostate when unset).
using GeometryShape = std::variant<std::monostate, Box, Cylinder, Sphere, Mesh>;

// Wraps one concrete URDF geometry shape with automatic value-semantics deep copying.
struct Geometry {
    GeometryShape shape;

    Geometry() = default;
    explicit Geometry(Box value) : shape(value) {}
    explicit Geometry(Cylinder value) : shape(value) {}
    explicit Geometry(Sphere value) : shape(value) {}
    explicit Geometry(Mesh value) : shape(std::move(value)) {}

    // Returns true if this geometry holds a concrete shape (not std::monostate).
    bool hasShape() const { return !std::holds_alternative<std::monostate>(shape); }
    explicit operator bool() const { return hasShape(); }

    // Returns true if this geometry currently holds shape type T.
    template <typename T>
    bool is() const {
        return std::holds_alternative<T>(shape);
    }

    // Returns a pointer to the stored T if active, otherwise nullptr.
    template <typename T>
    T* as() {
        return std::get_if<T>(&shape);
    }
    template <typename T>
    const T* as() const {
        return std::get_if<T>(&shape);
    }

    bool operator==(const Geometry& other) const { return shape == other.shape; }
    bool operator!=(const Geometry& other) const { return shape != other.shape; }
};

// Describes a globally named URDF material and its optional appearance data.
struct Material {
    std::string name;
    std::optional<Vector4> rgba;
    std::optional<std::string> texture_file;
    std::optional<std::string> resolved_texture_file;
};

// Stores the six independent elements of a symmetric inertia tensor.
struct Inertia {
    Inertia() = default;
    Inertia(float ixx, float iyy, float izz, float ixy, float ixz, float iyz);

    bool operator==(const Inertia& other) const {
        return ixx == other.ixx && iyy == other.iyy && izz == other.izz && ixy == other.ixy &&
               ixz == other.ixz && iyz == other.iyz;
    }
    bool operator!=(const Inertia& other) const { return !(*this == other); }

    float ixx = 0.0F;
    float iyy = 0.0F;
    float izz = 0.0F;
    float ixy = 0.0F;
    float ixz = 0.0F;
    float iyz = 0.0F;
};

// Stores a link's mass, inertia tensor, and center-of-mass pose.
struct Inertial {
    Inertial() = default;
    explicit Inertial(const char* xyz, const char* rpy = nullptr, float mass = 0.0F,
                      float ixx = 0.0F, float iyy = 0.0F, float izz = 0.0F, float ixy = 0.0F,
                      float ixz = 0.0F, float iyz = 0.0F);

    bool operator==(const Inertial& other) const {
        return origin == other.origin && mass == other.mass && inertia == other.inertia;
    }
    bool operator!=(const Inertial& other) const { return !(*this == other); }

    Origin origin;
    float mass = 0.0F;
    Inertia inertia;
};

// Describes a renderable link element and its optional material reference.
struct Visual {
    std::optional<std::string> name;
    std::optional<Origin> origin;
    Geometry geometry;
    std::optional<std::string> material_name;
};

// Describes a non-rendered collision shape associated with a link.
struct Collision {
    std::optional<std::string> name;
    std::optional<Origin> origin;
    Geometry geometry;
};

// Stores a joint's motion axis in the joint frame.
struct Axis {
    Axis();
    explicit Axis(const Vector3& _xyz);
    explicit Axis(const char* s_xyz);

    bool operator==(const Axis& other) const {
        return xyz.x == other.xyz.x && xyz.y == other.xyz.y && xyz.z == other.xyz.z;
    }
    bool operator!=(const Axis& other) const { return !(*this == other); }

    Vector3 xyz;
};

// Stores optional damping and friction coefficients for a joint.
struct Dynamics {
    Dynamics();
    Dynamics(float _damping, float _friction);

    bool operator==(const Dynamics& other) const {
        return damping == other.damping && friction == other.friction;
    }
    bool operator!=(const Dynamics& other) const { return !(*this == other); }

    float damping;
    float friction;
};

// Stores lower/upper position, effort, and velocity limits for a joint.
struct Limit {
    Limit(float lower, float upper, float effort, float velocity);

    bool operator==(const Limit& other) const {
        return lower == other.lower && upper == other.upper && effort == other.effort &&
               velocity == other.velocity;
    }
    bool operator!=(const Limit& other) const { return !(*this == other); }

    float lower;
    float upper;
    float effort;
    float velocity;
};

// Stores the joint and affine relation used by a mimic joint.
struct Mimic {
    bool operator==(const Mimic& other) const {
        return joint == other.joint && multiplier == other.multiplier && offset == other.offset;
    }
    bool operator!=(const Mimic& other) const { return !(*this == other); }

    std::string joint;
    float multiplier{1.0f};
    float offset{0.0f};
};

// Stores optional rising and falling calibration reference positions.
struct Calibration {
    bool operator==(const Calibration& other) const {
        return rising == other.rising && falling == other.falling;
    }
    bool operator!=(const Calibration& other) const { return !(*this == other); }

    float rising{0.0f};
    float falling{0.0f};
};

// Stores soft joint-limit controller parameters.
struct SafetyController {
    bool operator==(const SafetyController& other) const {
        return k_velocity == other.k_velocity && k_position == other.k_position &&
               soft_lower_limit == other.soft_lower_limit &&
               soft_upper_limit == other.soft_upper_limit;
    }
    bool operator!=(const SafetyController& other) const { return !(*this == other); }

    float k_velocity{0.0f};
    float k_position{0.0f};
    float soft_lower_limit{0.0f};
    float soft_upper_limit{0.0f};
};

// Contains the serializable URDF data owned by one link node.
struct Link {
    Link() = default;
    explicit Link(std::string name);

    std::string name;
    std::optional<Inertial> inertial;
    std::vector<Visual> visual;
    std::vector<Collision> collision;
};

// Contains the serializable URDF data owned by one joint node.
struct Joint {
    Joint(const char* name, const char* parent, const char* child, const char* type);

    enum Type : int {
        kRevolute = 0,
        kContinuous,
        kPrismatic,
        kFixed,
        kFloating,
        kPlanar,
        kNumJointTypes
    };

    // Returns whether this joint contributes a configurable motion transform.
    bool isArticulated() const {
        return type == kRevolute || type == kContinuous || type == kPrismatic;
    }

    // Returns whether this joint is driven by a <mimic> target joint.
    bool isMimic() const { return mimic.has_value() && !mimic->joint.empty(); }

    std::string name;
    Type type;
    std::string parent;
    std::string child;
    std::optional<Origin> origin;
    std::optional<Axis> axis;
    std::optional<Calibration> calibration;
    std::optional<Dynamics> dynamics;
    // Present for revolute and prismatic joints, where URDF requires limits.
    std::optional<Limit> limit;
    std::optional<Mimic> mimic;
    std::optional<SafetyController> safety_controller;
};

// Provides a polymorphic base for selectable link and joint tree nodes.
struct TreeNode {
    TreeNode() = default;
    virtual ~TreeNode() = default;
};

struct LinkNode;
struct JointNode;

using TreeNodePtr = std::shared_ptr<TreeNode>;
using LinkNodePtr = std::shared_ptr<LinkNode>;
using JointNodePtr = std::shared_ptr<JointNode>;
using LinkNodeWeakPtr = std::weak_ptr<LinkNode>;
using JointNodeWeakPtr = std::weak_ptr<JointNode>;

// Container-safe reference to a link's inertial, visual, or collision origin.
// Avoids raw Origin* pointers that can dangle when std::vector<Visual/Collision> reallocates.
struct OriginRef {
    enum class Kind { kNone, kInertial, kVisual, kCollision };

    Kind kind = Kind::kNone;
    size_t index = 0;

    // Returns true if this reference targets an inertial, visual, or collision slot.
    bool isValid() const { return kind != Kind::kNone; }
    // Resets this reference to kNone.
    void clear() {
        kind = Kind::kNone;
        index = 0;
    }

    // Resolves the underlying Origin* if it currently exists on link, else nullptr.
    Origin* resolve(const LinkNodePtr& link) const;
    // Resolves the std::optional<Origin>* for kVisual/kCollision when in bounds, else nullptr.
    std::optional<Origin>* resolveOptional(const LinkNodePtr& link) const;
};

// Identifies the visual or collision element hit by a scene ray.
struct HitResult {
    LinkNodePtr link;
    enum Type { kVisual, kCollision } type;
    // Index in link.visual for kVisual or link.collision for kCollision.
    int index = 0;
};

// A link node in the editor tree, including children and generated models.
struct LinkNode : TreeNode {
    LinkNode();
    LinkNode(Link link, const JointNodePtr& parent_joint);

    // Appends a visual and its matching render model in lockstep.
    void appendVisual(Visual visual, OwnedModel model = {});
    // Appends a visual without creating or resizing GPU render-model slots (headless-safe).
    void appendVisualData(Visual visual);
    // Inserts a visual and its matching render model at index i (bounds-checked) in lockstep.
    void insertVisual(size_t i, Visual visual, OwnedModel model = {});
    // Inserts a visual without creating or resizing GPU render-model slots (headless-safe).
    void insertVisualData(size_t i, Visual visual);
    // Removes a visual and its matching render model (bounds-checked for headless links).
    void deleteVisual(int i);

    // Appends a collision and its matching render model in lockstep.
    void appendCollision(Collision collision, OwnedModel model = {});
    // Appends a collision without creating or resizing GPU render-model slots (headless-safe).
    void appendCollisionData(Collision collision);
    // Inserts a collision and its matching render model at index i (bounds-checked) in lockstep.
    void insertCollision(size_t i, Collision collision, OwnedModel model = {});
    // Inserts a collision without creating or resizing GPU render-model slots (headless-safe).
    void insertCollisionData(size_t i, Collision collision);
    // Removes a collision and its matching render model (bounds-checked for headless links).
    void deleteCollision(int i);

    // Returns a pointer to the i-th visual/collision raw raylib Model when present, else nullptr.
    const Model* visualModel(size_t i) const;
    const Model* collisionModel(size_t i) const;

    Link link;
    JointNodeWeakPtr parent;
    std::vector<JointNodePtr> children;

    std::vector<OwnedModel> visual_models;
    std::vector<OwnedModel> collision_models;

    // Homogeneous transform from the link frame into the world frame.
    // Naming convention: a_T_b maps a point in frame b into frame a.
    Matrix w_T_l;
};

// A joint node linking a parent link to its child link in the editor tree.
struct JointNode : TreeNode {
    JointNode(Joint joint, const LinkNodePtr& parent, LinkNodePtr child);

    Joint joint;
    LinkNodeWeakPtr parent;
    LinkNodePtr child;
    // Angle for revolute/continuous joints or displacement for prismatic joints.
    float q{0.0f};
};

// Reports a URDF validation error or warning.
struct ValidationMessage {
    enum Level { kError, kWarning } level;
    std::string message;
};

// Viewport visibility options for Robot::draw().
struct DrawOptions {
    bool show_visuals = true;
    bool xray_visuals = false;
    bool show_collisions = true;
    // Optional set of links currently in self-collision to highlight in bright red.
    const std::set<const LinkNode*>* colliding_links = nullptr;
};

// Owns the editable URDF tree, shared materials, and generated scene resources.
class Robot {
   public:
    // Creates a robot from its root link and optional global materials.
    explicit Robot(LinkNodePtr root, const std::map<std::string, Material>& materials = {});
    ~Robot();

    // Recomputes world transforms for every link, visual, and collision model.
    void forwardKinematics();
    // Syncs GPU model transforms from existing world link transforms without advancing
    // pose_revision_.
    void syncModelTransforms() const;
    // Returns a monotonic revision incremented on every forwardKinematics() call.
    uint64_t poseRevision() const;

    // Generates all visual and collision models from their URDF geometry.
    void buildGeometry();
    // Generates visual and collision GPU models across subtree_root and all its descendants.
    void buildSubtreeGeometry(const LinkNodePtr& subtree_root,
                              const Shader* shader_override = nullptr);
    // Applies the link's material references to its generated visual models.
    void updateMaterial(const LinkNodePtr& link);
    // Refreshes every link that has a visual referencing material_name.
    void refreshMaterialUsers(const std::string& material_name);
    // Refreshes material and texture bindings across subtree_root and all its descendants.
    void updateSubtreeMaterials(const LinkNodePtr& subtree_root);
    // Recursively clears all visual and collision GPU models rooted at subtree_root.
    static void unloadSubtreeModels(const LinkNodePtr& subtree_root);

    // Writes a human-readable representation of the link/joint hierarchy to stdout.
    void printTree() const;

    // Sets the shader used by generated visual models.
    void setShader(const Shader& shader);
    // Returns true when edits should synchronize render models (GPU enabled or test factory set).
    bool shouldSyncGpu() const;

    using DrawOptions = urdf::DrawOptions;

    // Draws all link visuals and, optionally, collision geometry.
    void draw(const LinkNodePtr& highlighted = nullptr, const LinkNodePtr& selected = nullptr,
              const DrawOptions& options = {}) const;

    // Returns the root link of the editable tree.
    LinkNodePtr getRoot() const;

    // Performs ray-vs-mesh picking against visible visual and/or collision geometry.
    std::optional<HitResult> getLink(const Ray& ray, bool include_collisions = true,
                                     bool include_visuals = true);

    // Computes total robot mass and world-space center of mass across all links with inertial data.
    struct CenterOfMass {
        float total_mass = 0.0F;
        Vector3 position{};
    };
    CenterOfMass computeCenterOfMass() const;

    // Invokes func once for every link in tree traversal order.
    void forEveryLink(const std::function<void(const LinkNodePtr&)>& func) const;
    // Invokes func once for every joint in tree traversal order.
    void forEveryJoint(const std::function<void(const JointNodePtr&)>& func) const;

    // Checks the tree for invalid or suspicious URDF data.
    std::vector<ValidationMessage> validate() const;

    // Returns the global material definitions.
    const std::map<std::string, Material>& getMaterials() const;
    // Returns mutable global material definitions for command implementations.
    std::map<std::string, Material>& getMutableMaterials();

    // Returns the URDF <robot name="..."> attribute.
    const std::string& getName() const;
    // Returns a mutable reference to the URDF <robot name="..."> attribute.
    std::string& getMutableName();
    // Sets the URDF <robot name="..."> attribute.
    void setName(std::string name);

    // Returns raw transmission XML retained for lossless load/save round trips.
    const std::vector<std::string>& getTransmissions() const;
    // Replaces the raw transmission XML retained for export.
    void setTransmissions(std::vector<std::string> transmissions);

    // Returns additional unrecognized top-level <robot> XML elements retained for export.
    const std::vector<std::string>& getExtraXml() const;
    // Replaces the additional top-level <robot> XML elements retained for export.
    void setExtraXml(std::vector<std::string> extra_xml);

    // Returns the directory of the loaded URDF file used to resolve relative/package paths.
    const std::string& getUrdfDir() const;
    // Sets the directory of the loaded URDF file.
    void setUrdfDir(std::string urdf_dir);

    // Loads texture resources for all global materials that reference texture files.
    void loadTextures();
    // Replaces the GPU texture for one material after its texture path changes.
    void reloadTexture(const std::string& material_name);
    // Unloads and removes a cached GPU texture when a material is deleted.
    void unloadTexture(const std::string& material_name);
    // Moves a cached GPU texture entry when a material is renamed.
    void renameTexture(const std::string& old_name, const std::string& new_name);

   private:
    // Loads and caches the texture referenced by one material.
    void loadTextureForMaterial(const std::string& name, const Material& mat);
    // Converts an optional origin to an identity transform when it is absent.
    static Matrix originToMatrix(const std::optional<Origin>& origin);

    LinkNodePtr root_;

    Shader visual_shader_{};

    std::map<std::string, Material> materials_;
    std::map<std::string, Texture2D> loaded_textures_;
    std::string name_{"robot"};
    // Raw XML is retained because the editor does not otherwise model transmissions.
    std::vector<std::string> transmissions_;
    // Other top-level <robot> XML extensions (e.g. <gazebo>, <ros2_control>) retained for export.
    std::vector<std::string> extra_xml_;
    std::string urdf_dir_;
    uint64_t pose_revision_ = 0;
    bool gpu_enabled_ = false;
};

using RobotPtr = std::shared_ptr<Robot>;

// Draws model (solid or wireframe), flipping backface culling for negatively scaled transforms.
void drawModelWithCull(const Model& model, Color tint, bool wires = false);

// Computes the inertia tensor for a uniform-density primitive about its center of mass.
//
// Off-diagonal terms are zero for axis-aligned primitives. Mesh geometry is not supported.
//
// Args:
//   mass: Total mass of the primitive.
//   geometry: Box, cylinder, or sphere geometry to evaluate.
//
// Returns the primitive's inertia tensor, or zeros for unsupported/empty geometry.
Inertia computeInertia(float mass, const Geometry& geometry);

// Mass properties computed from a primitive or closed triangle mesh.
struct ComputedInertial {
    bool valid = false;
    bool has_overlap = false;
    bool overlap_is_approximate = false;
    Vector3 center_of_mass{};
    Inertia inertia{0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F};
    float volume = 0.0F;
};

// Classification of a stored float inertia tensor's physical validity.
enum class InertiaValidity { kValid, kNotPositiveDefinite, kTriangleViolation };

// Checks in double precision whether the stored float inertia tensor is finite, positive definite
// (Sylvester's criterion), and satisfies the principal-moment triangle inequality (scale-relative).
InertiaValidity classifyPhysicalInertia(const Inertia& inertia);

// Returns true iff classifyPhysicalInertia(inertia) == InertiaValidity::kValid.
bool isPhysicalInertia(const Inertia& inertia);

// Computes exact volume, center of mass, and 3x3 inertia tensor (about CoM) for a closed
// triangle mesh using the signed-tetrahedron method. Handles both outward and inward winding
// as well as mirrored (negative) scale.
ComputedInertial computeMeshInertia(float mass, const std::vector<::Mesh>& meshes,
                                    Vector3 scale = {1.0F, 1.0F, 1.0F});

// Computes mass properties for any geometry (Box, Cylinder, Sphere, or Mesh) and transforms
// the resulting center of mass and inertia tensor into the owning link frame via geom_origin.
// When loaded_model is non-null and has meshes, its CPU vertex buffers are used directly;
// otherwise Mesh geometry falls back to LoadMeshesFromFile(mesh->resolved_path).
ComputedInertial computeGeometryInertial(float mass, const Geometry& geometry,
                                         const std::optional<Origin>& geom_origin = std::nullopt,
                                         const Model* loaded_model = nullptr);

// One geometry part for multi-shape inertia combination. When mass_fraction is omitted on all
// parts, total mass is distributed proportionally to each closed solid's volume. When provided,
// every part must have a positive mass_fraction summing to 1.0 (within 1e-3, normalized).
struct InertiaPartSpec {
    const Geometry* geometry = nullptr;
    std::optional<Origin> origin;
    const Model* loaded_model = nullptr;
    std::optional<float> mass_fraction;
};

// Combines one or more non-overlapping geometries into a single link-frame ComputedInertial via
// the parallel-axis theorem (double-precision accumulation).
ComputedInertial computeCombinedInertial(float total_mass,
                                         const std::vector<InertiaPartSpec>& parts);

// Strategy for generating a collision element from an existing visual.
enum class FitCollisionShape { kCopyVisual, kBoundingBox, kBoundingCylinder, kBoundingSphere };

// Builds a Collision fitted to a Visual (exact clone or bounding Box/Cylinder/Sphere).
// Returns std::nullopt if the visual geometry is missing or has no valid vertices.
std::optional<Collision> fitCollisionFromVisual(const Visual& visual, FitCollisionShape shape,
                                                const Model* visual_model = nullptr);

// Aggregate summary statistics for a robot at its current forward-kinematics pose.
struct RobotStats {
    size_t link_count = 0;
    size_t joint_count = 0;
    size_t dof_count = 0;
    float total_mass = 0.0F;
    Vector3 bounds_min{};
    Vector3 bounds_max{};
    Vector3 bounds_size{};
    bool has_bounds = false;
    size_t skipped_geometries = 0;
};

// Axis-aligned bounding box in a geometry's local coordinate frame.
struct LocalBounds {
    bool valid = false;
    Vector3 min_pt{};
    Vector3 max_pt{};
};

// Computes the local axis-aligned bounding box for any URDF primitive or mesh geometry.
LocalBounds computeGeometryLocalBounds(const Geometry& geometry,
                                       const Model* loaded_model = nullptr);

// Validates that resolved_path exists on disk and parses into at least one non-empty CPU mesh.
bool validateCpuMeshFile(const std::string& resolved_path);

// Computes link/joint/DOF counts, total mass, and overall world-space bounding box.
RobotStats computeRobotStats(const Robot& robot);

// Two non-adjacent links whose collision geometries overlap at the current robot pose,
// with the deepest overlapping shape pair's indices, penetration depth (m), unit separation
// normal (pointing from link_a toward link_b), and estimated world contact point (m).
struct SelfCollisionPair {
    LinkNodePtr link_a;
    LinkNodePtr link_b;
    size_t collision_index_a = 0;
    size_t collision_index_b = 0;
    float penetration_depth = 0.0F;
    Vector3 normal{0.0F, 0.0F, 0.0F};
    Vector3 contact_point{0.0F, 0.0F, 0.0F};
};

// Detailed self-collision result including coverage metrics and any skipped collision geometries.
struct SelfCollisionReport {
    std::vector<SelfCollisionPair> pairs;
    std::vector<std::string> skipped_geometries;
    size_t links_with_collision = 0;
    size_t collision_geometries = 0;
    size_t candidate_pairs = 0;
    size_t tested_pairs = 0;
    size_t excluded_adjacent_pairs = 0;
};

// Detects overlapping collision geometries between non-adjacent links and reports skipped shapes.
SelfCollisionReport detectSelfCollisionsDetailed(const Robot& robot);

// Detects overlapping collision geometries between non-adjacent links using OBB/sphere SAT tests.
std::vector<SelfCollisionPair> detectSelfCollisions(const Robot& robot);

// Equivalent uniform-density box representing a link's principal moments of inertia.
struct PrincipalInertiaBox {
    bool valid = false;
    Vector3 dimensions{};
    Matrix rotation{};
};

// Decomposes an inertia tensor into its equivalent uniform-density box and principal axes.
PrincipalInertiaBox computeInertiaBox(float mass, const Inertia& inertia);

// Returns true if geom holds a shape that can be instantiated into a render model (verifying mesh
// files exist without throwing on filesystem errors).
bool canGenerateGeometry(const Geometry& geom);

// Factory signature for generating an OwnedModel from a URDF Geometry value.
using GeometryModelFactory = std::function<OwnedModel(const Geometry&, bool is_visual)>;

// Generates a GPU-backed OwnedModel for geom using the active model factory (or default raylib
// primitive/Assimp builders). Returns an empty OwnedModel when geom cannot be generated.
OwnedModel generateGeometryModel(const Geometry& geom, bool is_visual = true);

// Returns true if a thread-local ScopedGeometryModelFactory override is currently active.
bool hasGeometryModelFactory();

// Returns true if setting joint_name's mimic target to candidate_target would create a mimic cycle.
bool hasMimicCycle(const Robot& robot, const std::string& joint_name,
                   const std::string& candidate_target);

// Overrides the model generator for the current scope (used by headless unit tests without GL)
// and restores the previous factory on destruction.
class ScopedGeometryModelFactory {
   public:
    explicit ScopedGeometryModelFactory(GeometryModelFactory factory);
    ~ScopedGeometryModelFactory();
    ScopedGeometryModelFactory(const ScopedGeometryModelFactory&) = delete;
    ScopedGeometryModelFactory& operator=(const ScopedGeometryModelFactory&) = delete;

   private:
    GeometryModelFactory previous_;
};

// Output of cloning or mirroring a subtree, including source-to-created name mappings.
struct SubtreeCloneResult {
    JointNodePtr joint;
    std::map<std::string, std::string> link_map;
    std::map<std::string, std::string> joint_map;
};

// Clones source and every descendant, returning the new root joint and old->new name mappings.
SubtreeCloneResult cloneSubtreeDetailed(const LinkNodePtr& source, const LinkNodePtr& attach_parent,
                                        const RobotPtr& robot);

// Clones source and every descendant, attaching the clone below attach_parent.
JointNodePtr cloneSubtree(const LinkNodePtr& source, const LinkNodePtr& attach_parent,
                          const RobotPtr& robot);

// Coordinate plane across which a subtree is mirrored (in the attach parent's frame).
enum class MirrorAxis { kX, kY, kZ };

// Configuration for mirrorSubtree().
struct MirrorOptions {
    MirrorAxis axis = MirrorAxis::kY;
    std::string find_str;
    std::string replace_str;
    bool mirror_mesh_scale = true;
};

// Mirrors a URDF origin across the given coordinate plane while preserving right-handedness.
Origin mirrorOrigin(const Origin& origin, MirrorAxis axis);
// Mirrors a joint axis vector (axial vector for revolute/continuous, polar for prismatic).
Vector3 mirrorJointAxis(const Vector3& axis_vec, Joint::Type type, MirrorAxis plane);
// Mirrors an inertia tensor (I' = S * I * S) across the given coordinate plane.
Inertia mirrorInertia(const Inertia& inertia, MirrorAxis axis);
// Suggests a (find, replace) naming pair for a mirrored link/joint based on common conventions.
std::pair<std::string, std::string> suggestMirrorNaming(const std::string& name, MirrorAxis axis);
// Applies find/replace renaming for mirrored nodes, respecting token boundaries for short markers.
std::string applyMirrorName(const std::string& name, const std::string& find_str,
                            const std::string& replace_str);
// Computes the deduplicated mirrored name for orig given the existing name set.
std::string uniqueMirrorName(const std::string& orig, const std::string& find_str,
                             const std::string& replace_str, const std::set<std::string>& existing);
// Deep-clones and mirrors source and every descendant across the given plane, returning the new
// root joint and old->new link and joint name mappings.
SubtreeCloneResult mirrorSubtreeDetailed(const LinkNodePtr& source,
                                         const LinkNodePtr& attach_parent, const RobotPtr& robot,
                                         const MirrorOptions& options = {});
// Deep-clones and mirrors source and every descendant across the given plane, attaching below
// attach_parent. Returns nullptr if source is a root link or inputs are invalid.
JointNodePtr mirrorSubtree(const LinkNodePtr& source, const LinkNodePtr& attach_parent,
                           const RobotPtr& robot, const MirrorOptions& options = {});

// Resolves an absolute, relative, or package:// mesh path from a URDF directory.
std::string resolveFilePath(const std::string& filename, const std::string& urdf_dir);
// Formats an asset path (mesh or texture) for writing into a URDF located in target_dir.
// Preserves empty strings, package:// URIs, and explicit absolute paths verbatim; rebases
// relative paths from their resolved filesystem location (falling back to the resolved absolute
// path when no relative path exists, such as across Windows drive letters).
std::string formatAssetPathForDir(const std::string& original, const std::string& resolved,
                                  const std::string& urdf_dir, const std::string& target_dir);

// Holds either a parsed value or a descriptive error message.
template <typename T>
struct ParseResult {
    std::optional<T> value;
    std::string error;

    // Returns true when parsing succeeded and value is populated.
    bool ok() const { return value.has_value(); }
    // Contextual boolean conversion equivalent to ok().
    explicit operator bool() const { return ok(); }
};

// Parses a URDF file into an editable robot tree and shared materials.
ParseResult<RobotPtr> buildRobot(const char* urdf_file);
// Parses URDF XML from memory into an editable robot tree and shared materials.
ParseResult<RobotPtr> buildRobotFromString(const std::string& xml,
                                           const std::string& urdf_dir = "");

// Serializes a robot to a URDF XML string, rebasing relative asset paths for target_dir
// (defaults to robot.getUrdfDir() when target_dir is empty).
std::string exportRobotToString(const Robot& robot, const std::string& target_dir = "");

// Serializes a robot to a URDF file atomically.
// When allow_replace is false, fails without modifying an existing destination and sets
// *already_exists_out = true if provided.
bool exportRobot(const Robot& robot, const std::string& out_filename, bool allow_replace = true,
                 bool* already_exists_out = nullptr);

}  // namespace urdf
