#include <import_mesh.h>
#include <raylib.h>
#include <raymath.h>
#include <rlgl.h>
#include <robot.h>

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <deque>
#include <filesystem>
#include <functional>
#include <loguru.hpp>
#include <map>
#include <set>
#include <type_traits>
#include <utility>

#include "urdf_parse_utils.h"

namespace urdf {
using std::string;

// Default side length, radius, and height (meters) for default-constructed primitives.
constexpr float kDefaultGeometrySize = 1.0F;
// Radial and ring tessellation count used when generating cylinder and sphere meshes.
constexpr int kMeshSubdivisions = 32;

// Multiplies matrices in standard mathematical order (left * right).
static inline Matrix MatMul(const Matrix& left, const Matrix& right) {
    // raylib's MatrixMultiply arguments are reversed relative to the
    // mathematical expression: MatrixMultiply(a, b) computes b * a.
    return MatrixMultiply(right, left);
}

// Returns the local scale transform for a Mesh geometry, or identity for primitives.
static Matrix geometryLocalTransform(const Geometry& geometry) {
    const auto* mesh = geometry.as<Mesh>();
    if (!mesh) return MatrixIdentity();

    return MatrixScale(mesh->scale.x, mesh->scale.y, mesh->scale.z);
}

Origin::Origin() : xyz{}, rpy{} {}

Origin::Origin(const char* xyz_s, const char* rpy_s) {
    xyz.x = xyz.y = xyz.z = 0.0F;
    rpy.x = rpy.y = rpy.z = 0.0F;

    if (xyz_s && std::strlen(xyz_s) > 0 && !tryParseVec3(xyz_s, xyz)) {
        LOG_F(WARNING, "Invalid origin xyz: '%s'", xyz_s);
    }

    if (rpy_s && std::strlen(rpy_s) > 0 && !tryParseVec3(rpy_s, rpy)) {
        LOG_F(WARNING, "Invalid origin rpy: '%s'", rpy_s);
    }
}

Origin::Origin(const Vector3& xyz_in, const Vector3& rpy_in) : xyz(xyz_in), rpy(rpy_in) {}

Matrix Origin::toMatrix() const {
    Matrix rot_mat{MatrixRotateZYX(rpy)};
    Matrix pos_mat{MatrixTranslate(xyz.x, xyz.y, xyz.z)};
    return MatrixMultiply(rot_mat, pos_mat);
}

Box::Box() { size.x = size.y = size.z = kDefaultGeometrySize; }

Box::Box(const char* _size) {
    size.x = size.y = size.z = kDefaultGeometrySize;
    if (!_size || !tryParseVec3(_size, size)) {
        LOG_F(WARNING, "Invalid box size: '%s'", _size ? _size : "(null)");
    }
}

Box::Box(const Vector3& size_in) : size(size_in) {}

Cylinder::Cylinder() { radius = length = kDefaultGeometrySize; }

Cylinder::Cylinder(const char* _radius, const char* _length) {
    radius = length = 0.0F;
    if (_radius && !tryParseFloat(_radius, radius)) {
        LOG_F(WARNING, "Invalid cylinder radius: '%s'", _radius);
    }
    if (_length && !tryParseFloat(_length, length)) {
        LOG_F(WARNING, "Invalid cylinder length: '%s'", _length);
    }
}

Cylinder::Cylinder(float radius_in, float length_in) : radius(radius_in), length(length_in) {}

Sphere::Sphere() { radius = kDefaultGeometrySize; }

Sphere::Sphere(const char* _radius) {
    radius = kDefaultGeometrySize;
    if (!_radius || !tryParseFloat(_radius, radius)) {
        LOG_F(WARNING, "Invalid sphere radius: '%s'", _radius ? _radius : "(null)");
    }
}

Sphere::Sphere(float _radius) : radius(_radius) {}

Mesh::Mesh(const char* filename_in, const std::string& resolved_path_in, const Vector3& scale_in)
    : filename(filename_in ? filename_in : ""),
      resolved_path(resolved_path_in.empty() ? (filename_in ? filename_in : "") : resolved_path_in),
      scale(scale_in) {}

Inertia::Inertia(float ixx_in, float iyy_in, float izz_in, float ixy_in, float ixz_in, float iyz_in)
    : ixx(ixx_in), iyy(iyy_in), izz(izz_in), ixy(ixy_in), ixz(ixz_in), iyz(iyz_in) {}

Inertial::Inertial(const char* xyz_in, const char* rpy_in, float mass_in, float ixx_in,
                   float iyy_in, float izz_in, float ixy_in, float ixz_in, float iyz_in)
    : origin(xyz_in, rpy_in),
      mass(mass_in),
      inertia(ixx_in, iyy_in, izz_in, ixy_in, ixz_in, iyz_in) {}

Axis::Axis() : xyz{1.0F, 0.0F, 0.0F} {}

Axis::Axis(const Vector3& _xyz) : xyz(_xyz) {}

Axis::Axis(const char* s_xyz) : xyz{1.0F, 0.0F, 0.0F} {
    if (!s_xyz || !tryParseVec3(s_xyz, xyz)) {
        LOG_F(WARNING, "Invalid axis xyz: '%s'", s_xyz ? s_xyz : "(null)");
    }
}

Dynamics::Dynamics() : damping(0.0F), friction(0.0F) {}

Dynamics::Dynamics(float _damping, float _friction) : damping(_damping), friction(_friction) {}

Limit::Limit(float _lower, float _upper, float _effort, float _velocity)
    : lower(_lower), upper(_upper), effort(_effort), velocity(_velocity) {}

Link::Link(string name_in) : name(std::move(name_in)) {}

Joint::Joint(const char* _name, const char* _parent, const char* _child, const char* _type)
    : name(_name ? _name : ""), parent(_parent ? _parent : ""), child(_child ? _child : "") {
    std::string stype(_type ? _type : "");
    if (stype == "revolute") {
        type = kRevolute;
    } else if (stype == "continuous") {
        type = kContinuous;
    } else if (stype == "prismatic") {
        type = kPrismatic;
    } else if (stype == "fixed") {
        type = kFixed;
    } else if (stype == "floating") {
        type = kFloating;
    } else if (stype == "planar") {
        type = kPlanar;
    } else {
        LOG_F(WARNING, "Unknown joint type: %s", _type);
        type = kFixed;
    }
}

LinkNode::LinkNode() : link("New link"), w_T_l(MatrixIdentity()) {}

LinkNode::LinkNode(Link link_in, const JointNodePtr& parent_joint)
    : link(std::move(link_in)), parent(parent_joint), w_T_l(MatrixIdentity()) {}

void LinkNode::appendVisual(Visual visual, OwnedModel model) {
    if (visual_models.size() != link.visual.size()) {
        visual_models.resize(link.visual.size());
    }
    link.visual.push_back(std::move(visual));
    visual_models.push_back(std::move(model));
}

void LinkNode::appendVisualData(Visual visual) { link.visual.push_back(std::move(visual)); }

void LinkNode::insertVisual(size_t i, Visual visual, OwnedModel model) {
    if (i > link.visual.size()) return;
    if (visual_models.size() != link.visual.size()) {
        visual_models.resize(link.visual.size());
    }
    link.visual.insert(link.visual.begin() + static_cast<std::ptrdiff_t>(i), std::move(visual));
    visual_models.insert(visual_models.begin() + static_cast<std::ptrdiff_t>(i), std::move(model));
}

void LinkNode::insertVisualData(size_t i, Visual visual) {
    if (i > link.visual.size()) return;
    link.visual.insert(link.visual.begin() + static_cast<std::ptrdiff_t>(i), std::move(visual));
}

void LinkNode::deleteVisual(int i) {
    if (i < 0) return;
    const auto idx = static_cast<size_t>(i);
    if (idx < link.visual.size()) {
        link.visual.erase(link.visual.begin() + i);
    }
    if (idx < visual_models.size()) {
        visual_models.erase(visual_models.begin() + i);
    }
}

void LinkNode::appendCollision(Collision collision, OwnedModel model) {
    if (collision_models.size() != link.collision.size()) {
        collision_models.resize(link.collision.size());
    }
    link.collision.push_back(std::move(collision));
    collision_models.push_back(std::move(model));
}

void LinkNode::appendCollisionData(Collision collision) {
    link.collision.push_back(std::move(collision));
}

void LinkNode::insertCollision(size_t i, Collision collision, OwnedModel model) {
    if (i > link.collision.size()) return;
    if (collision_models.size() != link.collision.size()) {
        collision_models.resize(link.collision.size());
    }
    link.collision.insert(link.collision.begin() + static_cast<std::ptrdiff_t>(i),
                          std::move(collision));
    collision_models.insert(collision_models.begin() + static_cast<std::ptrdiff_t>(i),
                            std::move(model));
}

void LinkNode::insertCollisionData(size_t i, Collision collision) {
    if (i > link.collision.size()) return;
    link.collision.insert(link.collision.begin() + static_cast<std::ptrdiff_t>(i),
                          std::move(collision));
}

void LinkNode::deleteCollision(int i) {
    if (i < 0) return;
    const auto idx = static_cast<size_t>(i);
    if (idx < link.collision.size()) {
        link.collision.erase(link.collision.begin() + i);
    }
    if (idx < collision_models.size()) {
        collision_models.erase(collision_models.begin() + i);
    }
}

const Model* LinkNode::visualModel(size_t i) const {
    return i < visual_models.size() ? &visual_models[i].raw() : nullptr;
}

const Model* LinkNode::collisionModel(size_t i) const {
    return i < collision_models.size() ? &collision_models[i].raw() : nullptr;
}

JointNode::JointNode(Joint joint_in, const LinkNodePtr& parent_in, LinkNodePtr child_in)
    : joint(std::move(joint_in)), parent(parent_in), child(std::move(child_in)) {}

Origin* OriginRef::resolve(const LinkNodePtr& link) const {
    if (!link) return nullptr;
    switch (kind) {
        case Kind::kInertial: {
            auto& inertial = link->link.inertial;
            return inertial ? &inertial->origin : nullptr;
        }
        case Kind::kVisual: {
            if (index >= link->link.visual.size()) return nullptr;
            auto& origin = link->link.visual[index].origin;
            return origin ? &*origin : nullptr;
        }
        case Kind::kCollision: {
            if (index >= link->link.collision.size()) return nullptr;
            auto& origin = link->link.collision[index].origin;
            return origin ? &*origin : nullptr;
        }
        case Kind::kNone:
            return nullptr;
    }
    return nullptr;
}

std::optional<Origin>* OriginRef::resolveOptional(const LinkNodePtr& link) const {
    if (!link) return nullptr;
    switch (kind) {
        case Kind::kVisual:
            return index < link->link.visual.size() ? &link->link.visual[index].origin : nullptr;
        case Kind::kCollision:
            return index < link->link.collision.size() ? &link->link.collision[index].origin
                                                       : nullptr;
        case Kind::kNone:
        case Kind::kInertial:
            return nullptr;
    }
    return nullptr;
}

Robot::Robot(LinkNodePtr root, const std::map<std::string, Material>& materials)
    : root_(std::move(root)), materials_(materials) {}

Robot::~Robot() {
    unloadSubtreeModels(root_);

    for (auto& [name, tex] : loaded_textures_) {
        UnloadTexture(tex);
    }
}

void Robot::unloadSubtreeModels(const LinkNodePtr& subtree_root) {
    if (!subtree_root) return;
    subtree_root->visual_models.clear();
    subtree_root->collision_models.clear();
    for (const auto& j : subtree_root->children) {
        if (j && j->child) {
            unloadSubtreeModels(j->child);
        }
    }
}

uint64_t Robot::poseRevision() const { return pose_revision_; }

// Recursively computes forward kinematics from root_ and increments pose_revision_.
//
// For each child joint, w_T_child = w_T_parent * p_T_joint * j_T_child,
// where p_T_joint is the joint origin and j_T_child is the joint motion.
// Visual and collision origins are then composed in the child-link frame.
namespace {

// Recomputes world-space transforms for all visual and collision render models on node.
void updateLinkModelTransforms(const LinkNodePtr& node) {
    for (size_t i = 0; i < node->visual_models.size() && i < node->link.visual.size(); ++i) {
        const auto& origin = node->link.visual[i].origin;
        const Matrix l_t_v = origin ? origin->toMatrix() : MatrixIdentity();
        const Matrix v_t_geometry = geometryLocalTransform(node->link.visual[i].geometry);
        node->visual_models[i]->transform = MatMul(node->w_T_l, MatMul(l_t_v, v_t_geometry));
    }
    for (size_t i = 0; i < node->collision_models.size() && i < node->link.collision.size(); ++i) {
        const auto& origin = node->link.collision[i].origin;
        const Matrix l_t_col = origin ? origin->toMatrix() : MatrixIdentity();
        const Matrix col_t_geometry = geometryLocalTransform(node->link.collision[i].geometry);
        node->collision_models[i]->transform = MatMul(node->w_T_l, MatMul(l_t_col, col_t_geometry));
    }
}

}  // namespace

void Robot::forwardKinematics() {
    if (!root_) return;

    std::map<std::string, JointNodePtr> joints_by_name;
    {
        std::deque<LinkNodePtr> deq{root_};
        while (!deq.empty()) {
            auto cur = deq.front();
            deq.pop_front();
            for (const auto& jn : cur->children) {
                if (!jn) continue;
                joints_by_name[jn->joint.name] = jn;
                if (jn->child) deq.push_back(jn->child);
            }
        }
    }

    // Resolve effective joint positions, evaluating chained <mimic> relations safely.
    // Returns {effective_q, is_cyclic}; cyclic chains do not overwrite jn->q to avoid drift.
    std::function<std::pair<float, bool>(const JointNodePtr&, std::set<const JointNode*>&)>
        resolve_q = [&](const JointNodePtr& jn,
                        std::set<const JointNode*>& visiting) -> std::pair<float, bool> {
        if (!jn->joint.isMimic()) {
            return {jn->q, false};
        }
        auto it = joints_by_name.find(jn->joint.mimic->joint);
        if (it == joints_by_name.end()) {
            return {jn->q, false};
        }
        if (!visiting.insert(jn.get()).second) {
            return {jn->q, true};
        }
        auto [target_q, cyclic] = resolve_q(it->second, visiting);
        visiting.erase(jn.get());
        if (cyclic) {
            return {jn->q, true};
        }
        const double eff =
            static_cast<double>(jn->joint.mimic->multiplier) * static_cast<double>(target_q) +
            static_cast<double>(jn->joint.mimic->offset);
        if (!std::isfinite(eff) || std::abs(eff) > static_cast<double>(FLT_MAX)) {
            return {jn->q, true};
        }
        return {static_cast<float>(eff), false};
    };

    updateLinkModelTransforms(root_);

    std::function<void(LinkNodePtr&)> recursion = [&](LinkNodePtr& node) {
        const Matrix& w_t_p = node->w_T_l;

        for (auto& joint_node : node->children) {
            const Matrix p_t_j = originToMatrix(joint_node->joint.origin);
            Matrix j_t_c = MatrixIdentity();
            if (joint_node->joint.isArticulated()) {
                std::set<const JointNode*> visiting;
                const auto [q_eff, cyclic] = resolve_q(joint_node, visiting);
                if (!cyclic && joint_node->joint.isMimic() &&
                    joints_by_name.count(joint_node->joint.mimic->joint) > 0) {
                    joint_node->q = q_eff;
                }

                // URDF spec default joint axis is (1, 0, 0).
                Vector3 ax =
                    joint_node->joint.axis ? joint_node->joint.axis->xyz : Vector3{1, 0, 0};
                const float ax_len = Vector3Length(ax);
                if (ax_len > 1e-6f) {
                    const Vector3 unit_ax = Vector3Scale(ax, 1.0f / ax_len);
                    if (joint_node->joint.type == Joint::kPrismatic) {
                        Vector3 d = Vector3Scale(unit_ax, q_eff);
                        j_t_c = MatrixTranslate(d.x, d.y, d.z);
                    } else {
                        j_t_c = MatrixRotate(unit_ax, q_eff);
                    }
                }
            }
            const Matrix w_t_c = MatMul(w_t_p, MatMul(p_t_j, j_t_c));
            joint_node->child->w_T_l = w_t_c;
            // Model transforms include their origin in the link frame and, for
            // meshes, the local scale specified by the URDF geometry.
            updateLinkModelTransforms(joint_node->child);

            recursion(joint_node->child);
        }
    };

    recursion(root_);
    ++pose_revision_;
}

void Robot::syncModelTransforms() const {
    if (!root_) return;
    forEveryLink(updateLinkModelTransforms);
}

Matrix Robot::originToMatrix(const std::optional<Origin>& origin) {
    return origin ? origin->toMatrix() : MatrixIdentity();
}

namespace {

// Thread-local factory override used by ScopedGeometryModelFactory in headless tests.
thread_local GeometryModelFactory g_geometry_model_factory;

}  // namespace

bool hasGeometryModelFactory() { return static_cast<bool>(g_geometry_model_factory); }

bool hasMimicCycle(const Robot& robot, const std::string& joint_name,
                   const std::string& candidate_target) {
    if (joint_name.empty() || candidate_target.empty()) return false;
    if (joint_name == candidate_target) return true;

    std::map<std::string, std::string> mimic_targets;
    robot.forEveryJoint([&](const JointNodePtr& jn) {
        if (jn->joint.isMimic()) {
            mimic_targets[jn->joint.name] = jn->joint.mimic->joint;
        }
    });
    mimic_targets[joint_name] = candidate_target;

    std::set<std::string> visited{joint_name};
    std::string cur = candidate_target;
    while (!cur.empty()) {
        if (!visited.insert(cur).second) return true;
        auto it = mimic_targets.find(cur);
        if (it == mimic_targets.end()) break;
        cur = it->second;
    }
    return false;
}

ScopedGeometryModelFactory::ScopedGeometryModelFactory(GeometryModelFactory factory)
    : previous_(std::move(g_geometry_model_factory)) {
    g_geometry_model_factory = std::move(factory);
}

ScopedGeometryModelFactory::~ScopedGeometryModelFactory() {
    g_geometry_model_factory = std::move(previous_);
}

bool canGenerateGeometry(const Geometry& geom) {
    if (!geom.hasShape()) return false;
    if (const auto* mesh = geom.as<Mesh>()) {
        std::error_code ec;
        return !mesh->resolved_path.empty() &&
               std::filesystem::is_regular_file(mesh->resolved_path, ec);
    }
    return true;
}

OwnedModel generateGeometryModel(const Geometry& geom, bool is_visual) {
    if (!canGenerateGeometry(geom)) return OwnedModel{};
    if (g_geometry_model_factory) {
        return g_geometry_model_factory(geom, is_visual);
    }
    return std::visit(
        [is_visual]([[maybe_unused]] const auto& shape) -> OwnedModel {
            using T = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<T, Box>) {
                return OwnedModel(
                    LoadModelFromMesh(GenMeshCube(shape.size.x, shape.size.y, shape.size.z)));
            } else if constexpr (std::is_same_v<T, Cylinder>) {
                return OwnedModel(LoadModelFromMesh(
                    GenMeshCenteredCylinder(shape.radius, shape.length, kMeshSubdivisions)));
            } else if constexpr (std::is_same_v<T, Sphere>) {
                return OwnedModel(LoadModelFromMesh(
                    GenMeshSphere(shape.radius, kMeshSubdivisions, kMeshSubdivisions)));
            } else if constexpr (std::is_same_v<T, Mesh>) {
                OwnedModel model = LoadModelFromFile(shape.resolved_path, is_visual);
                model->transform = MatrixMultiply(
                    MatrixScale(shape.scale.x, shape.scale.y, shape.scale.z), model->transform);
                return model;
            } else {
                return OwnedModel{};
            }
        },
        geom.shape);
}

void Robot::buildSubtreeGeometry(const LinkNodePtr& subtree_root, const Shader* shader_override) {
    if (!subtree_root) return;
    const Shader& active_shader = shader_override ? *shader_override : visual_shader_;

    std::deque<LinkNodePtr> deq{subtree_root};
    while (!deq.empty()) {
        auto link = deq.front();
        deq.pop_front();

        // Replace any previously built models so buildSubtreeGeometry() is idempotent.
        link->visual_models.clear();
        link->collision_models.clear();

        // Visuals use the common shader and any referenced material.
        for (size_t i = 0; i < link->link.visual.size(); ++i) {
            const Geometry& geom = link->link.visual[i].geometry;
            if (!geom.hasShape()) {
                LOG_F(WARNING, "Link '%s': visual %zu has empty geometry", link->link.name.c_str(),
                      i);
                link->visual_models.emplace_back();
                continue;
            }
            OwnedModel model = generateGeometryModel(geom, /*is_visual=*/true);
            if (model->materials != nullptr) {
                for (int m = 0; m < model->materialCount; ++m) {
                    model->materials[m].shader = active_shader;
                }
            }
            link->visual_models.push_back(std::move(model));
        }
        updateMaterial(link);

        // Collision models deliberately keep raylib's default material (geometry-only load).
        for (size_t i = 0; i < link->link.collision.size(); ++i) {
            const Geometry& geom = link->link.collision[i].geometry;
            if (!geom.hasShape()) {
                LOG_F(WARNING, "Link '%s': collision %zu has empty geometry",
                      link->link.name.c_str(), i);
                link->collision_models.emplace_back();
                continue;
            }
            link->collision_models.push_back(generateGeometryModel(geom, /*is_visual=*/false));
        }

        for (const auto& j : link->children) {
            if (j && j->child) deq.push_back(j->child);
        }
    }
}

void Robot::buildGeometry() {
    gpu_enabled_ = true;
    loadTextures();
    buildSubtreeGeometry(root_);
}

void Robot::loadTextures() {
    if (!gpu_enabled_) return;
    for (const auto& [name, mat] : materials_) {
        loadTextureForMaterial(name, mat);
    }
}

void Robot::unloadTexture(const std::string& material_name) {
    auto it = loaded_textures_.find(material_name);
    if (it != loaded_textures_.end()) {
        UnloadTexture(it->second);
        loaded_textures_.erase(it);
    }
}

void Robot::reloadTexture(const std::string& material_name) {
    unloadTexture(material_name);

    auto mat_it = materials_.find(material_name);
    if (mat_it != materials_.end()) {
        const auto& tex_file = mat_it->second.texture_file;
        if (tex_file && !tex_file->empty()) {
            // Preserve an existing resolved path so Save As + Undo/Redo never re-resolves an
            // asset against a different directory.
            auto& resolved_tex = mat_it->second.resolved_texture_file;
            if (!resolved_tex || resolved_tex->empty()) {
                resolved_tex = resolveFilePath(*tex_file, urdf_dir_);
            }
        } else {
            mat_it->second.resolved_texture_file = std::nullopt;
        }
        loadTextureForMaterial(material_name, mat_it->second);
    }
}

void Robot::renameTexture(const std::string& old_name, const std::string& new_name) {
    if (old_name == new_name) return;
    auto it = loaded_textures_.find(old_name);
    if (it == loaded_textures_.end()) return;

    auto dst = loaded_textures_.find(new_name);
    if (dst != loaded_textures_.end()) {
        UnloadTexture(dst->second);
        loaded_textures_.erase(dst);
    }

    Texture2D tex = it->second;
    loaded_textures_.erase(it);
    loaded_textures_[new_name] = tex;
}

void Robot::loadTextureForMaterial(const std::string& name, const Material& mat) {
    if (!gpu_enabled_) return;
    unloadTexture(name);
    if (!mat.texture_file || mat.texture_file->empty()) return;

    const std::string path = (mat.resolved_texture_file && !mat.resolved_texture_file->empty())
                                 ? *mat.resolved_texture_file
                                 : resolveFilePath(*mat.texture_file, urdf_dir_);

    std::error_code ec;
    if (!std::filesystem::is_regular_file(path, ec)) {
        LOG_F(WARNING, "Texture file not found for material '%s': %s", name.c_str(), path.c_str());
        return;
    }

    loaded_textures_[name] = LoadTexture(path.c_str());
}

namespace {

// Applies color and texture to the diffuse map of every material slot on model.
void applyDiffuseToModel(Model& model, Color color, Texture2D texture) {
    for (int m = 0; m < model.materialCount; ++m) {
        if (model.materials[m].maps == nullptr) continue;
        model.materials[m].maps[MATERIAL_MAP_DIFFUSE].color = color;
        model.materials[m].maps[MATERIAL_MAP_DIFFUSE].texture = texture;
    }
}

// Restores previously snapshotted per-material diffuse maps onto model.
void restoreDiffuseMaps(Model& model, const std::vector<MaterialMap>& saved) {
    const size_t count = std::min(static_cast<size_t>(model.materialCount), saved.size());
    for (size_t m = 0; m < count; ++m) {
        if (model.materials[m].maps != nullptr) {
            model.materials[m].maps[MATERIAL_MAP_DIFFUSE] = saved[m];
        }
    }
}

}  // namespace

void Robot::refreshMaterialUsers(const std::string& material_name) {
    if (material_name.empty()) return;
    forEveryLink([&](const LinkNodePtr& link) {
        for (const auto& vis : link->link.visual) {
            if (vis.material_name && *vis.material_name == material_name) {
                updateMaterial(link);
                break;
            }
        }
    });
}

void Robot::updateSubtreeMaterials(const LinkNodePtr& subtree_root) {
    if (!subtree_root) return;
    updateMaterial(subtree_root);
    for (const auto& j : subtree_root->children) {
        if (j && j->child) {
            updateSubtreeMaterials(j->child);
        }
    }
}

void Robot::updateMaterial(const LinkNodePtr& link) {
    if (!link || link->visual_models.empty()) return;
    const Vector4 default_grey{0.5F, 0.5F, 0.5F, 1.0F};
    const Texture2D default_texture = {rlGetTextureIdDefault(), 1, 1, 1,
                                       PIXELFORMAT_UNCOMPRESSED_R8G8B8A8};

    for (size_t i = 0; i < link->link.visual.size(); ++i) {
        if (i >= link->visual_models.size()) break;
        OwnedModel& vm = link->visual_models[i];
        if (vm->materialCount <= 0 || vm->materials == nullptr) {
            continue;
        }

        const auto& mat_name = link->link.visual[i].material_name;
        const auto mat_it = mat_name ? materials_.find(*mat_name) : materials_.end();
        if (mat_name && mat_it != materials_.end()) {
            Vector4 color = default_grey;
            Texture2D texture = default_texture;

            if (const auto& rgba = mat_it->second.rgba) {
                color = *rgba;
            }

            if (const auto& tex_file = mat_it->second.texture_file;
                tex_file && !tex_file->empty()) {
                auto tex_it = loaded_textures_.find(*mat_name);
                if (tex_it != loaded_textures_.end()) {
                    texture = tex_it->second;
                }
            }

            applyDiffuseToModel(vm.raw(), ColorFromNormalized(color), texture);
        } else if (vm.hasEmbeddedMaterials()) {
            // Mesh carries its own embedded colors/textures (e.g. .dae/.obj): restore them.
            restoreDiffuseMaps(vm.raw(), vm.embedded_diffuse_maps);
        } else {
            applyDiffuseToModel(vm.raw(), ColorFromNormalized(default_grey), default_texture);
        }
    }
}

void drawModelWithCull(const Model& model, Color tint, bool wires) {
    if (model.meshCount <= 0) return;
    const bool flipped = MatrixDeterminant(model.transform) < 0.0F;
    if (flipped) {
        rlDrawRenderBatchActive();
        rlSetCullFace(RL_CULL_FACE_FRONT);
    }
    if (wires) {
        DrawModelWires(model, Vector3Zero(), 1.0F, tint);
    } else {
        DrawModel(model, Vector3Zero(), 1.0F, tint);
    }
    if (flipped) {
        rlDrawRenderBatchActive();
        rlSetCullFace(RL_CULL_FACE_BACK);
    }
}

void Robot::draw(const LinkNodePtr& highlighted, const LinkNodePtr& selected,
                 const DrawOptions& options) const {
    const bool effective_xray = options.show_visuals && options.xray_visuals;

    if (options.show_visuals) {
        // Porter-Duff SRC_OVER alpha keeps opaque GUI FBOs at alpha=1.0 (no double-blending in
        // rlImGuiImageRect) while giving translucent materials and X-ray exact straight-alpha
        // accumulation over transparent offscreen backgrounds.
        rlDrawRenderBatchActive();
        if (effective_xray) {
            rlDisableDepthMask();
        }
        rlSetBlendFactorsSeparate(RL_SRC_ALPHA, RL_ONE_MINUS_SRC_ALPHA, RL_ONE,
                                  RL_ONE_MINUS_SRC_ALPHA, RL_FUNC_ADD, RL_FUNC_ADD);
        BeginBlendMode(BLEND_CUSTOM_SEPARATE);
        auto draw_visuals = [&](const LinkNodePtr& link) {
            const bool is_hovered = highlighted.get() == link.get();
            const Color tint =
                effective_xray ? (is_hovered ? Color{255, 90, 90, 120} : Color{255, 255, 255, 85})
                               : (is_hovered ? RED : WHITE);
            for (const OwnedModel& vm : link->visual_models) {
                drawModelWithCull(vm.raw(), tint, false);
            }
        };
        forEveryLink(draw_visuals);
        EndBlendMode();
        rlDrawRenderBatchActive();
        if (effective_xray) {
            rlEnableDepthMask();
        }
    }

    const bool has_colliding =
        options.colliding_links != nullptr && !options.colliding_links->empty();
    if (options.show_collisions || has_colliding) {
        auto draw_collisions = [&](const LinkNodePtr& link) {
            const bool is_colliding =
                has_colliding && options.colliding_links->count(link.get()) > 0;
            if (!options.show_collisions && !is_colliding) return;
            const bool is_selected = selected.get() == link.get();
            const bool is_hovered = highlighted.get() == link.get();
            Color col_color = effective_xray ? SKYBLUE : GRAY;
            if (is_colliding) {
                col_color = Color{255, 40, 80, 255};
            } else if (is_selected) {
                col_color = GREEN;
            } else if (is_hovered && !options.show_visuals) {
                col_color = RED;
            }
            for (const OwnedModel& model : link->collision_models) {
                drawModelWithCull(model.raw(), col_color, true);
            }
        };
        forEveryLink(draw_collisions);
    }
}

void Robot::setShader(const Shader& sh) {
    visual_shader_ = sh;
    if (sh.id != 0) {
        gpu_enabled_ = true;
    }

    auto func = [&](const LinkNodePtr& link) {
        for (OwnedModel& vm : link->visual_models) {
            if (::Material* mat = vm->materials) {
                for (int m = 0; m < vm->materialCount; ++m) {
                    mat[m].shader = visual_shader_;
                }
            }
        }
    };

    forEveryLink(func);
}

bool Robot::shouldSyncGpu() const { return gpu_enabled_ || hasGeometryModelFactory(); }

void Robot::printTree() const {
    auto func = [](const LinkNodePtr& link) { LOG_F(INFO, "%s", link->link.name.c_str()); };
    forEveryLink(func);
}

LinkNodePtr Robot::getRoot() const { return root_; }

std::optional<HitResult> Robot::getLink(const Ray& ray, bool include_collisions,
                                        bool include_visuals) {
    if (!include_collisions && !include_visuals) return std::nullopt;
    float closest = FLT_MAX;
    std::optional<HitResult> result;

    auto testModels = [&](const LinkNodePtr& link, const std::vector<OwnedModel>& models,
                          HitResult::Type type) {
        for (int i = 0; i < static_cast<int>(models.size()); ++i) {
            const Model& model = models[static_cast<size_t>(i)].raw();
            for (int m = 0; m < model.meshCount; ++m) {
                const RayCollision rc = GetRayCollisionMesh(ray, model.meshes[m], model.transform);
                if (rc.hit && rc.distance < closest) {
                    closest = rc.distance;
                    result = {link, type, i};
                }
            }
        }
    };

    forEveryLink([&](const LinkNodePtr& link) {
        if (include_visuals) testModels(link, link->visual_models, HitResult::kVisual);
        if (include_collisions) testModels(link, link->collision_models, HitResult::kCollision);
    });

    return result;
}

Robot::CenterOfMass Robot::computeCenterOfMass() const {
    CenterOfMass result;
    double sum_m = 0.0;
    double wx = 0.0;
    double wy = 0.0;
    double wz = 0.0;

    forEveryLink([&](const LinkNodePtr& link) {
        if (!link->link.inertial) return;
        const float mass = link->link.inertial->mass;
        if (!(mass > 0.0F) || !std::isfinite(mass)) return;
        const Matrix w_t_c = MatrixMultiply(link->link.inertial->origin.toMatrix(), link->w_T_l);
        const Vector3 pos = PosFromMatrix(w_t_c);
        if (!std::isfinite(pos.x) || !std::isfinite(pos.y) || !std::isfinite(pos.z)) return;
        const double m = static_cast<double>(mass);
        sum_m += m;
        wx += m * static_cast<double>(pos.x);
        wy += m * static_cast<double>(pos.y);
        wz += m * static_cast<double>(pos.z);
    });

    if (sum_m > 0.0 && std::isfinite(sum_m)) {
        const float cx = static_cast<float>(wx / sum_m);
        const float cy = static_cast<float>(wy / sum_m);
        const float cz = static_cast<float>(wz / sum_m);
        if (std::isfinite(cx) && std::isfinite(cy) && std::isfinite(cz)) {
            result.total_mass = static_cast<float>(sum_m);
            result.position = {cx, cy, cz};
        }
    }
    return result;
}

const std::map<std::string, Material>& Robot::getMaterials() const { return materials_; }

std::map<std::string, Material>& Robot::getMutableMaterials() { return materials_; }

const std::string& Robot::getName() const { return name_; }

std::string& Robot::getMutableName() { return name_; }

void Robot::setName(std::string name) { name_ = std::move(name); }

const std::vector<std::string>& Robot::getTransmissions() const { return transmissions_; }

void Robot::setTransmissions(std::vector<std::string> transmissions) {
    transmissions_ = std::move(transmissions);
}

const std::vector<std::string>& Robot::getExtraXml() const { return extra_xml_; }

void Robot::setExtraXml(std::vector<std::string> extra_xml) { extra_xml_ = std::move(extra_xml); }

const std::string& Robot::getUrdfDir() const { return urdf_dir_; }

void Robot::setUrdfDir(std::string urdf_dir) { urdf_dir_ = std::move(urdf_dir); }

void Robot::forEveryLink(const std::function<void(const LinkNodePtr&)>& func) const {
    std::deque<LinkNodePtr> deq{root_};

    while (!deq.empty()) {
        auto current_link = deq.front();
        deq.pop_front();

        func(current_link);

        for (const auto& joint : current_link->children) {
            deq.push_back(joint->child);
        }
    }
}

void Robot::forEveryJoint(const std::function<void(const JointNodePtr&)>& func) const {
    std::deque<LinkNodePtr> deq{root_};

    while (!deq.empty()) {
        auto current_link = deq.front();
        deq.pop_front();

        for (const auto& joint : current_link->children) {
            func(joint);
            deq.push_back(joint->child);
        }
    }
}

}  // namespace urdf
