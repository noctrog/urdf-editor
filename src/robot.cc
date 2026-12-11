#include <external/par_shapes.h>
#include <import_mesh.h>
#include <raylib.h>
#include <raymath.h>
#include <rlgl.h>
#include <robot.h>

#include <cfloat>
#include <cmath>
#include <deque>
#include <filesystem>
#include <functional>
#include <loguru.hpp>
#include <map>
#include <set>
#include <utility>

#include "urdf_parse_utils.h"

namespace urdf {
using std::string;

constexpr float kDefaultGeometrySize = 1.0F;
constexpr int kMeshSubdivisions = 32;

static inline Matrix MatMul(const Matrix& left, const Matrix& right) {
    // raylib's MatrixMultiply arguments are reversed relative to the
    // mathematical expression: MatrixMultiply(a, b) computes b * a.
    return MatrixMultiply(right, left);
}

static Matrix geometryLocalTransform(const Geometry& geometry) {
    const auto mesh = std::dynamic_pointer_cast<Mesh>(geometry.type);
    if (!mesh) return MatrixIdentity();

    return MatrixScale(mesh->scale.x, mesh->scale.y, mesh->scale.z);
}

Origin::Origin() : xyz{}, rpy{} {}

Origin::Origin(const char* xyz_s, const char* rpy_s) {
    xyz.x = xyz.y = xyz.z = 0.0F;
    rpy.x = rpy.y = rpy.z = 0.0F;

    if (!xyz_s || std::strlen(xyz_s) == 0) {
        LOG_F(WARNING, "Origin xyz is empty");
    } else if (!tryParseVec3(xyz_s, xyz)) {
        LOG_F(WARNING, "Invalid origin xyz: '%s'", xyz_s);
    }

    if (!rpy_s || std::strlen(rpy_s) == 0) {
        LOG_F(WARNING, "Origin rpy is empty");
    } else if (!tryParseVec3(rpy_s, rpy)) {
        LOG_F(WARNING, "Invalid origin rpy: '%s'", rpy_s);
    }
}

Origin::Origin(const Vector3& xyz, const Vector3& rpy) : xyz(xyz), rpy(rpy) {}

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

Box::Box(const Vector3& size) : size(size) {}

Model Box::generateGeometry() {
    ::Mesh mesh = GenMeshCube(size.x, size.y, size.z);
    return LoadModelFromMesh(mesh);
}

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

Model Cylinder::generateGeometry() {
    ::Mesh mesh = GenMeshCenteredCylinder(radius, length, kMeshSubdivisions);
    return LoadModelFromMesh(mesh);
}

Sphere::Sphere() { radius = kDefaultGeometrySize; }

Sphere::Sphere(const char* _radius) {
    radius = kDefaultGeometrySize;
    if (!_radius || !tryParseFloat(_radius, radius)) {
        LOG_F(WARNING, "Invalid sphere radius: '%s'", _radius ? _radius : "(null)");
    }
}

Sphere::Sphere(float _radius) : radius(_radius) {}

Model Sphere::generateGeometry() {
    ::Mesh mesh = GenMeshSphere(radius, kMeshSubdivisions, kMeshSubdivisions);
    return LoadModelFromMesh(mesh);
}

Mesh::Mesh(const char* filename, const std::string& resolved_path, const Vector3& scale)
    : filename(filename ? filename : ""),
      resolved_path(resolved_path.empty() ? (filename ? filename : "") : resolved_path),
      scale(scale) {}

Model Mesh::generateGeometry() {
    Model model = LoadModelFromFile(resolved_path);
    model.transform = MatrixMultiply(MatrixScale(scale.x, scale.y, scale.z), model.transform);
    return model;
}

Inertia::Inertia(float ixx, float iyy, float izz, float ixy, float ixz, float iyz)
    : ixx(ixx), iyy(iyy), izz(izz), ixy(ixy), ixz(ixz), iyz(iyz) {}

Inertial::Inertial(const char* xyz, const char* rpy, float mass, float ixx, float iyy, float izz,
                   float ixy, float ixz, float iyz)
    : origin(xyz, rpy), mass(mass), inertia(ixx, iyy, izz, ixy, ixz, iyz) {}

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

Link::Link(string name) : name(std::move(name)) {}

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

LinkNode::LinkNode(Link link, JointNodePtr parent_joint)
    : link(std::move(link)), parent(parent_joint), w_T_l(MatrixIdentity()) {}

void LinkNode::addVisual() {
    link.visual.emplace_back();
    link.visual.back().geometry.type = std::make_shared<urdf::Box>();
    visual_models.push_back(link.visual.back().geometry.type->generateGeometry());
}

void LinkNode::deleteVisual(int i) {
    link.visual.erase(link.visual.begin() + i);
    UnloadModel(visual_models[i]);
    visual_models.erase(visual_models.begin() + i);
}

void LinkNode::addCollision() {
    link.collision.emplace_back();
    link.collision.back().geometry.type = std::make_shared<urdf::Box>();
    collision_models.push_back(link.collision.back().geometry.type->generateGeometry());
}

void LinkNode::deleteCollision(int i) {
    link.collision.erase(link.collision.begin() + i);
    UnloadModel(collision_models[i]);
    collision_models.erase(collision_models.begin() + i);
}

JointNode::JointNode(Joint joint, LinkNodePtr parent, LinkNodePtr child)
    : joint(std::move(joint)), parent(parent), child(std::move(child)) {}

Inertia computeInertia(float mass, const GeometryTypePtr& geometry) {
    if (auto box = std::dynamic_pointer_cast<Box>(geometry)) {
        float x2 = box->size.x * box->size.x;
        float y2 = box->size.y * box->size.y;
        float z2 = box->size.z * box->size.z;
        float k = mass / 12.0f;
        return Inertia(k * (y2 + z2), k * (x2 + z2), k * (x2 + y2), 0, 0, 0);
    }
    if (auto cyl = std::dynamic_pointer_cast<Cylinder>(geometry)) {
        float r2 = cyl->radius * cyl->radius;
        float h2 = cyl->length * cyl->length;
        float ixx = mass / 12.0f * (3.0f * r2 + h2);
        float izz = mass * r2 / 2.0f;
        return Inertia(ixx, ixx, izz, 0, 0, 0);
    }
    if (auto sph = std::dynamic_pointer_cast<Sphere>(geometry)) {
        float r2 = sph->radius * sph->radius;
        float val = 2.0f / 5.0f * mass * r2;
        return Inertia(val, val, val, 0, 0, 0);
    }
    return Inertia(0, 0, 0, 0, 0, 0);
}

PrincipalInertiaBox computeInertiaBox(float mass, const Inertia& inertia) {
    PrincipalInertiaBox result;
    result.rotation = MatrixIdentity();
    if (!(mass > 0.0F) || !std::isfinite(mass) || !std::isfinite(inertia.ixx) ||
        !std::isfinite(inertia.iyy) || !std::isfinite(inertia.izz) || !std::isfinite(inertia.ixy) ||
        !std::isfinite(inertia.ixz) || !std::isfinite(inertia.iyz)) {
        return result;
    }

    double a[3][3] = {
        {inertia.ixx, inertia.ixy, inertia.ixz},
        {inertia.ixy, inertia.iyy, inertia.iyz},
        {inertia.ixz, inertia.iyz, inertia.izz},
    };
    double v[3][3] = {
        {1.0, 0.0, 0.0},
        {0.0, 1.0, 0.0},
        {0.0, 0.0, 1.0},
    };

    // Symmetric 3x3 Jacobi eigendecomposition.
    constexpr int kMaxSweeps = 32;
    for (int iter = 0; iter < kMaxSweeps; ++iter) {
        int p = 0;
        int q = 1;
        double max_off = std::abs(a[0][1]);
        if (std::abs(a[0][2]) > max_off) {
            max_off = std::abs(a[0][2]);
            p = 0;
            q = 2;
        }
        if (std::abs(a[1][2]) > max_off) {
            max_off = std::abs(a[1][2]);
            p = 1;
            q = 2;
        }
        if (max_off < 1e-12) break;

        const double apq = a[p][q];
        const double tau = (a[q][q] - a[p][p]) / (2.0 * apq);
        const double t = (tau >= 0.0) ? (1.0 / (tau + std::sqrt(1.0 + tau * tau)))
                                      : (-1.0 / (-tau + std::sqrt(1.0 + tau * tau)));
        const double c = 1.0 / std::sqrt(1.0 + t * t);
        const double s = t * c;

        const double app = a[p][p];
        const double aqq = a[q][q];
        a[p][p] = app - t * apq;
        a[q][q] = aqq + t * apq;
        a[p][q] = 0.0;
        a[q][p] = 0.0;

        for (int r = 0; r < 3; ++r) {
            if (r != p && r != q) {
                const double arp = a[r][p];
                const double arq = a[r][q];
                a[r][p] = c * arp - s * arq;
                a[p][r] = a[r][p];
                a[r][q] = s * arp + c * arq;
                a[q][r] = a[r][q];
            }
            const double vrp = v[r][p];
            const double vrq = v[r][q];
            v[r][p] = c * vrp - s * vrq;
            v[r][q] = s * vrp + c * vrq;
        }
    }

    // Ensure proper right-handed rotation (det == +1).
    const double det = v[0][0] * (v[1][1] * v[2][2] - v[1][2] * v[2][1]) -
                       v[0][1] * (v[1][0] * v[2][2] - v[1][2] * v[2][0]) +
                       v[0][2] * (v[1][0] * v[2][1] - v[1][1] * v[2][0]);
    if (det < 0.0) {
        v[0][2] = -v[0][2];
        v[1][2] = -v[1][2];
        v[2][2] = -v[2][2];
    }

    const double i0 = a[0][0];
    const double i1 = a[1][1];
    const double i2 = a[2][2];
    const double inv_m = 6.0 / static_cast<double>(mass);
    const double lx2 = inv_m * (i1 + i2 - i0);
    const double ly2 = inv_m * (i0 + i2 - i1);
    const double lz2 = inv_m * (i0 + i1 - i2);
    if (!(lx2 > 0.0) || !(ly2 > 0.0) || !(lz2 > 0.0)) {
        return result;
    }

    result.valid = true;
    result.dimensions = {static_cast<float>(std::sqrt(lx2)), static_cast<float>(std::sqrt(ly2)),
                         static_cast<float>(std::sqrt(lz2))};
    result.rotation = Matrix{
        static_cast<float>(v[0][0]),
        static_cast<float>(v[0][1]),
        static_cast<float>(v[0][2]),
        0.0F,
        static_cast<float>(v[1][0]),
        static_cast<float>(v[1][1]),
        static_cast<float>(v[1][2]),
        0.0F,
        static_cast<float>(v[2][0]),
        static_cast<float>(v[2][1]),
        static_cast<float>(v[2][2]),
        0.0F,
        0.0F,
        0.0F,
        0.0F,
        1.0F,
    };
    return result;
}

GeometryTypePtr cloneGeometry(const GeometryTypePtr& src) {
    if (auto box = std::dynamic_pointer_cast<Box>(src)) {
        return std::make_shared<Box>(box->size);
    }
    if (auto cyl = std::dynamic_pointer_cast<Cylinder>(src)) {
        auto c = std::make_shared<Cylinder>();
        c->radius = cyl->radius;
        c->length = cyl->length;
        return c;
    }
    if (auto sph = std::dynamic_pointer_cast<Sphere>(src)) {
        return std::make_shared<Sphere>(sph->radius);
    }
    if (auto mesh = std::dynamic_pointer_cast<Mesh>(src)) {
        return std::make_shared<Mesh>(mesh->filename.c_str(), mesh->resolved_path, mesh->scale);
    }
    if (src) {
        return src->clone();
    }
    return nullptr;
}

static std::string deduplicateName(const std::string& base, const std::set<std::string>& existing,
                                   const std::string& suffix = "_copy") {
    if (existing.count(base) == 0) return base;
    std::string candidate = base + suffix;
    if (existing.count(candidate) == 0) return candidate;
    for (int i = 2;; ++i) {
        candidate = base + suffix + std::to_string(i);
        if (existing.count(candidate) == 0) return candidate;
    }
}

namespace {

Vector3 mirrorSigns(MirrorAxis axis) {
    switch (axis) {
        case MirrorAxis::kX:
            return {-1.0F, 1.0F, 1.0F};
        case MirrorAxis::kY:
            return {1.0F, -1.0F, 1.0F};
        case MirrorAxis::kZ:
            return {1.0F, 1.0F, -1.0F};
    }
    return {1.0F, -1.0F, 1.0F};
}

float cleanZero(float v) { return (std::fabs(v) < 1e-7F) ? 0.0F : v; }

bool isShortPrefixMarker(const std::string& s) { return s.size() == 2 && s[1] == '_'; }

bool isShortSuffixMarker(const std::string& s) { return s.size() == 2 && s[0] == '_'; }

// Checks whether a token-bounded occurrence of needle exists in haystack.
bool containsMirrorToken(const std::string& haystack, const std::string& needle) {
    if (needle.empty()) return false;
    size_t pos = 0;
    while ((pos = haystack.find(needle, pos)) != std::string::npos) {
        bool ok = true;
        if (isShortPrefixMarker(needle)) {
            ok = (pos == 0 || haystack[pos - 1] == '_');
        } else if (isShortSuffixMarker(needle)) {
            const size_t end = pos + needle.size();
            ok = (end == haystack.size() || haystack[end] == '_');
        }
        if (ok) return true;
        pos += 1;
    }
    return false;
}

}  // namespace

Origin mirrorOrigin(const Origin& origin, MirrorAxis axis) {
    const Vector3 s = mirrorSigns(axis);
    const Vector3 pos{cleanZero(origin.xyz.x * s.x), cleanZero(origin.xyz.y * s.y),
                      cleanZero(origin.xyz.z * s.z)};
    const Matrix r = origin.toMatrix();

    // R' = S * R * S preserves right-handedness (det(R') = det(S)^2 * det(R) = +1).
    Matrix r_mirrored = MatrixIdentity();
    r_mirrored.m0 = r.m0 * s.x * s.x;
    r_mirrored.m4 = r.m4 * s.x * s.y;
    r_mirrored.m8 = r.m8 * s.x * s.z;
    r_mirrored.m1 = r.m1 * s.y * s.x;
    r_mirrored.m5 = r.m5 * s.y * s.y;
    r_mirrored.m9 = r.m9 * s.y * s.z;
    r_mirrored.m2 = r.m2 * s.z * s.x;
    r_mirrored.m6 = r.m6 * s.z * s.y;
    r_mirrored.m10 = r.m10 * s.z * s.z;

    Vector3 rpy = MatrixToXYZ(r_mirrored);
    rpy.x = cleanZero(rpy.x);
    rpy.y = cleanZero(rpy.y);
    rpy.z = cleanZero(rpy.z);
    return Origin(pos, rpy);
}

Vector3 mirrorJointAxis(const Vector3& axis_vec, Joint::Type type, MirrorAxis plane) {
    const Vector3 s = mirrorSigns(plane);
    // Rotation axes are pseudovectors: S * R(u, q) * S = R(-S*u, q).
    // Prismatic translation axes are polar vectors: S * (q*u) = q * (S*u).
    const float sign = (type == Joint::kRevolute || type == Joint::kContinuous) ? -1.0F : 1.0F;
    return {cleanZero(sign * s.x * axis_vec.x), cleanZero(sign * s.y * axis_vec.y),
            cleanZero(sign * s.z * axis_vec.z)};
}

Inertia mirrorInertia(const Inertia& inertia, MirrorAxis axis) {
    const Vector3 s = mirrorSigns(axis);
    return Inertia(inertia.ixx, inertia.iyy, inertia.izz, cleanZero(inertia.ixy * s.x * s.y),
                   cleanZero(inertia.ixz * s.x * s.z), cleanZero(inertia.iyz * s.y * s.z));
}

std::pair<std::string, std::string> suggestMirrorNaming(const std::string& name, MirrorAxis axis) {
    static const std::pair<const char*, const char*> kYPairs[] = {
        {"left", "right"}, {"right", "left"}, {"Left", "Right"}, {"Right", "Left"},
        {"LEFT", "RIGHT"}, {"RIGHT", "LEFT"}, {"l_", "r_"},      {"r_", "l_"},
        {"L_", "R_"},      {"R_", "L_"},      {"_l", "_r"},      {"_r", "_l"},
        {"_L", "_R"},      {"_R", "_L"},
    };
    static const std::pair<const char*, const char*> kXPairs[] = {
        {"front", "back"}, {"back", "front"}, {"Front", "Back"}, {"Back", "Front"},
        {"FRONT", "BACK"}, {"BACK", "FRONT"}, {"rear", "front"}, {"Rear", "Front"},
        {"REAR", "FRONT"}, {"f_", "b_"},      {"b_", "f_"},      {"F_", "B_"},
        {"B_", "F_"},      {"_f", "_b"},      {"_b", "_f"},      {"_F", "_B"},
        {"_B", "_F"},
    };
    static const std::pair<const char*, const char*> kZPairs[] = {
        {"top", "bottom"},  {"bottom", "top"},  {"Top", "Bottom"},  {"Bottom", "Top"},
        {"TOP", "BOTTOM"},  {"BOTTOM", "TOP"},  {"upper", "lower"}, {"lower", "upper"},
        {"Upper", "Lower"}, {"Lower", "Upper"}, {"UPPER", "LOWER"}, {"LOWER", "UPPER"},
    };

    auto matchFirst = [&](const auto& pairs) -> std::pair<std::string, std::string> {
        for (const auto& [find_tok, replace_tok] : pairs) {
            if (containsMirrorToken(name, find_tok)) {
                return {find_tok, replace_tok};
            }
        }
        return {"", ""};
    };

    switch (axis) {
        case MirrorAxis::kX:
            return matchFirst(kXPairs);
        case MirrorAxis::kY:
            return matchFirst(kYPairs);
        case MirrorAxis::kZ:
            return matchFirst(kZPairs);
    }
    return {"", ""};
}

std::string applyMirrorName(const std::string& name, const std::string& find_str,
                            const std::string& replace_str) {
    if (find_str.empty()) return name;
    const bool prefix_marker = isShortPrefixMarker(find_str);
    const bool suffix_marker = isShortSuffixMarker(find_str);

    std::string out;
    out.reserve(name.size());
    size_t pos = 0;
    while (pos < name.size()) {
        size_t found = name.find(find_str, pos);
        if (found == std::string::npos) {
            out.append(name, pos, std::string::npos);
            break;
        }
        bool valid_match = true;
        if (prefix_marker) {
            valid_match = (found == 0 || name[found - 1] == '_');
        } else if (suffix_marker) {
            const size_t end = found + find_str.size();
            valid_match = (end == name.size() || name[end] == '_');
        }
        if (valid_match) {
            out.append(name, pos, found - pos);
            out.append(replace_str);
            pos = found + find_str.size();
        } else {
            out.append(name, pos, found - pos + 1);
            pos = found + 1;
        }
    }
    return out;
}

JointNodePtr cloneSubtree(const LinkNodePtr& source, const LinkNodePtr& attach_parent,
                          const RobotPtr& robot) {
    // Names are global within a URDF, so reserve every existing name before
    // cloning any nodes.
    std::set<std::string> link_names;
    std::set<std::string> joint_names;
    robot->forEveryLink([&](const LinkNodePtr& l) { link_names.insert(l->link.name); });
    robot->forEveryJoint([&](const JointNodePtr& j) { joint_names.insert(j->joint.name); });

    // Clone the source joint's child link, then repeat for each descendant.
    std::function<JointNodePtr(const JointNodePtr&, const LinkNodePtr&)> recurse =
        [&](const JointNodePtr& src_joint, const LinkNodePtr& new_parent) -> JointNodePtr {
        const LinkNodePtr& src_link = src_joint->child;

        // Geometry uses shared pointers, so each visual and collision needs an
        // independent geometry object instead of a shallow copy.
        Link new_link;
        std::string link_name = deduplicateName(src_link->link.name, link_names);
        link_names.insert(link_name);
        new_link.name = link_name;
        new_link.inertial = src_link->link.inertial;

        for (const Visual& vis : src_link->link.visual) {
            Visual new_vis = vis;
            new_vis.geometry.type = cloneGeometry(vis.geometry.type);
            new_link.visual.push_back(new_vis);
        }
        for (const Collision& col : src_link->link.collision) {
            Collision new_col = col;
            new_col.geometry.type = cloneGeometry(col.geometry.type);
            new_link.collision.push_back(new_col);
        }

        auto new_link_node = std::make_shared<LinkNode>(std::move(new_link), nullptr);

        // Rebuild the joint endpoints because the cloned link has a new name.
        std::string jname = deduplicateName(src_joint->joint.name, joint_names);
        joint_names.insert(jname);
        Joint new_joint(jname.c_str(), new_parent->link.name.c_str(),
                        new_link_node->link.name.c_str(), "fixed");
        new_joint.type = src_joint->joint.type;
        new_joint.origin = src_joint->joint.origin;
        new_joint.axis = src_joint->joint.axis;
        new_joint.dynamics = src_joint->joint.dynamics;
        new_joint.limit = src_joint->joint.limit;
        new_joint.mimic = src_joint->joint.mimic;
        new_joint.calibration = src_joint->joint.calibration;
        new_joint.safety_controller = src_joint->joint.safety_controller;

        auto new_joint_node =
            std::make_shared<JointNode>(std::move(new_joint), new_parent, new_link_node);
        new_link_node->parent = new_joint_node;

        // Attach recursively cloned descendants beneath the new link.
        for (const auto& child_joint : src_link->children) {
            auto cloned_child = recurse(child_joint, new_link_node);
            new_link_node->children.push_back(cloned_child);
        }

        return new_joint_node;
    };

    // A root link has no incoming joint, so only non-root subtrees are cloneable.
    auto parent_joint = source->parent.lock();
    if (!parent_joint) return nullptr;
    return recurse(parent_joint, attach_parent);
}

JointNodePtr mirrorSubtree(const LinkNodePtr& source, const LinkNodePtr& attach_parent,
                           const RobotPtr& robot, const MirrorOptions& options) {
    if (!source || !attach_parent || !robot) return nullptr;
    auto parent_joint = source->parent.lock();
    if (!parent_joint) return nullptr;

    std::set<std::string> link_names;
    std::set<std::string> joint_names;
    robot->forEveryLink([&](const LinkNodePtr& l) { link_names.insert(l->link.name); });
    robot->forEveryJoint([&](const JointNodePtr& j) { joint_names.insert(j->joint.name); });

    const Vector3 s = mirrorSigns(options.axis);
    std::map<std::string, std::string> joint_name_map;
    std::vector<JointNodePtr> created_joints;

    auto mirrorGeom = [&](const GeometryTypePtr& src_geom) -> GeometryTypePtr {
        GeometryTypePtr cloned = cloneGeometry(src_geom);
        if (options.mirror_mesh_scale) {
            if (auto mesh = std::dynamic_pointer_cast<Mesh>(cloned)) {
                mesh->scale.x = cleanZero(mesh->scale.x * s.x);
                mesh->scale.y = cleanZero(mesh->scale.y * s.y);
                mesh->scale.z = cleanZero(mesh->scale.z * s.z);
            }
        }
        return cloned;
    };

    std::function<JointNodePtr(const JointNodePtr&, const LinkNodePtr&)> recurse =
        [&](const JointNodePtr& src_joint, const LinkNodePtr& new_parent) -> JointNodePtr {
        const LinkNodePtr& src_link = src_joint->child;

        Link new_link;
        const std::string raw_link_name =
            applyMirrorName(src_link->link.name, options.find_str, options.replace_str);
        const std::string link_name = deduplicateName(raw_link_name, link_names, "_mirrored");
        link_names.insert(link_name);
        new_link.name = link_name;

        if (src_link->link.inertial) {
            Inertial in = *src_link->link.inertial;
            in.origin = mirrorOrigin(in.origin, options.axis);
            in.inertia = mirrorInertia(in.inertia, options.axis);
            new_link.inertial = in;
        }

        for (const Visual& vis : src_link->link.visual) {
            Visual new_vis = vis;
            if (new_vis.name) {
                new_vis.name =
                    applyMirrorName(*new_vis.name, options.find_str, options.replace_str);
            }
            if (new_vis.origin) {
                new_vis.origin = mirrorOrigin(*new_vis.origin, options.axis);
            }
            new_vis.geometry.type = mirrorGeom(vis.geometry.type);
            new_link.visual.push_back(std::move(new_vis));
        }

        for (const Collision& col : src_link->link.collision) {
            Collision new_col = col;
            if (new_col.name) {
                new_col.name =
                    applyMirrorName(*new_col.name, options.find_str, options.replace_str);
            }
            if (new_col.origin) {
                new_col.origin = mirrorOrigin(*new_col.origin, options.axis);
            }
            new_col.geometry.type = mirrorGeom(col.geometry.type);
            new_link.collision.push_back(std::move(new_col));
        }

        auto new_link_node = std::make_shared<LinkNode>(std::move(new_link), nullptr);

        const std::string raw_joint_name =
            applyMirrorName(src_joint->joint.name, options.find_str, options.replace_str);
        const std::string jname = deduplicateName(raw_joint_name, joint_names, "_mirrored");
        joint_names.insert(jname);
        joint_name_map[src_joint->joint.name] = jname;

        Joint new_joint(jname.c_str(), new_parent->link.name.c_str(),
                        new_link_node->link.name.c_str(), "fixed");
        new_joint.type = src_joint->joint.type;
        if (src_joint->joint.origin) {
            new_joint.origin = mirrorOrigin(*src_joint->joint.origin, options.axis);
        }
        if (src_joint->joint.axis) {
            new_joint.axis =
                Axis(mirrorJointAxis(src_joint->joint.axis->xyz, new_joint.type, options.axis));
        } else if (new_joint.isArticulated()) {
            // URDF default axis is (1, 0, 0); materialize it if mirroring flips its direction.
            const Vector3 mirrored_default =
                mirrorJointAxis({1.0F, 0.0F, 0.0F}, new_joint.type, options.axis);
            if (std::fabs(mirrored_default.x - 1.0F) > 1e-5F ||
                std::fabs(mirrored_default.y) > 1e-5F || std::fabs(mirrored_default.z) > 1e-5F) {
                new_joint.axis = Axis(mirrored_default);
            }
        }
        new_joint.dynamics = src_joint->joint.dynamics;
        new_joint.limit = src_joint->joint.limit;
        new_joint.mimic = src_joint->joint.mimic;
        new_joint.calibration = src_joint->joint.calibration;
        new_joint.safety_controller = src_joint->joint.safety_controller;

        auto new_joint_node =
            std::make_shared<JointNode>(std::move(new_joint), new_parent, new_link_node);
        new_joint_node->q = src_joint->q;
        new_link_node->parent = new_joint_node;
        created_joints.push_back(new_joint_node);

        for (const auto& child_joint : src_link->children) {
            auto mirrored_child = recurse(child_joint, new_link_node);
            new_link_node->children.push_back(mirrored_child);
        }

        return new_joint_node;
    };

    JointNodePtr root_mirrored = recurse(parent_joint, attach_parent);

    // Remap any <mimic> references that pointed to another joint inside the mirrored subtree.
    for (const auto& jn : created_joints) {
        if (jn->joint.mimic) {
            auto it = joint_name_map.find(jn->joint.mimic->joint);
            if (it != joint_name_map.end()) {
                jn->joint.mimic->joint = it->second;
            }
        }
    }

    return root_mirrored;
}

Robot::Robot(LinkNodePtr root, const std::map<std::string, Material>& materials)
    : root_(std::move(root)), materials_(materials) {}

Robot::~Robot() {
    auto func = [&](const LinkNodePtr& link) {
        for (const Model& mod : link->visual_models) {
            UnloadModel(mod);
        }
        for (const Model& mod : link->collision_models) {
            UnloadModel(mod);
        }
    };

    forEveryLink(func);

    for (auto& [name, tex] : loaded_textures_) {
        UnloadTexture(tex);
    }
}

void Robot::forwardKinematics() { forwardKinematics(root_); }

// Recursively computes forward kinematics from link.
//
// For each child joint, w_T_child = w_T_parent * p_T_joint * j_T_child,
// where p_T_joint is the joint origin and j_T_child is the joint motion.
// Visual and collision origins are then composed in the child-link frame.
void Robot::forwardKinematics(LinkNodePtr& link) {
    if (!link) return;

    // Walk up to the tree root so mimic targets in sibling branches can be resolved.
    LinkNodePtr tree_root = link;
    while (tree_root) {
        auto p_joint = tree_root->parent.lock();
        if (!p_joint) break;
        auto p_link = p_joint->parent.lock();
        if (!p_link) break;
        tree_root = p_link;
    }

    std::map<std::string, JointNodePtr> joints_by_name;
    {
        std::deque<LinkNodePtr> deq{tree_root};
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
    std::function<float(const JointNodePtr&, std::set<const JointNode*>&)> resolve_q =
        [&](const JointNodePtr& jn, std::set<const JointNode*>& visiting) -> float {
        if (!jn->joint.mimic || jn->joint.mimic->joint.empty()) {
            return jn->q;
        }
        auto it = joints_by_name.find(jn->joint.mimic->joint);
        if (it == joints_by_name.end() || !visiting.insert(jn.get()).second) {
            return jn->q;
        }
        float target_q = resolve_q(it->second, visiting);
        visiting.erase(jn.get());
        return jn->joint.mimic->multiplier * target_q + jn->joint.mimic->offset;
    };

    auto update_link_models = [](const LinkNodePtr& node) {
        for (size_t i = 0; i < node->visual_models.size() && i < node->link.visual.size(); ++i) {
            const Matrix l_t_v = originToMatrix(node->link.visual[i].origin);
            const Matrix v_t_geometry = geometryLocalTransform(node->link.visual[i].geometry);
            node->visual_models[i].transform = MatMul(node->w_T_l, MatMul(l_t_v, v_t_geometry));
        }

        for (size_t i = 0; i < node->collision_models.size() && i < node->link.collision.size();
             ++i) {
            const Matrix l_t_col = originToMatrix(node->link.collision[i].origin);
            const Matrix col_t_geometry = geometryLocalTransform(node->link.collision[i].geometry);
            node->collision_models[i].transform =
                MatMul(node->w_T_l, MatMul(l_t_col, col_t_geometry));
        }
    };

    update_link_models(link);

    std::function<void(LinkNodePtr&)> recursion = [&](LinkNodePtr& node) {
        const Matrix& w_t_p = node->w_T_l;

        for (auto& joint_node : node->children) {
            const Matrix p_t_j = originToMatrix(joint_node->joint.origin);
            Matrix j_t_c = MatrixIdentity();
            if (joint_node->joint.isArticulated()) {
                std::set<const JointNode*> visiting;
                float q_eff = resolve_q(joint_node, visiting);
                if (joint_node->joint.mimic && !joint_node->joint.mimic->joint.empty() &&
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
            update_link_models(joint_node->child);

            recursion(joint_node->child);
        }
    };

    recursion(link);
}

Matrix Robot::originToMatrix(const std::optional<Origin>& origin) {
    return origin ? origin->toMatrix() : MatrixIdentity();
}

void Robot::buildGeometry() {
    loadTextures();

    auto func = [&](const LinkNodePtr& link) {
        // Visuals use the common shader and any referenced material.
        for (size_t i = 0; i < link->link.visual.size(); ++i) {
            if (!link->link.visual[i].geometry.type) {
                LOG_F(WARNING, "Link '%s': visual %zu has null geometry", link->link.name.c_str(),
                      i);
                link->visual_models.push_back(Model{});
                continue;
            }
            Model model = link->link.visual[i].geometry.type->generateGeometry();
            if (model.materialCount > 0 && model.materials != nullptr) {
                model.materials[0].shader = visual_shader_;
            }
            link->visual_models.push_back(model);
        }
        updateMaterial(link);

        // Collision models deliberately keep raylib's default material.
        for (size_t i = 0; i < link->link.collision.size(); ++i) {
            const Collision& col = link->link.collision[i];
            if (!col.geometry.type) {
                LOG_F(WARNING, "Link '%s': collision %zu has null geometry",
                      link->link.name.c_str(), i);
                link->collision_models.push_back(Model{});
                continue;
            }
            link->collision_models.push_back(col.geometry.type->generateGeometry());
        }
    };

    forEveryLink(func);
}

void Robot::loadTextures() {
    for (const auto& [name, mat] : materials_) {
        loadTextureForMaterial(name, mat);
    }
}

void Robot::reloadTexture(const std::string& material_name) {
    auto it = loaded_textures_.find(material_name);
    if (it != loaded_textures_.end()) {
        UnloadTexture(it->second);
        loaded_textures_.erase(it);
    }

    auto mat_it = materials_.find(material_name);
    if (mat_it != materials_.end()) {
        if (mat_it->second.texture_file && !mat_it->second.texture_file->empty()) {
            mat_it->second.resolved_texture_file =
                resolveFilePath(*mat_it->second.texture_file, urdf_dir_);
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
    if (!mat.texture_file || mat.texture_file->empty()) return;

    const std::string path = (mat.resolved_texture_file && !mat.resolved_texture_file->empty())
                                 ? *mat.resolved_texture_file
                                 : resolveFilePath(*mat.texture_file, urdf_dir_);

    if (!std::filesystem::exists(path)) {
        LOG_F(WARNING, "Texture file not found for material '%s': %s", name.c_str(), path.c_str());
        return;
    }

    loaded_textures_[name] = LoadTexture(path.c_str());
}

void Robot::updateMaterial(const LinkNodePtr& link) {
    const Vector4 default_grey{0.5f, 0.5f, 0.5f, 1.0f};
    const Texture2D default_texture = {rlGetTextureIdDefault(), 1, 1, 1,
                                       PIXELFORMAT_UNCOMPRESSED_R8G8B8A8};

    for (size_t i = 0; i < link->link.visual.size(); ++i) {
        if (i >= link->visual_models.size()) break;
        if (link->visual_models[i].materialCount == 0 ||
            link->visual_models[i].materials == nullptr ||
            link->visual_models[i].materials[0].maps == nullptr) {
            continue;
        }

        Vector4 color = default_grey;
        Texture2D texture = default_texture;

        const auto& mat_name = link->link.visual[i].material_name;
        if (mat_name) {
            auto it = materials_.find(*mat_name);
            if (it != materials_.end() && it->second.rgba) {
                color = *it->second.rgba;
            }

            auto tex_it = loaded_textures_.find(*mat_name);
            if (tex_it != loaded_textures_.end()) {
                texture = tex_it->second;
            }
        }

        MaterialMap& diffuse = link->visual_models[i].materials[0].maps[MATERIAL_MAP_DIFFUSE];
        diffuse.color = ColorFromNormalized(color);
        diffuse.texture = texture;
    }
}

void Robot::draw(const LinkNodePtr& highlighted, const LinkNodePtr& selected, bool show_collisions,
                 bool show_visuals, bool xray_visuals) const {
    if (show_visuals) {
        if (xray_visuals) {
            rlDrawRenderBatchActive();
            rlDisableDepthMask();
        }
        auto draw_visuals = [&](const LinkNodePtr& link) {
            const bool is_hovered = highlighted.get() == link.get();
            const Color tint =
                xray_visuals ? (is_hovered ? Color{255, 90, 90, 120} : Color{255, 255, 255, 85})
                             : (is_hovered ? RED : WHITE);
            for (const Model& vm : link->visual_models) {
                if (vm.meshCount > 0) {
                    const bool flipped = MatrixDeterminant(vm.transform) < 0.0F;
                    if (flipped) {
                        rlDrawRenderBatchActive();
                        rlSetCullFace(RL_CULL_FACE_FRONT);
                    }
                    DrawModel(vm, Vector3Zero(), 1.0F, tint);
                    if (flipped) {
                        rlDrawRenderBatchActive();
                        rlSetCullFace(RL_CULL_FACE_BACK);
                    }
                }
            }
        };
        forEveryLink(draw_visuals);
        if (xray_visuals) {
            rlDrawRenderBatchActive();
            rlEnableDepthMask();
        }
    }

    if (show_collisions) {
        auto draw_collisions = [&](const LinkNodePtr& link) {
            const bool is_selected = selected.get() == link.get();
            const bool is_hovered = highlighted.get() == link.get();
            Color col_color = xray_visuals ? LIME : GRAY;
            if (is_selected) {
                col_color = GREEN;
            } else if (is_hovered && !show_visuals) {
                col_color = RED;
            }
            for (const Model& model : link->collision_models) {
                if (model.meshCount > 0) {
                    DrawModelWires(model, Vector3Zero(), 1.0F, col_color);
                }
            }
        };
        forEveryLink(draw_collisions);
    }
}

void Robot::setShader(const Shader& sh) {
    visual_shader_ = sh;

    auto func = [&](const LinkNodePtr& link) {
        for (Model& vm : link->visual_models) {
            if (vm.materialCount > 0) {
                if (::Material* mat = vm.materials) {
                    mat[0].shader = visual_shader_;
                }
            }
        }
    };

    forEveryLink(func);
}

void Robot::printTree() const {
    auto func = [](const LinkNodePtr& link) { LOG_F(INFO, "%s", link->link.name.c_str()); };
    forEveryLink(func);
}

LinkNodePtr Robot::getRoot() const { return root_; }

std::optional<HitResult> Robot::getLink(const Ray& ray, bool include_collisions,
                                        bool include_visuals) {
    float closest = FLT_MAX;
    std::optional<HitResult> result;

    forEveryLink([&](const LinkNodePtr& link) {
        // Test visual meshes only when visuals are visible
        if (include_visuals) {
            for (int vi = 0; vi < static_cast<int>(link->visual_models.size()); vi++) {
                const Model& vm = link->visual_models[vi];
                for (int m = 0; m < vm.meshCount; m++) {
                    RayCollision rc = GetRayCollisionMesh(ray, vm.meshes[m], vm.transform);
                    if (rc.hit && rc.distance < closest) {
                        closest = rc.distance;
                        result = {link, HitResult::kVisual, vi};
                    }
                }
            }
        }
        // Test collision meshes only when collisions are visible/pickable
        if (include_collisions) {
            int num_collisions = static_cast<int>(link->collision_models.size());
            for (int i = 0; i < num_collisions; i++) {
                const Model& cm = link->collision_models[i];
                for (int m = 0; m < cm.meshCount; m++) {
                    RayCollision rc = GetRayCollisionMesh(ray, cm.meshes[m], cm.transform);
                    if (rc.hit && rc.distance < closest) {
                        closest = rc.distance;
                        result = {link, HitResult::kCollision, i};
                    }
                }
            }
        }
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
        if (!link->link.inertial || !(link->link.inertial->mass > 0.0F)) return;
        const double m = static_cast<double>(link->link.inertial->mass);
        const Matrix w_t_c = MatrixMultiply(link->link.inertial->origin.toMatrix(), link->w_T_l);
        const Vector3 pos = PosFromMatrix(w_t_c);
        sum_m += m;
        wx += m * static_cast<double>(pos.x);
        wy += m * static_cast<double>(pos.y);
        wz += m * static_cast<double>(pos.z);
    });

    if (sum_m > 0.0) {
        result.total_mass = static_cast<float>(sum_m);
        result.position = {static_cast<float>(wx / sum_m), static_cast<float>(wy / sum_m),
                           static_cast<float>(wz / sum_m)};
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

    while (not deq.empty()) {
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

    while (not deq.empty()) {
        auto current_link = deq.front();
        deq.pop_front();

        for (const auto& joint : current_link->children) {
            func(joint);
            deq.push_back(joint->child);
        }
    }
}

}  // namespace urdf
