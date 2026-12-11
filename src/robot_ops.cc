#include <raylib.h>
#include <raymath.h>
#include <robot.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <functional>
#include <map>
#include <set>
#include <utility>

namespace urdf {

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
        const double scale =
            std::max({std::abs(a[0][0]), std::abs(a[1][1]), std::abs(a[2][2]), max_off});
        if (scale == 0.0 || max_off <= 1e-12 * scale) break;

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

    // v starts as I (det = +1) and is only updated by Givens rotations, so det(v) == +1.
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

    const float lx = static_cast<float>(std::sqrt(lx2));
    const float ly = static_cast<float>(std::sqrt(ly2));
    const float lz = static_cast<float>(std::sqrt(lz2));
    if (!std::isfinite(lx) || !std::isfinite(ly) || !std::isfinite(lz)) {
        return result;
    }

    auto f = [](double x) { return static_cast<float>(x); };
    result.valid = true;
    result.dimensions = {lx, ly, lz};
    result.rotation = Matrix{
        f(v[0][0]), f(v[0][1]), f(v[0][2]), 0.0F,  //
        f(v[1][0]), f(v[1][1]), f(v[1][2]), 0.0F,  //
        f(v[2][0]), f(v[2][1]), f(v[2][2]), 0.0F,  //
        0.0F,       0.0F,       0.0F,       1.0F,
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

bool isAsciiAlpha(char c) { return std::isalpha(static_cast<unsigned char>(c)) != 0; }

bool isAsciiLower(char c) { return std::islower(static_cast<unsigned char>(c)) != 0; }

bool isAsciiUpper(char c) { return std::isupper(static_cast<unsigned char>(c)) != 0; }

// Checks whether haystack[pos..pos+needle.size()) sits on clean token boundaries (underscore,
// hyphen, string edge, or camelCase transition) to avoid false matches like "stop_link"/"upright".
bool isMirrorWordBoundary(const std::string& haystack, size_t pos, const std::string& needle) {
    const size_t end = pos + needle.size();
    const bool start_ok = (pos == 0) || !isAsciiAlpha(haystack[pos - 1]) ||
                          (isAsciiLower(haystack[pos - 1]) && isAsciiUpper(needle.front()));
    const bool end_ok = (end == haystack.size()) || !isAsciiAlpha(haystack[end]) ||
                        (isAsciiLower(needle.back()) && isAsciiUpper(haystack[end]));
    return start_ok && end_ok;
}

// Checks whether a token-bounded occurrence of needle exists in haystack.
bool containsMirrorToken(const std::string& haystack, const std::string& needle) {
    if (needle.empty()) return false;
    size_t pos = 0;
    while ((pos = haystack.find(needle, pos)) != std::string::npos) {
        bool ok = false;
        if (isShortPrefixMarker(needle)) {
            ok = (pos == 0 || haystack[pos - 1] == '_');
        } else if (isShortSuffixMarker(needle)) {
            const size_t end = pos + needle.size();
            ok = (end == haystack.size() || haystack[end] == '_');
        } else {
            ok = isMirrorWordBoundary(haystack, pos, needle);
        }
        if (ok) return true;
        pos += 1;
    }
    return false;
}

JointNodePtr cloneSubtreeImpl(const LinkNodePtr& source, const LinkNodePtr& attach_parent,
                              const RobotPtr& robot, const MirrorOptions* mirror_opts) {
    if (!source || !attach_parent || !robot) return nullptr;
    auto parent_joint = source->parent.lock();
    if (!parent_joint) return nullptr;

    std::set<std::string> link_names;
    std::set<std::string> joint_names;
    robot->forEveryLink([&](const LinkNodePtr& l) { link_names.insert(l->link.name); });
    robot->forEveryJoint([&](const JointNodePtr& j) { joint_names.insert(j->joint.name); });

    const Vector3 s = mirror_opts ? mirrorSigns(mirror_opts->axis) : Vector3{1.0F, 1.0F, 1.0F};
    std::map<std::string, std::string> joint_name_map;
    std::vector<JointNodePtr> created_joints;

    auto cloneOrMirrorGeom = [&](const GeometryTypePtr& src_geom) -> GeometryTypePtr {
        GeometryTypePtr cloned = cloneGeometry(src_geom);
        if (mirror_opts && mirror_opts->mirror_mesh_scale) {
            if (auto mesh = std::dynamic_pointer_cast<Mesh>(cloned)) {
                mesh->scale.x = cleanZero(mesh->scale.x * s.x);
                mesh->scale.y = cleanZero(mesh->scale.y * s.y);
                mesh->scale.z = cleanZero(mesh->scale.z * s.z);
            }
        }
        return cloned;
    };

    auto nextName = [&](const std::string& orig, std::set<std::string>& used) -> std::string {
        std::string name = mirror_opts ? uniqueMirrorName(orig, mirror_opts->find_str,
                                                          mirror_opts->replace_str, used)
                                       : deduplicateName(orig, used, "_copy");
        used.insert(name);
        return name;
    };

    std::function<JointNodePtr(const JointNodePtr&, const LinkNodePtr&)> recurse =
        [&](const JointNodePtr& src_joint, const LinkNodePtr& new_parent) -> JointNodePtr {
        const LinkNodePtr& src_link = src_joint->child;

        Link new_link;
        new_link.name = nextName(src_link->link.name, link_names);

        if (src_link->link.inertial) {
            Inertial in = *src_link->link.inertial;
            if (mirror_opts) {
                in.origin = mirrorOrigin(in.origin, mirror_opts->axis);
                in.inertia = mirrorInertia(in.inertia, mirror_opts->axis);
            }
            new_link.inertial = in;
        }

        for (const Visual& vis : src_link->link.visual) {
            Visual new_vis = vis;
            if (mirror_opts) {
                if (new_vis.name) {
                    const std::string renamed = applyMirrorName(
                        *new_vis.name, mirror_opts->find_str, mirror_opts->replace_str);
                    new_vis.name =
                        renamed.empty() ? std::nullopt : std::optional<std::string>(renamed);
                }
                if (new_vis.origin) {
                    new_vis.origin = mirrorOrigin(*new_vis.origin, mirror_opts->axis);
                }
            }
            new_vis.geometry.type = cloneOrMirrorGeom(vis.geometry.type);
            new_link.visual.push_back(std::move(new_vis));
        }

        for (const Collision& col : src_link->link.collision) {
            Collision new_col = col;
            if (mirror_opts) {
                if (new_col.name) {
                    const std::string renamed = applyMirrorName(
                        *new_col.name, mirror_opts->find_str, mirror_opts->replace_str);
                    new_col.name =
                        renamed.empty() ? std::nullopt : std::optional<std::string>(renamed);
                }
                if (new_col.origin) {
                    new_col.origin = mirrorOrigin(*new_col.origin, mirror_opts->axis);
                }
            }
            new_col.geometry.type = cloneOrMirrorGeom(col.geometry.type);
            new_link.collision.push_back(std::move(new_col));
        }

        auto new_link_node = std::make_shared<LinkNode>(std::move(new_link), nullptr);

        const std::string jname = nextName(src_joint->joint.name, joint_names);
        joint_name_map[src_joint->joint.name] = jname;

        Joint new_joint(jname.c_str(), new_parent->link.name.c_str(),
                        new_link_node->link.name.c_str(), "fixed");
        new_joint.type = src_joint->joint.type;
        if (src_joint->joint.origin) {
            new_joint.origin = mirror_opts
                                   ? mirrorOrigin(*src_joint->joint.origin, mirror_opts->axis)
                                   : *src_joint->joint.origin;
        }
        if (mirror_opts) {
            if (src_joint->joint.axis) {
                new_joint.axis = Axis(
                    mirrorJointAxis(src_joint->joint.axis->xyz, new_joint.type, mirror_opts->axis));
            } else if (new_joint.isArticulated() || new_joint.type == Joint::kPlanar) {
                // URDF default axis is (1, 0, 0); materialize it if mirroring flips its direction.
                const Vector3 mirrored_default =
                    mirrorJointAxis({1.0F, 0.0F, 0.0F}, new_joint.type, mirror_opts->axis);
                if (std::fabs(mirrored_default.x - 1.0F) > 1e-5F ||
                    std::fabs(mirrored_default.y) > 1e-5F ||
                    std::fabs(mirrored_default.z) > 1e-5F) {
                    new_joint.axis = Axis(mirrored_default);
                }
            }
        } else {
            new_joint.axis = src_joint->joint.axis;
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
            auto child_copy = recurse(child_joint, new_link_node);
            new_link_node->children.push_back(child_copy);
        }

        return new_joint_node;
    };

    JointNodePtr root_created = recurse(parent_joint, attach_parent);

    // Remap any <mimic> references that pointed to another joint inside the cloned subtree.
    for (const auto& jn : created_joints) {
        if (jn->joint.mimic) {
            auto it = joint_name_map.find(jn->joint.mimic->joint);
            if (it != joint_name_map.end()) {
                jn->joint.mimic->joint = it->second;
            }
        }
    }

    return root_created;
}

}  // namespace

Origin mirrorOrigin(const Origin& origin, MirrorAxis axis) {
    const Vector3 s = mirrorSigns(axis);
    // For ZYX Euler R = Rz(z)*Ry(y)*Rx(x) and reflection S = diag(sx, sy, sz) with det(S) = -1,
    // S * R * S == Rz(-sz*z) * Ry(-sy*y) * Rx(-sx*x) identically without gimbal-lock drift.
    return Origin({cleanZero(origin.xyz.x * s.x), cleanZero(origin.xyz.y * s.y),
                   cleanZero(origin.xyz.z * s.z)},
                  {cleanZero(-s.x * origin.rpy.x), cleanZero(-s.y * origin.rpy.y),
                   cleanZero(-s.z * origin.rpy.z)});
}

Vector3 mirrorJointAxis(const Vector3& axis_vec, Joint::Type type, MirrorAxis plane) {
    const Vector3 s = mirrorSigns(plane);
    // Rotation axes and planar normals are pseudovectors (-S*u); prismatic axes are polar (S*u).
    const bool is_axial =
        (type == Joint::kRevolute || type == Joint::kContinuous || type == Joint::kPlanar);
    const float sign = is_axial ? -1.0F : 1.0F;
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

std::string uniqueMirrorName(const std::string& orig, const std::string& find_str,
                             const std::string& replace_str,
                             const std::set<std::string>& existing) {
    std::string candidate = applyMirrorName(orig, find_str, replace_str);
    if (candidate.empty()) {
        candidate = orig;
    }
    return deduplicateName(candidate, existing, "_mirrored");
}

JointNodePtr cloneSubtree(const LinkNodePtr& source, const LinkNodePtr& attach_parent,
                          const RobotPtr& robot) {
    return cloneSubtreeImpl(source, attach_parent, robot, nullptr);
}

JointNodePtr mirrorSubtree(const LinkNodePtr& source, const LinkNodePtr& attach_parent,
                           const RobotPtr& robot, const MirrorOptions& options) {
    return cloneSubtreeImpl(source, attach_parent, robot, &options);
}

}  // namespace urdf
