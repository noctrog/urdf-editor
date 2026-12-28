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

// Returns base or a uniquely numbered suffix variant not present in existing.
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

// Returns the per-axis reflection sign vector (+1 or -1) for mirroring across axis.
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

// Snaps near-zero floating-point noise to positive 0.0f.
float cleanZero(float v) { return (std::fabs(v) < 1e-7F) ? 0.0F : v; }

// Returns true if s is a two-character prefix marker such as "l_" or "r_".
bool isShortPrefixMarker(const std::string& s) { return s.size() == 2 && s[1] == '_'; }

// Returns true if s is a two-character suffix marker such as "_l" or "_r".
bool isShortSuffixMarker(const std::string& s) { return s.size() == 2 && s[0] == '_'; }

// Locale-independent ASCII character classification helpers for token boundary matching.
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

// Shared implementation for cloneSubtree() and mirrorSubtree() (mirrors when mirror_opts != null).
SubtreeCloneResult cloneSubtreeImpl(const LinkNodePtr& source, const LinkNodePtr& attach_parent,
                                    const RobotPtr& robot, const MirrorOptions* mirror_opts,
                                    const CloneOptions* clone_opts) {
    SubtreeCloneResult result;
    if (!source || !attach_parent || !robot) return result;
    auto parent_joint = source->parent.lock();
    if (!parent_joint) return result;

    std::set<std::string> link_names;
    std::set<std::string> joint_names;
    robot->forEveryLink([&](const LinkNodePtr& l) { link_names.insert(l->link.name); });
    robot->forEveryJoint([&](const JointNodePtr& j) { joint_names.insert(j->joint.name); });

    const Vector3 s = mirror_opts ? mirrorSigns(mirror_opts->axis) : Vector3{1.0F, 1.0F, 1.0F};
    const std::string find_str =
        mirror_opts ? mirror_opts->find_str : (clone_opts ? clone_opts->find_str : std::string{});
    const std::string replace_str = mirror_opts
                                        ? mirror_opts->replace_str
                                        : (clone_opts ? clone_opts->replace_str : std::string{});
    const bool apply_find_replace = (mirror_opts != nullptr) || !find_str.empty();
    std::vector<JointNodePtr> created_joints;

    auto mirrorGeom = [&](Geometry geom) -> Geometry {
        if (mirror_opts && mirror_opts->mirror_mesh_scale) {
            if (auto* mesh = geom.as<Mesh>()) {
                mesh->scale.x = cleanZero(mesh->scale.x * s.x);
                mesh->scale.y = cleanZero(mesh->scale.y * s.y);
                mesh->scale.z = cleanZero(mesh->scale.z * s.z);
            }
        }
        return geom;
    };

    auto nextName = [&](const std::string& orig, std::set<std::string>& used) -> std::string {
        std::string name;
        if (mirror_opts) {
            name = uniqueMirrorName(orig, find_str, replace_str, used);
        } else if (!find_str.empty()) {
            std::string candidate = applyMirrorName(orig, find_str, replace_str);
            name = deduplicateName(candidate.empty() ? orig : candidate, used, "_copy");
        } else {
            name = deduplicateName(orig, used, "_copy");
        }
        used.insert(name);
        return name;
    };

    auto renameOptionalElementName = [&](std::optional<std::string>& opt_name) {
        if (!opt_name || !apply_find_replace) return;
        const std::string renamed = applyMirrorName(*opt_name, find_str, replace_str);
        opt_name = renamed.empty() ? std::nullopt : std::optional<std::string>(renamed);
    };

    std::function<JointNodePtr(const JointNodePtr&, const LinkNodePtr&)> recurse =
        [&](const JointNodePtr& src_joint, const LinkNodePtr& new_parent) -> JointNodePtr {
        const LinkNodePtr& src_link = src_joint->child;

        Link new_link;
        new_link.name = nextName(src_link->link.name, link_names);
        result.link_map[src_link->link.name] = new_link.name;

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
            renameOptionalElementName(new_vis.name);
            if (mirror_opts && new_vis.origin) {
                new_vis.origin = mirrorOrigin(*new_vis.origin, mirror_opts->axis);
            }
            new_vis.geometry = mirrorGeom(vis.geometry);
            new_link.visual.push_back(std::move(new_vis));
        }

        for (const Collision& col : src_link->link.collision) {
            Collision new_col = col;
            renameOptionalElementName(new_col.name);
            if (mirror_opts && new_col.origin) {
                new_col.origin = mirrorOrigin(*new_col.origin, mirror_opts->axis);
            }
            new_col.geometry = mirrorGeom(col.geometry);
            new_link.collision.push_back(std::move(new_col));
        }

        auto new_link_node = std::make_shared<LinkNode>(std::move(new_link), nullptr);

        const std::string jname = nextName(src_joint->joint.name, joint_names);
        result.joint_map[src_joint->joint.name] = jname;

        Joint new_joint(jname.c_str(), new_parent->link.name.c_str(),
                        new_link_node->link.name.c_str(), "fixed");
        new_joint.type = src_joint->joint.type;
        if (!mirror_opts && clone_opts && clone_opts->root_origin && src_joint == parent_joint) {
            new_joint.origin = *clone_opts->root_origin;
        } else if (src_joint->joint.origin) {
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
            if (new_joint.isArticulated() || new_joint.type == Joint::kPlanar) {
                result.mirrored_joint_axes[jname] =
                    new_joint.axis ? new_joint.axis->xyz : Vector3{1.0F, 0.0F, 0.0F};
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

    result.joint = recurse(parent_joint, attach_parent);

    // Remap any <mimic> references that pointed to another joint inside the cloned subtree.
    for (const auto& jn : created_joints) {
        if (auto& mimic = jn->joint.mimic) {
            auto it = result.joint_map.find(mimic->joint);
            if (it != result.joint_map.end()) {
                mimic->joint = it->second;
            }
        }
    }

    return result;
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

SubtreeCloneResult cloneSubtreeDetailed(const LinkNodePtr& source, const LinkNodePtr& attach_parent,
                                        const RobotPtr& robot, const CloneOptions& options) {
    return cloneSubtreeImpl(source, attach_parent, robot, nullptr, &options);
}

JointNodePtr cloneSubtree(const LinkNodePtr& source, const LinkNodePtr& attach_parent,
                          const RobotPtr& robot, const CloneOptions& options) {
    return cloneSubtreeDetailed(source, attach_parent, robot, options).joint;
}

SubtreeCloneResult mirrorSubtreeDetailed(const LinkNodePtr& source,
                                         const LinkNodePtr& attach_parent, const RobotPtr& robot,
                                         const MirrorOptions& options) {
    return cloneSubtreeImpl(source, attach_parent, robot, &options, nullptr);
}

JointNodePtr mirrorSubtree(const LinkNodePtr& source, const LinkNodePtr& attach_parent,
                           const RobotPtr& robot, const MirrorOptions& options) {
    return mirrorSubtreeDetailed(source, attach_parent, robot, options).joint;
}

}  // namespace urdf
