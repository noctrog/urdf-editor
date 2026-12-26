#include <fmt/format.h>
#include <raylib.h>
#include <raymath.h>
#include <robot.h>

#include <cfloat>
#include <cmath>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <type_traits>
#include <vector>

namespace urdf {

std::vector<ValidationMessage> Robot::validate() const {
    std::vector<ValidationMessage> msgs;

    auto isFiniteVec3 = [](const Vector3& v) {
        return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
    };
    auto isFiniteMatrix = [](const Matrix& m) {
        return std::isfinite(m.m0) && std::isfinite(m.m1) && std::isfinite(m.m2) &&
               std::isfinite(m.m3) && std::isfinite(m.m4) && std::isfinite(m.m5) &&
               std::isfinite(m.m6) && std::isfinite(m.m7) && std::isfinite(m.m8) &&
               std::isfinite(m.m9) && std::isfinite(m.m10) && std::isfinite(m.m11) &&
               std::isfinite(m.m12) && std::isfinite(m.m13) && std::isfinite(m.m14) &&
               std::isfinite(m.m15);
    };

    // Build name indexes once so later checks can detect duplicates and references.
    std::map<std::string, int> link_name_counts;
    forEveryLink([&](const LinkNodePtr& link) { link_name_counts[link->link.name]++; });
    for (const auto& [name, count] : link_name_counts) {
        if (name.empty()) {
            msgs.push_back({ValidationMessage::kError, "Empty link name found"});
        }
        if (count > 1) {
            msgs.push_back(
                {ValidationMessage::kError, fmt::format("Duplicate link name: '{}'", name)});
        }
    }

    // Joint names and mimic graph are indexed once for duplicate, cycle, and overflow detection.
    std::map<std::string, int> joint_name_counts;
    std::map<std::string, std::string> mimic_targets;
    std::map<std::string, JointNodePtr> joints_by_name;
    forEveryJoint([&](const JointNodePtr& joint) {
        joint_name_counts[joint->joint.name]++;
        if (joints_by_name.count(joint->joint.name) == 0) {
            joints_by_name[joint->joint.name] = joint;
        }
        if (joint->joint.isMimic()) {
            mimic_targets[joint->joint.name] = joint->joint.mimic->joint;
        }
    });
    for (const auto& [name, count] : joint_name_counts) {
        if (name.empty()) {
            msgs.push_back({ValidationMessage::kError, "Empty joint name found"});
        }
        if (count > 1) {
            msgs.push_back(
                {ValidationMessage::kError, fmt::format("Duplicate joint name: '{}'", name)});
        }
    }

    // Memoize cycle classification across the mimic dependency graph (0=unvisited, 1=safe,
    // 2=cycle).
    std::map<std::string, int> mimic_state;
    auto isInMimicCycle = [&](const std::string& start) -> bool {
        if (auto it = mimic_state.find(start); it != mimic_state.end()) {
            return it->second == 2;
        }
        std::vector<std::string> path;
        std::set<std::string> in_path;
        std::string cur = start;
        bool cyclic = false;
        while (!cur.empty()) {
            if (auto it = mimic_state.find(cur); it != mimic_state.end()) {
                cyclic = (it->second == 2);
                break;
            }
            if (!in_path.insert(cur).second) {
                cyclic = true;
                break;
            }
            path.push_back(cur);
            auto next_it = mimic_targets.find(cur);
            if (next_it == mimic_targets.end()) break;
            cur = next_it->second;
        }
        for (const std::string& node : path) {
            mimic_state[node] = cyclic ? 2 : 1;
        }
        return cyclic;
    };

    // Check constraints that apply to individual joints.
    forEveryJoint([&](const JointNodePtr& jn) {
        const Joint& j = jn->joint;

        if (j.origin && (!isFiniteVec3(j.origin->xyz) || !isFiniteVec3(j.origin->rpy))) {
            msgs.push_back({ValidationMessage::kError,
                            fmt::format("Joint '{}': origin contains non-finite values", j.name)});
        }

        // URDF requires a limit for revolute and prismatic joints.
        if ((j.type == Joint::kRevolute || j.type == Joint::kPrismatic) && !j.limit) {
            msgs.push_back(
                {ValidationMessage::kError,
                 fmt::format("Joint '{}': revolute/prismatic requires <limit>", j.name)});
        }

        // A non-unit axis changes the effective displacement or rotation scale.
        if (j.axis) {
            float len = Vector3Length(j.axis->xyz);
            if (std::abs(len - 1.0f) > 0.01f) {
                msgs.push_back(
                    {ValidationMessage::kWarning,
                     fmt::format("Joint '{}': axis vector not unit length ({:.3f})", j.name, len)});
            }
        }

        // Reversed bounds are legal XML but not a useful finite joint range.
        if (j.limit && j.limit->lower >= j.limit->upper) {
            msgs.push_back({ValidationMessage::kWarning,
                            fmt::format("Joint '{}': limit lower ({}) >= upper ({})", j.name,
                                        j.limit->lower, j.limit->upper)});
        }

        // Mimic targets must be non-empty (parser rejects empty targets), resolve to a joint, and
        // never form a cycle or overflow finite float range.
        if (j.mimic) {
            if (j.mimic->joint.empty()) {
                msgs.push_back(
                    {ValidationMessage::kError,
                     fmt::format("Joint '{}': mimic target joint cannot be empty", j.name)});
            } else if (!std::isfinite(j.mimic->multiplier) || !std::isfinite(j.mimic->offset)) {
                msgs.push_back(
                    {ValidationMessage::kError,
                     fmt::format("Joint '{}': mimic multiplier/offset must be finite", j.name)});
            } else if (joint_name_counts.count(j.mimic->joint) == 0) {
                msgs.push_back({ValidationMessage::kWarning,
                                fmt::format("Joint '{}': mimic references non-existent joint '{}'",
                                            j.name, j.mimic->joint)});
            } else if (isInMimicCycle(j.name)) {
                msgs.push_back({ValidationMessage::kError,
                                fmt::format("Joint '{}': mimic relationship forms a cycle via '{}'",
                                            j.name, j.mimic->joint)});
            } else {
                std::set<const JointNode*> visiting;
                std::function<std::pair<double, bool>(const JointNodePtr&)> evalMimic =
                    [&](const JointNodePtr& cur) -> std::pair<double, bool> {
                    if (!cur->joint.isMimic()) return {static_cast<double>(cur->q), true};
                    auto it = joints_by_name.find(cur->joint.mimic->joint);
                    if (it == joints_by_name.end()) return {static_cast<double>(cur->q), true};
                    if (!visiting.insert(cur.get()).second) return {0.0, true};
                    const auto [tq, ok] = evalMimic(it->second);
                    visiting.erase(cur.get());
                    if (!ok) return {0.0, false};
                    const double eff = static_cast<double>(cur->joint.mimic->multiplier) * tq +
                                       static_cast<double>(cur->joint.mimic->offset);
                    if (!std::isfinite(eff) || std::abs(eff) > static_cast<double>(FLT_MAX)) {
                        return {eff, false};
                    }
                    return {eff, true};
                };
                if (!evalMimic(jn).second) {
                    msgs.push_back(
                        {ValidationMessage::kError,
                         fmt::format("Joint '{}': effective mimic position overflows finite float "
                                     "range",
                                     j.name)});
                }
            }
        }
    });

    auto validateGeometry = [&](const Geometry& geom, const std::string& label) {
        std::visit(
            [&]([[maybe_unused]] const auto& shape) {
                using T = std::decay_t<decltype(shape)>;
                if constexpr (std::is_same_v<T, std::monostate>) {
                    msgs.push_back(
                        {ValidationMessage::kError, fmt::format("{}: missing geometry", label)});
                } else if constexpr (std::is_same_v<T, Box>) {
                    if (shape.size.x <= 0.0f || shape.size.y <= 0.0f || shape.size.z <= 0.0f) {
                        msgs.push_back(
                            {ValidationMessage::kError,
                             fmt::format("{}: box dimensions must be positive ({}, {}, {})", label,
                                         shape.size.x, shape.size.y, shape.size.z)});
                    }
                } else if constexpr (std::is_same_v<T, Cylinder>) {
                    if (shape.radius <= 0.0f || shape.length <= 0.0f) {
                        msgs.push_back(
                            {ValidationMessage::kError,
                             fmt::format("{}: cylinder radius ({}) and length ({}) must be "
                                         "positive",
                                         label, shape.radius, shape.length)});
                    }
                } else if constexpr (std::is_same_v<T, Sphere>) {
                    if (shape.radius <= 0.0f) {
                        msgs.push_back({ValidationMessage::kError,
                                        fmt::format("{}: sphere radius must be positive ({})",
                                                    label, shape.radius)});
                    }
                } else if constexpr (std::is_same_v<T, Mesh>) {
                    if (shape.filename.empty()) {
                        msgs.push_back({ValidationMessage::kError,
                                        fmt::format("{}: mesh filename cannot be empty", label)});
                    } else if (!canGenerateGeometry(geom)) {
                        msgs.push_back({ValidationMessage::kWarning,
                                        fmt::format("{}: mesh file not found ('{}')", label,
                                                    shape.resolved_path)});
                    }
                    if (shape.scale.x == 0.0f || shape.scale.y == 0.0f || shape.scale.z == 0.0f) {
                        msgs.push_back({ValidationMessage::kWarning,
                                        fmt::format("{}: mesh has zero scale component", label)});
                    }
                }
            },
            geom.shape);
    };

    // Check constraints that apply to links, inertia, geometries, and visual references.
    forEveryLink([&](const LinkNodePtr& ln) {
        if (!isFiniteMatrix(ln->w_T_l)) {
            msgs.push_back(
                {ValidationMessage::kError,
                 fmt::format("Link '{}': world transform is non-finite (numeric overflow)",
                             ln->link.name)});
        }

        // Non-positive mass or physically invalid inertia remains exportable for repair.
        if (ln->link.inertial) {
            if (ln->link.inertial->mass <= 0.0f) {
                msgs.push_back({ValidationMessage::kWarning,
                                fmt::format("Link '{}': zero or negative mass", ln->link.name)});
            }

            const Inertia& in = ln->link.inertial->inertia;
            const double d2 =
                static_cast<double>(in.ixx) * in.iyy - static_cast<double>(in.ixy) * in.ixy;
            const double d3 =
                static_cast<double>(in.ixx) *
                    (static_cast<double>(in.iyy) * in.izz - static_cast<double>(in.iyz) * in.iyz) -
                static_cast<double>(in.ixy) *
                    (static_cast<double>(in.ixy) * in.izz - static_cast<double>(in.iyz) * in.ixz) +
                static_cast<double>(in.ixz) *
                    (static_cast<double>(in.ixy) * in.iyz - static_cast<double>(in.iyy) * in.ixz);
            if (in.ixx <= 0.0f || in.iyy <= 0.0f || in.izz <= 0.0f || d2 <= 0.0 || d3 <= 0.0) {
                msgs.push_back({ValidationMessage::kWarning,
                                fmt::format("Link '{}': inertia tensor is not positive definite",
                                            ln->link.name)});
            } else if (in.ixx + in.iyy < in.izz - 1e-6f || in.ixx + in.izz < in.iyy - 1e-6f ||
                       in.iyy + in.izz < in.ixx - 1e-6f) {
                msgs.push_back(
                    {ValidationMessage::kWarning,
                     fmt::format("Link '{}': inertia tensor violates triangle inequality",
                                 ln->link.name)});
            }
        }

        // Validate visual geometries and material references.
        for (size_t i = 0; i < ln->link.visual.size(); ++i) {
            const auto& vis = ln->link.visual[i];
            validateGeometry(vis.geometry, fmt::format("Link '{}' visual {}", ln->link.name, i));
            if (vis.material_name && materials_.count(*vis.material_name) == 0) {
                msgs.push_back(
                    {ValidationMessage::kWarning,
                     fmt::format("Link '{}': visual references non-existent material '{}'",
                                 ln->link.name, *vis.material_name)});
            }
        }

        // Validate collision geometries.
        for (size_t i = 0; i < ln->link.collision.size(); ++i) {
            validateGeometry(ln->link.collision[i].geometry,
                             fmt::format("Link '{}' collision {}", ln->link.name, i));
        }
    });

    return msgs;
}

}  // namespace urdf
