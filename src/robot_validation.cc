#include <fmt/format.h>
#include <raylib.h>
#include <raymath.h>
#include <robot.h>

#include <cmath>
#include <map>
#include <string>
#include <type_traits>
#include <vector>

namespace urdf {

std::vector<ValidationMessage> Robot::validate() const {
    std::vector<ValidationMessage> msgs;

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

    // Joint names are also required to be unique for mimic references.
    std::map<std::string, int> joint_name_counts;
    forEveryJoint([&](const JointNodePtr& joint) { joint_name_counts[joint->joint.name]++; });
    for (const auto& [name, count] : joint_name_counts) {
        if (name.empty()) {
            msgs.push_back({ValidationMessage::kError, "Empty joint name found"});
        }
        if (count > 1) {
            msgs.push_back(
                {ValidationMessage::kError, fmt::format("Duplicate joint name: '{}'", name)});
        }
    }

    // Check constraints that apply to individual joints.
    forEveryJoint([&](const JointNodePtr& jn) {
        const Joint& j = jn->joint;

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

        // Mimic targets must be non-empty (parser rejects empty targets) and resolve to a joint.
        if (j.mimic) {
            if (j.mimic->joint.empty()) {
                msgs.push_back(
                    {ValidationMessage::kError,
                     fmt::format("Joint '{}': mimic target joint cannot be empty", j.name)});
            } else if (joint_name_counts.count(j.mimic->joint) == 0) {
                msgs.push_back({ValidationMessage::kWarning,
                                fmt::format("Joint '{}': mimic references non-existent joint '{}'",
                                            j.name, j.mimic->joint)});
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
