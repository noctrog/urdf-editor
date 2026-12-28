#include <editor_utils.h>
#include <fmt/format.h>
#include <import_mesh.h>
#include <raymath.h>
#include <robot_ops_api.h>

#include <algorithm>
#include <cctype>
#include <cfloat>
#include <cmath>
#include <filesystem>
#include <set>
#include <utility>

namespace ops {

namespace {

// Returns true if `v` is neither NaN nor infinite.
bool isFinite(float v) { return std::isfinite(v); }
// Returns true if `v` is finite and strictly greater than zero.
bool isPositiveFinite(float v) { return std::isfinite(v) && v > 0.0F; }
// Returns true if `v` is finite and representable without overflow in float32.
bool fitsFloat(double v) { return std::isfinite(v) && std::abs(v) <= static_cast<double>(FLT_MAX); }
// Returns true if all three components of `v` are finite.
bool isFiniteVec3(const Vector3& v) { return isFinite(v.x) && isFinite(v.y) && isFinite(v.z); }
// Returns true if all four components of `v` are finite.
bool isFiniteVec4(const Vector4& v) {
    return isFinite(v.x) && isFinite(v.y) && isFinite(v.z) && isFinite(v.w);
}
// Returns true if all four RGBA channels in `c` are finite and within [0, 1].
bool isValidRgba(const Vector4& c) {
    return isFiniteVec4(c) && c.x >= 0.0F && c.x <= 1.0F && c.y >= 0.0F && c.y <= 1.0F &&
           c.z >= 0.0F && c.z <= 1.0F && c.w >= 0.0F && c.w <= 1.0F;
}
// Returns true if both translation and orientation vectors of `o` are finite.
bool isFiniteOrigin(const urdf::Origin& o) { return isFiniteVec3(o.xyz) && isFiniteVec3(o.rpy); }
// Returns true if all 16 entries of matrix `m` are finite.
bool isFiniteMatrix(const Matrix& m) {
    return isFinite(m.m0) && isFinite(m.m1) && isFinite(m.m2) && isFinite(m.m3) && isFinite(m.m4) &&
           isFinite(m.m5) && isFinite(m.m6) && isFinite(m.m7) && isFinite(m.m8) && isFinite(m.m9) &&
           isFinite(m.m10) && isFinite(m.m11) && isFinite(m.m12) && isFinite(m.m13) &&
           isFinite(m.m14) && isFinite(m.m15);
}

// Validates a URDF-persisted identifier against character and byte-length rules.
std::optional<OpError> validatePersistedName(const std::string& value, const std::string& field,
                                             const char* label, bool allow_empty = false,
                                             size_t max_bytes = kMaxPersistedNameBytes) {
    if (auto msg = editor::validatePersistedNameError(value, label, allow_empty, max_bytes)) {
        return OpError{"invalid_argument", field, std::move(*msg)};
    }
    return std::nullopt;
}

// Executes cmd through ctx.history (or directly if ctx.history is null).
CommandResult runCommand(EditContext& ctx, CommandPtr cmd) {
    if (ctx.history) {
        return ctx.history->executeNow(std::move(cmd));
    }
    return cmd ? cmd->execute() : CommandResult::Rejected("invalid_argument", "Null command.");
}

// Validates a geometry value, resolves Mesh::resolved_path relative to urdf_dir, and checks that
// referenced mesh files load cleanly.
std::optional<OpError> validateAndPrepareGeometry(urdf::Geometry& geom, const std::string& urdf_dir,
                                                  const std::string& field) {
    if (!geom.hasShape()) {
        return OpError{"invalid_argument", field, "Geometry shape cannot be empty."};
    }
    if (const auto* box = geom.as<urdf::Box>()) {
        if (!isPositiveFinite(box->size.x) || !isPositiveFinite(box->size.y) ||
            !isPositiveFinite(box->size.z)) {
            return OpError{"invalid_argument", field + ".size",
                           "Box dimensions must be positive finite numbers."};
        }
        return std::nullopt;
    }
    if (const auto* cyl = geom.as<urdf::Cylinder>()) {
        if (!isPositiveFinite(cyl->radius) || !isPositiveFinite(cyl->length)) {
            return OpError{"invalid_argument", field,
                           "Cylinder radius and length must be positive finite numbers."};
        }
        return std::nullopt;
    }
    if (const auto* sph = geom.as<urdf::Sphere>()) {
        if (!isPositiveFinite(sph->radius)) {
            return OpError{"invalid_argument", field + ".radius",
                           "Sphere radius must be a positive finite number."};
        }
        return std::nullopt;
    }
    if (auto* mesh = geom.as<urdf::Mesh>()) {
        if (mesh->filename.empty()) {
            return OpError{"invalid_argument", field + ".filename",
                           "Mesh filename cannot be empty."};
        }
        if (!isFiniteVec3(mesh->scale) || mesh->scale.x == 0.0F || mesh->scale.y == 0.0F ||
            mesh->scale.z == 0.0F) {
            return OpError{"invalid_argument", field + ".scale",
                           "Mesh scale components must be finite and non-zero."};
        }
        if (mesh->resolved_path.empty() || mesh->resolved_path == mesh->filename) {
            mesh->resolved_path = urdf::resolveFilePath(mesh->filename, urdf_dir);
        }
        if (!urdf::hasGeometryModelFactory() && !urdf::validateCpuMeshFile(mesh->resolved_path)) {
            return OpError{"load_failed", field + ".filename",
                           fmt::format("Mesh file '{}' could not be loaded ('{}').", mesh->filename,
                                       mesh->resolved_path)};
        }
        return std::nullopt;
    }
    return std::nullopt;
}

// Validates finite origin, positive mass, and finite non-negative diagonal inertia terms.
std::optional<OpError> validateInertial(const urdf::Inertial& in, const std::string& field) {
    if (!isFiniteOrigin(in.origin)) {
        return OpError{"invalid_argument", field + ".origin",
                       "Inertial origin must have finite xyz and rpy values."};
    }
    if (!isPositiveFinite(in.mass)) {
        return OpError{"invalid_argument", field + ".mass",
                       "Inertial mass must be a positive finite number."};
    }
    const urdf::Inertia& t = in.inertia;
    if (!isFinite(t.ixx) || !isFinite(t.iyy) || !isFinite(t.izz) || !isFinite(t.ixy) ||
        !isFinite(t.ixz) || !isFinite(t.iyz)) {
        return OpError{"invalid_argument", field + ".inertia",
                       "Inertia tensor components must be finite."};
    }
    if (t.ixx < 0.0F || t.iyy < 0.0F || t.izz < 0.0F) {
        return OpError{"invalid_argument", field + ".inertia",
                       "Diagonal inertia components (ixx, iyy, izz) cannot be negative."};
    }
    return std::nullopt;
}

// Validates joint limits: finite bounds, lower <= upper, and non-negative effort/velocity.
std::optional<OpError> validateLimit(const urdf::Limit& lim, const std::string& field) {
    if (!isFinite(lim.lower) || !isFinite(lim.upper) || !isFinite(lim.effort) ||
        !isFinite(lim.velocity)) {
        return OpError{"invalid_argument", field, "Joint limit values must be finite."};
    }
    if (lim.lower > lim.upper) {
        return OpError{
            "invalid_argument", field,
            fmt::format("Joint limit lower ({}) exceeds upper ({}).", lim.lower, lim.upper)};
    }
    if (lim.effort < 0.0F || lim.velocity < 0.0F) {
        return OpError{"invalid_argument", field,
                       "Joint effort and velocity limits cannot be negative."};
    }
    return std::nullopt;
}

// Validates that a joint axis vector is finite and has non-zero length.
std::optional<OpError> validateAxis(const urdf::Axis& ax, const std::string& field) {
    if (!isFiniteVec3(ax.xyz)) {
        return OpError{"invalid_argument", field, "Joint axis components must be finite."};
    }
    if (Vector3Length(ax.xyz) <= 1e-6F) {
        return OpError{"invalid_argument", field, "Joint axis cannot be the zero vector."};
    }
    return std::nullopt;
}

// Validates that joint damping and friction parameters are finite.
std::optional<OpError> validateDynamics(const urdf::Dynamics& dyn, const std::string& field) {
    if (!isFinite(dyn.damping) || !isFinite(dyn.friction)) {
        return OpError{"invalid_argument", field, "Joint dynamics values must be finite."};
    }
    return std::nullopt;
}

// Validates mimic parameters, target joint existence, and absence of mimic cycles.
std::optional<OpError> validateMimic(const urdf::Robot& robot, const std::string& joint_name,
                                     const urdf::Mimic& mim, const std::string& field) {
    if (mim.joint.empty()) {
        return OpError{"invalid_argument", field + ".joint", "Mimic target joint cannot be empty."};
    }
    if (!isFinite(mim.multiplier) || !isFinite(mim.offset)) {
        return OpError{"invalid_argument", field,
                       "Mimic multiplier and offset must be finite numbers."};
    }
    auto target_joint = findJointStrict(robot, mim.joint);
    if (!target_joint.ok) {
        return OpError{"not_found", field + ".joint",
                       fmt::format("Mimic target joint '{}' does not exist.", mim.joint)};
    }
    if (urdf::hasMimicCycle(robot, joint_name, mim.joint)) {
        return OpError{"cycle", field + ".joint",
                       fmt::format("Setting mimic on '{}' -> '{}' creates a mimic cycle.",
                                   joint_name, mim.joint)};
    }
    return std::nullopt;
}

// Multiplies matrices in standard mathematical order (left * right).
Matrix matMul(const Matrix& left, const Matrix& right) { return MatrixMultiply(right, left); }

// Returns true if geometry placed at link_world * origin produces a finite world matrix and finite
// world bounds (when local bounds are available).
bool areGeometryWorldBoundsFinite(const urdf::Geometry& geom,
                                  const std::optional<urdf::Origin>& origin,
                                  const Model* loaded_model, const Matrix& link_world) {
    const Matrix local_mat = origin ? origin->toMatrix() : MatrixIdentity();
    const Matrix world_mat = MatrixMultiply(local_mat, link_world);
    if (!isFiniteMatrix(world_mat)) return false;
    if (urdf::computeGeometryWorldBounds(geom, world_mat, loaded_model).valid) return true;
    // Distinguish unmeasurable/missing local geometry (allowed) from world transform overflow.
    return !urdf::computeGeometryLocalBounds(geom, loaded_model).valid;
}

// Virtual edits overlaid onto a robot during read-only prospective kinematics validation.
struct ProspectiveOverrides {
    // Candidate joint coordinates keyed by joint name.
    std::map<std::string, float> q_overrides;
    // Candidate mimic definitions keyed by joint name (std::nullopt clears mimic).
    std::map<std::string, std::optional<urdf::Mimic>> mimic_overrides;
    // Non-owning pointer to a joint whose type, origin, or axis is being edited.
    const urdf::JointNode* edited_joint = nullptr;
    // Replacement joint type for `edited_joint`, if changing.
    std::optional<urdf::Joint::Type> edited_type;
    // Replacement optional origin for `edited_joint`, if changing.
    std::optional<std::optional<urdf::Origin>> edited_origin;
    // Replacement optional axis for `edited_joint`, if changing.
    std::optional<std::optional<urdf::Axis>> edited_axis;
    // Non-owning pointer to a joint being moved to a new parent link.
    const urdf::JointNode* reparented_joint = nullptr;
    // Non-owning pointer to the destination parent link for `reparented_joint`.
    const urdf::LinkNode* reparent_new_parent = nullptr;
    // Non-owning pointer to the parent link receiving a newly constructed joint.
    const urdf::LinkNode* added_parent = nullptr;
    // Non-owning pointer to the newly constructed joint not yet attached to the tree.
    const urdf::JointNode* added_joint = nullptr;
};

// Simulates mimic evaluation and forward kinematics without mutating robot, rejecting any
// prospective mimic overflow, non-finite world link transform, or non-finite geometry bounds.
std::optional<OpError> validateProspectiveKinematics(const urdf::Robot& robot,
                                                     const ProspectiveOverrides& ov,
                                                     const std::string& field) {
    std::map<std::string, float> base_q;
    std::map<std::string, std::optional<urdf::Mimic>> mimics;
    auto recordJoint = [&](const urdf::JointNode* jn) {
        if (!jn || base_q.count(jn->joint.name) > 0) return;
        base_q[jn->joint.name] = jn->q;
        mimics[jn->joint.name] = jn->joint.mimic;
    };
    robot.forEveryJoint([&](const urdf::JointNodePtr& jn) { recordJoint(jn.get()); });
    if (ov.added_joint) recordJoint(ov.added_joint);
    for (const auto& [name, val] : ov.q_overrides) base_q[name] = val;
    for (const auto& [name, m] : ov.mimic_overrides) mimics[name] = m;

    std::map<std::string, float> resolved_q;
    std::function<std::pair<double, bool>(const std::string&, std::set<std::string>&)> eval =
        [&](const std::string& name, std::set<std::string>& visiting) -> std::pair<double, bool> {
        auto mit = mimics.find(name);
        if (mit == mimics.end() || !mit->second || mit->second->joint.empty()) {
            auto qit = base_q.find(name);
            return {qit != base_q.end() ? static_cast<double>(qit->second) : 0.0, true};
        }
        if (!visiting.insert(name).second) return {0.0, true};
        const std::string& target = mit->second->joint;
        if (base_q.count(target) == 0) {
            visiting.erase(name);
            return {static_cast<double>(base_q[name]), true};
        }
        const auto [tq, ok] = eval(target, visiting);
        visiting.erase(name);
        if (!ok) return {0.0, false};
        const double eff = static_cast<double>(mit->second->multiplier) * tq +
                           static_cast<double>(mit->second->offset);
        if (!std::isfinite(eff) || std::abs(eff) > static_cast<double>(FLT_MAX)) {
            return {eff, false};
        }
        return {eff, true};
    };

    for (const auto& [name, q_val] : base_q) {
        (void)q_val;
        std::set<std::string> visiting;
        const auto [eff, ok] = eval(name, visiting);
        if (!ok) {
            return OpError{
                "invalid_argument", "mimic",
                fmt::format("Effective mimic position for joint '{}' overflows finite float range.",
                            name)};
        }
        resolved_q[name] = static_cast<float>(eff);
    }

    const urdf::LinkNodePtr root = robot.getRoot();
    if (!root) return std::nullopt;

    std::optional<OpError> overflow_err;
    auto checkLink = [&](const urdf::LinkNode* link, const Matrix& w_t_l) -> bool {
        if (!isFiniteMatrix(w_t_l)) {
            overflow_err =
                OpError{"invalid_argument", field,
                        fmt::format("World transform for link '{}' overflows finite float range.",
                                    link->link.name)};
            return false;
        }
        for (size_t i = 0; i < link->link.visual.size(); ++i) {
            if (!areGeometryWorldBoundsFinite(link->link.visual[i].geometry,
                                              link->link.visual[i].origin, link->visualModel(i),
                                              w_t_l)) {
                overflow_err =
                    OpError{"invalid_argument", field,
                            fmt::format("Visual {} on link '{}' overflows finite float bounds.", i,
                                        link->link.name)};
                return false;
            }
        }
        for (size_t i = 0; i < link->link.collision.size(); ++i) {
            if (!areGeometryWorldBoundsFinite(link->link.collision[i].geometry,
                                              link->link.collision[i].origin,
                                              link->collisionModel(i), w_t_l)) {
                overflow_err =
                    OpError{"invalid_argument", field,
                            fmt::format("Collision {} on link '{}' overflows finite float bounds.",
                                        i, link->link.name)};
                return false;
            }
        }
        return true;
    };

    std::function<bool(const urdf::LinkNode*, const Matrix&)> walk =
        [&](const urdf::LinkNode* link, const Matrix& w_t_p) -> bool {
        if (!link) return true;
        if (!checkLink(link, w_t_p)) return false;

        auto visitJoint = [&](const urdf::JointNode* jn) -> bool {
            if (!jn || !jn->child) return true;
            const urdf::Joint::Type jtype =
                (jn == ov.edited_joint && ov.edited_type) ? *ov.edited_type : jn->joint.type;
            const std::optional<urdf::Origin>& jorigin =
                (jn == ov.edited_joint && ov.edited_origin) ? *ov.edited_origin : jn->joint.origin;
            const std::optional<urdf::Axis>& jaxis =
                (jn == ov.edited_joint && ov.edited_axis) ? *ov.edited_axis : jn->joint.axis;

            const Matrix p_t_j = jorigin ? jorigin->toMatrix() : MatrixIdentity();
            Matrix j_t_c = MatrixIdentity();
            if (jtype == urdf::Joint::kRevolute || jtype == urdf::Joint::kContinuous ||
                jtype == urdf::Joint::kPrismatic) {
                auto qit = resolved_q.find(jn->joint.name);
                const float q_eff = qit != resolved_q.end() ? qit->second : jn->q;
                const Vector3 ax = jaxis ? jaxis->xyz : Vector3{1.0F, 0.0F, 0.0F};
                const float ax_len = Vector3Length(ax);
                if (ax_len > 1e-6F) {
                    const Vector3 unit_ax = Vector3Scale(ax, 1.0F / ax_len);
                    if (jtype == urdf::Joint::kPrismatic) {
                        const Vector3 d = Vector3Scale(unit_ax, q_eff);
                        j_t_c = MatrixTranslate(d.x, d.y, d.z);
                    } else {
                        j_t_c = MatrixRotate(unit_ax, q_eff);
                    }
                }
            }
            const Matrix w_t_c = matMul(w_t_p, matMul(p_t_j, j_t_c));
            return walk(jn->child.get(), w_t_c);
        };

        for (const auto& jn : link->children) {
            if (ov.reparented_joint && jn.get() == ov.reparented_joint) continue;
            if (!visitJoint(jn.get())) return false;
        }
        if (ov.reparented_joint && ov.reparent_new_parent == link) {
            if (!visitJoint(ov.reparented_joint)) return false;
        }
        if (ov.added_joint && ov.added_parent == link) {
            if (!visitJoint(ov.added_joint)) return false;
        }
        return true;
    };

    if (!walk(root.get(), MatrixIdentity())) {
        return overflow_err;
    }
    return std::nullopt;
}

// Checks whether opaque top-level XML blocks (<transmission>, <gazebo>, etc.) mention token.
void collectOpaqueXmlWarnings(const urdf::Robot& robot, const std::string& token,
                              const std::string& action, std::vector<std::string>& warnings) {
    if (token.empty()) return;
    size_t tx_hits = 0;
    for (const std::string& xml : robot.getTransmissions()) {
        if (xml.find(token) != std::string::npos) ++tx_hits;
    }
    if (tx_hits > 0) {
        warnings.push_back(
            fmt::format("{} '{}': {} opaque <transmission> block(s) mention this name and were "
                        "not automatically rewritten.",
                        action, token, tx_hits));
    }
    size_t extra_hits = 0;
    for (const std::string& xml : robot.getExtraXml()) {
        if (xml.find(token) != std::string::npos) ++extra_hits;
    }
    if (extra_hits > 0) {
        warnings.push_back(fmt::format(
            "{} '{}': {} opaque top-level XML extension(s) mention this name and were not "
            "automatically rewritten.",
            action, token, extra_hits));
    }
}

// Recursively collects all joint and link names in the subtree rooted at `root_joint`.
void collectSubtreeNames(const urdf::JointNodePtr& root_joint, std::vector<std::string>& links,
                         std::vector<std::string>& joints) {
    if (!root_joint) return;
    joints.push_back(root_joint->joint.name);
    if (!root_joint->child) return;
    links.push_back(root_joint->child->link.name);
    for (const auto& child_j : root_joint->child->children) {
        collectSubtreeNames(child_j, links, joints);
    }
}

// Computes world bounds for one geometry placed at link_world * origin.
// Returns false if transformed bounds overflow finite float range.
bool accumulateGeometryBounds(const urdf::Geometry& geom, const std::optional<urdf::Origin>& origin,
                              const Model* loaded_model, const Matrix& link_world,
                              BoundsInfo& out) {
    const Matrix local_mat = origin ? origin->toMatrix() : MatrixIdentity();
    const Matrix world_mat = MatrixMultiply(local_mat, link_world);
    const urdf::LocalBounds wb = urdf::computeGeometryWorldBounds(geom, world_mat, loaded_model);
    if (!wb.valid) {
        // Distinguish unmeasurable/missing local geometry (skipped) from world transform overflow.
        if (!urdf::computeGeometryLocalBounds(geom, loaded_model).valid) {
            ++out.skipped_geometries;
            return true;
        }
        return false;
    }
    if (!out.valid) {
        out.min_pt = wb.min_pt;
        out.max_pt = wb.max_pt;
        out.valid = true;
    } else {
        out.min_pt.x = std::min(out.min_pt.x, wb.min_pt.x);
        out.min_pt.y = std::min(out.min_pt.y, wb.min_pt.y);
        out.min_pt.z = std::min(out.min_pt.z, wb.min_pt.z);
        out.max_pt.x = std::max(out.max_pt.x, wb.max_pt.x);
        out.max_pt.y = std::max(out.max_pt.y, wb.max_pt.y);
        out.max_pt.z = std::max(out.max_pt.z, wb.max_pt.z);
    }
    return true;
}

}  // namespace

std::optional<urdf::Joint::Type> parseJointType(const std::string& type_str) {
    if (type_str == "revolute") return urdf::Joint::kRevolute;
    if (type_str == "continuous") return urdf::Joint::kContinuous;
    if (type_str == "prismatic") return urdf::Joint::kPrismatic;
    if (type_str == "fixed") return urdf::Joint::kFixed;
    if (type_str == "floating") return urdf::Joint::kFloating;
    if (type_str == "planar") return urdf::Joint::kPlanar;
    return std::nullopt;
}

const char* jointTypeToString(urdf::Joint::Type type) {
    switch (type) {
        case urdf::Joint::kRevolute:
            return "revolute";
        case urdf::Joint::kContinuous:
            return "continuous";
        case urdf::Joint::kPrismatic:
            return "prismatic";
        case urdf::Joint::kFixed:
            return "fixed";
        case urdf::Joint::kFloating:
            return "floating";
        case urdf::Joint::kPlanar:
            return "planar";
        case urdf::Joint::kNumJointTypes:
            break;
    }
    return "fixed";
}

OpResult<urdf::LinkNodePtr> findLinkStrict(const urdf::Robot& robot, const std::string& name) {
    if (name.empty()) {
        return OpResult<urdf::LinkNodePtr>::Failure("invalid_argument",
                                                    "Link name cannot be empty.", "link");
    }
    urdf::LinkNodePtr match;
    size_t count = 0;
    robot.forEveryLink([&](const urdf::LinkNodePtr& l) {
        if (l->link.name == name) {
            if (!match) match = l;
            ++count;
        }
    });
    if (count == 0) {
        return OpResult<urdf::LinkNodePtr>::Failure(
            "not_found", fmt::format("Link '{}' does not exist.", name), "link");
    }
    if (count > 1) {
        return OpResult<urdf::LinkNodePtr>::Failure(
            "ambiguous", fmt::format("Link name '{}' is duplicated ({} links match).", name, count),
            "link");
    }
    return OpResult<urdf::LinkNodePtr>::Success(std::move(match));
}

OpResult<urdf::JointNodePtr> findJointStrict(const urdf::Robot& robot, const std::string& name) {
    if (name.empty()) {
        return OpResult<urdf::JointNodePtr>::Failure("invalid_argument",
                                                     "Joint name cannot be empty.", "joint");
    }
    urdf::JointNodePtr match;
    size_t count = 0;
    robot.forEveryJoint([&](const urdf::JointNodePtr& j) {
        if (j->joint.name == name) {
            if (!match) match = j;
            ++count;
        }
    });
    if (count == 0) {
        return OpResult<urdf::JointNodePtr>::Failure(
            "not_found", fmt::format("Joint '{}' does not exist.", name), "joint");
    }
    if (count > 1) {
        return OpResult<urdf::JointNodePtr>::Failure(
            "ambiguous",
            fmt::format("Joint name '{}' is duplicated ({} joints match).", name, count), "joint");
    }
    return OpResult<urdf::JointNodePtr>::Success(std::move(match));
}

OpResult<TransformInfo> getLinkTransform(const urdf::Robot& robot, const std::string& link_name) {
    auto found = findLinkStrict(robot, link_name);
    if (!found.value) {
        return OpResult<TransformInfo>::Failure(found.error.code, found.error.message,
                                                found.error.field);
    }
    const Matrix& m = (*found.value)->w_T_l;
    const Vector3 pos = urdf::PosFromMatrix(m);
    const Vector3 rpy = urdf::MatrixToXYZ(m);
    if (!isFiniteMatrix(m) || !isFiniteVec3(pos) || !isFiniteVec3(rpy)) {
        return OpResult<TransformInfo>::Failure(
            "invalid_argument",
            fmt::format("World transform for link '{}' is non-finite.", link_name));
    }
    return OpResult<TransformInfo>::Success({pos, rpy, m});
}

OpResult<TransformInfo> getJointTransform(const urdf::Robot& robot, const std::string& joint_name) {
    auto found = findJointStrict(robot, joint_name);
    if (!found.value) {
        return OpResult<TransformInfo>::Failure(found.error.code, found.error.message,
                                                found.error.field);
    }
    const urdf::JointNodePtr& jn = *found.value;
    auto parent = jn->parent.lock();
    const Matrix w_t_p = parent ? parent->w_T_l : MatrixIdentity();
    const auto& j_origin = jn->joint.origin;
    const Matrix p_t_j = j_origin ? j_origin->toMatrix() : MatrixIdentity();
    const Matrix w_t_j = matMul(w_t_p, p_t_j);
    const Vector3 pos = urdf::PosFromMatrix(w_t_j);
    const Vector3 rpy = urdf::MatrixToXYZ(w_t_j);
    if (!isFiniteMatrix(w_t_j) || !isFiniteVec3(pos) || !isFiniteVec3(rpy)) {
        return OpResult<TransformInfo>::Failure(
            "invalid_argument",
            fmt::format("World transform for joint '{}' is non-finite.", joint_name));
    }
    return OpResult<TransformInfo>::Success({pos, rpy, w_t_j});
}

OpResult<BoundsInfo> computeBounds(const urdf::Robot& robot,
                                   const std::optional<std::string>& link_name) {
    BoundsInfo out;
    bool overflowed = false;
    auto processLink = [&](const urdf::LinkNodePtr& link) {
        if (overflowed) return;
        for (size_t i = 0; i < link->link.visual.size(); ++i) {
            if (!accumulateGeometryBounds(link->link.visual[i].geometry,
                                          link->link.visual[i].origin, link->visualModel(i),
                                          link->w_T_l, out)) {
                overflowed = true;
                return;
            }
        }
        for (size_t i = 0; i < link->link.collision.size(); ++i) {
            if (!accumulateGeometryBounds(link->link.collision[i].geometry,
                                          link->link.collision[i].origin, link->collisionModel(i),
                                          link->w_T_l, out)) {
                overflowed = true;
                return;
            }
        }
    };

    if (link_name) {
        auto found = findLinkStrict(robot, *link_name);
        if (!found.value) {
            return OpResult<BoundsInfo>::Failure(found.error.code, found.error.message,
                                                 found.error.field);
        }
        processLink(*found.value);
    } else {
        robot.forEveryLink(processLink);
    }

    if (overflowed) {
        return OpResult<BoundsInfo>::Failure("invalid_argument",
                                             "Computed bounds overflow finite float range.");
    }
    if (out.valid) {
        const double sx = static_cast<double>(out.max_pt.x) - static_cast<double>(out.min_pt.x);
        const double sy = static_cast<double>(out.max_pt.y) - static_cast<double>(out.min_pt.y);
        const double sz = static_cast<double>(out.max_pt.z) - static_cast<double>(out.min_pt.z);
        const double cx =
            0.5 * (static_cast<double>(out.min_pt.x) + static_cast<double>(out.max_pt.x));
        const double cy =
            0.5 * (static_cast<double>(out.min_pt.y) + static_cast<double>(out.max_pt.y));
        const double cz =
            0.5 * (static_cast<double>(out.min_pt.z) + static_cast<double>(out.max_pt.z));
        if (!fitsFloat(sx) || !fitsFloat(sy) || !fitsFloat(sz) || !fitsFloat(cx) ||
            !fitsFloat(cy) || !fitsFloat(cz)) {
            return OpResult<BoundsInfo>::Failure("invalid_argument",
                                                 "Computed bounds overflow finite float range.");
        }
        out.size = {static_cast<float>(sx), static_cast<float>(sy), static_cast<float>(sz)};
        out.center = {static_cast<float>(cx), static_cast<float>(cy), static_cast<float>(cz)};
    }
    return OpResult<BoundsInfo>::Success(out);
}

std::vector<JointPoseEntry> getPose(const urdf::Robot& robot) {
    std::vector<JointPoseEntry> entries;
    robot.forEveryJoint([&](const urdf::JointNodePtr& jn) {
        if (!jn->joint.isArticulated()) return;
        JointPoseEntry e;
        e.name = jn->joint.name;
        e.type = jn->joint.type;
        e.q = jn->q;
        e.is_mimic = jn->joint.isMimic();
        if (e.is_mimic) {
            e.mimic_joint = jn->joint.mimic->joint;
        }
        if (jn->joint.limit && jn->joint.type != urdf::Joint::kContinuous) {
            e.lower = jn->joint.limit->lower;
            e.upper = jn->joint.limit->upper;
        }
        entries.push_back(std::move(e));
    });
    return entries;
}

OpResult<PoseApplyResult> applyPose(urdf::Robot& robot, const std::map<std::string, float>& targets,
                                    bool reset_first, bool clamp_to_limits, bool strict) {
    PoseApplyResult result;
    std::map<std::string, urdf::JointNodePtr> joints_by_name;
    robot.forEveryJoint([&](const urdf::JointNodePtr& jn) {
        if (joints_by_name.count(jn->joint.name) == 0) {
            joints_by_name[jn->joint.name] = jn;
        }
    });

    // Simulate candidate q values first so mimic overflow is rejected without mutating robot.
    std::map<std::string, float> candidate_q;
    bool changed = false;
    if (reset_first) {
        robot.forEveryJoint([&](const urdf::JointNodePtr& jn) {
            if (jn->joint.isArticulated() && !jn->joint.isMimic()) {
                const editor::JointRange range = editor::jointMotionRange(jn->joint);
                candidate_q[jn->joint.name] = std::clamp(0.0F, range.min, range.max);
            }
        });
    }

    for (const auto& [name, raw_val] : targets) {
        auto it = joints_by_name.find(name);
        if (it == joints_by_name.end()) {
            result.unknown.push_back(name);
            continue;
        }
        const urdf::JointNodePtr& jn = it->second;
        if (!jn->joint.isArticulated()) {
            result.rejected[name] = fmt::format("Joint '{}' is '{}' and not articulated.", name,
                                                jointTypeToString(jn->joint.type));
            continue;
        }
        if (jn->joint.isMimic()) {
            result.mimic_driven.push_back(name);
            continue;
        }
        if (!isFinite(raw_val)) {
            result.rejected[name] = "Joint value must be finite.";
            continue;
        }
        float val = raw_val;
        if (clamp_to_limits && (jn->joint.type == urdf::Joint::kRevolute ||
                                jn->joint.type == urdf::Joint::kPrismatic)) {
            if (const auto& lim = jn->joint.limit; lim && lim->upper >= lim->lower) {
                const float clamped = std::clamp(val, lim->lower, lim->upper);
                if (clamped != val) {
                    result.clamped[name] = clamped;
                }
                val = clamped;
            }
        }
        candidate_q[name] = val;
        result.applied[name] = val;
    }

    if (strict) {
        if (!result.unknown.empty()) {
            std::string joined;
            for (size_t i = 0; i < result.unknown.size(); ++i) {
                if (i > 0) joined += ", ";
                joined += "'" + result.unknown[i] + "'";
            }
            return OpResult<PoseApplyResult>::Failure(
                "not_found", fmt::format("Unknown joint(s) in pose: {}.", joined), "joints");
        }
        if (!result.mimic_driven.empty()) {
            const std::string& name = result.mimic_driven.front();
            std::string leader;
            if (auto it = joints_by_name.find(name); it != joints_by_name.end()) {
                if (const auto& mimic = it->second->joint.mimic) {
                    leader = mimic->joint;
                }
            }
            const std::string msg =
                leader.empty()
                    ? fmt::format("Joint '{}' is mimic-driven and cannot be set directly.", name)
                    : fmt::format("Joint '{}' is mimic-driven by '{}'; set '{}' instead.", name,
                                  leader, leader);
            return OpResult<PoseApplyResult>::Failure("invalid_argument", msg, "joints");
        }
        if (!result.rejected.empty()) {
            const auto& [name, reason] = *result.rejected.begin();
            return OpResult<PoseApplyResult>::Failure(
                "invalid_argument", fmt::format("Joint '{}' rejected: {}", name, reason), "joints");
        }
    }

    ProspectiveOverrides pose_ov;
    pose_ov.q_overrides = candidate_q;
    if (auto err = validateProspectiveKinematics(robot, pose_ov, "positions")) {
        return OpResult<PoseApplyResult>::Failure(err->code, err->message, err->field);
    }

    std::map<std::string, float> prev_effective;
    robot.forEveryJoint([&](const urdf::JointNodePtr& jn) {
        if (jn->joint.isArticulated()) {
            prev_effective[jn->joint.name] = jn->q;
        }
    });

    for (const auto& [name, val] : candidate_q) {
        auto it = joints_by_name.find(name);
        if (it != joints_by_name.end() && it->second->q != val) {
            it->second->q = val;
            changed = true;
        }
    }

    // Skip FK on no-op requests so robot.poseRevision() only advances when q actually changes.
    if (changed) {
        robot.forwardKinematics();
    }
    robot.forEveryJoint([&](const urdf::JointNodePtr& jn) {
        if (jn->joint.isArticulated()) {
            result.effective[jn->joint.name] = jn->q;
            if (auto pit = prev_effective.find(jn->joint.name);
                pit == prev_effective.end() || pit->second != jn->q) {
                result.changed_joints[jn->joint.name] = jn->q;
            }
        }
    });

    return OpResult<PoseApplyResult>::Success(std::move(result), changed);
}

OpResult<void> renameRobot(EditContext& ctx, const std::string& new_name) {
    if (!ctx.robot) return OpResult<void>::Failure("no_robot", "No robot is loaded.");
    if (auto err = validatePersistedName(new_name, "name", "Robot name")) {
        return OpResult<void>::Failure(err->code, err->message, err->field);
    }
    const std::string old_name = ctx.robot->getName();
    if (old_name == new_name) {
        return OpResult<void>::Success(/*did_change=*/false);
    }
    auto cmd = std::make_shared<UpdatePropertyCommand<std::string>>(
        [robot = ctx.robot]() -> std::string* { return &robot->getMutableName(); }, old_name,
        new_name);
    const CommandResult res = runCommand(ctx, std::move(cmd));
    if (!res.ok()) return OpResult<void>::Failure(res.code, res.message);
    return OpResult<void>::Success(res.applied());
}

OpResult<AddJointResult> addJoint(EditContext& ctx, const AddJointSpec& spec) {
    if (!ctx.robot) return OpResult<AddJointResult>::Failure("no_robot", "No robot is loaded.");
    if (auto err = validatePersistedName(spec.joint_name, "joint_name", "Joint name")) {
        return OpResult<AddJointResult>::Failure(err->code, err->message, err->field);
    }
    if (auto err = validatePersistedName(spec.child_link, "child_link", "Child link name")) {
        return OpResult<AddJointResult>::Failure(err->code, err->message, err->field);
    }
    auto parent_res = findLinkStrict(*ctx.robot, spec.parent_link);
    if (!parent_res.value) {
        return OpResult<AddJointResult>::Failure(parent_res.error.code, parent_res.error.message,
                                                 "parent_link");
    }
    const urdf::LinkNodePtr parent_link = *parent_res.value;
    bool dup_joint = false;
    bool dup_link = false;
    ctx.robot->forEveryJoint([&](const urdf::JointNodePtr& j) {
        if (j->joint.name == spec.joint_name) dup_joint = true;
    });
    ctx.robot->forEveryLink([&](const urdf::LinkNodePtr& l) {
        if (l->link.name == spec.child_link) dup_link = true;
    });
    if (dup_joint) {
        return OpResult<AddJointResult>::Failure(
            "duplicate_name", fmt::format("Joint '{}' already exists.", spec.joint_name),
            "joint_name");
    }
    if (dup_link) {
        return OpResult<AddJointResult>::Failure(
            "duplicate_name", fmt::format("Link '{}' already exists.", spec.child_link),
            "child_link");
    }
    if ((spec.type == urdf::Joint::kRevolute || spec.type == urdf::Joint::kPrismatic) &&
        !spec.limit) {
        return OpResult<AddJointResult>::Failure(
            "invalid_argument",
            fmt::format("Joint '{}' of type '{}' requires a limit.", spec.joint_name,
                        jointTypeToString(spec.type)),
            "limit");
    }
    if (spec.origin && !isFiniteOrigin(*spec.origin)) {
        return OpResult<AddJointResult>::Failure(
            "invalid_argument", "Joint origin must have finite xyz and rpy.", "origin");
    }
    if (spec.axis) {
        if (auto err = validateAxis(*spec.axis, "axis")) {
            return OpResult<AddJointResult>::Failure(err->code, err->message, err->field);
        }
    }
    if (spec.limit) {
        if (auto err = validateLimit(*spec.limit, "limit")) {
            return OpResult<AddJointResult>::Failure(err->code, err->message, err->field);
        }
    }
    if (spec.dynamics) {
        if (auto err = validateDynamics(*spec.dynamics, "dynamics")) {
            return OpResult<AddJointResult>::Failure(err->code, err->message, err->field);
        }
    }
    if (spec.mimic) {
        if (auto err = validateMimic(*ctx.robot, spec.joint_name, *spec.mimic, "mimic")) {
            return OpResult<AddJointResult>::Failure(err->code, err->message, err->field);
        }
    }

    urdf::Link child_link_data(spec.child_link);
    if (spec.child_inertial) {
        if (auto err = validateInertial(*spec.child_inertial, "child.inertial")) {
            return OpResult<AddJointResult>::Failure(err->code, err->message, err->field);
        }
        child_link_data.inertial = *spec.child_inertial;
    }

    const std::string& urdf_dir = ctx.robot->getUrdfDir();
    for (size_t i = 0; i < spec.child_visuals.size(); ++i) {
        urdf::Visual vis = spec.child_visuals[i];
        if (vis.name) {
            if (auto err = validatePersistedName(
                    *vis.name, fmt::format("child.visuals[{}].name", i), "Visual name",
                    /*allow_empty=*/true)) {
                return OpResult<AddJointResult>::Failure(err->code, err->message, err->field);
            }
        }
        if (vis.material_name) {
            if (auto err = validatePersistedName(*vis.material_name,
                                                 fmt::format("child.visuals[{}].material", i),
                                                 "Visual material name")) {
                return OpResult<AddJointResult>::Failure(err->code, err->message, err->field);
            }
        }
        if (vis.origin && !isFiniteOrigin(*vis.origin)) {
            return OpResult<AddJointResult>::Failure("invalid_argument",
                                                     "Visual origin must have finite xyz and rpy.",
                                                     fmt::format("child.visuals[{}].origin", i));
        }
        if (auto err = validateAndPrepareGeometry(vis.geometry, urdf_dir,
                                                  fmt::format("child.visuals[{}].geometry", i))) {
            return OpResult<AddJointResult>::Failure(err->code, err->message, err->field);
        }
        child_link_data.visual.push_back(std::move(vis));
    }
    for (size_t i = 0; i < spec.child_collisions.size(); ++i) {
        urdf::Collision col = spec.child_collisions[i];
        if (col.name) {
            if (auto err = validatePersistedName(
                    *col.name, fmt::format("child.collisions[{}].name", i), "Collision name",
                    /*allow_empty=*/true)) {
                return OpResult<AddJointResult>::Failure(err->code, err->message, err->field);
            }
        }
        if (col.origin && !isFiniteOrigin(*col.origin)) {
            return OpResult<AddJointResult>::Failure(
                "invalid_argument", "Collision origin must have finite xyz and rpy.",
                fmt::format("child.collisions[{}].origin", i));
        }
        if (auto err = validateAndPrepareGeometry(
                col.geometry, urdf_dir, fmt::format("child.collisions[{}].geometry", i))) {
            return OpResult<AddJointResult>::Failure(err->code, err->message, err->field);
        }
        child_link_data.collision.push_back(std::move(col));
    }

    auto child_node = std::make_shared<urdf::LinkNode>(std::move(child_link_data), nullptr);
    urdf::Joint joint_data(spec.joint_name.c_str(), parent_link->link.name.c_str(),
                           spec.child_link.c_str(), jointTypeToString(spec.type));
    joint_data.origin = spec.origin;
    joint_data.axis = spec.axis;
    joint_data.limit = spec.limit;
    joint_data.dynamics = spec.dynamics;
    joint_data.mimic = spec.mimic;
    joint_data.calibration = spec.calibration;
    joint_data.safety_controller = spec.safety_controller;

    auto joint_node =
        std::make_shared<urdf::JointNode>(std::move(joint_data), parent_link, child_node);
    child_node->parent = joint_node;

    ProspectiveOverrides add_ov;
    add_ov.added_parent = parent_link.get();
    add_ov.added_joint = joint_node.get();
    if (auto err = validateProspectiveKinematics(*ctx.robot, add_ov, "origin")) {
        return OpResult<AddJointResult>::Failure(err->code, err->message, err->field);
    }

    auto cmd = std::make_shared<CreateJointCommand>(joint_node, parent_link, ctx.robot, ctx.shader);
    const CommandResult res = runCommand(ctx, cmd);
    if (!res.ok()) {
        return OpResult<AddJointResult>::Failure(res.code, res.message);
    }
    return OpResult<AddJointResult>::Success(AddJointResult{spec.joint_name, spec.child_link},
                                             res.applied());
}

namespace {

// Executes a subtree deletion rooted at `joint_node`, collecting mimic and opaque XML warnings.
OpResult<DeleteResult> deleteJointNode(EditContext& ctx, const urdf::JointNodePtr& joint_node) {
    DeleteResult out;
    out.root_joint = joint_node->joint.name;
    collectSubtreeNames(joint_node, out.deleted_links, out.deleted_joints);

    std::set<std::string> deleted_joint_set(out.deleted_joints.begin(), out.deleted_joints.end());
    std::vector<std::string> warnings;
    ctx.robot->forEveryJoint([&](const urdf::JointNodePtr& j) {
        if (deleted_joint_set.count(j->joint.name) > 0) return;
        if (j->joint.isMimic() && deleted_joint_set.count(j->joint.mimic->joint) > 0) {
            warnings.push_back(fmt::format("Surviving joint '{}' mimics deleted joint '{}'.",
                                           j->joint.name, j->joint.mimic->joint));
        }
    });
    for (const std::string& name : out.deleted_joints) {
        collectOpaqueXmlWarnings(*ctx.robot, name, "Deleting joint", warnings);
    }
    for (const std::string& name : out.deleted_links) {
        collectOpaqueXmlWarnings(*ctx.robot, name, "Deleting link", warnings);
    }

    auto cmd = std::make_shared<DeleteJointCommand>(joint_node, ctx.robot);
    const CommandResult res = runCommand(ctx, std::move(cmd));
    if (!res.ok()) {
        return OpResult<DeleteResult>::Failure(res.code, res.message);
    }
    return OpResult<DeleteResult>::Success(std::move(out), res.applied(), std::move(warnings));
}

}  // namespace

OpResult<DeleteResult> deleteLink(EditContext& ctx, const std::string& link_name) {
    if (!ctx.robot) return OpResult<DeleteResult>::Failure("no_robot", "No robot is loaded.");
    auto found = findLinkStrict(*ctx.robot, link_name);
    if (!found.value) {
        return OpResult<DeleteResult>::Failure(found.error.code, found.error.message,
                                               found.error.field);
    }
    auto parent_joint = (*found.value)->parent.lock();
    if (!parent_joint) {
        return OpResult<DeleteResult>::Failure("invalid_argument", "Cannot delete the root link.",
                                               "link");
    }
    return deleteJointNode(ctx, parent_joint);
}

OpResult<DeleteResult> deleteJoint(EditContext& ctx, const std::string& joint_name) {
    if (!ctx.robot) return OpResult<DeleteResult>::Failure("no_robot", "No robot is loaded.");
    auto found = findJointStrict(*ctx.robot, joint_name);
    if (!found.value) {
        return OpResult<DeleteResult>::Failure(found.error.code, found.error.message,
                                               found.error.field);
    }
    return deleteJointNode(ctx, *found.value);
}

OpResult<void> reparentJoint(EditContext& ctx, const std::string& joint_name,
                             const std::string& new_parent_link, bool preserve_world_transform) {
    if (!ctx.robot) return OpResult<void>::Failure("no_robot", "No robot is loaded.");
    auto joint_res = findJointStrict(*ctx.robot, joint_name);
    if (!joint_res.value) {
        return OpResult<void>::Failure(joint_res.error.code, joint_res.error.message, "joint");
    }
    auto parent_res = findLinkStrict(*ctx.robot, new_parent_link);
    if (!parent_res.value) {
        return OpResult<void>::Failure(parent_res.error.code, parent_res.error.message, "parent");
    }

    const urdf::JointNodePtr& jn = *joint_res.value;
    const urdf::LinkNodePtr& new_parent = *parent_res.value;
    auto cur_parent = jn->parent.lock();
    if (cur_parent == new_parent) {
        return OpResult<void>::Success(/*did_change=*/false);
    }

    std::optional<urdf::Origin> preserved_origin;
    if (preserve_world_transform && cur_parent) {
        const auto& j_origin = jn->joint.origin;
        const Matrix p_t_j = j_origin ? j_origin->toMatrix() : MatrixIdentity();
        const Matrix w_t_j = matMul(cur_parent->w_T_l, p_t_j);
        const Matrix inv_parent = MatrixInvert(new_parent->w_T_l);
        const Matrix new_local = matMul(inv_parent, w_t_j);
        const urdf::Origin new_origin(urdf::PosFromMatrix(new_local), urdf::MatrixToXYZ(new_local));
        if (!isFiniteOrigin(new_origin)) {
            return OpResult<void>::Failure(
                "invalid_argument",
                "Reparenting with preserve_world_transform produces a non-finite local origin.");
        }
        preserved_origin = new_origin;
    }

    ProspectiveOverrides rep_ov;
    rep_ov.reparented_joint = jn.get();
    rep_ov.reparent_new_parent = new_parent.get();
    if (preserved_origin) {
        rep_ov.edited_joint = jn.get();
        rep_ov.edited_origin = preserved_origin;
    }
    if (auto err = validateProspectiveKinematics(*ctx.robot, rep_ov, "parent")) {
        return OpResult<void>::Failure(err->code, err->message, err->field);
    }

    std::vector<CommandPtr> steps;
    steps.push_back(std::make_shared<JointChangeParentCommand>(jn, new_parent, ctx.robot));
    if (preserved_origin) {
        steps.push_back(std::make_shared<UpdatePropertyCommand<std::optional<urdf::Origin>>>(
            [jn]() { return &jn->joint.origin; }, jn->joint.origin, preserved_origin));
    }

    std::function<void()> post_fk;
    if (steps.size() > 1) {
        post_fk = [robot = ctx.robot]() {
            if (robot) robot->forwardKinematics();
        };
    }
    CommandPtr cmd = (steps.size() == 1)
                         ? steps[0]
                         : std::make_shared<CompoundCommand>(std::move(steps), std::move(post_fk));
    const CommandResult res = runCommand(ctx, std::move(cmd));
    if (!res.ok()) {
        return OpResult<void>::Failure(res.code, res.message);
    }
    return OpResult<void>::Success(res.applied());
}

OpResult<void> renameLink(EditContext& ctx, const std::string& old_name,
                          const std::string& new_name) {
    if (!ctx.robot) return OpResult<void>::Failure("no_robot", "No robot is loaded.");
    if (auto err = validatePersistedName(new_name, "new_name", "Link name")) {
        return OpResult<void>::Failure(err->code, err->message, err->field);
    }
    auto found = findLinkStrict(*ctx.robot, old_name);
    if (!found.value) {
        return OpResult<void>::Failure(found.error.code, found.error.message, "old_name");
    }
    std::vector<std::string> warnings;
    if (old_name != new_name) {
        collectOpaqueXmlWarnings(*ctx.robot, old_name, "Renaming link", warnings);
    }
    auto cmd = std::make_shared<RenameLinkCommand>(ctx.robot, *found.value, old_name, new_name);
    const CommandResult res = runCommand(ctx, std::move(cmd));
    if (!res.ok()) return OpResult<void>::Failure(res.code, res.message, "new_name");
    return OpResult<void>::Success(res.applied(), std::move(warnings));
}

OpResult<void> renameJoint(EditContext& ctx, const std::string& old_name,
                           const std::string& new_name) {
    if (!ctx.robot) return OpResult<void>::Failure("no_robot", "No robot is loaded.");
    if (auto err = validatePersistedName(new_name, "new_name", "Joint name")) {
        return OpResult<void>::Failure(err->code, err->message, err->field);
    }
    auto found = findJointStrict(*ctx.robot, old_name);
    if (!found.value) {
        return OpResult<void>::Failure(found.error.code, found.error.message, "old_name");
    }
    std::vector<std::string> warnings;
    if (old_name != new_name) {
        collectOpaqueXmlWarnings(*ctx.robot, old_name, "Renaming joint", warnings);
    }
    auto cmd = std::make_shared<RenameJointCommand>(ctx.robot, *found.value, old_name, new_name);
    const CommandResult res = runCommand(ctx, std::move(cmd));
    if (!res.ok()) return OpResult<void>::Failure(res.code, res.message, "new_name");
    return OpResult<void>::Success(res.applied(), std::move(warnings));
}

OpResult<urdf::SubtreeCloneResult> cloneSubtree(EditContext& ctx, const std::string& link_name,
                                                const urdf::CloneOptions& options) {
    if (!ctx.robot) {
        return OpResult<urdf::SubtreeCloneResult>::Failure("no_robot", "No robot is loaded.");
    }
    if (auto err = validatePersistedName(options.replace_str, "replace", "Clone 'replace'",
                                         /*allow_empty=*/true)) {
        return OpResult<urdf::SubtreeCloneResult>::Failure(err->code, err->message, err->field);
    }
    if (options.root_origin && !isFiniteOrigin(*options.root_origin)) {
        return OpResult<urdf::SubtreeCloneResult>::Failure(
            "invalid_argument", "Clone 'origin' must have finite xyz and rpy.", "origin");
    }
    auto found = findLinkStrict(*ctx.robot, link_name);
    if (!found.value) {
        return OpResult<urdf::SubtreeCloneResult>::Failure(found.error.code, found.error.message,
                                                           "link");
    }
    auto parent_joint = (*found.value)->parent.lock();
    if (!parent_joint) {
        return OpResult<urdf::SubtreeCloneResult>::Failure(
            "invalid_argument", "Cannot clone or mirror the root link.", "link");
    }
    if (!parent_joint->parent.lock()) {
        return OpResult<urdf::SubtreeCloneResult>::Failure(
            "not_found", "Source link parent is missing.", "link");
    }

    auto cmd = std::make_shared<CloneSubtreeCommand>(*found.value, ctx.robot, ctx.shader, options);
    const CommandResult res = runCommand(ctx, cmd);
    if (!res.ok()) {
        std::string err_field = "link";
        if (res.code == "invalid_argument") {
            if (options.root_origin && res.message.find("overflow") != std::string::npos) {
                err_field = "origin";
            } else if (!options.replace_str.empty()) {
                err_field = "replace";
            }
        }
        return OpResult<urdf::SubtreeCloneResult>::Failure(res.code, res.message, err_field);
    }
    return OpResult<urdf::SubtreeCloneResult>::Success(cmd->cloneResult(), res.applied());
}

OpResult<urdf::SubtreeCloneResult> mirrorSubtree(EditContext& ctx, const std::string& link_name,
                                                 const urdf::MirrorOptions& options) {
    if (!ctx.robot) {
        return OpResult<urdf::SubtreeCloneResult>::Failure("no_robot", "No robot is loaded.");
    }
    if (auto err = validatePersistedName(options.replace_str, "replace", "Mirror 'replace'",
                                         /*allow_empty=*/true)) {
        return OpResult<urdf::SubtreeCloneResult>::Failure(err->code, err->message, err->field);
    }
    auto found = findLinkStrict(*ctx.robot, link_name);
    if (!found.value) {
        return OpResult<urdf::SubtreeCloneResult>::Failure(found.error.code, found.error.message,
                                                           "link");
    }
    if (!(*found.value)->parent.lock()) {
        return OpResult<urdf::SubtreeCloneResult>::Failure(
            "invalid_argument", "Cannot clone or mirror the root link.", "link");
    }
    auto cmd = std::make_shared<MirrorSubtreeCommand>(*found.value, ctx.robot, ctx.shader, options);
    const CommandResult res = runCommand(ctx, cmd);
    if (!res.ok()) {
        const std::string err_field = (res.code == "invalid_argument") ? "replace" : "";
        return OpResult<urdf::SubtreeCloneResult>::Failure(res.code, res.message, err_field);
    }
    return OpResult<urdf::SubtreeCloneResult>::Success(cmd->cloneResult(), res.applied());
}

OpResult<void> updateLink(EditContext& ctx, const std::string& link_name, const LinkPatch& patch) {
    if (!ctx.robot) return OpResult<void>::Failure("no_robot", "No robot is loaded.");
    auto found = findLinkStrict(*ctx.robot, link_name);
    if (!found.value) {
        return OpResult<void>::Failure(found.error.code, found.error.message, "link");
    }
    const urdf::LinkNodePtr link = *found.value;
    const std::string& urdf_dir = ctx.robot->getUrdfDir();
    std::vector<CommandPtr> steps;
    auto fk = [robot = ctx.robot]() {
        if (robot) robot->forwardKinematics();
    };
    auto update_mat = [robot = ctx.robot, link]() {
        if (robot) robot->updateMaterial(link);
    };

    if (patch.inertial.isClear()) {
        if (link->link.inertial.has_value()) {
            steps.push_back(std::make_shared<UpdatePropertyCommand<std::optional<urdf::Inertial>>>(
                [link]() { return &link->link.inertial; }, link->link.inertial, std::nullopt));
        }
    } else if (const InertialPatch* ip = patch.inertial.getIfSet()) {
        urdf::Inertial next = link->link.inertial.value_or(urdf::Inertial{});
        if (ip->origin) next.origin = *ip->origin;
        if (ip->mass) next.mass = *ip->mass;
        if (ip->inertia) next.inertia = *ip->inertia;
        if (auto err = validateInertial(next, "inertial")) {
            return OpResult<void>::Failure(err->code, err->message, err->field);
        }
        steps.push_back(std::make_shared<UpdatePropertyCommand<std::optional<urdf::Inertial>>>(
            [link]() { return &link->link.inertial; }, link->link.inertial,
            std::optional<urdf::Inertial>(next)));
    }

    const bool defer_append_refresh = (patch.visuals.size() + patch.collisions.size()) > 1;
    bool deferred_fk = false;
    bool deferred_mat = false;
    auto appendGeomOps = [&](const auto& ops_list, auto& sim_vec, bool is_visual,
                             const char* label) -> std::optional<OpError> {
        using ElemT = typename std::decay_t<decltype(sim_vec)>::value_type;
        auto getVec = [is_visual](const urdf::LinkNodePtr& ln) -> auto& {
            if constexpr (std::is_same_v<ElemT, urdf::Visual>) {
                (void)is_visual;
                return ln->link.visual;
            } else {
                (void)is_visual;
                return ln->link.collision;
            }
        };
        const std::string elem_label = is_visual ? "Visual" : "Collision";
        for (size_t op_i = 0; op_i < ops_list.size(); ++op_i) {
            const auto& op = ops_list[op_i];
            const std::string pfx = fmt::format("{}[{}]", label, op_i);
            using Kind = typename std::decay_t<decltype(op)>::Kind;
            if (op.kind == Kind::kAppend) {
                ElemT elem;
                if (const auto* n = op.name.getIfSet()) {
                    if (auto err =
                            validatePersistedName(*n, pfx + ".name", (elem_label + " name").c_str(),
                                                  /*allow_empty=*/true)) {
                        return err;
                    }
                    elem.name = *n;
                }
                if (const auto* o = op.origin.getIfSet()) {
                    if (!isFiniteOrigin(*o)) {
                        return OpError{"invalid_argument", pfx + ".origin",
                                       elem_label + " origin must be finite."};
                    }
                    elem.origin = *o;
                }
                if constexpr (std::is_same_v<ElemT, urdf::Visual>) {
                    if (const auto* m = op.material_name.getIfSet()) {
                        if (auto err = validatePersistedName(*m, pfx + ".material",
                                                             "Visual material name")) {
                            return err;
                        }
                        elem.material_name = *m;
                    }
                }
                elem.geometry = op.geometry.value_or(urdf::Geometry{urdf::Box{}});
                if (auto err =
                        validateAndPrepareGeometry(elem.geometry, urdf_dir, pfx + ".geometry")) {
                    return err;
                }
                sim_vec.push_back(elem);
                if constexpr (std::is_same_v<ElemT, urdf::Visual>) {
                    steps.push_back(std::make_shared<CreateVisualCommand>(
                        link, ctx.robot, ctx.shader, std::move(elem), defer_append_refresh));
                    if (defer_append_refresh) {
                        deferred_fk = true;
                        deferred_mat = true;
                    }
                } else {
                    steps.push_back(std::make_shared<AddCollisionCommand>(
                        link, ctx.robot, std::move(elem), defer_append_refresh));
                    if (defer_append_refresh) {
                        deferred_fk = true;
                    }
                }
            } else if (op.kind == Kind::kRemove) {
                if (op.index >= sim_vec.size()) {
                    return OpError{
                        "out_of_range", pfx + ".index",
                        fmt::format("{} index {} is out of range.", elem_label, op.index)};
                }
                sim_vec.erase(sim_vec.begin() + static_cast<std::ptrdiff_t>(op.index));
                if constexpr (std::is_same_v<ElemT, urdf::Visual>) {
                    steps.push_back(std::make_shared<DeleteVisualCommand>(
                        link, static_cast<int>(op.index), ctx.robot, ctx.shader));
                } else {
                    steps.push_back(std::make_shared<DeleteCollisionCommand>(
                        link, static_cast<int>(op.index), ctx.robot));
                }
            } else {
                if (op.index >= sim_vec.size()) {
                    return OpError{
                        "out_of_range", pfx + ".index",
                        fmt::format("{} index {} is out of range.", elem_label, op.index)};
                }
                const size_t idx = op.index;
                ElemT& cur = sim_vec[idx];
                if (!op.name.isKeep()) {
                    if (const auto* n = op.name.getIfSet()) {
                        if (auto err = validatePersistedName(*n, pfx + ".name",
                                                             (elem_label + " name").c_str(),
                                                             /*allow_empty=*/true)) {
                            return err;
                        }
                    }
                    const std::optional<std::string> next_name =
                        op.name.isSet() ? op.name.value : std::nullopt;
                    steps.push_back(
                        std::make_shared<UpdatePropertyCommand<std::optional<std::string>>>(
                            [link, idx, getVec]() -> std::optional<std::string>* {
                                auto& v = getVec(link);
                                return idx < v.size() ? &v[idx].name : nullptr;
                            },
                            cur.name, next_name));
                    cur.name = next_name;
                }
                if (!op.origin.isKeep()) {
                    if (const auto* o = op.origin.getIfSet(); o && !isFiniteOrigin(*o)) {
                        return OpError{"invalid_argument", pfx + ".origin",
                                       elem_label + " origin must be finite."};
                    }
                    const std::optional<urdf::Origin> next_origin =
                        op.origin.isSet() ? op.origin.value : std::nullopt;
                    steps.push_back(
                        std::make_shared<UpdatePropertyCommand<std::optional<urdf::Origin>>>(
                            [link, idx, getVec]() -> std::optional<urdf::Origin>* {
                                auto& v = getVec(link);
                                return idx < v.size() ? &v[idx].origin : nullptr;
                            },
                            cur.origin, next_origin, fk));
                    cur.origin = next_origin;
                }
                if constexpr (std::is_same_v<ElemT, urdf::Visual>) {
                    if (!op.material_name.isKeep()) {
                        if (const auto* m = op.material_name.getIfSet()) {
                            if (auto err = validatePersistedName(*m, pfx + ".material",
                                                                 "Visual material name")) {
                                return err;
                            }
                        }
                        const std::optional<std::string> next_mat =
                            op.material_name.isSet() ? op.material_name.value : std::nullopt;
                        steps.push_back(
                            std::make_shared<UpdatePropertyCommand<std::optional<std::string>>>(
                                [link, idx]() -> std::optional<std::string>* {
                                    return idx < link->link.visual.size()
                                               ? &link->link.visual[idx].material_name
                                               : nullptr;
                                },
                                cur.material_name, next_mat, update_mat));
                        cur.material_name = next_mat;
                    }
                }
                if (op.geometry) {
                    urdf::Geometry next_geom = *op.geometry;
                    if (auto err =
                            validateAndPrepareGeometry(next_geom, urdf_dir, pfx + ".geometry")) {
                        return err;
                    }
                    ModelTarget target{link, is_visual, idx};
                    const Shader sh = is_visual ? ctx.shader : Shader{};
                    steps.push_back(std::make_shared<ChangeGeometryCommand>(
                        cur.geometry, next_geom, target, ctx.robot, sh,
                        /*skip_initial_cpu_mesh_validation=*/true));
                    cur.geometry = std::move(next_geom);
                }
            }
        }
        return std::nullopt;
    };

    std::vector<urdf::Visual> sim_visuals = link->link.visual;
    if (auto err = appendGeomOps(patch.visuals, sim_visuals, /*is_visual=*/true, "visuals")) {
        return OpResult<void>::Failure(err->code, err->message, err->field);
    }
    std::vector<urdf::Collision> sim_collisions = link->link.collision;
    if (auto err =
            appendGeomOps(patch.collisions, sim_collisions, /*is_visual=*/false, "collisions")) {
        return OpResult<void>::Failure(err->code, err->message, err->field);
    }

    for (size_t i = 0; i < sim_visuals.size(); ++i) {
        if (!areGeometryWorldBoundsFinite(sim_visuals[i].geometry, sim_visuals[i].origin, nullptr,
                                          link->w_T_l)) {
            return OpResult<void>::Failure(
                "invalid_argument",
                fmt::format("Visual {} on link '{}' overflows finite float bounds.", i, link_name),
                "visuals");
        }
    }
    for (size_t i = 0; i < sim_collisions.size(); ++i) {
        if (!areGeometryWorldBoundsFinite(sim_collisions[i].geometry, sim_collisions[i].origin,
                                          nullptr, link->w_T_l)) {
            return OpResult<void>::Failure(
                "invalid_argument",
                fmt::format("Collision {} on link '{}' overflows finite float bounds.", i,
                            link_name),
                "collisions");
        }
    }

    if (steps.empty()) {
        return OpResult<void>::Success(/*did_change=*/false);
    }
    std::function<void()> post_refresh;
    if (deferred_fk || deferred_mat) {
        post_refresh = [robot = ctx.robot, link, deferred_fk, deferred_mat]() {
            if (!robot) return;
            if (deferred_mat) robot->updateMaterial(link);
            if (deferred_fk) robot->forwardKinematics();
        };
    }
    CommandPtr cmd =
        (steps.size() == 1 && !post_refresh)
            ? steps[0]
            : std::make_shared<CompoundCommand>(std::move(steps), std::move(post_refresh));
    const CommandResult res = runCommand(ctx, std::move(cmd));
    if (!res.ok()) return OpResult<void>::Failure(res.code, res.message);
    return OpResult<void>::Success(res.applied());
}

OpResult<void> updateJoint(EditContext& ctx, const std::string& joint_name,
                           const JointPatch& patch) {
    if (!ctx.robot) return OpResult<void>::Failure("no_robot", "No robot is loaded.");
    auto found = findJointStrict(*ctx.robot, joint_name);
    if (!found.value) {
        return OpResult<void>::Failure(found.error.code, found.error.message, "joint");
    }
    const urdf::JointNodePtr jn = *found.value;
    const urdf::Joint::Type final_type = patch.type.value_or(jn->joint.type);
    std::optional<urdf::Limit> final_limit = jn->joint.limit;
    if (patch.limit.isClear()) {
        final_limit = std::nullopt;
    } else if (const auto* lim = patch.limit.getIfSet()) {
        final_limit = *lim;
    }

    if ((final_type == urdf::Joint::kRevolute || final_type == urdf::Joint::kPrismatic) &&
        !final_limit) {
        return OpResult<void>::Failure("invalid_argument",
                                       fmt::format("Joint '{}' of type '{}' requires a <limit>.",
                                                   joint_name, jointTypeToString(final_type)),
                                       "limit");
    }
    if (const auto* o = patch.origin.getIfSet(); o && !isFiniteOrigin(*o)) {
        return OpResult<void>::Failure("invalid_argument",
                                       "Joint origin must have finite xyz and rpy.", "origin");
    }
    if (const auto* ax = patch.axis.getIfSet()) {
        if (auto err = validateAxis(*ax, "axis")) {
            return OpResult<void>::Failure(err->code, err->message, err->field);
        }
    }
    if (final_limit) {
        if (auto err = validateLimit(*final_limit, "limit")) {
            return OpResult<void>::Failure(err->code, err->message, err->field);
        }
    }
    if (const auto* dyn = patch.dynamics.getIfSet()) {
        if (auto err = validateDynamics(*dyn, "dynamics")) {
            return OpResult<void>::Failure(err->code, err->message, err->field);
        }
    }
    if (const auto* mim = patch.mimic.getIfSet()) {
        if (auto err = validateMimic(*ctx.robot, joint_name, *mim, "mimic")) {
            return OpResult<void>::Failure(err->code, err->message, err->field);
        }
    }
    if (const auto* cal = patch.calibration.getIfSet()) {
        if (!isFinite(cal->rising) || !isFinite(cal->falling)) {
            return OpResult<void>::Failure("invalid_argument", "Calibration values must be finite.",
                                           "calibration");
        }
    }
    if (const auto* sc = patch.safety_controller.getIfSet()) {
        if (!isFinite(sc->k_velocity) || !isFinite(sc->k_position) ||
            !isFinite(sc->soft_lower_limit) || !isFinite(sc->soft_upper_limit)) {
            return OpResult<void>::Failure("invalid_argument",
                                           "Safety controller values must be finite.",
                                           "safety_controller");
        }
    }

    const bool type_changed = patch.type && *patch.type != jn->joint.type;
    const bool limit_changed = !patch.limit.isKeep() && (final_limit != jn->joint.limit);
    float next_q = jn->q;
    if (type_changed || limit_changed) {
        const bool was_angular = (jn->joint.type == urdf::Joint::kRevolute ||
                                  jn->joint.type == urdf::Joint::kContinuous);
        const bool is_angular =
            (final_type == urdf::Joint::kRevolute || final_type == urdf::Joint::kContinuous);
        const bool was_prismatic = (jn->joint.type == urdf::Joint::kPrismatic);
        const bool is_prismatic = (final_type == urdf::Joint::kPrismatic);

        if (was_angular != is_angular || was_prismatic != is_prismatic) {
            next_q = 0.0F;
        }
        if (final_limit &&
            (final_type == urdf::Joint::kRevolute || final_type == urdf::Joint::kPrismatic)) {
            next_q = std::clamp(next_q, final_limit->lower, final_limit->upper);
        }
    }

    // Validate that updated joint kinematics/mimic values keep all effective positions, world link
    // transforms, and geometry bounds within finite float range.
    {
        ProspectiveOverrides j_ov;
        j_ov.edited_joint = jn.get();
        if (type_changed) j_ov.edited_type = patch.type;
        if (next_q != jn->q) j_ov.q_overrides[joint_name] = next_q;
        if (!patch.origin.isKeep()) {
            j_ov.edited_origin = patch.origin.isSet() ? patch.origin.value : std::nullopt;
        }
        if (!patch.axis.isKeep()) {
            j_ov.edited_axis = patch.axis.isSet() ? patch.axis.value : std::nullopt;
        }
        if (!patch.mimic.isKeep()) {
            j_ov.mimic_overrides[joint_name] =
                patch.mimic.isSet() ? patch.mimic.value : std::nullopt;
        }
        if (auto err = validateProspectiveKinematics(*ctx.robot, j_ov, "origin")) {
            return OpResult<void>::Failure(err->code, err->message, err->field);
        }
    }

    std::vector<CommandPtr> steps;
    bool needs_fk = false;

    if (type_changed) {
        steps.push_back(std::make_shared<UpdatePropertyCommand<urdf::Joint::Type>>(
            [jn]() { return &jn->joint.type; }, jn->joint.type, *patch.type));
        needs_fk = true;
    }

    if (next_q != jn->q) {
        steps.push_back(std::make_shared<UpdatePropertyCommand<float>>([jn]() { return &jn->q; },
                                                                       jn->q, next_q));
        needs_fk = true;
    }

    auto pushOptPatch = [&](const auto& p, auto member_ptr, bool triggers_fk) {
        if (p.isKeep()) return;
        using ValT = typename std::decay_t<decltype(jn->joint.*member_ptr)>;
        const ValT next = p.isSet() ? p.value : std::nullopt;
        steps.push_back(std::make_shared<UpdatePropertyCommand<ValT>>(
            [jn, member_ptr]() { return &(jn->joint.*member_ptr); }, jn->joint.*member_ptr, next));
        if (triggers_fk) needs_fk = true;
    };

    pushOptPatch(patch.origin, &urdf::Joint::origin, true);
    pushOptPatch(patch.axis, &urdf::Joint::axis, true);
    pushOptPatch(patch.limit, &urdf::Joint::limit, true);
    pushOptPatch(patch.dynamics, &urdf::Joint::dynamics, false);
    if (!patch.mimic.isKeep()) {
        const std::optional<urdf::Mimic> next =
            patch.mimic.isSet() ? patch.mimic.value : std::nullopt;
        steps.push_back(std::make_shared<SetJointMimicCommand>(jn, jn->joint.mimic, next, ctx.robot,
                                                               /*run_fk=*/false));
        needs_fk = true;
    }
    pushOptPatch(patch.calibration, &urdf::Joint::calibration, false);
    pushOptPatch(patch.safety_controller, &urdf::Joint::safety_controller, false);

    if (steps.empty()) {
        return OpResult<void>::Success(/*did_change=*/false);
    }
    std::function<void()> post_fk;
    if (needs_fk) {
        post_fk = [robot = ctx.robot]() {
            if (robot) robot->forwardKinematics();
        };
    }
    CommandPtr cmd = std::make_shared<CompoundCommand>(std::move(steps), std::move(post_fk));
    const CommandResult res = runCommand(ctx, std::move(cmd));
    if (!res.ok()) return OpResult<void>::Failure(res.code, res.message);
    return OpResult<void>::Success(res.applied());
}

OpResult<ComputeInertiaResult> computeLinkInertia(EditContext& ctx, const std::string& link_name,
                                                  bool from_visual,
                                                  const std::vector<size_t>& indices, float mass,
                                                  bool apply,
                                                  const std::vector<float>& mass_fractions) {
    if (!ctx.robot) {
        return OpResult<ComputeInertiaResult>::Failure("no_robot", "No robot is loaded.");
    }
    if (!isPositiveFinite(mass)) {
        return OpResult<ComputeInertiaResult>::Failure(
            "invalid_argument", "Mass must be a positive finite number.", "mass");
    }
    if (indices.empty()) {
        return OpResult<ComputeInertiaResult>::Failure(
            "invalid_argument", "At least one geometry index is required.", "indices");
    }
    auto found = findLinkStrict(*ctx.robot, link_name);
    if (!found.value) {
        return OpResult<ComputeInertiaResult>::Failure(found.error.code, found.error.message,
                                                       "link");
    }
    const urdf::LinkNodePtr& link = *found.value;
    const size_t avail = from_visual ? link->link.visual.size() : link->link.collision.size();
    const char* kind_label = from_visual ? "Visual" : "Collision";

    const bool has_fractions = !mass_fractions.empty();
    if (has_fractions) {
        if (mass_fractions.size() != indices.size()) {
            return OpResult<ComputeInertiaResult>::Failure(
                "invalid_argument",
                "'mass_fractions' must have the same length as the selected geometry indices.",
                "mass_fractions");
        }
        double sum = 0.0;
        for (size_t i = 0; i < mass_fractions.size(); ++i) {
            if (!isPositiveFinite(mass_fractions[i])) {
                return OpResult<ComputeInertiaResult>::Failure(
                    "invalid_argument", "'mass_fractions' entries must be positive finite numbers.",
                    fmt::format("mass_fractions[{}]", i));
            }
            sum += static_cast<double>(mass_fractions[i]);
        }
        if (std::abs(sum - 1.0) > 1e-3) {
            return OpResult<ComputeInertiaResult>::Failure(
                "invalid_argument",
                fmt::format("'mass_fractions' must sum to 1.0 (got {:.6g}).", sum),
                "mass_fractions");
        }
    }

    std::set<size_t> seen;
    std::vector<urdf::InertiaPartSpec> parts;
    parts.reserve(indices.size());
    for (size_t i = 0; i < indices.size(); ++i) {
        const size_t idx = indices[i];
        if (idx >= avail) {
            return OpResult<ComputeInertiaResult>::Failure(
                "out_of_range", fmt::format("{} index {} is out of range.", kind_label, idx),
                fmt::format("indices[{}]", i));
        }
        if (!seen.insert(idx).second) {
            return OpResult<ComputeInertiaResult>::Failure(
                "invalid_argument", fmt::format("Duplicate geometry index {}.", idx),
                fmt::format("indices[{}]", i));
        }
        urdf::InertiaPartSpec part;
        if (from_visual) {
            part.geometry = &link->link.visual[idx].geometry;
            part.origin = link->link.visual[idx].origin;
            part.loaded_model = link->visualModel(idx);
        } else {
            part.geometry = &link->link.collision[idx].geometry;
            part.origin = link->link.collision[idx].origin;
            part.loaded_model = link->collisionModel(idx);
        }
        if (has_fractions) {
            part.mass_fraction = mass_fractions[i];
        }
        parts.push_back(part);
    }

    const urdf::ComputedInertial computed = urdf::computeCombinedInertial(mass, parts);
    if (!computed.valid) {
        return OpResult<ComputeInertiaResult>::Failure(
            "invalid_geometry",
            "Could not compute valid physical inertia (a geometry is missing, unreadable, not a "
            "closed solid, or the combined tensor is singular/ill-conditioned in float32).");
    }

    urdf::Inertial next;
    next.origin = urdf::Origin(computed.center_of_mass, Vector3Zero());
    next.mass = mass;
    next.inertia = computed.inertia;
    if (auto err = validateInertial(next, "inertial")) {
        return OpResult<ComputeInertiaResult>::Failure("invalid_geometry", err->message,
                                                       err->field);
    }

    bool changed = false;
    if (apply) {
        auto cmd = std::make_shared<UpdatePropertyCommand<std::optional<urdf::Inertial>>>(
            [link]() { return &link->link.inertial; }, link->link.inertial,
            std::optional<urdf::Inertial>(next));
        const CommandResult res = runCommand(ctx, std::move(cmd));
        if (!res.ok()) return OpResult<ComputeInertiaResult>::Failure(res.code, res.message);
        changed = res.applied();
    }

    ComputeInertiaResult out_res;
    out_res.inertial = computed;
    out_res.mass = mass;
    out_res.applied = apply;
    out_res.used_indices = indices;
    out_res.overlapping_pairs.reserve(computed.overlapping_pairs.size());
    std::vector<std::pair<size_t, size_t>> confirmed_pairs;
    std::vector<std::pair<size_t, size_t>> approx_pairs;
    for (const auto& op : computed.overlapping_pairs) {
        if (op.first < indices.size() && op.second < indices.size()) {
            const size_t ia = indices[op.first];
            const size_t ib = indices[op.second];
            out_res.overlapping_pairs.push_back(urdf::InertiaOverlapPair{ia, ib, op.approximate});
            if (op.approximate) {
                approx_pairs.emplace_back(ia, ib);
            } else {
                confirmed_pairs.emplace_back(ia, ib);
            }
        }
    }
    out_res.weighting = has_fractions ? "mass_fractions" : "volume";
    std::vector<std::string> warnings;
    if (computed.has_overlap) {
        auto formatPairList = [](const std::vector<std::pair<size_t, size_t>>& list,
                                 size_t total_count, const char* label) -> std::string {
            if (list.empty()) return {};
            std::string out = fmt::format(" [{}: ", label);
            const size_t shown = std::min<size_t>(list.size(), 6);
            for (size_t i = 0; i < shown; ++i) {
                if (i > 0) out += ", ";
                out += fmt::format("({}, {})", list[i].first, list[i].second);
            }
            if (total_count > shown) {
                out += fmt::format(", +{} more", total_count - shown);
            }
            out += "]";
            return out;
        };
        const bool has_confirmed = computed.total_confirmed_overlap_pairs > 0;
        const bool has_approx = computed.total_approximate_overlap_pairs > 0;
        std::string headline;
        if (has_confirmed && has_approx) {
            headline = "Selected geometries overlap" +
                       formatPairList(confirmed_pairs, computed.total_confirmed_overlap_pairs,
                                      "confirmed pairs") +
                       " and additional geometries may overlap via OBB bounds" +
                       formatPairList(approx_pairs, computed.total_approximate_overlap_pairs,
                                      "suspected OBB pairs");
        } else if (has_confirmed) {
            headline = "Selected geometries overlap" +
                       formatPairList(confirmed_pairs, computed.total_confirmed_overlap_pairs,
                                      "confirmed pairs");
        } else {
            headline = "Selected geometries may overlap (cylinders/meshes use OBB bounds)" +
                       formatPairList(approx_pairs, computed.total_approximate_overlap_pairs,
                                      "suspected OBB pairs");
        }
        warnings.push_back(fmt::format(
            "{}; additive parallel-axis inertia double-counts overlapping volume. For exact mass "
            "properties, use a closed mesh representing the solid, a non-overlapping "
            "decomposition, or analytical inertial values (fit-collision fits a single visual and "
            "produces a bounding approximation).",
            headline));
    }
    return OpResult<ComputeInertiaResult>::Success(std::move(out_res), changed,
                                                   std::move(warnings));
}

OpResult<ComputeInertiaResult> computeLinkInertia(EditContext& ctx, const std::string& link_name,
                                                  bool from_visual, size_t index, float mass,
                                                  bool apply) {
    return computeLinkInertia(ctx, link_name, from_visual, std::vector<size_t>{index}, mass, apply);
}

OpResult<FitCollisionResult> fitLinkCollision(EditContext& ctx, const std::string& link_name,
                                              size_t visual_index, urdf::FitCollisionShape shape,
                                              bool apply, std::optional<size_t> replace_index) {
    if (!ctx.robot) {
        return OpResult<FitCollisionResult>::Failure("no_robot", "No robot is loaded.");
    }
    auto found = findLinkStrict(*ctx.robot, link_name);
    if (!found.value) {
        return OpResult<FitCollisionResult>::Failure(found.error.code, found.error.message, "link");
    }
    const urdf::LinkNodePtr& link = *found.value;
    if (visual_index >= link->link.visual.size()) {
        return OpResult<FitCollisionResult>::Failure(
            "out_of_range", fmt::format("Visual index {} is out of range.", visual_index),
            "visual_index");
    }
    auto fitted = urdf::fitCollisionFromVisual(link->link.visual[visual_index], shape,
                                               link->visualModel(visual_index));
    if (!fitted) {
        return OpResult<FitCollisionResult>::Failure(
            "invalid_geometry",
            "Could not fit collision shape from visual (geometry missing or unreadable).");
    }

    bool changed = false;
    std::optional<size_t> out_index;
    if (apply) {
        if (replace_index) {
            if (*replace_index >= link->link.collision.size()) {
                return OpResult<FitCollisionResult>::Failure(
                    "out_of_range",
                    fmt::format("Replace collision index {} is out of range.", *replace_index),
                    "replace_index");
            }
            const size_t idx = *replace_index;
            std::vector<CommandPtr> steps;
            auto fk = [robot = ctx.robot]() {
                if (robot) robot->forwardKinematics();
            };
            steps.push_back(std::make_shared<UpdatePropertyCommand<std::optional<urdf::Origin>>>(
                [link, idx]() -> std::optional<urdf::Origin>* {
                    return idx < link->link.collision.size() ? &link->link.collision[idx].origin
                                                             : nullptr;
                },
                link->link.collision[idx].origin, fitted->origin, fk));
            steps.push_back(std::make_shared<ChangeGeometryCommand>(
                link->link.collision[idx].geometry, fitted->geometry,
                ModelTarget{link, /*is_visual=*/false, idx}, ctx.robot, Shader{}));
            const CommandResult res =
                runCommand(ctx, std::make_shared<CompoundCommand>(std::move(steps)));
            if (!res.ok()) return OpResult<FitCollisionResult>::Failure(res.code, res.message);
            changed = res.applied();
            out_index = idx;
        } else {
            const size_t new_idx = link->link.collision.size();
            auto cmd = std::make_shared<AddCollisionCommand>(link, ctx.robot, *fitted);
            const CommandResult res = runCommand(ctx, std::move(cmd));
            if (!res.ok()) return OpResult<FitCollisionResult>::Failure(res.code, res.message);
            changed = res.applied();
            out_index = new_idx;
        }
    }

    return OpResult<FitCollisionResult>::Success(FitCollisionResult{*fitted, apply, out_index},
                                                 changed);
}

OpResult<void> addMaterial(EditContext& ctx, urdf::Material material) {
    if (!ctx.robot) return OpResult<void>::Failure("no_robot", "No robot is loaded.");
    if (auto err = validatePersistedName(material.name, "name", "Material name")) {
        return OpResult<void>::Failure(err->code, err->message, err->field);
    }
    if (material.rgba && !isValidRgba(*material.rgba)) {
        return OpResult<void>::Failure("invalid_argument",
                                       "Material RGBA values must be finite in [0, 1].", "rgba");
    }
    if (material.texture_file && !material.texture_file->empty()) {
        material.resolved_texture_file =
            urdf::resolveFilePath(*material.texture_file, ctx.robot->getUrdfDir());
    } else {
        material.texture_file = std::nullopt;
        material.resolved_texture_file = std::nullopt;
    }

    auto cmd = std::make_shared<AddMaterialCommand>(ctx.robot, std::move(material));
    const CommandResult res = runCommand(ctx, std::move(cmd));
    if (!res.ok()) return OpResult<void>::Failure(res.code, res.message, "name");
    return OpResult<void>::Success(res.applied());
}

OpResult<void> updateMaterial(EditContext& ctx, const std::string& name,
                              const OptionalPatch<Vector4>& rgba,
                              const OptionalPatch<std::string>& texture_file) {
    if (!ctx.robot) return OpResult<void>::Failure("no_robot", "No robot is loaded.");
    const auto& mats = ctx.robot->getMaterials();
    auto it = mats.find(name);
    if (it == mats.end()) {
        return OpResult<void>::Failure("not_found",
                                       fmt::format("Material '{}' does not exist.", name), "name");
    }

    if (const Vector4* c = rgba.getIfSet(); c && !isValidRgba(*c)) {
        return OpResult<void>::Failure("invalid_argument",
                                       "Material RGBA values must be finite in [0, 1].", "rgba");
    }

    auto name_ref = std::make_shared<const std::string>(name);
    auto refresh_links = [robot = ctx.robot, name_ref]() {
        if (robot) robot->refreshMaterialUsers(*name_ref);
    };

    std::vector<CommandPtr> steps;
    if (!rgba.isKeep()) {
        const std::optional<Vector4> next_rgba = rgba.isSet() ? rgba.value : std::nullopt;
        steps.push_back(std::make_shared<UpdatePropertyCommand<std::optional<Vector4>>>(
            [robot = ctx.robot, name_ref]() -> std::optional<Vector4>* {
                auto& m = robot->getMutableMaterials();
                auto found = m.find(*name_ref);
                return found != m.end() ? &found->second.rgba : nullptr;
            },
            it->second.rgba, next_rgba, refresh_links));
    }
    if (!texture_file.isKeep()) {
        std::optional<std::string> next_file;
        std::optional<std::string> next_resolved;
        if (const std::string* tf = texture_file.getIfSet(); tf && !tf->empty()) {
            next_file = *tf;
            next_resolved = urdf::resolveFilePath(*tf, ctx.robot->getUrdfDir());
        }
        steps.push_back(std::make_shared<UpdateMaterialTextureCommand>(
            ctx.robot, name, it->second.texture_file, it->second.resolved_texture_file, next_file,
            next_resolved, refresh_links));
    }

    if (steps.empty()) {
        return OpResult<void>::Success(/*did_change=*/false);
    }
    CommandPtr cmd =
        (steps.size() == 1) ? steps[0] : std::make_shared<CompoundCommand>(std::move(steps));
    const CommandResult res = runCommand(ctx, std::move(cmd));
    if (!res.ok()) return OpResult<void>::Failure(res.code, res.message);
    return OpResult<void>::Success(res.applied());
}

OpResult<void> renameMaterial(EditContext& ctx, const std::string& old_name,
                              const std::string& new_name) {
    if (!ctx.robot) return OpResult<void>::Failure("no_robot", "No robot is loaded.");
    if (auto err = validatePersistedName(new_name, "new_name", "Material name")) {
        return OpResult<void>::Failure(err->code, err->message, err->field);
    }
    auto cmd = std::make_shared<RenameMaterialCommand>(ctx.robot, old_name, new_name);
    const CommandResult res = runCommand(ctx, std::move(cmd));
    if (!res.ok()) return OpResult<void>::Failure(res.code, res.message);
    return OpResult<void>::Success(res.applied());
}

OpResult<void> deleteMaterial(EditContext& ctx, const std::string& name) {
    if (!ctx.robot) return OpResult<void>::Failure("no_robot", "No robot is loaded.");
    std::vector<std::string> warnings;
    ctx.robot->forEveryLink([&](const urdf::LinkNodePtr& link) {
        for (size_t i = 0; i < link->link.visual.size(); ++i) {
            if (link->link.visual[i].material_name && *link->link.visual[i].material_name == name) {
                warnings.push_back(
                    fmt::format("Link '{}' visual {} still references deleted material '{}'.",
                                link->link.name, i, name));
            }
        }
    });
    auto cmd = std::make_shared<DeleteMaterialCommand>(ctx.robot, name);
    const CommandResult res = runCommand(ctx, std::move(cmd));
    if (!res.ok()) return OpResult<void>::Failure(res.code, res.message, "name");
    return OpResult<void>::Success(res.applied(), std::move(warnings));
}

OpResult<size_t> undoSteps(EditContext& ctx, size_t steps) {
    if (!ctx.history) {
        return OpResult<size_t>::Failure("invalid_argument", "Undo history is not available.");
    }
    size_t performed = 0;
    while (performed < steps && ctx.history->canUndo()) {
        ctx.history->undo();
        ++performed;
    }
    return OpResult<size_t>::Success(performed, performed > 0);
}

OpResult<size_t> redoSteps(EditContext& ctx, size_t steps) {
    if (!ctx.history) {
        return OpResult<size_t>::Failure("invalid_argument", "Redo history is not available.");
    }
    size_t performed = 0;
    std::vector<std::string> warnings;
    while (performed < steps && ctx.history->canRedo()) {
        const CommandResult res = ctx.history->redo();
        if (!res.ok()) {
            if (performed == 0) {
                return OpResult<size_t>::Failure(res.code, res.message);
            }
            warnings.push_back(
                fmt::format("Stopped redo after {} step(s): {}", performed, res.message));
            break;
        }
        if (!res.applied()) break;
        ++performed;
    }
    return OpResult<size_t>::Success(performed, performed > 0, std::move(warnings));
}

namespace {

// Single 2D line segment in a glyph's normalized [0, 1] x [0, 1] coordinate box.
struct StrokeSeg {
    // Segment start X coordinate in [0, 1].
    float x0;
    // Segment start Y coordinate in [0, 1].
    float y0;
    // Segment end X coordinate in [0, 1].
    float x1;
    // Segment end Y coordinate in [0, 1].
    float y1;
};

// Minimal uppercase vector stroke font in normalized [0, 1] x [0, 1] coordinates (origin bottom-
// left, +X right, +Y up). Returns false for unsupported characters.
bool glyphStrokes(char ch, std::vector<StrokeSeg>& out) {
    out.clear();
    const char up = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    switch (up) {
        case ' ':
            return true;
        case 'A':
            out = {{0.0F, 0.0F, 0.5F, 1.0F}, {0.5F, 1.0F, 1.0F, 0.0F}, {0.2F, 0.4F, 0.8F, 0.4F}};
            return true;
        case 'B':
            out = {{0.0F, 0.0F, 0.0F, 1.0F},    {0.0F, 1.0F, 0.75F, 1.0F},
                   {0.75F, 1.0F, 0.9F, 0.75F},  {0.9F, 0.75F, 0.75F, 0.52F},
                   {0.0F, 0.52F, 0.75F, 0.52F}, {0.75F, 0.52F, 1.0F, 0.25F},
                   {1.0F, 0.25F, 0.75F, 0.0F},  {0.75F, 0.0F, 0.0F, 0.0F}};
            return true;
        case 'C':
            out = {{1.0F, 0.85F, 0.75F, 1.0F}, {0.75F, 1.0F, 0.25F, 1.0F},
                   {0.25F, 1.0F, 0.0F, 0.75F}, {0.0F, 0.75F, 0.0F, 0.25F},
                   {0.0F, 0.25F, 0.25F, 0.0F}, {0.25F, 0.0F, 0.75F, 0.0F},
                   {0.75F, 0.0F, 1.0F, 0.15F}};
            return true;
        case 'D':
            out = {{0.0F, 0.0F, 0.0F, 1.0F}, {0.0F, 1.0F, 0.65F, 1.0F}, {0.65F, 1.0F, 1.0F, 0.7F},
                   {1.0F, 0.7F, 1.0F, 0.3F}, {1.0F, 0.3F, 0.65F, 0.0F}, {0.65F, 0.0F, 0.0F, 0.0F}};
            return true;
        case 'E':
            out = {{1.0F, 1.0F, 0.0F, 1.0F},
                   {0.0F, 1.0F, 0.0F, 0.0F},
                   {0.0F, 0.0F, 1.0F, 0.0F},
                   {0.0F, 0.52F, 0.75F, 0.52F}};
            return true;
        case 'F':
            out = {{1.0F, 1.0F, 0.0F, 1.0F}, {0.0F, 1.0F, 0.0F, 0.0F}, {0.0F, 0.52F, 0.75F, 0.52F}};
            return true;
        case 'G':
            out = {{1.0F, 0.85F, 0.75F, 1.0F}, {0.75F, 1.0F, 0.25F, 1.0F},
                   {0.25F, 1.0F, 0.0F, 0.75F}, {0.0F, 0.75F, 0.0F, 0.25F},
                   {0.0F, 0.25F, 0.25F, 0.0F}, {0.25F, 0.0F, 0.85F, 0.0F},
                   {0.85F, 0.0F, 1.0F, 0.25F}, {1.0F, 0.25F, 1.0F, 0.45F},
                   {1.0F, 0.45F, 0.55F, 0.45F}};
            return true;
        case 'H':
            out = {{0.0F, 0.0F, 0.0F, 1.0F}, {1.0F, 0.0F, 1.0F, 1.0F}, {0.0F, 0.5F, 1.0F, 0.5F}};
            return true;
        case 'I':
            out = {{0.2F, 1.0F, 0.8F, 1.0F}, {0.5F, 0.0F, 0.5F, 1.0F}, {0.2F, 0.0F, 0.8F, 0.0F}};
            return true;
        case 'J':
            out = {{0.2F, 1.0F, 1.0F, 1.0F},
                   {0.75F, 1.0F, 0.75F, 0.25F},
                   {0.75F, 0.25F, 0.5F, 0.0F},
                   {0.5F, 0.0F, 0.2F, 0.0F},
                   {0.2F, 0.0F, 0.0F, 0.25F}};
            return true;
        case 'K':
            out = {
                {0.0F, 0.0F, 0.0F, 1.0F}, {1.0F, 1.0F, 0.0F, 0.45F}, {0.25F, 0.5875F, 1.0F, 0.0F}};
            return true;
        case 'L':
            out = {{0.0F, 1.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F, 0.0F}};
            return true;
        case 'M':
            out = {{0.0F, 0.0F, 0.0F, 1.0F},
                   {0.0F, 1.0F, 0.5F, 0.35F},
                   {0.5F, 0.35F, 1.0F, 1.0F},
                   {1.0F, 1.0F, 1.0F, 0.0F}};
            return true;
        case 'N':
            out = {{0.0F, 0.0F, 0.0F, 1.0F}, {0.0F, 1.0F, 1.0F, 0.0F}, {1.0F, 0.0F, 1.0F, 1.0F}};
            return true;
        case 'O':
            out = {{0.25F, 1.0F, 0.75F, 1.0F}, {0.75F, 1.0F, 1.0F, 0.75F},
                   {1.0F, 0.75F, 1.0F, 0.25F}, {1.0F, 0.25F, 0.75F, 0.0F},
                   {0.75F, 0.0F, 0.25F, 0.0F}, {0.25F, 0.0F, 0.0F, 0.25F},
                   {0.0F, 0.25F, 0.0F, 0.75F}, {0.0F, 0.75F, 0.25F, 1.0F}};
            return true;
        case 'P':
            out = {{0.0F, 0.0F, 0.0F, 1.0F},
                   {0.0F, 1.0F, 0.75F, 1.0F},
                   {0.75F, 1.0F, 1.0F, 0.75F},
                   {1.0F, 0.75F, 0.75F, 0.5F},
                   {0.75F, 0.5F, 0.0F, 0.5F}};
            return true;
        case 'Q':
            out = {
                {0.25F, 1.0F, 0.75F, 1.0F}, {0.75F, 1.0F, 1.0F, 0.75F}, {1.0F, 0.75F, 1.0F, 0.25F},
                {1.0F, 0.25F, 0.75F, 0.0F}, {0.75F, 0.0F, 0.25F, 0.0F}, {0.25F, 0.0F, 0.0F, 0.25F},
                {0.0F, 0.25F, 0.0F, 0.75F}, {0.0F, 0.75F, 0.25F, 1.0F}, {0.6F, 0.3F, 1.0F, 0.0F}};
            return true;
        case 'R':
            out = {{0.0F, 0.0F, 0.0F, 1.0F},   {0.0F, 1.0F, 0.75F, 1.0F},
                   {0.75F, 1.0F, 1.0F, 0.75F}, {1.0F, 0.75F, 0.75F, 0.5F},
                   {0.75F, 0.5F, 0.0F, 0.5F},  {0.5F, 0.5F, 1.0F, 0.0F}};
            return true;
        case 'S':
            out = {{1.0F, 0.85F, 0.75F, 1.0F},   {0.75F, 1.0F, 0.25F, 1.0F},
                   {0.25F, 1.0F, 0.0F, 0.78F},   {0.0F, 0.78F, 0.25F, 0.55F},
                   {0.25F, 0.55F, 0.75F, 0.45F}, {0.75F, 0.45F, 1.0F, 0.22F},
                   {1.0F, 0.22F, 0.75F, 0.0F},   {0.75F, 0.0F, 0.25F, 0.0F},
                   {0.25F, 0.0F, 0.0F, 0.15F}};
            return true;
        case 'T':
            out = {{0.0F, 1.0F, 1.0F, 1.0F}, {0.5F, 1.0F, 0.5F, 0.0F}};
            return true;
        case 'U':
            out = {{0.0F, 1.0F, 0.0F, 0.25F},
                   {0.0F, 0.25F, 0.25F, 0.0F},
                   {0.25F, 0.0F, 0.75F, 0.0F},
                   {0.75F, 0.0F, 1.0F, 0.25F},
                   {1.0F, 0.25F, 1.0F, 1.0F}};
            return true;
        case 'V':
            out = {{0.0F, 1.0F, 0.5F, 0.0F}, {0.5F, 0.0F, 1.0F, 1.0F}};
            return true;
        case 'W':
            out = {{0.0F, 1.0F, 0.2F, 0.0F},
                   {0.2F, 0.0F, 0.5F, 0.6F},
                   {0.5F, 0.6F, 0.8F, 0.0F},
                   {0.8F, 0.0F, 1.0F, 1.0F}};
            return true;
        case 'X':
            out = {{0.0F, 1.0F, 1.0F, 0.0F}, {0.0F, 0.0F, 1.0F, 1.0F}};
            return true;
        case 'Y':
            out = {{0.0F, 1.0F, 0.5F, 0.5F}, {1.0F, 1.0F, 0.5F, 0.5F}, {0.5F, 0.5F, 0.5F, 0.0F}};
            return true;
        case 'Z':
            out = {{0.0F, 1.0F, 1.0F, 1.0F}, {1.0F, 1.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 1.0F, 0.0F}};
            return true;
        case '0':
            out = {
                {0.25F, 1.0F, 0.75F, 1.0F}, {0.75F, 1.0F, 1.0F, 0.75F}, {1.0F, 0.75F, 1.0F, 0.25F},
                {1.0F, 0.25F, 0.75F, 0.0F}, {0.75F, 0.0F, 0.25F, 0.0F}, {0.25F, 0.0F, 0.0F, 0.25F},
                {0.0F, 0.25F, 0.0F, 0.75F}, {0.0F, 0.75F, 0.25F, 1.0F}, {0.15F, 0.2F, 0.85F, 0.8F}};
            return true;
        case '1':
            out = {{0.2F, 0.78F, 0.5F, 1.0F}, {0.5F, 1.0F, 0.5F, 0.0F}, {0.2F, 0.0F, 0.8F, 0.0F}};
            return true;
        case '2':
            out = {{0.0F, 0.8F, 0.25F, 1.0F},
                   {0.25F, 1.0F, 0.75F, 1.0F},
                   {0.75F, 1.0F, 1.0F, 0.75F},
                   {1.0F, 0.75F, 0.0F, 0.0F},
                   {0.0F, 0.0F, 1.0F, 0.0F}};
            return true;
        case '3':
            out = {{0.0F, 1.0F, 0.8F, 1.0F},    {0.8F, 1.0F, 1.0F, 0.75F},
                   {1.0F, 0.75F, 0.75F, 0.52F}, {0.3F, 0.52F, 0.75F, 0.52F},
                   {0.75F, 0.52F, 1.0F, 0.25F}, {1.0F, 0.25F, 0.75F, 0.0F},
                   {0.75F, 0.0F, 0.0F, 0.0F}};
            return true;
        case '4':
            out = {
                {0.75F, 0.0F, 0.75F, 1.0F}, {0.75F, 1.0F, 0.0F, 0.35F}, {0.0F, 0.35F, 1.0F, 0.35F}};
            return true;
        case '5':
            out = {{1.0F, 1.0F, 0.0F, 1.0F},    {0.0F, 1.0F, 0.0F, 0.55F},
                   {0.0F, 0.55F, 0.75F, 0.55F}, {0.75F, 0.55F, 1.0F, 0.3F},
                   {1.0F, 0.3F, 0.75F, 0.0F},   {0.75F, 0.0F, 0.0F, 0.0F}};
            return true;
        case '6':
            out = {{0.85F, 1.0F, 0.25F, 1.0F},  {0.25F, 1.0F, 0.0F, 0.7F},
                   {0.0F, 0.7F, 0.0F, 0.25F},   {0.0F, 0.25F, 0.25F, 0.0F},
                   {0.25F, 0.0F, 0.75F, 0.0F},  {0.75F, 0.0F, 1.0F, 0.25F},
                   {1.0F, 0.25F, 0.75F, 0.52F}, {0.75F, 0.52F, 0.0F, 0.52F}};
            return true;
        case '7':
            out = {{0.0F, 1.0F, 1.0F, 1.0F}, {1.0F, 1.0F, 0.35F, 0.0F}};
            return true;
        case '8':
            out = {{0.25F, 1.0F, 0.75F, 1.0F},  {0.75F, 1.0F, 1.0F, 0.75F},
                   {1.0F, 0.75F, 0.75F, 0.52F}, {0.75F, 0.52F, 0.25F, 0.52F},
                   {0.25F, 0.52F, 0.0F, 0.75F}, {0.0F, 0.75F, 0.25F, 1.0F},
                   {0.25F, 0.52F, 0.0F, 0.25F}, {0.0F, 0.25F, 0.25F, 0.0F},
                   {0.25F, 0.0F, 0.75F, 0.0F},  {0.75F, 0.0F, 1.0F, 0.25F},
                   {1.0F, 0.25F, 0.75F, 0.52F}};
            return true;
        case '9':
            out = {{0.15F, 0.0F, 0.75F, 0.0F},  {0.75F, 0.0F, 1.0F, 0.3F},
                   {1.0F, 0.3F, 1.0F, 0.75F},   {1.0F, 0.75F, 0.75F, 1.0F},
                   {0.75F, 1.0F, 0.25F, 1.0F},  {0.25F, 1.0F, 0.0F, 0.75F},
                   {0.0F, 0.75F, 0.25F, 0.48F}, {0.25F, 0.48F, 1.0F, 0.48F}};
            return true;
        case '-':
            out = {{0.15F, 0.5F, 0.85F, 0.5F}};
            return true;
        case '_':
            out = {{0.0F, 0.0F, 1.0F, 0.0F}};
            return true;
        case '.':
            out = {{0.45F, 0.05F, 0.55F, 0.05F}};
            return true;
        case ':':
            out = {{0.45F, 0.28F, 0.55F, 0.28F}, {0.45F, 0.72F, 0.55F, 0.72F}};
            return true;
        case '/':
            out = {{0.1F, 0.0F, 0.9F, 1.0F}};
            return true;
        case '+':
            out = {{0.1F, 0.5F, 0.9F, 0.5F}, {0.5F, 0.15F, 0.5F, 0.85F}};
            return true;
        default:
            return false;
    }
}

// Single URDF primitive and its local origin produced by compound shape expansion.
struct ExpandedPart {
    // Local transform of the primitive relative to the compound shape's frame.
    urdf::Origin origin;
    // Standard URDF primitive geometry (Box, Cylinder, or Sphere).
    urdf::Geometry geometry;
};

// Expands a capsule specification into one Z-aligned cylinder and two hemispherical end spheres.
OpResult<std::vector<ExpandedPart>> expandCapsule(const CompoundShapeSpec& spec) {
    if (!isPositiveFinite(spec.radius)) {
        return OpResult<std::vector<ExpandedPart>>::Failure(
            "invalid_argument", "Capsule 'radius' must be a positive finite number.",
            "shape.radius");
    }
    if (!isPositiveFinite(spec.length)) {
        return OpResult<std::vector<ExpandedPart>>::Failure(
            "invalid_argument", "Capsule 'length' must be a positive finite number.",
            "shape.length");
    }
    const float half_l = spec.length * 0.5F;
    std::vector<ExpandedPart> parts;
    parts.reserve(3);
    parts.push_back({urdf::Origin(), urdf::Geometry(urdf::Cylinder(spec.radius, spec.length))});
    parts.push_back({urdf::Origin({0.0F, 0.0F, half_l}, Vector3Zero()),
                     urdf::Geometry(urdf::Sphere(spec.radius))});
    parts.push_back({urdf::Origin({0.0F, 0.0F, -half_l}, Vector3Zero()),
                     urdf::Geometry(urdf::Sphere(spec.radius))});
    return OpResult<std::vector<ExpandedPart>>::Success(std::move(parts), false);
}

// Expands a rounded-box specification into 3 core boxes, 12 edge cylinders, and 8 corner spheres.
OpResult<std::vector<ExpandedPart>> expandRoundedBox(const CompoundShapeSpec& spec) {
    if (!isPositiveFinite(spec.size.x) || !isPositiveFinite(spec.size.y) ||
        !isPositiveFinite(spec.size.z)) {
        return OpResult<std::vector<ExpandedPart>>::Failure(
            "invalid_argument", "Rounded box 'size' must have positive finite components.",
            "shape.size");
    }
    const float min_dim = std::min({spec.size.x, spec.size.y, spec.size.z});
    const float r = spec.radius;
    const float ix = spec.size.x - 2.0F * r;
    const float iy = spec.size.y - 2.0F * r;
    const float iz = spec.size.z - 2.0F * r;
    if (!isPositiveFinite(r) || !(2.0F * r < min_dim) || !isPositiveFinite(ix) ||
        !isPositiveFinite(iy) || !isPositiveFinite(iz)) {
        return OpResult<std::vector<ExpandedPart>>::Failure(
            "invalid_argument",
            "Rounded box 'radius' must be positive and strictly less than half the smallest "
            "dimension.",
            "shape.radius");
    }
    const float hx = ix * 0.5F;
    const float hy = iy * 0.5F;
    const float hz = iz * 0.5F;
    std::vector<ExpandedPart> parts;
    parts.reserve(23);
    // 3 overlapping core boxes spanning the full outer dimensions along each axis.
    parts.push_back({urdf::Origin(), urdf::Geometry(urdf::Box({ix, iy, spec.size.z}))});
    parts.push_back({urdf::Origin(), urdf::Geometry(urdf::Box({ix, spec.size.y, iz}))});
    parts.push_back({urdf::Origin(), urdf::Geometry(urdf::Box({spec.size.x, iy, iz}))});
    // 12 edge cylinders (4 along Z, 4 along Y, 4 along X).
    const float signs[2] = {-1.0F, 1.0F};
    for (float sx : signs) {
        for (float sy : signs) {
            parts.push_back({urdf::Origin({sx * hx, sy * hy, 0.0F}, Vector3Zero()),
                             urdf::Geometry(urdf::Cylinder(r, iz))});
        }
    }
    for (float sx : signs) {
        for (float sz : signs) {
            parts.push_back({urdf::Origin({sx * hx, 0.0F, sz * hz}, {PI * 0.5F, 0.0F, 0.0F}),
                             urdf::Geometry(urdf::Cylinder(r, iy))});
        }
    }
    for (float sy : signs) {
        for (float sz : signs) {
            parts.push_back({urdf::Origin({0.0F, sy * hy, sz * hz}, {0.0F, PI * 0.5F, 0.0F}),
                             urdf::Geometry(urdf::Cylinder(r, ix))});
        }
    }
    // 8 corner spheres.
    for (float sx : signs) {
        for (float sy : signs) {
            for (float sz : signs) {
                parts.push_back({urdf::Origin({sx * hx, sy * hy, sz * hz}, Vector3Zero()),
                                 urdf::Geometry(urdf::Sphere(r))});
            }
        }
    }
    return OpResult<std::vector<ExpandedPart>>::Success(std::move(parts), false);
}

// Expands a stroke-font label specification into rotated thin box primitives in the XY plane.
OpResult<std::vector<ExpandedPart>> expandLabel(const CompoundShapeSpec& spec) {
    if (spec.text.empty() || spec.text.size() > kMaxLabelChars) {
        return OpResult<std::vector<ExpandedPart>>::Failure(
            "invalid_argument",
            fmt::format("Label 'text' must be 1..{} characters.", kMaxLabelChars), "shape.text");
    }
    if (!isPositiveFinite(spec.height)) {
        return OpResult<std::vector<ExpandedPart>>::Failure(
            "invalid_argument", "Label 'height' must be a positive finite number.", "shape.height");
    }
    if (!isPositiveFinite(spec.thickness)) {
        return OpResult<std::vector<ExpandedPart>>::Failure(
            "invalid_argument", "Label 'thickness' must be a positive finite number.",
            "shape.thickness");
    }
    const float sw = spec.stroke_width ? *spec.stroke_width : (spec.height * 0.14F);
    if (!isPositiveFinite(sw) || sw > spec.height * 0.5F) {
        return OpResult<std::vector<ExpandedPart>>::Failure(
            "invalid_argument",
            "Label 'stroke_width' must be positive and at most half of 'height'.",
            "shape.stroke_width");
    }
    if (spec.align != "left" && spec.align != "center" && spec.align != "right") {
        return OpResult<std::vector<ExpandedPart>>::Failure(
            "invalid_argument", "Label 'align' must be 'left', 'center', or 'right'.",
            "shape.align");
    }

    const float char_w = spec.height * 0.62F;
    const float gap = spec.height * 0.18F;
    const float advance = char_w + gap;
    const float total_w = static_cast<float>(spec.text.size()) * advance - gap;
    if (!isPositiveFinite(total_w)) {
        return OpResult<std::vector<ExpandedPart>>::Failure(
            "invalid_argument", "Label dimensions overflow finite float range.", "shape.height");
    }
    const float x_start = (spec.align == "left")     ? 0.0F
                          : (spec.align == "center") ? (-0.5F * total_w)
                                                     : (-total_w);
    const float y_base = -0.5F * spec.height;

    std::vector<ExpandedPart> parts;
    std::vector<StrokeSeg> segs;
    for (size_t ci = 0; ci < spec.text.size(); ++ci) {
        if (!glyphStrokes(spec.text[ci], segs)) {
            const unsigned char uch = static_cast<unsigned char>(spec.text[ci]);
            const std::string repr = (uch >= 32 && uch <= 126)
                                         ? fmt::format("'{}'", spec.text[ci])
                                         : fmt::format("0x{:02X}", static_cast<unsigned>(uch));
            return OpResult<std::vector<ExpandedPart>>::Failure(
                "invalid_argument",
                fmt::format("Unsupported label character {} at index {} (supported: A-Z, 0-9, "
                            "space, - _ . : / +).",
                            repr, ci),
                "shape.text");
        }
        const float cx = x_start + static_cast<float>(ci) * advance;
        for (const StrokeSeg& s : segs) {
            const float x0 = cx + s.x0 * char_w;
            const float y0 = y_base + s.y0 * spec.height;
            const float x1 = cx + s.x1 * char_w;
            const float y1 = y_base + s.y1 * spec.height;
            const float dx = x1 - x0;
            const float dy = y1 - y0;
            const float len = std::hypot(dx, dy);
            const float yaw = std::atan2(dy, dx);
            const float box_len = len + sw;
            const urdf::Origin seg_origin({0.5F * (x0 + x1), 0.5F * (y0 + y1), 0.0F},
                                          {0.0F, 0.0F, yaw});
            if (!isPositiveFinite(box_len) || !isFiniteOrigin(seg_origin)) {
                return OpResult<std::vector<ExpandedPart>>::Failure(
                    "invalid_argument", "Label geometry overflows finite float range.",
                    "shape.height");
            }
            parts.push_back({seg_origin, urdf::Geometry(urdf::Box({box_len, sw, spec.thickness}))});
            if (parts.size() > kMaxLabelPrimitives) {
                return OpResult<std::vector<ExpandedPart>>::Failure(
                    "invalid_argument",
                    fmt::format("Label exceeds maximum of {} primitives.", kMaxLabelPrimitives),
                    "shape.text");
            }
        }
    }
    if (parts.empty()) {
        return OpResult<std::vector<ExpandedPart>>::Failure(
            "invalid_argument", "Label 'text' must contain at least one visible character.",
            "shape.text");
    }
    return OpResult<std::vector<ExpandedPart>>::Success(std::move(parts), false);
}

// Expands a tapered cylinder (frustum/cone) into non-overlapping coaxial cylinder slices along Z.
OpResult<std::vector<ExpandedPart>> expandTaperedCylinder(const CompoundShapeSpec& spec) {
    if (!isFinite(spec.bottom_radius) || spec.bottom_radius < 0.0F) {
        return OpResult<std::vector<ExpandedPart>>::Failure(
            "invalid_argument", "Tapered cylinder 'bottom_radius' must be a finite number >= 0.",
            "shape.bottom_radius");
    }
    if (!isFinite(spec.top_radius) || spec.top_radius < 0.0F) {
        return OpResult<std::vector<ExpandedPart>>::Failure(
            "invalid_argument", "Tapered cylinder 'top_radius' must be a finite number >= 0.",
            "shape.top_radius");
    }
    if (!(spec.bottom_radius > 0.0F || spec.top_radius > 0.0F)) {
        return OpResult<std::vector<ExpandedPart>>::Failure(
            "invalid_argument",
            "At least one of 'bottom_radius' or 'top_radius' must be strictly positive.", "shape");
    }
    if (!isPositiveFinite(spec.length)) {
        return OpResult<std::vector<ExpandedPart>>::Failure(
            "invalid_argument", "Tapered cylinder 'length' must be a positive finite number.",
            "shape.length");
    }
    if (spec.segments < 2 || spec.segments > kMaxTaperedSegments) {
        return OpResult<std::vector<ExpandedPart>>::Failure(
            "invalid_argument",
            fmt::format("Tapered cylinder 'segments' must be in [2, {}].", kMaxTaperedSegments),
            "shape.segments");
    }

    const double slice_h_d = static_cast<double>(spec.length) / static_cast<double>(spec.segments);
    const float slice_h = static_cast<float>(slice_h_d);
    if (!isPositiveFinite(slice_h)) {
        return OpResult<std::vector<ExpandedPart>>::Failure(
            "invalid_argument",
            "Tapered cylinder slice height underflows or overflows float range.", "shape.length");
    }

    std::vector<ExpandedPart> parts;
    parts.reserve(spec.segments);
    const double r0 = static_cast<double>(spec.bottom_radius);
    const double r1 = static_cast<double>(spec.top_radius);
    const double z_start = -0.5 * static_cast<double>(spec.length);
    for (size_t i = 0; i < spec.segments; ++i) {
        const double t = (static_cast<double>(i) + 0.5) / static_cast<double>(spec.segments);
        const float r = static_cast<float>(r0 + t * (r1 - r0));
        const float z = static_cast<float>(z_start + (static_cast<double>(i) + 0.5) * slice_h_d);
        if (!isPositiveFinite(r) || !isFinite(z)) {
            return OpResult<std::vector<ExpandedPart>>::Failure(
                "invalid_argument", "Tapered cylinder slice dimensions overflow float range.",
                "shape");
        }
        parts.push_back({urdf::Origin({0.0F, 0.0F, z}, Vector3Zero()),
                         urdf::Geometry(urdf::Cylinder(r, slice_h))});
    }
    return OpResult<std::vector<ExpandedPart>>::Success(std::move(parts), false);
}

}  // namespace

OpResult<AddCompoundResult> addCompoundToLink(EditContext& ctx, const std::string& link_name,
                                              const CompoundShapeSpec& spec,
                                              const std::string& target,
                                              const std::optional<urdf::Origin>& origin,
                                              const std::optional<std::string>& material_name,
                                              const std::string& name_prefix) {
    if (!ctx.robot) {
        return OpResult<AddCompoundResult>::Failure("no_robot", "No robot is loaded.");
    }
    if (target != "visual" && target != "collision" && target != "both") {
        return OpResult<AddCompoundResult>::Failure(
            "invalid_argument", "'target' must be 'visual', 'collision', or 'both'.", "target");
    }
    if (spec.kind == CompoundShapeSpec::Kind::kLabel && target != "visual") {
        return OpResult<AddCompoundResult>::Failure(
            "invalid_argument", "'label' compound shape only supports target='visual'.", "target");
    }
    if (target == "collision" && material_name.has_value()) {
        return OpResult<AddCompoundResult>::Failure(
            "invalid_argument", "'material' cannot be set when target is 'collision'.", "material");
    }
    if (auto err = validatePersistedName(name_prefix, "name_prefix", "'name_prefix'",
                                         /*allow_empty=*/true, kMaxCompoundNamePrefixBytes)) {
        return OpResult<AddCompoundResult>::Failure(err->code, err->message, err->field);
    }
    if (material_name.has_value()) {
        if (auto err = validatePersistedName(*material_name, "material", "'material'",
                                             /*allow_empty=*/false, kMaxPersistedNameBytes)) {
            return OpResult<AddCompoundResult>::Failure(err->code, err->message, err->field);
        }
        if (ctx.robot->getMaterials().count(*material_name) == 0) {
            return OpResult<AddCompoundResult>::Failure(
                "not_found",
                fmt::format("Material '{}' does not exist. Add it first with 'material-add'.",
                            *material_name),
                "material");
        }
    }
    if (origin && !isFiniteOrigin(*origin)) {
        return OpResult<AddCompoundResult>::Failure(
            "invalid_argument", "'origin' must contain finite xyz and rpy values.", "origin");
    }

    auto found = findLinkStrict(*ctx.robot, link_name);
    if (!found.value) {
        return OpResult<AddCompoundResult>::Failure(found.error.code, found.error.message, "link");
    }
    const urdf::LinkNodePtr& link = *found.value;

    OpResult<std::vector<ExpandedPart>> expanded =
        (spec.kind == CompoundShapeSpec::Kind::kCapsule)           ? expandCapsule(spec)
        : (spec.kind == CompoundShapeSpec::Kind::kRoundedBox)      ? expandRoundedBox(spec)
        : (spec.kind == CompoundShapeSpec::Kind::kTaperedCylinder) ? expandTaperedCylinder(spec)
                                                                   : expandLabel(spec);
    if (!expanded.ok || !expanded.value) {
        return OpResult<AddCompoundResult>::Failure(expanded.error.code, expanded.error.message,
                                                    expanded.error.field);
    }
    const std::vector<ExpandedPart>& parts = *expanded.value;

    const Matrix outer_mat = origin ? origin->toMatrix() : MatrixIdentity();
    const bool has_outer = origin.has_value();

    const size_t base_vis = link->link.visual.size();
    const size_t base_col = link->link.collision.size();
    const bool add_vis = (target == "visual" || target == "both");
    const bool add_col = (target == "collision" || target == "both");

    LinkPatch patch;
    if (add_vis) patch.visuals.reserve(parts.size());
    if (add_col) patch.collisions.reserve(parts.size());

    std::optional<Vector3> prev_tapered_xyz;
    const bool check_tapered_precision =
        (spec.kind == CompoundShapeSpec::Kind::kTaperedCylinder && spec.segments >= 2);
    const double ideal_slice_len =
        check_tapered_precision ? (static_cast<double>(spec.length) / spec.segments) : 0.0;
    // Compute outer rotation/translation in double precision so we can verify float32 rounding
    // does not materially distort slice centers or axial spacing at large translations.
    const double o_r00 = outer_mat.m0;
    const double o_r01 = outer_mat.m4;
    const double o_r02 = outer_mat.m8;
    const double o_r10 = outer_mat.m1;
    const double o_r11 = outer_mat.m5;
    const double o_r12 = outer_mat.m9;
    const double o_r20 = outer_mat.m2;
    const double o_r21 = outer_mat.m6;
    const double o_r22 = outer_mat.m10;
    const double o_tx = outer_mat.m12;
    const double o_ty = outer_mat.m13;
    const double o_tz = outer_mat.m14;
    // Unit cylinder axis in link space (local Z transformed by outer_mat) used to verify axial
    // separation between adjacent float32-rounded slices even under rotation + large translation.
    const double axis_len = std::sqrt(o_r02 * o_r02 + o_r12 * o_r12 + o_r22 * o_r22);
    const double ax_x = (has_outer && axis_len > 1e-12) ? (o_r02 / axis_len) : 0.0;
    const double ax_y = (has_outer && axis_len > 1e-12) ? (o_r12 / axis_len) : 0.0;
    const double ax_z = (has_outer && axis_len > 1e-12) ? (o_r22 / axis_len) : 1.0;
    for (size_t i = 0; i < parts.size(); ++i) {
        urdf::Origin final_origin = parts[i].origin;
        if (has_outer) {
            const Matrix combined = matMul(outer_mat, parts[i].origin.toMatrix());
            final_origin = urdf::Origin(urdf::PosFromMatrix(combined), urdf::MatrixToXYZ(combined));
            if (!isFiniteOrigin(final_origin)) {
                return OpResult<AddCompoundResult>::Failure(
                    "invalid_argument",
                    "Compound primitive transform overflows finite float range.", "origin");
            }
        }
        if (check_tapered_precision) {
            const double lx = parts[i].origin.xyz.x;
            const double ly = parts[i].origin.xyz.y;
            const double lz = parts[i].origin.xyz.z;
            const double ix = has_outer ? (o_r00 * lx + o_r01 * ly + o_r02 * lz + o_tx) : lx;
            const double iy = has_outer ? (o_r10 * lx + o_r11 * ly + o_r12 * lz + o_ty) : ly;
            const double iz = has_outer ? (o_r20 * lx + o_r21 * ly + o_r22 * lz + o_tz) : lz;
            const double dx = static_cast<double>(final_origin.xyz.x) - ix;
            const double dy = static_cast<double>(final_origin.xyz.y) - iy;
            const double dz = static_cast<double>(final_origin.xyz.z) - iz;
            const double pos_err = std::sqrt(dx * dx + dy * dy + dz * dz);
            bool distorted = pos_err > 0.02 * ideal_slice_len;
            if (!distorted && prev_tapered_xyz) {
                const double sx = static_cast<double>(final_origin.xyz.x) - prev_tapered_xyz->x;
                const double sy = static_cast<double>(final_origin.xyz.y) - prev_tapered_xyz->y;
                const double sz = static_cast<double>(final_origin.xyz.z) - prev_tapered_xyz->z;
                const double axial_sep = sx * ax_x + sy * ax_y + sz * ax_z;
                const double lx_lat = sx - axial_sep * ax_x;
                const double ly_lat = sy - axial_sep * ax_y;
                const double lz_lat = sz - axial_sep * ax_z;
                const double lateral_err =
                    std::sqrt(lx_lat * lx_lat + ly_lat * ly_lat + lz_lat * lz_lat);
                const auto* prev_cyl = parts[i - 1].geometry.as<urdf::Cylinder>();
                const auto* curr_cyl = parts[i].geometry.as<urdf::Cylinder>();
                const double min_pair_r =
                    (prev_cyl && curr_cyl)
                        ? std::min(static_cast<double>(prev_cyl->radius),
                                   static_cast<double>(curr_cyl->radius))
                        : static_cast<double>(std::max(spec.bottom_radius, spec.top_radius));
                // Keep axial separation within [-5e-5 * ideal_slice_len, +min(2% * slice, 5% *
                // min_r)] and lateral drift <= 5% of the narrower slice radius so adjacent slices
                // neither overlap beyond compute-inertia's tolerance nor detach into visible gaps.
                const double max_axial_gap = std::min(0.02 * ideal_slice_len, 0.05 * min_pair_r);
                if (axial_sep < (1.0 - 5e-5) * ideal_slice_len ||
                    axial_sep > ideal_slice_len + max_axial_gap ||
                    lateral_err > 0.05 * min_pair_r) {
                    distorted = true;
                }
            }
            if (distorted) {
                return OpResult<AddCompoundResult>::Failure(
                    "invalid_argument",
                    "Tapered cylinder slice origins lose float32 precision at this origin offset "
                    "(causing gaps or overlaps); reduce the translation magnitude or segment "
                    "count.",
                    "origin");
            }
            prev_tapered_xyz = final_origin.xyz;
        }
        const std::optional<std::string> part_name =
            name_prefix.empty() ? std::nullopt
                                : std::optional<std::string>(fmt::format("{}_{}", name_prefix, i));
        if (add_vis) {
            VisualPatchOp vop;
            vop.kind = VisualPatchOp::Kind::kAppend;
            if (part_name) vop.name = OptionalPatch<std::string>::Set(*part_name);
            vop.origin = OptionalPatch<urdf::Origin>::Set(final_origin);
            vop.geometry = parts[i].geometry;
            if (material_name) vop.material_name = OptionalPatch<std::string>::Set(*material_name);
            patch.visuals.push_back(std::move(vop));
        }
        if (add_col) {
            CollisionPatchOp cop;
            cop.kind = CollisionPatchOp::Kind::kAppend;
            if (part_name) cop.name = OptionalPatch<std::string>::Set(*part_name);
            cop.origin = OptionalPatch<urdf::Origin>::Set(final_origin);
            cop.geometry = parts[i].geometry;
            patch.collisions.push_back(std::move(cop));
        }
    }

    auto upd = updateLink(ctx, link_name, patch);
    if (!upd.ok) {
        return OpResult<AddCompoundResult>::Failure(upd.error.code, upd.error.message,
                                                    upd.error.field);
    }

    AddCompoundResult out_res;
    out_res.primitive_count = parts.size();
    if (add_vis) {
        out_res.visual_indices.reserve(parts.size());
        for (size_t i = 0; i < parts.size(); ++i) out_res.visual_indices.push_back(base_vis + i);
    }
    if (add_col) {
        out_res.collision_indices.reserve(parts.size());
        for (size_t i = 0; i < parts.size(); ++i) out_res.collision_indices.push_back(base_col + i);
    }
    return OpResult<AddCompoundResult>::Success(std::move(out_res), upd.changed);
}

}  // namespace ops
