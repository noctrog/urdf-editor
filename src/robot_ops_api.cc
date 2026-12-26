#include <editor_utils.h>
#include <fmt/format.h>
#include <import_mesh.h>
#include <raymath.h>
#include <robot_ops_api.h>

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <filesystem>
#include <set>
#include <utility>

namespace ops {

namespace {

bool isFinite(float v) { return std::isfinite(v); }
bool isPositiveFinite(float v) { return std::isfinite(v) && v > 0.0F; }
bool fitsFloat(double v) { return std::isfinite(v) && std::abs(v) <= static_cast<double>(FLT_MAX); }
bool isFiniteVec3(const Vector3& v) { return isFinite(v.x) && isFinite(v.y) && isFinite(v.z); }
bool isFiniteVec4(const Vector4& v) {
    return isFinite(v.x) && isFinite(v.y) && isFinite(v.z) && isFinite(v.w);
}
bool isValidRgba(const Vector4& c) {
    return isFiniteVec4(c) && c.x >= 0.0F && c.x <= 1.0F && c.y >= 0.0F && c.y <= 1.0F &&
           c.z >= 0.0F && c.z <= 1.0F && c.w >= 0.0F && c.w <= 1.0F;
}
bool isFiniteOrigin(const urdf::Origin& o) { return isFiniteVec3(o.xyz) && isFiniteVec3(o.rpy); }
bool isFiniteMatrix(const Matrix& m) {
    return isFinite(m.m0) && isFinite(m.m1) && isFinite(m.m2) && isFinite(m.m3) && isFinite(m.m4) &&
           isFinite(m.m5) && isFinite(m.m6) && isFinite(m.m7) && isFinite(m.m8) && isFinite(m.m9) &&
           isFinite(m.m10) && isFinite(m.m11) && isFinite(m.m12) && isFinite(m.m13) &&
           isFinite(m.m14) && isFinite(m.m15);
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

std::optional<OpError> validateAxis(const urdf::Axis& ax, const std::string& field) {
    if (!isFiniteVec3(ax.xyz)) {
        return OpError{"invalid_argument", field, "Joint axis components must be finite."};
    }
    if (Vector3Length(ax.xyz) <= 1e-6F) {
        return OpError{"invalid_argument", field, "Joint axis cannot be the zero vector."};
    }
    return std::nullopt;
}

std::optional<OpError> validateDynamics(const urdf::Dynamics& dyn, const std::string& field) {
    if (!isFinite(dyn.damping) || !isFinite(dyn.friction)) {
        return OpError{"invalid_argument", field, "Joint dynamics values must be finite."};
    }
    return std::nullopt;
}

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
// transformed bounding corners (when local bounds are available).
bool areGeometryWorldBoundsFinite(const urdf::Geometry& geom,
                                  const std::optional<urdf::Origin>& origin,
                                  const Model* loaded_model, const Matrix& link_world) {
    const Matrix local_mat = origin ? origin->toMatrix() : MatrixIdentity();
    const Matrix world_mat = MatrixMultiply(local_mat, link_world);
    if (!isFiniteMatrix(world_mat)) return false;
    const urdf::LocalBounds local = urdf::computeGeometryLocalBounds(geom, loaded_model);
    if (!local.valid) return true;
    const float xs[2] = {local.min_pt.x, local.max_pt.x};
    const float ys[2] = {local.min_pt.y, local.max_pt.y};
    const float zs[2] = {local.min_pt.z, local.max_pt.z};
    for (float x : xs) {
        for (float y : ys) {
            for (float z : zs) {
                const Vector3 p = Vector3Transform(Vector3{x, y, z}, world_mat);
                if (!isFiniteVec3(p)) return false;
            }
        }
    }
    return true;
}

struct ProspectiveOverrides {
    std::map<std::string, float> q_overrides;
    std::map<std::string, std::optional<urdf::Mimic>> mimic_overrides;
    const urdf::JointNode* edited_joint = nullptr;
    std::optional<urdf::Joint::Type> edited_type;
    std::optional<std::optional<urdf::Origin>> edited_origin;
    std::optional<std::optional<urdf::Axis>> edited_axis;
    const urdf::JointNode* reparented_joint = nullptr;
    const urdf::LinkNode* reparent_new_parent = nullptr;
    const urdf::LinkNode* added_parent = nullptr;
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

// Computes world bounds for one geometry placed at link_world * origin using shared local bounds.
// Returns false if any transformed corner overflows finite float range.
bool accumulateGeometryBounds(const urdf::Geometry& geom, const std::optional<urdf::Origin>& origin,
                              const Model* loaded_model, const Matrix& link_world,
                              BoundsInfo& out) {
    const urdf::LocalBounds local = urdf::computeGeometryLocalBounds(geom, loaded_model);
    if (!local.valid) {
        ++out.skipped_geometries;
        return true;
    }

    const Matrix local_mat = origin ? origin->toMatrix() : MatrixIdentity();
    const Matrix world_mat = MatrixMultiply(local_mat, link_world);
    if (!isFiniteMatrix(world_mat)) return false;
    const float xs[2] = {local.min_pt.x, local.max_pt.x};
    const float ys[2] = {local.min_pt.y, local.max_pt.y};
    const float zs[2] = {local.min_pt.z, local.max_pt.z};
    Vector3 g_min{};
    Vector3 g_max{};
    bool first = true;
    for (float x : xs) {
        for (float y : ys) {
            for (float z : zs) {
                const Vector3 p = Vector3Transform(Vector3{x, y, z}, world_mat);
                if (!isFiniteVec3(p)) return false;
                if (first) {
                    g_min = p;
                    g_max = p;
                    first = false;
                } else {
                    g_min.x = std::min(g_min.x, p.x);
                    g_min.y = std::min(g_min.y, p.y);
                    g_min.z = std::min(g_min.z, p.z);
                    g_max.x = std::max(g_max.x, p.x);
                    g_max.y = std::max(g_max.y, p.y);
                    g_max.z = std::max(g_max.z, p.z);
                }
            }
        }
    }
    if (!out.valid) {
        out.min_pt = g_min;
        out.max_pt = g_max;
        out.valid = true;
    } else {
        out.min_pt.x = std::min(out.min_pt.x, g_min.x);
        out.min_pt.y = std::min(out.min_pt.y, g_min.y);
        out.min_pt.z = std::min(out.min_pt.z, g_min.z);
        out.max_pt.x = std::max(out.max_pt.x, g_max.x);
        out.max_pt.y = std::max(out.max_pt.y, g_max.y);
        out.max_pt.z = std::max(out.max_pt.z, g_max.z);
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
        if (jn->joint.limit) {
            e.lower = jn->joint.limit->lower;
            e.upper = jn->joint.limit->upper;
        }
        entries.push_back(std::move(e));
    });
    return entries;
}

OpResult<PoseApplyResult> applyPose(urdf::Robot& robot, const std::map<std::string, float>& targets,
                                    bool reset_first, bool clamp_to_limits) {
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
            float target_q = 0.0F;
            if (jn->joint.isArticulated() && !jn->joint.isMimic()) {
                const editor::JointRange range = editor::jointMotionRange(jn->joint);
                target_q = std::clamp(0.0F, range.min, range.max);
            }
            candidate_q[jn->joint.name] = target_q;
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

    ProspectiveOverrides pose_ov;
    pose_ov.q_overrides = candidate_q;
    if (auto err = validateProspectiveKinematics(robot, pose_ov, "positions")) {
        return OpResult<PoseApplyResult>::Failure(err->code, err->message, err->field);
    }

    for (const auto& [name, val] : candidate_q) {
        auto it = joints_by_name.find(name);
        if (it != joints_by_name.end() && it->second->q != val) {
            it->second->q = val;
            changed = true;
        }
    }

    robot.forwardKinematics();
    robot.forEveryJoint([&](const urdf::JointNodePtr& jn) {
        if (jn->joint.isArticulated()) {
            result.effective[jn->joint.name] = jn->q;
        }
    });

    return OpResult<PoseApplyResult>::Success(std::move(result), changed);
}

OpResult<void> renameRobot(EditContext& ctx, const std::string& new_name) {
    if (!ctx.robot) return OpResult<void>::Failure("no_robot", "No robot is loaded.");
    if (new_name.empty()) {
        return OpResult<void>::Failure("invalid_argument", "Robot name cannot be empty.", "name");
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
    if (spec.joint_name.empty()) {
        return OpResult<AddJointResult>::Failure("invalid_argument", "Joint name cannot be empty.",
                                                 "joint_name");
    }
    if (spec.child_link.empty()) {
        return OpResult<AddJointResult>::Failure("invalid_argument",
                                                 "Child link name cannot be empty.", "child_link");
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

OpResult<urdf::SubtreeCloneResult> cloneSubtree(EditContext& ctx, const std::string& link_name) {
    if (!ctx.robot) {
        return OpResult<urdf::SubtreeCloneResult>::Failure("no_robot", "No robot is loaded.");
    }
    auto found = findLinkStrict(*ctx.robot, link_name);
    if (!found.value) {
        return OpResult<urdf::SubtreeCloneResult>::Failure(found.error.code, found.error.message,
                                                           "link");
    }
    auto cmd = std::make_shared<CloneSubtreeCommand>(*found.value, ctx.robot, ctx.shader);
    const CommandResult res = runCommand(ctx, cmd);
    if (!res.ok()) {
        return OpResult<urdf::SubtreeCloneResult>::Failure(res.code, res.message);
    }
    return OpResult<urdf::SubtreeCloneResult>::Success(cmd->cloneResult(), res.applied());
}

OpResult<urdf::SubtreeCloneResult> mirrorSubtree(EditContext& ctx, const std::string& link_name,
                                                 const urdf::MirrorOptions& options) {
    if (!ctx.robot) {
        return OpResult<urdf::SubtreeCloneResult>::Failure("no_robot", "No robot is loaded.");
    }
    auto found = findLinkStrict(*ctx.robot, link_name);
    if (!found.value) {
        return OpResult<urdf::SubtreeCloneResult>::Failure(found.error.code, found.error.message,
                                                           "link");
    }
    auto cmd = std::make_shared<MirrorSubtreeCommand>(*found.value, ctx.robot, ctx.shader, options);
    const CommandResult res = runCommand(ctx, cmd);
    if (!res.ok()) {
        return OpResult<urdf::SubtreeCloneResult>::Failure(res.code, res.message);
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
                if (const auto* n = op.name.getIfSet()) elem.name = *n;
                if (const auto* o = op.origin.getIfSet()) {
                    if (!isFiniteOrigin(*o)) {
                        return OpError{"invalid_argument", pfx + ".origin",
                                       elem_label + " origin must be finite."};
                    }
                    elem.origin = *o;
                }
                if constexpr (std::is_same_v<ElemT, urdf::Visual>) {
                    if (const auto* m = op.material_name.getIfSet()) elem.material_name = *m;
                }
                elem.geometry = op.geometry.value_or(urdf::Geometry{urdf::Box{}});
                if (auto err =
                        validateAndPrepareGeometry(elem.geometry, urdf_dir, pfx + ".geometry")) {
                    return err;
                }
                sim_vec.push_back(elem);
                if constexpr (std::is_same_v<ElemT, urdf::Visual>) {
                    steps.push_back(std::make_shared<CreateVisualCommand>(
                        link, ctx.robot, ctx.shader, std::move(elem)));
                } else {
                    steps.push_back(
                        std::make_shared<AddCollisionCommand>(link, ctx.robot, std::move(elem)));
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
    CommandPtr cmd =
        (steps.size() == 1) ? steps[0] : std::make_shared<CompoundCommand>(std::move(steps));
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
                                                  bool from_visual, size_t index, float mass,
                                                  bool apply) {
    if (!ctx.robot) {
        return OpResult<ComputeInertiaResult>::Failure("no_robot", "No robot is loaded.");
    }
    if (!isPositiveFinite(mass)) {
        return OpResult<ComputeInertiaResult>::Failure(
            "invalid_argument", "Mass must be a positive finite number.", "mass");
    }
    auto found = findLinkStrict(*ctx.robot, link_name);
    if (!found.value) {
        return OpResult<ComputeInertiaResult>::Failure(found.error.code, found.error.message,
                                                       "link");
    }
    const urdf::LinkNodePtr& link = *found.value;
    const urdf::Geometry* geom = nullptr;
    std::optional<urdf::Origin> geom_origin;
    const Model* loaded_model = nullptr;
    if (from_visual) {
        if (index >= link->link.visual.size()) {
            return OpResult<ComputeInertiaResult>::Failure(
                "out_of_range", fmt::format("Visual index {} is out of range.", index), "index");
        }
        geom = &link->link.visual[index].geometry;
        geom_origin = link->link.visual[index].origin;
        loaded_model = link->visualModel(index);
    } else {
        if (index >= link->link.collision.size()) {
            return OpResult<ComputeInertiaResult>::Failure(
                "out_of_range", fmt::format("Collision index {} is out of range.", index), "index");
        }
        geom = &link->link.collision[index].geometry;
        geom_origin = link->link.collision[index].origin;
        loaded_model = link->collisionModel(index);
    }

    const urdf::ComputedInertial computed =
        urdf::computeGeometryInertial(mass, *geom, geom_origin, loaded_model);
    if (!computed.valid) {
        return OpResult<ComputeInertiaResult>::Failure(
            "invalid_geometry",
            "Could not compute valid inertia (geometry is missing, unreadable, or not a closed "
            "solid).");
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

    return OpResult<ComputeInertiaResult>::Success(ComputeInertiaResult{computed, mass, apply},
                                                   changed);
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
    if (material.name.empty()) {
        return OpResult<void>::Failure("invalid_argument", "Material name cannot be empty.",
                                       "name");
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

}  // namespace ops
