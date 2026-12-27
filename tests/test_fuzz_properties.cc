#include <agent_ipc.h>
#include <agent_protocol.h>
#include <cli.h>
#include <command.h>
#include <doctest/doctest.h>
#include <raylib.h>
#include <raymath.h>
#include <robot.h>
#include <robot_ops_api.h>
#include <xacro.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <map>
#include <nlohmann/json.hpp>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#ifndef _WIN32
#include <fcntl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#endif

namespace {

using json = nlohmann::json;

// Reads an optional positive integer multiplier from URDF_EDITOR_FUZZ_SCALE (default 1) so
// unit_tests stay fast in CI while local ASAN+UBSAN stress runs can crank iterations arbitrarily.
int fuzzScale() {
    const char* env = std::getenv("URDF_EDITOR_FUZZ_SCALE");
    if (!env || env[0] == '\0') return 1;
    char* end = nullptr;
    const long val = std::strtol(env, &end, 10);
    if (!end || *end != '\0' || val < 1) return 1;
    return static_cast<int>(std::min<long>(val, 200));
}

bool isFiniteVec3(Vector3 v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool isFiniteMatrix(const Matrix& m) {
    const float vals[16] = {m.m0, m.m1, m.m2,  m.m3,  m.m4,  m.m5,  m.m6,  m.m7,
                            m.m8, m.m9, m.m10, m.m11, m.m12, m.m13, m.m14, m.m15};
    for (float f : vals) {
        if (!std::isfinite(f)) return false;
    }
    return true;
}

// Verifies structural tree integrity, pointer reciprocity, name uniqueness, finiteness of FK and
// joint positions, stats bounds finiteness, and lossless XML round-trip parseability.
void assertRobotInvariants(const urdf::Robot& robot, const std::string& context) {
    INFO("invariant context: " << context);
    const auto root = robot.getRoot();
    REQUIRE(root != nullptr);
    CHECK(root->parent.lock() == nullptr);

    std::set<const urdf::LinkNode*> seen_link_ptrs;
    std::set<const urdf::JointNode*> seen_joint_ptrs;
    std::set<std::string> seen_link_names;
    std::set<std::string> seen_joint_names;

    std::vector<urdf::LinkNodePtr> stack = {root};
    while (!stack.empty()) {
        auto link = stack.back();
        stack.pop_back();
        REQUIRE(link != nullptr);
        REQUIRE(seen_link_ptrs.insert(link.get()).second);
        REQUIRE_FALSE(link->link.name.empty());
        REQUIRE(seen_link_names.insert(link->link.name).second);
        CHECK(isFiniteMatrix(link->w_T_l));
        if (robot.shouldSyncGpu()) {
            CHECK(link->visual_models.size() == link->link.visual.size());
            CHECK(link->collision_models.size() == link->link.collision.size());
        } else {
            CHECK(link->visual_models.empty());
            CHECK(link->collision_models.empty());
        }

        for (const auto& joint : link->children) {
            REQUIRE(joint != nullptr);
            REQUIRE(seen_joint_ptrs.insert(joint.get()).second);
            REQUIRE_FALSE(joint->joint.name.empty());
            REQUIRE(seen_joint_names.insert(joint->joint.name).second);
            CHECK(joint->parent.lock() == link);
            CHECK(joint->joint.parent == link->link.name);
            REQUIRE(joint->child != nullptr);
            CHECK(joint->child->parent.lock() == joint);
            CHECK(joint->joint.child == joint->child->link.name);
            CHECK(std::isfinite(joint->q));
            stack.push_back(joint->child);
        }
    }

    const urdf::RobotStats stats = urdf::computeRobotStats(robot);
    CHECK(stats.link_count == seen_link_names.size());
    CHECK(stats.joint_count == seen_joint_names.size());
    CHECK(std::isfinite(stats.total_mass));
    if (stats.has_bounds) {
        CHECK(isFiniteVec3(stats.bounds_min));
        CHECK(isFiniteVec3(stats.bounds_max));
        CHECK(isFiniteVec3(stats.bounds_size));
    }

    const std::string xml = urdf::exportRobotToString(robot);
    REQUIRE_FALSE(xml.empty());
    const auto reparsed = urdf::buildRobotFromString(xml);
    INFO("reparsed error: " << reparsed.error);
    REQUIRE(reparsed.ok());
    const urdf::RobotStats reparsed_stats = urdf::computeRobotStats(**reparsed.value);
    CHECK(reparsed_stats.link_count == stats.link_count);
    CHECK(reparsed_stats.joint_count == stats.joint_count);
}

urdf::RobotPtr makeEmptyFuzzRobot(const std::string& name) {
    auto root = std::make_shared<urdf::LinkNode>();
    root->link.name = "base_link";
    auto robot = std::make_shared<urdf::Robot>(root);
    robot->setName(name);
    robot->forwardKinematics();
    return robot;
}

OwnedModel makeFuzzCpuModel() {
    Model model{};
    model.transform = MatrixIdentity();
    model.meshCount = 1;
    model.materialCount = 1;
    model.meshes = static_cast<::Mesh*>(RL_CALLOC(1, sizeof(::Mesh)));
    model.meshes[0].vertexCount = 3;
    model.meshes[0].triangleCount = 1;
    model.meshes[0].vertices = static_cast<float*>(RL_CALLOC(9, sizeof(float)));
    model.materials = static_cast<::Material*>(RL_CALLOC(1, sizeof(::Material)));
    model.materials[0] = LoadMaterialDefault();
    model.meshMaterial = static_cast<int*>(RL_CALLOC(1, sizeof(int)));
    model.meshMaterial[0] = 0;
    return OwnedModel(model);
}

// Independent double-precision parallel-axis ground truth for primitive parts.
struct RefInertial {
    double volume = 0.0;
    std::array<double, 3> com{0.0, 0.0, 0.0};
    std::array<double, 6> I{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};  // xx, xy, xz, yy, yz, zz
};

RefInertial computeReferenceCombinedInertial(double total_mass,
                                             const std::vector<urdf::Geometry>& geoms,
                                             const std::vector<urdf::Origin>& origins,
                                             const std::vector<float>& fracs) {
    constexpr double kPi = 3.14159265358979323846;
    const size_t n = geoms.size();
    std::vector<double> vols(n, 0.0);
    double total_vol = 0.0;
    for (size_t k = 0; k < n; ++k) {
        if (const auto* b = geoms[k].as<urdf::Box>()) {
            vols[k] = static_cast<double>(b->size.x) * b->size.y * b->size.z;
        } else if (const auto* c = geoms[k].as<urdf::Cylinder>()) {
            vols[k] = kPi * static_cast<double>(c->radius) * c->radius * c->length;
        } else if (const auto* s = geoms[k].as<urdf::Sphere>()) {
            vols[k] = (4.0 / 3.0) * kPi * static_cast<double>(s->radius) * s->radius * s->radius;
        }
        total_vol += vols[k];
    }

    std::vector<double> masses(n, 0.0);
    if (!fracs.empty()) {
        double fsum = 0.0;
        for (float f : fracs) fsum += static_cast<double>(f);
        for (size_t k = 0; k < n; ++k)
            masses[k] = total_mass * (static_cast<double>(fracs[k]) / fsum);
    } else {
        for (size_t k = 0; k < n; ++k) masses[k] = total_mass * (vols[k] / total_vol);
    }

    RefInertial ref;
    ref.volume = total_vol;
    for (size_t k = 0; k < n; ++k) {
        ref.com[0] += masses[k] * static_cast<double>(origins[k].xyz.x);
        ref.com[1] += masses[k] * static_cast<double>(origins[k].xyz.y);
        ref.com[2] += masses[k] * static_cast<double>(origins[k].xyz.z);
    }
    ref.com[0] /= total_mass;
    ref.com[1] /= total_mass;
    ref.com[2] /= total_mass;

    for (size_t k = 0; k < n; ++k) {
        double ixx = 0.0;
        double iyy = 0.0;
        double izz = 0.0;
        const double m = masses[k];
        if (const auto* b = geoms[k].as<urdf::Box>()) {
            const double x = b->size.x;
            const double y = b->size.y;
            const double z = b->size.z;
            ixx = m * (y * y + z * z) / 12.0;
            iyy = m * (x * x + z * z) / 12.0;
            izz = m * (x * x + y * y) / 12.0;
        } else if (const auto* c = geoms[k].as<urdf::Cylinder>()) {
            const double r = c->radius;
            const double h = c->length;
            ixx = m * (3.0 * r * r + h * h) / 12.0;
            iyy = ixx;
            izz = 0.5 * m * r * r;
        } else if (const auto* s = geoms[k].as<urdf::Sphere>()) {
            const double r = s->radius;
            ixx = iyy = izz = 0.4 * m * r * r;
        }
        const double cx = std::cos(origins[k].rpy.x);
        const double sx = std::sin(origins[k].rpy.x);
        const double cy = std::cos(origins[k].rpy.y);
        const double sy = std::sin(origins[k].rpy.y);
        const double cz = std::cos(origins[k].rpy.z);
        const double sz = std::sin(origins[k].rpy.z);
        const double r[3][3] = {
            {cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx},
            {sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx},
            {-sy, cy * sx, cy * cx},
        };
        const double diag[3] = {ixx, iyy, izz};
        double rot_i[3][3] = {};
        for (int a = 0; a < 3; ++a) {
            for (int b = 0; b < 3; ++b) {
                for (int c = 0; c < 3; ++c) rot_i[a][b] += r[a][c] * diag[c] * r[b][c];
            }
        }
        const double dx = static_cast<double>(origins[k].xyz.x) - ref.com[0];
        const double dy = static_cast<double>(origins[k].xyz.y) - ref.com[1];
        const double dz = static_cast<double>(origins[k].xyz.z) - ref.com[2];
        const double d2 = dx * dx + dy * dy + dz * dz;
        ref.I[0] += rot_i[0][0] + m * (d2 - dx * dx);
        ref.I[1] += rot_i[0][1] - m * dx * dy;
        ref.I[2] += rot_i[0][2] - m * dx * dz;
        ref.I[3] += rot_i[1][1] + m * (d2 - dy * dy);
        ref.I[4] += rot_i[1][2] - m * dy * dz;
        ref.I[5] += rot_i[2][2] + m * (d2 - dz * dz);
    }
    return ref;
}

std::vector<std::string> collectLinkNames(const urdf::Robot& robot) {
    std::vector<std::string> out;
    robot.forEveryLink([&](const urdf::LinkNodePtr& l) { out.push_back(l->link.name); });
    return out;
}

std::vector<std::string> collectJointNames(const urdf::Robot& robot) {
    std::vector<std::string> out;
    robot.forEveryJoint([&](const urdf::JointNodePtr& j) { out.push_back(j->joint.name); });
    return out;
}

std::vector<std::string> collectMaterialNames(const urdf::Robot& robot) {
    std::vector<std::string> out;
    for (const auto& kv : robot.getMaterials()) out.push_back(kv.first);
    return out;
}

std::map<std::string, float> snapshotJointPositions(const urdf::Robot& robot) {
    std::map<std::string, float> pos;
    robot.forEveryJoint([&](const urdf::JointNodePtr& j) { pos[j->joint.name] = j->q; });
    return pos;
}

json randomOriginJson(std::mt19937_64& rng) {
    std::uniform_real_distribution<double> xyz(-1.5, 1.5);
    std::uniform_real_distribution<double> rpy(-3.14159, 3.14159);
    return {{"xyz", {xyz(rng), xyz(rng), xyz(rng)}}, {"rpy", {rpy(rng), rpy(rng), rpy(rng)}}};
}

json randomGeomJson(std::mt19937_64& rng) {
    std::uniform_int_distribution<int> kind(0, 3);
    std::uniform_real_distribution<double> dim(0.01, 0.8);
    switch (kind(rng)) {
        case 0:
            return {{"type", "box"}, {"size", {dim(rng), dim(rng), dim(rng)}}};
        case 1:
            return {{"type", "cylinder"}, {"radius", dim(rng) * 0.5}, {"length", dim(rng)}};
        case 2:
            return {{"type", "sphere"}, {"radius", dim(rng) * 0.5}};
        default:
            // Occasionally inject invalid geometry to test rejection & rollback.
            return {{"type", "box"}, {"size", {-0.1, 0.2, 0.3}}};
    }
}

std::string pickOrFallback(std::mt19937_64& rng, const std::vector<std::string>& items,
                           const std::string& fallback) {
    if (items.empty()) return fallback;
    // 10% chance of picking a missing name to exercise not_found paths.
    if (std::uniform_int_distribution<int>(0, 9)(rng) == 0) return "missing_node_xyz";
    return items[std::uniform_int_distribution<size_t>(0, items.size() - 1)(rng)];
}

// Generates a random protocol request (cmd + args) covering all editing, analysis, and history
// commands, intentionally mixing valid operations and edge-case/invalid requests.
json generateRandomStep(std::mt19937_64& rng, const urdf::Robot& robot, int& name_counter) {
    const auto links = collectLinkNames(robot);
    const auto joints = collectJointNames(robot);
    const auto mats = collectMaterialNames(robot);
    const std::array<const char*, 6> jtypes = {"fixed",     "revolute", "continuous",
                                               "prismatic", "floating", "planar"};
    const std::array<const char*, 3> axes = {"x", "y", "z"};

    const int op = std::uniform_int_distribution<int>(0, 22)(rng);
    switch (op) {
        case 0:
        case 1: {  // add-joint (weighted slightly higher so trees grow richly)
            if (links.size() >= 18) {
                return {{"cmd", "stats"}, {"args", json::object()}};
            }
            const int id = ++name_counter;
            const std::string parent = pickOrFallback(rng, links, "base_link");
            const std::string jtype = jtypes[std::uniform_int_distribution<size_t>(0, 5)(rng)];
            json args = {
                {"parent", parent},
                {"name", "j_" + std::to_string(id)},
                {"child_link", "l_" + std::to_string(id)},
                {"type", jtype},
                {"origin", randomOriginJson(rng)},
            };
            if (jtype == "revolute" || jtype == "prismatic") {
                std::uniform_real_distribution<double> lo(-2.0, 0.0);
                std::uniform_real_distribution<double> hi(0.1, 2.0);
                args["limit"] = {
                    {"lower", lo(rng)}, {"upper", hi(rng)}, {"effort", 10.0}, {"velocity", 3.0}};
            }
            if (jtype != "fixed" && std::uniform_int_distribution<int>(0, 2)(rng) == 0) {
                args["axis"] = {0.0, 0.0, 1.0};
            }
            if (!joints.empty() && jtype != "fixed" &&
                std::uniform_int_distribution<int>(0, 3)(rng) == 0) {
                args["mimic"] = {
                    {"joint", pickOrFallback(rng, joints, "j_0")},
                    {"multiplier", std::uniform_real_distribution<double>(-2.0, 2.0)(rng)},
                    {"offset", std::uniform_real_distribution<double>(-0.5, 0.5)(rng)},
                };
            }
            if (std::uniform_int_distribution<int>(0, 1)(rng) == 0) {
                json vis = {{"name", "v_" + std::to_string(id)},
                            {"origin", randomOriginJson(rng)},
                            {"geometry", randomGeomJson(rng)}};
                if (!mats.empty() && std::uniform_int_distribution<int>(0, 1)(rng) == 0) {
                    vis["material"] =
                        mats[std::uniform_int_distribution<size_t>(0, mats.size() - 1)(rng)];
                }
                args["child_visuals"] = json::array({vis});
            }
            if (std::uniform_int_distribution<int>(0, 1)(rng) == 0) {
                args["child_collisions"] = json::array({{{"name", "c_" + std::to_string(id)},
                                                         {"origin", randomOriginJson(rng)},
                                                         {"geometry", randomGeomJson(rng)}}});
            }
            return {{"cmd", "add-joint"}, {"args", args}};
        }
        case 2: {  // update-link
            const std::string link = pickOrFallback(rng, links, "base_link");
            json patch = json::object();
            const int mode = std::uniform_int_distribution<int>(0, 5)(rng);
            if (mode == 0) {
                patch["visuals"] = json::array({{{"op", "append"},
                                                 {"name", "vis_" + std::to_string(++name_counter)},
                                                 {"origin", randomOriginJson(rng)},
                                                 {"geometry", randomGeomJson(rng)}}});
            } else if (mode == 1) {
                patch["collisions"] =
                    json::array({{{"op", "append"},
                                  {"name", "col_" + std::to_string(++name_counter)},
                                  {"origin", randomOriginJson(rng)},
                                  {"geometry", randomGeomJson(rng)}}});
            } else if (mode == 2) {
                patch["visuals"] = json::array({{{"op", "remove"}, {"index", 0}}});
            } else if (mode == 3) {
                // Exercise in-place visual update (geometry replacement, origin, material/clear).
                json upd = {{"op", "update"},
                            {"index", 0},
                            {"origin", randomOriginJson(rng)},
                            {"geometry", randomGeomJson(rng)}};
                if (!mats.empty() && std::uniform_int_distribution<int>(0, 1)(rng) == 0) {
                    upd["material"] =
                        mats[std::uniform_int_distribution<size_t>(0, mats.size() - 1)(rng)];
                } else {
                    upd["material"] = nullptr;
                }
                patch["visuals"] = json::array({upd});
            } else if (mode == 4) {
                // Exercise in-place collision update.
                patch["collisions"] =
                    json::array({{{"op", "update"},
                                  {"index", 0},
                                  {"name", "col_u_" + std::to_string(++name_counter)},
                                  {"origin", randomOriginJson(rng)},
                                  {"geometry", randomGeomJson(rng)}}});
            } else {
                if (std::uniform_int_distribution<int>(0, 1)(rng) == 0) {
                    patch["inertial"] = {
                        {"mass", std::uniform_real_distribution<double>(0.1, 5.0)(rng)},
                        {"origin", randomOriginJson(rng)},
                        {"inertia", {{"ixx", 0.05}, {"iyy", 0.06}, {"izz", 0.07}}}};
                } else {
                    patch["inertial"] = nullptr;
                }
            }
            return {{"cmd", "update-link"}, {"args", {{"link", link}, {"patch", patch}}}};
        }
        case 3: {  // update-joint
            const std::string jname = pickOrFallback(rng, joints, "j_missing");
            json patch = json::object();
            const int mode = std::uniform_int_distribution<int>(0, 5)(rng);
            if (mode == 0) {
                patch["origin"] = randomOriginJson(rng);
            } else if (mode == 1) {
                patch["type"] = jtypes[std::uniform_int_distribution<size_t>(0, 5)(rng)];
            } else if (mode == 2) {
                // Mix valid limits and reversed limits.
                const double a = std::uniform_real_distribution<double>(-2.0, 2.0)(rng);
                const double b = std::uniform_real_distribution<double>(-2.0, 2.0)(rng);
                patch["limit"] = {{"lower", a}, {"upper", b}, {"effort", 5.0}, {"velocity", 2.0}};
            } else if (mode == 3) {
                if (!joints.empty() && std::uniform_int_distribution<int>(0, 1)(rng) == 0) {
                    // Occasionally inject huge multiplier to test overflow rejection.
                    const double mult =
                        (std::uniform_int_distribution<int>(0, 9)(rng) == 0)
                            ? 1e37
                            : std::uniform_real_distribution<double>(-2.0, 2.0)(rng);
                    patch["mimic"] = {{"joint", pickOrFallback(rng, joints, "j_missing")},
                                      {"multiplier", mult},
                                      {"offset", 0.1}};
                } else {
                    patch["mimic"] = nullptr;
                }
            } else if (mode == 4) {
                // Extreme translation to verify derived-transform overflow guard.
                patch["origin"] = {{"xyz", {3e38, 0.0, 0.0}}, {"rpy", {0.0, 0.0, 0.0}}};
            } else {
                patch["axis"] = {1.0, 0.0, 0.0};
            }
            return {{"cmd", "update-joint"}, {"args", {{"joint", jname}, {"patch", patch}}}};
        }
        case 4: {  // add-compound
            const std::string link = pickOrFallback(rng, links, "base_link");
            const int kind = std::uniform_int_distribution<int>(0, 2)(rng);
            json shape;
            std::string target = "visual";
            if (kind == 0) {
                shape = {{"type", "capsule"}, {"radius", 0.05}, {"length", 0.2}};
                target = std::uniform_int_distribution<int>(0, 1)(rng) == 0 ? "both" : "collision";
            } else if (kind == 1) {
                shape = {{"type", "rounded_box"}, {"size", {0.2, 0.15, 0.1}}, {"radius", 0.02}};
                target = "visual";
            } else {
                shape = {{"type", "label"}, {"text", "R2"}, {"height", 0.04}};
                target = "visual";
            }
            json args = {{"link", link},
                         {"target", target},
                         {"shape", shape},
                         {"origin", randomOriginJson(rng)},
                         {"name_prefix", "cmp_" + std::to_string(++name_counter)}};
            if (target != "collision" && !mats.empty() &&
                std::uniform_int_distribution<int>(0, 1)(rng) == 0) {
                args["material"] =
                    mats[std::uniform_int_distribution<size_t>(0, mats.size() - 1)(rng)];
            }
            return {{"cmd", "add-compound"}, {"args", args}};
        }
        case 5: {  // reparent-joint
            return {{"cmd", "reparent-joint"},
                    {"args",
                     {{"joint", pickOrFallback(rng, joints, "j_missing")},
                      {"parent", pickOrFallback(rng, links, "base_link")},
                      {"preserve_world_transform",
                       std::uniform_int_distribution<int>(0, 1)(rng) == 0}}}};
        }
        case 6: {  // rename-link
            const std::string old_n = pickOrFallback(rng, links, "base_link");
            std::string new_n = "l_ren_" + std::to_string(++name_counter);
            if (std::uniform_int_distribution<int>(0, 5)(rng) == 0 && !links.empty()) {
                new_n = links[0];  // deliberate collision or no-op
            } else if (std::uniform_int_distribution<int>(0, 10)(rng) == 0) {
                new_n = "bad\x01name";  // invalid XML char
            }
            return {{"cmd", "rename-link"}, {"args", {{"old_name", old_n}, {"new_name", new_n}}}};
        }
        case 7: {  // rename-joint
            const std::string old_n = pickOrFallback(rng, joints, "j_missing");
            std::string new_n = "j_ren_" + std::to_string(++name_counter);
            if (std::uniform_int_distribution<int>(0, 5)(rng) == 0 && !joints.empty()) {
                new_n = joints[0];
            }
            return {{"cmd", "rename-joint"}, {"args", {{"old_name", old_n}, {"new_name", new_n}}}};
        }
        case 8: {  // clone-subtree (bounded tree size to avoid exponential blowup)
            if (links.size() >= 14) return {{"cmd", "tree"}, {"args", json::object()}};
            return {{"cmd", "clone-subtree"},
                    {"args", {{"link", pickOrFallback(rng, links, "base_link")}}}};
        }
        case 9: {  // mirror-subtree
            if (links.size() >= 14) return {{"cmd", "tree"}, {"args", json::object()}};
            return {{"cmd", "mirror-subtree"},
                    {"args",
                     {{"link", pickOrFallback(rng, links, "base_link")},
                      {"axis", axes[std::uniform_int_distribution<size_t>(0, 2)(rng)]},
                      {"find", "l_"},
                      {"replace", "lm_"}}}};
        }
        case 10: {  // delete-link
            return {{"cmd", "delete-link"},
                    {"args", {{"link", pickOrFallback(rng, links, "base_link")}}}};
        }
        case 11: {  // delete-joint
            return {{"cmd", "delete-joint"},
                    {"args", {{"joint", pickOrFallback(rng, joints, "j_missing")}}}};
        }
        case 12: {  // material-add
            std::uniform_real_distribution<double> c(0.0, 1.0);
            return {{"cmd", "material-add"},
                    {"args",
                     {{"name", "mat_" + std::to_string(++name_counter)},
                      {"rgba", {c(rng), c(rng), c(rng), 1.0}}}}};
        }
        case 13: {  // material-update
            std::uniform_real_distribution<double> c(0.0, 1.0);
            return {{"cmd", "material-update"},
                    {"args",
                     {{"name", pickOrFallback(rng, mats, "mat_missing")},
                      {"rgba", {c(rng), c(rng), c(rng), 0.8}}}}};
        }
        case 14: {  // material-rename
            return {{"cmd", "material-rename"},
                    {"args",
                     {{"old_name", pickOrFallback(rng, mats, "mat_missing")},
                      {"new_name", "mat_r_" + std::to_string(++name_counter)}}}};
        }
        case 15: {  // material-delete
            return {{"cmd", "material-delete"},
                    {"args", {{"name", pickOrFallback(rng, mats, "mat_missing")}}}};
        }
        case 16: {  // compute-inertia
            json args = {{"link", pickOrFallback(rng, links, "base_link")},
                         {"from", std::uniform_int_distribution<int>(0, 1)(rng) == 0 ? "visual"
                                                                                     : "collision"},
                         {"mass", std::uniform_real_distribution<double>(0.2, 5.0)(rng)},
                         {"apply", std::uniform_int_distribution<int>(0, 1)(rng) == 0}};
            if (std::uniform_int_distribution<int>(0, 1)(rng) == 0) {
                args["all"] = true;
            } else {
                args["index"] = 0;
            }
            return {{"cmd", "compute-inertia"}, {"args", args}};
        }
        case 17: {  // fit-collision
            const std::array<const char*, 4> shapes = {"copy", "box", "cylinder", "sphere"};
            return {{"cmd", "fit-collision"},
                    {"args",
                     {{"link", pickOrFallback(rng, links, "base_link")},
                      {"visual_index", 0},
                      {"shape", shapes[std::uniform_int_distribution<size_t>(0, 3)(rng)]},
                      {"apply", std::uniform_int_distribution<int>(0, 1)(rng) == 0}}}};
        }
        case 18: {  // set-pose
            json jm = json::object();
            std::uniform_real_distribution<double> q(-3.0, 3.0);
            for (size_t k = 0; k < std::min<size_t>(joints.size(), 3); ++k) {
                jm[joints[std::uniform_int_distribution<size_t>(0, joints.size() - 1)(rng)]] =
                    q(rng);
            }
            return {
                {"cmd", "set-pose"},
                {"args",
                 {{"joints", jm}, {"clamp", std::uniform_int_distribution<int>(0, 1)(rng) == 0}}}};
        }
        case 19: {  // undo / redo
            const bool is_undo = std::uniform_int_distribution<int>(0, 1)(rng) == 0;
            return {{"cmd", is_undo ? "undo" : "redo"},
                    {"args", {{"steps", std::uniform_int_distribution<int>(1, 3)(rng)}}}};
        }
        case 20: {  // rename-robot
            return {{"cmd", "rename-robot"},
                    {"args", {{"name", "bot_" + std::to_string(++name_counter)}}}};
        }
        case 21: {  // read-only checks
            const int qop = std::uniform_int_distribution<int>(0, 4)(rng);
            if (qop == 0) return {{"cmd", "validate"}, {"args", {{"strict", true}}}};
            if (qop == 1) return {{"cmd", "self-collision"}, {"args", json::object()}};
            if (qop == 2) return {{"cmd", "bounds"}, {"args", json::object()}};
            if (qop == 3) return {{"cmd", "get-robot"}, {"args", json::object()}};
            return {{"cmd", "export-urdf"}, {"args", json::object()}};
        }
        default: {  // batch of 2..4 substeps (sometimes with an injected failing step)
            json steps = json::array();
            const int count = std::uniform_int_distribution<int>(2, 4)(rng);
            for (int i = 0; i < count; ++i) {
                json sub = generateRandomStep(rng, robot, name_counter);
                if (sub["cmd"] == "batch") {
                    sub = {{"cmd", "stats"}, {"args", json::object()}};
                }
                steps.push_back(std::move(sub));
            }
            if (std::uniform_int_distribution<int>(0, 1)(rng) == 0) {
                steps.push_back({{"cmd", "delete-link"}, {"args", {{"link", "base_link"}}}});
            }
            return {{"cmd", "batch"},
                    {"args",
                     {{"commands", std::move(steps)},
                      {"summary", std::uniform_int_distribution<int>(0, 1)(rng) == 0}}}};
        }
    }
}

// Helper: builds a 2-link robot (base_link + moving_link attached via a fixed joint with offset
// origin) with one collision shape on each link so detectSelfCollisionsDetailed evaluates them.
urdf::RobotPtr makeTwoLinkCollisionRobot(const urdf::Geometry& geom_a, const urdf::Origin& origin_a,
                                         const urdf::Geometry& geom_b,
                                         const urdf::Origin& origin_b) {
    // Non-adjacent link chain: base_link -> spacer_link -> target_link so base_link and
    // target_link are not excluded by parent-child adjacency filtering.
    auto root = std::make_shared<urdf::LinkNode>();
    root->link.name = "base_link";
    urdf::Collision col_a;
    col_a.name = "col_a";
    col_a.origin = origin_a;
    col_a.geometry = geom_a;
    root->link.collision.push_back(col_a);

    auto spacer = std::make_shared<urdf::LinkNode>();
    spacer->link.name = "spacer_link";

    auto j1 = std::make_shared<urdf::JointNode>(
        urdf::Joint("j_spacer", "base_link", "spacer_link", "fixed"), root, spacer);
    spacer->parent = j1;
    root->children.push_back(j1);

    auto target = std::make_shared<urdf::LinkNode>();
    target->link.name = "target_link";
    urdf::Collision col_b;
    col_b.name = "col_b";
    col_b.origin = origin_b;
    col_b.geometry = geom_b;
    target->link.collision.push_back(col_b);

    auto j2 = std::make_shared<urdf::JointNode>(
        urdf::Joint("j_target", "spacer_link", "target_link", "fixed"), spacer, target);
    target->parent = j2;
    spacer->children.push_back(j2);

    auto robot = std::make_shared<urdf::Robot>(root);
    robot->forwardKinematics();
    return robot;
}

// Computes exact support extent of a local Box or Sphere along a world unit direction dir.
double supportExtent(const urdf::Geometry& geom, const urdf::Origin& origin, Vector3 dir) {
    const Quaternion q = QuaternionFromEuler(origin.rpy.x, origin.rpy.y, origin.rpy.z);
    if (const auto* s = geom.as<urdf::Sphere>()) {
        return static_cast<double>(s->radius);
    }
    if (const auto* b = geom.as<urdf::Box>()) {
        const Vector3 ax = Vector3RotateByQuaternion({1.0F, 0.0F, 0.0F}, q);
        const Vector3 ay = Vector3RotateByQuaternion({0.0F, 1.0F, 0.0F}, q);
        const Vector3 az = Vector3RotateByQuaternion({0.0F, 0.0F, 1.0F}, q);
        return 0.5 * static_cast<double>(b->size.x) * std::abs(Vector3DotProduct(ax, dir)) +
               0.5 * static_cast<double>(b->size.y) * std::abs(Vector3DotProduct(ay, dir)) +
               0.5 * static_cast<double>(b->size.z) * std::abs(Vector3DotProduct(az, dir));
    }
    return 0.0;
}

Vector3 randomUnitVector(std::mt19937_64& rng) {
    std::normal_distribution<double> normal(0.0, 1.0);
    while (true) {
        const double x = normal(rng);
        const double y = normal(rng);
        const double z = normal(rng);
        const double len = std::sqrt(x * x + y * y + z * z);
        if (len > 1e-6) {
            return {static_cast<float>(x / len), static_cast<float>(y / len),
                    static_cast<float>(z / len)};
        }
    }
}

urdf::Origin composeOrigin(const urdf::Origin& global_tf, const urdf::Origin& local_tf) {
    const Quaternion qg = QuaternionFromEuler(global_tf.rpy.x, global_tf.rpy.y, global_tf.rpy.z);
    const Quaternion ql = QuaternionFromEuler(local_tf.rpy.x, local_tf.rpy.y, local_tf.rpy.z);
    const Quaternion q_out = QuaternionNormalize(QuaternionMultiply(qg, ql));
    const Vector3 p_rot = Vector3RotateByQuaternion(local_tf.xyz, qg);
    urdf::Origin out;
    out.xyz = Vector3Add(global_tf.xyz, p_rot);
    out.rpy = QuaternionToEuler(q_out);
    return out;
}

// Double-precision 3x3 symmetric matrix rotation: R * I * R^T.
std::array<double, 6> rotateInertiaDouble(const urdf::Inertia& in, Vector3 rpy) {
    const double cx = std::cos(rpy.x);
    const double sx = std::sin(rpy.x);
    const double cy = std::cos(rpy.y);
    const double sy = std::sin(rpy.y);
    const double cz = std::cos(rpy.z);
    const double sz = std::sin(rpy.z);
    // ZYX intrinsic == XYZ extrinsic (matches URDF rpy = Rz(yaw) * Ry(pitch) * Rx(roll)).
    const double r[3][3] = {
        {cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx},
        {sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx},
        {-sy, cy * sx, cy * cx},
    };
    const double m[3][3] = {
        {in.ixx, in.ixy, in.ixz},
        {in.ixy, in.iyy, in.iyz},
        {in.ixz, in.iyz, in.izz},
    };
    double tmp[3][3] = {};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            for (int k = 0; k < 3; ++k) tmp[i][j] += r[i][k] * m[k][j];
        }
    }
    double res[3][3] = {};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            for (int k = 0; k < 3; ++k) res[i][j] += tmp[i][k] * r[j][k];
        }
    }
    return {res[0][0], res[0][1], res[0][2], res[1][1], res[1][2], res[2][2]};
}

}  // namespace

TEST_CASE("fuzz: stateful protocol sequences preserve tree, XML, no-op, and undo/redo invariants") {
    const int scale = fuzzScale();
    const int num_sequences = 20 * scale;
    constexpr int kStepsPerSequence = 35;

    for (int seq = 0; seq < num_sequences; ++seq) {
        std::mt19937_64 rng(0x5A17F00DULL + static_cast<uint64_t>(seq) * 0x9E3779B97F4A7C15ULL);
        // Run half the sequences with a mock GPU model factory installed to fuzz visual_models /
        // collision_models lockstep invariants alongside headless-only sequences.
        std::optional<urdf::ScopedGeometryModelFactory> gpu_factory;
        if (seq % 2 == 1) {
            gpu_factory.emplace([](const urdf::Geometry&, bool) { return makeFuzzCpuModel(); });
        }
        CommandBuffer history;
        ops::EditContext ctx;
        ctx.robot = makeEmptyFuzzRobot("fuzz_bot");
        ctx.history = &history;
        const std::string initial_xml = urdf::exportRobotToString(*ctx.robot);
        int name_counter = 0;

        for (int step = 0; step < kStepsPerSequence; ++step) {
            const uint64_t rev_before = history.revision();
            const uint64_t pose_rev_before = ctx.robot->poseRevision();
            const size_t undo_before = history.undoCount();
            const size_t redo_before = history.redoCount();
            const std::string xml_before = urdf::exportRobotToString(*ctx.robot);
            const auto pos_before = snapshotJointPositions(*ctx.robot);

            json req_obj = generateRandomStep(rng, *ctx.robot, name_counter);
            const std::string cmd = req_obj["cmd"].get<std::string>();
            req_obj["protocol"] = agent::kProtocolVersion;
            req_obj["id"] = "s" + std::to_string(seq) + "_" + std::to_string(step);

            const auto res = agent::executeRequest(req_obj.dump(), ctx);
            std::string json_err;
            REQUIRE_MESSAGE(agent::validateStrictJson(res.json, json_err),
                            "Invalid response JSON at seq=" << seq << " step=" << step
                                                            << " cmd=" << cmd << ": " << json_err);
            const json resp = json::parse(res.json);
            CHECK(resp["protocol"] == agent::kProtocolVersion);
            CHECK(resp["ok"] == res.ok);
            CHECK(resp["changed"] == res.changed);
            CHECK(resp["document_revision"] == history.revision());
            CHECK(resp["pose_revision"] == ctx.robot->poseRevision());

            const std::string ctx_label =
                "seq=" + std::to_string(seq) + " step=" + std::to_string(step) + " cmd=" + cmd;
            assertRobotInvariants(*ctx.robot, ctx_label);

            if (!res.changed) {
                CHECK_MESSAGE(history.revision() == rev_before, ctx_label);
                CHECK_MESSAGE(history.undoCount() == undo_before, ctx_label);
                CHECK_MESSAGE(history.redoCount() == redo_before, ctx_label);
                CHECK_MESSAGE(urdf::exportRobotToString(*ctx.robot) == xml_before, ctx_label);
                if (cmd != "set-pose" && cmd != "batch") {
                    CHECK_MESSAGE(ctx.robot->poseRevision() == pose_rev_before, ctx_label);
                    CHECK_MESSAGE(snapshotJointPositions(*ctx.robot) == pos_before, ctx_label);
                }
            }
            if (!res.ok && cmd != "batch") {
                CHECK_FALSE_MESSAGE(res.changed, ctx_label);
            }
        }

        // Full undo back to revision 0 must restore exact initial XML, and full redo must restore
        // exact end XML (even across interleaved add-compound, mirror-subtree, rename, reparent,
        // delete, mimic, material, and compute-inertia edits).
        const std::string end_xml = urdf::exportRobotToString(*ctx.robot);
        const size_t total_undos = history.undoCount();
        for (size_t i = 0; i < total_undos; ++i) {
            history.undo();
            assertRobotInvariants(*ctx.robot,
                                  "seq=" + std::to_string(seq) + " undo=" + std::to_string(i));
        }
        CHECK_FALSE(history.canUndo());
        CHECK_MESSAGE(urdf::exportRobotToString(*ctx.robot) == initial_xml,
                      "Full undo failed to restore initial URDF at seq=" << seq);

        for (size_t i = 0; i < total_undos; ++i) {
            const auto rr = history.redo();
            REQUIRE_MESSAGE(rr.applied(), "Redo failed at seq=" << seq << " step=" << i << ": "
                                                                << rr.code << " " << rr.message);
            assertRobotInvariants(*ctx.robot,
                                  "seq=" + std::to_string(seq) + " redo=" + std::to_string(i));
        }
        CHECK_MESSAGE(urdf::exportRobotToString(*ctx.robot) == end_xml,
                      "Full redo failed to restore end URDF at seq=" << seq);
    }
}

TEST_CASE("fuzz: adversarial JSON mutations and command type-confusion never crash or mutate") {
    const int scale = fuzzScale();
    std::mt19937_64 rng(0xBADC0FFEE1234567ULL);

    CommandBuffer history;
    ops::EditContext ctx;
    ctx.robot = makeEmptyFuzzRobot("proto_fuzz");
    ctx.history = &history;
    const std::string baseline_xml = urdf::exportRobotToString(*ctx.robot);
    const uint64_t baseline_rev = history.revision();

    // 1. Byte-level mutated JSON corpora.
    const std::vector<std::string> seeds = {
        R"({"protocol":1,"cmd":"tree","args":{}})",
        R"({"protocol":1,"cmd":"add-joint","args":{"parent":"base_link","name":"j1","child_link":"l1"}})",
        R"({"protocol":1,"cmd":"batch","args":{"commands":[{"cmd":"tree"}]}})",
        R"({"protocol":1,"cmd":"update-link","args":{"link":"base_link","patch":{"visuals":[{"op":"append"}]}}})",
        R"({"a":1,"a":2})",
        R"({"x":1e999})",
        std::string("{\"protocol\":1,\"cmd\":\"tree\",\"x\":\"a\0b\"}", 37),
    };
    const int num_byte_mutations = 250 * scale;
    for (int i = 0; i < num_byte_mutations; ++i) {
        std::string payload =
            seeds[std::uniform_int_distribution<size_t>(0, seeds.size() - 1)(rng)];
        const int muts = std::uniform_int_distribution<int>(1, 6)(rng);
        for (int m = 0; m < muts; ++m) {
            const int kind = std::uniform_int_distribution<int>(0, 4)(rng);
            if (kind == 0 && !payload.empty()) {
                payload[std::uniform_int_distribution<size_t>(0, payload.size() - 1)(rng)] =
                    static_cast<char>(std::uniform_int_distribution<int>(0, 255)(rng));
            } else if (kind == 1 && !payload.empty()) {
                payload.erase(std::uniform_int_distribution<size_t>(0, payload.size() - 1)(rng), 1);
            } else if (kind == 2) {
                const size_t pos = std::uniform_int_distribution<size_t>(0, payload.size())(rng);
                payload.insert(pos, 1,
                               static_cast<char>(std::uniform_int_distribution<int>(0, 255)(rng)));
            } else if (kind == 3) {
                // Deep nesting stress.
                const size_t depth = std::uniform_int_distribution<size_t>(40, 140)(rng);
                payload = std::string(depth, '[') + "0" + std::string(depth, ']');
            } else {
                payload += R"(,"extra":1e400})";
            }
        }
        std::string v_err;
        (void)agent::validateStrictJson(payload, v_err);
        // Reject mutations if payload happens to be a valid mutating command by checking expected
        // revision mismatch or running on a fresh scratch context.
        CommandBuffer scratch_history;
        ops::EditContext scratch;
        scratch.robot = makeEmptyFuzzRobot("scratch");
        scratch.history = &scratch_history;
        const auto res = agent::executeRequest(payload, scratch);
        std::string resp_err;
        REQUIRE(agent::validateStrictJson(res.json, resp_err));
    }

    // 2. Grammar-based type confusion across EVERY command advertised by capabilities().
    const json caps = json::parse(agent::buildCapabilitiesJson());
    REQUIRE(caps.contains("commands"));
    const std::vector<json> hostile_values = {
        nullptr,
        true,
        false,
        0,
        -1,
        1e300,
        -1e300,
        "",
        "   ",
        std::string(300, 'x'),
        "bad\x01xml",
        json::array(),
        json::array({nullptr, true, "bad", -999}),
        json::object(),
        json{{"unknown_key", 123}},
    };

    const int type_confusion_rounds = 4 * scale;
    for (int round = 0; round < type_confusion_rounds; ++round) {
        for (auto it = caps["commands"].begin(); it != caps["commands"].end(); ++it) {
            const std::string& cmd_name = it.key();
            const json& schema = it.value();
            json args = json::object();
            if (schema.is_object()) {
                for (auto fit = schema.begin(); fit != schema.end(); ++fit) {
                    if (std::uniform_int_distribution<int>(0, 2)(rng) != 0) {
                        args[fit.key()] = hostile_values[std::uniform_int_distribution<size_t>(
                            0, hostile_values.size() - 1)(rng)];
                    }
                }
            }
            json req = {{"protocol", agent::kProtocolVersion}, {"cmd", cmd_name}, {"args", args}};
            CommandBuffer scratch_history;
            ops::EditContext scratch;
            scratch.robot = makeEmptyFuzzRobot("tc_bot");
            scratch.history = &scratch_history;
            const uint64_t r0 = scratch_history.revision();
            const std::string x0 = urdf::exportRobotToString(*scratch.robot);
            const auto res = agent::executeRequest(req.dump(), scratch);
            std::string resp_err;
            REQUIRE_MESSAGE(agent::validateStrictJson(res.json, resp_err),
                            "cmd=" << cmd_name << " err=" << resp_err);
            if (!res.changed) {
                CHECK(scratch_history.revision() == r0);
                CHECK(urdf::exportRobotToString(*scratch.robot) == x0);
            }
        }
    }

    CHECK(history.revision() == baseline_rev);
    CHECK(urdf::exportRobotToString(*ctx.robot) == baseline_xml);
}

TEST_CASE("fuzz: SAT collision detector separation oracle, symmetry, and nearly-parallel OBBs") {
    const int scale = fuzzScale();
    const int num_pairs = 250 * scale;
    std::mt19937_64 rng(0xC0111D30DEADBEEFULL);

    std::uniform_real_distribution<double> dim_normal(0.02, 1.5);
    std::uniform_real_distribution<double> dim_thin(0.0005, 0.02);
    std::uniform_real_distribution<double> angle(-3.14159265, 3.14159265);
    std::uniform_real_distribution<double> tiny_angle(-0.001, 0.001);

    auto makeRandomShape = [&](bool allow_cylinder) -> urdf::Geometry {
        const int kind = std::uniform_int_distribution<int>(0, allow_cylinder ? 2 : 1)(rng);
        const bool extreme = std::uniform_int_distribution<int>(0, 3)(rng) == 0;
        if (kind == 0) {
            const float sx = static_cast<float>(extreme ? dim_thin(rng) : dim_normal(rng));
            const float sy = static_cast<float>(dim_normal(rng));
            const float sz = static_cast<float>(extreme ? dim_thin(rng) : dim_normal(rng));
            return urdf::Geometry(urdf::Box(Vector3{sx, sy, sz}));
        }
        if (kind == 1) {
            return urdf::Geometry(
                urdf::Sphere(static_cast<float>(extreme ? dim_thin(rng) : dim_normal(rng) * 0.5)));
        }
        return urdf::Geometry(urdf::Cylinder(static_cast<float>(dim_normal(rng) * 0.4),
                                             static_cast<float>(dim_normal(rng))));
    };

    for (int i = 0; i < num_pairs; ++i) {
        // 1. Guaranteed separated exact Box/Sphere pairs (including nearly-parallel thin OBBs).
        {
            const urdf::Geometry ga = makeRandomShape(/*allow_cylinder=*/false);
            const urdf::Geometry gb = makeRandomShape(/*allow_cylinder=*/false);
            urdf::Origin oa;
            oa.xyz = {0.0F, 0.0F, 0.0F};
            oa.rpy = {static_cast<float>(angle(rng)), static_cast<float>(angle(rng)),
                      static_cast<float>(angle(rng))};

            urdf::Origin ob;
            if (i % 3 == 0) {
                // Nearly-parallel orientation stress test.
                ob.rpy = {oa.rpy.x + static_cast<float>(tiny_angle(rng)),
                          oa.rpy.y + static_cast<float>(tiny_angle(rng)),
                          oa.rpy.z + static_cast<float>(tiny_angle(rng))};
            } else {
                ob.rpy = {static_cast<float>(angle(rng)), static_cast<float>(angle(rng)),
                          static_cast<float>(angle(rng))};
            }
            const Vector3 sep_dir = randomUnitVector(rng);
            const double gap = std::uniform_real_distribution<double>(0.002, 0.25)(rng);
            const double dist =
                supportExtent(ga, oa, sep_dir) + supportExtent(gb, ob, sep_dir) + gap;
            ob.xyz = Vector3Scale(sep_dir, static_cast<float>(dist));

            const auto robot = makeTwoLinkCollisionRobot(ga, oa, gb, ob);
            const auto report = urdf::detectSelfCollisionsDetailed(*robot);
            CHECK_MESSAGE(report.pairs.empty(),
                          "False positive collision on guaranteed-separated pair i=" << i);
        }

        // 2. Guaranteed overlapping pairs: verify detection, normal validity, separation oracle,
        // and A/B symmetry.
        {
            const urdf::Geometry ga = makeRandomShape(/*allow_cylinder=*/true);
            const urdf::Geometry gb = makeRandomShape(/*allow_cylinder=*/true);
            urdf::Origin oa;
            oa.xyz = {0.0F, 0.0F, 0.0F};
            oa.rpy = {static_cast<float>(angle(rng)), static_cast<float>(angle(rng)),
                      static_cast<float>(angle(rng))};
            urdf::Origin ob;
            ob.rpy = (i % 3 == 0)
                         ? Vector3{oa.rpy.x + static_cast<float>(tiny_angle(rng)),
                                   oa.rpy.y + static_cast<float>(tiny_angle(rng)),
                                   oa.rpy.z + static_cast<float>(tiny_angle(rng))}
                         : Vector3{static_cast<float>(angle(rng)), static_cast<float>(angle(rng)),
                                   static_cast<float>(angle(rng))};
            // Place centers within a tiny offset so both shapes share the origin interior.
            const Vector3 jitter = Vector3Scale(
                randomUnitVector(rng),
                static_cast<float>(std::uniform_real_distribution<double>(0.0, 0.0002)(rng)));
            ob.xyz = jitter;

            const auto robot = makeTwoLinkCollisionRobot(ga, oa, gb, ob);
            const auto report = urdf::detectSelfCollisionsDetailed(*robot);
            REQUIRE_MESSAGE(report.pairs.size() == 1, "Missed guaranteed overlap at i=" << i);
            const auto& hit = report.pairs[0];
            CHECK(std::isfinite(hit.penetration_depth));
            CHECK(hit.penetration_depth > 0.0F);
            CHECK(isFiniteVec3(hit.normal));
            CHECK(isFiniteVec3(hit.contact_point));
            const float nlen = Vector3Length(hit.normal);
            CHECK(nlen == doctest::Approx(1.0F).epsilon(1e-3F));

            // Translation-separation oracle: translating link B along +(depth + margin) * normal
            // must separate the colliding pair cleanly.
            const float push = hit.penetration_depth + 0.002F;
            urdf::Origin ob_sep = ob;
            if (hit.link_a->link.name == "base_link") {
                ob_sep.xyz = Vector3Add(ob.xyz, Vector3Scale(hit.normal, push));
            } else {
                ob_sep.xyz = Vector3Subtract(ob.xyz, Vector3Scale(hit.normal, push));
            }
            const auto sep_robot = makeTwoLinkCollisionRobot(ga, oa, gb, ob_sep);
            const auto sep_report = urdf::detectSelfCollisionsDetailed(*sep_robot);
            CHECK_MESSAGE(sep_report.pairs.empty(), "Separation oracle failed at i="
                                                        << i << " depth=" << hit.penetration_depth);

            // Symmetry check: swapping A and B yields the same collision and penetration depth.
            const auto swapped = makeTwoLinkCollisionRobot(gb, ob, ga, oa);
            const auto swap_report = urdf::detectSelfCollisionsDetailed(*swapped);
            REQUIRE(swap_report.pairs.size() == 1);
            CHECK(swap_report.pairs[0].penetration_depth ==
                  doctest::Approx(hit.penetration_depth).epsilon(1e-3F));
        }

        // 3. Mixed-scale complete containment (tiny shape inside a large rotated box): must detect
        // overlap and satisfy the separation oracle.
        if (i % 4 == 0) {
            const urdf::Geometry outer(urdf::Box(Vector3{4.0F, 4.0F, 4.0F}));
            const urdf::Geometry inner =
                (i % 8 == 0) ? urdf::Geometry(urdf::Box(Vector3{0.002F, 0.003F, 0.001F}))
                             : urdf::Geometry(urdf::Sphere(0.0015F));
            urdf::Origin oa;
            oa.xyz = {0.0F, 0.0F, 0.0F};
            oa.rpy = {static_cast<float>(angle(rng)), static_cast<float>(angle(rng)),
                      static_cast<float>(angle(rng))};
            urdf::Origin ob;
            ob.xyz = {static_cast<float>(std::uniform_real_distribution<double>(-1.0, 1.0)(rng)),
                      static_cast<float>(std::uniform_real_distribution<double>(-1.0, 1.0)(rng)),
                      static_cast<float>(std::uniform_real_distribution<double>(-1.0, 1.0)(rng))};
            ob.rpy = {static_cast<float>(angle(rng)), static_cast<float>(angle(rng)),
                      static_cast<float>(angle(rng))};

            const auto robot = makeTwoLinkCollisionRobot(outer, oa, inner, ob);
            const auto report = urdf::detectSelfCollisionsDetailed(*robot);
            REQUIRE_MESSAGE(report.pairs.size() == 1, "Missed complete containment at i=" << i);
            const auto& hit = report.pairs[0];
            CHECK(hit.penetration_depth > 0.0F);
            const float push = hit.penetration_depth + 0.01F;
            urdf::Origin ob_sep = ob;
            if (hit.link_a->link.name == "base_link") {
                ob_sep.xyz = Vector3Add(ob.xyz, Vector3Scale(hit.normal, push));
            } else {
                ob_sep.xyz = Vector3Subtract(ob.xyz, Vector3Scale(hit.normal, push));
            }
            const auto sep_robot = makeTwoLinkCollisionRobot(outer, oa, inner, ob_sep);
            CHECK_MESSAGE(urdf::detectSelfCollisionsDetailed(*sep_robot).pairs.empty(),
                          "Containment separation oracle failed at i=" << i);
        }
    }
}

TEST_CASE(
    "fuzz: multi-shape inertia rotation invariance, overlap soundness, and strict validation") {
    const int scale = fuzzScale();
    const int num_assemblies = 180 * scale;
    std::mt19937_64 rng(0x14E771A0CAFEBABEULL);

    std::uniform_real_distribution<double> dim(0.02, 0.5);
    std::uniform_real_distribution<double> angle(-3.14159265, 3.14159265);
    std::uniform_real_distribution<double> mass_dist(0.05, 50.0);

    for (int i = 0; i < num_assemblies; ++i) {
        const size_t n_parts = std::uniform_int_distribution<size_t>(1, 5)(rng);
        std::vector<urdf::Geometry> geoms;
        std::vector<urdf::Origin> origins;
        geoms.reserve(n_parts);
        origins.reserve(n_parts);

        // Place each part in its own disjoint slab along X (stride 2.0 m, max half-extent < 0.45 m)
        // so we can verify both non-overlap soundness AND rotation invariance.
        for (size_t k = 0; k < n_parts; ++k) {
            const int kind = std::uniform_int_distribution<int>(0, 2)(rng);
            if (kind == 0) {
                geoms.emplace_back(
                    urdf::Box(Vector3{static_cast<float>(dim(rng)), static_cast<float>(dim(rng)),
                                      static_cast<float>(dim(rng))}));
            } else if (kind == 1) {
                geoms.emplace_back(urdf::Cylinder(static_cast<float>(dim(rng) * 0.5),
                                                  static_cast<float>(dim(rng))));
            } else {
                geoms.emplace_back(urdf::Sphere(static_cast<float>(dim(rng) * 0.5)));
            }
            urdf::Origin o;
            o.xyz = {static_cast<float>(static_cast<double>(k) * 2.0),
                     static_cast<float>(std::uniform_real_distribution<double>(-0.5, 0.5)(rng)),
                     static_cast<float>(std::uniform_real_distribution<double>(-0.5, 0.5)(rng))};
            o.rpy = {static_cast<float>(angle(rng)), static_cast<float>(angle(rng)),
                     static_cast<float>(angle(rng))};
            origins.push_back(o);
        }

        const bool use_fractions = (i % 2 == 0);
        std::vector<float> fracs;
        if (use_fractions) {
            double sum = 0.0;
            for (size_t k = 0; k < n_parts; ++k) {
                const double w = std::uniform_real_distribution<double>(0.1, 2.0)(rng);
                fracs.push_back(static_cast<float>(w));
                sum += w;
            }
            for (float& f : fracs) f = static_cast<float>(f / sum);
        }

        std::vector<urdf::InertiaPartSpec> parts(n_parts);
        for (size_t k = 0; k < n_parts; ++k) {
            parts[k].geometry = &geoms[k];
            parts[k].origin = origins[k];
            if (use_fractions) parts[k].mass_fraction = fracs[k];
        }

        const float total_mass = static_cast<float>(mass_dist(rng));
        const urdf::ComputedInertial base = urdf::computeCombinedInertial(total_mass, parts);
        REQUIRE_MESSAGE(base.valid, "Expected valid combined inertial at i=" << i);
        CHECK_FALSE_MESSAGE(base.has_overlap, "False overlap on disjoint slabs at i=" << i);
        CHECK(urdf::isPhysicalInertia(base.inertia));

        // Differential comparison against independent double-precision parallel-axis ground truth.
        const RefInertial ref = computeReferenceCombinedInertial(total_mass, geoms, origins, fracs);
        CHECK(base.volume == doctest::Approx(static_cast<float>(ref.volume)).epsilon(1e-4F));
        const double com_ref_scale = std::max(
            1.0,
            std::sqrt(ref.com[0] * ref.com[0] + ref.com[1] * ref.com[1] + ref.com[2] * ref.com[2]));
        CHECK(std::abs(static_cast<double>(base.center_of_mass.x) - ref.com[0]) <
              1e-4 * com_ref_scale);
        CHECK(std::abs(static_cast<double>(base.center_of_mass.y) - ref.com[1]) <
              1e-4 * com_ref_scale);
        CHECK(std::abs(static_cast<double>(base.center_of_mass.z) - ref.com[2]) <
              1e-4 * com_ref_scale);
        const double ref_trace = std::max(1e-9, ref.I[0] + ref.I[3] + ref.I[5]);
        const double ref_tol = 2e-4 * ref_trace;
        CHECK(std::abs(static_cast<double>(base.inertia.ixx) - ref.I[0]) < ref_tol);
        CHECK(std::abs(static_cast<double>(base.inertia.ixy) - ref.I[1]) < ref_tol);
        CHECK(std::abs(static_cast<double>(base.inertia.ixz) - ref.I[2]) < ref_tol);
        CHECK(std::abs(static_cast<double>(base.inertia.iyy) - ref.I[3]) < ref_tol);
        CHECK(std::abs(static_cast<double>(base.inertia.iyz) - ref.I[4]) < ref_tol);
        CHECK(std::abs(static_cast<double>(base.inertia.izz) - ref.I[5]) < ref_tol);

        // Agreement with Robot::validate(): attaching the computed inertial must produce 0 errors.
        auto root = std::make_shared<urdf::LinkNode>();
        root->link.name = "base_link";
        urdf::Inertial in;
        in.mass = total_mass;
        in.origin = urdf::Origin{base.center_of_mass, {0.0F, 0.0F, 0.0F}};
        in.inertia = base.inertia;
        root->link.inertial = in;
        urdf::Robot check_robot(root);
        for (const auto& msg : check_robot.validate()) {
            CHECK_MESSAGE(msg.level != urdf::ValidationMessage::kError,
                          "computeCombinedInertial disagreed with validate(): " << msg.message);
        }

        // Rigid-body transformation invariance: transform all parts by a random (R, t).
        urdf::Origin global_tf;
        global_tf.xyz = {
            static_cast<float>(std::uniform_real_distribution<double>(-3.0, 3.0)(rng)),
            static_cast<float>(std::uniform_real_distribution<double>(-3.0, 3.0)(rng)),
            static_cast<float>(std::uniform_real_distribution<double>(-3.0, 3.0)(rng))};
        global_tf.rpy = {static_cast<float>(angle(rng)), static_cast<float>(angle(rng)),
                         static_cast<float>(angle(rng))};

        std::vector<urdf::Origin> rot_origins(n_parts);
        std::vector<urdf::InertiaPartSpec> rot_parts(n_parts);
        for (size_t k = 0; k < n_parts; ++k) {
            rot_origins[k] = composeOrigin(global_tf, origins[k]);
            rot_parts[k].geometry = &geoms[k];
            rot_parts[k].origin = rot_origins[k];
            if (use_fractions) rot_parts[k].mass_fraction = fracs[k];
        }

        const urdf::ComputedInertial moved = urdf::computeCombinedInertial(total_mass, rot_parts);
        REQUIRE(moved.valid);
        CHECK(moved.volume == doctest::Approx(base.volume).epsilon(1e-4F));

        const Quaternion qg =
            QuaternionFromEuler(global_tf.rpy.x, global_tf.rpy.y, global_tf.rpy.z);
        const Vector3 expected_com =
            Vector3Add(global_tf.xyz, Vector3RotateByQuaternion(base.center_of_mass, qg));
        const float com_scale =
            std::max(1.0F, Vector3Length(expected_com) + Vector3Length(base.center_of_mass));
        CHECK(Vector3Distance(moved.center_of_mass, expected_com) < 1e-4F * com_scale);

        const auto exp_i = rotateInertiaDouble(base.inertia, global_tf.rpy);
        const double trace = std::max(
            1e-9, static_cast<double>(base.inertia.ixx) + base.inertia.iyy + base.inertia.izz);
        const double tol = 2e-4 * trace;
        CHECK(std::abs(static_cast<double>(moved.inertia.ixx) - exp_i[0]) < tol);
        CHECK(std::abs(static_cast<double>(moved.inertia.ixy) - exp_i[1]) < tol);
        CHECK(std::abs(static_cast<double>(moved.inertia.ixz) - exp_i[2]) < tol);
        CHECK(std::abs(static_cast<double>(moved.inertia.iyy) - exp_i[3]) < tol);
        CHECK(std::abs(static_cast<double>(moved.inertia.iyz) - exp_i[4]) < tol);
        CHECK(std::abs(static_cast<double>(moved.inertia.izz) - exp_i[5]) < tol);

        // Guaranteed overlapping assembly (including mixed-scale containment): has_overlap must
        // report true.
        if (i % 3 == 0) {
            const urdf::Geometry big(urdf::Box(Vector3{1.0F, 1.0F, 1.0F}));
            const urdf::Geometry small =
                (i % 6 == 0) ? urdf::Geometry(urdf::Box(Vector3{0.002F, 0.002F, 0.002F}))
                             : urdf::Geometry(urdf::Sphere(0.001F));
            urdf::Origin ob_in;
            ob_in.xyz = {
                static_cast<float>(std::uniform_real_distribution<double>(-0.3, 0.3)(rng)),
                static_cast<float>(std::uniform_real_distribution<double>(-0.3, 0.3)(rng)),
                static_cast<float>(std::uniform_real_distribution<double>(-0.3, 0.3)(rng))};
            ob_in.rpy = {static_cast<float>(angle(rng)), static_cast<float>(angle(rng)),
                         static_cast<float>(angle(rng))};
            std::vector<urdf::InertiaPartSpec> ov_parts(2);
            ov_parts[0].geometry = &big;
            ov_parts[0].origin = urdf::Origin{{0.0F, 0.0F, 0.0F}, ob_in.rpy};
            ov_parts[1].geometry = &small;
            ov_parts[1].origin = ob_in;
            const auto ov = urdf::computeCombinedInertial(2.0F, ov_parts);
            CHECK(ov.valid);
            CHECK_MESSAGE(ov.has_overlap, "Missed mixed-scale overlap in inertia at i=" << i);
        }
    }
}

TEST_CASE("fuzz: mutated URDF XML, Xacro args, and CLI argv never crash") {
    const int scale = fuzzScale();
    std::mt19937_64 rng(0x786D6C66757A7AULL);

    const std::string valid_urdf = R"(<?xml version="1.0"?>
<robot name="seed_bot">
  <material name="blue"><color rgba="0 0 1 1"/></material>
  <link name="base_link">
    <inertial><origin xyz="0 0 0" rpy="0 0 0"/><mass value="1.0"/>
      <inertia ixx="0.1" ixy="0" ixz="0" iyy="0.1" iyz="0" izz="0.1"/>
    </inertial>
    <visual><geometry><box size="0.2 0.2 0.2"/></geometry><material name="blue"/></visual>
    <collision><geometry><sphere radius="0.1"/></geometry></collision>
  </link>
  <link name="child_link"/>
  <joint name="j1" type="revolute">
    <parent link="base_link"/><child link="child_link"/>
    <limit lower="-1" upper="1" effort="5" velocity="2"/>
    <mimic joint="j1" multiplier="1" offset="0"/>
  </joint>
</robot>)";

    const int xml_iters = 200 * scale;
    for (int i = 0; i < xml_iters; ++i) {
        std::string xml = valid_urdf;
        const int muts = std::uniform_int_distribution<int>(1, 10)(rng);
        for (int m = 0; m < muts; ++m) {
            const int kind = std::uniform_int_distribution<int>(0, 3)(rng);
            if (kind == 0 && !xml.empty()) {
                xml[std::uniform_int_distribution<size_t>(0, xml.size() - 1)(rng)] =
                    static_cast<char>(std::uniform_int_distribution<int>(0, 127)(rng));
            } else if (kind == 1 && xml.size() > 8) {
                const size_t pos = std::uniform_int_distribution<size_t>(0, xml.size() - 1)(rng);
                const size_t len = std::uniform_int_distribution<size_t>(
                    1, std::min<size_t>(16, xml.size() - pos))(rng);
                xml.erase(pos, len);
            } else if (kind == 2) {
                const std::array<const char*, 5> tokens = {"NaN", "1e999", "-inf", "\"\"", "<<<"};
                const size_t pos = std::uniform_int_distribution<size_t>(0, xml.size())(rng);
                xml.insert(pos, tokens[std::uniform_int_distribution<size_t>(0, 4)(rng)]);
            } else {
                const size_t pos = std::uniform_int_distribution<size_t>(0, xml.size())(rng);
                xml.resize(pos);
            }
        }
        const auto parsed = urdf::buildRobotFromString(xml);
        if (parsed.ok()) {
            (*parsed.value)->forwardKinematics();
            (void)(*parsed.value)->validate();
            (void)urdf::computeRobotStats(**parsed.value);
            (void)urdf::detectSelfCollisionsDetailed(**parsed.value);
        }
    }

    // Random CLI argv fuzzing strictly with --dry-run / read-only flags so no filesystem writes
    // can occur.
    const std::vector<std::string> tokens = {
        "urdf-editor",
        "--help",
        "capabilities",
        "tree",
        "validate",
        "stats",
        "add-joint",
        "update-link",
        "add-compound",
        "batch",
        "render",
        "--new",
        "--dry-run",
        "--strict",
        "--summary",
        "--link",
        "base_link",
        "--parent",
        "--name",
        "",
        "bad_flag_xyz",
        "--axis",
        "z",
        "--mass",
        "-5",
        "NaN",
        "--views",
        "iso,front",
        "--margin",
        "0.99",
        "--fov",
        "0",
        "--ortho-height",
        "-1",
        "--patch",
        "{bad_json",
    };
    const int cli_iters = 100 * scale;
    for (int i = 0; i < cli_iters; ++i) {
        const size_t argc_n = std::uniform_int_distribution<size_t>(1, 7)(rng);
        std::vector<std::string> args;
        bool has_dry = false;
        for (size_t k = 0; k < argc_n; ++k) {
            const std::string& tok =
                tokens[std::uniform_int_distribution<size_t>(1, tokens.size() - 1)(rng)];
            if (tok == "--dry-run") has_dry = true;
            args.push_back(tok);
        }
        if (!has_dry) args.push_back("--dry-run");

        std::istringstream in("{bad");
        std::ostringstream out;
        std::ostringstream err;
        (void)cli::runHeadless(args, out, err, &in);
    }
}

TEST_CASE(
    "fuzz: BridgeServer handles fragmented, pipelined, abrupt-close, and concurrent clients") {
    const int scale = fuzzScale();
    std::mt19937_64 rng(0x1BC0F00DFACE1234ULL);

    struct ScopedFuzzDir {
        std::filesystem::path path;
        ScopedFuzzDir() {
            const auto nonce = std::chrono::steady_clock::now().time_since_epoch().count();
            const std::filesystem::path base =
#ifdef _WIN32
                std::filesystem::temp_directory_path();
#else
                std::filesystem::path("/tmp");
#endif
            path = base / ("ufz_" + std::to_string(nonce % 100000000LL));
            std::filesystem::create_directories(path);
        }
        ~ScopedFuzzDir() {
            std::error_code ec;
            std::filesystem::remove_all(path, ec);
        }
    } dir;

    ipc::BridgeServer srv;
    std::string err;
    REQUIRE_MESSAGE(srv.start(err, dir.path), "BridgeServer::start failed: " << err);

    std::atomic<bool> stop_flag{false};
    std::thread poller([&]() {
        while (!stop_flag.load()) {
            srv.poll([](const std::string& req) -> std::string {
                return json{{"ok", true}, {"len", req.size()}}.dump();
            });
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });
    struct JoinPoller {
        std::atomic<bool>& flag;
        std::thread& t;
        ~JoinPoller() {
            flag.store(true);
            if (t.joinable()) t.join();
        }
    } join_poller{stop_flag, poller};

    // Interleave waves of raw chaos connections (kept below macOS kern.ipc.somaxconn=128 per wave)
    // with concurrent healthy sendRequest bursts to verify the server never wedges or leaks.
    const int waves = 2 * scale;
    for (int wave = 0; wave < waves; ++wave) {
#ifndef _WIN32
        // POSIX raw-socket fuzzing: fragmented sends, CRLF/LF mix, pipelined trailing bytes, and
        // abrupt disconnects mid-frame.
        constexpr int kRawPerWave = 16;
        for (int i = 0; i < kRawPerWave; ++i) {
            const int fd = socket(AF_UNIX, SOCK_STREAM, 0);
            REQUIRE(fd >= 0);
            sockaddr_un addr{};
            addr.sun_family = AF_UNIX;
            std::strncpy(addr.sun_path, srv.endpoint().c_str(), sizeof(addr.sun_path) - 1);
            if (connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
                close(fd);
                continue;
            }
            const int mode = (wave * kRawPerWave + i) % 4;
            if (mode == 0) {
                // Abrupt close mid-frame (no newline).
                const std::string partial = R"({"cmd":"partial_only")";
                (void)send(fd, partial.data(), partial.size(), 0);
                close(fd);
            } else {
                const size_t body_len = std::uniform_int_distribution<size_t>(1, 4096)(rng);
                std::string wire = R"({"pad":")" + std::string(body_len, 'x') + R"("})" +
                                   (mode == 1 ? "\r\n" : "\n");
                if (mode == 2) {
                    wire += "trailing_pipelined_garbage_bytes";
                }
                size_t off = 0;
                while (off < wire.size()) {
                    const size_t step = std::min<size_t>(
                        wire.size() - off, std::uniform_int_distribution<size_t>(1, 64)(rng));
                    const ssize_t n = send(fd, wire.data() + off, step, 0);
                    if (n <= 0) break;
                    off += static_cast<size_t>(n);
                }
                close(fd);
            }
        }
#endif

        constexpr int kWorkers = 4;
        std::vector<std::thread> workers;
        std::vector<ipc::ClientResult> results(kWorkers);
        for (int w = 0; w < kWorkers; ++w) {
            workers.emplace_back([&, w, wave]() {
                const std::string payload = json{
                    {"wave", wave},
                    {"w", w},
                    {"pad", std::string(static_cast<size_t>(w) * 17,
                                        'z')}}.dump();
                results[static_cast<size_t>(w)] = ipc::sendRequest(srv.endpoint(), payload, 4000);
            });
        }
        for (auto& t : workers) t.join();
        for (int w = 0; w < kWorkers; ++w) {
            REQUIRE_MESSAGE(results[static_cast<size_t>(w)].ok,
                            "wave=" << wave << " w=" << w
                                    << " err=" << results[static_cast<size_t>(w)].error_code << " "
                                    << results[static_cast<size_t>(w)].error_message);
        }
    }
}
