#include <agent_ipc.h>
#include <agent_protocol.h>
#include <cli.h>
#include <command.h>
#include <doctest/doctest.h>
#include <robot.h>
#include <robot_ops_api.h>
#include <scene_renderer.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <sstream>
#include <string>
#include <thread>
#ifndef _WIN32
#include <sys/stat.h>
#endif
#include <vector>

namespace {

using json = nlohmann::json;

struct TempDir {
    std::filesystem::path path;
    bool owned = false;
    explicit TempDir(const std::string& prefix) {
        static std::atomic<uint64_t> counter{0};
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        path = std::filesystem::temp_directory_path() /
               (prefix + "_" + std::to_string(stamp) + "_" + std::to_string(++counter));
        std::error_code ec;
        owned = std::filesystem::create_directories(path, ec) && !ec;
        REQUIRE(owned);
    }
    ~TempDir() {
        if (!owned) return;
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
    }
};

// Writes a minimal closed unit-cube ASCII STL file for headless CPU mesh tests.
void writeUnitCubeStl(const std::filesystem::path& file_path) {
    // 12 outward triangles of [-0.5, 0.5]^3
    const char* stl = R"(solid cube
facet normal 0 0 1
 outer loop
  vertex -0.5 -0.5 0.5
  vertex 0.5 -0.5 0.5
  vertex 0.5 0.5 0.5
 endloop
endfacet
facet normal 0 0 1
 outer loop
  vertex -0.5 -0.5 0.5
  vertex 0.5 0.5 0.5
  vertex -0.5 0.5 0.5
 endloop
endfacet
facet normal 0 0 -1
 outer loop
  vertex -0.5 -0.5 -0.5
  vertex 0.5 0.5 -0.5
  vertex 0.5 -0.5 -0.5
 endloop
endfacet
facet normal 0 0 -1
 outer loop
  vertex -0.5 -0.5 -0.5
  vertex -0.5 0.5 -0.5
  vertex 0.5 0.5 -0.5
 endloop
endfacet
facet normal 1 0 0
 outer loop
  vertex 0.5 -0.5 -0.5
  vertex 0.5 0.5 -0.5
  vertex 0.5 0.5 0.5
 endloop
endfacet
facet normal 1 0 0
 outer loop
  vertex 0.5 -0.5 -0.5
  vertex 0.5 0.5 0.5
  vertex 0.5 -0.5 0.5
 endloop
endfacet
facet normal -1 0 0
 outer loop
  vertex -0.5 -0.5 -0.5
  vertex -0.5 0.5 0.5
  vertex -0.5 0.5 -0.5
 endloop
endfacet
facet normal -1 0 0
 outer loop
  vertex -0.5 -0.5 -0.5
  vertex -0.5 -0.5 0.5
  vertex -0.5 0.5 0.5
 endloop
endfacet
facet normal 0 1 0
 outer loop
  vertex -0.5 0.5 -0.5
  vertex -0.5 0.5 0.5
  vertex 0.5 0.5 0.5
 endloop
endfacet
facet normal 0 1 0
 outer loop
  vertex -0.5 0.5 -0.5
  vertex 0.5 0.5 0.5
  vertex 0.5 0.5 -0.5
 endloop
endfacet
facet normal 0 -1 0
 outer loop
  vertex -0.5 -0.5 -0.5
  vertex 0.5 -0.5 0.5
  vertex -0.5 -0.5 0.5
 endloop
endfacet
facet normal 0 -1 0
 outer loop
  vertex -0.5 -0.5 -0.5
  vertex 0.5 -0.5 -0.5
  vertex 0.5 -0.5 0.5
 endloop
endfacet
endsolid cube
)";
    std::ofstream out(file_path);
    out << stl;
}

template <typename T>
const T& requireOpt(const std::optional<T>& opt) {
    REQUIRE(opt.has_value());
    if (!opt.has_value()) throw std::runtime_error("unexpected empty optional");
    return *opt;
}

urdf::RobotPtr buildRobotChecked(const std::string& xml) {
    auto res = urdf::buildRobotFromString(xml);
    REQUIRE(res.ok());
    auto robot = requireOpt(res.value);
    robot->forwardKinematics();
    return robot;
}

urdf::LinkNodePtr mustLink(const urdf::Robot& robot, const std::string& name) {
    auto res = ops::findLinkStrict(robot, name);
    REQUIRE(res.ok);
    return requireOpt(res.value);
}

urdf::JointNodePtr mustJoint(const urdf::Robot& robot, const std::string& name) {
    auto res = ops::findJointStrict(robot, name);
    REQUIRE(res.ok);
    return requireOpt(res.value);
}

urdf::RobotPtr makeSimpleArmRobot() {
    return buildRobotChecked(R"(
        <robot name="arm_bot">
            <link name="base">
                <visual><geometry><box size="0.5 0.5 0.2"/></geometry></visual>
            </link>
            <link name="upper">
                <visual><geometry><box size="0.1 0.1 0.5"/></geometry></visual>
            </link>
            <link name="forearm">
                <visual><geometry><box size="0.1 0.1 0.4"/></geometry></visual>
            </link>
            <joint name="shoulder" type="revolute">
                <parent link="base"/><child link="upper"/>
                <origin xyz="0 0 0.2" rpy="0 0 0"/>
                <axis xyz="0 1 0"/>
                <limit lower="-1.5" upper="1.5" effort="10" velocity="2"/>
            </joint>
            <joint name="elbow" type="revolute">
                <parent link="upper"/><child link="forearm"/>
                <origin xyz="0 0 0.5" rpy="0 0 0"/>
                <axis xyz="0 1 0"/>
                <limit lower="-1.5" upper="1.5" effort="10" velocity="2"/>
            </joint>
            <transmission name="tx_shoulder"><joint name="shoulder"/></transmission>
        </robot>
    )");
}

struct ThreadJoiner {
    std::atomic<bool>& flag;
    std::thread& t;
    ~ThreadJoiner() {
        flag.store(true);
        if (t.joinable()) t.join();
    }
};

std::string expectRequestError(const std::string& req, ops::EditContext& ctx,
                               const agent::ExecutionHooks& hooks = {}) {
    auto dr = agent::executeRequest(req, ctx, hooks);
    CHECK_FALSE(dr.ok);
    return json::parse(dr.json)["error"]["code"].get<std::string>();
}

ops::AddJointSpec makeRevoluteSpec(const std::string& parent, const std::string& joint,
                                   const std::string& child,
                                   std::optional<urdf::Mimic> mimic = std::nullopt) {
    ops::AddJointSpec spec;
    spec.parent_link = parent;
    spec.joint_name = joint;
    spec.child_link = child;
    spec.type = urdf::Joint::kRevolute;
    spec.limit = urdf::Limit{-3.0F, 3.0F, 10.0F, 5.0F};
    spec.mimic = std::move(mimic);
    return spec;
}

}  // namespace

TEST_CASE("CommandBuffer::executeNow preserves redo stack, save point, and revision on rejection") {
    auto robot = makeSimpleArmRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    REQUIRE(ops::renameRobot(ctx, "arm_v1").ok);
    history.setSavePoint();
    REQUIRE(ops::renameRobot(ctx, "arm_v2").ok);
    REQUIRE(history.isDirty());
    history.undo();
    REQUIRE_FALSE(history.isDirty());
    REQUIRE(history.canRedo());
    const uint64_t rev_before = history.revision();

    auto bad_reparent = ops::reparentJoint(ctx, "shoulder", "forearm");
    CHECK_FALSE(bad_reparent.ok);
    CHECK(bad_reparent.error.code == "cycle");

    CHECK_FALSE(history.isDirty());
    CHECK(history.canRedo());
    CHECK(history.redoCount() == 1);
    CHECK(history.revision() == rev_before);

    urdf::Material m;
    m.name = "red";
    m.rgba = Vector4{1.0F, 0.0F, 0.0F, 1.0F};
    robot->getMutableMaterials()["red"] = m;
    auto dup = ops::addMaterial(ctx, m);
    CHECK_FALSE(dup.ok);
    CHECK(dup.error.code == "duplicate_name");
    CHECK(history.canRedo());
    CHECK(history.revision() == rev_before);
}

TEST_CASE("Headless mesh append leaves GPU model slots empty so CPU analysis still loads meshes") {
    TempDir dir("urdf_editor_headless_mesh");
    const auto stl_path = dir.path / "cube.stl";
    writeUnitCubeStl(stl_path);

    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);
    robot->setUrdfDir(dir.path.string());
    robot->forwardKinematics();
    CHECK_FALSE(robot->shouldSyncGpu());

    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    ops::AddJointSpec spec;
    spec.parent_link = "base";
    spec.joint_name = "cube_joint";
    spec.child_link = "cube_link";
    spec.type = urdf::Joint::kFixed;
    urdf::Visual vis;
    vis.geometry = urdf::Geometry(urdf::Mesh("cube.stl"));
    spec.child_visuals.push_back(vis);

    auto add_res = ops::addJoint(ctx, spec);
    REQUIRE(add_res.ok);

    auto link_node = mustLink(*robot, "cube_link");
    // Headless edits must leave visual_models empty so CPU analysis reads meshes from disk.
    CHECK(link_node->visual_models.empty());
    CHECK(link_node->visualModel(0) == nullptr);

    auto inertia_res = ops::computeLinkInertia(ctx, "cube_link", true, 0, 6.0F, true);
    REQUIRE(inertia_res.ok);
    const auto& ci = requireOpt(inertia_res.value);
    CHECK(ci.inertial.volume == doctest::Approx(1.0F).epsilon(1e-3));
    CHECK(ci.inertial.inertia.ixx == doctest::Approx(1.0F).epsilon(1e-3));

    auto fit_res =
        ops::fitLinkCollision(ctx, "cube_link", 0, urdf::FitCollisionShape::kBoundingBox, true);
    REQUIRE(fit_res.ok);
    CHECK(link_node->collision_models.empty());
    REQUIRE(link_node->link.collision.size() == 1);
    const auto* box = link_node->link.collision[0].geometry.as<urdf::Box>();
    REQUIRE(box != nullptr);
    CHECK(box->size.x == doctest::Approx(1.0F).epsilon(1e-3));
}

TEST_CASE("Same-name link/joint disambiguation, mimic cycle rejection, and FK cycle stability") {
    auto robot = buildRobotChecked(R"(
        <robot name="ns_bot">
            <link name="shared"/>
            <link name="child_a"/>
            <link name="child_b"/>
            <joint name="shared" type="revolute">
                <parent link="shared"/><child link="child_a"/>
                <limit lower="-1" upper="1" effort="10" velocity="1"/>
            </joint>
            <joint name="j2" type="revolute">
                <parent link="child_a"/><child link="child_b"/>
                <limit lower="-1" upper="1" effort="10" velocity="1"/>
            </joint>
        </robot>
    )");

    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    CHECK(ops::findLinkStrict(*robot, "shared").ok);
    CHECK(ops::findJointStrict(*robot, "shared").ok);

    ops::JointPatch self_mimic;
    self_mimic.mimic = ops::OptionalPatch<urdf::Mimic>::Set({"shared", 1.0F, 0.0F});
    auto r1 = ops::updateJoint(ctx, "shared", self_mimic);
    CHECK_FALSE(r1.ok);
    CHECK(r1.error.code == "cycle");

    ops::JointPatch valid_mimic;
    valid_mimic.mimic = ops::OptionalPatch<urdf::Mimic>::Set({"shared", 2.0F, 0.1F});
    REQUIRE(ops::updateJoint(ctx, "j2", valid_mimic).ok);

    ops::JointPatch cycle_mimic;
    cycle_mimic.mimic = ops::OptionalPatch<urdf::Mimic>::Set({"j2", 1.0F, 0.5F});
    auto r2 = ops::updateJoint(ctx, "shared", cycle_mimic);
    CHECK_FALSE(r2.ok);
    CHECK(r2.error.code == "cycle");

    // Manually form a mimic cycle to confirm validate() catches it and FK does not drift.
    auto j_shared = mustJoint(*robot, "shared");
    j_shared->joint.mimic = urdf::Mimic{"j2", 1.0F, 0.5F};
    const auto msgs = robot->validate();
    bool found_cycle_err = false;
    for (const auto& m : msgs) {
        if (m.level == urdf::ValidationMessage::kError &&
            m.message.find("cycle") != std::string::npos) {
            found_cycle_err = true;
        }
    }
    CHECK(found_cycle_err);

    j_shared->q = 0.25F;
    robot->forwardKinematics();
    const float q_after_1 = j_shared->q;
    robot->forwardKinematics();
    const float q_after_2 = j_shared->q;
    CHECK(q_after_1 == doctest::Approx(q_after_2));
}

TEST_CASE("updateJoint resets q on revolute->prismatic conversion and reparent preserves world") {
    auto robot = makeSimpleArmRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    auto j_shoulder = mustJoint(*robot, "shoulder");
    j_shoulder->q = 1.2F;
    robot->forwardKinematics();

    // Converting revolute -> prismatic must reset q instead of keeping 1.2 radians as 1.2 meters.
    ops::JointPatch to_prismatic;
    to_prismatic.type = urdf::Joint::kPrismatic;
    to_prismatic.limit =
        ops::OptionalPatch<urdf::Limit>::Set(urdf::Limit(-0.5F, 0.5F, 10.0F, 1.0F));
    REQUIRE(ops::updateJoint(ctx, "shoulder", to_prismatic).ok);
    CHECK(j_shoulder->q == doctest::Approx(0.0F));

    history.undo();
    CHECK(j_shoulder->joint.type == urdf::Joint::kRevolute);
    CHECK(j_shoulder->q == doctest::Approx(1.2F));

    const auto tf_before_res = ops::getLinkTransform(*robot, "forearm");
    REQUIRE(tf_before_res.ok);
    const auto& tf_before = requireOpt(tf_before_res.value);
    REQUIRE(ops::reparentJoint(ctx, "elbow", "base", /*preserve_world_transform=*/true).ok);
    const auto tf_after_res = ops::getLinkTransform(*robot, "forearm");
    REQUIRE(tf_after_res.ok);
    const auto& tf_after = requireOpt(tf_after_res.value);
    CHECK(tf_after.xyz.x == doctest::Approx(tf_before.xyz.x).epsilon(1e-4));
    CHECK(tf_after.xyz.y == doctest::Approx(tf_before.xyz.y).epsilon(1e-4));
    CHECK(tf_after.xyz.z == doctest::Approx(tf_before.xyz.z).epsilon(1e-4));
}

TEST_CASE(
    "Agent JSON protocol enforces strict parsing, concurrency guards, busy state, and batch") {
    auto robot = makeSimpleArmRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    std::string doc_id = "doc-abc";
    bool busy = false;
    agent::ExecutionHooks hooks;
    hooks.get_document_id = [&]() { return doc_id; };
    hooks.get_document_revision = [&]() { return history.revision(); };
    hooks.check_busy = [&]() -> std::optional<std::string> {
        return busy ? std::optional<std::string>("drag active") : std::nullopt;
    };

    CHECK(expectRequestError(R"({"cmd":"tree","cmd":"stats"})", ctx, hooks) == "invalid_json");
    {
        std::string with_nul = R"({"cmd":"tree"})";
        with_nul.push_back('\0');
        CHECK(expectRequestError(with_nul, ctx, hooks) == "invalid_json");
    }
    CHECK(expectRequestError(R"({"protocol":99,"cmd":"tree"})", ctx, hooks) ==
          "unsupported_protocol");
    CHECK(expectRequestError(R"({"cmd":"get-link","args":{"link":"base","typo":1}})", ctx, hooks) ==
          "invalid_argument");

    // Busy guard blocks mutations while allowing read-only queries.
    busy = true;
    CHECK(agent::executeRequest(R"({"cmd":"tree"})", ctx, hooks).ok);
    CHECK(expectRequestError(R"({"cmd":"rename-robot","args":{"name":"new_arm"}})", ctx, hooks) ==
          "busy");
    busy = false;

    CHECK(expectRequestError(
              R"({"cmd":"rename-robot","expected_document_id":"other-doc","args":{"name":"x"}})",
              ctx, hooks) == "conflict");
    CHECK(
        expectRequestError(
            R"({"cmd":"rename-robot","expected_document_id":"doc-abc","expected_revision":99,"args":{"name":"x"}})",
            ctx, hooks) == "conflict");

    {
        auto dr = agent::executeRequest(
            R"({"cmd":"rename-joint","expected_document_id":"doc-abc","expected_revision":0,"args":{"old_name":"shoulder","new_name":"hip"}})",
            ctx, hooks);
        REQUIRE(dr.ok);
        json resp = json::parse(dr.json);
        CHECK(resp["changed"] == true);
        CHECK(resp["document_revision"] == 1);
        REQUIRE(resp.contains("warnings"));
        CHECK_FALSE(resp["warnings"].empty());
    }
    {
        auto dr = agent::executeRequest(R"({"cmd":"self-collision"})", ctx, hooks);
        REQUIRE(dr.ok);
        json resp = json::parse(dr.json);
        CHECK(resp["result"]["coverage"]["links_with_collision"] == 0);
        CHECK(resp["result"]["coverage"]["tested_pairs"] == 0);
    }
    {
        auto dr = agent::executeRequest(
            R"({"cmd":"batch","args":{"commands":[
                {"cmd":"rename-robot","args":{"name":"batch_bot"}},
                {"cmd":"delete-link","args":{"link":"does_not_exist"}},
                {"cmd":"rename-robot","args":{"name":"never_reached"}}
            ]}})",
            ctx, hooks);
        CHECK_FALSE(dr.ok);
        json resp = json::parse(dr.json);
        CHECK(resp["result"]["failed_index"] == 1);
        CHECK(resp["result"]["completed"] == 1);
        CHECK(robot->getName() == "batch_bot");
    }
}

TEST_CASE("Headless CLI routing, --new + batch persistence, safety guards, and skill install") {
    {
        char prog[] = "urdf-editor";
        char bridge[] = "--agent-bridge";
        char urdf[] = "robot.urdf";
        char cap[] = "capabilities";
        char live[] = "live";
        char list[] = "list";
        char* gui_bridge[] = {prog, bridge, urdf};
        CHECK_FALSE(cli::shouldRunHeadless(3, gui_bridge));
        char* sub_cap[] = {prog, cap};
        CHECK(cli::shouldRunHeadless(2, sub_cap));
        char* sub_live[] = {prog, live, list};
        CHECK(cli::shouldRunHeadless(3, sub_live));
    }

    TempDir dir("urdf_editor_agent_cli");

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"capabilities"}, out, err) == 0);
        json cap = json::parse(out.str());
        CHECK(cap["protocol"] == agent::kProtocolVersion);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"skill", "install", "--dir", dir.path.string()}, out, err) == 0);
        CHECK(std::filesystem::is_regular_file(dir.path / "urdf-editor" / "SKILL.md"));
    }

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"rename-robot", "--new", "bot", "--name", "bot2"}, out, err) == 2);
        CHECK(err.str().find("--in-place") != std::string::npos);
    }

    const std::filesystem::path out_urdf = dir.path / "built.urdf";
    const std::string batch_json = R"([
        {
            "cmd": "add-joint",
            "args": {
                "parent": "base_link",
                "name": "arm_joint",
                "child_link": "arm_link",
                "type": "revolute",
                "origin": {"xyz": [0.0, 0.0, 0.5], "rpy": [0.0, 0.0, 0.0]},
                "axis": [0.0, 1.0, 0.0],
                "limit": {"lower": -1.5, "upper": 1.5, "effort": 10.0, "velocity": 2.0},
                "child_visuals": [{"geometry": {"type": "box", "size": [0.1, 0.1, 0.5]}}]
            }
        },
        {
            "cmd": "compute-inertia",
            "args": {"link": "arm_link", "from": "visual", "index": 0, "mass": 2.0, "apply": true}
        },
        {
            "cmd": "fit-collision",
            "args": {"link": "arm_link", "visual_index": 0, "shape": "box", "apply": true}
        },
        {
            "cmd": "mirror-subtree",
            "args": {"link": "arm_link", "axis": "y", "find": "arm", "replace": "arm_r"}
        }
    ])";
    {
        std::istringstream in(batch_json);
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"batch", "--new", "demo_bot", "--stdin", "-o", out_urdf.string()},
                               out, err, &in) == 0);
        json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        CHECK(resp["result"]["completed"] == 4);
        CHECK(std::filesystem::is_regular_file(out_urdf));
    }

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"rename-robot", out_urdf.string(), "--name", "bot2", "-o", out_urdf.string()},
                  out, err) == 2);
    }

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"validate", out_urdf.string(), "--strict"}, out, err) == 0);
        json resp = json::parse(out.str());
        CHECK(resp["result"]["valid"] == true);
    }
}

TEST_CASE("Live IPC BridgeServer round-trip, discovery, conflict, and clean shutdown") {
    TempDir runtime_dir("urdf_ipc_rt");

    auto robot = makeSimpleArmRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};
    std::string doc_id = "live-doc-1";

    agent::ExecutionHooks hooks;
    hooks.get_document_id = [&]() { return doc_id; };
    hooks.get_document_revision = [&]() { return history.revision(); };
    hooks.get_active_robot = [&]() { return robot; };
    hooks.on_status = [&]() {
        agent::HookResult hr;
        hr.ok = true;
        hr.result_json = json{{"robot_name", robot->getName()},
                              {"file", "/tmp/arm.urdf"},
                              {"document_id", doc_id},
                              {"document_revision", history.revision()}}
                             .dump();
        return hr;
    };

    ipc::BridgeServer server;
    std::string start_err;
    REQUIRE(server.start(start_err, runtime_dir.path));
    server.updateMetadata("/tmp/arm.urdf", "", robot->getName());

    std::atomic<bool> stop_polling{false};
    std::thread server_thread([&]() {
        while (!stop_polling.load()) {
            server.poll([&](const std::string& req) {
                return agent::executeRequest(req, ctx, hooks, false).json;
            });
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    });
    ThreadJoiner joiner{stop_polling, server_thread};

    const auto instances = ipc::listInstances(runtime_dir.path);
    REQUIRE(instances.size() == 1);
    CHECK(instances[0].pid == server.pid());
    CHECK(instances[0].reachable);
    CHECK(instances[0].robot_name == "arm_bot");

    const auto missing =
        ipc::resolveTargetInstance(server.pid() + 999999, std::nullopt, runtime_dir.path);
    CHECK_FALSE(missing.ok);
    CHECK(missing.error_code == "instance_not_found");

    const auto empty_match =
        ipc::resolveTargetInstance(std::nullopt, std::optional<std::string>(""), runtime_dir.path);
    CHECK_FALSE(empty_match.ok);
    CHECK(empty_match.error_code == "invalid_argument");

    const auto unmatched_file = ipc::resolveTargetInstance(
        std::nullopt, std::optional<std::string>("/tmp/other_robot.urdf"), runtime_dir.path);
    CHECK_FALSE(unmatched_file.ok);
    CHECK(unmatched_file.error_code == "instance_not_found");

    const auto matched_file = ipc::resolveTargetInstance(
        std::nullopt, std::optional<std::string>("/tmp/arm.urdf"), runtime_dir.path);
    CHECK(matched_file.ok);
    CHECK(matched_file.target.pid == server.pid());
    CHECK(matched_file.target.document_id == doc_id);

    const auto pid_mismatch = ipc::resolveTargetInstance(
        server.pid(), std::optional<std::string>("/tmp/other_robot.urdf"), runtime_dir.path);
    CHECK_FALSE(pid_mismatch.ok);
    CHECK(pid_mismatch.error_code == "conflict");

    const auto pid_match = ipc::resolveTargetInstance(
        server.pid(), std::optional<std::string>("/tmp/arm.urdf"), runtime_dir.path);
    CHECK(pid_match.ok);
    CHECK(pid_match.target.pid == server.pid());

    {
        const auto r = ipc::sendRequest(
            server.endpoint(),
            R"({"protocol":1,"cmd":"rename-robot","expected_document_id":"live-doc-1","expected_revision":0,"args":{"name":"live_renamed"}})",
            3000);
        INFO("IPC error: " << r.error_code << " - " << r.error_message);
        REQUIRE(r.ok);
        json resp = json::parse(r.response_json);
        CHECK(resp["ok"] == true);
        CHECK(resp["document_revision"] == 1);
    }
    {
        const auto r = ipc::sendRequest(
            server.endpoint(),
            R"({"protocol":1,"cmd":"rename-robot","expected_document_id":"live-doc-1","expected_revision":0,"args":{"name":"stale"}})",
            3000);
        INFO("IPC error: " << r.error_code << " - " << r.error_message);
        REQUIRE(r.ok);
        json resp = json::parse(r.response_json);
        CHECK(resp["ok"] == false);
        CHECK(resp["error"]["code"] == "conflict");
    }

    stop_polling.store(true);
    server_thread.join();

    const std::string ep = server.endpoint();
    server.stop();
    CHECK_FALSE(server.isRunning());
    CHECK(ipc::listInstances(runtime_dir.path).empty());
#ifndef _WIN32
    CHECK_FALSE(std::filesystem::exists(ep));
#endif
}

TEST_CASE("Live batch doc-switch, strict JSON boundaries, and registry safety") {
    {
        auto old_robot = makeSimpleArmRobot();
        old_robot->setName("old_bot");
        auto active_robot = old_robot;
        CommandBuffer history;
        std::string doc_id = "doc-old";
        ops::EditContext ctx{active_robot, &history, Shader{}};

        agent::ExecutionHooks hooks;
        hooks.get_document_id = [&]() { return doc_id; };
        hooks.get_document_revision = [&]() { return history.revision(); };
        hooks.get_active_robot = [&]() { return active_robot; };
        hooks.on_new = [&](const agent::NewDocArgs& args) {
            auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
            active_robot = std::make_shared<urdf::Robot>(root);
            active_robot->setName(args.name);
            active_robot->forwardKinematics();
            history.reset();
            doc_id = "doc-new";
            agent::HookResult hr;
            hr.ok = true;
            hr.changed = true;
            hr.result_json = json{{"robot_name", args.name}, {"document_id", doc_id}}.dump();
            return hr;
        };

        auto dr = agent::executeRequest(
            R"({"cmd":"batch","args":{"commands":[
                {"cmd":"new","args":{"name":"fresh_bot","discard_unsaved":true}},
                {"cmd":"add-joint","args":{"parent":"root","name":"j1","child_link":"c1","type":"fixed"}}
            ]}})",
            ctx, hooks);
        REQUIRE(dr.ok);
        json resp = json::parse(dr.json);
        CHECK(resp["document_id"] == "doc-new");
        CHECK(resp["pose_revision"] == active_robot->poseRevision());
        CHECK(ops::findJointStrict(*active_robot, "j1").ok);
        CHECK_FALSE(ops::findJointStrict(*old_robot, "j1").ok);
    }

    {
        auto robot = makeSimpleArmRobot();
        CommandBuffer history;
        ops::EditContext ctx{robot, &history, Shader{}};

        CHECK(expectRequestError(R"({"cmd":"tree","args":{"x":1e999}})", ctx) == "invalid_json");
        CHECK(expectRequestError(R"({"cmd":true})", ctx) == "invalid_argument");
        CHECK(expectRequestError(
                  R"({"cmd":"compute-inertia","args":{"link":"base","mass":1.0,"apply":"yes"}})",
                  ctx) == "invalid_argument");
        // Protocol version 4294967297 must not narrow to 1.
        CHECK(expectRequestError(R"({"protocol":4294967297,"cmd":"tree"})", ctx) ==
              "unsupported_protocol");
        CHECK(expectRequestError(R"({"cmd":"rename-robot","args":{"name":"bad\u0000name"}})",
                                 ctx) == "invalid_json");
        CHECK(
            expectRequestError(
                R"({"cmd":"update-link","args":{"link":"base","patch":{"visuals":[{"op":"append","index":"x\u0000y"}]}}})",
                ctx) == "invalid_json");
        CHECK(
            expectRequestError(
                R"({"cmd":"update-link","args":{"link":"base","patch":{"visuals":[{"op":"append","index":0}]}}})",
                ctx) == "invalid_argument");
        CHECK(
            expectRequestError(
                R"({"cmd":"update-link","args":{"link":"base","patch":{"visuals":[{"op":"remove","index":0,"name":"x"}]}}})",
                ctx) == "invalid_argument");
        CHECK(expectRequestError(R"({"cmd":"tree","expected_document_id":""})", ctx) ==
              "invalid_argument");

        auto r_batch = agent::executeRequest(
            R"({"cmd":"batch","args":{"commands":[
                {"cmd":"rename-robot","args":{"name":"step0_bot"}},
                {"cmd":"tree","expected_revision":42}
            ]}})",
            ctx);
        CHECK_FALSE(r_batch.ok);
        json rb = json::parse(r_batch.json);
        CHECK(rb["changed"] == true);
        CHECK(rb["result"]["completed"] == 1);
        CHECK(rb["result"]["failed_index"] == 1);
        CHECK(rb["result"]["steps"].size() == 2);
    }

    // POSIX registry cleanup refuses to delete unrelated files pointed to by forged entries.
#ifndef _WIN32
    {
        TempDir runtime_dir("urdf_ipc_forged");
        // Ensure private 0700 mode so listInstances() actually reaches registry entry cleanup.
        REQUIRE(chmod(runtime_dir.path.c_str(), 0700) == 0);
        TempDir victim_dir("urdf_ipc_victim");
        const std::filesystem::path victim_file = victim_dir.path / "important.txt";
        {
            std::ofstream f(victim_file);
            f << "do not delete\n";
        }
        // Create a forged dead-PID registry JSON pointing endpoint at victim_file.
        const std::filesystem::path forged = runtime_dir.path / "99999999.json";
        {
            std::ofstream f(forged);
            f << json{{"protocol", 1},
                      {"instance_id", "deadbeef00000000"},
                      {"pid", 99999999},
                      {"endpoint", victim_file.string()}}
                     .dump();
        }
        (void)ipc::listInstances(runtime_dir.path);
        CHECK(std::filesystem::is_regular_file(victim_file));
    }
#endif
}

TEST_CASE("Command invariants: mimic undo, limits, renames, no-ops, and redo") {
    auto robot = makeSimpleArmRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    // Mimic undo preserves original independent joint position q.
    {
        auto sh = mustJoint(*robot, "shoulder");
        auto el = mustJoint(*robot, "elbow");
        sh->q = 2.0F;
        el->q = 0.5F;
        robot->forwardKinematics();

        ops::JointPatch mim_patch;
        mim_patch.mimic = ops::OptionalPatch<urdf::Mimic>::Set(urdf::Mimic{"shoulder", 1.0F, 0.0F});
        REQUIRE(ops::updateJoint(ctx, "elbow", mim_patch).ok);
        CHECK(el->q == doctest::Approx(2.0F));

        history.undo();
        CHECK_FALSE(el->joint.mimic.has_value());
        CHECK(el->q == doctest::Approx(0.5F));
    }

    // Joint limit update clamps q even when patch.type is unchanged.
    {
        auto sh = mustJoint(*robot, "shoulder");
        sh->q = 2.0F;
        robot->forwardKinematics();

        ops::JointPatch lim_patch;
        lim_patch.type = urdf::Joint::kRevolute;
        lim_patch.limit =
            ops::OptionalPatch<urdf::Limit>::Set(urdf::Limit(-1.0F, 1.0F, 10.0F, 2.0F));
        REQUIRE(ops::updateJoint(ctx, "shoulder", lim_patch).ok);
        CHECK(sh->q == doctest::Approx(1.0F));
    }

    // Identical patches return unchanged without advancing revision.
    {
        const uint64_t rev_before = history.revision();
        ops::JointPatch same_axis;
        same_axis.axis = ops::OptionalPatch<urdf::Axis>::Set(urdf::Axis({0.0F, 1.0F, 0.0F}));
        auto r1 = ops::updateJoint(ctx, "shoulder", same_axis);
        REQUIRE(r1.ok);
        CHECK_FALSE(r1.changed);
        CHECK(history.revision() == rev_before);

        ops::LinkPatch same_box;
        ops::VisualPatchOp vop;
        vop.kind = ops::VisualPatchOp::Kind::kUpdate;
        vop.index = 0;
        vop.geometry = urdf::Geometry(urdf::Box({0.5F, 0.5F, 0.2F}));
        same_box.visuals.push_back(vop);
        auto r2 = ops::updateLink(ctx, "base", same_box);
        REQUIRE(r2.ok);
        CHECK_FALSE(r2.changed);
        CHECK(history.revision() == rev_before);
    }

    // RenameMaterial undo only restores references rewritten by the rename.
    {
        urdf::Material mat_a;
        mat_a.name = "mat_a";
        mat_a.rgba = Vector4{1, 0, 0, 1};
        REQUIRE(ops::addMaterial(ctx, mat_a).ok);

        auto base = mustLink(*robot, "base");
        auto upper = mustLink(*robot, "upper");
        base->link.visual[0].material_name = "mat_a";
        upper->link.visual[0].material_name = "mat_b";

        REQUIRE(ops::renameMaterial(ctx, "mat_a", "mat_b").ok);
        CHECK(base->link.visual[0].material_name == "mat_b");
        CHECK(upper->link.visual[0].material_name == "mat_b");

        history.undo();
        CHECK(base->link.visual[0].material_name == "mat_a");
        CHECK(upper->link.visual[0].material_name == "mat_b");
    }

    // RenameJoint rejects creating a mimic cycle through a previously dangling mimic target.
    {
        auto sh = mustJoint(*robot, "shoulder");
        auto el = mustJoint(*robot, "elbow");
        sh->joint.mimic = urdf::Mimic{"ghost", 1.0F, 0.0F};
        el->joint.mimic = urdf::Mimic{"shoulder", 1.0F, 0.0F};
        auto cyc_res = ops::renameJoint(ctx, "elbow", "ghost");
        CHECK_FALSE(cyc_res.ok);
        CHECK(cyc_res.error.code == "cycle");
        CHECK(el->joint.name == "elbow");
        sh->joint.mimic.reset();
        el->joint.mimic.reset();
    }

    // Missing mesh replacement fails with load_failed and keeps old geometry.
    {
        ops::LinkPatch bad_mesh;
        ops::VisualPatchOp vop;
        vop.kind = ops::VisualPatchOp::Kind::kUpdate;
        vop.index = 0;
        vop.geometry = urdf::Geometry(urdf::Mesh("definitely_missing.stl"));
        bad_mesh.visuals.push_back(vop);
        auto res = ops::updateLink(ctx, "base", bad_mesh);
        CHECK_FALSE(res.ok);
        CHECK(res.error.code == "load_failed");
        CHECK(mustLink(*robot, "base")->link.visual[0].geometry.is<urdf::Box>());
    }

    // Huge finite box (1e21) rejects non-finite derived inertia.
    {
        ops::LinkPatch huge_box;
        ops::VisualPatchOp vop;
        vop.kind = ops::VisualPatchOp::Kind::kUpdate;
        vop.index = 0;
        vop.geometry = urdf::Geometry(urdf::Box({1e21F, 1e21F, 1e21F}));
        huge_box.visuals.push_back(vop);
        REQUIRE(ops::updateLink(ctx, "base", huge_box).ok);
        auto res = ops::computeLinkInertia(ctx, "base", true, 0, 1.0F, /*apply=*/true);
        CHECK_FALSE(res.ok);
        CHECK(res.error.code == "invalid_geometry");
        history.undo();
    }

    // Exception-safe CompoundCommand rollback and rejected redo.
    {
        struct ThrowingCommand : Command {
            CommandResult execute() override { throw std::runtime_error("boom"); }
            void undo() override {}
        };
        const std::string orig_name = robot->getName();
        std::vector<CommandPtr> steps;
        steps.push_back(std::make_shared<UpdatePropertyCommand<std::string>>(
            [robot]() { return &robot->getMutableName(); }, orig_name, "mutated_before_throw"));
        steps.push_back(std::make_shared<ThrowingCommand>());
        CompoundCommand cc(std::move(steps));
        CHECK_THROWS_AS(cc.execute(), std::runtime_error);
        CHECK(robot->getName() == orig_name);

        struct RejectOnRedoCommand : Command {
            int calls = 0;
            CommandResult execute() override {
                if (++calls == 1) return CommandResult::Applied();
                return CommandResult::Rejected("blocked", "cannot redo");
            }
            void undo() override {}
        };
        CommandBuffer buf;
        ops::EditContext c{robot, &buf, Shader{}};
        REQUIRE(buf.executeNow(std::make_shared<RejectOnRedoCommand>()).applied());
        buf.undo();
        auto r = ops::redoSteps(c, 100);
        CHECK_FALSE(r.ok);
        CHECK(r.error.code == "blocked");
        CHECK(buf.canRedo());
    }
}

TEST_CASE("CLI invariants: option ordering, strict JSON, persistence guards, skill install") {
    TempDir dir("urdf_editor_cli_regressions");

    {
        const std::filesystem::path r2d2 =
            std::filesystem::path(URDF_EDITOR_SOURCE_DIR) / "resources" / "r2d2.urdf";
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"get-link", "--link", "base_link", r2d2.string()}, out, err) == 0);
        json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        CHECK(resp["result"]["name"] == "base_link");
    }

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"rename-robot", "--new", "bot", "--dry-run", "--args",
                                R"({"name":"a","name":"b"})"},
                               out, err) == 2);
        CHECK(err.str().find("Duplicate") != std::string::npos);
    }

    // Failed strict validate in batch exits 1 and skips writing -o.
    {
        const std::filesystem::path warn_urdf = dir.path / "warn.urdf";
        {
            std::ofstream f(warn_urdf);
            f << R"(<robot name="w"><link name="base"><inertial><mass value="0"/><inertia ixx="0" iyy="0" izz="0" ixy="0" ixz="0" iyz="0"/></inertial></link></robot>)";
        }
        const std::filesystem::path out_file = dir.path / "should_not_exist.urdf";
        std::istringstream in(R"([{"cmd":"validate","args":{"strict":true}}])");
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"batch", warn_urdf.string(), "--stdin", "-o", out_file.string()},
                               out, err, &in) == 1);
        CHECK_FALSE(std::filesystem::exists(out_file));
    }

    // Persistence guards: -o *.xacro, --new --pose, --in-place on .txt, -o == --patch-file.
    {
        const std::filesystem::path xacro_out = dir.path / "bad.xacro";
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"rename-robot", "--new", "b", "--name", "b2", "-o",
                                xacro_out.string(), "--overwrite"},
                               out, err) == 2);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"tree", "--new", "b", "--pose", "missing.yaml"}, out, err) == 2);
    }
    {
        const std::filesystem::path txt_in = dir.path / "robot.txt";
        {
            std::ofstream f(txt_in);
            f << R"(<robot name="t"><link name="base"/></robot>)";
        }
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"rename-robot", txt_in.string(), "--name", "t2", "--in-place"}, out,
                               err) == 2);
    }
    {
        const std::filesystem::path patch_file = dir.path / "patch.json";
        {
            std::ofstream f(patch_file);
            f << R"({})";
        }
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"update-link", "--new", "b", "--link", "base_link", "--patch-file",
                                patch_file.string(), "-o", patch_file.string(), "--overwrite"},
                               out, err) == 2);
    }

    // skill install protects modified SKILL.md unless --overwrite is passed.
    {
        std::ostringstream out1, err1;
        CHECK(cli::runHeadless({"skill", "install", "--dir", dir.path.string()}, out1, err1) == 0);
        const std::filesystem::path installed = dir.path / "urdf-editor" / "SKILL.md";
        {
            std::ofstream f(installed, std::ios::app);
            f << "\n# custom user note\n";
        }
        std::ostringstream out2, err2;
        CHECK(cli::runHeadless({"skill", "install", "--dir", dir.path.string()}, out2, err2) == 1);
        CHECK(err2.str().find("--overwrite") != std::string::npos);

        std::ostringstream out3, err3;
        CHECK(cli::runHeadless({"skill", "install", "--dir", dir.path.string(), "--overwrite"},
                               out3, err3) == 0);
    }
}

TEST_CASE("Command invariants: empty patches, mimic rename/clone, overflow, batch, schemas") {
    {
        auto robot = makeSimpleArmRobot();
        CommandBuffer history;
        ops::EditContext ctx{robot, &history, Shader{}};

        REQUIRE(ops::renameRobot(ctx, "renamed_temp").ok);
        history.undo();
        REQUIRE(history.canRedo());

        auto pose_res =
            ops::applyPose(*robot, {{"shoulder", 5.0F}}, false, /*clamp_to_limits=*/false);
        REQUIRE(pose_res.ok);
        auto sh = mustJoint(*robot, "shoulder");
        CHECK(sh->q == doctest::Approx(5.0F));

        const uint64_t rev_before = history.revision();
        ops::JointPatch empty_patch;
        auto up = ops::updateJoint(ctx, "shoulder", empty_patch);
        REQUIRE(up.ok);
        CHECK_FALSE(up.changed);
        CHECK(sh->q == doctest::Approx(5.0F));
        CHECK(history.revision() == rev_before);
        CHECK(history.canRedo());
    }

    // RenameJoint undo restores pre-rename position of a previously dangling mimic.
    {
        auto robot = buildRobotChecked(R"(
            <robot name="mimic_rename_bot">
                <link name="base"/><link name="la"/><link name="lb"/><link name="lf"/>
                <joint name="a" type="revolute">
                    <parent link="base"/><child link="la"/>
                    <limit lower="-5" upper="5" effort="10" velocity="1"/>
                </joint>
                <joint name="b" type="revolute">
                    <parent link="base"/><child link="lb"/>
                    <limit lower="-5" upper="5" effort="10" velocity="1"/>
                </joint>
                <joint name="follower" type="revolute">
                    <parent link="base"/><child link="lf"/>
                    <limit lower="-5" upper="5" effort="10" velocity="1"/>
                    <mimic joint="a" multiplier="1" offset="0"/>
                </joint>
            </robot>
        )");
        CommandBuffer history;
        ops::EditContext ctx{robot, &history, Shader{}};

        REQUIRE(ops::applyPose(*robot, {{"a", 1.0F}, {"b", 2.0F}}, false, true).ok);
        auto lf = mustJoint(*robot, "follower");
        CHECK(lf->q == doctest::Approx(1.0F));

        REQUIRE(ops::deleteJoint(ctx, "a").ok);
        CHECK(lf->q == doctest::Approx(1.0F));

        REQUIRE(ops::renameJoint(ctx, "b", "a").ok);
        CHECK(lf->q == doctest::Approx(2.0F));

        history.undo();
        CHECK(lf->q == doctest::Approx(1.0F));
    }

    // Clone subtree cannot introduce a mimic cycle via an existing dangling mimic.
    {
        auto robot = buildRobotChecked(R"(
            <robot name="clone_cycle_bot">
                <link name="base"/><link name="lb"/><link name="la"/>
                <joint name="b" type="revolute">
                    <parent link="base"/><child link="lb"/>
                    <limit lower="-3" upper="3" effort="10" velocity="1"/>
                    <mimic joint="a_copy" multiplier="1" offset="0"/>
                </joint>
                <joint name="a" type="revolute">
                    <parent link="base"/><child link="la"/>
                    <limit lower="-3" upper="3" effort="10" velocity="1"/>
                    <mimic joint="b" multiplier="1" offset="0"/>
                </joint>
            </robot>
        )");
        CommandBuffer history;
        ops::EditContext ctx{robot, &history, Shader{}};

        auto clone_res = ops::cloneSubtree(ctx, "la");
        CHECK_FALSE(clone_res.ok);
        CHECK(clone_res.error.code == "cycle");
        CHECK_FALSE(ops::findJointStrict(*robot, "a_copy").ok);
    }

    // Derived overflow in reparent --preserve-world and mimic multiplier is rejected.
    {
        auto robot = buildRobotChecked(R"(
            <robot name="overflow_bot">
                <link name="base"/><link name="l1"/><link name="l2"/><link name="l3"/>
                <joint name="j1" type="fixed">
                    <parent link="base"/><child link="l1"/>
                    <origin xyz="3e38 0 0" rpy="0 0 0"/>
                </joint>
                <joint name="j2" type="fixed">
                    <parent link="base"/><child link="l2"/>
                    <origin xyz="-3e38 0 0" rpy="0 0 0"/>
                </joint>
                <joint name="j3" type="fixed">
                    <parent link="l1"/><child link="l3"/>
                    <origin xyz="0 0 0" rpy="0 0 0"/>
                </joint>
            </robot>
        )");
        CommandBuffer history;
        ops::EditContext ctx{robot, &history, Shader{}};

        auto rep_res = ops::reparentJoint(ctx, "j3", "l2", /*preserve_world_transform=*/true);
        CHECK_FALSE(rep_res.ok);
        CHECK(rep_res.error.code == "invalid_argument");
    }
    {
        auto robot = makeSimpleArmRobot();
        CommandBuffer history;
        ops::EditContext ctx{robot, &history, Shader{}};

        REQUIRE(ops::applyPose(*robot, {{"shoulder", 2.0F}}, false, false).ok);
        ops::JointPatch big_mimic;
        big_mimic.mimic =
            ops::OptionalPatch<urdf::Mimic>::Set(urdf::Mimic{"shoulder", 3e38F, 0.0F});
        auto up = ops::updateJoint(ctx, "elbow", big_mimic);
        CHECK_FALSE(up.ok);
        CHECK(up.error.code == "invalid_argument");
    }

    // Batch halts by default on failed validation unless stop_on_check_failure is false.
    {
        auto robot = buildRobotChecked(
            R"(<robot name="b"><link name="base"><inertial><mass value="0"/><inertia ixx="0" iyy="0" izz="0" ixy="0" ixz="0" iyz="0"/></inertial></link></robot>)");
        CommandBuffer history;
        ops::EditContext ctx{robot, &history, Shader{}};

        auto dr = agent::executeRequest(
            R"({"cmd":"batch","args":{"commands":[
                {"cmd":"validate","args":{"strict":true}},
                {"cmd":"rename-robot","args":{"name":"should_not_run"}}
            ]}})",
            ctx);
        CHECK_FALSE(dr.ok);
        json resp = json::parse(dr.json);
        CHECK(resp["error"]["code"] == "validation_failed");
        CHECK(resp["result"]["failed_index"] == 0);
        CHECK(resp["result"]["steps"][0]["result"]["valid"] == false);
        CHECK(robot->getName() == "b");

        auto dr_cont = agent::executeRequest(
            R"({"cmd":"batch","args":{"stop_on_check_failure":false,"commands":[
                {"cmd":"validate","args":{"strict":true}},
                {"cmd":"rename-robot","args":{"name":"did_run"}}
            ]}})",
            ctx);
        CHECK(dr_cont.ok);
        CHECK(robot->getName() == "did_run");
    }

    // Atomic no-replace publication refuses to clobber an existing file.
    {
        TempDir dir("urdf_atomic_noreplace");
        const std::filesystem::path target = dir.path / "existing.urdf";
        {
            std::ofstream f(target);
            f << "original content\n";
        }
        auto robot = makeSimpleArmRobot();
        bool exists_conflict = false;
        CHECK_FALSE(
            urdf::exportRobot(*robot, target.string(), /*allow_replace=*/false, &exists_conflict));
        CHECK(exists_conflict);
        std::ifstream verify(target);
        std::ostringstream ss;
        ss << verify.rdbuf();
        CHECK(ss.str() == "original content\n");
    }

    // Empty explicit live save/match/expected-doc rejected; capabilities matches command contracts.
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"live", "save", "-o", ""}, out, err) == 2);
        CHECK(cli::runHeadless({"live", "status", "--match-file", ""}, out, err) == 2);
        CHECK(cli::runHeadless({"live", "status", "--expected-doc", ""}, out, err) == 2);

        auto robot = makeSimpleArmRobot();
        CommandBuffer history;
        ops::EditContext ctx{robot, &history, Shader{}};
        agent::ExecutionHooks hooks;
        hooks.on_save = [](const agent::SaveDocArgs&) {
            agent::HookResult hr;
            hr.ok = true;
            return hr;
        };
        auto save_empty = agent::executeRequest(R"({"cmd":"save","args":{"path":""}})", ctx, hooks);
        CHECK_FALSE(save_empty.ok);
        CHECK(json::parse(save_empty.json)["error"]["code"] == "invalid_argument");

        // Capabilities schema contract check for add-joint and render.
        json cap = json::parse(agent::buildCapabilitiesJson(false));
        const json& aj = cap["command_args"]["add-joint"];
        CHECK(aj.contains("parent"));
        CHECK(aj.contains("name"));
        CHECK(aj.contains("child_link"));
        CHECK(aj.contains("child_visuals"));
        CHECK_FALSE(aj.contains("parent_link"));
        CHECK(cap["command_args"]["render"]["width"] == "int[64..4096]?(default 1024)");

        auto add_dr = agent::executeRequest(
            R"({"cmd":"add-joint","args":{"parent":"base","name":"contract_j","child_link":"contract_l","type":"fixed","child_visuals":[{"geometry":{"type":"box","size":[0.1,0.1,0.1]}}]}})",
            ctx);
        CHECK(add_dr.ok);
    }
}

TEST_CASE("Command and IPC invariants: mimic undo, null guards, overflow, compound rollback") {
    // Undoing CreateJointCommand and CloneSubtreeCommand restores dangling mimic q.
    {
        auto robot = makeSimpleArmRobot();
        CommandBuffer history;
        ops::EditContext ctx{robot, &history, Shader{}};

        const auto leader_spec = makeRevoluteSpec("base", "leader", "leader_link");
        REQUIRE(ops::addJoint(ctx, leader_spec).ok);
        REQUIRE(ops::addJoint(ctx, makeRevoluteSpec("base", "mim", "mim_link",
                                                    urdf::Mimic{"leader", 1.0F, 0.0F}))
                    .ok);

        REQUIRE(ops::applyPose(*robot, {{"leader", 1.0F}}).ok);
        auto mim_node = mustJoint(*robot, "mim");
        CHECK(mim_node->q == doctest::Approx(1.0F));

        REQUIRE(ops::deleteJoint(ctx, "leader").ok);
        CHECK(mim_node->q == doctest::Approx(1.0F));

        REQUIRE(ops::addJoint(ctx, leader_spec).ok);
        CHECK(mim_node->q == doctest::Approx(0.0F));
        REQUIRE(history.canUndo());
        history.undo();
        CHECK(mim_node->q == doctest::Approx(1.0F));

        REQUIRE(ops::addJoint(ctx, makeRevoluteSpec("base", "arm", "arm_link")).ok);
        // Point 'mim' at "arm_copy" (the name CloneSubtreeCommand will generate).
        mim_node->joint.mimic = urdf::Mimic{"arm_copy", 1.0F, 0.0F};
        mim_node->q = 1.0F;
        REQUIRE(ops::cloneSubtree(ctx, "arm_link").ok);
        CHECK(mim_node->q == doctest::Approx(0.0F));
        REQUIRE(history.canUndo());
        history.undo();
        CHECK(mim_node->q == doctest::Approx(1.0F));
    }

    // Explicit JSON null on save.path, expected_document_id, and expected_revision is rejected.
    {
        auto robot = makeSimpleArmRobot();
        CommandBuffer history;
        ops::EditContext ctx{robot, &history, Shader{}};
        agent::ExecutionHooks hooks;
        hooks.get_document_id = []() { return std::string("doc-1"); };
        hooks.get_document_revision = [&]() { return history.revision(); };
        hooks.on_save = [](const agent::SaveDocArgs&) {
            agent::HookResult hr;
            hr.ok = true;
            return hr;
        };

        CHECK(expectRequestError(R"({"cmd":"save","args":{"path":null}})", ctx, hooks) ==
              "invalid_argument");
        CHECK(expectRequestError(R"({"cmd":"status","expected_document_id":null,"args":{}})", ctx,
                                 hooks) == "invalid_argument");
        CHECK(expectRequestError(R"({"cmd":"status","expected_revision":null,"args":{}})", ctx,
                                 hooks) == "invalid_argument");
    }

    // Consecutive translation overflow, large-coordinate bounds midpoint, and mimic overflow.
    {
        auto robot = makeSimpleArmRobot();
        CommandBuffer history;
        ops::EditContext ctx{robot, &history, Shader{}};

        ops::AddJointSpec j1;
        j1.parent_link = "base";
        j1.joint_name = "far1";
        j1.child_link = "far1_link";
        j1.type = urdf::Joint::kFixed;
        j1.origin = urdf::Origin({3e38F, 0.0F, 0.0F}, {0.0F, 0.0F, 0.0F});
        REQUIRE(ops::addJoint(ctx, j1).ok);

        ops::AddJointSpec j2 = j1;
        j2.parent_link = "far1_link";
        j2.joint_name = "far2";
        j2.child_link = "far2_link";
        auto j2_res = ops::addJoint(ctx, j2);
        CHECK_FALSE(j2_res.ok);
        CHECK(j2_res.error.code == "invalid_argument");
        CHECK_FALSE(ops::findJointStrict(*robot, "far2").ok);

        ops::LinkPatch lp;
        ops::VisualPatchOp add_sph;
        add_sph.kind = ops::VisualPatchOp::Kind::kAppend;
        add_sph.geometry = urdf::Geometry{urdf::Sphere{1.0F}};
        lp.visuals.push_back(add_sph);
        REQUIRE(ops::updateLink(ctx, "far1_link", lp).ok);
        auto b = ops::computeBounds(*robot, "far1_link");
        REQUIRE(b.ok);
        const auto& bounds = requireOpt(b.value);
        CHECK(bounds.valid);
        CHECK(std::isfinite(bounds.center.x));
        CHECK(bounds.center.x == doctest::Approx(3e38F));

        auto far1_link = mustLink(*robot, "far1_link");
        far1_link->w_T_l.m12 = std::numeric_limits<float>::infinity();
        const auto msgs = robot->validate();
        bool found_nonfinite_err = false;
        for (const auto& m : msgs) {
            if (m.level == urdf::ValidationMessage::kError &&
                m.message.find("non-finite") != std::string::npos) {
                found_nonfinite_err = true;
            }
        }
        CHECK(found_nonfinite_err);
        CHECK_FALSE(ops::getLinkTransform(*robot, "far1_link").ok);
        robot->forwardKinematics();

        auto shoulder = mustJoint(*robot, "shoulder");
        shoulder->q = 1e30F;
        auto elbow = mustJoint(*robot, "elbow");
        elbow->joint.mimic = urdf::Mimic{"dangling_big", 1e20F, 0.0F};
        const auto ren_res = ops::renameJoint(ctx, "shoulder", "dangling_big");
        CHECK_FALSE(ren_res.ok);
        CHECK(ren_res.error.code == "invalid_argument");
        CHECK(shoulder->joint.name == "shoulder");
    }

    // CompoundCommand rolls back a child UpdatePropertyCommand that mutates before throwing.
    {
        int a = 1;
        int b = 2;
        std::vector<CommandPtr> steps;
        steps.push_back(std::make_shared<UpdatePropertyCommand<int>>(a, 1, 10));
        steps.push_back(std::make_shared<UpdatePropertyCommand<int>>(
            b, 2, 20, []() { throw std::runtime_error("boom after mutate"); }));
        auto compound = std::make_shared<CompoundCommand>(std::move(steps));
        CHECK_THROWS_AS(compound->execute(), std::runtime_error);
        CHECK(a == 1);
        CHECK(b == 2);
    }

    // Live IPC status probe returning invalid JSON must not mark instance reachable.
    {
        TempDir runtime_dir("urdf_bad");
        ipc::BridgeServer server;
        std::string start_err;
        INFO("start_err: " << start_err);
        REQUIRE(server.start(start_err, runtime_dir.path));
        server.updateMetadata("/tmp/stale.urdf", "", "stale_bot");

        std::atomic<bool> stop_polling{false};
        std::thread server_thread([&]() {
            while (!stop_polling.load()) {
                server.poll([&](const std::string&) { return std::string("not-valid-json"); });
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        });
        ThreadJoiner joiner{stop_polling, server_thread};

        const auto instances = ipc::listInstances(runtime_dir.path);
        REQUIRE(instances.size() == 1);
        CHECK_FALSE(instances[0].reachable);
        const auto res = ipc::resolveTargetInstance(
            std::nullopt, std::optional<std::string>("/tmp/stale.urdf"), runtime_dir.path);
        CHECK_FALSE(res.ok);
        CHECK(res.error_code == "connection_failed");
    }
}

TEST_CASE("Headless render CLI routing, flag validation, and overwrite guards") {
    auto shouldHeadless = [](std::vector<std::string> args) {
        std::vector<char*> argv;
        argv.reserve(args.size());
        for (auto& s : args) argv.push_back(s.data());
        return cli::shouldRunHeadless(static_cast<int>(argv.size()), argv.data());
    };

    // --agent-bridge --headless routes to App (hidden bridge), whereas bare --headless errors in
    // CLI.
    CHECK_FALSE(shouldHeadless({"urdf-editor", "--agent-bridge", "--headless", "bot.urdf"}));
    CHECK(shouldHeadless({"urdf-editor", "--headless", "bot.urdf"}));
    CHECK(shouldHeadless({"urdf-editor", "render", "bot.urdf", "-o", "out.png"}));

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"--headless"}, out, err) == 2);
        CHECK(err.str().find("--agent-bridge") != std::string::npos);
    }

    TempDir dir("urdf_hrender");
    const std::filesystem::path urdf_path = dir.path / "bot.urdf";
    const std::filesystem::path pose_path = dir.path / "pose.yaml";
    const std::filesystem::path existing_png = dir.path / "existing.png";
    {
        auto robot = makeSimpleArmRobot();
        REQUIRE(urdf::exportRobot(*robot, urdf_path.string()));
        std::ofstream pf(pose_path);
        pf << "shoulder: 0.25\n";
        std::ofstream ef(existing_png);
        ef << "existing png bytes";
    }

    // --in-place and --dry-run are rejected on standalone render.
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"render", urdf_path.string(), "-o", (dir.path / "a.png").string(), "--in-place"},
                  out, err) == 2);
        CHECK(cli::runHeadless(
                  {"render", urdf_path.string(), "-o", (dir.path / "a.png").string(), "--dry-run"},
                  out, err) == 2);
    }

    // Refuses to overwrite the input URDF or pose YAML even with --overwrite (pure-CPU check).
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"render", urdf_path.string(), "-o", urdf_path.string(), "--overwrite"}, out,
                  err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == false);
        CHECK(resp["error"]["code"] == "invalid_argument");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"render", urdf_path.string(), "--pose", pose_path.string(), "-o",
                                pose_path.string(), "--overwrite"},
                               out, err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == false);
        CHECK(resp["error"]["code"] == "invalid_argument");
    }

    // Existing destination without --overwrite and invalid view/overlays/size fail before GL init.
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"render", urdf_path.string(), "-o", existing_png.string()}, out,
                               err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["error"]["code"] == "file_exists");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"render", urdf_path.string(), "-o", (dir.path / "x.png").string(),
                                "--view", "bogus"},
                               out, err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["error"]["code"] == "invalid_argument");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"render", urdf_path.string(), "-o", (dir.path / "x.png").string(),
                                "--overlays", "bogus"},
                               out, err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["error"]["code"] == "invalid_argument");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"render", urdf_path.string(), "-o", (dir.path / "x.png").string(),
                                "--size", "16x16"},
                               out, err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["error"]["code"] == "invalid_argument");
    }

    // New render camera options reject invalid ranges/combinations before GL init.
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"render", urdf_path.string(), "-o", (dir.path / "x.png").string(),
                                "--margin", "0.5"},
                               out, err) == 1);
        CHECK(json::parse(out.str())["error"]["code"] == "invalid_argument");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"render", urdf_path.string(), "-o", (dir.path / "x.png").string(),
                                "--persp", "--ortho-height", "1.5"},
                               out, err) == 1);
        CHECK(json::parse(out.str())["error"]["code"] == "invalid_argument");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"render", urdf_path.string(), "-o", (dir.path / "x.png").string(),
                                "--ortho", "--fov", "35"},
                               out, err) == 1);
        CHECK(json::parse(out.str())["error"]["code"] == "invalid_argument");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"render", urdf_path.string(), "-o", (dir.path / "x.png").string(),
                                "--bg", "#ZZZZZZ"},
                               out, err) == 1);
        CHECK(json::parse(out.str())["error"]["code"] == "invalid_argument");
    }
}

TEST_CASE("Capabilities nested types, batch summary, and headless output_written/check_passed") {
    // 1. Capabilities advertises nested types, camera axes, exit codes, and new render/batch args.
    const json cap = json::parse(agent::buildCapabilitiesJson(false));
    REQUIRE(cap.contains("types"));
    CHECK(cap["types"]["geometry"].contains("box"));
    CHECK(cap["types"]["geometry"].contains("cylinder"));
    CHECK(cap["types"]["geometry"].contains("sphere"));
    CHECK(cap["types"]["geometry"].contains("mesh"));
    CHECK(cap["types"]["visual_patch_op"]["op"] == "append|update|remove");
    CHECK(cap["units"]["default_root_link"] == "base_link");
    CHECK(cap.contains("camera_axes"));
    CHECK(cap.contains("exit_codes"));
    CHECK(cap["command_args"]["render"].contains("ortho_height"));
    CHECK(cap["command_args"]["render"].contains("fov_deg"));
    CHECK(cap["command_args"]["render"].contains("margin"));
    CHECK(cap["command_args"]["render"].contains("background"));
    CHECK(cap["command_args"]["batch"].contains("summary"));

    // 2. Batch --summary omits bulky mutation results while preserving check results.
    TempDir dir("urdf_ux_batch");
    const std::filesystem::path batch_file = dir.path / "build.json";
    const std::filesystem::path out_urdf = dir.path / "out.urdf";
    {
        std::ofstream f(batch_file);
        f << R"({"commands":[
            {"cmd":"rename-robot","args":{"name":"sum_bot"}},
            {"cmd":"update-link","args":{"link":"base_link","patch":{"visuals":[{"op":"append","geometry":{"type":"box","size":[0.2,0.2,0.2]}}]}}},
            {"cmd":"validate","args":{"strict":true}}
        ]})";
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"batch", "--new", "--file", batch_file.string(), "--summary", "--dry-run"}, out,
                  err) == 0);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        CHECK(resp["output_written"] == false);
        CHECK(resp["check_passed"] == true);
        const auto& steps = resp["result"]["steps"];
        REQUIRE(steps.size() == 3);
        CHECK_FALSE(steps[0].contains("result"));
        CHECK_FALSE(steps[1].contains("result"));
        CHECK(steps[2].contains("result"));
        CHECK(steps[2]["result"]["valid"] == true);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"batch", "--new", "--file", batch_file.string(), "--summary", "-o",
                                out_urdf.string()},
                               out, err) == 0);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        CHECK(resp["output_written"] == true);
        CHECK(resp["check_passed"] == true);
        CHECK(std::filesystem::exists(out_urdf));
    }

    // 3. Failed batch reports output_written: false and does not create the destination file.
    const std::filesystem::path bad_batch = dir.path / "bad.json";
    const std::filesystem::path bad_out = dir.path / "should_not_exist.urdf";
    {
        std::ofstream f(bad_batch);
        f << R"({"commands":[
            {"cmd":"rename-robot","args":{"name":"partial"}},
            {"cmd":"update-link","args":{"link":"base_link","patch":{"visuals":[{"op":"add"}]}}}
        ]})";
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"batch", "--new", "--file", bad_batch.string(), "-o", bad_out.string()}, out,
                  err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == false);
        CHECK(resp["output_written"] == false);
        CHECK_FALSE(std::filesystem::exists(bad_out));
    }

    // 4. Failed semantic check reports ok: true, check_passed: false with exit 1.
    const std::filesystem::path warn_urdf = dir.path / "warn.urdf";
    {
        std::ofstream f(warn_urdf);
        f << R"(<robot name="w"><link name="base_link"><inertial><mass value="0"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link></robot>)";
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"validate", warn_urdf.string(), "--strict"}, out, err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        CHECK(resp["check_passed"] == false);
    }
}

TEST_CASE("Self-collision penetration JSON diagnostics and multi-view render validation") {
    const json cap = json::parse(agent::buildCapabilitiesJson(false));
    CHECK(cap["command_args"]["render"].contains("views"));

    TempDir dir("urdf_mv_col");
    const std::filesystem::path col_urdf = dir.path / "col.urdf";
    {
        std::ofstream f(col_urdf);
        f << R"(
            <robot name="col_bot">
                <link name="base"/>
                <link name="a">
                    <collision><geometry><box size="1 1 1"/></geometry></collision>
                </link>
                <link name="b">
                    <collision><geometry><box size="1 1 1"/></geometry></collision>
                </link>
                <joint name="ja" type="fixed">
                    <parent link="base"/><child link="a"/>
                    <origin xyz="0 0 0"/>
                </joint>
                <joint name="jb" type="fixed">
                    <parent link="base"/><child link="b"/>
                    <origin xyz="0.8 0 0"/>
                </joint>
            </robot>
        )";
    }

    // 1. self-collision JSON includes pairs AND rich contacts diagnostics.
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"self-collision", col_urdf.string()}, out, err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        CHECK(resp["check_passed"] == false);
        CHECK(resp["result"]["count"] == 1);
        REQUIRE(resp["result"]["contacts"].is_array());
        REQUIRE(resp["result"]["contacts"].size() == 1);
        const auto& c = resp["result"]["contacts"][0];
        CHECK(c["link_a"] == "a");
        CHECK(c["link_b"] == "b");
        CHECK(c["collision_index_a"] == 0);
        CHECK(c["collision_index_b"] == 0);
        CHECK(c["penetration_depth"].get<float>() == doctest::Approx(0.2F).epsilon(1e-3));
        CHECK(c["normal"][0].get<float>() == doctest::Approx(1.0F).epsilon(1e-3));
        CHECK(c["normal"][1].get<float>() == doctest::Approx(0.0F).epsilon(1e-3));
        CHECK(c["normal"][2].get<float>() == doctest::Approx(0.0F).epsilon(1e-3));
        CHECK(c["contact_point"][0].get<float>() == doctest::Approx(0.4F).epsilon(1e-3));
    }

    // 2. Multi-view render pure-CPU validation checks (reject bad inputs before GL init).
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"render", col_urdf.string(), "-o", (dir.path / "s.png").string(),
                                "--views", "iso,bogus"},
                               out, err) == 1);
        CHECK(json::parse(out.str())["error"]["code"] == "invalid_argument");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"render", col_urdf.string(), "-o", (dir.path / "s.png").string(),
                                "--views", "iso,front,iso"},
                               out, err) == 1);
        CHECK(json::parse(out.str())["error"]["code"] == "invalid_argument");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"render", col_urdf.string(), "-o", (dir.path / "s.png").string(),
                                "--views", "iso,front", "--eye", "1,1,1"},
                               out, err) == 1);
        CHECK(json::parse(out.str())["error"]["code"] == "invalid_argument");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"render", col_urdf.string(), "-o", (dir.path / "s.png").string(),
                                "--views", "iso,front", "--view", "back"},
                               out, err) == 1);
        CHECK(json::parse(out.str())["error"]["code"] == "invalid_argument");
    }
    {
        // 2x2 contact sheet with 2500x2500 tiles -> 5000x5000 exceeds kMaxRenderDim (4096).
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"render", col_urdf.string(), "-o", (dir.path / "s.png").string(),
                                "--views", "iso,front,right,back", "--size", "2500x2500"},
                               out, err) == 1);
        CHECK(json::parse(out.str())["error"]["code"] == "invalid_argument");
    }
    {
        // Template mode refuses non-.png output extension.
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"render", col_urdf.string(), "-o",
                                (dir.path / "out_{view}.jpg").string(), "--views", "iso,front"},
                               out, err) == 1);
        CHECK(json::parse(out.str())["error"]["code"] == "invalid_argument");
    }
    {
        // Template mode checks file_exists across every expanded path before rendering.
        const std::filesystem::path existing = dir.path / "out_front.png";
        {
            std::ofstream f(existing);
            f << "existing";
        }
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"render", col_urdf.string(), "-o",
                                (dir.path / "out_{view}.png").string(), "--views", "iso,front"},
                               out, err) == 1);
        CHECK(json::parse(out.str())["error"]["code"] == "file_exists");
    }
}

TEST_CASE("Render dry-run guards, pure-CPU framing/clipping, summary inspect, and GL integration") {
    TempDir dir("urdf_render_hardening");
    const std::filesystem::path urdf_path = dir.path / "bot.urdf";
    {
        std::ofstream f(urdf_path);
        f << R"(
            <robot name="bot">
                <link name="base_link">
                    <visual><geometry><box size="0.4 0.6 1.0"/></geometry></visual>
                    <collision><geometry><box size="0.4 0.6 1.0"/></geometry></collision>
                </link>
            </robot>
        )";
    }

    // 1. P0: --dry-run refuses PNG writes in both raw 'request' and 'batch' steps.
    const std::filesystem::path existing_png = dir.path / "keep.png";
    {
        std::ofstream f(existing_png);
        f << "DO_NOT_OVERWRITE";
    }
    {
        std::ostringstream out, err;
        const std::string raw_req =
            json{{"cmd", "render"},
                 {"args", {{"output", existing_png.string()}, {"overwrite", true}}}}
                .dump();
        CHECK(cli::runHeadless({"request", urdf_path.string(), "--dry-run", "--json", raw_req}, out,
                               err) == 2);
    }
    {
        const std::filesystem::path batch_file = dir.path / "dry_render_batch.json";
        {
            std::ofstream f(batch_file);
            f << json{
                {"commands",
                 json::array({
                     {{"cmd", "rename-robot"}, {"args", {{"name", "x"}}}},
                     {{"cmd", "render"},
                      {"args", {{"output", existing_png.string()}, {"overwrite", true}}}},
                 })}}.dump();
        }
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"batch", urdf_path.string(), "--file", batch_file.string(), "--dry-run"}, out,
                  err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == false);
        CHECK(resp["output_written"] == false);
        CHECK(resp["error"]["code"] == "dry_run");
        std::ifstream verify_in(existing_png);
        std::string content;
        std::getline(verify_in, content);
        CHECK(content == "DO_NOT_OVERWRITE");
    }

    // 2. Batch --summary preserves read-only inspect results while omitting mutation payloads,
    // and stop-on-failure validation failure reports check_passed: false.
    {
        const std::filesystem::path batch_file = dir.path / "sum_inspect.json";
        {
            std::ofstream f(batch_file);
            f << R"({"commands":[
                {"cmd":"rename-robot","args":{"name":"renamed"}},
                {"cmd":"tree"},
                {"cmd":"get-link","args":{"link":"base_link"}},
                {"cmd":"compute-inertia","args":{"link":"base_link","from":"visual","index":0,"mass":2.0}}
            ]})";
        }
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"batch", urdf_path.string(), "--file", batch_file.string(),
                                "--summary", "--dry-run"},
                               out, err) == 0);
        const json resp = json::parse(out.str());
        const auto& steps = resp["result"]["steps"];
        REQUIRE(steps.size() == 4);
        CHECK_FALSE(steps[0].contains("result"));
        CHECK(steps[1].contains("result"));
        CHECK(steps[1]["result"]["robot"] == "renamed");
        CHECK(steps[2].contains("result"));
        CHECK(steps[2]["result"]["name"] == "base_link");
        CHECK(steps[3].contains("result"));
        CHECK(steps[3]["result"].contains("inertial"));
        CHECK(steps[3]["result"]["applied"] == false);
    }
    {
        const std::filesystem::path warn_urdf = dir.path / "warn_batch.urdf";
        {
            std::ofstream f(warn_urdf);
            f << R"(<robot name="w"><link name="base_link"><inertial><mass value="0"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link></robot>)";
        }
        const std::filesystem::path batch_file = dir.path / "fail_check.json";
        {
            std::ofstream f(batch_file);
            f << R"({"commands":[
                {"cmd":"rename-robot","args":{"name":"w2"}},
                {"cmd":"validate","args":{"strict":true}}
            ]})";
        }
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"batch", warn_urdf.string(), "--file", batch_file.string(), "--dry-run"}, out,
                  err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == false);
        CHECK(resp["error"]["code"] == "validation_failed");
        REQUIRE(resp.contains("check_passed"));
        CHECK(resp["check_passed"] == false);
    }

    // 3. Pure-CPU prepareRenderRequest: far-plane clipping, auto-extended clip planes for large
    // ortho_height, shared ortho scale, ambiguous arg rejection, directory & duplicate template
    // destination rejection.
    auto built = urdf::buildRobot(urdf_path.string().c_str());
    REQUIRE(built.value.has_value());
    urdf::RobotPtr robot = *built.value;
    robot->forwardKinematics();

    {
        agent::RenderSceneArgs args;
        args.output = (dir.path / "ortho_big.png").string();
        args.projection = "ortho";
        args.ortho_height = 600.0F;
        render::PreparedRender prep;
        CHECK_FALSE(render::prepareRenderRequest(robot, args, prep).has_value());
        REQUIRE(prep.views.size() == 1);
        CHECK(prep.views[0].far_clip > 1200.0);
        CHECK_FALSE(prep.views[0].framing.clipped);
    }
    {
        agent::RenderSceneArgs args;
        args.output = (dir.path / "far_eye.png").string();
        args.eye = Vector3{2000.0F, 0.0F, 0.0F};
        args.target = Vector3{0.0F, 0.0F, 0.0F};
        render::PreparedRender prep;
        CHECK_FALSE(render::prepareRenderRequest(robot, args, prep).has_value());
        REQUIRE(prep.views.size() == 1);
        CHECK(prep.views[0].framing.clipped);
        CHECK(std::find(prep.views[0].framing.clipped_edges.begin(),
                        prep.views[0].framing.clipped_edges.end(),
                        "far") != prep.views[0].framing.clipped_edges.end());
    }
    {
        agent::RenderSceneArgs args;
        args.output = (dir.path / "sheet.png").string();
        args.views = std::vector<std::string>{"iso", "front", "right", "back"};
        args.projection = "ortho";
        render::PreparedRender prep;
        CHECK_FALSE(render::prepareRenderRequest(robot, args, prep).has_value());
        CHECK(prep.mode == render::RenderMode::kContactSheet);
        CHECK(prep.grid_cols == 2);
        CHECK(prep.grid_rows == 2);
        CHECK(prep.tile_width == 640);
        CHECK(prep.tile_height == 480);
        REQUIRE(prep.views.size() == 4);
        for (size_t i = 1; i < prep.views.size(); ++i) {
            CHECK(prep.views[i].cam.fovy == doctest::Approx(prep.views[0].cam.fovy));
        }
    }
    {
        // Reject ambiguous target without eye and view with eye.
        agent::RenderSceneArgs args;
        args.output = (dir.path / "a.png").string();
        args.target = Vector3{0.0F, 0.0F, 0.0F};
        render::PreparedRender prep;
        auto err = render::prepareRenderRequest(robot, args, prep);
        REQUIRE(err.has_value());
        CHECK(err->error_code == "invalid_argument");

        args.eye = Vector3{2.0F, 0.0F, 0.0F};
        args.explicit_view = true;
        err = render::prepareRenderRequest(robot, args, prep);
        REQUIRE(err.has_value());
        CHECK(err->error_code == "invalid_argument");
    }
    {
        // Reject directory destination even with overwrite=true, and duplicate resolved templates.
        const std::filesystem::path dir_as_png = dir.path / "subdir.png";
        std::filesystem::create_directory(dir_as_png);
        agent::RenderSceneArgs args;
        args.output = dir_as_png.string();
        args.overwrite = true;
        render::PreparedRender prep;
        auto err = render::prepareRenderRequest(robot, args, prep);
        REQUIRE(err.has_value());
        CHECK(err->error_code == "invalid_argument");

        agent::RenderSceneArgs dup_args;
        dup_args.output = (dir.path / "{view}" / ".." / "same.png").string();
        dup_args.views = std::vector<std::string>{"iso", "front"};
        err = render::prepareRenderRequest(robot, dup_args, prep);
        REQUIRE(err.has_value());
        CHECK(err->error_code == "invalid_argument");
    }

    // 4. Real OpenGL integration test (skips ONLY when no display backend is available).
    {
        render::HeadlessRenderSession session;
        auto gl_built = urdf::buildRobot(urdf_path.string().c_str());
        REQUIRE(gl_built.value.has_value());
        urdf::RobotPtr gl_robot = *gl_built.value;
        gl_robot->forwardKinematics();
        const uint64_t pose_rev_before = gl_robot->poseRevision();

        agent::RenderSceneArgs sheet_args;
        sheet_args.output = (dir.path / "alpha_sheet.png").string();
        sheet_args.views = std::vector<std::string>{"iso", "front", "right", "back"};
        sheet_args.projection = "ortho";
        sheet_args.width = 160;
        sheet_args.height = 120;
        sheet_args.explicit_size = true;
        sheet_args.background = Color{0, 0, 0, 0};
        sheet_args.overlays = std::vector<std::string>{"xray"};
        const agent::HookResult hr = session.render(gl_robot, sheet_args);
        if (!hr.ok && hr.error_code == "gl_unavailable") {
            // Displayless CI host without Xvfb: skip GL-only assertions cleanly.
        } else {
            REQUIRE(hr.ok);
            CHECK(hr.wrote_files);
            // Default auto-SSAA enables 2x supersampling when 2*tile <= 4096.
            const json sheet_meta = json::parse(hr.result_json);
            CHECK(sheet_meta["supersample"] == 2);
            // Read-only render must not advance pose_revision.
            CHECK(gl_robot->poseRevision() == pose_rev_before);
            Image img = LoadImage(sheet_args.output.c_str());
            REQUIRE(img.data != nullptr);
            CHECK(img.width == 320);
            CHECK(img.height == 240);
            // Uncovered corner inside first tile must stay transparent (alpha == 0).
            const Color bg_px = GetImageColor(img, 155, 115);
            CHECK(bg_px.a == 0);
            // Straight-alpha X-ray robot pixels must retain bright un-premultiplied RGB + alpha.
            const Color center_px = GetImageColor(img, 80, 60);
            CHECK(center_px.a >= 70);
            CHECK(center_px.r >= 100);
            UnloadImage(img);

            // Translucent 50%-alpha red material over transparent black must keep ~50% alpha
            // (not squared 25% alpha) and un-premultiplied bright red RGB.
            const std::filesystem::path trans_urdf = dir.path / "trans.urdf";
            {
                std::ofstream f(trans_urdf);
                f << R"(
                    <robot name="trans">
                        <material name="half_red"><color rgba="1 0 0 0.5"/></material>
                        <link name="base_link">
                            <visual>
                                <geometry><box size="1 1 1"/></geometry>
                                <material name="half_red"/>
                            </visual>
                        </link>
                    </robot>
                )";
            }
            auto trans_built = urdf::buildRobot(trans_urdf.string().c_str());
            REQUIRE(trans_built.value.has_value());
            urdf::RobotPtr trans_robot = *trans_built.value;
            trans_robot->forwardKinematics();
            agent::RenderSceneArgs trans_args;
            trans_args.output = (dir.path / "trans.png").string();
            trans_args.view = "front";
            trans_args.width = 128;
            trans_args.height = 128;
            trans_args.explicit_size = true;
            trans_args.background = Color{0, 0, 0, 0};
            trans_args.overlays = std::vector<std::string>{"visuals"};
            const agent::HookResult hr_trans = session.render(trans_robot, trans_args);
            REQUIRE(hr_trans.ok);
            Image timg = LoadImage(trans_args.output.c_str());
            REQUIRE(timg.data != nullptr);
            const Color tpx = GetImageColor(timg, 64, 64);
            CHECK(tpx.a >= 110);
            CHECK(tpx.r >= 120);
            UnloadImage(timg);

            // Second render with different dimensions tests FBO resize + '{view}' template files
            // and explicit supersample=false (1x).
            agent::RenderSceneArgs files_args;
            files_args.output = (dir.path / "view_{view}.png").string();
            files_args.views = std::vector<std::string>{"front", "right"};
            files_args.width = 128;
            files_args.height = 96;
            files_args.explicit_size = true;
            files_args.supersample = false;
            const agent::HookResult hr2 = session.render(gl_robot, files_args);
            REQUIRE(hr2.ok);
            const json files_meta = json::parse(hr2.result_json);
            CHECK(files_meta["supersample"] == 1);
            CHECK(std::filesystem::exists(dir.path / "view_front.png"));
            CHECK(std::filesystem::exists(dir.path / "view_right.png"));
        }
    }
}

TEST_CASE("Multi-shape compute-inertia, min-tested-pairs, supersample policy, and add-compound") {
    // 1. Capabilities advertises all four new features.
    const json cap = json::parse(agent::buildCapabilitiesJson(false));
    CHECK(cap["command_args"]["compute-inertia"].contains("indices"));
    CHECK(cap["command_args"]["compute-inertia"].contains("all"));
    CHECK(cap["command_args"]["compute-inertia"].contains("mass_fractions"));
    CHECK(cap["command_args"]["self-collision"].contains("min_tested_pairs"));
    CHECK(cap["command_args"]["render"].contains("supersample"));
    CHECK(cap["command_args"].contains("add-compound"));
    CHECK(cap["types"]["compound_shape"].contains("capsule"));
    CHECK(cap["types"]["compound_shape"].contains("rounded_box"));
    CHECK(cap["types"]["compound_shape"].contains("label"));

    TempDir dir("urdf_four_features");

    // 2. Multi-shape compute-inertia via CLI (--all, --indices, --mass-fractions, validation).
    const std::filesystem::path two_box_urdf = dir.path / "two_box.urdf";
    {
        std::ofstream f(two_box_urdf);
        f << R"(
            <robot name="two_box">
                <link name="base_link">
                    <collision>
                        <origin xyz="-1 0 0"/>
                        <geometry><box size="0.2 0.2 0.2"/></geometry>
                    </collision>
                    <collision>
                        <origin xyz="1 0 0"/>
                        <geometry><box size="0.2 0.2 0.2"/></geometry>
                    </collision>
                </link>
            </robot>
        )";
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"compute-inertia", two_box_urdf.string(), "--link", "base_link",
                                "--from", "collision", "--all", "--mass", "4.0"},
                               out, err) == 0);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        CHECK(resp["result"]["weighting"] == "volume");
        CHECK(resp["result"]["used_indices"] == json::array({0, 1}));
        CHECK(resp["result"]["inertial"]["origin"]["xyz"][0].get<float>() ==
              doctest::Approx(0.0F).epsilon(1e-4));
        // Combined Iyy = 4*(0.2^2+0.2^2)/12 + 4*1^2
        CHECK(resp["result"]["inertial"]["inertia"]["iyy"].get<float>() ==
              doctest::Approx(4.0F * 0.08F / 12.0F + 4.0F).epsilon(1e-4));
    }
    {
        const std::filesystem::path applied_out = dir.path / "applied_inertia.urdf";
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"compute-inertia", two_box_urdf.string(), "--link", "base_link", "--from",
                   "collision", "--indices", "0,1", "--mass", "4.0", "--mass-fractions",
                   "0.75,0.25", "--apply", "-o", applied_out.string()},
                  out, err) == 0);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        CHECK(resp["output_written"] == true);
        CHECK(resp["result"]["weighting"] == "mass_fractions");
        CHECK(resp["result"]["inertial"]["origin"]["xyz"][0].get<float>() ==
              doctest::Approx(-0.5F).epsilon(1e-4));
    }
    // Mutually exclusive / duplicate / bad mass_fractions / trailing comma rejections.
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"compute-inertia", two_box_urdf.string(), "--link", "base_link",
                                "--from", "collision", "--all", "--index", "0", "--mass", "1.0"},
                               out, err) == 1);
        CHECK(json::parse(out.str())["error"]["code"] == "invalid_argument");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"compute-inertia", two_box_urdf.string(), "--link", "base_link",
                                "--from", "collision", "--indices", "0,0", "--mass", "1.0"},
                               out, err) == 1);
        CHECK(json::parse(out.str())["error"]["code"] == "invalid_argument");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"compute-inertia", two_box_urdf.string(), "--link", "base_link", "--from",
                   "collision", "--indices", "0,1", "--mass", "1.0", "--mass-fractions", "0.4,0.4"},
                  out, err) == 1);
        CHECK(json::parse(out.str())["error"]["code"] == "invalid_argument");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"compute-inertia", two_box_urdf.string(), "--link", "base_link",
                                "--indices", "0,1,", "--mass", "1.0"},
                               out, err) == 2);
    }

    // 3. self-collision --min-tested-pairs (standalone + batch stop_on_check_failure).
    const std::filesystem::path sep_urdf = dir.path / "sep.urdf";
    {
        std::ofstream f(sep_urdf);
        f << R"(
            <robot name="sep_bot">
                <link name="base"/>
                <link name="a"><collision><geometry><box size="0.2 0.2 0.2"/></geometry></collision></link>
                <link name="b"><collision><geometry><box size="0.2 0.2 0.2"/></geometry></collision></link>
                <joint name="ja" type="fixed"><parent link="base"/><child link="a"/><origin xyz="-1 0 0"/></joint>
                <joint name="jb" type="fixed"><parent link="base"/><child link="b"/><origin xyz="1 0 0"/></joint>
            </robot>
        )";
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"self-collision", sep_urdf.string(), "--min-tested-pairs", "1"},
                               out, err) == 0);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        CHECK(resp["check_passed"] == true);
        CHECK(resp["result"]["collision_free"] == true);
        CHECK(resp["result"]["meets_min_tested_pairs"] == true);
        CHECK(resp["result"]["min_tested_pairs"] == 1);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"self-collision", sep_urdf.string(), "--min-tested-pairs", "2"},
                               out, err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        CHECK(resp["check_passed"] == false);
        CHECK(resp["result"]["collision_free"] == true);
        CHECK(resp["result"]["meets_min_tested_pairs"] == false);
        CHECK(resp["result"]["coverage"]["tested_pairs"] == 1);
    }
    {
        const std::filesystem::path min_batch = dir.path / "min_batch.json";
        std::ofstream f(min_batch);
        f << R"({"commands":[{"cmd":"self-collision","args":{"min_tested_pairs":2}}]})";
        f.close();
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"batch", sep_urdf.string(), "--file", min_batch.string(), "--dry-run"}, out,
                  err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == false);
        CHECK(resp["error"]["code"] == "collision_failed");
    }

    // 4. Offscreen supersample factor policy (pure CPU).
    {
        auto built = urdf::buildRobot(sep_urdf.string().c_str());
        REQUIRE(built.value.has_value());
        urdf::RobotPtr robot = *built.value;
        robot->forwardKinematics();

        agent::RenderSceneArgs a;
        a.output = (dir.path / "ss.png").string();
        a.width = 1024;
        a.height = 768;
        a.explicit_size = true;
        render::PreparedRender prep;
        REQUIRE_FALSE(render::prepareRenderRequest(robot, a, prep).has_value());
        CHECK(prep.supersample_factor == 2);

        // Large resolution auto-falls back to 1x when supersample is omitted.
        a.width = 3000;
        a.height = 3000;
        REQUIRE_FALSE(render::prepareRenderRequest(robot, a, prep).has_value());
        CHECK(prep.supersample_factor == 1);

        // Explicit supersample=true rejects > 2048 tile dimension.
        a.supersample = true;
        auto err_res = render::prepareRenderRequest(robot, a, prep);
        REQUIRE(err_res.has_value());
        CHECK(err_res->error_code == "invalid_argument");
        CHECK(err_res->error_field == "supersample");

        // Explicit supersample=false forces 1x even on small resolution.
        a.width = 512;
        a.height = 512;
        a.supersample = false;
        REQUIRE_FALSE(render::prepareRenderRequest(robot, a, prep).has_value());
        CHECK(prep.supersample_factor == 1);
    }

    // 5. add-compound: capsule (atomic undo + outer origin), rounded_box (exact bounds), label.
    {
        auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
        auto robot = std::make_shared<urdf::Robot>(root);
        robot->setName("compound_bot");
        robot->forwardKinematics();
        CommandBuffer history;
        ops::EditContext ctx{robot, &history, Shader{}};
        urdf::Material ivory;
        ivory.name = "ivory";
        ivory.rgba = Vector4{0.9F, 0.9F, 0.85F, 1.0F};
        REQUIRE(ops::addMaterial(ctx, ivory).ok);

        // Capsule with target="both" rotated 90 deg around Y (Z axis -> +X axis) and translated.
        ops::CompoundShapeSpec cap_spec;
        cap_spec.kind = ops::CompoundShapeSpec::Kind::kCapsule;
        cap_spec.radius = 0.05F;
        cap_spec.length = 0.20F;
        const urdf::Origin cap_orig({1.0F, 0.0F, 0.0F}, {0.0F, PI * 0.5F, 0.0F});
        auto cap_res = ops::addCompoundToLink(ctx, "base_link", cap_spec, "both", cap_orig,
                                              std::string("ivory"), "arm");
        REQUIRE(cap_res.ok);
        REQUIRE(cap_res.value.has_value());
        CHECK(cap_res.value->primitive_count == 3);
        CHECK(cap_res.value->visual_indices == std::vector<size_t>{0, 1, 2});
        CHECK(cap_res.value->collision_indices == std::vector<size_t>{0, 1, 2});
        CHECK(root->link.visual.size() == 3);
        CHECK(root->link.collision.size() == 3);
        CHECK(root->link.visual[0].name == std::optional<std::string>("arm_0"));

        auto cap_bounds = ops::computeBounds(*robot);
        REQUIRE(cap_bounds.ok);
        // Rotated along X: total X span = length + 2*radius = 0.30 centered at x = 1.0 ->
        // [0.85, 1.15].
        CHECK(cap_bounds.value->min_pt.x == doctest::Approx(0.85F).epsilon(1e-3));
        CHECK(cap_bounds.value->max_pt.x == doctest::Approx(1.15F).epsilon(1e-3));
        CHECK(cap_bounds.value->size.z == doctest::Approx(0.10F).epsilon(1e-3));

        // One single undo removes all 3 visuals + 3 collisions atomically.
        REQUIRE(ops::undoSteps(ctx, 1).ok);
        CHECK(root->link.visual.empty());
        CHECK(root->link.collision.empty());

        // Rounded box: 23 primitives whose exact outer bounds equal [0.40, 0.30, 0.20].
        ops::CompoundShapeSpec rb_spec;
        rb_spec.kind = ops::CompoundShapeSpec::Kind::kRoundedBox;
        rb_spec.size = {0.40F, 0.30F, 0.20F};
        rb_spec.radius = 0.04F;
        auto rb_res = ops::addCompoundToLink(ctx, "base_link", rb_spec, "visual", std::nullopt,
                                             std::string("ivory"), "shell");
        REQUIRE(rb_res.ok);
        CHECK(rb_res.value->primitive_count == 23);
        auto rb_bounds = ops::computeBounds(*robot);
        REQUIRE(rb_bounds.ok);
        CHECK(rb_bounds.value->size.x == doctest::Approx(0.40F).epsilon(1e-3));
        CHECK(rb_bounds.value->size.y == doctest::Approx(0.30F).epsilon(1e-3));
        CHECK(rb_bounds.value->size.z == doctest::Approx(0.20F).epsilon(1e-3));

        // Rejects rounded_box with 2*radius >= min(size).
        rb_spec.radius = 0.10F;
        CHECK_FALSE(
            ops::addCompoundToLink(ctx, "base_link", rb_spec, "visual", std::nullopt, std::nullopt)
                .ok);

        // Label: center vs left alignment, and validation rejections.
        REQUIRE(ops::undoSteps(ctx, 1).ok);
        ops::CompoundShapeSpec lbl_spec;
        lbl_spec.kind = ops::CompoundShapeSpec::Kind::kLabel;
        lbl_spec.text = "ASIMO-1";
        lbl_spec.height = 0.10F;
        lbl_spec.thickness = 0.004F;
        lbl_spec.align = "left";
        auto lbl_res = ops::addCompoundToLink(ctx, "base_link", lbl_spec, "visual", std::nullopt,
                                              std::string("ivory"));
        REQUIRE(lbl_res.ok);
        CHECK(lbl_res.value->primitive_count > 10);
        auto lbl_bounds = ops::computeBounds(*robot);
        REQUIRE(lbl_bounds.ok);
        // Left-aligned starts near x = 0 (half stroke width left of x=0) and extends into +X.
        CHECK(lbl_bounds.value->min_pt.x >= -0.02F);
        CHECK(lbl_bounds.value->max_pt.x > 0.40F);

        // Rejects label on collision, whitespace-only text, unsupported char, zero stroke_width.
        CHECK_FALSE(ops::addCompoundToLink(ctx, "base_link", lbl_spec, "collision", std::nullopt,
                                           std::nullopt)
                        .ok);
        lbl_spec.text = "   ";
        CHECK_FALSE(
            ops::addCompoundToLink(ctx, "base_link", lbl_spec, "visual", std::nullopt, std::nullopt)
                .ok);
        lbl_spec.text = "HI!";
        CHECK_FALSE(
            ops::addCompoundToLink(ctx, "base_link", lbl_spec, "visual", std::nullopt, std::nullopt)
                .ok);
        lbl_spec.text = "OK";
        lbl_spec.stroke_width = 0.0F;
        CHECK_FALSE(
            ops::addCompoundToLink(ctx, "base_link", lbl_spec, "visual", std::nullopt, std::nullopt)
                .ok);
    }

    // CLI add-compound round-trip with --shape JSON and --target.
    {
        const std::filesystem::path comp_out = dir.path / "comp.urdf";
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"add-compound", "--new", "--link", "base_link", "--target", "both",
                                "--shape", R"({"type":"capsule","radius":0.03,"length":0.15})",
                                "--name-prefix", "cap", "-o", comp_out.string()},
                               out, err) == 0);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        CHECK(resp["output_written"] == true);
        CHECK(resp["result"]["primitive_count"] == 3);
        CHECK(resp["result"]["visual_indices"].size() == 3);
        CHECK(resp["result"]["collision_indices"].size() == 3);

        // compute-inertia --all on overlapping capsule reports overlap_detected and a warning.
        std::ostringstream iout, ierr;
        CHECK(cli::runHeadless({"compute-inertia", comp_out.string(), "--link", "base_link",
                                "--from", "collision", "--all", "--mass", "1.0"},
                               iout, ierr) == 0);
        const json iresp = json::parse(iout.str());
        CHECK(iresp["ok"] == true);
        CHECK(iresp["result"]["overlap_detected"] == true);
        CHECK(iresp.contains("warnings"));
        CHECK_FALSE(iresp["warnings"].empty());

        // Single-element indices error reports "indices[0]", while --index reports "index".
        std::ostringstream e1, e2;
        CHECK(cli::runHeadless({"compute-inertia", comp_out.string(), "--link", "base_link",
                                "--from", "collision", "--indices", "9", "--mass", "1.0"},
                               e1, e2) == 1);
        CHECK(json::parse(e1.str())["error"]["field"] == "indices[0]");
        e1.str("");
        CHECK(cli::runHeadless({"compute-inertia", comp_out.string(), "--link", "base_link",
                                "--from", "collision", "--index", "9", "--mass", "1.0"},
                               e1, e2) == 1);
        CHECK(json::parse(e1.str())["error"]["field"] == "index");
    }

    // Regression tests: add-compound busy guard, empty/unknown material, invalid XML, long prefix.
    {
        auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
        auto robot = std::make_shared<urdf::Robot>(root);
        robot->forwardKinematics();
        CommandBuffer history;
        ops::EditContext ctx{robot, &history, Shader{}};

        agent::ExecutionHooks busy_hooks;
        busy_hooks.check_busy = []() -> std::optional<std::string> { return "Editing gizmo"; };
        const uint64_t rev_before = history.revision();
        const std::string req =
            R"({"protocol":1,"cmd":"add-compound","args":{"link":"base_link","shape":{"type":"capsule","radius":0.05,"length":0.2}}})";
        const auto busy_res = agent::executeRequest(req, ctx, busy_hooks);
        CHECK_FALSE(busy_res.ok);
        CHECK(json::parse(busy_res.json)["error"]["code"] == "busy");
        CHECK(root->link.visual.empty());
        CHECK(history.revision() == rev_before);

        // Empty material, unknown material, invalid XML control char, and oversized name_prefix.
        ops::CompoundShapeSpec cap_shape;
        cap_shape.kind = ops::CompoundShapeSpec::Kind::kCapsule;
        cap_shape.radius = 0.05F;
        cap_shape.length = 0.2F;

        auto empty_mat = ops::addCompoundToLink(ctx, "base_link", cap_shape, "visual", std::nullopt,
                                                std::string(""));
        CHECK_FALSE(empty_mat.ok);
        CHECK(empty_mat.error.code == "invalid_argument");
        CHECK(empty_mat.error.field == "material");

        auto missing_mat = ops::addCompoundToLink(ctx, "base_link", cap_shape, "visual",
                                                  std::nullopt, std::string("missing_mat"));
        CHECK_FALSE(missing_mat.ok);
        CHECK(missing_mat.error.code == "not_found");
        CHECK(missing_mat.error.field == "material");

        auto bad_xml = ops::addCompoundToLink(ctx, "base_link", cap_shape, "visual", std::nullopt,
                                              std::nullopt, std::string("x\x01q"));
        CHECK_FALSE(bad_xml.ok);
        CHECK(bad_xml.error.code == "invalid_argument");
        CHECK(bad_xml.error.field == "name_prefix");

        auto long_pfx = ops::addCompoundToLink(ctx, "base_link", cap_shape, "visual", std::nullopt,
                                               std::nullopt, std::string(300, 'a'));
        CHECK_FALSE(long_pfx.ok);
        CHECK(long_pfx.error.code == "invalid_argument");
        CHECK(long_pfx.error.field == "name_prefix");

        // Exact 256-byte name_prefix succeeds for capsule, rounded_box, and multi-digit label.
        const std::string max_pfx(ops::kMaxCompoundNamePrefixBytes, 'p');
        REQUIRE(ops::addCompoundToLink(ctx, "base_link", cap_shape, "visual", std::nullopt,
                                       std::nullopt, max_pfx)
                    .ok);
        ops::CompoundShapeSpec rb_max;
        rb_max.kind = ops::CompoundShapeSpec::Kind::kRoundedBox;
        rb_max.size = {0.2F, 0.2F, 0.2F};
        rb_max.radius = 0.03F;
        REQUIRE(ops::addCompoundToLink(ctx, "base_link", rb_max, "visual", std::nullopt,
                                       std::nullopt, max_pfx)
                    .ok);
        ops::CompoundShapeSpec lbl_max;
        lbl_max.kind = ops::CompoundShapeSpec::Kind::kLabel;
        lbl_max.text = std::string(20, 'O');  // 160 primitives -> "_159" suffix (260 bytes total).
        lbl_max.height = 0.05F;
        lbl_max.thickness = 0.002F;
        REQUIRE(ops::addCompoundToLink(ctx, "base_link", lbl_max, "visual", std::nullopt,
                                       std::nullopt, max_pfx)
                    .ok);
        CHECK(ops::undoSteps(ctx, 3).ok);

        // Persisted name validation also protects renameMaterial, addJoint, mirrorSubtree, --new.
        urdf::Material mat;
        mat.name = "ok_mat";
        REQUIRE(ops::addMaterial(ctx, mat).ok);
        CHECK_FALSE(ops::renameMaterial(ctx, "ok_mat", "x\x01q").ok);
        CHECK_FALSE(ops::renameMaterial(ctx, "ok_mat", std::string(300, 'm')).ok);

        ops::AddJointSpec jspec;
        jspec.parent_link = "base_link";
        jspec.joint_name = "j_bad_vis";
        jspec.child_link = "c_bad_vis";
        jspec.type = urdf::Joint::kFixed;
        urdf::Visual bad_vis;
        bad_vis.name = "bad\x01vis";
        bad_vis.geometry = urdf::Geometry(urdf::Box({0.1F, 0.1F, 0.1F}));
        jspec.child_visuals.push_back(bad_vis);
        CHECK_FALSE(ops::addJoint(ctx, jspec).ok);
        jspec.child_visuals[0].name = "good_vis";
        jspec.child_visuals[0].material_name = "";
        CHECK_FALSE(ops::addJoint(ctx, jspec).ok);

        // Mirror with invalid XML replace string rejects before attaching anything.
        jspec.joint_name = "left_j";
        jspec.child_link = "left_arm";
        jspec.child_visuals.clear();
        REQUIRE(ops::addJoint(ctx, jspec).ok);
        REQUIRE(ops::addCompoundToLink(ctx, "left_arm", cap_shape, "both", std::nullopt,
                                       std::nullopt, "left")
                    .ok);
        urdf::MirrorOptions bad_mirror;
        bad_mirror.find_str = "left";
        bad_mirror.replace_str = std::string("bad\x01");
        const size_t children_before = root->children.size();
        CHECK_FALSE(ops::mirrorSubtree(ctx, "left_arm", bad_mirror).ok);
        CHECK(root->children.size() == children_before);

        // Headless --new and protocol 'new' reject invalid XML robot names.
        {
            std::ostringstream nout, nerr;
            CHECK(cli::runHeadless({"tree", "--new", std::string("bad\x01")}, nout, nerr) == 2);
            agent::ExecutionHooks new_hooks;
            new_hooks.on_new = [](const agent::NewDocArgs&) {
                return agent::HookResult{true, true, false, "{}", "", "", "", {}, {}};
            };
            const auto new_res = agent::executeRequest(
                R"({"protocol":1,"cmd":"new","args":{"name":"bad\u0001"}})", ctx, new_hooks);
            CHECK_FALSE(new_res.ok);
            CHECK(json::parse(new_res.json)["error"]["code"] == "invalid_argument");
            CHECK(json::parse(new_res.json)["error"]["field"] == "name");
        }

        // Direct MirrorSubtreeCommand (GUI path) also enforces generated persisted-name validation.
        {
            auto arm_link = ops::findLinkStrict(*robot, "left_arm");
            REQUIRE(arm_link.value.has_value());
            MirrorSubtreeCommand direct_bad(*arm_link.value, robot, Shader{}, bad_mirror);
            CHECK(direct_bad.execute().status == CommandStatus::kRejected);
            CHECK(root->children.size() == children_before);

            // Mirroring the root link attributes the error to "link", not "replace".
            const auto root_mirror = ops::mirrorSubtree(ctx, "base_link", urdf::MirrorOptions{});
            CHECK_FALSE(root_mirror.ok);
            CHECK(root_mirror.error.field == "link");
        }

        // 260-byte material name accepted by material-add works in add-compound.
        {
            urdf::Material long_mat;
            long_mat.name = std::string(260, 'm');
            REQUIRE(ops::addMaterial(ctx, long_mat).ok);
            REQUIRE(ops::addCompoundToLink(ctx, "base_link", cap_shape, "visual", std::nullopt,
                                           long_mat.name)
                        .ok);
            CHECK(ops::undoSteps(ctx, 1).ok);
        }

        // add-joint protocol error field mapping reports protocol JSON paths.
        {
            const auto j_err1 = agent::executeRequest(
                R"({"protocol":1,"cmd":"add-joint","args":{"parent":"base_link","name":"","child_link":"c1"}})",
                ctx);
            CHECK_FALSE(j_err1.ok);
            CHECK(json::parse(j_err1.json)["error"]["field"] == "name");

            const auto j_err2 = agent::executeRequest(
                R"({"protocol":1,"cmd":"add-joint","args":{"parent":"base_link","name":"j_ok","child_link":"c2","child_visuals":[{"geometry":{"type":"box","size":[0.1,0.1,0.1]},"material":""}]}})",
                ctx);
            CHECK_FALSE(j_err2.ok);
            CHECK(json::parse(j_err2.json)["error"]["field"] == "child_visuals[0].material");
        }

        // Compound 512-primitive label + undo + redo runs FK once per operation (not 512x).
        {
            const uint64_t pose_before = robot->poseRevision();
            ops::CompoundShapeSpec max_lbl;
            max_lbl.kind = ops::CompoundShapeSpec::Kind::kLabel;
            max_lbl.text = std::string(64, 'O');  // 512 box primitives.
            max_lbl.height = 0.05F;
            max_lbl.thickness = 0.002F;
            REQUIRE(ops::addCompoundToLink(ctx, "base_link", max_lbl, "visual", std::nullopt,
                                           std::nullopt)
                        .ok);
            CHECK(robot->poseRevision() == pose_before + 1);
            REQUIRE(ops::undoSteps(ctx, 1).ok);
            CHECK(robot->poseRevision() == pose_before + 2);
            REQUIRE(ops::redoSteps(ctx, 1).ok);
            CHECK(robot->poseRevision() == pose_before + 3);
            REQUIRE(ops::undoSteps(ctx, 1).ok);
        }
    }

    // Raw XML stdout (-o -) forwards batch/command overlap warnings to stderr.
    {
        const std::filesystem::path raw_batch = dir.path / "raw_warn_batch.json";
        {
            std::ofstream f(raw_batch);
            f << R"({"commands":[
                {"cmd":"add-compound","args":{"link":"base_link","target":"collision","shape":{"type":"capsule","radius":0.1,"length":0.4}}},
                {"cmd":"compute-inertia","args":{"link":"base_link","from":"collision","all":true,"mass":2.0,"apply":true}}
            ]})";
        }
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"batch", "--new", "--file", raw_batch.string(), "-o", "-"}, out,
                               err) == 0);
        CHECK(out.str().find("<robot") != std::string::npos);
        CHECK(err.str().find("Warning:") != std::string::npos);
        CHECK(err.str().find("overlap") != std::string::npos);
    }
}

TEST_CASE(
    "Black-box QA regressions: continuous limits, strict pose, live check_passed, unknown cmds") {
    TempDir dir("urdf_editor_qa_regressions");

    // 1. Continuous joint with effort/velocity-only limit passes strict validation (no spurious
    // lower >= upper warning), while revolute with lower >= upper still warns.
    {
        auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
        auto robot = std::make_shared<urdf::Robot>(root);
        CommandBuffer history;
        ops::EditContext ctx{robot, &history, Shader{}};

        const auto add_wheel = agent::executeRequest(
            R"({"protocol":1,"cmd":"add-joint","args":{"parent":"base_link","name":"wheel_drive","child_link":"wheel","type":"continuous","axis":[0,1,0],"limit":{"effort":35.0,"velocity":5.0}}})",
            ctx);
        REQUIRE(add_wheel.ok);

        const auto val =
            agent::executeRequest(R"({"protocol":1,"cmd":"validate","args":{"strict":true}})", ctx);
        REQUIRE(val.ok);
        const json vj = json::parse(val.json);
        CHECK(vj["check_passed"] == true);
        CHECK(vj["result"]["valid"] == true);
        CHECK(vj["result"]["warnings"] == 0);
        CHECK(vj["result"]["errors"] == 0);

        // Live/direct protocol check_passed is emitted on failed checks too (validate +
        // self-collision coverage failure + batch).
        const auto col_cov = agent::executeRequest(
            R"({"protocol":1,"cmd":"self-collision","args":{"min_tested_pairs":5}})", ctx);
        REQUIRE(col_cov.ok);
        const json cj = json::parse(col_cov.json);
        CHECK(cj["check_passed"] == false);
        CHECK(cj["result"]["collision_free"] == true);
        CHECK(cj["result"]["meets_min_tested_pairs"] == false);
    }

    // 2. Unknown command on an empty session returns unknown_command (not no_robot), with
    // helpful hint for 'instances'.
    {
        CommandBuffer history;
        ops::EditContext empty_ctx{nullptr, &history, Shader{}};
        const auto r1 =
            agent::executeRequest(R"({"protocol":1,"cmd":"instances","args":{}})", empty_ctx);
        CHECK_FALSE(r1.ok);
        const json j1 = json::parse(r1.json);
        CHECK(j1["error"]["code"] == "unknown_command");
        CHECK(j1["error"]["message"].get<std::string>().find("live list") != std::string::npos);

        const auto r2 =
            agent::executeRequest(R"({"protocol":1,"cmd":"no_such_cmd","args":{}})", empty_ctx);
        CHECK_FALSE(r2.ok);
        CHECK(json::parse(r2.json)["error"]["code"] == "unknown_command");
    }

    // 3. Strict --pose YAML handling: unknown keys rejected even alongside valid keys, mimic
    // followers rejected naming the leader, clamping emits warnings, and read-only commands
    // include output_written: false.
    {
        const std::filesystem::path arm_urdf = dir.path / "mimic_arm.urdf";
        {
            std::ofstream f(arm_urdf);
            f << R"(<?xml version="1.0"?>
<robot name="mimic_arm">
  <link name="base_link"/>
  <link name="left_jaw"/>
  <link name="right_jaw"/>
  <joint name="left_finger" type="prismatic">
    <parent link="base_link"/><child link="left_jaw"/>
    <axis xyz="1 0 0"/>
    <limit lower="0.0" upper="0.025" effort="10" velocity="1"/>
  </joint>
  <joint name="right_finger" type="prismatic">
    <parent link="base_link"/><child link="right_jaw"/>
    <axis xyz="1 0 0"/>
    <limit lower="-0.025" upper="0.0" effort="10" velocity="1"/>
    <mimic joint="left_finger" multiplier="-1" offset="0"/>
  </joint>
</robot>)";
        }

        // Mixed valid + typo key fails instead of silently ignoring typo.
        const std::filesystem::path mixed_pose = dir.path / "mixed.yaml";
        {
            std::ofstream f(mixed_pose);
            f << "left_finger: 0.01\nleft_fingr: 0.02\n";
        }
        {
            std::ostringstream out, err;
            CHECK(cli::runHeadless({"get-joint", arm_urdf.string(), "--joint", "left_finger",
                                    "--pose", mixed_pose.string()},
                                   out, err) == 1);
            const json j = json::parse(out.str());
            CHECK(j["ok"] == false);
            CHECK(j["error"]["code"] == "pose_failed");
            CHECK(j["error"]["message"].get<std::string>().find("left_fingr") != std::string::npos);
        }

        // Follower-only pose fails naming both the follower and leader joint.
        const std::filesystem::path follower_pose = dir.path / "follower.yaml";
        {
            std::ofstream f(follower_pose);
            f << "right_finger: -0.01\n";
        }
        {
            std::ostringstream out, err;
            CHECK(cli::runHeadless({"get-joint", arm_urdf.string(), "--joint", "right_finger",
                                    "--pose", follower_pose.string()},
                                   out, err) == 1);
            const json j = json::parse(out.str());
            CHECK(j["ok"] == false);
            CHECK(j["error"]["code"] == "pose_failed");
            const std::string msg = j["error"]["message"].get<std::string>();
            CHECK(msg.find("right_finger") != std::string::npos);
            CHECK(msg.find("left_finger") != std::string::npos);
        }

        // Out-of-range pose clamps AND surfaces a warning; read-only response includes
        // output_written: false.
        const std::filesystem::path clamp_pose = dir.path / "clamp.yaml";
        {
            std::ofstream f(clamp_pose);
            f << "left_finger: 0.05\n";
        }
        {
            std::ostringstream out, err;
            CHECK(cli::runHeadless({"get-joint", arm_urdf.string(), "--joint", "left_finger",
                                    "--pose", clamp_pose.string()},
                                   out, err) == 0);
            const json j = json::parse(out.str());
            CHECK(j["ok"] == true);
            CHECK(j["output_written"] == false);
            CHECK(j["result"]["q"].get<double>() == doctest::Approx(0.025));
            REQUIRE(j.contains("warnings"));
            REQUIRE(j["warnings"].is_array());
            REQUIRE(j["warnings"].size() == 1);
            CHECK(j["warnings"][0].get<std::string>().find("clamped") != std::string::npos);
            CHECK(j["warnings"][0].get<std::string>().find("left_finger") != std::string::npos);
        }

        // Read-only validate response also includes output_written: false and check_passed: true.
        {
            std::ostringstream out, err;
            CHECK(cli::runHeadless({"validate", arm_urdf.string(), "--strict"}, out, err) == 0);
            const json j = json::parse(out.str());
            CHECK(j["ok"] == true);
            CHECK(j["output_written"] == false);
            CHECK(j["check_passed"] == true);
        }
    }
}

TEST_CASE(
    "v2 QA regressions: continuous limits, no-op pose_revision, set-pose --strict, batch summary "
    "maps") {
    // 1. Continuous joint with effort/velocity omits lower/upper in XML and reports null in JSON.
    {
        auto robot = buildRobotChecked(R"(
            <robot name="wheel_bot">
                <link name="base_link"/>
                <link name="wheel"/>
                <joint name="wheel_j" type="continuous">
                    <parent link="base_link"/>
                    <child link="wheel"/>
                    <limit effort="30" velocity="8"/>
                </joint>
            </robot>
        )");
        CommandBuffer history;
        ops::EditContext ctx{robot, &history, Shader{}};

        const std::string xml = urdf::exportRobotToString(*robot);
        CHECK(xml.find("effort=\"30\"") != std::string::npos);
        CHECK(xml.find("velocity=\"8\"") != std::string::npos);
        CHECK(xml.find("lower=") == std::string::npos);
        CHECK(xml.find("upper=") == std::string::npos);

        // Reload exported XML and verify get-joint and get-pose report null lower/upper.
        auto reloaded = urdf::buildRobotFromString(xml);
        REQUIRE(reloaded.ok());
        ops::EditContext rctx{*reloaded.value, &history, Shader{}};

        const auto gj =
            agent::executeRequest(R"({"cmd":"get-joint","args":{"joint":"wheel_j"}})", rctx);
        REQUIRE(gj.ok);
        const json gj_json = json::parse(gj.json);
        CHECK(gj_json["result"]["limit"]["lower"].is_null());
        CHECK(gj_json["result"]["limit"]["upper"].is_null());
        CHECK(gj_json["result"]["limit"]["effort"].get<double>() == doctest::Approx(30.0));
        CHECK(gj_json["result"]["limit"]["velocity"].get<double>() == doctest::Approx(8.0));

        const auto gp = agent::executeRequest(R"({"cmd":"get-pose","args":{}})", rctx);
        REQUIRE(gp.ok);
        const json gp_json = json::parse(gp.json);
        REQUIRE(gp_json["result"]["joints"].size() == 1);
        CHECK(gp_json["result"]["joints"][0]["lower"].is_null());
        CHECK(gp_json["result"]["joints"][0]["upper"].is_null());

        // Continuous limit JSON from get-joint round-trips cleanly through update-joint.
        const auto rt_up = agent::executeRequest(
            json{{"cmd", "update-joint"},
                 {"args",
                  {{"joint", "wheel_j"}, {"patch", {{"limit", gj_json["result"]["limit"]}}}}}}
                .dump(),
            rctx);
        CHECK(rt_up.ok);
    }

    // 2. No-op set-pose (including reset with nonzero mimic offset) leaves pose_revision
    //    unchanged; set-pose strict rejects atomically.
    {
        auto robot = buildRobotChecked(R"(
            <robot name="pose_rev_bot">
                <link name="base_link"/>
                <link name="l1"/>
                <link name="l2"/>
                <link name="l3"/>
                <joint name="j1" type="revolute">
                    <parent link="base_link"/><child link="l1"/>
                    <limit lower="-2" upper="2" effort="10" velocity="1"/>
                </joint>
                <joint name="j_mimic" type="revolute">
                    <parent link="base_link"/><child link="l2"/>
                    <limit lower="-2" upper="2" effort="10" velocity="1"/>
                    <mimic joint="j1" multiplier="-1" offset="0.5"/>
                </joint>
                <joint name="j_fixed" type="fixed">
                    <parent link="base_link"/><child link="l3"/>
                </joint>
            </robot>
        )");
        CommandBuffer history;
        ops::EditContext ctx{robot, &history, Shader{}};
        const uint64_t rev0 = robot->poseRevision();
        CHECK(mustJoint(*robot, "j_mimic")->q == doctest::Approx(0.5F));

        // Reset when leader is already at 0 must not spuriously treat mimic offset 0.5 as changed.
        const auto reset_noop =
            agent::executeRequest(R"({"cmd":"set-pose","args":{"reset":true}})", ctx);
        REQUIRE(reset_noop.ok);
        CHECK(json::parse(reset_noop.json)["changed"] == false);
        CHECK(robot->poseRevision() == rev0);
        CHECK(mustJoint(*robot, "j_mimic")->q == doctest::Approx(0.5F));

        // Unknown-only non-strict set-pose is a no-op and must not bump pose_revision.
        const auto noop = agent::executeRequest(
            R"({"cmd":"set-pose","args":{"joints":{"missing_joint":0.5}}})", ctx);
        REQUIRE(noop.ok);
        const json noop_j = json::parse(noop.json);
        CHECK(noop_j["changed"] == false);
        CHECK(noop_j["pose_revision"].get<uint64_t>() == rev0);
        CHECK(robot->poseRevision() == rev0);

        // Strict set-pose rejects unknown, mimic, or fixed joints atomically without mutating j1.
        const auto strict_unk = agent::executeRequest(
            R"({"cmd":"set-pose","args":{"strict":true,"joints":{"j1":0.5,"bogus":0.1}}})", ctx);
        CHECK_FALSE(strict_unk.ok);
        CHECK(json::parse(strict_unk.json)["error"]["code"] == "not_found");
        CHECK(mustJoint(*robot, "j1")->q == doctest::Approx(0.0F));
        CHECK(robot->poseRevision() == rev0);

        const auto strict_mimic = agent::executeRequest(
            R"({"cmd":"set-pose","args":{"strict":true,"joints":{"j1":0.5,"j_mimic":0.1}}})", ctx);
        CHECK_FALSE(strict_mimic.ok);
        CHECK(json::parse(strict_mimic.json)["error"]["code"] == "invalid_argument");
        CHECK(mustJoint(*robot, "j1")->q == doctest::Approx(0.0F));

        const auto strict_fixed = agent::executeRequest(
            R"({"cmd":"set-pose","args":{"strict":true,"joints":{"j1":0.5,"j_fixed":0.1}}})", ctx);
        CHECK_FALSE(strict_fixed.ok);
        CHECK(json::parse(strict_fixed.json)["error"]["code"] == "invalid_argument");
        CHECK(mustJoint(*robot, "j1")->q == doctest::Approx(0.0F));

        // Valid strict set-pose mutates j1 + mimic follower and bumps pose_revision once.
        const auto strict_ok = agent::executeRequest(
            R"({"cmd":"set-pose","args":{"strict":true,"joints":{"j1":0.5}}})", ctx);
        REQUIRE(strict_ok.ok);
        const json ok_j = json::parse(strict_ok.json);
        CHECK(ok_j["changed"] == true);
        CHECK(ok_j["pose_revision"].get<uint64_t>() == rev0 + 1);
        CHECK(mustJoint(*robot, "j1")->q == doctest::Approx(0.5F));
        CHECK(mustJoint(*robot, "j_mimic")->q == doctest::Approx(0.0F));

        // Repeating the same pose value is a no-op and keeps pose_revision unchanged.
        const auto repeat = agent::executeRequest(
            R"({"cmd":"set-pose","args":{"strict":true,"joints":{"j1":0.5}}})", ctx);
        REQUIRE(repeat.ok);
        CHECK(json::parse(repeat.json)["changed"] == false);
        CHECK(robot->poseRevision() == rev0 + 1);
    }

    // 3. batch --summary preserves clone-subtree and mirror-subtree name maps while omitting
    //    bulky mutation results.
    {
        auto robot =
            buildRobotChecked(R"(<robot name="summary_bot"><link name="base_link"/></robot>)");
        CommandBuffer history;
        ops::EditContext ctx{robot, &history, Shader{}};

        const auto dr = agent::executeRequest(
            R"({
                "cmd": "batch",
                "args": {
                    "summary": true,
                    "commands": [
                        {"cmd": "add-joint", "args": {
                            "parent": "base_link", "name": "fl_hip_j", "child_link": "fl_hip",
                            "type": "revolute", "origin": {"xyz": [0.2, 0.15, 0.0]},
                            "limit": {"lower": -1, "upper": 1, "effort": 10, "velocity": 2}
                        }},
                        {"cmd": "clone-subtree", "args": {
                            "link": "fl_hip", "find": "fl_", "replace": "rl_",
                            "origin": {"xyz": [-0.2, 0.15, 0.0]}
                        }},
                        {"cmd": "mirror-subtree", "args": {
                            "link": "fl_hip", "axis": "y", "find": "fl_", "replace": "fr_"
                        }}
                    ]
                }
            })",
            ctx);
        REQUIRE(dr.ok);
        const json resp = json::parse(dr.json);
        const auto& steps = resp["result"]["steps"];
        REQUIRE(steps.size() == 3);
        CHECK_FALSE(steps[0].contains("result"));
        REQUIRE(steps[1].contains("result"));
        CHECK(steps[1]["result"]["root_link"] == "rl_hip");
        CHECK(steps[1]["result"]["root_joint"] == "rl_hip_j");
        CHECK(steps[1]["result"]["link_map"]["fl_hip"] == "rl_hip");
        REQUIRE(steps[2].contains("result"));
        CHECK(steps[2]["result"]["root_link"] == "fr_hip");
        CHECK(steps[2]["result"]["joint_map"]["fl_hip_j"] == "fr_hip_j");
    }
}
