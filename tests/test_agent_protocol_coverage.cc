#include <agent_protocol.h>
#include <command.h>
#include <doctest/doctest.h>
#include <robot.h>
#include <robot_ops_api.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <optional>
#include <stdexcept>
#include <string>

namespace {

using json = nlohmann::json;

bool isExplicitNull(const json& obj, const char* key) {
    return obj.is_object() && obj.contains(key) && obj.at(key).is_null();
}

struct TempDir {
    std::filesystem::path path;

    explicit TempDir(const std::string& prefix) {
        static std::atomic<uint64_t> counter{0};
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        path = std::filesystem::temp_directory_path() /
               (prefix + "_" + std::to_string(stamp) + "_" + std::to_string(++counter));
        std::error_code ec;
        const bool created = std::filesystem::create_directories(path, ec) && !ec;
        REQUIRE(created);
    }

    ~TempDir() {
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
    }

    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;
};

void writeUnitCubeStl(const std::filesystem::path& file_path) {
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
    REQUIRE(out.is_open());
    out << stl;
}

urdf::RobotPtr buildRobotChecked(const std::string& xml) {
    auto res = urdf::buildRobotFromString(xml);
    REQUIRE(res.ok());
    REQUIRE(res.value.has_value());
    urdf::RobotPtr robot = *res.value;
    robot->forwardKinematics();
    return robot;
}

urdf::RobotPtr makeRichRobot() {
    return buildRobotChecked(R"(
        <robot name="proto_bot">
            <material name="steel">
                <color rgba="0.5 0.5 0.6 1.0"/>
            </material>
            <link name="base">
                <inertial>
                    <origin xyz="0 0 0.1" rpy="0 0 0"/>
                    <mass value="2.0"/>
                    <inertia ixx="0.1" ixy="0" ixz="0" iyy="0.1" iyz="0" izz="0.1"/>
                </inertial>
                <visual name="base_vis">
                    <geometry><box size="0.4 0.4 0.2"/></geometry>
                    <material name="steel"/>
                </visual>
                <collision name="base_col">
                    <geometry><box size="0.4 0.4 0.2"/></geometry>
                </collision>
            </link>
            <link name="arm">
                <visual name="arm_vis">
                    <origin xyz="0 0 0.25" rpy="0 0 0"/>
                    <geometry><cylinder radius="0.05" length="0.5"/></geometry>
                </visual>
                <collision name="arm_col">
                    <origin xyz="0 0 0.25" rpy="0 0 0"/>
                    <geometry><cylinder radius="0.05" length="0.5"/></geometry>
                </collision>
            </link>
            <link name="hand">
                <visual>
                    <geometry><sphere radius="0.08"/></geometry>
                </visual>
                <collision>
                    <geometry><sphere radius="0.08"/></geometry>
                </collision>
            </link>
            <link name="finger">
                <visual>
                    <geometry><box size="0.02 0.02 0.1"/></geometry>
                </visual>
            </link>
            <link name="sensor"/>
            <joint name="shoulder" type="revolute">
                <parent link="base"/><child link="arm"/>
                <origin xyz="0 0 0.2" rpy="0 0 0"/>
                <axis xyz="0 1 0"/>
                <limit lower="-1.5" upper="1.5" effort="20" velocity="3"/>
                <dynamics damping="0.2" friction="0.1"/>
                <calibration rising="0.01" falling="-0.01"/>
                <safety_controller k_velocity="10" k_position="5"
                                   soft_lower_limit="-1.4" soft_upper_limit="1.4"/>
            </joint>
            <joint name="wrist" type="continuous">
                <parent link="arm"/><child link="hand"/>
                <origin xyz="0 0 0.5" rpy="0 0 0"/>
                <axis xyz="0 0 1"/>
            </joint>
            <joint name="finger_joint" type="revolute">
                <parent link="hand"/><child link="finger"/>
                <origin xyz="0.05 0 0" rpy="0 0 0"/>
                <axis xyz="1 0 0"/>
                <limit lower="-1.0" upper="1.0" effort="5" velocity="1"/>
                <mimic joint="shoulder" multiplier="0.5" offset="0.1"/>
            </joint>
            <joint name="sensor_mount" type="fixed">
                <parent link="base"/><child link="sensor"/>
                <origin xyz="0.2 0 0.1" rpy="0 0 0"/>
            </joint>
            <transmission name="tx_shoulder"><joint name="shoulder"/></transmission>
            <gazebo reference="arm"><material>Gazebo/Grey</material></gazebo>
        </robot>
    )");
}

struct ParsedReply {
    bool ok = false;
    bool changed = false;
    std::string raw;
    json body;
};

ParsedReply runRaw(const std::string& raw_req, ops::EditContext& ctx,
                   const agent::ExecutionHooks& hooks = {}, bool pretty = false) {
    agent::DispatchResult dr = agent::executeRequest(raw_req, ctx, hooks, pretty);
    ParsedReply out;
    out.ok = dr.ok;
    out.changed = dr.changed;
    out.raw = dr.json;
    out.body = json::parse(dr.json);
    return out;
}

ParsedReply runReq(const json& req_obj, ops::EditContext& ctx,
                   const agent::ExecutionHooks& hooks = {}, bool pretty = false) {
    return runRaw(req_obj.dump(), ctx, hooks, pretty);
}

}  // namespace

TEST_CASE("agent_protocol: strict JSON validation limits and edge cases") {
    auto robot = makeRichRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    {
        std::string huge(agent::kMaxRequestBytes + 1U, ' ');
        std::string err;
        CHECK_FALSE(agent::validateStrictJson(huge, err));
        CHECK(err.find("maximum size") != std::string::npos);

        auto rep = runRaw(huge, ctx);
        CHECK_FALSE(rep.ok);
        CHECK(rep.body["error"]["code"] == "invalid_json");
    }

    {
        std::string raw_nul = R"({"cmd":"tree"})";
        raw_nul.push_back('\0');
        std::string err;
        CHECK_FALSE(agent::validateStrictJson(raw_nul, err));
        CHECK(err.find("NUL") != std::string::npos);
    }

    {
        const std::string nul_key = R"({"k\u0000ey": 1})";
        std::string err;
        CHECK_FALSE(agent::validateStrictJson(nul_key, err));
        CHECK(err.find("NUL") != std::string::npos);

        auto rep = runRaw(nul_key, ctx);
        CHECK_FALSE(rep.ok);
        CHECK(rep.body["error"]["code"] == "invalid_json");
    }

    {
        const std::string nul_val = R"({"cmd": "tr\u0000ee"})";
        std::string err;
        CHECK_FALSE(agent::validateStrictJson(nul_val, err));
        CHECK(err.find("NUL") != std::string::npos);
    }

    {
        std::string deep(35U, '[');
        deep.append(35U, ']');
        std::string err;
        CHECK_FALSE(agent::validateStrictJson(deep, err));
        CHECK(err.find("depth") != std::string::npos);

        auto rep = runRaw(deep, ctx);
        CHECK_FALSE(rep.ok);
        CHECK(rep.body["error"]["code"] == "invalid_json");
    }

    {
        const std::string dup = R"({"cmd":"tree","args":{"a":1,"a":2}})";
        std::string err;
        CHECK_FALSE(agent::validateStrictJson(dup, err));
        CHECK(err.find("Duplicate") != std::string::npos);
    }

    {
        auto rep = runRaw("[1, 2, 3]", ctx);
        CHECK_FALSE(rep.ok);
        CHECK(rep.body["error"]["code"] == "invalid_argument");
    }

    {
        std::string err;
        CHECK(agent::validateStrictJson(R"({"cmd":"tree","args":{}})", err));
    }
}

TEST_CASE("agent_protocol: request envelope, concurrency, busy guard, and exception boundary") {
    auto robot = makeRichRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    std::string doc_id = "doc-alpha";
    bool is_busy = false;
    agent::ExecutionHooks hooks;
    hooks.get_document_id = [&]() { return doc_id; };
    hooks.get_document_revision = [&]() { return history.revision(); };
    hooks.get_active_robot = [&]() { return robot; };
    hooks.check_busy = [&]() -> std::optional<std::string> {
        if (is_busy) return std::string("Gizmo drag active");
        return std::nullopt;
    };

    {
        auto rep = runReq({{"id", 123}, {"cmd", "tree"}}, ctx, hooks);
        CHECK_FALSE(rep.ok);
        CHECK(rep.body["error"]["code"] == "invalid_argument");
        CHECK(rep.body["error"]["field"] == "id");
    }

    {
        auto rep = runReq({{"id", "req-42"}, {"cmd", "tree"}}, ctx, hooks, /*pretty=*/true);
        CHECK(rep.ok);
        CHECK(rep.body["id"] == "req-42");
        CHECK(rep.body["document_id"] == "doc-alpha");
        CHECK(rep.raw.find('\n') != std::string::npos);
    }

    {
        auto rep = runReq({{"cmd", "tree"}, {"unexpected", true}}, ctx, hooks);
        CHECK_FALSE(rep.ok);
        CHECK(rep.body["error"]["code"] == "invalid_argument");
        CHECK(rep.body["error"]["field"] == "unexpected");
    }

    {
        auto ok_proto =
            runReq({{"protocol", agent::kProtocolVersion}, {"cmd", "tree"}}, ctx, hooks);
        CHECK(ok_proto.ok);

        auto neg_proto = runReq({{"protocol", -1}, {"cmd", "tree"}}, ctx, hooks);
        CHECK_FALSE(neg_proto.ok);
        CHECK(neg_proto.body["error"]["code"] == "unsupported_protocol");
        CHECK(neg_proto.body["error"]["field"] == "protocol");

        auto hi_proto = runReq({{"protocol", 99}, {"cmd", "tree"}}, ctx, hooks);
        CHECK_FALSE(hi_proto.ok);
        CHECK(hi_proto.body["error"]["code"] == "unsupported_protocol");

        auto str_proto = runReq({{"protocol", "1"}, {"cmd", "tree"}}, ctx, hooks);
        CHECK_FALSE(str_proto.ok);
        CHECK(str_proto.body["error"]["code"] == "unsupported_protocol");
    }

    {
        auto rep = runReq({{"cmd", "tree"}, {"args", json::array({1, 2})}}, ctx, hooks);
        CHECK_FALSE(rep.ok);
        CHECK(rep.body["error"]["code"] == "invalid_argument");
        CHECK(rep.body["error"]["field"] == "args");
    }

    {
        auto rep = runReq({{"cmd", "no-such-command"}}, ctx, hooks);
        CHECK_FALSE(rep.ok);
        CHECK(rep.body["error"]["code"] == "unknown_command");
        CHECK(rep.body["error"]["field"] == "cmd");
    }

    {
        auto empty_doc = runReq({{"cmd", "tree"}, {"expected_document_id", ""}}, ctx, hooks);
        CHECK_FALSE(empty_doc.ok);
        CHECK(empty_doc.body["error"]["code"] == "invalid_argument");
        CHECK(empty_doc.body["error"]["field"] == "expected_document_id");

        auto bad_doc = runReq({{"cmd", "tree"}, {"expected_document_id", "doc-beta"}}, ctx, hooks);
        CHECK_FALSE(bad_doc.ok);
        CHECK(bad_doc.body["error"]["code"] == "conflict");

        auto neg_rev = runReq({{"cmd", "tree"}, {"expected_revision", -1}}, ctx, hooks);
        CHECK_FALSE(neg_rev.ok);
        CHECK(neg_rev.body["error"]["code"] == "invalid_argument");
        CHECK(neg_rev.body["error"]["field"] == "expected_revision");

        auto float_rev = runReq({{"cmd", "tree"}, {"expected_revision", 1.5}}, ctx, hooks);
        CHECK_FALSE(float_rev.ok);
        CHECK(float_rev.body["error"]["code"] == "invalid_argument");

        auto bad_rev = runReq({{"cmd", "tree"}, {"expected_revision", 999}}, ctx, hooks);
        CHECK_FALSE(bad_rev.ok);
        CHECK(bad_rev.body["error"]["code"] == "conflict");

        auto matched = runReq({{"cmd", "tree"},
                               {"expected_document_id", "doc-alpha"},
                               {"expected_revision", history.revision()}},
                              ctx, hooks);
        CHECK(matched.ok);
    }

    {
        CHECK(agent::isMutatingCommand("rename-robot"));
        CHECK(agent::isMutatingCommand("batch"));
        CHECK(agent::isMutatingCommand("select"));
        CHECK(agent::isMutatingCommand("set-pose"));
        CHECK_FALSE(agent::isMutatingCommand("tree"));
        CHECK_FALSE(agent::isMutatingCommand("capabilities"));
        CHECK_FALSE(agent::isMutatingCommand("render"));

        is_busy = true;
        auto blocked =
            runReq({{"cmd", "rename-robot"}, {"args", {{"name", "busy_bot"}}}}, ctx, hooks);
        CHECK_FALSE(blocked.ok);
        CHECK(blocked.body["error"]["code"] == "busy");

        auto allowed = runReq({{"cmd", "tree"}}, ctx, hooks);
        CHECK(allowed.ok);
        is_busy = false;
    }

    {
        ops::EditContext empty_ctx{nullptr, nullptr, Shader{}};
        auto no_rob = runReq({{"cmd", "get-robot"}}, empty_ctx);
        CHECK_FALSE(no_rob.ok);
        CHECK(no_rob.body["error"]["code"] == "no_robot");

        auto cap = runReq({{"cmd", "capabilities"}}, empty_ctx);
        CHECK(cap.ok);
        CHECK(cap.body["result"]["protocol"] == agent::kProtocolVersion);
    }

    {
        const std::string err_json = agent::makeErrorResponseJson(
            "id-9", "save", "io_error", "Disk full", "path", "doc-z", 4, 7, true);
        const json parsed = json::parse(err_json);
        CHECK(parsed["ok"] == false);
        CHECK(parsed["id"] == "id-9");
        CHECK(parsed["cmd"] == "save");
        CHECK(parsed["document_id"] == "doc-z");
        CHECK(parsed["document_revision"] == 4);
        CHECK(parsed["pose_revision"] == 7);
        CHECK(parsed["error"]["code"] == "io_error");
        CHECK(parsed["error"]["field"] == "path");
        CHECK(parsed["error"]["message"] == "Disk full");
    }

    {
        agent::ExecutionHooks throw_std_hooks = hooks;
        throw_std_hooks.on_status = []() -> agent::HookResult {
            throw std::runtime_error("simulated boom");
        };
        auto rep_std = runReq({{"id", "e1"}, {"cmd", "status"}}, ctx, throw_std_hooks);
        CHECK_FALSE(rep_std.ok);
        CHECK(rep_std.body["error"]["code"] == "internal_error");
        CHECK(rep_std.body["error"]["message"] == "simulated boom");

        agent::ExecutionHooks throw_int_hooks = hooks;
        throw_int_hooks.on_status = []() -> agent::HookResult { throw 7; };
        auto rep_int = runReq({{"id", "e2"}, {"cmd", "status"}}, ctx, throw_int_hooks);
        CHECK_FALSE(rep_int.ok);
        CHECK(rep_int.body["error"]["code"] == "internal_error");
        CHECK(rep_int.body["error"]["message"] == "Unexpected error while executing request.");
    }
}

TEST_CASE("agent_protocol: capabilities and live hooks (status, new, open, reload, save, select)") {
    auto robot = makeRichRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    {
        auto rep = runReq({{"cmd", "capabilities"}, {"args", {{"extra", 1}}}}, ctx);
        CHECK_FALSE(rep.ok);
        CHECK(rep.body["error"]["code"] == "invalid_argument");
    }

    {
        for (const char* live_cmd : {"status", "new", "open", "reload", "save", "select"}) {
            auto rep = runReq({{"cmd", live_cmd}, {"args", json::object()}}, ctx);
            CHECK_FALSE(rep.ok);
            CHECK(rep.body["error"]["code"] == "live_only");
        }
    }

    urdf::RobotPtr active_robot = robot;
    agent::NewDocArgs last_new;
    agent::OpenDocArgs last_open;
    agent::ReloadDocArgs last_reload;
    agent::SaveDocArgs last_save;
    agent::SelectNodeArgs last_select;
    bool status_empty_result = false;
    bool status_should_fail = false;

    agent::ExecutionHooks hooks;
    hooks.get_active_robot = [&]() { return active_robot; };
    hooks.on_status = [&]() -> agent::HookResult {
        if (status_should_fail) {
            return {false, false, false, "", "session_error", "state", "Status unavailable",
                    {},    {}};
        }
        agent::HookResult hr;
        hr.ok = true;
        hr.result_json = status_empty_result ? "" : R"({"mode":"live","dirty":false})";
        hr.warnings = {"demo warning"};
        return hr;
    };
    hooks.on_new = [&](const agent::NewDocArgs& a) -> agent::HookResult {
        last_new = a;
        active_robot = buildRobotChecked(std::string("<robot name=\"") + a.name +
                                         R"("><link name="base_link"/></robot>)");
        return {true, true, false, R"({"created":true})", "", "", "", {}, {}};
    };
    hooks.on_open = [&](const agent::OpenDocArgs& a) -> agent::HookResult {
        last_open = a;
        active_robot = buildRobotChecked(R"(<robot name="opened_bot"><link name="root"/></robot>)");
        return {true, true, false, R"({"opened":true})", "", "", "", {}, {}};
    };
    hooks.on_reload = [&](const agent::ReloadDocArgs& a) -> agent::HookResult {
        last_reload = a;
        active_robot = makeRichRobot();
        return {true, true, false, R"({"reloaded":true})", "", "", "", {}, {}};
    };
    hooks.on_save = [&](const agent::SaveDocArgs& a) -> agent::HookResult {
        last_save = a;
        return {true, false, true, R"({"saved":true})", "", "", "", {}, {}};
    };
    hooks.on_select = [&](const agent::SelectNodeArgs& a) -> agent::HookResult {
        last_select = a;
        return {true, true, false, R"({"selected":true})", "", "", "", {}, {}};
    };

    {
        CHECK_FALSE(runReq({{"cmd", "status"}, {"args", {{"bad", 1}}}}, ctx, hooks).ok);

        status_empty_result = true;
        auto empty_rep = runReq({{"cmd", "status"}}, ctx, hooks);
        CHECK(empty_rep.ok);
        CHECK(empty_rep.body["result"].is_object());
        CHECK(empty_rep.body["result"].empty());
        CHECK(empty_rep.body["warnings"].size() == 1U);

        status_empty_result = false;
        status_should_fail = true;
        auto fail_rep = runReq({{"cmd", "status"}}, ctx, hooks);
        CHECK_FALSE(fail_rep.ok);
        CHECK(fail_rep.body["error"]["code"] == "session_error");
        CHECK(fail_rep.body["error"]["field"] == "state");
        status_should_fail = false;
    }

    {
        CHECK_FALSE(runReq({{"cmd", "new"}, {"args", {{"extra", 1}}}}, ctx, hooks).ok);
        CHECK_FALSE(runReq({{"cmd", "new"}, {"args", {{"name", 42}}}}, ctx, hooks).ok);
        CHECK_FALSE(
            runReq({{"cmd", "new"}, {"args", {{"discard_unsaved", "yes"}}}}, ctx, hooks).ok);
        // XML 1.0 forbids control characters in persisted names.
        auto bad_name = runReq({{"cmd", "new"},
                                {"args",
                                 {{"name", std::string("a\x01"
                                                       "b")}}}},
                               ctx, hooks);
        CHECK_FALSE(bad_name.ok);
        CHECK(bad_name.body["error"]["field"] == "name");

        auto ok_new =
            runReq({{"cmd", "new"}, {"args", {{"name", "fresh_bot"}, {"discard_unsaved", true}}}},
                   ctx, hooks);
        CHECK(ok_new.ok);
        CHECK(ok_new.changed);
        CHECK(last_new.name == "fresh_bot");
        CHECK(last_new.discard_unsaved);
        CHECK(ctx.robot->getName() == "fresh_bot");
    }

    {
        CHECK_FALSE(runReq({{"cmd", "open"}, {"args", {{"extra", 1}}}}, ctx, hooks).ok);
        CHECK_FALSE(runReq({{"cmd", "open"}, {"args", json::object()}}, ctx, hooks).ok);
        CHECK_FALSE(runReq({{"cmd", "open"}, {"args", {{"path", ""}}}}, ctx, hooks).ok);
        CHECK_FALSE(
            runReq({{"cmd", "open"}, {"args", {{"path", "/a.urdf"}, {"discard_unsaved", 1}}}}, ctx,
                   hooks)
                .ok);
        CHECK_FALSE(
            runReq({{"cmd", "open"}, {"args", {{"path", "/a.urdf"}, {"xacro_args", "not_arr"}}}},
                   ctx, hooks)
                .ok);
        CHECK_FALSE(runReq({{"cmd", "open"},
                            {"args", {{"path", "/a.urdf"}, {"xacro_args", json::array({123})}}}},
                           ctx, hooks)
                        .ok);
        CHECK_FALSE(runReq({{"cmd", "open"},
                            {"args",
                             {{"path", "/a.urdf"},
                              {"xacro_args",
                               json::array({json{{"name", "k"}, {"value", "v"}, {"extra", 1}}})}}}},
                           ctx, hooks)
                        .ok);
        CHECK_FALSE(
            runReq({{"cmd", "open"},
                    {"args",
                     {{"path", "/a.urdf"}, {"xacro_args", json::array({json{{"name", "k"}}})}}}},
                   ctx, hooks)
                .ok);

        auto ok_open = runReq(
            {{"cmd", "open"},
             {"args",
              {{"path", "/tmp/demo.urdf.xacro"},
               {"discard_unsaved", true},
               {"xacro_args", json::array({json{{"name", "prefix"}, {"value", "left_"}},
                                           json{{"name", "use_sim"}, {"value", "true"}}})}}}},
            ctx, hooks);
        CHECK(ok_open.ok);
        CHECK(last_open.path == "/tmp/demo.urdf.xacro");
        CHECK(last_open.discard_unsaved);
        REQUIRE(last_open.xacro_args.size() == 2U);
        CHECK(last_open.xacro_args[0].first == "prefix");
        CHECK(last_open.xacro_args[0].second == "left_");
        CHECK(ctx.robot->getName() == "opened_bot");
    }

    {
        CHECK_FALSE(runReq({{"cmd", "reload"}, {"args", {{"extra", 1}}}}, ctx, hooks).ok);
        CHECK_FALSE(
            runReq({{"cmd", "reload"}, {"args", {{"discard_unsaved", "no"}}}}, ctx, hooks).ok);

        auto ok_reload =
            runReq({{"cmd", "reload"}, {"args", {{"discard_unsaved", true}}}}, ctx, hooks);
        CHECK(ok_reload.ok);
        CHECK(last_reload.discard_unsaved);
        CHECK(ctx.robot->getName() == "proto_bot");
    }

    {
        CHECK_FALSE(runReq({{"cmd", "save"}, {"args", {{"extra", 1}}}}, ctx, hooks).ok);
        CHECK_FALSE(runReq({{"cmd", "save"}, {"args", {{"path", ""}}}}, ctx, hooks).ok);
        CHECK_FALSE(runReq({{"cmd", "save"}, {"args", {{"path", 123}}}}, ctx, hooks).ok);
        CHECK_FALSE(
            runReq({{"cmd", "save"}, {"args", {{"ignore_warnings", "yes"}}}}, ctx, hooks).ok);
        CHECK_FALSE(runReq({{"cmd", "save"}, {"args", {{"overwrite", 1}}}}, ctx, hooks).ok);

        auto ok_save_path = runReq(
            {{"cmd", "save"},
             {"args", {{"path", "/tmp/out.urdf"}, {"ignore_warnings", true}, {"overwrite", true}}}},
            ctx, hooks);
        CHECK(ok_save_path.ok);
        REQUIRE(last_save.path.has_value());
        CHECK(*last_save.path == "/tmp/out.urdf");
        CHECK(last_save.ignore_warnings);
        CHECK(last_save.overwrite);

        auto ok_save_in_place = runReq({{"cmd", "save"}, {"args", json::object()}}, ctx, hooks);
        CHECK(ok_save_in_place.ok);
        CHECK_FALSE(last_save.path.has_value());
    }

    {
        CHECK_FALSE(runReq({{"cmd", "select"}, {"args", {{"extra", 1}}}}, ctx, hooks).ok);
        CHECK_FALSE(runReq({{"cmd", "select"}, {"args", {{"none", "yes"}}}}, ctx, hooks).ok);
        CHECK_FALSE(runReq({{"cmd", "select"}, {"args", {{"focus", 1}}}}, ctx, hooks).ok);
        CHECK_FALSE(runReq({{"cmd", "select"}, {"args", {{"link", 1}}}}, ctx, hooks).ok);
        CHECK_FALSE(runReq({{"cmd", "select"}, {"args", {{"joint", 1}}}}, ctx, hooks).ok);
        CHECK_FALSE(runReq({{"cmd", "select"}, {"args", json::object()}}, ctx, hooks).ok);
        CHECK_FALSE(runReq({{"cmd", "select"}, {"args", {{"link", "arm"}, {"joint", "shoulder"}}}},
                           ctx, hooks)
                        .ok);
        CHECK_FALSE(
            runReq({{"cmd", "select"}, {"args", {{"link", "arm"}, {"none", true}}}}, ctx, hooks)
                .ok);

        auto sel_link =
            runReq({{"cmd", "select"}, {"args", {{"link", "arm"}, {"focus", true}}}}, ctx, hooks);
        CHECK(sel_link.ok);
        CHECK(last_select.link == "arm");
        CHECK(last_select.focus);
        CHECK_FALSE(last_select.clear);

        auto sel_joint = runReq({{"cmd", "select"}, {"args", {{"joint", "shoulder"}}}}, ctx, hooks);
        CHECK(sel_joint.ok);
        CHECK(last_select.joint == "shoulder");

        auto sel_none = runReq({{"cmd", "select"}, {"args", {{"none", true}}}}, ctx, hooks);
        CHECK(sel_none.ok);
        CHECK(last_select.clear);
    }
}

TEST_CASE("agent_protocol: render argument parsing, colors, projections, and range checks") {
    auto robot = makeRichRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    {
        auto rep = runReq({{"cmd", "render"}, {"args", {{"output", "/tmp/x.png"}}}}, ctx);
        CHECK_FALSE(rep.ok);
        CHECK(rep.body["error"]["code"] == "render_unavailable");
    }

    agent::RenderSceneArgs captured;
    agent::ExecutionHooks hooks;
    hooks.on_render = [&](const agent::RenderSceneArgs& a) -> agent::HookResult {
        captured = a;
        return {true, false, true, R"({"rendered":true})", "", "", "", {}, {}};
    };

    CHECK_FALSE(
        runReq({{"cmd", "render"}, {"args", {{"output", "a.png"}, {"bogus", 1}}}}, ctx, hooks).ok);
    CHECK_FALSE(runReq({{"cmd", "render"}, {"args", json::object()}}, ctx, hooks).ok);
    CHECK_FALSE(runReq({{"cmd", "render"}, {"args", {{"output", ""}}}}, ctx, hooks).ok);
    CHECK_FALSE(
        runReq({{"cmd", "render"}, {"args", {{"output", "a.png"}, {"width", 32}}}}, ctx, hooks).ok);
    CHECK_FALSE(
        runReq({{"cmd", "render"}, {"args", {{"output", "a.png"}, {"width", 8192}}}}, ctx, hooks)
            .ok);
    CHECK_FALSE(
        runReq({{"cmd", "render"}, {"args", {{"output", "a.png"}, {"width", -10}}}}, ctx, hooks)
            .ok);
    CHECK_FALSE(
        runReq({{"cmd", "render"}, {"args", {{"output", "a.png"}, {"width", 128.5}}}}, ctx, hooks)
            .ok);
    CHECK_FALSE(
        runReq({{"cmd", "render"}, {"args", {{"output", "a.png"}, {"height", "512"}}}}, ctx, hooks)
            .ok);

    CHECK_FALSE(
        runReq({{"cmd", "render"}, {"args", {{"output", "a.png"}, {"views", "iso"}}}}, ctx, hooks)
            .ok);
    CHECK_FALSE(
        runReq({{"cmd", "render"}, {"args", {{"output", "a.png"}, {"views", json::array()}}}}, ctx,
               hooks)
            .ok);
    CHECK_FALSE(
        runReq({{"cmd", "render"},
                {"args",
                 {{"output", "a.png"},
                  {"views", json::array({"iso", "front", "back", "left", "right", "top", "bottom",
                                         "az=10:el=10", "az=20:el=10", "az=30:el=10", "az=40:el=10",
                                         "az=50:el=10", "az=60:el=10"})}}}},
               ctx, hooks)
            .ok);
    CHECK_FALSE(
        runReq({{"cmd", "render"}, {"args", {{"output", "a.png"}, {"views", json::array({123})}}}},
               ctx, hooks)
            .ok);

    CHECK_FALSE(runReq({{"cmd", "render"}, {"args", {{"output", "a.png"}, {"supersample", "yes"}}}},
                       ctx, hooks)
                    .ok);
    CHECK_FALSE(
        runReq({{"cmd", "render"}, {"args", {{"output", "a.png"}, {"ortho_height", "bad"}}}}, ctx,
               hooks)
            .ok);
    CHECK_FALSE(
        runReq({{"cmd", "render"}, {"args", {{"output", "a.png"}, {"fov_deg", 1e300}}}}, ctx, hooks)
            .ok);
    CHECK_FALSE(
        runReq({{"cmd", "render"}, {"args", {{"output", "a.png"}, {"projection", "isometric"}}}},
               ctx, hooks)
            .ok);
    CHECK_FALSE(
        runReq({{"cmd", "render"}, {"args", {{"output", "a.png"}, {"focus", 123}}}}, ctx, hooks)
            .ok);
    CHECK_FALSE(runReq({{"cmd", "render"}, {"args", {{"output", "a.png"}, {"eye", {1.0, 2.0}}}}},
                       ctx, hooks)
                    .ok);
    CHECK_FALSE(
        runReq({{"cmd", "render"}, {"args", {{"output", "a.png"}, {"target", {1.0, "x", 3.0}}}}},
               ctx, hooks)
            .ok);
    CHECK_FALSE(
        runReq({{"cmd", "render"}, {"args", {{"output", "a.png"}, {"overlays", "visuals"}}}}, ctx,
               hooks)
            .ok);
    CHECK_FALSE(runReq({{"cmd", "render"},
                        {"args", {{"output", "a.png"}, {"overlays", json::array({42})}}}},
                       ctx, hooks)
                    .ok);

    for (const json& bad_bg : {json("#12345"), json("112233"), json("#1122GG"), json("#112233ZZ"),
                               json::array({-0.1, 0.0, 0.0}), json::array({0.0, 1.2, 0.0}),
                               json::array({"0", 0.0, 0.0}), json::array({0.5, 0.5}), json(42)}) {
        auto rep =
            runReq({{"cmd", "render"}, {"args", {{"output", "a.png"}, {"background", bad_bg}}}},
                   ctx, hooks);
        CHECK_FALSE(rep.ok);
        CHECK(rep.body["error"]["code"] == "invalid_argument");
    }

    {
        auto rep = runReq({{"cmd", "render"},
                           {"args",
                            {{"output", "/tmp/sheet.png"},
                             {"width", 640},
                             {"height", 480},
                             {"views", json::array({"iso", "front"})},
                             {"projection", "ortho"},
                             {"ortho_height", 2.5},
                             {"fov_deg", 50.0},
                             {"supersample", false},
                             {"background", "#1a2B3c"},
                             {"focus", "arm"},
                             {"eye", json::array({1.0, -2.0, 3.0})},
                             {"target", json::array({0.0, 0.0, 0.5})},
                             {"overlays", json::array({"visuals", "frames"})},
                             {"margin", 0.1},
                             {"overwrite", true}}}},
                          ctx, hooks);
        CHECK(rep.ok);
        CHECK(captured.output == "/tmp/sheet.png");
        CHECK(captured.width == 640);
        CHECK(captured.height == 480);
        CHECK(captured.explicit_size);
        REQUIRE(captured.views.has_value());
        CHECK(captured.views->size() == 2U);
        CHECK(captured.projection == "ortho");
        REQUIRE(captured.ortho_height.has_value());
        CHECK(*captured.ortho_height == doctest::Approx(2.5));
        REQUIRE(captured.fov_deg.has_value());
        CHECK(*captured.fov_deg == doctest::Approx(50.0));
        REQUIRE(captured.supersample.has_value());
        CHECK_FALSE(*captured.supersample);
        REQUIRE(captured.background.has_value());
        CHECK(captured.background->r == 0x1a);
        CHECK(captured.background->g == 0x2b);
        CHECK(captured.background->b == 0x3c);
        CHECK(captured.background->a == 0xff);
        REQUIRE(captured.focus_link.has_value());
        CHECK(*captured.focus_link == "arm");
        REQUIRE(captured.eye.has_value());
        CHECK(captured.eye->z == doctest::Approx(3.0));
        REQUIRE(captured.target.has_value());
        CHECK(captured.target->z == doctest::Approx(0.5));
        REQUIRE(captured.overlays.has_value());
        CHECK(captured.overlays->size() == 2U);
        CHECK(captured.overwrite);
    }

    {
        auto rep_hex8 = runReq(
            {{"cmd", "render"}, {"args", {{"output", "/tmp/a.png"}, {"background", "#10203080"}}}},
            ctx, hooks);
        CHECK(rep_hex8.ok);
        REQUIRE(captured.background.has_value());
        CHECK(captured.background->r == 0x10);
        CHECK(captured.background->g == 0x20);
        CHECK(captured.background->b == 0x30);
        CHECK(captured.background->a == 0x80);
        CHECK_FALSE(captured.focus_link.has_value());

        auto rep_rgb =
            runReq({{"cmd", "render"},
                    {"args", {{"output", "/tmp/b.png"}, {"background", {0.0, 0.5, 1.0}}}}},
                   ctx, hooks);
        CHECK(rep_rgb.ok);
        REQUIRE(captured.background.has_value());
        CHECK(captured.background->r == 0);
        CHECK(captured.background->g == 128);
        CHECK(captured.background->b == 255);
        CHECK(captured.background->a == 255);

        auto rep_rgba =
            runReq({{"cmd", "render"},
                    {"args", {{"output", "/tmp/c.png"}, {"background", {1.0, 0.0, 0.5, 0.25}}}}},
                   ctx, hooks);
        CHECK(rep_rgba.ok);
        REQUIRE(captured.background.has_value());
        CHECK(captured.background->r == 255);
        CHECK(captured.background->g == 0);
        CHECK(captured.background->b == 128);
        CHECK(captured.background->a == 64);
    }
}

TEST_CASE("agent_protocol: batch errors, nested rejection, check-failure modes, and summary mode") {
    auto robot = makeRichRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    CHECK_FALSE(runReq({{"cmd", "batch"}, {"args", {{"extra", 1}}}}, ctx).ok);
    CHECK_FALSE(runReq({{"cmd", "batch"},
                        {"args", {{"stop_on_check_failure", "yes"}, {"commands", json::array()}}}},
                       ctx)
                    .ok);
    CHECK_FALSE(
        runReq({{"cmd", "batch"}, {"args", {{"summary", 1}, {"commands", json::array()}}}}, ctx)
            .ok);
    CHECK_FALSE(runReq({{"cmd", "batch"}, {"args", {{"commands", "not_array"}}}}, ctx).ok);

    {
        json too_many = json::array();
        for (size_t i = 0; i <= agent::kMaxBatchSteps; ++i) {
            too_many.push_back({{"cmd", "tree"}});
        }
        auto rep = runReq({{"cmd", "batch"}, {"args", {{"commands", too_many}}}}, ctx);
        CHECK_FALSE(rep.ok);
        CHECK(rep.body["error"]["code"] == "invalid_argument");
    }

    {
        auto rep_non_obj =
            runReq({{"cmd", "batch"}, {"args", {{"commands", json::array({123})}}}}, ctx);
        CHECK_FALSE(rep_non_obj.ok);
        CHECK(rep_non_obj.body["result"]["failed_index"] == 0);

        auto rep_unk =
            runReq({{"cmd", "batch"},
                    {"args", {{"commands", json::array({json{{"cmd", "tree"}, {"extra", 1}}})}}}},
                   ctx);
        CHECK_FALSE(rep_unk.ok);

        auto rep_no_cmd = runReq(
            {{"cmd", "batch"}, {"args", {{"commands", json::array({json::object()})}}}}, ctx);
        CHECK_FALSE(rep_no_cmd.ok);
        CHECK(rep_no_cmd.body["error"]["field"] == "commands[0].cmd");

        auto rep_bad_cmd = runReq(
            {{"cmd", "batch"}, {"args", {{"commands", json::array({json{{"cmd", 42}}})}}}}, ctx);
        CHECK_FALSE(rep_bad_cmd.ok);
        CHECK(rep_bad_cmd.body["error"]["field"] == "commands[0].cmd");

        auto rep_nested = runReq(
            {{"cmd", "batch"},
             {"args",
              {{"commands",
                json::array({json{{"cmd", "batch"}, {"args", {{"commands", json::array()}}}}})}}}},
            ctx);
        CHECK_FALSE(rep_nested.ok);
        CHECK(rep_nested.body["error"]["code"] == "invalid_argument");
    }

    {
        auto rep = runReq(
            {{"cmd", "batch"},
             {"args",
              {{"commands",
                json::array({json{{"cmd", "rename-robot"}, {"args", {{"name", "mid_fail_bot"}}}},
                             json{{"cmd", "get-link"}, {"args", {{"link", "no_such_link"}}}}})}}}},
            ctx);
        CHECK_FALSE(rep.ok);
        CHECK(rep.changed);
        CHECK(rep.body["result"]["completed"] == 1);
        CHECK(rep.body["result"]["failed_index"] == 1);
    }

    {
        auto col_fail =
            runReq({{"cmd", "batch"},
                    {"args",
                     {{"stop_on_check_failure", true},
                      {"commands", json::array({json{{"cmd", "self-collision"},
                                                     {"args", {{"min_tested_pairs", 9999}}}},
                                                json{{"cmd", "stats"}}})}}}},
                   ctx);
        CHECK_FALSE(col_fail.ok);
        CHECK(col_fail.body["error"]["code"] == "collision_failed");
        CHECK(col_fail.body["result"]["failed_index"] == 0);
    }

    {
        auto rep = runReq(
            {{"cmd", "batch"},
             {"args",
              {{"summary", true},
               {"commands",
                json::array({json{{"cmd", "rename-robot"}, {"args", {{"name", "batch_bot"}}}},
                             json{{"cmd", "compute-inertia"},
                                  {"args", {{"link", "base"}, {"mass", 2.0}, {"apply", false}}}},
                             json{{"cmd", "fit-collision"},
                                  {"args", {{"link", "arm"}, {"shape", "box"}, {"apply", false}}}},
                             json{{"cmd", "stats"}}})}}}},
            ctx);
        CHECK(rep.ok);
        CHECK(rep.changed);
        const auto& steps = rep.body["result"]["steps"];
        REQUIRE(steps.size() == 4U);
        CHECK_FALSE(steps[0].contains("result"));
        CHECK(steps[1].contains("result"));
        CHECK(steps[2].contains("result"));
        CHECK(steps[3].contains("result"));
    }

    {
        auto invalid_robot = buildRobotChecked(R"(
            <robot name="bad_bot">
                <link name="a"><visual><geometry><box size="0.1 0.1 0.1"/></geometry></visual></link>
                <link name="b"><visual><geometry><box size="0.1 0.1 0.1"/></geometry></visual></link>
                <joint name="j1" type="revolute">
                    <parent link="a"/><child link="b"/>
                </joint>
            </robot>
        )");
        ops::EditContext bad_ctx{invalid_robot, nullptr, Shader{}};

        auto stop_rep = runReq(
            {{"cmd", "batch"},
             {"args",
              {{"stop_on_check_failure", true},
               {"commands", json::array({json{{"cmd", "validate"}}, json{{"cmd", "stats"}}})}}}},
            bad_ctx);
        CHECK_FALSE(stop_rep.ok);
        CHECK(stop_rep.body["error"]["code"] == "validation_failed");
        CHECK(stop_rep.body["result"]["failed_index"] == 0);
        CHECK(stop_rep.body["result"]["steps"][0]["result"]["errors"].get<size_t>() >= 1U);

        auto cont_rep = runReq(
            {{"cmd", "batch"},
             {"args",
              {{"stop_on_check_failure", false},
               {"commands", json::array({json{{"cmd", "validate"}}, json{{"cmd", "stats"}}})}}}},
            bad_ctx);
        CHECK(cont_rep.ok);
        CHECK(cont_rep.body["result"]["completed"] == 2);
    }
}

TEST_CASE(
    "agent_protocol: inspection commands (get-robot, get-joint, materials, pose, transform, "
    "bounds, validate, self-collision, export)") {
    auto robot = makeRichRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    {
        CHECK_FALSE(runReq({{"cmd", "get-robot"}, {"args", {{"extra", 1}}}}, ctx).ok);
        auto rep = runReq({{"cmd", "get-robot"}}, ctx);
        CHECK(rep.ok);
        CHECK(rep.body["result"]["name"] == "proto_bot");
        CHECK(rep.body["result"]["root"] == "base");
        CHECK(rep.body["result"]["links"].size() == 5U);
        CHECK(rep.body["result"]["joints"].size() == 4U);
        CHECK(rep.body["result"]["materials"].size() == 1U);
        CHECK(rep.body["result"]["transmissions_count"] == 1);
        CHECK(rep.body["result"]["extra_xml_count"] == 1);
    }

    {
        CHECK_FALSE(runReq({{"cmd", "get-joint"}, {"args", {{"extra", 1}}}}, ctx).ok);
        CHECK_FALSE(runReq({{"cmd", "get-joint"}, {"args", json::object()}}, ctx).ok);
        CHECK_FALSE(runReq({{"cmd", "get-joint"}, {"args", {{"joint", "missing"}}}}, ctx).ok);

        auto sh = runReq({{"cmd", "get-joint"}, {"args", {{"joint", "shoulder"}}}}, ctx);
        CHECK(sh.ok);
        CHECK(sh.body["result"]["type"] == "revolute");
        CHECK(sh.body["result"]["limit"]["upper"] == doctest::Approx(1.5));
        CHECK(sh.body["result"]["dynamics"]["damping"] == doctest::Approx(0.2));
        CHECK(sh.body["result"]["calibration"]["rising"] == doctest::Approx(0.01));
        CHECK(sh.body["result"]["safety_controller"]["k_velocity"] == doctest::Approx(10.0));
        CHECK(isExplicitNull(sh.body.at("result"), "mimic"));

        auto fg = runReq({{"cmd", "get-joint"}, {"args", {{"joint", "finger_joint"}}}}, ctx);
        CHECK(fg.ok);
        CHECK(fg.body["result"]["mimic"]["joint"] == "shoulder");
        CHECK(fg.body["result"]["mimic"]["multiplier"] == doctest::Approx(0.5));

        auto sm = runReq({{"cmd", "get-joint"}, {"args", {{"joint", "sensor_mount"}}}}, ctx);
        CHECK(sm.ok);
        CHECK(isExplicitNull(sm.body.at("result"), "limit"));
        CHECK(isExplicitNull(sm.body.at("result"), "axis"));
    }

    {
        CHECK_FALSE(runReq({{"cmd", "get-materials"}, {"args", {{"extra", 1}}}}, ctx).ok);
        auto rep = runReq({{"cmd", "get-materials"}}, ctx);
        CHECK(rep.ok);
        REQUIRE(rep.body["result"]["materials"].size() == 1U);
        CHECK(rep.body["result"]["materials"][0]["name"] == "steel");
        CHECK(rep.body["result"]["materials"][0]["rgba"][2] == doctest::Approx(0.6));
    }

    {
        CHECK_FALSE(runReq({{"cmd", "get-pose"}, {"args", {{"extra", 1}}}}, ctx).ok);
        auto rep = runReq({{"cmd", "get-pose"}}, ctx);
        CHECK(rep.ok);
        const auto& joints = rep.body["result"]["joints"];
        CHECK(joints.size() == 3U);
        bool saw_mimic = false;
        bool saw_continuous = false;
        for (const auto& j : joints) {
            if (j["name"] == "finger_joint") {
                saw_mimic = j["is_mimic"].get<bool>() && j["mimic_joint"] == "shoulder";
            }
            if (j["name"] == "wrist") {
                saw_continuous = isExplicitNull(j, "lower") && isExplicitNull(j, "upper");
            }
        }
        CHECK(saw_mimic);
        CHECK(saw_continuous);
    }

    {
        CHECK_FALSE(runReq({{"cmd", "get-transform"}, {"args", {{"extra", 1}}}}, ctx).ok);
        CHECK_FALSE(runReq({{"cmd", "get-transform"}, {"args", json::object()}}, ctx).ok);
        CHECK_FALSE(
            runReq({{"cmd", "get-transform"}, {"args", {{"link", "arm"}, {"joint", "shoulder"}}}},
                   ctx)
                .ok);
        CHECK_FALSE(runReq({{"cmd", "get-transform"}, {"args", {{"link", 123}}}}, ctx).ok);
        CHECK_FALSE(runReq({{"cmd", "get-transform"}, {"args", {{"joint", 123}}}}, ctx).ok);
        CHECK_FALSE(runReq({{"cmd", "get-transform"}, {"args", {{"link", "missing"}}}}, ctx).ok);
        CHECK_FALSE(runReq({{"cmd", "get-transform"}, {"args", {{"joint", "missing"}}}}, ctx).ok);

        auto tf_link = runReq({{"cmd", "get-transform"}, {"args", {{"link", "arm"}}}}, ctx);
        CHECK(tf_link.ok);
        CHECK(tf_link.body["result"]["target_type"] == "link");
        CHECK(tf_link.body["result"]["target"] == "arm");
        CHECK(tf_link.body["result"]["xyz"][2] == doctest::Approx(0.2));
        CHECK(tf_link.body["result"]["matrix"].size() == 4U);

        auto tf_joint = runReq({{"cmd", "get-transform"}, {"args", {{"joint", "wrist"}}}}, ctx);
        CHECK(tf_joint.ok);
        CHECK(tf_joint.body["result"]["target_type"] == "joint");
        CHECK(tf_joint.body["result"]["target"] == "wrist");
        CHECK(tf_joint.body["result"]["xyz"][2] == doctest::Approx(0.7));
    }

    {
        CHECK_FALSE(runReq({{"cmd", "bounds"}, {"args", {{"extra", 1}}}}, ctx).ok);
        CHECK_FALSE(runReq({{"cmd", "bounds"}, {"args", {{"link", 42}}}}, ctx).ok);
        CHECK_FALSE(runReq({{"cmd", "bounds"}, {"args", {{"link", "missing"}}}}, ctx).ok);

        auto all_b = runReq({{"cmd", "bounds"}}, ctx);
        CHECK(all_b.ok);
        CHECK(all_b.body["result"]["valid"] == true);
        CHECK(all_b.body["result"]["size"].size() == 3U);

        auto link_b = runReq({{"cmd", "bounds"}, {"args", {{"link", "base"}}}}, ctx);
        CHECK(link_b.ok);
        CHECK(link_b.body["result"]["valid"] == true);
        CHECK(link_b.body["result"]["size"][0] == doctest::Approx(0.4));

        auto empty_b = runReq({{"cmd", "bounds"}, {"args", {{"link", "sensor"}}}}, ctx);
        CHECK(empty_b.ok);
        CHECK(empty_b.body["result"]["valid"] == false);
        CHECK(isExplicitNull(empty_b.body.at("result"), "min"));
        CHECK(isExplicitNull(empty_b.body.at("result"), "center"));
    }

    {
        CHECK_FALSE(runReq({{"cmd", "validate"}, {"args", {{"strict", "yes"}}}}, ctx).ok);
        CHECK_FALSE(
            runReq({{"cmd", "self-collision"}, {"args", {{"min_tested_pairs", -1}}}}, ctx).ok);
        CHECK_FALSE(
            runReq({{"cmd", "self-collision"}, {"args", {{"min_tested_pairs", "2"}}}}, ctx).ok);
        CHECK_FALSE(runReq({{"cmd", "export-urdf"}, {"args", {{"target_dir", 123}}}}, ctx).ok);
    }
}

TEST_CASE("agent_protocol: add-joint full schema, all geometry types, and error field remapping") {
    TempDir tmp("agent_proto_mesh");
    const std::filesystem::path stl_path = tmp.path / "cube.stl";
    writeUnitCubeStl(stl_path);

    auto robot = makeRichRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    int mutated_count = 0;
    agent::ExecutionHooks hooks;
    hooks.on_mutated = [&]() { ++mutated_count; };

    {
        auto rep = runReq(
            {{"cmd", "add-joint"},
             {"args",
              {{"parent", "hand"},
               {"name", "tool_joint"},
               {"child_link", "tool_link"},
               {"type", "revolute"},
               {"origin", {{"xyz", {0.0, 0.0, 0.1}}, {"rpy", {0.0, 0.0, 0.0}}}},
               {"axis", {0.0, 0.0, 1.0}},
               {"limit", {{"lower", -1.0}, {"upper", 1.0}, {"effort", 8.0}, {"velocity", 2.0}}},
               {"dynamics", {{"damping", 0.3}, {"friction", 0.05}}},
               {"mimic", {{"joint", "shoulder"}, {"multiplier", 1.0}, {"offset", 0.0}}},
               {"calibration", {{"rising", 0.02}, {"falling", -0.02}}},
               {"safety_controller",
                {{"k_velocity", 4.0},
                 {"k_position", 2.0},
                 {"soft_lower_limit", -0.9},
                 {"soft_upper_limit", 0.9}}},
               {"child_inertial",
                {{"origin", {{"xyz", {0.0, 0.0, 0.05}}, {"rpy", {0.0, 0.0, 0.0}}}},
                 {"mass", 1.5},
                 {"inertia",
                  {{"ixx", 0.02},
                   {"iyy", 0.02},
                   {"izz", 0.02},
                   {"ixy", 0.0},
                   {"ixz", 0.0},
                   {"iyz", 0.0}}}}},
               {"child_visuals",
                {{{"name", "v_box"}, {"geometry", {{"type", "box"}, {"size", {0.1, 0.1, 0.1}}}}},
                 {{"name", "v_cyl"},
                  {"geometry", {{"type", "cylinder"}, {"radius", 0.03}, {"length", 0.12}}}},
                 {{"name", "v_sph"}, {"geometry", {{"type", "sphere"}, {"radius", 0.04}}}},
                 {{"name", "v_mesh"},
                  {"geometry",
                   {{"type", "mesh"},
                    {"filename", stl_path.string()},
                    {"scale", {0.1, 0.1, 0.1}}}}},
                 {{"name", "v_default_box"}}}},
               {"child_collisions",
                {{{"name", "c_cyl"},
                  {"origin", {{"xyz", {0.0, 0.0, 0.02}}}},
                  {"geometry", {{"type", "cylinder"}, {"radius", 0.03}, {"length", 0.1}}}},
                 {{"name", "c_default_box"}}}}}}},
            ctx, hooks);
        CHECK(rep.ok);
        CHECK(rep.changed);
        CHECK(mutated_count == 1);

        auto ln = runReq({{"cmd", "get-link"}, {"args", {{"link", "tool_link"}}}}, ctx);
        CHECK(ln.ok);
        REQUIRE(ln.body["result"]["visuals"].size() == 5U);
        CHECK(ln.body["result"]["visuals"][0]["geometry"]["type"] == "box");
        CHECK(ln.body["result"]["visuals"][1]["geometry"]["type"] == "cylinder");
        CHECK(ln.body["result"]["visuals"][2]["geometry"]["type"] == "sphere");
        CHECK(ln.body["result"]["visuals"][3]["geometry"]["type"] == "mesh");
        CHECK(ln.body["result"]["visuals"][4]["geometry"]["type"] == "box");
        REQUIRE(ln.body["result"]["collisions"].size() == 2U);
        CHECK(ln.body["result"]["collisions"][0]["geometry"]["type"] == "cylinder");
        CHECK(ln.body["result"]["collisions"][1]["geometry"]["type"] == "box");
    }

    auto checkAddInvalid = [&](const json& args_obj) {
        auto rep = runReq({{"cmd", "add-joint"}, {"args", args_obj}}, ctx);
        CHECK_FALSE(rep.ok);
        return rep.body["error"];
    };

    CHECK(checkAddInvalid(
              {{"parent", "base"}, {"name", "j"}, {"child_link", "c"}, {"extra", 1}})["code"] ==
          "invalid_argument");
    CHECK(checkAddInvalid({{"parent", "base"}, {"name", "j"}})["code"] == "invalid_argument");
    CHECK(
        checkAddInvalid(
            {{"parent", "base"}, {"name", "j"}, {"child_link", "c"}, {"type", "ball"}})["field"] ==
        "type");
    CHECK(checkAddInvalid({{"parent", "base"},
                           {"name", "j"},
                           {"child_link", "c"},
                           {"origin", {{"xyz", {0, 0, 0}}, {"extra", 1}}}})["code"] ==
          "invalid_argument");
    CHECK(checkAddInvalid(
              {{"parent", "base"}, {"name", "j"}, {"child_link", "c"}, {"origin", 5}})["code"] ==
          "invalid_argument");
    CHECK(checkAddInvalid({{"parent", "base"},
                           {"name", "j"},
                           {"child_link", "c"},
                           {"limit", {{"lower", 0}, {"extra", 1}}}})["code"] == "invalid_argument");
    CHECK(checkAddInvalid({{"parent", "base"},
                           {"name", "j"},
                           {"child_link", "c"},
                           {"limit", {{"lower", "bad"}}}})["code"] == "invalid_argument");
    CHECK(checkAddInvalid({{"parent", "base"},
                           {"name", "j"},
                           {"child_link", "c"},
                           {"dynamics", {{"extra", 1}}}})["code"] == "invalid_argument");
    CHECK(checkAddInvalid({{"parent", "base"},
                           {"name", "j"},
                           {"child_link", "c"},
                           {"mimic", {{"extra", 1}}}})["code"] == "invalid_argument");
    CHECK(checkAddInvalid({{"parent", "base"},
                           {"name", "j"},
                           {"child_link", "c"},
                           {"calibration", {{"extra", 1}}}})["code"] == "invalid_argument");
    CHECK(checkAddInvalid({{"parent", "base"},
                           {"name", "j"},
                           {"child_link", "c"},
                           {"safety_controller", {{"extra", 1}}}})["code"] == "invalid_argument");
    CHECK(checkAddInvalid({{"parent", "base"},
                           {"name", "j"},
                           {"child_link", "c"},
                           {"child_inertial", {{"extra", 1}}}})["code"] == "invalid_argument");
    CHECK(checkAddInvalid({{"parent", "base"},
                           {"name", "j"},
                           {"child_link", "c"},
                           {"child_inertial", {{"origin", 123}}}})["code"] == "invalid_argument");
    CHECK(checkAddInvalid({{"parent", "base"},
                           {"name", "j"},
                           {"child_link", "c"},
                           {"child_inertial", {{"mass", "bad"}}}})["code"] == "invalid_argument");
    CHECK(checkAddInvalid({{"parent", "base"},
                           {"name", "j"},
                           {"child_link", "c"},
                           {"child_inertial", {{"inertia", {{"extra", 1}}}}}})["code"] ==
          "invalid_argument");
    CHECK(checkAddInvalid({{"parent", "base"},
                           {"name", "j"},
                           {"child_link", "c"},
                           {"child_visuals", "not_array"}})["code"] == "invalid_argument");
    CHECK(checkAddInvalid({{"parent", "base"},
                           {"name", "j"},
                           {"child_link", "c"},
                           {"child_visuals", {{{"extra", 1}}}}})["code"] == "invalid_argument");
    CHECK(checkAddInvalid({{"parent", "base"},
                           {"name", "j"},
                           {"child_link", "c"},
                           {"child_visuals", {{{"material", 123}}}}})["code"] ==
          "invalid_argument");
    CHECK(checkAddInvalid({{"parent", "base"},
                           {"name", "j"},
                           {"child_link", "c"},
                           {"child_collisions", "not_array"}})["code"] == "invalid_argument");
    CHECK(checkAddInvalid({{"parent", "base"},
                           {"name", "j"},
                           {"child_link", "c"},
                           {"child_collisions", {{{"extra", 1}}}}})["code"] == "invalid_argument");
    CHECK(checkAddInvalid({{"parent", "base"},
                           {"name", "j"},
                           {"child_link", "c"},
                           {"child_collisions", {{{"origin", 99}}}}})["code"] ==
          "invalid_argument");

    for (const json& bad_geom :
         {json(42), json::object(), json{{"type", "cone"}}, json{{"type", "box"}},
          json{{"type", "box"}, {"size", {1, 1, 1}}, {"extra", 1}},
          json{{"type", "cylinder"}, {"radius", 1}},
          json{{"type", "cylinder"}, {"radius", 1}, {"length", 1}, {"extra", 1}},
          json{{"type", "sphere"}}, json{{"type", "sphere"}, {"radius", 1}, {"extra", 1}},
          json{{"type", "mesh"}}, json{{"type", "mesh"}, {"filename", "a.stl"}, {"extra", 1}},
          json{{"type", "mesh"}, {"filename", "a.stl"}, {"scale", {1, 2}}}}) {
        CHECK(checkAddInvalid({{"parent", "base"},
                               {"name", "j_geom"},
                               {"child_link", "c_geom"},
                               {"child_visuals", {{{"geometry", bad_geom}}}}})["code"] ==
              "invalid_argument");
    }

    // ops::addJoint reports internal field names (parent_link, joint_name, child.*); protocol
    // remaps them to wire field names.
    CHECK(checkAddInvalid(
              {{"parent", "missing_parent"}, {"name", "j2"}, {"child_link", "c2"}})["field"] ==
          "parent");
    CHECK(checkAddInvalid(
              {{"parent", "base"}, {"name", "shoulder"}, {"child_link", "c2"}})["field"] == "name");
    CHECK(checkAddInvalid({{"parent", "base"},
                           {"name", "j3"},
                           {"child_link", "c3"},
                           {"child_inertial", {{"mass", -1.0}}}})["field"]
              .get<std::string>()
              .rfind("child_inertial", 0) == 0);
    CHECK(checkAddInvalid(
              {{"parent", "base"},
               {"name", "j4"},
               {"child_link", "c4"},
               {"child_visuals",
                {{{"geometry", {{"type", "box"}, {"size", {-1.0, 1.0, 1.0}}}}}}}})["field"]
              .get<std::string>()
              .rfind("child_visuals", 0) == 0);
    CHECK(checkAddInvalid(
              {{"parent", "base"},
               {"name", "j5"},
               {"child_link", "c5"},
               {"child_collisions",
                {{{"geometry",
                   {{"type", "cylinder"}, {"radius", -1.0}, {"length", 1.0}}}}}}})["field"]
              .get<std::string>()
              .rfind("child_collisions", 0) == 0);
}

TEST_CASE("agent_protocol: structural mutations (delete, reparent, rename, clone, mirror)") {
    auto robot = makeRichRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    int mutated = 0;
    agent::ExecutionHooks hooks;
    hooks.on_mutated = [&]() { ++mutated; };

    {
        CHECK_FALSE(runReq({{"cmd", "reparent-joint"}, {"args", {{"extra", 1}}}}, ctx, hooks).ok);
        CHECK_FALSE(
            runReq(
                {{"cmd", "reparent-joint"},
                 {"args",
                  {{"joint", "wrist"}, {"parent", "base"}, {"preserve_world_transform", "yes"}}}},
                ctx, hooks)
                .ok);
        auto cyc = runReq(
            {{"cmd", "reparent-joint"}, {"args", {{"joint", "shoulder"}, {"parent", "hand"}}}}, ctx,
            hooks);
        CHECK_FALSE(cyc.ok);
        CHECK(cyc.body["error"]["code"] == "cycle");

        auto rep =
            runReq({{"cmd", "reparent-joint"},
                    {"args",
                     {{"joint", "wrist"}, {"parent", "base"}, {"preserve_world_transform", true}}}},
                   ctx, hooks);
        CHECK(rep.ok);
        CHECK(rep.changed);
        CHECK(rep.body["result"]["joint"] == "wrist");
        CHECK(rep.body["result"]["parent"] == "base");
        CHECK(mutated == 1);
    }

    {
        CHECK_FALSE(runReq({{"cmd", "rename-link"}, {"args", {{"extra", 1}}}}, ctx, hooks).ok);
        CHECK_FALSE(
            runReq({{"cmd", "rename-joint"}, {"args", {{"old_name", "shoulder"}}}}, ctx, hooks).ok);

        auto rl = runReq(
            {{"cmd", "rename-link"}, {"args", {{"old_name", "sensor"}, {"new_name", "imu"}}}}, ctx,
            hooks);
        CHECK(rl.ok);
        CHECK(rl.changed);

        auto rj = runReq({{"cmd", "rename-joint"},
                          {"args", {{"old_name", "shoulder"}, {"new_name", "shoulder_main"}}}},
                         ctx, hooks);
        CHECK(rj.ok);
        CHECK(rj.changed);
        CHECK(rj.body.contains("warnings"));

        auto rm = runReq({{"cmd", "material-rename"},
                          {"args", {{"old_name", "steel"}, {"new_name", "brushed_steel"}}}},
                         ctx, hooks);
        CHECK(rm.ok);
        CHECK(rm.changed);
    }

    {
        CHECK_FALSE(runReq({{"cmd", "clone-subtree"}, {"args", {{"extra", 1}}}}, ctx, hooks).ok);
        CHECK_FALSE(runReq({{"cmd", "clone-subtree"}, {"args", json::object()}}, ctx, hooks).ok);
        CHECK_FALSE(
            runReq({{"cmd", "clone-subtree"}, {"args", {{"link", "base"}}}}, ctx, hooks).ok);

        auto cl = runReq({{"cmd", "clone-subtree"}, {"args", {{"link", "arm"}}}}, ctx, hooks);
        CHECK(cl.ok);
        CHECK(cl.changed);
        CHECK(cl.body["result"]["root_joint"].is_string());
        CHECK(cl.body["result"]["root_link"].is_string());
        CHECK(cl.body["result"]["link_map"].is_object());
        CHECK(cl.body["result"]["joint_map"].is_object());
    }

    {
        CHECK_FALSE(runReq({{"cmd", "mirror-subtree"}, {"args", {{"extra", 1}}}}, ctx, hooks).ok);
        CHECK_FALSE(runReq({{"cmd", "mirror-subtree"}, {"args", {{"link", "arm"}, {"axis", "w"}}}},
                           ctx, hooks)
                        .ok);
        CHECK_FALSE(runReq({{"cmd", "mirror-subtree"},
                            {"args", {{"link", "arm"}, {"mirror_mesh_scale", "yes"}}}},
                           ctx, hooks)
                        .ok);

        auto mx = runReq({{"cmd", "mirror-subtree"},
                          {"args",
                           {{"link", "arm"},
                            {"axis", "x"},
                            {"find", "arm"},
                            {"replace", "arm_mx"},
                            {"mirror_mesh_scale", true}}}},
                         ctx, hooks);
        CHECK(mx.ok);
        CHECK(mx.changed);

        auto mz = runReq({{"cmd", "mirror-subtree"},
                          {"args", {{"link", "arm"}, {"axis", "Z"}, {"replace", "arm_mz"}}}},
                         ctx, hooks);
        CHECK(mz.ok);
        CHECK(mz.changed);
    }

    {
        auto del_root = runReq({{"cmd", "delete-link"}, {"args", {{"link", "base"}}}}, ctx, hooks);
        CHECK_FALSE(del_root.ok);

        auto del_arm = runReq({{"cmd", "delete-link"}, {"args", {{"link", "arm"}}}}, ctx, hooks);
        CHECK(del_arm.ok);
        CHECK(del_arm.changed);
        CHECK(del_arm.body["result"]["root_joint"] == "shoulder_main");
        CHECK(del_arm.body["result"]["deleted_links"].size() >= 1U);
        CHECK(del_arm.body.contains("warnings"));

        auto del_j =
            runReq({{"cmd", "delete-joint"}, {"args", {{"joint", "sensor_mount"}}}}, ctx, hooks);
        CHECK(del_j.ok);
        CHECK(del_j.changed);
        CHECK(del_j.body["result"]["root_joint"] == "sensor_mount");
    }
}

TEST_CASE("agent_protocol: update-link and update-joint patching") {
    auto robot = makeRichRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    int mutated = 0;
    agent::ExecutionHooks hooks;
    hooks.on_mutated = [&]() { ++mutated; };

    CHECK_FALSE(runReq({{"cmd", "update-link"}, {"args", {{"link", "base"}}}}, ctx, hooks).ok);
    CHECK_FALSE(
        runReq({{"cmd", "update-link"}, {"args", {{"link", "base"}, {"patch", 123}}}}, ctx, hooks)
            .ok);
    CHECK_FALSE(
        runReq({{"cmd", "update-link"}, {"args", {{"link", "base"}, {"patch", {{"extra", 1}}}}}},
               ctx, hooks)
            .ok);
    CHECK_FALSE(runReq({{"cmd", "update-link"},
                        {"args", {{"link", "base"}, {"patch", {{"inertial", {{"extra", 1}}}}}}}},
                       ctx, hooks)
                    .ok);
    CHECK_FALSE(runReq({{"cmd", "update-link"},
                        {"args", {{"link", "base"}, {"patch", {{"inertial", {{"origin", 1}}}}}}}},
                       ctx, hooks)
                    .ok);
    CHECK_FALSE(runReq({{"cmd", "update-link"},
                        {"args", {{"link", "base"}, {"patch", {{"inertial", {{"mass", "x"}}}}}}}},
                       ctx, hooks)
                    .ok);
    CHECK_FALSE(
        runReq(
            {{"cmd", "update-link"},
             {"args", {{"link", "base"}, {"patch", {{"inertial", {{"inertia", {{"bad", 1}}}}}}}}}},
            ctx, hooks)
            .ok);
    CHECK_FALSE(runReq({{"cmd", "update-link"},
                        {"args", {{"link", "base"}, {"patch", {{"visuals", "not_arr"}}}}}},
                       ctx, hooks)
                    .ok);
    CHECK_FALSE(runReq({{"cmd", "update-link"},
                        {"args", {{"link", "base"}, {"patch", {{"collisions", "not_arr"}}}}}},
                       ctx, hooks)
                    .ok);
    CHECK_FALSE(
        runReq({{"cmd", "update-link"},
                {"args",
                 {{"link", "base"}, {"patch", {{"visuals", json::array({json{{"index", 0}}})}}}}}},
               ctx, hooks)
            .ok);
    CHECK_FALSE(
        runReq({{"cmd", "update-link"},
                {"args",
                 {{"link", "base"},
                  {"patch", {{"visuals", json::array({json{{"op", "append"}, {"index", 0}}})}}}}}},
               ctx, hooks)
            .ok);
    CHECK_FALSE(
        runReq({{"cmd", "update-link"},
                {"args",
                 {{"link", "base"},
                  {"patch",
                   {{"visuals",
                     json::array({json{{"op", "remove"}, {"index", 0}, {"name", "nope"}}})}}}}}},
               ctx, hooks)
            .ok);
    CHECK_FALSE(runReq({{"cmd", "update-link"},
                        {"args",
                         {{"link", "base"},
                          {"patch", {{"visuals", json::array({json{{"op", "bogus"}}})}}}}}},
                       ctx, hooks)
                    .ok);
    CHECK_FALSE(runReq({{"cmd", "update-link"},
                        {"args",
                         {{"link", "base"},
                          {"patch", {{"visuals", json::array({json{{"op", "update"}}})}}}}}},
                       ctx, hooks)
                    .ok);
    CHECK_FALSE(
        runReq({{"cmd", "update-link"},
                {"args",
                 {{"link", "base"},
                  {"patch", {{"visuals", json::array({json{{"op", "update"}, {"index", -1}}})}}}}}},
               ctx, hooks)
            .ok);
    CHECK_FALSE(runReq({{"cmd", "update-link"},
                        {"args",
                         {{"link", "base"},
                          {"patch",
                           {{"visuals", json::array({json{
                                            {"op", "update"}, {"index", 0}, {"origin", 99}}})}}}}}},
                       ctx, hooks)
                    .ok);
    CHECK_FALSE(
        runReq({{"cmd", "update-link"},
                {"args",
                 {{"link", "base"},
                  {"patch",
                   {{"visuals",
                     json::array({json{{"op", "update"}, {"index", 0}, {"material", 99}}})}}}}}},
               ctx, hooks)
            .ok);
    CHECK_FALSE(
        runReq(
            {{"cmd", "update-link"},
             {"args",
              {{"link", "base"},
               {"patch",
                {{"collisions", json::array({json{{"op", "append"}, {"material", "steel"}}})}}}}}},
            ctx, hooks)
            .ok);

    {
        auto upd =
            runReq({{"cmd", "update-link"},
                    {"args",
                     {{"link", "base"},
                      {"patch",
                       {{"inertial",
                         {{"origin", {{"xyz", {0.0, 0.0, 0.05}}, {"rpy", {0.0, 0.0, 0.0}}}},
                          {"mass", 3.0},
                          {"inertia", {{"ixx", 0.2}, {"iyy", 0.2}, {"izz", 0.2}}}}},
                        {"visuals",
                         {{{"op", "update"},
                           {"index", 0},
                           {"name", nullptr},
                           {"origin", {{"xyz", {0.0, 0.0, 0.01}}}},
                           {"material", nullptr},
                           {"geometry", {{"type", "sphere"}, {"radius", 0.25}}}}}},
                        {"collisions",
                         {{{"op", "append"},
                           {"name", "extra_col"},
                           {"geometry", {{"type", "cylinder"}, {"radius", 0.1}, {"length", 0.2}}}},
                          {{"op", "update"},
                           {"index", 0},
                           {"name", "renamed_col"},
                           {"origin", nullptr},
                           {"geometry", {{"type", "box"}, {"size", {0.3, 0.3, 0.2}}}}},
                          {{"op", "remove"}, {"index", 1}}}}}}}}},
                   ctx, hooks);
        CHECK(upd.ok);
        CHECK(upd.changed);
        CHECK(upd.body["result"]["inertial"]["mass"] == doctest::Approx(3.0));
        CHECK(isExplicitNull(upd.body.at("result").at("visuals").at(0), "name"));
        CHECK(isExplicitNull(upd.body.at("result").at("visuals").at(0), "material"));
        CHECK(upd.body["result"]["visuals"][0]["geometry"]["type"] == "sphere");
        REQUIRE(upd.body["result"]["collisions"].size() == 1U);
        CHECK(upd.body["result"]["collisions"][0]["name"] == "renamed_col");

        auto clr_in = runReq({{"cmd", "update-link"},
                              {"args", {{"link", "base"}, {"patch", {{"inertial", nullptr}}}}}},
                             ctx, hooks);
        CHECK(clr_in.ok);
        CHECK(clr_in.changed);
        CHECK(isExplicitNull(clr_in.body.at("result"), "inertial"));
    }

    CHECK_FALSE(runReq({{"cmd", "update-joint"}, {"args", {{"extra", 1}}}}, ctx, hooks).ok);
    CHECK_FALSE(
        runReq({{"cmd", "update-joint"}, {"args", {{"joint", "shoulder"}}}}, ctx, hooks).ok);
    CHECK_FALSE(
        runReq({{"cmd", "update-joint"}, {"args", {{"joint", "shoulder"}, {"patch", "bad"}}}}, ctx,
               hooks)
            .ok);
    CHECK_FALSE(runReq({{"cmd", "update-joint"},
                        {"args", {{"joint", "shoulder"}, {"patch", {{"extra", 1}}}}}},
                       ctx, hooks)
                    .ok);
    CHECK_FALSE(runReq({{"cmd", "update-joint"},
                        {"args", {{"joint", "shoulder"}, {"patch", {{"type", 123}}}}}},
                       ctx, hooks)
                    .ok);
    CHECK_FALSE(runReq({{"cmd", "update-joint"},
                        {"args", {{"joint", "shoulder"}, {"patch", {{"type", "hinge"}}}}}},
                       ctx, hooks)
                    .ok);
    CHECK_FALSE(runReq({{"cmd", "update-joint"},
                        {"args", {{"joint", "shoulder"}, {"patch", {{"axis", {1, 2}}}}}}},
                       ctx, hooks)
                    .ok);
    CHECK_FALSE(runReq({{"cmd", "update-joint"},
                        {"args", {{"joint", "shoulder"}, {"patch", {{"limit", nullptr}}}}}},
                       ctx, hooks)
                    .ok);

    {
        const int before_mut = mutated;
        auto upd_j = runReq(
            {{"cmd", "update-joint"},
             {"args",
              {{"joint", "shoulder"},
               {"patch",
                {{"type", "prismatic"},
                 {"origin", {{"xyz", {0.0, 0.0, 0.25}}, {"rpy", {0.0, 0.0, 0.0}}}},
                 {"axis", {0.0, 0.0, 1.0}},
                 {"limit", {{"lower", -0.5}, {"upper", 0.5}, {"effort", 30.0}, {"velocity", 1.0}}},
                 {"dynamics", {{"damping", 0.5}, {"friction", 0.2}}},
                 {"calibration", {{"rising", 0.05}, {"falling", -0.05}}},
                 {"safety_controller",
                  {{"k_velocity", 8.0},
                   {"k_position", 3.0},
                   {"soft_lower_limit", -0.4},
                   {"soft_upper_limit", 0.4}}}}}}}},
            ctx, hooks);
        CHECK(upd_j.ok);
        CHECK(upd_j.changed);
        CHECK(mutated > before_mut);
        CHECK(upd_j.body["result"]["type"] == "prismatic");
        CHECK(upd_j.body["result"]["dynamics"]["damping"] == doctest::Approx(0.5));
        CHECK(upd_j.body["result"]["calibration"]["falling"] == doctest::Approx(-0.05));
        CHECK(upd_j.body["result"]["safety_controller"]["k_position"] == doctest::Approx(3.0));

        auto set_mim =
            runReq({{"cmd", "update-joint"},
                    {"args",
                     {{"joint", "finger_joint"},
                      {"patch",
                       {{"mimic", {{"joint", "wrist"}, {"multiplier", 2.0}, {"offset", -0.1}}}}}}}},
                   ctx, hooks);
        CHECK(set_mim.ok);
        CHECK(set_mim.body["result"]["mimic"]["joint"] == "wrist");

        auto clr_j = runReq({{"cmd", "update-joint"},
                             {"args",
                              {{"joint", "finger_joint"},
                               {"patch",
                                {{"type", "continuous"},
                                 {"origin", nullptr},
                                 {"axis", nullptr},
                                 {"limit", nullptr},
                                 {"dynamics", nullptr},
                                 {"mimic", nullptr},
                                 {"calibration", nullptr},
                                 {"safety_controller", nullptr}}}}}},
                            ctx, hooks);
        CHECK(clr_j.ok);
        CHECK(clr_j.changed);
        CHECK(clr_j.body["result"]["type"] == "continuous");
        CHECK(isExplicitNull(clr_j.body.at("result"), "origin"));
        CHECK(isExplicitNull(clr_j.body.at("result"), "limit"));
        CHECK(isExplicitNull(clr_j.body.at("result"), "mimic"));
    }
}

TEST_CASE("agent_protocol: compute-inertia, fit-collision, and add-compound") {
    auto robot = makeRichRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    int mutated = 0;
    agent::ExecutionHooks hooks;
    hooks.on_mutated = [&]() { ++mutated; };

    {
        CHECK_FALSE(
            runReq({{"cmd", "compute-inertia"}, {"args", {{"link", "base"}, {"extra", 1}}}}, ctx)
                .ok);
        CHECK_FALSE(runReq({{"cmd", "compute-inertia"},
                            {"args", {{"link", "base"}, {"from", "mesh"}, {"mass", 1.0}}}},
                           ctx)
                        .ok);
        CHECK_FALSE(runReq({{"cmd", "compute-inertia"}, {"args", {{"link", "base"}}}}, ctx).ok);
        CHECK_FALSE(
            runReq({{"cmd", "compute-inertia"}, {"args", {{"link", "base"}, {"mass", "1.0"}}}}, ctx)
                .ok);
        CHECK_FALSE(
            runReq({{"cmd", "compute-inertia"},
                    {"args", {{"link", "base"}, {"indices", json::array()}, {"mass", 1.0}}}},
                   ctx)
                .ok);
        CHECK_FALSE(
            runReq({{"cmd", "compute-inertia"},
                    {"args", {{"link", "base"}, {"indices", json::array({-1})}, {"mass", 1.0}}}},
                   ctx)
                .ok);
        CHECK_FALSE(runReq({{"cmd", "compute-inertia"},
                            {"args",
                             {{"link", "base"},
                              {"indices", json::array({0})},
                              {"mass", 1.0},
                              {"mass_fractions", json::array()}}}},
                           ctx)
                        .ok);
        CHECK_FALSE(runReq({{"cmd", "compute-inertia"},
                            {"args",
                             {{"link", "base"},
                              {"indices", json::array({0})},
                              {"mass", 1.0},
                              {"mass_fractions", json::array({"bad"})}}}},
                           ctx)
                        .ok);

        auto empty_all = runReq({{"cmd", "compute-inertia"},
                                 {"args", {{"link", "sensor"}, {"all", true}, {"mass", 1.0}}}},
                                ctx);
        CHECK_FALSE(empty_all.ok);
        CHECK(empty_all.body["error"]["code"] == "out_of_range");
        CHECK(empty_all.body["error"]["field"] == "all");

        auto from_col = runReq({{"cmd", "compute-inertia"},
                                {"args",
                                 {{"link", "arm"},
                                  {"from", "collision"},
                                  {"all", true},
                                  {"mass", 1.2},
                                  {"apply", true}}}},
                               ctx, hooks);
        CHECK(from_col.ok);
        CHECK(from_col.changed);
        CHECK(from_col.body["result"]["applied"] == true);
    }

    {
        CHECK_FALSE(
            runReq({{"cmd", "fit-collision"}, {"args", {{"link", "arm"}, {"extra", 1}}}}, ctx).ok);
        CHECK_FALSE(
            runReq({{"cmd", "fit-collision"}, {"args", {{"link", "arm"}, {"apply", "yes"}}}}, ctx)
                .ok);
        CHECK_FALSE(
            runReq({{"cmd", "fit-collision"}, {"args", {{"link", "arm"}, {"shape", "cone"}}}}, ctx)
                .ok);
        CHECK_FALSE(runReq({{"cmd", "fit-collision"},
                            {"args", {{"link", "arm"}, {"shape", "box"}, {"replace_index", -1}}}},
                           ctx)
                        .ok);

        for (const char* shape : {"copy", "box", "cylinder", "sphere"}) {
            auto prev = runReq({{"cmd", "fit-collision"},
                                {"args", {{"link", "arm"}, {"shape", shape}, {"apply", false}}}},
                               ctx);
            CHECK(prev.ok);
            CHECK_FALSE(prev.changed);
        }

        auto repl = runReq({{"cmd", "fit-collision"},
                            {"args",
                             {{"link", "arm"},
                              {"visual_index", 0},
                              {"shape", "sphere"},
                              {"apply", true},
                              {"replace_index", 0}}}},
                           ctx, hooks);
        CHECK(repl.ok);
        CHECK(repl.changed);
        CHECK(repl.body["result"]["collision_index"] == 0);
        CHECK(repl.body["result"]["collision"]["geometry"]["type"] == "sphere");
    }

    {
        CHECK_FALSE(
            runReq({{"cmd", "add-compound"}, {"args", {{"link", "base"}, {"extra", 1}}}}, ctx).ok);
        CHECK_FALSE(
            runReq({{"cmd", "add-compound"}, {"args", {{"link", "base"}, {"name_prefix", 123}}}},
                   ctx)
                .ok);
        CHECK_FALSE(
            runReq({{"cmd", "add-compound"}, {"args", {{"link", "base"}, {"shape", "bad"}}}}, ctx)
                .ok);
        CHECK_FALSE(runReq({{"cmd", "add-compound"},
                            {"args", {{"link", "base"}, {"shape", json::object()}}}},
                           ctx)
                        .ok);
        CHECK_FALSE(runReq({{"cmd", "add-compound"},
                            {"args", {{"link", "base"}, {"shape", {{"type", "torus"}}}}}},
                           ctx)
                        .ok);

        CHECK_FALSE(
            runReq({{"cmd", "add-compound"},
                    {"args", {{"link", "base"}, {"shape", {{"type", "capsule"}, {"extra", 1}}}}}},
                   ctx)
                .ok);
        CHECK_FALSE(
            runReq(
                {{"cmd", "add-compound"},
                 {"args", {{"link", "base"}, {"shape", {{"type", "capsule"}, {"radius", 0.05}}}}}},
                ctx)
                .ok);
        CHECK_FALSE(
            runReq({{"cmd", "add-compound"},
                    {"args",
                     {{"link", "base"},
                      {"shape", {{"type", "capsule"}, {"radius", "bad"}, {"length", 0.2}}}}}},
                   ctx)
                .ok);
        auto cap_shape =
            runReq({{"cmd", "add-compound"},
                    {"args",
                     {{"link", "base"},
                      {"target", "both"},
                      {"material", "steel"},
                      {"name_prefix", "cap"},
                      {"shape", {{"type", "capsule"}, {"radius", 0.04}, {"length", 0.16}}}}}},
                   ctx, hooks);
        CHECK(cap_shape.ok);
        CHECK(cap_shape.changed);
        CHECK(cap_shape.body["result"]["primitive_count"] == 3);
        CHECK(cap_shape.body["result"]["visual_indices"].size() == 3U);
        CHECK(cap_shape.body["result"]["collision_indices"].size() == 3U);

        CHECK_FALSE(
            runReq(
                {{"cmd", "add-compound"},
                 {"args", {{"link", "base"}, {"shape", {{"type", "rounded_box"}, {"extra", 1}}}}}},
                ctx)
                .ok);
        CHECK_FALSE(runReq({{"cmd", "add-compound"},
                            {"args",
                             {{"link", "base"},
                              {"shape", {{"type", "rounded_box"}, {"size", {0.2, 0.2, 0.2}}}}}}},
                           ctx)
                        .ok);
        CHECK_FALSE(
            runReq(
                {{"cmd", "add-compound"},
                 {"args",
                  {{"link", "base"},
                   {"shape", {{"type", "rounded_box"}, {"size", {0.2, 0.2}}, {"radius", 0.02}}}}}},
                ctx)
                .ok);

        auto rbox = runReq(
            {{"cmd", "add-compound"},
             {"args",
              {{"link", "base"},
               {"target", "visual"},
               {"material", "steel"},
               {"name_prefix", "rbox"},
               {"origin", {{"xyz", {0.0, 0.0, 0.3}}, {"rpy", {0.0, 0.0, 0.0}}}},
               {"shape", {{"type", "rounded_box"}, {"size", {0.2, 0.2, 0.2}}, {"radius", 0.02}}}}}},
            ctx, hooks);
        CHECK(rbox.ok);
        CHECK(rbox.changed);
        CHECK(rbox.body["result"]["shape_type"] == "rounded_box");
        CHECK(rbox.body["result"]["primitive_count"] == 23);

        CHECK_FALSE(
            runReq({{"cmd", "add-compound"},
                    {"args", {{"link", "base"}, {"shape", {{"type", "label"}, {"extra", 1}}}}}},
                   ctx)
                .ok);
        CHECK_FALSE(runReq({{"cmd", "add-compound"},
                            {"args", {{"link", "base"}, {"shape", {{"type", "label"}}}}}},
                           ctx)
                        .ok);
        CHECK_FALSE(runReq({{"cmd", "add-compound"},
                            {"args",
                             {{"link", "base"},
                              {"shape", {{"type", "label"}, {"text", "A"}, {"align", 42}}}}}},
                           ctx)
                        .ok);
        CHECK_FALSE(
            runReq({{"cmd", "add-compound"},
                    {"args",
                     {{"link", "base"},
                      {"shape", {{"type", "label"}, {"text", "A"}, {"stroke_width", "x"}}}}}},
                   ctx)
                .ok);

        auto lbl = runReq({{"cmd", "add-compound"},
                           {"args",
                            {{"link", "base"},
                             {"target", "visual"},
                             {"name_prefix", "lbl"},
                             {"shape",
                              {{"type", "label"},
                               {"text", "ARM-1"},
                               {"height", 0.05},
                               {"thickness", 0.002},
                               {"stroke_width", 0.007},
                               {"align", "left"}}}}}},
                          ctx, hooks);
        CHECK(lbl.ok);
        CHECK(lbl.changed);
        CHECK(lbl.body["result"]["shape_type"] == "label");
        CHECK(lbl.body["result"]["primitive_count"].get<size_t>() > 0U);
    }

    CHECK(mutated >= 5);
}

TEST_CASE("agent_protocol: material CRUD, set-pose, undo, and redo") {
    auto robot = makeRichRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    int mutated = 0;
    int pose_changed = 0;
    agent::ExecutionHooks hooks;
    hooks.on_mutated = [&]() { ++mutated; };
    hooks.on_pose_changed = [&]() { ++pose_changed; };

    {
        CHECK_FALSE(runReq({{"cmd", "material-add"}, {"args", {{"extra", 1}}}}, ctx, hooks).ok);
        CHECK_FALSE(runReq({{"cmd", "material-add"}, {"args", json::object()}}, ctx, hooks).ok);
        CHECK_FALSE(
            runReq({{"cmd", "material-add"}, {"args", {{"name", "m1"}, {"rgba", {1.0, 0.0, 0.0}}}}},
                   ctx, hooks)
                .ok);
        CHECK_FALSE(runReq({{"cmd", "material-add"},
                            {"args", {{"name", "m1"}, {"rgba", {"1", 0.0, 0.0, 1.0}}}}},
                           ctx, hooks)
                        .ok);
        CHECK_FALSE(
            runReq({{"cmd", "material-add"}, {"args", {{"name", "steel"}}}}, ctx, hooks).ok);

        auto add1 = runReq({{"cmd", "material-add"},
                            {"args",
                             {{"name", "cobalt"},
                              {"rgba", {0.1, 0.2, 0.9, 1.0}},
                              {"texture_file", "textures/cobalt.png"}}}},
                           ctx, hooks);
        CHECK(add1.ok);
        CHECK(add1.changed);
        CHECK(add1.body["result"]["name"] == "cobalt");
        CHECK(add1.body["result"]["rgba"][2] == doctest::Approx(0.9));
        CHECK(add1.body["result"]["texture_file"] == "textures/cobalt.png");

        auto add2 =
            runReq({{"cmd", "material-add"},
                    {"args", {{"name", "plain"}, {"rgba", nullptr}, {"texture_file", nullptr}}}},
                   ctx, hooks);
        CHECK(add2.ok);
        CHECK(isExplicitNull(add2.body.at("result"), "rgba"));
        CHECK(isExplicitNull(add2.body.at("result"), "texture_file"));
    }

    {
        CHECK_FALSE(runReq({{"cmd", "material-update"}, {"args", {{"extra", 1}}}}, ctx, hooks).ok);
        CHECK_FALSE(
            runReq({{"cmd", "material-update"}, {"args", {{"name", "missing"}}}}, ctx, hooks).ok);
        CHECK_FALSE(
            runReq({{"cmd", "material-update"}, {"args", {{"name", "cobalt"}, {"rgba", {1, 2}}}}},
                   ctx, hooks)
                .ok);

        auto upd = runReq(
            {{"cmd", "material-update"},
             {"args",
              {{"name", "cobalt"}, {"rgba", {0.2, 0.3, 0.4, 0.8}}, {"texture_file", nullptr}}}},
            ctx, hooks);
        CHECK(upd.ok);
        CHECK(upd.changed);
        CHECK(upd.body["result"]["rgba"][3] == doctest::Approx(0.8));
        CHECK(isExplicitNull(upd.body.at("result"), "texture_file"));

        auto clr =
            runReq({{"cmd", "material-update"}, {"args", {{"name", "cobalt"}, {"rgba", nullptr}}}},
                   ctx, hooks);
        CHECK(clr.ok);
        CHECK(isExplicitNull(clr.body.at("result"), "rgba"));
    }

    {
        CHECK_FALSE(runReq({{"cmd", "material-delete"}, {"args", {{"extra", 1}}}}, ctx, hooks).ok);
        CHECK_FALSE(
            runReq({{"cmd", "material-delete"}, {"args", {{"name", "missing"}}}}, ctx, hooks).ok);

        auto del_ref =
            runReq({{"cmd", "material-delete"}, {"args", {{"name", "steel"}}}}, ctx, hooks);
        CHECK(del_ref.ok);
        CHECK(del_ref.changed);
        CHECK(del_ref.body["result"]["deleted"] == "steel");
        CHECK(del_ref.body.contains("warnings"));
    }

    {
        CHECK_FALSE(runReq({{"cmd", "set-pose"}, {"args", {{"extra", 1}}}}, ctx, hooks).ok);
        CHECK_FALSE(runReq({{"cmd", "set-pose"}, {"args", {{"reset", "yes"}}}}, ctx, hooks).ok);
        CHECK_FALSE(runReq({{"cmd", "set-pose"}, {"args", {{"clamp", 1}}}}, ctx, hooks).ok);
        CHECK_FALSE(runReq({{"cmd", "set-pose"}, {"args", {{"joints", {1, 2}}}}}, ctx, hooks).ok);
        CHECK_FALSE(
            runReq({{"cmd", "set-pose"}, {"args", {{"joints", {{"shoulder", "0.5"}}}}}}, ctx, hooks)
                .ok);

        auto sp = runReq({{"cmd", "set-pose"},
                          {"args",
                           {{"joints",
                             {{"shoulder", 5.0},
                              {"wrist", 0.4},
                              {"finger_joint", 0.2},
                              {"sensor_mount", 0.1},
                              {"ghost_joint", 0.3}}},
                            {"clamp", true}}}},
                         ctx, hooks);
        CHECK(sp.ok);
        CHECK(sp.changed);
        CHECK(pose_changed == 1);
        CHECK(sp.body["result"]["clamped"]["shoulder"] == doctest::Approx(1.5));
        CHECK(sp.body["result"]["applied"]["wrist"] == doctest::Approx(0.4));
        REQUIRE(sp.body["result"]["mimic_driven"].size() == 1U);
        CHECK(sp.body["result"]["mimic_driven"][0] == "finger_joint");
        REQUIRE(sp.body["result"]["unknown"].size() == 1U);
        CHECK(sp.body["result"]["unknown"][0] == "ghost_joint");
        CHECK(sp.body["result"]["rejected"].contains("sensor_mount"));
        CHECK(sp.body["result"]["effective"]["finger_joint"] == doctest::Approx(0.85));

        auto reset_pose = runReq(
            {{"cmd", "set-pose"}, {"args", {{"reset", true}, {"clamp", false}}}}, ctx, hooks);
        CHECK(reset_pose.ok);
        CHECK(reset_pose.changed);
        CHECK(reset_pose.body["result"]["effective"]["shoulder"] == doctest::Approx(0.0));
    }

    {
        CHECK_FALSE(runReq({{"cmd", "undo"}, {"args", {{"extra", 1}}}}, ctx, hooks).ok);
        CHECK_FALSE(runReq({{"cmd", "undo"}, {"args", {{"steps", -1}}}}, ctx, hooks).ok);
        CHECK_FALSE(runReq({{"cmd", "redo"}, {"args", {{"steps", "2"}}}}, ctx, hooks).ok);

        const size_t initial_depth = history.undoCount();
        REQUIRE(initial_depth >= 2U);

        const int mut_before = mutated;
        auto u1 = runReq({{"cmd", "undo"}, {"args", {{"steps", 2}}}}, ctx, hooks);
        CHECK(u1.ok);
        CHECK(u1.changed);
        CHECK(mutated == mut_before + 1);
        CHECK(u1.body["result"]["performed"] == 2);
        CHECK(u1.body["result"]["can_redo"] == true);
        CHECK(u1.body["result"]["redo_depth"] == 2);

        auto r1 = runReq({{"cmd", "redo"}, {"args", {{"steps", 2}}}}, ctx, hooks);
        CHECK(r1.ok);
        CHECK(r1.changed);
        CHECK(r1.body["result"]["performed"] == 2);
        CHECK(r1.body["result"]["can_redo"] == false);
        CHECK(r1.body["result"]["undo_depth"] == initial_depth);

        ops::EditContext no_hist_ctx{robot, nullptr, Shader{}};
        auto u_err = runReq({{"cmd", "undo"}}, no_hist_ctx);
        CHECK_FALSE(u_err.ok);
        CHECK(u_err.body["error"]["code"] == "invalid_argument");
    }
}

TEST_CASE("agent_protocol: grouped batch undo, diagnostics, tapered_cylinder, and json_schema") {
    auto robot = makeRichRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    // 1. Grouped batch undo collapses multiple mutations into one undo/redo step.
    {
        history.setSavePoint();
        REQUIRE_FALSE(history.isDirty());
        auto grp = runReq(
            {{"cmd", "batch"},
             {"args",
              {{"group_undo", true},
               {"commands",
                json::array({
                    {{"cmd", "material-add"},
                     {"args", {{"name", "teal"}, {"rgba", {0, 0.7, 0.7, 1}}}}},
                    {{"cmd", "add-joint"},
                     {"args",
                      {{"parent", "base"},
                       {"name", "grp_j1"},
                       {"child_link", "grp_l1"},
                       {"type", "revolute"},
                       {"axis", {0, 1, 0}},
                       {"limit", {{"lower", -1}, {"upper", 1}, {"effort", 5}, {"velocity", 2}}}}}},
                    {{"cmd", "add-compound"},
                     {"args",
                      {{"link", "grp_l1"},
                       {"target", "both"},
                       {"material", "teal"},
                       {"shape",
                        {{"type", "tapered_cylinder"},
                         {"bottom_radius", 0.05},
                         {"top_radius", 0.02},
                         {"length", 0.2},
                         {"segments", 6}}}}}},
                })}}}},
            ctx);
        REQUIRE(grp.ok);
        CHECK(grp.changed);
        CHECK(grp.body["result"]["undo_steps"] == 1);
        CHECK(history.undoCount() == 1U);
        CHECK(history.isDirty());

        // Single undo reverts all three mutations and restores clean save point.
        auto u = runReq({{"cmd", "undo"}, {"args", {{"steps", 1}}}}, ctx);
        REQUIRE(u.ok);
        CHECK(u.body["result"]["performed"] == 1);
        CHECK(history.undoCount() == 0U);
        CHECK_FALSE(history.isDirty());
        CHECK_FALSE(ops::findLinkStrict(*robot, "grp_l1").ok);
        CHECK(robot->getMaterials().count("teal") == 0U);

        // Single redo replays all three mutations cleanly.
        auto r = runReq({{"cmd", "redo"}, {"args", {{"steps", 1}}}}, ctx);
        REQUIRE(r.ok);
        CHECK(r.body["result"]["performed"] == 1);
        CHECK(ops::findLinkStrict(*robot, "grp_l1").ok);
        CHECK(robot->getMaterials().count("teal") == 1U);

        // Forbidden history-resetting command rejected when group_undo is true.
        auto bad_grp =
            runReq({{"cmd", "batch"},
                    {"args",
                     {{"group_undo", true},
                      {"commands", json::array({{{"cmd", "undo"}, {"args", {{"steps", 1}}}}})}}}},
                   ctx);
        CHECK_FALSE(bad_grp.ok);
        CHECK(bad_grp.body["error"]["code"] == "invalid_argument");

        // Partial batch failure still collapses applied prefix into 1 undo step.
        const size_t before_partial = history.undoCount();
        auto partial = runReq(
            {{"cmd", "batch"},
             {"args",
              {{"group_undo", true},
               {"commands",
                json::array({
                    {{"cmd", "material-add"}, {"args", {{"name", "tmp1"}, {"rgba", {1, 0, 0, 1}}}}},
                    {{"cmd", "material-add"}, {"args", {{"name", "tmp2"}, {"rgba", {0, 1, 0, 1}}}}},
                    {{"cmd", "delete-link"}, {"args", {{"link", "does_not_exist"}}}},
                })}}}},
            ctx);
        CHECK_FALSE(partial.ok);
        CHECK(partial.body["result"]["undo_steps"] == 1);
        CHECK(history.undoCount() == before_partial + 1U);
        history.undo();
        CHECK(robot->getMaterials().count("tmp1") == 0U);
        CHECK(robot->getMaterials().count("tmp2") == 0U);

        // Throwing step inside a grouped batch still finalizes the applied prefix into 1 undo
        // step and reports accurate failure metadata instead of leaking ungrouped entries.
        const size_t before_throw = history.undoCount();
        agent::ExecutionHooks throw_hooks;
        throw_hooks.on_render = [&](const agent::RenderSceneArgs&) -> agent::HookResult {
            throw std::runtime_error("simulated render hook exception");
        };
        auto thrown =
            runReq({{"cmd", "batch"},
                    {"args",
                     {{"group_undo", true},
                      {"commands", json::array({
                                       {{"cmd", "material-add"},
                                        {"args", {{"name", "throw_m1"}, {"rgba", {1, 0, 0, 1}}}}},
                                       {{"cmd", "material-add"},
                                        {"args", {{"name", "throw_m2"}, {"rgba", {0, 1, 0, 1}}}}},
                                       {{"cmd", "render"}, {"args", {{"output", "boom.png"}}}},
                                   })}}}},
                   ctx, throw_hooks);
        CHECK_FALSE(thrown.ok);
        CHECK(thrown.changed);
        CHECK(thrown.body["error"]["code"] == "internal_error");
        CHECK(thrown.body["result"]["completed"] == 2);
        CHECK(thrown.body["result"]["failed_index"] == 2);
        CHECK(thrown.body["result"]["undo_steps"] == 1);
        CHECK(history.undoCount() == before_throw + 1U);
        history.undo();
        CHECK(robot->getMaterials().count("throw_m1") == 0U);
        CHECK(robot->getMaterials().count("throw_m2") == 0U);

        // Save point inside a collapsed tail is invalidated cleanly (never falsely clean).
        CommandBuffer sp_hist;
        urdf::Material mat_a;
        mat_a.name = "sp_a";
        mat_a.rgba = {1.0F, 0.0F, 0.0F, 1.0F};
        urdf::Material mat_b;
        mat_b.name = "sp_b";
        mat_b.rgba = {0.0F, 1.0F, 0.0F, 1.0F};
        REQUIRE(sp_hist.executeNow(std::make_shared<AddMaterialCommand>(robot, mat_a)).applied());
        sp_hist.setSavePoint();
        REQUIRE_FALSE(sp_hist.isDirty());
        REQUIRE(sp_hist.executeNow(std::make_shared<AddMaterialCommand>(robot, mat_b)).applied());
        sp_hist.collapseTail(0);
        CHECK(sp_hist.undoCount() == 1U);
        CHECK(sp_hist.isDirty());
        sp_hist.undo();
        CHECK(sp_hist.isDirty());
        CHECK(robot->getMaterials().count("sp_a") == 0U);
        CHECK(robot->getMaterials().count("sp_b") == 0U);

        // Post-mutation on_mutated exception still reports changed=true and finalizes the undo
        // group.
        const size_t before_mut_throw = history.undoCount();
        agent::ExecutionHooks mut_throw_hooks;
        mut_throw_hooks.on_mutated = [&]() { throw std::runtime_error("on_mutated boom"); };
        auto mut_thrown =
            runReq({{"cmd", "batch"},
                    {"args",
                     {{"group_undo", true},
                      {"commands",
                       json::array({
                           {{"cmd", "rename-robot"}, {"args", {{"name", "renamed_before_throw"}}}},
                       })}}}},
                   ctx, mut_throw_hooks);
        CHECK_FALSE(mut_thrown.ok);
        CHECK(mut_thrown.changed);
        CHECK(mut_thrown.body["result"]["failed_index"] == 0);
        CHECK(mut_thrown.body["result"]["undo_steps"] == 1);
        CHECK(history.undoCount() == before_mut_throw + 1U);
        history.undo();

        // Post-pose on_pose_changed exception still reports changed=true even though set-pose
        // lives outside undo history.
        agent::ExecutionHooks pose_throw_hooks;
        pose_throw_hooks.on_pose_changed = [&]() { throw std::runtime_error("on_pose boom"); };
        auto pose_thrown = runReq(
            {{"cmd", "batch"},
             {"args",
              {{"group_undo", true},
               {"commands", json::array({
                                {{"cmd", "set-pose"}, {"args", {{"joints", {{"shoulder", 0.25}}}}}},
                            })}}}},
            ctx, pose_throw_hooks);
        CHECK_FALSE(pose_thrown.ok);
        CHECK(pose_thrown.changed);
        CHECK(pose_thrown.body["result"]["failed_index"] == 0);

        // Throwing get_active_robot on a later step still finalizes the earlier applied steps
        // into one undo group and preserves batch failure metadata.
        const size_t before_acq_throw = history.undoCount();
        agent::ExecutionHooks acq_throw_hooks;
        acq_throw_hooks.get_active_robot = [&]() -> urdf::RobotPtr {
            if (robot->getMaterials().count("acq_m2") == 1U) {
                throw std::runtime_error("get_active_robot boom");
            }
            return robot;
        };
        auto acq_thrown =
            runReq({{"cmd", "batch"},
                    {"args",
                     {{"group_undo", true},
                      {"commands", json::array({
                                       {{"cmd", "material-add"},
                                        {"args", {{"name", "acq_m1"}, {"rgba", {1, 0, 0, 1}}}}},
                                       {{"cmd", "material-add"},
                                        {"args", {{"name", "acq_m2"}, {"rgba", {0, 1, 0, 1}}}}},
                                       {{"cmd", "stats"}},
                                   })}}}},
                   ctx, acq_throw_hooks);
        CHECK_FALSE(acq_thrown.ok);
        CHECK(acq_thrown.changed);
        CHECK(acq_thrown.body["result"]["completed"] == 2);
        CHECK(acq_thrown.body["result"]["failed_index"] == 2);
        CHECK(acq_thrown.body["result"]["undo_steps"] == 1);
        CHECK(history.undoCount() == before_acq_throw + 1U);
        history.undo();
        CHECK(robot->getMaterials().count("acq_m1") == 0U);
        CHECK(robot->getMaterials().count("acq_m2") == 0U);

        // CommandGroup::execute() rolls back applied prefix when a later sub-command rejects or
        // throws on redo, and tracks applied_indices_ so kUnchanged children are not undone.
        struct ScriptedCmd : public Command {
            int& val;
            int exec_calls = 0;
            int undo_calls = 0;
            int mode = 0;  // 0 = Applied, 1 = Rejected, 2 = Unchanged, 3 = Throw
            explicit ScriptedCmd(int& v) : val(v) {}
            CommandResult execute() override {
                ++exec_calls;
                if (mode == 1) return CommandResult::Rejected("blocked", "simulated failure");
                if (mode == 2) return CommandResult::Unchanged();
                if (mode == 3) throw std::runtime_error("simulated command throw");
                ++val;
                return CommandResult::Applied();
            }
            void undo() override {
                ++undo_calls;
                --val;
            }
        };
        int c1 = 0;
        int c2 = 0;
        auto sc1 = std::make_shared<ScriptedCmd>(c1);
        auto sc2 = std::make_shared<ScriptedCmd>(c2);
        CommandBuffer grp_rb_hist;
        REQUIRE(grp_rb_hist.executeNow(sc1).applied());
        REQUIRE(grp_rb_hist.executeNow(sc2).applied());
        grp_rb_hist.collapseTail(0);
        CHECK(c1 == 1);
        CHECK(c2 == 1);
        grp_rb_hist.undo();
        CHECK(c1 == 0);
        CHECK(c2 == 0);

        // Only sc2 rejects -> sc1 MUST execute and then be rolled back via undo().
        sc2->mode = 1;
        const int sc1_exec_before = sc1->exec_calls;
        const int sc1_undo_before = sc1->undo_calls;
        CHECK_FALSE(grp_rb_hist.redo().ok());
        CHECK(sc1->exec_calls == sc1_exec_before + 1);
        CHECK(sc1->undo_calls == sc1_undo_before + 1);
        CHECK(c1 == 0);
        CHECK(c2 == 0);
        CHECK(grp_rb_hist.undoCount() == 0U);
        CHECK(grp_rb_hist.redoCount() == 1U);

        // Only sc2 throws -> sc1 executes and is rolled back before the exception propagates.
        sc2->mode = 3;
        CHECK_THROWS_AS(grp_rb_hist.redo(), std::runtime_error);
        CHECK(sc1->exec_calls == sc1_exec_before + 2);
        CHECK(sc1->undo_calls == sc1_undo_before + 2);
        CHECK(c1 == 0);
        CHECK(c2 == 0);

        // On replay where sc1 returns Unchanged and sc2 applies, subsequent undo must NOT call
        // sc1->undo().
        sc1->mode = 2;
        sc2->mode = 0;
        REQUIRE(grp_rb_hist.redo().applied());
        CHECK(c1 == 0);
        CHECK(c2 == 1);
        const int sc1_undo_before_unchanged = sc1->undo_calls;
        grp_rb_hist.undo();
        CHECK(sc1->undo_calls == sc1_undo_before_unchanged);
        CHECK(c1 == 0);
        CHECK(c2 == 0);
    }

    // 2. tapered_cylinder cone (top_radius == 0), non-overlapping inertia (including large origin
    //    offset Z=100), float32 collapse rejection at Z=1e6, and validation.
    {
        auto cone = runReq({{"cmd", "add-compound"},
                            {"args",
                             {{"link", "grp_l1"},
                              {"target", "visual"},
                              {"name_prefix", "cone"},
                              {"shape",
                               {{"type", "tapered_cylinder"},
                                {"bottom_radius", 0.04},
                                {"top_radius", 0.0},
                                {"length", 0.16},
                                {"segments", 4}}}}}},
                           ctx);
        REQUIRE(cone.ok);
        CHECK(cone.body["result"]["primitive_count"] == 4);

        // Non-overlapping tapered_cylinder slices produce overlap_detected == false.
        auto ci_clean = runReq(
            {{"cmd", "compute-inertia"},
             {"args", {{"link", "grp_l1"}, {"from", "collision"}, {"all", true}, {"mass", 2.0}}}},
            ctx);
        REQUIRE(ci_clean.ok);
        CHECK(ci_clean.body["result"]["overlap_detected"] == false);
        CHECK(ci_clean.body["result"]["overlapping_pairs"].empty());

        // Offset Z=100 stays well above float32 ULP collapse and reports zero false overlaps.
        auto far_taper = runReq({{"cmd", "add-compound"},
                                 {"args",
                                  {{"link", "base"},
                                   {"target", "collision"},
                                   {"name_prefix", "far_cone"},
                                   {"origin", {{"xyz", {0.0, 0.0, 100.0}}}},
                                   {"shape",
                                    {{"type", "tapered_cylinder"},
                                     {"bottom_radius", 0.05},
                                     {"top_radius", 0.02},
                                     {"length", 0.2},
                                     {"segments", 6}}}}}},
                                ctx);
        REQUIRE(far_taper.ok);
        auto ci_far = runReq({{"cmd", "compute-inertia"},
                              {"args",
                               {{"link", "base"},
                                {"from", "collision"},
                                {"indices", far_taper.body["result"]["collision_indices"]},
                                {"mass", 1.0}}}},
                             ctx);
        REQUIRE(ci_far.ok);
        CHECK(ci_far.body["result"]["overlap_detected"] == false);
        CHECK(ci_far.body["result"]["overlapping_pairs"].empty());

        // Large offset Z=200000 distorts float32 slice spacing (gaps/overlaps) and is rejected.
        auto distorted_taper = runReq({{"cmd", "add-compound"},
                                       {"args",
                                        {{"link", "base"},
                                         {"target", "collision"},
                                         {"origin", {{"xyz", {0.0, 0.0, 2.0e5}}}},
                                         {"shape",
                                          {{"type", "tapered_cylinder"},
                                           {"bottom_radius", 0.04},
                                           {"top_radius", 0.02},
                                           {"length", 0.2},
                                           {"segments", 8}}}}}},
                                      ctx);
        CHECK_FALSE(distorted_taper.ok);
        CHECK(distorted_taper.body["error"]["code"] == "invalid_argument");

        // Rotated tapered_cylinder at large offset where Euclidean spacing and lateral drift
        // (1.501 mm <= 2.5 mm = 5% of min radius) both pass, isolating the axial lower-bound
        // overlap rejection (P2-1 / P2-3).
        auto rot_distorted_taper =
            runReq({{"cmd", "add-compound"},
                    {"args",
                     {{"link", "base"},
                      {"target", "collision"},
                      {"origin", {{"xyz", {16386.0, 0.0, 1025.0}}, {"rpy", {0.0, 0.03, 0.0}}}},
                      {"shape",
                       {{"type", "tapered_cylinder"},
                        {"bottom_radius", 0.08},
                        {"top_radius", 0.04},
                        {"length", 0.10009765625},
                        {"segments", 2}}}}}},
                   ctx);
        CHECK_FALSE(rot_distorted_taper.ok);
        CHECK(rot_distorted_taper.body["error"]["code"] == "invalid_argument");

        // Axis-aligned slender tapered_cylinder where float32 rounding opens a 0.78125 mm axial
        // gap larger than either slice radius must be rejected (P2-2).
        auto gap_distorted_taper = runReq({{"cmd", "add-compound"},
                                           {"args",
                                            {{"link", "base"},
                                             {"target", "collision"},
                                             {"origin", {{"xyz", {0.0, 0.0, 16385.0}}}},
                                             {"shape",
                                              {{"type", "tapered_cylinder"},
                                               {"bottom_radius", 0.0005},
                                               {"top_radius", 0.0003},
                                               {"length", 0.1},
                                               {"segments", 2}}}}}},
                                          ctx);
        CHECK_FALSE(gap_distorted_taper.ok);
        CHECK(gap_distorted_taper.body["error"]["code"] == "invalid_argument");

        // Slender rotated tapered_cylinder whose axial separation stays within tolerance
        // (~0.999975) while lateral drift (~0.250 mm) exceeds 5% of min radius (0.0175 mm)
        // isolates the lateral-drift rejection (P2-3 / pass 3 P2-2).
        auto lat_distorted_taper =
            runReq({{"cmd", "add-compound"},
                    {"args",
                     {{"link", "base"},
                      {"target", "collision"},
                      {"origin", {{"xyz", {16386.0, 0.0, 0.0}}, {"rpy", {0.0, 0.005, 0.0}}}},
                      {"shape",
                       {{"type", "tapered_cylinder"},
                        {"bottom_radius", 0.0005},
                        {"top_radius", 0.0003},
                        {"length", 0.1},
                        {"segments", 2}}}}}},
                   ctx);
        CHECK_FALSE(lat_distorted_taper.ok);
        CHECK(lat_distorted_taper.body["error"]["code"] == "invalid_argument");

        // batch --summary preserves add-compound generated index ranges.
        auto sum_comp =
            runReq({{"cmd", "batch"},
                    {"args",
                     {{"summary", true},
                      {"commands",
                       json::array(
                           {{{"cmd", "add-compound"},
                             {"args",
                              {{"link", "grp_l1"},
                               {"target", "visual"},
                               {"shape",
                                {{"type", "capsule"}, {"radius", 0.02}, {"length", 0.05}}}}}}})}}}},
                   ctx);
        REQUIRE(sum_comp.ok);
        REQUIRE(sum_comp.body["result"]["steps"][0].contains("result"));
        CHECK(sum_comp.body["result"]["steps"][0]["result"]["visual_indices"].size() == 3U);

        // Extreme offset Z=1e6 collapses thin slices in float32 and is rejected upfront.
        auto collapsed_taper = runReq({{"cmd", "add-compound"},
                                       {"args",
                                        {{"link", "base"},
                                         {"target", "collision"},
                                         {"origin", {{"xyz", {0.0, 0.0, 1.0e6}}}},
                                         {"shape",
                                          {{"type", "tapered_cylinder"},
                                           {"bottom_radius", 0.05},
                                           {"top_radius", 0.02},
                                           {"length", 0.01},
                                           {"segments", 8}}}}}},
                                      ctx);
        CHECK_FALSE(collapsed_taper.ok);
        CHECK(collapsed_taper.body["error"]["code"] == "invalid_argument");

        // Invalid tapered_cylinder specs rejected cleanly.
        CHECK_FALSE(runReq({{"cmd", "add-compound"},
                            {"args",
                             {{"link", "grp_l1"},
                              {"shape",
                               {{"type", "tapered_cylinder"},
                                {"bottom_radius", 0.0},
                                {"top_radius", 0.0},
                                {"length", 0.2}}}}}},
                           ctx)
                        .ok);
        CHECK_FALSE(runReq({{"cmd", "add-compound"},
                            {"args",
                             {{"link", "grp_l1"},
                              {"shape",
                               {{"type", "tapered_cylinder"},
                                {"bottom_radius", 0.04},
                                {"top_radius", 0.02},
                                {"length", 0.2},
                                {"segments", 1}}}}}},
                           ctx)
                        .ok);
    }

    // 3. Overlapping compute-inertia reports per-pair approximate provenance and distinguishes
    //    confirmed overlaps from OBB-suspected pairs in warnings.
    {
        auto cap = runReq({{"cmd", "add-compound"},
                           {"args",
                            {{"link", "base"},
                             {"target", "collision"},
                             {"shape", {{"type", "capsule"}, {"radius", 0.05}, {"length", 0.1}}}}}},
                          ctx);
        REQUIRE(cap.ok);
        const auto& cidx = cap.body["result"]["collision_indices"];
        auto ci_ov = runReq(
            {{"cmd", "compute-inertia"},
             {"args", {{"link", "base"}, {"from", "collision"}, {"indices", cidx}, {"mass", 1.5}}}},
            ctx);
        REQUIRE(ci_ov.ok);
        CHECK(ci_ov.body["result"]["overlap_detected"] == true);
        REQUIRE_FALSE(ci_ov.body["result"]["overlapping_pairs"].empty());
        CHECK(ci_ov.body["result"]["overlapping_pairs"][0]["indices"][0] == cidx[0]);
        CHECK(ci_ov.body["result"]["overlapping_pairs"][0]["approximate"].is_boolean());
        REQUIRE(ci_ov.body.contains("warnings"));
        CHECK(ci_ov.body["warnings"][0].get<std::string>().find("suspected OBB pairs:") !=
              std::string::npos);

        // Mixed link: two overlapping spheres (exact, approximate=false) + two disjoint cylinders
        // whose OBB corners overlap (approximate=true).
        auto mix_robot = buildRobotChecked(R"(
            <robot name="mix_overlap_bot">
                <link name="base">
                    <collision>
                        <origin xyz="0 0 0" rpy="0 0 0"/>
                        <geometry><sphere radius="0.1"/></geometry>
                    </collision>
                    <collision>
                        <origin xyz="0.05 0 0" rpy="0 0 0"/>
                        <geometry><sphere radius="0.1"/></geometry>
                    </collision>
                    <collision>
                        <origin xyz="5.0 0.0 0.0" rpy="0 0 0"/>
                        <geometry><cylinder radius="0.1" length="0.2"/></geometry>
                    </collision>
                    <collision>
                        <origin xyz="5.16 0.16 0.0" rpy="0 0 0"/>
                        <geometry><cylinder radius="0.1" length="0.2"/></geometry>
                    </collision>
                </link>
            </robot>
        )");
        ops::EditContext mix_ctx{mix_robot, nullptr, Shader{}};
        auto ci_mix = runReq(
            {{"cmd", "compute-inertia"},
             {"args", {{"link", "base"}, {"from", "collision"}, {"all", true}, {"mass", 1.0}}}},
            mix_ctx);
        REQUIRE(ci_mix.ok);
        CHECK(ci_mix.body["result"]["overlap_detected"] == true);
        CHECK(ci_mix.body["result"]["overlap_is_approximate"] == false);
        const auto& pairs = ci_mix.body["result"]["overlapping_pairs"];
        REQUIRE(pairs.size() == 2U);
        bool saw_exact = false;
        bool saw_approx = false;
        for (const auto& p : pairs) {
            if (p["indices"] == json::array({0, 1})) {
                saw_exact = true;
                CHECK(p["approximate"] == false);
            }
            if (p["indices"] == json::array({2, 3})) {
                saw_approx = true;
                CHECK(p["approximate"] == true);
            }
        }
        CHECK(saw_exact);
        CHECK(saw_approx);
        REQUIRE(ci_mix.body.contains("warnings"));
        const std::string warn = ci_mix.body["warnings"][0].get<std::string>();
        CHECK(warn.find("confirmed pairs: (0, 1)") != std::string::npos);
        CHECK(warn.find("suspected OBB pairs: (2, 3)") != std::string::npos);

        // Translation invariance: coincident, exact partial-penetration (2.34%), and flush
        // touching boxes produce identical overlap results at Z=0, Z=32, and Z=1000.
        for (const std::string z_str : {"0", "1000"}) {
            const std::string xml =
                "<robot name=\"thin_ov\"><link name=\"base\">"
                "<visual><origin xyz=\"0 0 " +
                z_str +
                "\" rpy=\"0 0 0\"/><geometry><box size=\"1 1 0.0005\"/></geometry></visual>"
                "<visual><origin xyz=\"0 0 " +
                z_str +
                "\" rpy=\"0 0 0\"/><geometry><box size=\"1 1 0.0005\"/></geometry></visual>"
                "</link></robot>";
            auto thin_robot = buildRobotChecked(xml);
            ops::EditContext thin_ctx{thin_robot, nullptr, Shader{}};
            auto ci_thin = runReq(
                {{"cmd", "compute-inertia"},
                 {"args", {{"link", "base"}, {"from", "visual"}, {"all", true}, {"mass", 1.0}}}},
                thin_ctx);
            REQUIRE(ci_thin.ok);
            CHECK(ci_thin.body["result"]["overlap_detected"] == true);
            REQUIRE(ci_thin.body["result"]["overlapping_pairs"].size() == 1U);
            CHECK(ci_thin.body["result"]["overlapping_pairs"][0]["indices"] == json::array({0, 1}));
            CHECK(ci_thin.body["result"]["overlapping_pairs"][0]["approximate"] == false);
        }
        // Exact float32 partial penetration (2.34375% of 0.0009765625m thickness) at Z=0 and Z=32,
        // plus flush touching at Z=32 (overlap_detected=false).
        for (const auto& [z1, z2, expect_overlap] :
             std::vector<std::tuple<std::string, std::string, bool>>{
                 {"0", "0.00095367431640625", true},
                 {"32", "32.00095367431640625", true},
                 {"32", "32.0009765625", false},
             }) {
            const std::string xml =
                "<robot name=\"partial_ov\"><link name=\"base\">"
                "<visual><origin xyz=\"0 0 " +
                z1 +
                "\" rpy=\"0 0 0\"/><geometry><box size=\"1 1 0.0009765625\"/></geometry></visual>"
                "<visual><origin xyz=\"0 0 " +
                z2 +
                "\" rpy=\"0 0 0\"/><geometry><box size=\"1 1 0.0009765625\"/></geometry></visual>"
                "</link></robot>";
            auto partial_robot = buildRobotChecked(xml);
            ops::EditContext partial_ctx{partial_robot, nullptr, Shader{}};
            auto ci_part = runReq(
                {{"cmd", "compute-inertia"},
                 {"args", {{"link", "base"}, {"from", "visual"}, {"all", true}, {"mass", 1.0}}}},
                partial_ctx);
            REQUIRE(ci_part.ok);
            CHECK(ci_part.body["result"]["overlap_detected"] == expect_overlap);
        }
    }

    // 4. Multi-target get-transform, set-pose changed_joints, mirror-subtree joint_axes, and
    //    self-collision eligible_pairs / require_full_coverage.
    {
        auto mt = runReq({{"cmd", "get-transform"},
                          {"args",
                           {{"links", json::array({"base", "grp_l1"})},
                            {"joints", json::array({"shoulder", "grp_j1"})}}}},
                         ctx);
        REQUIRE(mt.ok);
        CHECK(mt.body["result"]["links"].contains("base"));
        CHECK(mt.body["result"]["links"].contains("grp_l1"));
        CHECK(mt.body["result"]["joints"].contains("shoulder"));
        CHECK(mt.body["result"]["joints"].contains("grp_j1"));

        CHECK_FALSE(runReq({{"cmd", "get-transform"},
                            {"args", {{"link", "base"}, {"links", json::array({"grp_l1"})}}}},
                           ctx)
                        .ok);
        CHECK_FALSE(
            runReq({{"cmd", "get-transform"}, {"args", {{"links", json::array({"no_such_link"})}}}},
                   ctx)
                .ok);

        auto sp1 = runReq({{"cmd", "set-pose"}, {"args", {{"joints", {{"shoulder", 0.35}}}}}}, ctx);
        REQUIRE(sp1.ok);
        CHECK(sp1.changed);
        CHECK(sp1.body["result"]["changed_joints"]["shoulder"].get<double>() ==
              doctest::Approx(0.35));
        CHECK(sp1.body["result"]["changed_joints"].contains("finger_joint"));

        // Repeating the same pose is a no-op with empty changed_joints.
        auto sp2 = runReq({{"cmd", "set-pose"}, {"args", {{"joints", {{"shoulder", 0.35}}}}}}, ctx);
        REQUIRE(sp2.ok);
        CHECK_FALSE(sp2.changed);
        CHECK(sp2.body["result"]["changed_joints"].empty());

        auto mir = runReq(
            {{"cmd", "mirror-subtree"},
             {"args", {{"link", "grp_l1"}, {"axis", "y"}, {"find", "grp_"}, {"replace", "m_"}}}},
            ctx);
        REQUIRE(mir.ok);
        REQUIRE(mir.body["result"].contains("joint_axes"));
        REQUIRE(mir.body["result"]["joint_axes"].contains("m_j1"));
        CHECK(mir.body["result"]["joint_axes"]["m_j1"][1].get<double>() == doctest::Approx(1.0));

        // Fixed-only mirrored subtree still emits joint_axes as an empty JSON object.
        auto mir_fixed = runReq(
            {{"cmd", "mirror-subtree"},
             {"args", {{"link", "sensor"}, {"axis", "y"}, {"find", "sensor"}, {"replace", "s2"}}}},
            ctx);
        REQUIRE(mir_fixed.ok);
        REQUIRE(mir_fixed.body["result"].contains("joint_axes"));
        CHECK(mir_fixed.body["result"]["joint_axes"].is_object());
        CHECK(mir_fixed.body["result"]["joint_axes"].empty());

        auto sc_cov =
            runReq({{"cmd", "self-collision"}, {"args", {{"require_full_coverage", true}}}}, ctx);
        REQUIRE(sc_cov.ok);
        const auto& cov = sc_cov.body["result"]["coverage"];
        CHECK(cov.contains("total_links"));
        CHECK(cov.contains("eligible_pairs"));
        CHECK(cov.contains("links_without_collision"));
        CHECK(cov.contains("links_without_collision_names"));
        CHECK(cov.contains("full_coverage"));
        CHECK(sc_cov.body["result"]["meets_full_coverage"] == cov["full_coverage"]);
        CHECK(sc_cov.body["check_passed"] == (sc_cov.body["result"]["collision_free"].get<bool>() &&
                                              cov["full_coverage"].get<bool>()));

        // Empty 1-link robot has 1 link without collision -> full_coverage is false (not
        // vacuously true) and links_without_collision_names names "base_link".
        auto empty_bot =
            buildRobotChecked(R"(<robot name="empty"><link name="base_link"/></robot>)");
        ops::EditContext empty_ctx{empty_bot, nullptr, Shader{}};
        auto sc_empty = runReq(
            {{"cmd", "self-collision"}, {"args", {{"require_full_coverage", true}}}}, empty_ctx);
        REQUIRE(sc_empty.ok);
        CHECK(sc_empty.body["result"]["coverage"]["full_coverage"] == false);
        CHECK(sc_empty.body["result"]["coverage"]["links_without_collision_names"] ==
              json::array({"base_link"}));
        CHECK(sc_empty.body["result"]["meets_full_coverage"] == false);
        CHECK(sc_empty.body["check_passed"] == false);
        REQUIRE(sc_empty.body.contains("warnings"));

        // Failed batch semantic check preserves step warnings (P2-7).
        auto batch_empty_sc =
            runReq({{"cmd", "batch"},
                    {"args",
                     {{"commands", json::array({{{"cmd", "self-collision"},
                                                 {"args", {{"require_full_coverage", true}}}}})}}}},
                   empty_ctx);
        CHECK_FALSE(batch_empty_sc.ok);
        REQUIRE(batch_empty_sc.body["result"]["steps"][0].contains("warnings"));
        CHECK_FALSE(batch_empty_sc.body["result"]["steps"][0]["warnings"].empty());

        // History-free live hook returning changed=true followed by throwing get_active_robot()
        // still preserves changed=true in the error response (P2-6).
        {
            ops::EditContext no_hist_ctx{empty_bot, nullptr, Shader{}};
            agent::ExecutionHooks hook_throw;
            bool new_called = false;
            hook_throw.get_active_robot = [&]() -> urdf::RobotPtr {
                if (new_called) throw std::runtime_error("sync boom");
                return empty_bot;
            };
            hook_throw.on_new = [&](const agent::NewDocArgs&) -> agent::HookResult {
                new_called = true;
                return {true, true, false, R"({"created":true})", "", "", "", {}, {}};
            };
            auto h_err =
                runReq({{"cmd", "new"}, {"args", {{"name", "fresh"}}}}, no_hist_ctx, hook_throw);
            CHECK(new_called);
            CHECK_FALSE(h_err.ok);
            CHECK(h_err.changed);
            CHECK(h_err.body["changed"] == true);
        }

        // Flat joint map passed to set-pose gives a helpful wrapper hint.
        auto flat_sp = runReq({{"cmd", "set-pose"}, {"args", {{"shoulder", 0.2}}}}, ctx);
        CHECK_FALSE(flat_sp.ok);
        CHECK(flat_sp.body["error"]["message"].get<std::string>().find("\"joints\"") !=
              std::string::npos);

        // Metadata hook throwing during success-envelope construction still preserves changed=true
        // in the caught error response (P2-3).
        agent::ExecutionHooks meta_throw_hooks;
        int rev_calls = 0;
        meta_throw_hooks.get_document_revision = [&]() -> uint64_t {
            if (++rev_calls == 2) throw std::runtime_error("metadata revision boom");
            return history.revision();
        };
        auto meta_err = runReq({{"cmd", "rename-robot"}, {"args", {{"name", "meta_throw_bot"}}}},
                               ctx, meta_throw_hooks);
        CHECK_FALSE(meta_err.ok);
        CHECK(meta_err.changed);
        CHECK(meta_err.body["changed"] == true);
        CHECK(meta_err.body["error"]["code"] == "internal_error");
    }

    // 5. Capabilities exposes machine-readable Draft 2020-12 json_schema rooted at
    //    request_envelope with complete background, tapered_cylinder, and render_view_spec defs.
    {
        const json cap = json::parse(agent::buildCapabilitiesJson(false));
        REQUIRE(cap.contains("json_schema"));
        CHECK(cap["json_schema"]["$schema"] == "https://json-schema.org/draft/2020-12/schema");
        CHECK(cap["json_schema"]["$ref"] == "#/$defs/request_envelope");
        const auto& defs = cap["json_schema"]["$defs"];
        CHECK(defs.contains("geometry"));
        CHECK(defs.contains("compound_shape"));
        CHECK(defs.contains("render_args"));
        CHECK(defs.contains("render_background"));
        CHECK(defs.contains("render_view_spec"));
        CHECK(defs.contains("batch_args"));
        CHECK(defs.contains("request_envelope"));
        CHECK(defs["render_args"]["properties"]["background"]["$ref"] ==
              "#/$defs/render_background");
        CHECK(defs["render_view_spec"].contains("oneOf"));
        bool found_tapered_anyof = false;
        for (const auto& variant : defs["compound_shape"]["oneOf"]) {
            if (variant.contains("properties") && variant["properties"].contains("type") &&
                variant["properties"]["type"].value("const", "") == "tapered_cylinder") {
                found_tapered_anyof = variant.contains("anyOf");
            }
        }
        CHECK(found_tapered_anyof);
    }

    // 6. Render protocol parsing for focus_joint, spherical angles, auto_fit, labels, lighting,
    //    ground_shadow, fail_on_clipping, and structured views objects.
    {
        agent::RenderSceneArgs captured;
        agent::ExecutionHooks rhooks;
        rhooks.on_render = [&](const agent::RenderSceneArgs& a) -> agent::HookResult {
            captured = a;
            return {true, false, true, R"({"rendered":true,"check_passed":false})", "", "",
                    "",   {},    {}};
        };
        auto rr = runReq(
            {{"cmd", "render"},
             {"args",
              {{"output", "shot.png"},
               {"focus_joint", "shoulder"},
               {"lighting", "studio"},
               {"ground_shadow", true},
               {"labels", false},
               {"fail_on_clipping", true},
               {"views",
                json::array(
                    {"front",
                     {{"name", "hero"}, {"azimuth_deg", -35.0}, {"elevation_deg", 20.0}},
                     {{"name", "close"}, {"eye", {1.0, -1.0, 0.5}}, {"auto_fit", true}}})}}}},
            ctx, rhooks);
        REQUIRE(rr.ok);
        CHECK(rr.body["check_passed"] == false);
        REQUIRE(captured.focus_joint.has_value());
        CHECK(*captured.focus_joint == "shoulder");
        CHECK(captured.lighting == "studio");
        CHECK(captured.ground_shadow == true);
        CHECK(captured.show_labels == false);
        CHECK(captured.fail_on_clipping == true);
        REQUIRE(captured.view_specs.has_value());
        REQUIRE(captured.view_specs->size() == 3U);
        CHECK((*captured.view_specs)[1].name == "hero");
        CHECK((*captured.view_specs)[2].auto_fit == true);

        CHECK_FALSE(
            runReq({{"cmd", "render"}, {"args", {{"output", "a.png"}, {"lighting", "neon"}}}}, ctx,
                   rhooks)
                .ok);
        // Protocol parser rejects empty/non-ASCII custom view names and auto_fit without eye
        // before calling the render hook.
        CHECK_FALSE(runReq({{"cmd", "render"},
                            {"args",
                             {{"output", "a.png"},
                              {"views", json::array({{{"name", ""}, {"view", "front"}}})}}}},
                           ctx, rhooks)
                        .ok);
        CHECK_FALSE(
            runReq({{"cmd", "render"},
                    {"args",
                     {{"output", "a.png"},
                      {"views", json::array({{{"name", "\xC3\x89lan"}, {"view", "front"}}})}}}},
                   ctx, rhooks)
                .ok);
        CHECK_FALSE(runReq({{"cmd", "render"},
                            {"args",
                             {{"output", "a.png"},
                              {"views", json::array({{{"view", "front"}, {"auto_fit", false}}})}}}},
                           ctx, rhooks)
                        .ok);
        // Top-level auto_fit:false without eye, focus_subtree without focus/focus_joint, and
        // frame_shadow without ground_shadow are rejected to match the JSON Schema (P2-2).
        CHECK_FALSE(
            runReq({{"cmd", "render"}, {"args", {{"output", "a.png"}, {"auto_fit", false}}}}, ctx,
                   rhooks)
                .ok);
        CHECK_FALSE(
            runReq({{"cmd", "render"}, {"args", {{"output", "a.png"}, {"focus_subtree", true}}}},
                   ctx, rhooks)
                .ok);
        CHECK_FALSE(
            runReq({{"cmd", "render"}, {"args", {{"output", "a.png"}, {"frame_shadow", true}}}},
                   ctx, rhooks)
                .ok);
        // Empty and null focus / focus_joint values are rejected consistently with the JSON Schema
        // (P2-5).
        CHECK_FALSE(
            runReq({{"cmd", "render"},
                    {"args", {{"output", "a.png"}, {"focus", ""}, {"focus_subtree", true}}}},
                   ctx, rhooks)
                .ok);
        CHECK_FALSE(runReq({{"cmd", "render"},
                            {"args",
                             {{"output", "a.png"},
                              {"focus", "base"},
                              {"focus_joint", nullptr},
                              {"focus_subtree", true}}}},
                           ctx, rhooks)
                        .ok);
        CHECK_FALSE(
            runReq({{"cmd", "render"},
                    {"args", {{"output", "a.png"}, {"focus", "base"}, {"focus_joint", ""}}}},
                   ctx, rhooks)
                .ok);
        auto ok_sub_sh = runReq({{"cmd", "render"},
                                 {"args",
                                  {{"output", "a.png"},
                                   {"focus_joint", "shoulder"},
                                   {"focus_subtree", true},
                                   {"ground_shadow", true},
                                   {"frame_shadow", true}}}},
                                ctx, rhooks);
        REQUIRE(ok_sub_sh.ok);
        CHECK(captured.focus_subtree == true);
        CHECK(captured.frame_shadow == true);
    }
}
