#include <cli.h>
#include <doctest/doctest.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <sstream>
#include <string>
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

}  // namespace

TEST_CASE("cli::shouldRunHeadless routes GUI flags vs subcommands and CLI flags") {
    char prog[] = "urdf-editor";
    char file[] = "robot.urdf";
    char verbose[] = "-v";
    char level[] = "INFO";
    char bridge[] = "--agent-bridge";
    char validate[] = "validate";
    char help[] = "-h";
    char bogus[] = "-x";

    char* gui_only[] = {prog, file};
    CHECK_FALSE(cli::shouldRunHeadless(2, gui_only));

    char* gui_verbose[] = {prog, verbose, level, file};
    CHECK_FALSE(cli::shouldRunHeadless(4, gui_verbose));

    char* gui_bridge[] = {prog, bridge, file};
    CHECK_FALSE(cli::shouldRunHeadless(3, gui_bridge));

    char* headless_validate[] = {prog, validate, file};
    CHECK(cli::shouldRunHeadless(3, headless_validate));

    char* headless_help[] = {prog, help};
    CHECK(cli::shouldRunHeadless(2, headless_help));

    // -v without a verbosity value before a subcommand must not swallow the subcommand.
    char* headless_bare_v[] = {prog, verbose, validate, file};
    CHECK(cli::shouldRunHeadless(4, headless_bare_v));

    // Unknown single-dash flag routes to headless CLI error instead of launching GUI.
    char* unknown_single[] = {prog, bogus, file};
    CHECK(cli::shouldRunHeadless(3, unknown_single));
}

TEST_CASE("cli::runHeadless handles --help and usage errors") {
    {
        std::ostringstream out;
        std::ostringstream err;
        CHECK(cli::runHeadless({"--help"}, out, err) == 0);
        CHECK(out.str().find("validate") != std::string::npos);
        CHECK(out.str().find("live <command>") != std::string::npos);
        CHECK(err.str().empty());
    }
    {
        std::ostringstream out;
        std::ostringstream err;
        CHECK(cli::runHeadless({"validate"}, out, err) == 2);
        CHECK(err.str().find("missing input") != std::string::npos);
    }
    {
        std::ostringstream out;
        std::ostringstream err;
        CHECK(cli::runHeadless({"robot.urdf"}, out, err) == 2);
        CHECK(err.str().find("unknown command") != std::string::npos);
    }
    {
        std::ostringstream out;
        std::ostringstream err;
        CHECK(cli::runHeadless({"--bogus", "robot.urdf"}, out, err) == 2);
        CHECK(err.str().find("unknown option") != std::string::npos);
    }
    {
        std::ostringstream out;
        std::ostringstream err;
        CHECK(cli::runHeadless({"stats", "--pose", "", "robot.urdf"}, out, err) == 2);
    }
    {
        std::ostringstream out;
        std::ostringstream err;
        CHECK(cli::runHeadless({"stats", "--pose", "--strict", "robot.urdf"}, out, err) == 2);
    }
    {
        std::ostringstream out;
        std::ostringstream err;
        CHECK(cli::runHeadless({"validate", "--xacro-arg", "a=1", "robot.urdf"}, out, err) == 2);
        CHECK(err.str().find(".xacro") != std::string::npos);
    }
    {
        std::ostringstream out;
        std::ostringstream err;
        CHECK(cli::runHeadless({"validate", "--xacro-arg", "missing_equals", "a.xacro"}, out,
                               err) == 2);
    }
}

TEST_CASE("cli::runHeadless runs validate, stats, self-collision, export-urdf, and --pose") {
    TempDir dir("urdf_editor_cli_test");
    const std::string urdf_xml = R"(
        <robot name="cli_bot">
            <link name="base">
                <inertial>
                    <mass value="2.0"/>
                    <inertia ixx="0.1" iyy="0.1" izz="0.1" ixy="0" ixz="0" iyz="0"/>
                </inertial>
                <collision><geometry><box size="0.4 0.4 0.4"/></geometry></collision>
            </link>
            <link name="mid">
                <inertial>
                    <mass value="1.0"/>
                    <inertia ixx="0.05" iyy="0.05" izz="0.05" ixy="0" ixz="0" iyz="0"/>
                </inertial>
            </link>
            <link name="tip">
                <inertial>
                    <mass value="1.0"/>
                    <inertia ixx="0.05" iyy="0.05" izz="0.05" ixy="0" ixz="0" iyz="0"/>
                </inertial>
                <collision><geometry><box size="0.4 0.4 0.4"/></geometry></collision>
            </link>
            <joint name="j1" type="fixed">
                <parent link="base"/><child link="mid"/>
                <origin xyz="1.0 0 0" rpy="0 0 0"/>
            </joint>
            <joint name="j2" type="prismatic">
                <parent link="mid"/><child link="tip"/>
                <axis xyz="1 0 0"/>
                <limit lower="-2.0" upper="2.0" effort="10" velocity="1"/>
            </joint>
        </robot>
    )";
    const std::filesystem::path urdf_file = dir.path / "cli_bot.urdf";
    {
        std::ofstream f(urdf_file);
        f << urdf_xml;
    }

    // Refuse overwriting the input file via export-urdf -o.
    {
        std::ostringstream out;
        std::ostringstream err;
        CHECK(cli::runHeadless({"export-urdf", urdf_file.string(), "-o", urdf_file.string()}, out,
                               err) == 2);
        CHECK(err.str().find("must not overwrite") != std::string::npos);
    }

    // validate, stats, and default-pose self-collision all pass with exit 0.
    {
        std::ostringstream out;
        std::ostringstream err;
        CHECK(cli::runHeadless({"validate", urdf_file.string(), "--strict"}, out, err) == 0);
        const json j = json::parse(out.str());
        CHECK(j["ok"] == true);
        CHECK(j["result"]["valid"] == true);
        CHECK(j["result"]["errors"] == 0);
        CHECK(j["result"]["warnings"] == 0);
    }
    {
        std::ostringstream out;
        std::ostringstream err;
        CHECK(cli::runHeadless({"stats", urdf_file.string()}, out, err) == 0);
        const json j = json::parse(out.str());
        CHECK(j["result"]["robot"] == "cli_bot");
        CHECK(j["result"]["links"] == 3);
        CHECK(j["result"]["joints"] == 2);
        CHECK(j["result"]["dof"] == 1);
        CHECK(j["result"]["total_mass"].get<double>() == doctest::Approx(4.0));
    }
    {
        std::ostringstream out;
        std::ostringstream err;
        CHECK(cli::runHeadless({"self-collision", urdf_file.string()}, out, err) == 0);
        const json j = json::parse(out.str());
        CHECK(j["result"]["collision_free"] == true);
        CHECK(j["result"]["coverage"]["tested_pairs"] == 1);
    }

    // Apply pose YAML moving tip onto base (j2 = -1.0) -> self-collision detected -> exit 1!
    const std::filesystem::path pose_file = dir.path / "pose.yaml";
    {
        std::ofstream f(pose_file);
        f << "j2: -1.0\n";
    }
    {
        std::ostringstream out;
        std::ostringstream err;
        const int rc = cli::runHeadless(
            {"self-collision", urdf_file.string(), "--pose", pose_file.string()}, out, err);
        CHECK(rc == 1);
        const json j = json::parse(out.str());
        CHECK(j["ok"] == true);
        CHECK(j["result"]["collision_free"] == false);
        CHECK(j["result"]["complete"] == true);
        CHECK(j["result"]["count"] == 1);
        CHECK(j["result"]["pairs"][0][0] == "base");
        CHECK(j["result"]["pairs"][0][1] == "tip");
    }

    // Export URDF to stdout ('-') and to a separate file.
    const std::filesystem::path exported = dir.path / "exported.urdf";
    {
        std::ostringstream out;
        std::ostringstream err;
        CHECK(cli::runHeadless({"export-urdf", urdf_file.string(), "-o", "-"}, out, err) == 0);
        CHECK(out.str().find("<robot name=\"cli_bot\">") != std::string::npos);
    }
    {
        std::ostringstream out;
        std::ostringstream err;
        CHECK(cli::runHeadless({"export-urdf", urdf_file.string(), "-o", exported.string()}, out,
                               err) == 0);
        CHECK(std::filesystem::exists(exported));
    }

    // Leading bare -v before subcommand works, and unmatched pose fails with exit 1.
    {
        std::ostringstream out;
        std::ostringstream err;
        CHECK(cli::runHeadless({"-v", "validate", urdf_file.string()}, out, err) == 0);
    }
    const std::filesystem::path bad_pose = dir.path / "bad_pose.yaml";
    {
        std::ofstream f(bad_pose);
        f << "nonexistent_joint: 1.0\n";
    }
    {
        std::ostringstream out;
        std::ostringstream err;
        CHECK(cli::runHeadless({"self-collision", urdf_file.string(), "--pose", bad_pose.string()},
                               out, err) == 1);
        const json j = json::parse(out.str());
        CHECK(j["ok"] == false);
        CHECK(j["error"]["code"] == "pose_failed");
    }
}

TEST_CASE("cli::runHeadless fails on unreadable collision meshes and unknown joint types") {
    TempDir dir("urdf_editor_cli_strict");

    // Missing collision mesh must not report a false-green self-collision pass.
    const std::filesystem::path missing_mesh_urdf = dir.path / "missing_mesh.urdf";
    {
        std::ofstream f(missing_mesh_urdf);
        f << R"(
            <robot name="mesh_bot">
                <link name="base">
                    <collision><geometry><mesh filename="does_not_exist.stl"/></geometry></collision>
                </link>
            </robot>
        )";
    }
    {
        std::ostringstream out;
        std::ostringstream err;
        CHECK(cli::runHeadless({"self-collision", missing_mesh_urdf.string()}, out, err) == 1);
        const json j = json::parse(out.str());
        CHECK(j["result"]["complete"] == false);
        CHECK(j["result"]["collision_free"] == false);
        CHECK_FALSE(j["result"]["skipped_geometries"].empty());
    }

    // Unknown joint type is rejected at parse time with structured JSON error.
    const std::filesystem::path bad_joint_urdf = dir.path / "bad_joint.urdf";
    {
        std::ofstream f(bad_joint_urdf);
        f << R"(
            <robot name="bad_joint_bot">
                <link name="a"/><link name="b"/>
                <joint name="j" type="ball">
                    <parent link="a"/><child link="b"/>
                </joint>
            </robot>
        )";
    }
    {
        std::ostringstream out;
        std::ostringstream err;
        CHECK(cli::runHeadless({"validate", "--strict", bad_joint_urdf.string()}, out, err) == 1);
        const json j = json::parse(out.str());
        CHECK(j["ok"] == false);
        CHECK(j["error"]["code"] == "load_failed");
        CHECK(j["error"]["message"].get<std::string>().find("unknown joint type") !=
              std::string::npos);
    }

    // validate --strict fails on warnings while plain validate succeeds.
    const std::filesystem::path warn_urdf = dir.path / "warn.urdf";
    {
        std::ofstream f(warn_urdf);
        f << R"(
            <robot name="warn_bot">
                <link name="base">
                    <inertial>
                        <mass value="0.0"/>
                        <inertia ixx="0" iyy="0" izz="0" ixy="0" ixz="0" iyz="0"/>
                    </inertial>
                </link>
            </robot>
        )";
    }
    {
        std::ostringstream out1, err1;
        CHECK(cli::runHeadless({"validate", warn_urdf.string()}, out1, err1) == 0);
        std::ostringstream out2, err2;
        CHECK(cli::runHeadless({"validate", "--strict", warn_urdf.string()}, out2, err2) == 1);
    }
}

TEST_CASE("cli::runHeadless guards pose overwrite, validates xacro-arg names, and checks stdout") {
    TempDir dir("urdf_editor_cli_safety");

    const std::filesystem::path urdf_path = dir.path / "bot.urdf";
    {
        std::ofstream f(urdf_path);
        f << R"(
            <robot name="bot">
                <link name="base"/>
                <link name="arm"/>
                <joint name="j1" type="revolute">
                    <parent link="base"/><child link="arm"/>
                    <limit lower="-1.5" upper="1.5" effort="10" velocity="1"/>
                </joint>
            </robot>
        )";
    }
    const std::filesystem::path pose_path = dir.path / "pose.yaml";
    const std::string pose_content = "j1: 0.5\n";
    {
        std::ofstream f(pose_path);
        f << pose_content;
    }

    // export-urdf -o must refuse to overwrite --pose (exact path and normalized relative alias).
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"export-urdf", urdf_path.string(), "--pose", pose_path.string(),
                                "-o", pose_path.string()},
                               out, err) == 2);
        CHECK(err.str().find("overwrite") != std::string::npos);
        std::ifstream check_pose(pose_path);
        std::ostringstream buf;
        buf << check_pose.rdbuf();
        CHECK(buf.str() == pose_content);
    }
    {
        const std::filesystem::path alias_pose = dir.path / "." / "pose.yaml";
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"export-urdf", urdf_path.string(), "--pose", pose_path.string(),
                                "-o", alias_pose.string()},
                               out, err) == 2);
        CHECK(err.str().find("overwrite") != std::string::npos);
    }

    // --xacro-arg must reject ':=' syntax (colon inside argument name).
    {
        const std::filesystem::path xacro_path = dir.path / "bot.urdf.xacro";
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"validate", "--xacro-arg", "prefix:=left_", xacro_path.string()},
                               out, err) == 2);
        CHECK(err.str().find("--xacro-arg") != std::string::npos);
    }

    // Unwritable / bad output stream must fail with exit code 1 rather than silently returning 0.
    {
        std::ostringstream bad_out;
        bad_out.setstate(std::ios::badbit);
        std::ostringstream err;
        CHECK(cli::runHeadless({"--help"}, bad_out, err) == 1);
        CHECK(err.str().find("write output") != std::string::npos);
    }
    {
        std::ostringstream bad_out;
        bad_out.setstate(std::ios::badbit);
        std::ostringstream err;
        CHECK(cli::runHeadless({"stats", urdf_path.string()}, bad_out, err) == 1);
        CHECK(err.str().find("write output") != std::string::npos);
    }
}
