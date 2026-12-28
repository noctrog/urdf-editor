#include <agent_ipc.h>
#include <agent_protocol.h>
#include <cli.h>
#include <command.h>
#include <doctest/doctest.h>
#include <robot.h>
#include <robot_ops_api.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifndef _WIN32
#include <sys/stat.h>
#include <unistd.h>
#endif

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

// Short, owner-only runtime directory that stays well within macOS's 104-byte sun_path limit.
struct ShortRuntimeDir {
    std::filesystem::path path;
    bool owned = false;
    explicit ShortRuntimeDir(const std::string& prefix) {
        static std::atomic<uint64_t> counter{0};
#ifdef _WIN32
        const std::filesystem::path base = std::filesystem::temp_directory_path();
#else
        const std::filesystem::path base("/tmp");
#endif
        for (int attempt = 0; attempt < 32; ++attempt) {
#ifdef _WIN32
            const std::string name = prefix + "_" + ipc::generateRandomId().substr(0, 12) + "_" +
                                     std::to_string(++counter);
#else
            const std::string name = prefix + "_" +
                                     std::to_string(static_cast<long long>(getpid())) + "_" +
                                     std::to_string(++counter);
#endif
            const std::filesystem::path candidate = base / name;
            std::error_code ec;
            if (std::filesystem::create_directory(candidate, ec) && !ec) {
                path = candidate;
                owned = true;
                break;
            }
        }
        REQUIRE(owned);
#ifndef _WIN32
        REQUIRE(chmod(path.c_str(), 0700) == 0);
        // Reserve room for '/<pid>-<16hex>.sock' + NUL within POSIX sun_path (104 bytes on macOS).
        REQUIRE(path.string().size() + 36 < 104U);
#endif
    }
    ShortRuntimeDir(const ShortRuntimeDir&) = delete;
    ShortRuntimeDir& operator=(const ShortRuntimeDir&) = delete;
    ~ShortRuntimeDir() {
        if (!owned) return;
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
    }
};

struct EnvGuard {
    std::string var_name;
    bool had_old = false;
    std::string old_value;

    EnvGuard(std::string name, std::optional<std::string> new_value) : var_name(std::move(name)) {
        if (const char* cur = std::getenv(var_name.c_str())) {
            had_old = true;
            old_value = cur;
        }
        REQUIRE(apply(new_value));
    }
    EnvGuard(const EnvGuard&) = delete;
    EnvGuard& operator=(const EnvGuard&) = delete;
    ~EnvGuard() {
        if (had_old) {
            CHECK(apply(old_value));
        } else {
            CHECK(apply(std::nullopt));
        }
    }

   private:
    bool apply(const std::optional<std::string>& val) const {
#ifdef _WIN32
        return _putenv_s(var_name.c_str(), val ? val->c_str() : "") == 0;
#else
        if (val) {
            return setenv(var_name.c_str(), val->c_str(), 1) == 0;
        }
        return unsetenv(var_name.c_str()) == 0;
#endif
    }
};

void writeTextFile(const std::filesystem::path& file_path, const std::string& content) {
    std::ofstream f(file_path, std::ios::binary | std::ios::trunc);
    REQUIRE(f.is_open());
    f << content;
    f.flush();
    REQUIRE(f.good());
}

std::string readTextFile(const std::filesystem::path& file_path) {
    std::ifstream f(file_path, std::ios::binary);
    REQUIRE(f.is_open());
    std::ostringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

std::filesystem::path writeSampleArmUrdf(const std::filesystem::path& file_path) {
    writeTextFile(file_path, R"(
        <robot name="sample_arm">
            <material name="blue">
                <color rgba="0.1 0.2 0.8 1.0"/>
            </material>
            <link name="base">
                <inertial>
                    <mass value="2.0"/>
                    <inertia ixx="0.1" iyy="0.1" izz="0.1" ixy="0" ixz="0" iyz="0"/>
                </inertial>
                <visual>
                    <geometry><box size="0.4 0.4 0.4"/></geometry>
                    <material name="blue"/>
                </visual>
                <collision><geometry><box size="0.4 0.4 0.4"/></geometry></collision>
            </link>
            <link name="upper">
                <inertial>
                    <mass value="1.0"/>
                    <inertia ixx="0.05" iyy="0.05" izz="0.05" ixy="0" ixz="0" iyz="0"/>
                </inertial>
                <visual><geometry><box size="0.2 0.2 0.5"/></geometry></visual>
            </link>
            <link name="tip">
                <inertial>
                    <mass value="1.0"/>
                    <inertia ixx="0.05" iyy="0.05" izz="0.05" ixy="0" ixz="0" iyz="0"/>
                </inertial>
                <collision><geometry><box size="0.4 0.4 0.4"/></geometry></collision>
            </link>
            <joint name="j1" type="revolute">
                <parent link="base"/><child link="upper"/>
                <origin xyz="1.0 0 0" rpy="0 0 0"/>
                <axis xyz="0 0 1"/>
                <limit lower="-1.5" upper="1.5" effort="10" velocity="2"/>
            </joint>
            <joint name="j2" type="prismatic">
                <parent link="upper"/><child link="tip"/>
                <axis xyz="1 0 0"/>
                <limit lower="-2.0" upper="2.0" effort="10" velocity="1"/>
            </joint>
            <transmission name="tx_j1"><joint name="j1"/></transmission>
        </robot>
    )");
    return file_path;
}

class LiveBridgeFixture {
   public:
    using Handler = std::function<std::string(const std::string&)>;

    LiveBridgeFixture(const std::string& open_file, const std::string& robot_name, Handler fn)
        : runtime_dir_("ucli_rt"),
          rt_env_("URDF_EDITOR_RUNTIME_DIR", runtime_dir_.path.string()),
          pid_env_("URDF_EDITOR_PID", std::nullopt),
          handler_(std::move(fn)) {
        std::string start_err;
        REQUIRE(server_.start(start_err, runtime_dir_.path));
        server_.updateMetadata(open_file, "", robot_name);
        worker_ = std::thread([this]() {
            while (!stop_.load()) {
                server_.poll([this](const std::string& req) {
                    Handler current_handler;
                    {
                        std::lock_guard<std::mutex> lock(mu_);
                        recorded_.push_back(req);
                        current_handler = handler_;
                    }
                    return current_handler(req);
                });
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        });
    }

    LiveBridgeFixture(const LiveBridgeFixture&) = delete;
    LiveBridgeFixture& operator=(const LiveBridgeFixture&) = delete;

    ~LiveBridgeFixture() {
        stop_.store(true);
        if (worker_.joinable()) worker_.join();
        server_.stop();
    }

    void setHandler(Handler fn) {
        std::lock_guard<std::mutex> lock(mu_);
        handler_ = std::move(fn);
    }

    std::vector<std::string> takeRecordedRequests() {
        std::lock_guard<std::mutex> lock(mu_);
        std::vector<std::string> copy;
        copy.swap(recorded_);
        return copy;
    }

    int64_t pid() const { return server_.pid(); }

   private:
    ShortRuntimeDir runtime_dir_;
    EnvGuard rt_env_;
    EnvGuard pid_env_;
    ipc::BridgeServer server_;
    std::mutex mu_;
    Handler handler_;
    std::vector<std::string> recorded_;
    std::atomic<bool> stop_{false};
    std::thread worker_;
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

TEST_CASE(
    "cli::shouldRunHeadless and runHeadless handle numeric -v, --headless, and subcommand help") {
    char prog[] = "urdf-editor";
    char file[] = "robot.urdf";
    char vflag[] = "-v";
    char vnum[] = "2";
    char vneg[] = "-1";
    char bridge[] = "--agent-bridge";
    char headless[] = "--headless";
    char validate[] = "validate";

    char* gui_num_v[] = {prog, vflag, vnum, file};
    CHECK_FALSE(cli::shouldRunHeadless(4, gui_num_v));

    char* gui_neg_v[] = {prog, vflag, vneg, file};
    CHECK_FALSE(cli::shouldRunHeadless(4, gui_neg_v));

    char* headless_num_v[] = {prog, vflag, vnum, validate, file};
    CHECK(cli::shouldRunHeadless(5, headless_num_v));

    char* headless_only[] = {prog, headless, file};
    CHECK_FALSE(cli::shouldRunHeadless(3, headless_only));

    char* gui_bridge_headless[] = {prog, bridge, headless, file};
    CHECK_FALSE(cli::shouldRunHeadless(4, gui_bridge_headless));

    TempDir dir("urdf_cli_verb");
    const auto urdf_file = writeSampleArmUrdf(dir.path / "arm.urdf");

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({}, out, err) == 0);
        CHECK(out.str().find("Usage:") != std::string::npos);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"--headless"}, out, err) == 2);
        CHECK(err.str().find("--headless") != std::string::npos);
    }

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"-v", "1", "stats", urdf_file.string()}, out, err) == 0);
        CHECK(json::parse(out.str())["result"]["robot"] == "sample_arm");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"-v", "INFO", "stats", urdf_file.string()}, out, err) == 0);
        CHECK(json::parse(out.str())["ok"] == true);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"stats", "-v", "2", urdf_file.string()}, out, err) == 0);
        CHECK(json::parse(out.str())["ok"] == true);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"stats", "-v", urdf_file.string()}, out, err) == 0);
        CHECK(json::parse(out.str())["ok"] == true);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"validate", "--help"}, out, err) == 0);
        CHECK(out.str().find("Headless JSON CLI") != std::string::npos);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"stats", "-h"}, out, err) == 0);
        CHECK(out.str().find("Headless JSON CLI") != std::string::npos);
    }
}

TEST_CASE("cli::runHeadless skill subcommand covers help, show, install, idempotency, and errors") {
    {
        std::ostringstream bare_out, bare_err;
        CHECK(cli::runHeadless({"skill"}, bare_out, bare_err) == 0);
        std::ostringstream show_out, show_err;
        CHECK(cli::runHeadless({"skill", "show"}, show_out, show_err) == 0);
        CHECK(bare_out.str() == show_out.str());
        CHECK(bare_out.str().find("URDF Editor Agent Workflow") != std::string::npos);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"skill", "--help"}, out, err) == 0);
        CHECK(out.str().find("skill [show]") != std::string::npos);
        CHECK(out.str().find("skill install") != std::string::npos);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"skill", "unknown_op"}, out, err) == 2);
        CHECK(err.str().find("unknown skill subcommand") != std::string::npos);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"skill", "install", "--dir"}, out, err) == 2);
        CHECK(err.str().find("--dir requires a path") != std::string::npos);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"skill", "install", "--dir", ""}, out, err) == 2);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"skill", "install", "--bogus"}, out, err) == 2);
        CHECK(err.str().find("unknown option") != std::string::npos);
    }

    TempDir dir("urdf_cli_skill");
    const auto dest = dir.path / "urdf-editor" / "SKILL.md";

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"skill", "install", "--dir", dir.path.string()}, out, err) == 0);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        CHECK(std::filesystem::is_regular_file(dest));
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"skill", "install", "--dir", dir.path.string()}, out, err) == 0);
        CHECK(json::parse(out.str())["ok"] == true);
    }

    writeTextFile(dest, "custom modified skill\n");
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"skill", "install", "--dir", dir.path.string()}, out, err) == 1);
        CHECK(err.str().find("--overwrite") != std::string::npos);
        CHECK(readTextFile(dest) == "custom modified skill\n");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"skill", "install", "--dir", dir.path.string(), "--overwrite"}, out,
                               err) == 0);
        CHECK(readTextFile(dest) != "custom modified skill\n");
    }

    const auto blocker = dir.path / "not_a_dir";
    writeTextFile(blocker, "blocker");
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"skill", "install", "--dir", blocker.string()}, out, err) == 1);
        CHECK(err.str().find("failed to create") != std::string::npos);
    }

    TempDir fake_home("urdf_cli_home");
#ifdef _WIN32
    const std::string home_var = "USERPROFILE";
#else
    const std::string home_var = "HOME";
#endif
    {
        EnvGuard home_guard(home_var, fake_home.path.string());
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"skill", "install"}, out, err) == 0);
        CHECK(std::filesystem::is_regular_file(fake_home.path / ".agents" / "skills" /
                                               "urdf-editor" / "SKILL.md"));
    }
    {
        EnvGuard empty_home(home_var, std::nullopt);
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"skill", "install"}, out, err) == 1);
        CHECK(err.str().find("home directory") != std::string::npos);
    }
}

TEST_CASE("cli::runHeadless parses typed flags, --args/--args-file, --patch-file, and errors") {
    TempDir dir("urdf_cli_flags");
    const auto urdf_file = writeSampleArmUrdf(dir.path / "arm.urdf");

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"get-link", "--link", "base", urdf_file.string(), "--json"}, out,
                               err) == 0);
        CHECK(json::parse(out.str())["result"]["name"] == "base");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"get-link", urdf_file.string(), "--link"}, out, err) == 2);
        CHECK(err.str().find("requires a value") != std::string::npos);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"stats", urdf_file.string(), "--unknown-flag"}, out, err) == 2);
        CHECK(err.str().find("unknown or unexpected") != std::string::npos);
    }

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"self-collision", urdf_file.string(), "--min-tested-pairs", "-1"},
                               out, err) == 2);
        CHECK(err.str().find("non-negative integer") != std::string::npos);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"self-collision", urdf_file.string(), "--min-tested-pairs", "1"},
                               out, err) == 0);
        const json resp = json::parse(out.str());
        CHECK(resp["check_passed"] == true);
        CHECK(resp["result"]["meets_min_tested_pairs"] == true);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"self-collision", urdf_file.string(), "--min-tested-pairs", "5"},
                               out, err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["check_passed"] == false);
        CHECK(resp["result"]["meets_min_tested_pairs"] == false);
    }

    const auto args_file = dir.path / "args.json";
    writeTextFile(args_file, R"({"link":"base"})");
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"get-link", urdf_file.string(), "--args", R"({"link":"upper"})"},
                               out, err) == 0);
        CHECK(json::parse(out.str())["result"]["name"] == "upper");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"get-link", urdf_file.string(), "--args", "[1,2]"}, out, err) == 2);
        CHECK(err.str().find("JSON object") != std::string::npos);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"get-link", urdf_file.string(), "--args", "{bad"}, out, err) == 2);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"get-link", urdf_file.string(), "--args-file", args_file.string()},
                               out, err) == 0);
        CHECK(json::parse(out.str())["result"]["name"] == "base");
    }
    {
        std::istringstream in(R"({"link":"tip"})");
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"get-link", urdf_file.string(), "--args-file", "-"}, out, err,
                               &in) == 0);
        CHECK(json::parse(out.str())["result"]["name"] == "tip");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"get-link", urdf_file.string(), "--args-file",
                                (dir.path / "nope.json").string()},
                               out, err) == 2);
        CHECK(err.str().find("Could not open") != std::string::npos);
    }
    {
        const auto rename_args = dir.path / "rename_args.json";
        writeTextFile(rename_args, R"({"name":"renamed"})");
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"rename-robot", urdf_file.string(), "--args-file",
                                rename_args.string(), "-o", rename_args.string()},
                               out, err) == 2);
        CHECK(err.str().find("must not overwrite input file") != std::string::npos);
    }

    {
        std::ostringstream out, err;
        CHECK(
            cli::runHeadless({"add-joint", urdf_file.string(), "--parent", "base", "--name",
                              "j_cont", "--child-link", "c_cont", "--type", "continuous", "--axis",
                              "0,1,0", "--xyz", "0.1,0.2,0.3", "--rpy", "0,0,0.5", "--dry-run"},
                             out, err) == 0);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        CHECK(resp["changed"] == true);
        CHECK(resp["output_written"] == false);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"add-joint", urdf_file.string(), "--axis", "0,1"}, out, err) == 2);
        CHECK(err.str().find("--axis expects") != std::string::npos);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"add-joint", urdf_file.string(), "--xyz", "1,2"}, out, err) == 2);
        CHECK(err.str().find("--xyz expects") != std::string::npos);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"add-joint", urdf_file.string(), "--rpy", "a,b,c"}, out, err) == 2);
    }

    for (const char* val : {"true", "1", "yes", "false", "0", "no"}) {
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"mirror-subtree", urdf_file.string(), "--link", "upper", "--axis", "y", "--find",
                   "upper", "--replace", "upper_r", "--mirror-mesh-scale", val, "--dry-run"},
                  out, err) == 0);
        CHECK(json::parse(out.str())["ok"] == true);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"mirror-subtree", urdf_file.string(), "--link", "upper",
                                "--mirror-mesh-scale", "maybe", "--dry-run"},
                               out, err) == 2);
        CHECK(err.str().find("true or false") != std::string::npos);
    }

    const auto patch_file = dir.path / "patch.json";
    writeTextFile(patch_file, R"({"inertial":{"mass":3.5}})");
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"update-link", urdf_file.string(), "--link", "base", "--patch-file",
                                patch_file.string(), "--dry-run"},
                               out, err) == 0);
        CHECK(json::parse(out.str())["ok"] == true);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"update-link", urdf_file.string(), "--link", "base", "--patch-file",
                                (dir.path / "missing_patch.json").string(), "--dry-run"},
                               out, err) == 2);
        CHECK(err.str().find("Could not open") != std::string::npos);
    }

    for (const auto& argv : std::vector<std::vector<std::string>>{
             {"compute-inertia", urdf_file.string(), "--link", "base", "--mass", "not_a_num"},
             {"compute-inertia", urdf_file.string(), "--link", "base", "--indices", "0,,1"},
             {"compute-inertia", urdf_file.string(), "--link", "base", "--indices", "0,-1"},
             {"compute-inertia", urdf_file.string(), "--link", "base", "--indices", "0,"},
             {"compute-inertia", urdf_file.string(), "--link", "base", "--mass-fractions",
              "0.5,abc"},
         }) {
        std::ostringstream out, err;
        CHECK(cli::runHeadless(argv, out, err) == 2);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"fit-collision", urdf_file.string(), "--link", "base", "--visual",
                                "0", "--shape", "box", "--dry-run"},
                               out, err) == 0);
        CHECK(json::parse(out.str())["ok"] == true);
    }

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"material-add", urdf_file.string(), "--name", "green", "--rgba",
                                "0,1,0,1", "--texture", "green.png", "--dry-run"},
                               out, err) == 0);
        CHECK(json::parse(out.str())["ok"] == true);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"material-update", urdf_file.string(), "--name", "blue", "--rgba",
                                "null", "--texture", "null", "--dry-run"},
                               out, err) == 0);
        CHECK(json::parse(out.str())["ok"] == true);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"material-add", urdf_file.string(), "--name", "bad_mat", "--rgba",
                                "1,0,0", "--dry-run"},
                               out, err) == 2);
        CHECK(err.str().find("--rgba expects") != std::string::npos);
    }

    const auto pose_file = dir.path / "pose.yaml";
    writeTextFile(pose_file, "j1: 0.3\nj2: -0.2\n");
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"set-pose", urdf_file.string(), "--set", "j1=0.25", "--set", "j2=-0.1"}, out,
                  err) == 0);
        CHECK(json::parse(out.str())["ok"] == true);
    }
    for (const auto& argv : std::vector<std::vector<std::string>>{
             {"set-pose", urdf_file.string(), "--set", "missing_eq"},
             {"set-pose", urdf_file.string(), "--set", "j1=abc"},
             {"set-pose", urdf_file.string(), "--yaml", (dir.path / "missing.yaml").string()},
         }) {
        std::ostringstream out, err;
        CHECK(cli::runHeadless(argv, out, err) == 2);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"set-pose", urdf_file.string(), "--yaml", pose_file.string()}, out,
                               err) == 0);
        CHECK(json::parse(out.str())["ok"] == true);
    }
}

TEST_CASE(
    "cli::runHeadless covers --new, request, batch --summary, persistence, and render guards") {
    TempDir dir("urdf_cli_persist");
    const auto urdf_file = writeSampleArmUrdf(dir.path / "arm.urdf");

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"stats", "--new"}, out, err) == 0);
        const json resp = json::parse(out.str());
        CHECK(resp["result"]["robot"] == "robot");
        CHECK(resp["result"]["links"] == 1);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"stats", urdf_file.string(), "--new", "extra"}, out, err) == 2);
        CHECK(err.str().find("cannot combine") != std::string::npos);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"stats", "--new", "bot", "--pose", "p.yaml"}, out, err) == 2);
        CHECK(err.str().find("--pose cannot be combined") != std::string::npos);
    }
    {
        std::string bad_name = "bad";
        bad_name.push_back('\x01');
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"stats", "--new", bad_name}, out, err) == 2);
    }

    const auto req_file = dir.path / "req.json";
    writeTextFile(req_file, R"({"cmd":"stats"})");
    for (const auto& argv : std::vector<std::vector<std::string>>{
             {"request", urdf_file.string()},
             {"request", urdf_file.string(), "--json"},
             {"request", urdf_file.string(), "--file"},
             {"request", urdf_file.string(), "--json", R"({"cmd":"stats"})", "extra_tok"},
             {"request", urdf_file.string(), "--file", (dir.path / "no_req.json").string()},
         }) {
        std::ostringstream out, err;
        CHECK(cli::runHeadless(argv, out, err) == 2);
    }
    {
        std::istringstream in(R"({"cmd":"stats"})");
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"request", urdf_file.string(), "--stdin"}, out, err, &in) == 0);
        CHECK(json::parse(out.str())["result"]["robot"] == "sample_arm");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"request", urdf_file.string(), "--file", req_file.string()}, out,
                               err) == 0);
        CHECK(json::parse(out.str())["result"]["robot"] == "sample_arm");
    }
    {
        const std::string apply_req =
            R"({"cmd":"compute-inertia","args":{"link":"base","from":"visual","index":0,"mass":2.0,"apply":true}})";
        std::ostringstream out1, err1;
        CHECK(cli::runHeadless({"request", urdf_file.string(), "--json", apply_req}, out1, err1) ==
              2);
        CHECK(err1.str().find("--dry-run") != std::string::npos);

        std::ostringstream out2, err2;
        CHECK(cli::runHeadless({"request", urdf_file.string(), "--json", apply_req, "--dry-run"},
                               out2, err2) == 0);
        CHECK(json::parse(out2.str())["output_written"] == false);
    }

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"batch", urdf_file.string(), "--file", (dir.path / "no_batch.json").string()},
                  out, err) == 2);
    }
    {
        std::istringstream in(R"({"not_commands":[]})");
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"batch", urdf_file.string(), "--stdin", "--dry-run"}, out, err,
                               &in) == 2);
        CHECK(err.str().find("JSON array") != std::string::npos);
    }
    {
        std::istringstream in(
            R"({"commands":[{"cmd":"rename-robot","args":{"name":"sum_bot"}},{"cmd":"stats"}]})");
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"batch", urdf_file.string(), "--stdin", "--summary", "--dry-run"},
                               out, err, &in) == 0);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        CHECK(resp["output_written"] == false);
        CHECK(resp["result"]["completed"] == 2);
    }

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"export-urdf", urdf_file.string(), "-o"}, out, err) == 2);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"rename-robot", urdf_file.string(), "--name", "x", "--in-place", "-o", "a.urdf"},
                  out, err) == 2);
        CHECK(err.str().find("cannot combine --in-place") != std::string::npos);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"rename-robot", "--new", "x", "--name", "y", "--in-place"}, out,
                               err) == 2);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"export-urdf", urdf_file.string(), "-o", (dir.path / "bad.xacro").string()}, out,
                  err) == 2);
    }

    const auto existing_out = dir.path / "existing.urdf";
    writeTextFile(existing_out, "<robot name=\"old\"/>\n");
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"export-urdf", urdf_file.string(), "-o", existing_out.string()},
                               out, err) == 2);
        CHECK(err.str().find("--overwrite") != std::string::npos);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"export-urdf", urdf_file.string(), "-o", existing_out.string(), "--overwrite"},
                  out, err) == 0);
        CHECK(readTextFile(existing_out).find("sample_arm") != std::string::npos);
    }

    const auto inplace_copy = writeSampleArmUrdf(dir.path / "inplace.urdf");
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"rename-robot", inplace_copy.string(), "--name", "in_place_bot", "--in-place"},
                  out, err) == 0);
        CHECK(json::parse(out.str())["output_written"] == true);
        CHECK(readTextFile(inplace_copy).find("in_place_bot") != std::string::npos);
    }

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"rename-joint", urdf_file.string(), "--old-name", "j1",
                                "--new-name", "j1_new", "-o", "-"},
                               out, err) == 0);
        CHECK(out.str().find("j1_new") != std::string::npos);
        CHECK(err.str().find("Warning:") != std::string::npos);
    }
    {
        std::istringstream in(
            R"([{"cmd":"rename-joint","args":{"old_name":"j1","new_name":"j1_batch"}}])");
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"batch", urdf_file.string(), "--stdin", "-o", "-"}, out, err,
                               &in) == 0);
        CHECK(out.str().find("j1_batch") != std::string::npos);
        CHECK(err.str().find("Warning:") != std::string::npos);
    }

    {
        const auto bad_dest = dir.path / "missing_subdir" / "out.urdf";
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"export-urdf", urdf_file.string(), "-o", bad_dest.string()}, out,
                               err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == false);
        CHECK(resp["error"]["code"] == "write_failed");
    }

    const auto pose_file = dir.path / "render_pose.yaml";
    writeTextFile(pose_file, "j1: 0.1\n");
    const auto dummy_png = dir.path / "out.png";
    for (const auto& argv : std::vector<std::vector<std::string>>{
             {"render", urdf_file.string(), "-o", ""},
             {"render", urdf_file.string(), "-o", dummy_png.string(), "--dry-run"},
             {"render", urdf_file.string(), "-o", dummy_png.string(), "--eye", "1,2"},
             {"render", urdf_file.string(), "-o", dummy_png.string(), "--margin", "abc"},
             {"render", urdf_file.string(), "-o", dummy_png.string(), "--bg", "invalid"},
             {"render", urdf_file.string(), "-o", dummy_png.string(), "--size", "640"},
             {"render", urdf_file.string(), "-o", dummy_png.string(), "--size", "0x480"},
             {"render", urdf_file.string(), "-o", dummy_png.string(), "--focus"},
         }) {
        std::ostringstream out, err;
        CHECK(cli::runHeadless(argv, out, err) == 2);
    }
    const std::string orig_urdf_text = readTextFile(urdf_file);
    const std::string orig_pose_text = readTextFile(pose_file);
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"render", urdf_file.string(), "-o", urdf_file.string()}, out,
                               err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["error"]["code"] == "invalid_argument");
        CHECK(resp["error"]["message"].get<std::string>().find("overwrite the input file") !=
              std::string::npos);
        CHECK(readTextFile(urdf_file) == orig_urdf_text);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"render", urdf_file.string(), "--pose", pose_file.string(), "-o",
                                pose_file.string()},
                               out, err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["error"]["code"] == "invalid_argument");
        CHECK(resp["error"]["message"].get<std::string>().find("overwrite the pose file") !=
              std::string::npos);
        CHECK(readTextFile(pose_file) == orig_pose_text);
    }
    {
        const json batch_render =
            json::array({json{{"cmd", "render"}, {"args", json{{"output", dummy_png.string()}}}}});
        std::istringstream in(batch_render.dump());
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"batch", urdf_file.string(), "--stdin", "--dry-run"}, out, err,
                               &in) == 1);
        CHECK(json::parse(out.str())["error"]["code"] == "dry_run");
    }
    {
        const auto urdf_out = dir.path / "batch_out.urdf";
        const json batch_render =
            json::array({json{{"cmd", "render"}, {"args", json{{"output", urdf_out.string()}}}}});
        std::istringstream in(batch_render.dump());
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"batch", urdf_file.string(), "--stdin", "-o", urdf_out.string()},
                               out, err, &in) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["error"]["code"] == "invalid_argument");
        CHECK(resp["error"]["message"].get<std::string>().find("URDF output file") !=
              std::string::npos);
        CHECK_FALSE(std::filesystem::exists(urdf_out));
    }
    {
        const auto batch_file = dir.path / "render_batch.json";
        const auto urdf_out2 = dir.path / "batch_out2.urdf";
        const json batch_render =
            json::array({json{{"cmd", "render"}, {"args", json{{"output", batch_file.string()}}}}});
        const std::string batch_text = batch_render.dump();
        writeTextFile(batch_file, batch_text);
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"batch", urdf_file.string(), "--file", batch_file.string(), "-o",
                                urdf_out2.string()},
                               out, err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["error"]["code"] == "invalid_argument");
        CHECK(resp["error"]["message"].get<std::string>().find("overwrite input file") !=
              std::string::npos);
        CHECK(readTextFile(batch_file) == batch_text);
    }
}

TEST_CASE("cli::runHeadless handles pose errors and .xacro expansion paths") {
    TempDir dir("urdf_cli_xacro");
    const auto urdf_file = writeSampleArmUrdf(dir.path / "arm.urdf");

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"stats", urdf_file.string(), "--pose", (dir.path / "no_pose.yaml").string()},
                  out, err) == 1);
        CHECK(json::parse(out.str())["error"]["code"] == "pose_failed");
    }
    const auto empty_pose = dir.path / "empty.yaml";
    writeTextFile(empty_pose, "# only comments\n\n");
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"stats", urdf_file.string(), "--pose", empty_pose.string()}, out,
                               err) == 1);
        CHECK(json::parse(out.str())["error"]["code"] == "pose_failed");
    }

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"validate", "bot.urdf.xacro", "--xacro-arg"}, out, err) == 2);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"stats", (dir.path / "missing.urdf.xacro").string()}, out, err) ==
              1);
        CHECK(json::parse(out.str())["error"]["code"] == "load_failed");
    }

#ifndef _WIN32
    const auto bin_dir = dir.path / "bin";
    REQUIRE(std::filesystem::create_directories(bin_dir));
    const auto xacro_input = dir.path / "bot.urdf.xacro";
    writeTextFile(xacro_input, "<robot name=\"stub\"/>\n");

    const auto mock_xacro = bin_dir / "xacro";
    writeTextFile(
        mock_xacro,
        "#!/bin/sh\n"
        "if [ \"$2\" = \"mode:=bad\" ]; then\n"
        "  echo '<robot name=\"bad\"><link name=\"a\"/><link name=\"b\"/>"
        "<joint name=\"j\" type=\"ball\"><parent link=\"a\"/><child link=\"b\"/></joint></robot>'\n"
        "  exit 0\n"
        "fi\n"
        "echo '<robot name=\"from_xacro\"><link name=\"base_link\"/></robot>'\n");
    REQUIRE(chmod(mock_xacro.c_str(), 0755) == 0);

    const char* cur_path = std::getenv("PATH");
    const std::string new_path =
        bin_dir.string() + (cur_path && *cur_path ? (std::string(":") + cur_path) : "");
    EnvGuard path_guard("PATH", new_path);

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"stats", xacro_input.string(), "--xacro-arg", "mode=good"}, out,
                               err) == 0);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        CHECK(resp["result"]["robot"] == "from_xacro");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"stats", xacro_input.string(), "--xacro-arg", "mode=bad"}, out,
                               err) == 1);
        CHECK(json::parse(out.str())["error"]["code"] == "load_failed");
    }
#endif
}

TEST_CASE("cli::runHeadless live subcommand covers help, validation, path normalization, and IPC") {
    {
        ShortRuntimeDir empty_rt("ucli_e");
        EnvGuard rt_env("URDF_EDITOR_RUNTIME_DIR", empty_rt.path.string());
        EnvGuard pid_env("URDF_EDITOR_PID", std::nullopt);

        {
            std::ostringstream out, err;
            CHECK(cli::runHeadless({"live"}, out, err) == 0);
            CHECK(out.str().find("live list") != std::string::npos);
            CHECK(out.str().find("--expected-doc") != std::string::npos);
        }
        {
            std::ostringstream out, err;
            CHECK(cli::runHeadless({"live", "--help"}, out, err) == 0);
            CHECK(out.str().find("live render") != std::string::npos);
        }
        {
            std::ostringstream out, err;
            CHECK(cli::runHeadless({"live", "list"}, out, err) == 0);
            const json resp = json::parse(out.str());
            CHECK(resp["ok"] == true);
            CHECK(resp["instances"].empty());
        }
        {
            std::ostringstream out, err;
            CHECK(cli::runHeadless({"live", "status"}, out, err) == 1);
            const json resp = json::parse(out.str());
            CHECK(resp["ok"] == false);
            CHECK(resp["error"]["code"] == "no_instances");
        }

        const std::vector<std::vector<std::string>> bad_live_calls = {
            {"live", "status", "--pid"},
            {"live", "status", "--pid", "0"},
            {"live", "status", "--pid", "-3"},
            {"live", "status", "--pid", "abc"},
            {"live", "status", "--match-file"},
            {"live", "status", "--match-file", ""},
            {"live", "status", "--timeout-ms"},
            {"live", "status", "--timeout-ms", "0"},
            {"live", "status", "--timeout-ms", "999999999999"},
            {"live", "status", "--expected-doc"},
            {"live", "status", "--expected-doc", ""},
            {"live", "status", "--expected-rev"},
            {"live", "status", "--expected-rev", "-1"},
            {"live", "status", "--expected-rev", "abc"},
            {"live", "request"},
            {"live", "request", "--json"},
            {"live", "request", "--file"},
            {"live", "request", "--json", R"({"cmd":"status"})", "extra"},
            {"live", "request", "--file", (empty_rt.path / "missing.json").string()},
            {"live", "request", "--json", "{bad"},
            {"live", "request", "--json", "[1,2]"},
            {"live", "request", "--expected-doc", "docA", "--json",
             R"({"cmd":"status","expected_document_id":"docB"})"},
            {"live", "request", "--expected-rev", "1", "--json",
             R"({"cmd":"status","expected_revision":2})"},
            {"live", "open", "a.xacro", "--xacro-arg", "bad:=1"},
        };
        for (const auto& argv : bad_live_calls) {
            std::ostringstream out, err;
            CHECK(cli::runHeadless(argv, out, err) == 2);
            CHECK_FALSE(err.str().empty());
        }
    }

    TempDir work_dir("ucli_work");
    const auto open_urdf = writeSampleArmUrdf(work_dir.path / "live_arm.urdf");
    auto parsed_robot = urdf::buildRobot(open_urdf.string().c_str());
    REQUIRE(parsed_robot.value.has_value());
    urdf::RobotPtr robot = *parsed_robot.value;
    robot->forwardKinematics();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};
    const std::string doc_id = "doc-live-cli-1";

    agent::ExecutionHooks hooks;
    hooks.get_document_id = [&]() { return doc_id; };
    hooks.get_document_revision = [&]() { return history.revision(); };
    hooks.get_active_robot = [&]() { return robot; };
    hooks.on_status = [&]() {
        agent::HookResult hr;
        hr.ok = true;
        hr.result_json = json{{"robot_name", robot->getName()},
                              {"file", open_urdf.string()},
                              {"document_id", doc_id},
                              {"document_revision", history.revision()}}
                             .dump();
        return hr;
    };

    auto default_handler = [&](const std::string& req_str) -> std::string {
        const json req = json::parse(req_str, nullptr, false);
        if (!req.is_discarded() && req.is_object() && req.contains("cmd") &&
            req["cmd"].is_string()) {
            const std::string c = req["cmd"].get<std::string>();
            if (c == "open" || c == "save" || c == "render" || c == "select") {
                return json{{"protocol", agent::kProtocolVersion},
                            {"ok", true},
                            {"cmd", c},
                            {"result", {{"echo_args", req.value("args", json::object())}}}}
                    .dump();
            }
        }
        return agent::executeRequest(req_str, ctx, hooks, false).json;
    };

    LiveBridgeFixture live(open_urdf.string(), robot->getName(), default_handler);

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"live", "list"}, out, err) == 0);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        REQUIRE(resp["instances"].size() == 1);
        CHECK(resp["instances"][0]["pid"] == live.pid());
        CHECK(resp["instances"][0]["reachable"] == true);
        CHECK(resp["instances"][0]["robot_name"] == "sample_arm");
    }

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"live", "status", "--pid", std::to_string(live.pid() + 99999)}, out,
                               err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == false);
        CHECK(resp["error"]["code"] == "instance_not_found");
        REQUIRE(resp["instances"].size() == 1);
        CHECK(resp["instances"][0]["pid"] == live.pid());
    }

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"live", "status", "--pid", std::to_string(live.pid()), "--timeout-ms", "3000"},
                  out, err) == 0);
        CHECK(json::parse(out.str())["ok"] == true);
    }

    live.takeRecordedRequests();
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"live", "status", "--match-file", open_urdf.string()}, out, err) ==
              0);
        CHECK(json::parse(out.str())["ok"] == true);
        const auto reqs = live.takeRecordedRequests();
        REQUIRE_FALSE(reqs.empty());
        const json last_req = json::parse(reqs.back());
        CHECK(last_req["expected_document_id"] == doc_id);
    }

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"live", "rename-robot", "--name", "live_renamed", "--expected-doc",
                                doc_id, "--expected-rev", "0"},
                               out, err) == 0);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        CHECK(resp["document_revision"] == 1);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"live", "rename-robot", "--name", "stale_name", "--expected-doc",
                                doc_id, "--expected-rev", "0"},
                               out, err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == false);
        CHECK(resp["error"]["code"] == "conflict");
    }

    auto lastRecordedJson = [&]() -> json {
        const auto reqs = live.takeRecordedRequests();
        REQUIRE_FALSE(reqs.empty());
        return json::parse(reqs.back());
    };

    live.takeRecordedRequests();
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"live", "select", "--link", "base", "--focus"}, out, err) == 0);
        const json last = lastRecordedJson();
        CHECK(last["args"]["link"] == "base");
        CHECK(last["args"]["focus"] == true);
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"live", "open", "rel_dir/sub/../bot.urdf", "--xacro-arg", "side=left"}, out,
                  err) == 0);
        const json last = lastRecordedJson();
        const std::filesystem::path got_path(last["args"]["path"].get<std::string>());
        CHECK(got_path.is_absolute());
        CHECK(got_path.filename() == "bot.urdf");
        REQUIRE(last["args"]["xacro_args"].size() == 1);
        CHECK(last["args"]["xacro_args"][0]["name"] == "side");
        CHECK(last["args"]["xacro_args"][0]["value"] == "left");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"live", "open", "--file", "rel_via_flag.urdf"}, out, err) == 0);
        const json last = lastRecordedJson();
        CHECK(std::filesystem::path(last["args"]["path"].get<std::string>()).is_absolute());
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"live", "save", "rel_out.urdf"}, out, err) == 0);
        const json last = lastRecordedJson();
        CHECK(std::filesystem::path(last["args"]["path"].get<std::string>()).is_absolute());
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"live", "save", "-o", "-"}, out, err) == 0);
        const json last = lastRecordedJson();
        CHECK(last["args"]["path"] == "-");
    }

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"live", "render", "-o", "rel_img/frame.png", "--focus", "base",
                                "--bg", "0.1,0.2,0.3", "--size", "320x240"},
                               out, err) == 0);
        const json last = lastRecordedJson();
        const std::string out_p = last["args"]["output"].get<std::string>();
        CHECK(std::filesystem::path(out_p).is_absolute());
        CHECK(last["args"]["focus"] == "base");
        CHECK(last["args"]["background"].size() == 3);
        CHECK(last["args"]["width"] == 320);
        CHECK(last["args"]["height"] == 240);
    }
    {
        for (const std::string& tmpl :
             std::vector<std::string>{"rel_img/{view}/../shot.png", "{view}/../shot.png"}) {
            std::ostringstream out, err;
            CHECK(cli::runHeadless({"live", "render", "-o", tmpl, "--views", "iso,front", "--bg",
                                    "0.1,0.2,0.3,1.0"},
                                   out, err) == 0);
            const json last = lastRecordedJson();
            const std::string out_p = last["args"]["output"].get<std::string>();
            CHECK(std::filesystem::path(out_p).is_absolute());
            CHECK(out_p.find("{view}") != std::string::npos);
            CHECK(last["args"]["background"].size() == 4);
        }
    }

    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"live", "request", "--json",
                                R"({"cmd":"export-urdf","args":{"target_dir":"rel_export"}})"},
                               out, err) == 0);
        const json last = lastRecordedJson();
        CHECK(std::filesystem::path(last["args"]["target_dir"].get<std::string>()).is_absolute());
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"live", "request", "--json", R"({"cmd":"status"})"}, out, err) ==
              0);
        CHECK(json::parse(out.str())["ok"] == true);
    }
    {
        const auto live_req_file = work_dir.path / "live_req.json";
        writeTextFile(live_req_file, R"({"cmd":"status","args":{}})");
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"live", "request", "--file", live_req_file.string(),
                                "--expected-doc", doc_id, "--expected-rev", "1"},
                               out, err) == 0);
        const json last = lastRecordedJson();
        CHECK(last["expected_document_id"] == doc_id);
        CHECK(last["expected_revision"] == 1);
    }
    {
        live.setHandler([&](const std::string& req_str) -> std::string {
            const json req = json::parse(req_str, nullptr, false);
            if (!req.is_discarded() && req.is_object() && req.value("cmd", "") == "batch") {
                return json{{"protocol", agent::kProtocolVersion},
                            {"ok", true},
                            {"cmd", "batch"},
                            {"result", {{"steps", json::array()}}}}
                    .dump();
            }
            return default_handler(req_str);
        });
        std::istringstream in(R"({"cmd":"batch","args":{"commands":[)"
                              R"({"cmd":"open","args":{"path":"nested_in.urdf"}},)"
                              R"({"cmd":"render","args":{"output":"nested_out.png"}},)"
                              R"({"cmd":"export-urdf","args":{"target_dir":"nested_dir"}}]}})");
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"live", "request", "--stdin"}, out, err, &in) == 0);
        const json last = lastRecordedJson();
        const auto& steps = last["args"]["commands"];
        REQUIRE(steps.size() == 3);
        CHECK(std::filesystem::path(steps[0]["args"]["path"].get<std::string>()).is_absolute());
        CHECK(std::filesystem::path(steps[1]["args"]["output"].get<std::string>()).is_absolute());
        CHECK(
            std::filesystem::path(steps[2]["args"]["target_dir"].get<std::string>()).is_absolute());
    }

    auto setTreeReply = [&](std::string reply, int delay_ms = 0) {
        live.setHandler([&, r = std::move(reply), delay_ms](const std::string& req_str) {
            const json req = json::parse(req_str, nullptr, false);
            if (req.is_object() && req.value("cmd", "") == "tree") {
                if (delay_ms > 0) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));
                }
                return r;
            }
            return default_handler(req_str);
        });
    };

    {
        setTreeReply(R"({"protocol":1,"ok":true})");
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"live", "tree"}, out, err) == 0);
    }
    {
        setTreeReply(
            R"({"protocol":1,"ok":true,"cmd":"batch","result":{"steps":[{"cmd":"tree","ok":false}]}})");
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"live", "tree"}, out, err) == 1);
    }
    {
        setTreeReply(
            R"({"protocol":1,"ok":true,"cmd":"batch","result":{"steps":[{"cmd":"validate","ok":true,"result":{"valid":false}}]}})");
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"live", "tree"}, out, err) == 1);
    }
    {
        setTreeReply("not valid json payload");
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"live", "tree"}, out, err) == 1);
        CHECK(out.str().find("not valid json payload") != std::string::npos);
    }
    {
        setTreeReply(R"({"protocol":1,"ok":true})", /*delay_ms=*/350);
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"live", "tree", "--timeout-ms", "80"}, out, err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == false);
        CHECK(resp["error"]["code"] == "timeout");
    }
}

TEST_CASE(
    "cli::runHeadless v2 QA regressions: strict JSON/YAML pose, early output_written, live list "
    "--pid") {
    TempDir dir("urdf_cli_v2_qa");
    const std::filesystem::path urdf_path = dir.path / "bot.urdf";
    {
        std::ofstream f(urdf_path);
        f << R"(<?xml version="1.0"?>
<robot name="pose_bot">
  <link name="base_link"/>
  <link name="arm"/>
  <joint name="j1" type="revolute">
    <parent link="base_link"/>
    <child link="arm"/>
    <origin xyz="1.0 0.0 0.0" rpy="0 0 0"/>
    <limit lower="-3.0" upper="3.0" effort="10" velocity="2"/>
  </joint>
</robot>)";
    }

    // 0. All-zero --pose must still execute initial forwardKinematics() so translated links keep
    //    their real world transform instead of identity.
    const std::filesystem::path zero_pose = dir.path / "zero.json";
    {
        std::ofstream f(zero_pose);
        f << R"({"j1": 0.0})";
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"get-transform", urdf_path.string(), "--link", "arm", "--pose",
                                zero_pose.string()},
                               out, err) == 0);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        CHECK(resp["result"]["xyz"][0].get<double>() == doctest::Approx(1.0));
    }

    // 1. Strict JSON pose (flat and wrapped {"joints": ...}) works with --pose and set-pose --yaml.
    const std::filesystem::path json_flat = dir.path / "pose_flat.json";
    {
        std::ofstream f(json_flat);
        f << R"({"j1": 0.75})";
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"get-joint", urdf_path.string(), "--joint", "j1", "--pose", json_flat.string()},
                  out, err) == 0);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        CHECK(resp["output_written"] == false);
        CHECK(resp["result"]["q"].get<double>() == doctest::Approx(0.75));
    }

    const std::filesystem::path json_wrapped = dir.path / "pose_wrapped.json";
    {
        std::ofstream f(json_wrapped);
        f << R"({"joints": {"j1": -0.5}})";
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"set-pose", urdf_path.string(), "--yaml", json_wrapped.string(), "--dry-run"},
                  out, err) == 0);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        CHECK(resp["result"]["effective"]["j1"].get<double>() == doctest::Approx(-0.5));
    }

    // 2. Malformed YAML value ("1.6rad") and duplicate YAML keys fail loudly with line numbers
    //    and include output_written: false.
    const std::filesystem::path bad_val_yaml = dir.path / "bad_val.yaml";
    {
        std::ofstream f(bad_val_yaml);
        f << "j1: 1.6rad\n";
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"get-pose", urdf_path.string(), "--pose", bad_val_yaml.string()},
                               out, err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == false);
        CHECK(resp["error"]["code"] == "pose_failed");
        CHECK(resp["output_written"] == false);
        const std::string msg = resp["error"]["message"].get<std::string>();
        CHECK(msg.find("line 1") != std::string::npos);
        CHECK(msg.find("1.6rad") != std::string::npos);
    }

    const std::filesystem::path dup_key_yaml = dir.path / "dup.yaml";
    {
        std::ofstream f(dup_key_yaml);
        f << "j1: 0.2\nj1: 0.4\n";
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"get-pose", urdf_path.string(), "--pose", dup_key_yaml.string()},
                               out, err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == false);
        CHECK(resp["error"]["code"] == "pose_failed");
        CHECK(resp["output_written"] == false);
        CHECK(resp["error"]["message"].get<std::string>().find("duplicate") != std::string::npos);
    }

    // 3. Early load_failed error also includes output_written: false.
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"tree", (dir.path / "missing.urdf").string()}, out, err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == false);
        CHECK(resp["error"]["code"] == "load_failed");
        CHECK(resp["output_written"] == false);
    }

    // 3b. Invalid UTF-8, NUL bytes, malformed YAML escapes/comments/colons, and forbidden JSON
    //     whitespace are rejected cleanly without throwing unhandled JSON serialization errors.
    const std::vector<std::pair<std::string, std::string>> bad_poses = {
        {"bad_utf8.yaml", std::string("j1\xFF: 0.2\n")},
        {"nul_comment.yaml", std::string("j1: 0.2 # ok") + '\0' + "\n"},
        {"bad_escape.yaml", "\"j\\1\": 0.2\n"},
        {"bad_unicode_esc.yaml", "\"\\u006a1\": 0.2\n"},
        {"hash_suffix.yaml", "j1: 1.6#rad\n"},
        {"extra_colon.yaml", "j1: bad: 0.9\n"},
        {"vtab_val.yaml", "j1: \v0.4\n"},
        {"ff_val.yaml", "j1: 0.4\f\n"},
        {"vtab_json.json", "\v{\"j1\": 0.2}"},
    };
    for (const auto& [fname, content] : bad_poses) {
        const std::filesystem::path p = dir.path / fname;
        {
            std::ofstream f(p, std::ios::binary);
            f.write(content.data(), static_cast<std::streamsize>(content.size()));
        }
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"get-pose", urdf_path.string(), "--pose", p.string()}, out, err) ==
              1);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == false);
        CHECK(resp["error"]["code"] == "pose_failed");
        CHECK(resp["output_written"] == false);
    }

    // 3c. Scientific notation YAML and mixing --args with --set under --strict (must merge, never
    //     silently drop invalid joints from --args).
    {
        const std::filesystem::path sci_yaml = dir.path / "sci.yaml";
        {
            std::ofstream f(sci_yaml, std::ios::binary);
            f << "'j1': -1.5e-2 # valid inline comment\n";
        }
        std::ostringstream out, err;
        CHECK(cli::runHeadless(
                  {"get-joint", urdf_path.string(), "--joint", "j1", "--pose", sci_yaml.string()},
                  out, err) == 0);
        const json resp = json::parse(out.str());
        CHECK(resp["result"]["q"].get<double>() == doctest::Approx(-0.015));
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"set-pose", urdf_path.string(), "--strict", "--args",
                                R"({"joints":{"bogus":1.0}})", "--set", "j1=0.5", "--dry-run"},
                               out, err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == false);
        CHECK(resp["error"]["code"] == "not_found");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"set-pose", urdf_path.string(), "--args",
                                R"({"joints":{"j1":1.0}})", "--set", "j1=0.5", "--dry-run"},
                               out, err) == 2);
    }
    // Repeated --args merge joints (preserving bogus keys under --strict) and reject conflicting
    // --strict vs strict:false overrides.
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"set-pose", urdf_path.string(), "--strict", "--args",
                                R"({"joints":{"bogus":1.0}})", "--args", R"({"joints":{"j1":0.5}})",
                                "--dry-run"},
                               out, err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == false);
        CHECK(resp["error"]["code"] == "not_found");
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"set-pose", urdf_path.string(), "--strict", "--args",
                                R"({"strict":false,"joints":{"j1":0.5}})", "--dry-run"},
                               out, err) == 2);
    }

    // 4. live list --pid filters instances and rejects invalid operands / unknown flags.
    {
        ShortRuntimeDir rt("cli_ll");
        EnvGuard rt_env("URDF_EDITOR_RUNTIME_DIR", rt.path.string());
        ipc::BridgeServer server;
        std::string srv_err;
        REQUIRE(server.start(srv_err));
        server.updateMetadata(urdf_path.string(), "", "pose_bot");

        const int64_t own_pid = server.pid();
        {
            std::ostringstream out, err;
            CHECK(cli::runHeadless({"live", "list", "--pid", std::to_string(own_pid)}, out, err) ==
                  0);
            const json resp = json::parse(out.str());
            CHECK(resp["ok"] == true);
            REQUIRE(resp["instances"].size() == 1);
            CHECK(resp["instances"][0]["pid"] == own_pid);
        }
        {
            std::ostringstream out, err;
            CHECK(cli::runHeadless({"live", "list", "--pid", std::to_string(own_pid + 99999)}, out,
                                   err) == 0);
            const json resp = json::parse(out.str());
            CHECK(resp["ok"] == true);
            CHECK(resp["instances"].empty());
        }
        {
            std::ostringstream out, err;
            CHECK(cli::runHeadless({"live", "list", "--pid", "not_a_pid"}, out, err) == 2);
        }
        {
            std::ostringstream out, err;
            CHECK(cli::runHeadless({"live", "list", "--bogus"}, out, err) == 2);
        }
        server.stop();
    }
}

TEST_CASE("cli: mixed/empty JSON poses, written_paths, multi-target get-transform, and flags") {
    TempDir dir("cli_v3_polish");
    const std::filesystem::path urdf_path = dir.path / "bot.urdf";
    {
        std::ofstream f(urdf_path);
        f << R"(
            <robot name="v3_bot">
                <link name="base_link">
                    <visual><geometry><box size="0.3 0.3 0.2"/></geometry></visual>
                    <collision><geometry><box size="0.3 0.3 0.2"/></geometry></collision>
                </link>
                <link name="arm">
                    <visual><geometry><cylinder radius="0.04" length="0.3"/></geometry></visual>
                    <collision><geometry><cylinder radius="0.04" length="0.3"/></geometry></collision>
                </link>
                <link name="tip">
                    <visual><geometry><sphere radius="0.04"/></geometry></visual>
                </link>
                <joint name="j1" type="revolute">
                    <parent link="base_link"/>
                    <child link="arm"/>
                    <origin xyz="0 0 0.2" rpy="0 0 0"/>
                    <axis xyz="0 1 0"/>
                    <limit lower="-1.5" upper="1.5" effort="10" velocity="2"/>
                </joint>
                <joint name="j2" type="fixed">
                    <parent link="arm"/>
                    <child link="tip"/>
                    <origin xyz="0 0 0.3" rpy="0 0 0"/>
                </joint>
            </robot>
        )";
    }

    // 1. Mixed JSON pose ({"joints":{...}, "j1": 0.1}) yields an explicit mixed-wrapper diagnostic.
    const std::filesystem::path mixed_pose = dir.path / "mixed.json";
    {
        std::ofstream f(mixed_pose);
        f << R"({"joints":{"j1":0.0},"j1":0.1})";
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"get-pose", urdf_path.string(), "--pose", mixed_pose.string()}, out,
                               err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == false);
        CHECK(resp["error"]["code"] == "pose_failed");
        CHECK(resp["output_written"] == false);
        CHECK(resp["written_paths"].is_array());
        CHECK(resp["written_paths"].empty());
        CHECK(resp["error"]["message"].get<std::string>().find("cannot mix") != std::string::npos);
    }

    // 2. Empty JSON pose ({"joints":{}}) yields pose_failed with output_written=false.
    const std::filesystem::path empty_pose = dir.path / "empty.json";
    {
        std::ofstream f(empty_pose);
        f << R"({"joints":{}})";
    }
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"get-pose", urdf_path.string(), "--pose", empty_pose.string()}, out,
                               err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == false);
        CHECK(resp["error"]["code"] == "pose_failed");
        CHECK(resp["output_written"] == false);
        CHECK(resp["written_paths"].empty());
    }

    // 3. Multi-target get-transform CLI flags (--links, --joints).
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"get-transform", urdf_path.string(), "--links", "base_link,arm",
                                "--joints", "j1"},
                               out, err) == 0);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        CHECK(resp["result"]["links"].contains("base_link"));
        CHECK(resp["result"]["links"].contains("arm"));
        CHECK(resp["result"]["joints"].contains("j1"));
    }

    // 4. self-collision --require-full-coverage fails because link 'tip' lacks collision geometry.
    {
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"self-collision", urdf_path.string(), "--require-full-coverage"},
                               out, err) == 1);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        CHECK(resp["check_passed"] == false);
        CHECK(resp["result"]["coverage"]["total_links"] == 3);
        CHECK(resp["result"]["coverage"]["links_without_collision"] == 1);
        CHECK(resp["result"]["coverage"]["eligible_pairs"] == 1);
        CHECK(resp["result"]["coverage"]["full_coverage"] == false);
    }

    // 5. Headless batch --group-undo writes URDF and populates written_paths.
    {
        const std::filesystem::path out_urdf = dir.path / "out.urdf";
        const std::filesystem::path batch_file = dir.path / "batch.json";
        {
            std::ofstream f(batch_file);
            f << R"([{"cmd":"rename-robot","args":{"name":"renamed_v3"}}])";
        }
        std::ostringstream out, err;
        CHECK(cli::runHeadless({"batch", urdf_path.string(), "--file", batch_file.string(),
                                "--group-undo", "-o", out_urdf.string()},
                               out, err) == 0);
        const json resp = json::parse(out.str());
        CHECK(resp["ok"] == true);
        CHECK(resp["output_written"] == true);
        REQUIRE(resp["written_paths"].size() == 1U);
        CHECK(resp["written_paths"][0] == out_urdf.string());
        CHECK(resp["result"]["undo_steps"] == 1);
    }
}
