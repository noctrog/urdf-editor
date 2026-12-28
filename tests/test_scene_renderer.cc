#include <agent_protocol.h>
#include <doctest/doctest.h>
#include <raylib.h>
#include <raymath.h>
#include <robot.h>
#include <robot_ops_api.h>
#include <scene_renderer.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <nlohmann/json.hpp>
#include <string>
#include <utility>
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
    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;
};

struct ScopedImage {
    Image img{};
    explicit ScopedImage(Image loaded = {}) : img(loaded) {}
    ~ScopedImage() {
        if (img.data != nullptr) UnloadImage(img);
    }
    ScopedImage(const ScopedImage&) = delete;
    ScopedImage& operator=(const ScopedImage&) = delete;
};

urdf::RobotPtr buildRobotChecked(const std::string& xml) {
    auto res = urdf::buildRobotFromString(xml);
    REQUIRE(res.ok());
    REQUIRE(res.value.has_value());
    urdf::RobotPtr robot = *res.value;
    robot->forwardKinematics();
    return robot;
}

// Multi-link robot exercising visuals (opaque + translucent), collisions (including a
// self-colliding non-adjacent pair), valid inertials, zero-mass inertial, invalid inertia
// tensor, and a link without inertial data.
urdf::RobotPtr makeRichRobot() {
    return buildRobotChecked(R"(
        <robot name="rich_bot">
            <material name="solid_blue"><color rgba="0.15 0.45 0.85 1.0"/></material>
            <material name="half_red"><color rgba="1.0 0.1 0.1 0.5"/></material>
            <link name="base_link">
                <inertial>
                    <origin xyz="0 0 0.05" rpy="0 0 0"/>
                    <mass value="2.0"/>
                    <inertia ixx="0.05" ixy="0" ixz="0" iyy="0.08" iyz="0" izz="0.10"/>
                </inertial>
                <visual>
                    <geometry><box size="0.6 0.4 0.2"/></geometry>
                    <material name="solid_blue"/>
                </visual>
                <collision>
                    <geometry><box size="0.6 0.4 0.2"/></geometry>
                </collision>
            </link>
            <link name="arm_link">
                <inertial>
                    <origin xyz="0 0 0.2" rpy="0 0 0"/>
                    <mass value="1.0"/>
                    <inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.005"/>
                </inertial>
                <visual>
                    <origin xyz="0 0 0.25"/>
                    <geometry><box size="0.2 0.2 0.5"/></geometry>
                    <material name="half_red"/>
                </visual>
                <collision>
                    <origin xyz="0 0 0.25"/>
                    <geometry><box size="0.2 0.2 0.5"/></geometry>
                </collision>
            </link>
            <link name="zero_mass_link">
                <inertial>
                    <mass value="0.0"/>
                    <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
                </inertial>
                <visual>
                    <geometry><sphere radius="0.08"/></geometry>
                </visual>
            </link>
            <link name="bad_inertia_link">
                <inertial>
                    <mass value="1.0"/>
                    <inertia ixx="10.0" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/>
                </inertial>
                <visual>
                    <geometry><cylinder radius="0.05" length="0.2"/></geometry>
                </visual>
            </link>
            <link name="no_inertial_link">
                <visual>
                    <geometry><box size="0.1 0.1 0.1"/></geometry>
                </visual>
            </link>
            <link name="collider_a">
                <collision>
                    <geometry><box size="0.25 0.25 0.25"/></geometry>
                </collision>
            </link>
            <link name="collider_b">
                <collision>
                    <geometry><box size="0.25 0.25 0.25"/></geometry>
                </collision>
            </link>
            <joint name="j_arm" type="fixed">
                <parent link="base_link"/><child link="arm_link"/>
                <origin xyz="0 0 0.1"/>
            </joint>
            <joint name="j_zero" type="fixed">
                <parent link="base_link"/><child link="zero_mass_link"/>
                <origin xyz="0.35 0 0.15"/>
            </joint>
            <joint name="j_bad" type="fixed">
                <parent link="base_link"/><child link="bad_inertia_link"/>
                <origin xyz="-0.35 0 0.15"/>
            </joint>
            <joint name="j_no_in" type="fixed">
                <parent link="arm_link"/><child link="no_inertial_link"/>
                <origin xyz="0 0.2 0.2"/>
            </joint>
            <joint name="j_col_a" type="fixed">
                <parent link="base_link"/><child link="collider_a"/>
                <origin xyz="0.45 0 0.35"/>
            </joint>
            <joint name="j_col_b" type="fixed">
                <parent link="arm_link"/><child link="collider_b"/>
                <origin xyz="0.45 0 0.25"/>
            </joint>
        </robot>
    )");
}

urdf::RobotPtr makeEmptyRobot() {
    return buildRobotChecked(R"(<robot name="empty_bot"><link name="base_link"/></robot>)");
}

urdf::RobotPtr makeHugeRobot() {
    return buildRobotChecked(R"(
        <robot name="huge_bot">
            <link name="base_link">
                <visual><geometry><box size="1200 400 300"/></geometry></visual>
            </link>
        </robot>
    )");
}

bool hasEdge(const std::vector<std::string>& edges, const std::string& name) {
    return std::find(edges.begin(), edges.end(), name) != edges.end();
}

}  // namespace

TEST_CASE("render::parseCameraPreset and cameraPresetDirection cover all presets") {
    struct PresetExpectation {
        const char* name;
        render::CameraPreset preset;
    };
    const PresetExpectation cases[] = {
        {"iso", render::CameraPreset::kIsometric}, {"front", render::CameraPreset::kFront},
        {"back", render::CameraPreset::kBack},     {"left", render::CameraPreset::kLeft},
        {"right", render::CameraPreset::kRight},   {"top", render::CameraPreset::kTop},
        {"bottom", render::CameraPreset::kBottom},
    };

    for (const auto& tc : cases) {
        const auto parsed = render::parseCameraPreset(tc.name);
        REQUIRE(parsed.has_value());
        CHECK(*parsed == tc.preset);
        const Vector3 dir = render::cameraPresetDirection(*parsed);
        CHECK(Vector3Length(dir) == doctest::Approx(1.0).epsilon(1e-5));
    }

    CHECK_FALSE(render::parseCameraPreset("").has_value());
    CHECK_FALSE(render::parseCameraPreset("ISO").has_value());
    CHECK_FALSE(render::parseCameraPreset("diagonal").has_value());

    const Vector3 front = render::cameraPresetDirection(render::CameraPreset::kFront);
    CHECK(front.x == doctest::Approx(1.0));
    const Vector3 back = render::cameraPresetDirection(render::CameraPreset::kBack);
    CHECK(back.x == doctest::Approx(-1.0));
    const Vector3 right = render::cameraPresetDirection(render::CameraPreset::kRight);
    CHECK(right.y == doctest::Approx(-1.0));
    const Vector3 left = render::cameraPresetDirection(render::CameraPreset::kLeft);
    CHECK(left.y == doctest::Approx(1.0));
    const Vector3 top = render::cameraPresetDirection(render::CameraPreset::kTop);
    CHECK(top.z > 0.999F);
    CHECK(top.y < 0.0F);
    const Vector3 bottom = render::cameraPresetDirection(render::CameraPreset::kBottom);
    CHECK(bottom.z < -0.999F);
    CHECK(bottom.y < 0.0F);
}

TEST_CASE("render::expandRenderOutputPaths handles single, template, and invalid views") {
    {
        agent::RenderSceneArgs args;
        args.output = "/tmp/single.png";
        CHECK(render::expandRenderOutputPaths(args) == std::vector<std::string>{"/tmp/single.png"});
    }
    {
        agent::RenderSceneArgs args;
        args.output = "/tmp/sheet.png";
        args.views = std::vector<std::string>{"front", "left"};
        CHECK(render::expandRenderOutputPaths(args) == std::vector<std::string>{"/tmp/sheet.png"});
    }
    {
        agent::RenderSceneArgs args;
        args.output = "/tmp/{view}/shot_{view}.png";
        args.views = std::vector<std::string>{"front", "left", "top"};
        CHECK(render::expandRenderOutputPaths(args) ==
              std::vector<std::string>{"/tmp/front/shot_front.png", "/tmp/left/shot_left.png",
                                       "/tmp/top/shot_top.png"});
    }
    {
        agent::RenderSceneArgs args;
        args.output = "/tmp/shot_{view}.png";
        args.views = std::vector<std::string>{"front", "bogus_preset"};
        CHECK(render::expandRenderOutputPaths(args).empty());
    }
}

TEST_CASE("render::prepareRenderRequest rejects all invalid arguments and destinations") {
    TempDir dir("urdf_render_val");
    auto robot = makeRichRobot();
    const std::string valid_out = (dir.path / "out.png").string();

    auto expectErr = [&](const urdf::RobotPtr& r, const agent::RenderSceneArgs& args,
                         const std::string& expected_code, const std::string& expected_field = "") {
        render::PreparedRender prep;
        auto err = render::prepareRenderRequest(r, args, prep);
        REQUIRE(err.has_value());
        CHECK_FALSE(err->ok);
        CHECK(err->error_code == expected_code);
        if (!expected_field.empty()) {
            CHECK(err->error_field == expected_field);
        }
    };

    {
        agent::RenderSceneArgs args;
        args.output = valid_out;
        expectErr(nullptr, args, "no_robot");
    }

    for (const auto& [w, h] : std::vector<std::pair<int, int>>{
             {agent::kMinRenderDim - 1, 256},
             {256, agent::kMinRenderDim - 1},
             {agent::kMaxRenderDim + 1, 256},
             {256, agent::kMaxRenderDim + 1},
         }) {
        agent::RenderSceneArgs args;
        args.output = valid_out;
        args.width = w;
        args.height = h;
        expectErr(robot, args, "invalid_argument");
    }

    for (float bad_margin : {-0.01F, 0.45F, std::numeric_limits<float>::quiet_NaN()}) {
        agent::RenderSceneArgs args;
        args.output = valid_out;
        args.margin = bad_margin;
        expectErr(robot, args, "invalid_argument", "margin");
    }

    for (float bad_oh : {0.0F, -2.0F, std::numeric_limits<float>::infinity()}) {
        agent::RenderSceneArgs args;
        args.output = valid_out;
        args.projection = "ortho";
        args.ortho_height = bad_oh;
        expectErr(robot, args, "invalid_argument", "ortho_height");
    }
    {
        agent::RenderSceneArgs args;
        args.output = valid_out;
        args.projection = "persp";
        args.ortho_height = 2.0F;
        expectErr(robot, args, "invalid_argument", "ortho_height");
    }

    for (float bad_fov : {1.0F, 170.0F, -10.0F, std::numeric_limits<float>::quiet_NaN()}) {
        agent::RenderSceneArgs args;
        args.output = valid_out;
        args.projection = "persp";
        args.fov_deg = bad_fov;
        expectErr(robot, args, "invalid_argument", "fov_deg");
    }
    {
        agent::RenderSceneArgs args;
        args.output = valid_out;
        args.projection = "ortho";
        args.fov_deg = 45.0F;
        expectErr(robot, args, "invalid_argument", "fov_deg");
    }

    {
        agent::RenderSceneArgs args;
        args.output = valid_out;
        args.views = std::vector<std::string>{};
        expectErr(robot, args, "invalid_argument", "views");
    }
    {
        agent::RenderSceneArgs args;
        args.output = valid_out;
        args.views = std::vector<std::string>{"iso"};
        args.eye = Vector3{2.0F, 0.0F, 0.0F};
        expectErr(robot, args, "invalid_argument", "views");
    }
    {
        agent::RenderSceneArgs args;
        args.output = valid_out;
        args.views = std::vector<std::string>{"iso"};
        args.target = Vector3{0.0F, 0.0F, 0.0F};
        args.eye = Vector3{2.0F, 0.0F, 0.0F};
        expectErr(robot, args, "invalid_argument", "views");
    }
    {
        agent::RenderSceneArgs args;
        args.output = valid_out;
        args.views = std::vector<std::string>{"iso"};
        args.explicit_view = true;
        expectErr(robot, args, "invalid_argument", "views");
    }
    {
        agent::RenderSceneArgs args;
        args.output = valid_out;
        args.views = std::vector<std::string>{"iso", "not_a_view"};
        expectErr(robot, args, "invalid_argument", "views");
    }
    {
        agent::RenderSceneArgs args;
        args.output = valid_out;
        args.views = std::vector<std::string>{"front", "front"};
        expectErr(robot, args, "invalid_argument", "views");
    }
    {
        agent::RenderSceneArgs args;
        args.output = valid_out;
        args.views = std::vector<std::string>{"iso", "front", "right", "back"};
        args.width = 2500;
        args.height = 2500;
        args.explicit_size = true;
        expectErr(robot, args, "invalid_argument", "width");
    }

    {
        agent::RenderSceneArgs args;
        args.output = (dir.path / "out.jpg").string();
        expectErr(robot, args, "invalid_argument", "output");
    }
    {
        const std::filesystem::path existing = dir.path / "exists.png";
        {
            std::ofstream f(existing);
            f << "existing";
        }
        agent::RenderSceneArgs args;
        args.output = existing.string();
        args.overwrite = false;
        expectErr(robot, args, "file_exists", "output");

        args.overwrite = true;
        render::PreparedRender prep;
        CHECK_FALSE(render::prepareRenderRequest(robot, args, prep).has_value());
    }

    {
        agent::RenderSceneArgs args;
        args.output = valid_out;
        args.focus_link = "no_such_link";
        expectErr(robot, args, "not_found", "focus");
    }

    {
        agent::RenderSceneArgs args;
        args.output = valid_out;
        args.eye = Vector3{1.0F, 2.0F, 3.0F};
        args.target = Vector3{1.0F, 2.0F, 3.0F};
        expectErr(robot, args, "invalid_argument");
    }
    {
        agent::RenderSceneArgs args;
        args.output = valid_out;
        args.eye = Vector3{0.0F, 0.0F, 5.0F};
        args.target = Vector3{0.0F, 0.0F, 0.0F};
        expectErr(robot, args, "invalid_argument", "eye");
    }

    {
        agent::RenderSceneArgs args;
        args.output = valid_out;
        args.view = "sideways";
        expectErr(robot, args, "invalid_argument", "view");
    }
    {
        agent::RenderSceneArgs args;
        args.output = valid_out;
        args.overlays = std::vector<std::string>{"visuals", "not_an_overlay"};
        expectErr(robot, args, "invalid_argument", "overlays");
    }
}

TEST_CASE(
    "render::prepareRenderRequest framing, clip planes, grid layouts, custom eye, and overlays") {
    TempDir dir("urdf_render_prep");
    const std::string out_png = (dir.path / "shot.png").string();

    {
        auto empty_robot = makeEmptyRobot();
        for (const char* proj : {"persp", "ortho"}) {
            agent::RenderSceneArgs args;
            args.output = out_png;
            args.projection = proj;
            render::PreparedRender prep;
            REQUIRE_FALSE(render::prepareRenderRequest(empty_robot, args, prep).has_value());
            REQUIRE(prep.views.size() == 1);
            CHECK_FALSE(prep.views[0].framing.valid);
            CHECK_FALSE(prep.views[0].framing.clipped);
        }
    }

    {
        auto huge_robot = makeHugeRobot();
        agent::RenderSceneArgs args;
        args.output = out_png;
        args.projection = "persp";
        args.view = "iso";
        render::PreparedRender prep;
        REQUIRE_FALSE(render::prepareRenderRequest(huge_robot, args, prep).has_value());
        REQUIRE(prep.views.size() == 1);
        CHECK(prep.views[0].far_clip > 1000.0);
        CHECK(prep.views[0].near_clip >= 0.01);
        CHECK_FALSE(prep.views[0].framing.clipped);
    }

    auto robot = makeRichRobot();

    {
        agent::RenderSceneArgs args;
        args.output = out_png;
        args.eye = Vector3{0.0F, 0.0F, 0.0F};
        args.target = Vector3{1.0F, 0.0F, 0.0F};
        render::PreparedRender prep;
        REQUIRE_FALSE(render::prepareRenderRequest(robot, args, prep).has_value());
        REQUIRE(prep.views.size() == 1);
        CHECK(prep.views[0].framing.valid);
        CHECK(prep.views[0].framing.clipped);
        CHECK(hasEdge(prep.views[0].framing.clipped_edges, "near"));
    }

    {
        agent::RenderSceneArgs args;
        args.output = out_png;
        args.projection = "ortho";
        args.ortho_height = 0.05F;
        render::PreparedRender prep;
        REQUIRE_FALSE(render::prepareRenderRequest(robot, args, prep).has_value());
        REQUIRE(prep.views.size() == 1);
        CHECK(prep.views[0].framing.clipped);
        CHECK(hasEdge(prep.views[0].framing.clipped_edges, "left"));
        CHECK(hasEdge(prep.views[0].framing.clipped_edges, "right"));
        CHECK(hasEdge(prep.views[0].framing.clipped_edges, "top"));
        CHECK(hasEdge(prep.views[0].framing.clipped_edges, "bottom"));
    }

    {
        agent::RenderSceneArgs args;
        args.output = out_png;
        args.projection = "ortho";
        args.eye = Vector3{3.0F, -3.0F, 2.0F};
        args.target = Vector3{0.0F, 0.0F, 0.2F};
        args.ortho_height = 2.5F;
        render::PreparedRender prep;
        REQUIRE_FALSE(render::prepareRenderRequest(robot, args, prep).has_value());
        REQUIRE(prep.views.size() == 1);
        CHECK(prep.views[0].name == "custom");
        CHECK(prep.views[0].cam.projection == CAMERA_ORTHOGRAPHIC);
        CHECK(prep.views[0].cam.fovy == doctest::Approx(2.5));

        args.ortho_height.reset();
        REQUIRE_FALSE(render::prepareRenderRequest(robot, args, prep).has_value());
        CHECK(prep.views[0].cam.projection == CAMERA_ORTHOGRAPHIC);
        CHECK(prep.views[0].cam.fovy > 0.1F);
        CHECK_FALSE(prep.views[0].framing.clipped);

        args.projection = "persp";
        args.fov_deg = 60.0F;
        REQUIRE_FALSE(render::prepareRenderRequest(robot, args, prep).has_value());
        CHECK(prep.views[0].cam.projection == CAMERA_PERSPECTIVE);
        CHECK(prep.views[0].cam.fovy == doctest::Approx(60.0));
    }

    {
        agent::RenderSceneArgs full_args;
        full_args.output = out_png;
        render::PreparedRender full_prep;
        REQUIRE_FALSE(render::prepareRenderRequest(robot, full_args, full_prep).has_value());

        agent::RenderSceneArgs focus_args;
        focus_args.output = out_png;
        focus_args.focus_link = "arm_link";
        render::PreparedRender focus_prep;
        REQUIRE_FALSE(render::prepareRenderRequest(robot, focus_args, focus_prep).has_value());
        CHECK(focus_prep.views[0].cam.target.z > full_prep.views[0].cam.target.z);
    }

    // Analytical cylinder framing: unit-radius cylinder rotated 11.25 deg about Z has diameter 2m.
    {
        auto cyl_robot = buildRobotChecked(R"(
            <robot name="cyl_bot">
                <link name="base_link">
                    <visual>
                        <origin xyz="0 0 0" rpy="0 0 0.19634954"/>
                        <geometry><cylinder radius="1.0" length="1.0"/></geometry>
                    </visual>
                </link>
            </robot>
        )");
        agent::RenderSceneArgs args;
        args.output = out_png;
        args.view = "front";
        args.projection = "ortho";
        args.width = 128;
        args.height = 128;
        args.explicit_size = true;
        args.ortho_height = 1.98F;
        render::PreparedRender prep;
        REQUIRE_FALSE(render::prepareRenderRequest(cyl_robot, args, prep).has_value());
        CHECK(prep.views[0].framing.clipped);
        CHECK(hasEdge(prep.views[0].framing.clipped_edges, "left"));
        CHECK(hasEdge(prep.views[0].framing.clipped_edges, "right"));

        args.ortho_height = 2.02F;
        REQUIRE_FALSE(render::prepareRenderRequest(cyl_robot, args, prep).has_value());
        CHECK_FALSE(prep.views[0].framing.clipped);
    }

    // Tight rotated-sphere framing: auto-framed span must match (1 - 2*margin) = 0.84, proving no
    // sqrt(2) corner inflation; camera inside sphere sets clipped=true with
    // has_screen_bounds=false.
    {
        auto sph_robot = buildRobotChecked(R"(
            <robot name="sph_tight_bot">
                <link name="base_link">
                    <visual>
                        <origin xyz="0 0 0" rpy="0.785398 0.785398 0.785398"/>
                        <geometry><sphere radius="0.5"/></geometry>
                    </visual>
                </link>
            </robot>
        )");
        agent::RenderSceneArgs args;
        args.output = out_png;
        args.view = "iso";
        args.projection = "ortho";
        args.margin = 0.08F;
        args.width = 128;
        args.height = 128;
        args.explicit_size = true;
        render::PreparedRender prep;
        REQUIRE_FALSE(render::prepareRenderRequest(sph_robot, args, prep).has_value());
        CHECK(prep.views[0].framing.has_screen_bounds);
        CHECK_FALSE(prep.views[0].framing.clipped);
        CHECK((prep.views[0].framing.u_max - prep.views[0].framing.u_min) ==
              doctest::Approx(0.84F).epsilon(1e-2));
        CHECK((prep.views[0].framing.v_max - prep.views[0].framing.v_min) ==
              doctest::Approx(0.84F).epsilon(1e-2));

        // Camera at sphere center: clipped on near plane without misleading [0, 0] screen bounds.
        agent::RenderSceneArgs inside;
        inside.output = out_png;
        inside.projection = "persp";
        inside.eye = Vector3{0.0F, 0.0F, 0.0F};
        inside.target = Vector3{1.0F, 0.0F, 0.0F};
        inside.margin = 0.2F;
        REQUIRE_FALSE(render::prepareRenderRequest(sph_robot, inside, prep).has_value());
        CHECK(prep.views[0].framing.valid);
        CHECK_FALSE(prep.views[0].framing.has_screen_bounds);
        CHECK(prep.views[0].framing.clipped);
        CHECK(hasEdge(prep.views[0].framing.clipped_edges, "near"));
        REQUIRE_FALSE(prep.warnings.empty());
        CHECK(prep.warnings[0].find("margin") != std::string::npos);
    }

    // Self-collision overlay includes highlighted collision geometry in framing, while a hidden
    // missing collision mesh does not trigger visuals-only skipped-geometry warnings.
    {
        auto sc_robot = buildRobotChecked(R"(
            <robot name="sc_frame_bot">
                <link name="base_link">
                    <visual><geometry><box size="0.2 0.2 0.2"/></geometry></visual>
                    <collision><origin xyz="0 0 2.0"/><geometry><box size="0.4 0.4 0.4"/></geometry></collision>
                </link>
                <link name="mid"/>
                <link name="tip">
                    <visual><geometry><box size="0.2 0.2 0.2"/></geometry></visual>
                    <collision><origin xyz="0 0 2.0"/><geometry><box size="0.4 0.4 0.4"/></geometry></collision>
                </link>
                <joint name="j1" type="fixed"><parent link="base_link"/><child link="mid"/></joint>
                <joint name="j2" type="fixed"><parent link="mid"/><child link="tip"/></joint>
            </robot>
        )");
        agent::RenderSceneArgs vis_only;
        vis_only.output = out_png;
        vis_only.projection = "ortho";
        vis_only.overlays = std::vector<std::string>{"visuals"};
        render::PreparedRender p_vis;
        REQUIRE_FALSE(render::prepareRenderRequest(sc_robot, vis_only, p_vis).has_value());

        agent::RenderSceneArgs with_sc = vis_only;
        with_sc.overlays = std::vector<std::string>{"visuals", "self-collisions"};
        render::PreparedRender p_sc;
        REQUIRE_FALSE(render::prepareRenderRequest(sc_robot, with_sc, p_sc).has_value());
        CHECK(p_sc.views[0].cam.target.z > p_vis.views[0].cam.target.z + 0.5F);
        CHECK_FALSE(p_sc.views[0].framing.clipped);
    }
    {
        auto hidden_col_miss = buildRobotChecked(R"(
            <robot name="hidden_col_miss">
                <link name="base_link">
                    <visual><geometry><box size="0.4 0.4 0.4"/></geometry></visual>
                    <collision><geometry><mesh filename="/nonexistent_v2_qa/hidden.stl"/></geometry></collision>
                </link>
            </robot>
        )");
        agent::RenderSceneArgs args;
        args.output = out_png;
        args.overlays = std::vector<std::string>{"visuals"};
        render::PreparedRender prep;
        REQUIRE_FALSE(render::prepareRenderRequest(hidden_col_miss, args, prep).has_value());
        CHECK(prep.skipped_bounds_geometries == 0);
        CHECK(prep.warnings.empty());
    }
    // Overflowing aggregate bounds (-2e38 to +2e38) must be rejected cleanly before GPU render.
    {
        auto huge_bot = buildRobotChecked(R"(
            <robot name="huge_bot">
                <link name="base_link">
                    <visual><origin xyz="-2e38 0 0"/><geometry><sphere radius="1.0"/></geometry></visual>
                    <visual><origin xyz="2e38 0 0"/><geometry><sphere radius="1.0"/></geometry></visual>
                </link>
            </robot>
        )");
        agent::RenderSceneArgs args;
        args.output = out_png;
        render::PreparedRender prep;
        const auto err = render::prepareRenderRequest(huge_bot, args, prep);
        REQUIRE(err.has_value());
        CHECK(err->error_code == "invalid_argument");
    }

    {
        const std::vector<std::string> all_seven = {"iso",   "front", "back",  "left",
                                                    "right", "top",   "bottom"};
        struct GridCase {
            size_t count;
            int cols;
            int rows;
        };
        for (const GridCase& gc :
             std::vector<GridCase>{{2, 2, 1}, {3, 3, 1}, {4, 2, 2}, {5, 3, 2}, {7, 4, 2}}) {
            agent::RenderSceneArgs args;
            args.output = out_png;
            args.views = std::vector<std::string>(
                all_seven.begin(), all_seven.begin() + static_cast<std::ptrdiff_t>(gc.count));
            render::PreparedRender prep;
            REQUIRE_FALSE(render::prepareRenderRequest(robot, args, prep).has_value());
            CHECK(prep.mode == render::RenderMode::kContactSheet);
            CHECK(prep.grid_cols == gc.cols);
            CHECK(prep.grid_rows == gc.rows);
            CHECK(prep.views.size() == gc.count);
        }
    }

    {
        agent::RenderSceneArgs args;
        args.output = out_png;
        args.overlays = std::vector<std::string>{"visuals",   "collisions", "frames",
                                                 "inertials", "grid",       "self-collisions"};
        render::PreparedRender prep;
        REQUIRE_FALSE(render::prepareRenderRequest(robot, args, prep).has_value());
        CHECK(prep.opts.show_visuals);
        CHECK(prep.opts.show_collisions);
        CHECK(prep.opts.show_link_frames);
        CHECK(prep.opts.show_inertials);
        CHECK(prep.opts.show_grid);
        CHECK(prep.highlight_self_collisions);
        CHECK(prep.colliding_links.size() >= 2);
    }
}

TEST_CASE(
    "render: headless GL covers overlays, transparency, SSAA, contact sheet, and "
    "executeRenderCommand") {
    TempDir dir("urdf_render_gl");

    // Declare session before robot so robot GPU resources unload before CloseWindow().
    render::HeadlessRenderSession session;
    urdf::RobotPtr robot = makeRichRobot();

    Shader synced_shader{};
    {
        agent::RenderSceneArgs args;
        args.output = (dir.path / "all_overlays.png").string();
        args.view = "iso";
        args.width = 160;
        args.height = 120;
        args.explicit_size = true;
        args.supersample = true;
        args.background = Color{240, 240, 240, 255};
        args.overlays = std::vector<std::string>{"visuals",   "collisions", "frames",
                                                 "inertials", "grid",       "self-collisions"};
        const agent::HookResult hr = session.render(robot, args, &synced_shader);
        if (!hr.ok && hr.error_code == "gl_unavailable") {
            const char* req_gl = std::getenv("URDF_EDITOR_REQUIRE_GL");
            if (req_gl != nullptr && req_gl[0] != '\0' && std::string(req_gl) != "0") {
                FAIL("OpenGL required (URDF_EDITOR_REQUIRE_GL=1): " << hr.error_message);
            }
            MESSAGE("Skipping headless GL render assertions: " << hr.error_message);
            return;
        }
        REQUIRE(hr.ok);
        CHECK(hr.wrote_files);
        CHECK(synced_shader.id != 0);
        const json meta = json::parse(hr.result_json);
        CHECK(meta["supersample"] == 2);
        CHECK(meta["width"] == 160);
        CHECK(meta["height"] == 120);

        ScopedImage loaded(LoadImage(args.output.c_str()));
        REQUIRE(loaded.img.data != nullptr);
        CHECK(loaded.img.width == 160);
        CHECK(loaded.img.height == 120);
        const Color corner = GetImageColor(loaded.img, 0, 0);
        CHECK(corner.a == 255);
    }

    {
        agent::RenderSceneArgs args;
        args.output = (dir.path / "transparent_1x.png").string();
        args.view = "front";
        args.width = 128;
        args.height = 128;
        args.explicit_size = true;
        args.supersample = false;
        args.background = Color{0, 0, 0, 0};
        args.overlays = std::vector<std::string>{"visuals"};
        const agent::HookResult hr = session.render(robot, args);
        REQUIRE(hr.ok);
        const json meta = json::parse(hr.result_json);
        CHECK(meta["supersample"] == 1);

        ScopedImage loaded(LoadImage(args.output.c_str()));
        REQUIRE(loaded.img.data != nullptr);
        CHECK(loaded.img.width == 128);
        CHECK(loaded.img.height == 128);
        const Color corner = GetImageColor(loaded.img, 0, 0);
        CHECK(corner.a == 0);
        CHECK(corner.r == 0);
        CHECK(corner.g == 0);
        CHECK(corner.b == 0);

        bool saw_opaque = false;
        bool saw_translucent = false;
        for (int y = 0; y < loaded.img.height; ++y) {
            for (int x = 0; x < loaded.img.width; ++x) {
                const Color c = GetImageColor(loaded.img, x, y);
                if (c.a == 255) saw_opaque = true;
                if (c.a > 0 && c.a < 255) saw_translucent = true;
            }
        }
        CHECK(saw_opaque);
        CHECK(saw_translucent);
    }

    // Transparent 2x SSAA with mixed alpha exercises all downsampleRgba2x alpha branches.
    {
        agent::RenderSceneArgs args;
        args.output = (dir.path / "transparent_2x.png").string();
        args.view = "front";
        args.width = 128;
        args.height = 128;
        args.explicit_size = true;
        args.supersample = true;
        args.background = Color{0, 0, 0, 0};
        args.overlays = std::vector<std::string>{"visuals"};
        const agent::HookResult hr = session.render(robot, args);
        REQUIRE(hr.ok);
        ScopedImage loaded(LoadImage(args.output.c_str()));
        REQUIRE(loaded.img.data != nullptr);
        CHECK(GetImageColor(loaded.img, 0, 0).a == 0);
    }

    {
        agent::RenderSceneArgs args;
        args.output = (dir.path / "seven_views.png").string();
        args.views =
            std::vector<std::string>{"iso", "front", "back", "left", "right", "top", "bottom"};
        args.projection = "ortho";
        args.width = 96;
        args.height = 72;
        args.explicit_size = true;
        args.supersample = false;
        args.background = Color{0, 0, 0, 0};
        const agent::HookResult hr = session.render(robot, args);
        REQUIRE(hr.ok);
        const json meta = json::parse(hr.result_json);
        CHECK(meta["mode"] == "contact_sheet");
        CHECK(meta["grid"] == json::array({4, 2}));
        CHECK(meta["width"] == 384);
        CHECK(meta["height"] == 144);
        CHECK(meta["views"].size() == 7);

        ScopedImage loaded(LoadImage(args.output.c_str()));
        REQUIRE(loaded.img.data != nullptr);
        CHECK(loaded.img.width == 384);
        CHECK(loaded.img.height == 144);
        // Bottom-right (unused 8th) cell stays transparent.
        CHECK(GetImageColor(loaded.img, 360, 120).a == 0);
    }

    {
        agent::RenderSceneArgs args;
        args.output = (dir.path / "multi_{view}.png").string();
        args.views = std::vector<std::string>{"left", "top", "bottom"};
        args.projection = "persp";
        args.width = 96;
        args.height = 72;
        args.explicit_size = true;
        args.supersample = false;
        const agent::HookResult hr = session.render(robot, args);
        REQUIRE(hr.ok);
        const json meta = json::parse(hr.result_json);
        CHECK(meta["mode"] == "files");
        CHECK(meta["views"].size() == 3);
        CHECK(std::filesystem::is_regular_file(dir.path / "multi_left.png"));
        CHECK(std::filesystem::is_regular_file(dir.path / "multi_top.png"));
        CHECK(std::filesystem::is_regular_file(dir.path / "multi_bottom.png"));
    }
    {
        agent::RenderSceneArgs args;
        args.output = (dir.path / "custom_eye.png").string();
        args.eye = Vector3{2.0F, -1.5F, 1.0F};
        args.target = Vector3{0.0F, 0.0F, 0.2F};
        args.fov_deg = 55.0F;
        args.width = 96;
        args.height = 72;
        args.explicit_size = true;
        args.supersample = false;
        const agent::HookResult hr = session.render(robot, args);
        REQUIRE(hr.ok);
        const json meta = json::parse(hr.result_json);
        CHECK(meta["camera"]["projection"] == "persp");
        CHECK(meta["camera"]["fov_deg"].get<float>() == doctest::Approx(55.0));
        CHECK(std::filesystem::is_regular_file(args.output));
    }

    {
        const std::filesystem::path blocker = dir.path / "right";
        {
            std::ofstream f(blocker);
            f << "not a directory";
        }

        agent::RenderSceneArgs single_bad;
        single_bad.output = (blocker / "fail.png").string();
        single_bad.width = 64;
        single_bad.height = 64;
        single_bad.explicit_size = true;
        single_bad.supersample = false;
        const agent::HookResult hr_single = session.render(robot, single_bad);
        CHECK_FALSE(hr_single.ok);
        CHECK(hr_single.error_code == "render_failed");
        CHECK_FALSE(hr_single.wrote_files);

        agent::RenderSceneArgs sheet_bad;
        sheet_bad.output = (blocker / "sheet_fail.png").string();
        sheet_bad.views = std::vector<std::string>{"front", "left"};
        sheet_bad.width = 64;
        sheet_bad.height = 64;
        sheet_bad.explicit_size = true;
        sheet_bad.supersample = false;
        const agent::HookResult hr_sheet = session.render(robot, sheet_bad);
        CHECK_FALSE(hr_sheet.ok);
        CHECK(hr_sheet.error_code == "render_failed");

        // "right" collides with the regular file blocker above, so "front" publishes and "right"
        // fails mid-batch.
        agent::RenderSceneArgs partial_bad;
        partial_bad.output = (dir.path / "{view}" / "shot.png").string();
        partial_bad.views = std::vector<std::string>{"front", "right"};
        partial_bad.width = 64;
        partial_bad.height = 64;
        partial_bad.explicit_size = true;
        partial_bad.supersample = false;
        const agent::HookResult hr_partial = session.render(robot, partial_bad);
        CHECK_FALSE(hr_partial.ok);
        CHECK(hr_partial.error_code == "render_failed");
        CHECK(hr_partial.wrote_files);
        CHECK(hr_partial.error_message.find("already written") != std::string::npos);
        CHECK(std::filesystem::is_regular_file(dir.path / "front" / "shot.png"));
        CHECK_FALSE(std::filesystem::exists(dir.path / "right" / "shot.png"));
    }

    {
        render::SceneFramebuffer local_fb;
        CHECK_FALSE(local_fb.valid());
        CHECK(local_fb.id() == 0);
        local_fb.recreate(0, 0);
        CHECK_FALSE(local_fb.valid());

        local_fb.ensureSize(80, 60);
        REQUIRE(local_fb.valid());
        CHECK(local_fb.width() == 80);
        CHECK(local_fb.height() == 60);
        const unsigned int first_id = local_fb.id();
        local_fb.ensureSize(80, 60);
        CHECK(local_fb.id() == first_id);

        local_fb.ensureSize(128, 96);
        REQUIRE(local_fb.valid());
        CHECK(local_fb.width() == 128);
        CHECK(local_fb.height() == 96);

        auto base_res = ops::findLinkStrict(*robot, "base_link");
        auto arm_res = ops::findLinkStrict(*robot, "arm_link");
        REQUIRE(base_res.ok);
        REQUIRE(arm_res.ok);

        render::SceneRenderParams params;
        params.camera.position = {2.0F, -2.0F, 1.5F};
        params.camera.target = {0.0F, 0.0F, 0.2F};
        params.camera.up = {0.0F, 0.0F, 1.0F};
        params.camera.fovy = 45.0F;
        params.camera.projection = CAMERA_PERSPECTIVE;
        params.viewport = {0.0F, 0.0F, 128.0F, 96.0F};
        params.show_grid = true;
        params.show_visuals = true;
        params.show_collisions = true;
        params.show_link_frames = true;
        params.show_inertials = true;
        params.selected_link = *base_res.value;
        params.hovered_link = *arm_res.value;

        bool extra_called = false;
        BeginTextureMode(local_fb.target());
        render::renderScene(robot, synced_shader, params, [&]() {
            extra_called = true;
            DrawLine3D({0.0F, 0.0F, 0.0F}, {0.5F, 0.5F, 0.5F}, YELLOW);
        });
        EndTextureMode();
        CHECK(extra_called);

        const Vector3 restore_pos{4.0F, -4.0F, 3.0F};
        agent::RenderSceneArgs direct_args;
        direct_args.output = (dir.path / "direct_exec.png").string();
        direct_args.width = 96;
        direct_args.height = 72;
        direct_args.explicit_size = true;
        direct_args.supersample = false;
        const agent::HookResult hr_direct =
            render::executeRenderCommand(local_fb, robot, synced_shader, direct_args, &restore_pos);
        REQUIRE(hr_direct.ok);
        CHECK(std::filesystem::is_regular_file(direct_args.output));

        agent::RenderSceneArgs bad_direct;
        bad_direct.output = (dir.path / "bad.jpg").string();
        const agent::HookResult hr_bad =
            render::executeRenderCommand(local_fb, robot, synced_shader, bad_direct, &restore_pos);
        CHECK_FALSE(hr_bad.ok);
        CHECK(hr_bad.error_code == "invalid_argument");

        local_fb.reset();
        CHECK_FALSE(local_fb.valid());
        local_fb.reset();
    }

    // V2 QA regressions: tight rotated-sphere framing, ortho camera JSON, missing-mesh & margin
    // warnings.
    {
        auto sph_robot = buildRobotChecked(R"(
            <robot name="rotated_sphere_bot">
                <link name="base_link">
                    <visual>
                        <origin xyz="0 0 0" rpy="0.785398 0.785398 0.785398"/>
                        <geometry><sphere radius="0.25"/></geometry>
                    </visual>
                </link>
            </robot>
        )");
        agent::RenderSceneArgs ortho_args;
        ortho_args.output = (dir.path / "rot_sphere_ortho.png").string();
        ortho_args.view = "iso";
        ortho_args.projection = "ortho";
        ortho_args.margin = 0.08F;
        ortho_args.width = 96;
        ortho_args.height = 96;
        ortho_args.explicit_size = true;
        ortho_args.supersample = false;
        const agent::HookResult hr_ortho = session.render(sph_robot, ortho_args);
        REQUIRE(hr_ortho.ok);
        const json meta = json::parse(hr_ortho.result_json);
        CHECK(meta["framing"]["clipped"] == false);
        CHECK(meta["framing"]["clipped_edges"].empty());
        CHECK(meta["camera"]["projection"] == "ortho");
        CHECK(meta["camera"].contains("ortho_height"));
        CHECK_FALSE(meta["camera"].contains("fovy"));

        // Explicit ortho_height + non-default margin emits a warning and crops when tight.
        agent::RenderSceneArgs tight_args = ortho_args;
        tight_args.output = (dir.path / "rot_sphere_tight.png").string();
        tight_args.ortho_height = 0.2F;
        tight_args.margin = 0.2F;
        const agent::HookResult hr_tight = session.render(sph_robot, tight_args);
        REQUIRE(hr_tight.ok);
        const json tight_meta = json::parse(hr_tight.result_json);
        CHECK(tight_meta["framing"]["clipped"] == true);
        CHECK_FALSE(tight_meta["framing"]["clipped_edges"].empty());
        REQUIRE_FALSE(hr_tight.warnings.empty());
        CHECK(hr_tight.warnings[0].find("margin") != std::string::npos);
        sph_robot.reset();
    }

    {
        auto missing_mesh_robot = buildRobotChecked(R"(
            <robot name="missing_mesh_bot">
                <link name="base_link">
                    <visual>
                        <geometry><mesh filename="/nonexistent_dir_v2_qa/missing_part.stl"/></geometry>
                    </visual>
                </link>
            </robot>
        )");
        agent::RenderSceneArgs miss_args;
        miss_args.output = (dir.path / "missing_mesh.png").string();
        miss_args.width = 64;
        miss_args.height = 64;
        miss_args.explicit_size = true;
        miss_args.supersample = false;
        const agent::HookResult hr_miss = session.render(missing_mesh_robot, miss_args);
        REQUIRE(hr_miss.ok);
        const json miss_meta = json::parse(hr_miss.result_json);
        CHECK(miss_meta["skipped_bounds_geometries"].get<size_t>() == 1);
        REQUIRE_FALSE(hr_miss.warnings.empty());
        CHECK(hr_miss.warnings[0].find("failed to load") != std::string::npos);
        CHECK(hr_miss.warnings[0].find("background/overlays") != std::string::npos);
        missing_mesh_robot.reset();
    }

    // Focus joint, spherical angles, eye+auto_fit, custom contact-sheet views, non-overlapping
    // label bar at 128x128, studio lighting, ground shadow, and fail_on_clipping.
    {
        auto jt_robot = buildRobotChecked(R"(
            <robot name="joint_focus_bot">
                <link name="base_link">
                    <visual><geometry><box size="0.4 0.4 0.2"/></geometry></visual>
                </link>
                <link name="arm_link">
                    <visual>
                        <origin xyz="0 0 0.25" rpy="0 0 0"/>
                        <geometry><cylinder radius="0.06" length="0.5"/></geometry>
                    </visual>
                </link>
                <joint name="elbow" type="revolute">
                    <parent link="base_link"/>
                    <child link="arm_link"/>
                    <origin xyz="0.5 0.2 0.3" rpy="0 0 0"/>
                    <axis xyz="0 1 0"/>
                    <limit lower="-1.5" upper="1.5" effort="10" velocity="2"/>
                </joint>
            </robot>
        )");

        // 1. Focus joint centers camera target at the joint world origin (0.5, 0.2, 0.3).
        agent::RenderSceneArgs fj_args;
        fj_args.output = (dir.path / "focus_joint.png").string();
        fj_args.width = 160;
        fj_args.height = 120;
        fj_args.explicit_size = true;
        fj_args.focus_joint = "elbow";
        fj_args.azimuth_deg = -35.0F;
        fj_args.elevation_deg = 22.0F;
        fj_args.lighting = "studio";
        fj_args.ground_shadow = true;
        fj_args.supersample = false;
        const agent::HookResult hr_fj = session.render(jt_robot, fj_args);
        REQUIRE(hr_fj.ok);
        CHECK(hr_fj.written_paths.size() == 1U);
        const json fj_meta = json::parse(hr_fj.result_json);
        CHECK(fj_meta["camera"]["target"][0].get<double>() == doctest::Approx(0.5));
        CHECK(fj_meta["camera"]["target"][1].get<double>() == doctest::Approx(0.2));
        CHECK(fj_meta["camera"]["target"][2].get<double>() == doctest::Approx(0.3));
        CHECK(fj_meta["framing"]["clipped"] == false);

        // Pixel-level checks: default lighting vs studio lighting vs ground_shadow, and
        // default -> studio+shadow -> default restores identical pixels on the same GL context.
        auto countImageDiff = [](const Image& a, const Image& b) -> int {
            REQUIRE(a.width == b.width);
            REQUIRE(a.height == b.height);
            int diff_pixels = 0;
            for (int y = 0; y < a.height; ++y) {
                for (int x = 0; x < a.width; ++x) {
                    const Color ca = GetImageColor(a, x, y);
                    const Color cb = GetImageColor(b, x, y);
                    if (ca.r != cb.r || ca.g != cb.g || ca.b != cb.b || ca.a != cb.a) {
                        ++diff_pixels;
                    }
                }
            }
            return diff_pixels;
        };
        // Use an identical explicit background for default vs studio lighting so differing pixels
        // strictly verify 3D lighting changes (not background color changes).
        agent::RenderSceneArgs lit_args;
        lit_args.width = 128;
        lit_args.height = 96;
        lit_args.explicit_size = true;
        lit_args.view = "iso";
        lit_args.background = Color{180, 185, 190, 255};
        lit_args.supersample = false;
        lit_args.lighting = "default";
        lit_args.ground_shadow = false;
        lit_args.output = (dir.path / "lit_default_1.png").string();
        REQUIRE(session.render(jt_robot, lit_args).ok);
        lit_args.lighting = "studio";
        lit_args.output = (dir.path / "lit_studio.png").string();
        REQUIRE(session.render(jt_robot, lit_args).ok);
        lit_args.ground_shadow = true;
        lit_args.output = (dir.path / "lit_studio_shadow.png").string();
        REQUIRE(session.render(jt_robot, lit_args).ok);
        lit_args.lighting = "default";
        lit_args.ground_shadow = false;
        lit_args.output = (dir.path / "lit_default_2.png").string();
        REQUIRE(session.render(jt_robot, lit_args).ok);

        ScopedImage img_def1(LoadImage((dir.path / "lit_default_1.png").string().c_str()));
        ScopedImage img_studio(LoadImage((dir.path / "lit_studio.png").string().c_str()));
        ScopedImage img_shadow(LoadImage((dir.path / "lit_studio_shadow.png").string().c_str()));
        ScopedImage img_def2(LoadImage((dir.path / "lit_default_2.png").string().c_str()));
        REQUIRE(img_def1.img.data != nullptr);
        REQUIRE(img_studio.img.data != nullptr);
        REQUIRE(img_shadow.img.data != nullptr);
        REQUIRE(img_def2.img.data != nullptr);
        CHECK(countImageDiff(img_def1.img, img_studio.img) > 50);
        CHECK(countImageDiff(img_studio.img, img_shadow.img) > 20);
        CHECK(countImageDiff(img_def1.img, img_def2.img) == 0);

        // 2. eye + auto_fit preserves exact unit direction vector eye->target and produces
        //    unclipped framing without emitting an ignored-margin warning.
        agent::RenderSceneArgs af_args;
        af_args.output = (dir.path / "auto_fit_eye.png").string();
        af_args.width = 160;
        af_args.height = 120;
        af_args.explicit_size = true;
        af_args.eye = Vector3{1.0F, -1.0F, 0.5F};
        af_args.auto_fit = true;
        af_args.margin = 0.15F;
        af_args.supersample = false;
        const agent::HookResult hr_af = session.render(jt_robot, af_args);
        REQUIRE(hr_af.ok);
        CHECK(hr_af.warnings.empty());
        const json af_meta = json::parse(hr_af.result_json);
        CHECK(af_meta["framing"]["clipped"] == false);
        const Vector3 af_tgt{af_meta["camera"]["target"][0].get<float>(),
                             af_meta["camera"]["target"][1].get<float>(),
                             af_meta["camera"]["target"][2].get<float>()};
        const Vector3 af_eye{af_meta["camera"]["eye"][0].get<float>(),
                             af_meta["camera"]["eye"][1].get<float>(),
                             af_meta["camera"]["eye"][2].get<float>()};
        const Vector3 req_dir = Vector3Normalize(Vector3Subtract(*af_args.eye, af_tgt));
        const Vector3 got_dir = Vector3Normalize(Vector3Subtract(af_eye, af_tgt));
        CHECK(Vector3DotProduct(req_dir, got_dir) > 0.9999F);

        // 3. Small 128x128 contact sheet with custom view reserves non-overlapping label bar,
        //    reports any_clipped + recommended_ortho_height, and honors fail_on_clipping.
        agent::RenderSceneArgs sheet_args;
        sheet_args.output = (dir.path / "custom_sheet.png").string();
        sheet_args.width = 128;
        sheet_args.height = 128;
        sheet_args.explicit_size = true;
        sheet_args.projection = "ortho";
        sheet_args.views = std::vector<std::string>{"front", "right", "az=-35:el=20"};
        sheet_args.fail_on_clipping = true;
        sheet_args.supersample = false;
        render::PreparedRender prep_sheet;
        REQUIRE_FALSE(render::prepareRenderRequest(jt_robot, sheet_args, prep_sheet).has_value());
        CHECK(prep_sheet.label_bar_height > 0);
        CHECK(prep_sheet.render_tile_height == 128 - prep_sheet.label_bar_height);
        const agent::HookResult hr_sheet = session.render(jt_robot, sheet_args);
        REQUIRE(hr_sheet.ok);
        const json sh_meta = json::parse(hr_sheet.result_json);
        CHECK(sh_meta["labels"] == true);
        CHECK(sh_meta["label_bar_height"].get<int>() == prep_sheet.label_bar_height);
        CHECK(sh_meta["any_clipped"] == false);
        CHECK(sh_meta["check_passed"] == true);
        CHECK(sh_meta["recommended_ortho_height"].get<double>() > 0.1);
        CHECK(sh_meta["views"][2]["view"] == "az-35_el20");

        // Tight ortho height (including tiny 1e-6) triggers clipping -> check_passed == false.
        sheet_args.output = (dir.path / "clipped_sheet.png").string();
        sheet_args.ortho_height = 0.05F;
        sheet_args.show_labels = false;
        const agent::HookResult hr_clip = session.render(jt_robot, sheet_args);
        REQUIRE(hr_clip.ok);
        const json clip_meta = json::parse(hr_clip.result_json);
        CHECK(clip_meta["labels"] == false);
        CHECK(clip_meta["label_bar_height"] == 0);
        CHECK(clip_meta["any_clipped"] == true);
        CHECK(clip_meta["check_passed"] == false);

        agent::RenderSceneArgs tiny_ortho_args;
        tiny_ortho_args.output = (dir.path / "tiny_ortho.png").string();
        tiny_ortho_args.width = 96;
        tiny_ortho_args.height = 96;
        tiny_ortho_args.explicit_size = true;
        tiny_ortho_args.projection = "ortho";
        tiny_ortho_args.ortho_height = 1.0e-6F;
        tiny_ortho_args.fail_on_clipping = true;
        tiny_ortho_args.supersample = false;
        const agent::HookResult hr_tiny = session.render(jt_robot, tiny_ortho_args);
        REQUIRE(hr_tiny.ok);
        const json tiny_meta = json::parse(hr_tiny.result_json);
        CHECK(tiny_meta["framing"]["clipped"] == true);
        CHECK(tiny_meta["check_passed"] == false);

        // 4. Custom view name safety: >64 bytes and control chars rejected; 64-char name on a
        //    64px tile truncates cleanly; close spherical angles disambiguate without collision.
        {
            agent::RenderSceneArgs long_name_args;
            long_name_args.output = (dir.path / "long_name.png").string();
            agent::RenderViewSpec bad_spec;
            bad_spec.name = std::string(65, 'a');
            bad_spec.preset = "front";
            long_name_args.view_specs = std::vector<agent::RenderViewSpec>{bad_spec};
            render::PreparedRender prep_bad;
            CHECK(render::prepareRenderRequest(jt_robot, long_name_args, prep_bad).has_value());

            bad_spec.name = "bad\nname";
            long_name_args.view_specs = std::vector<agent::RenderViewSpec>{bad_spec};
            CHECK(render::prepareRenderRequest(jt_robot, long_name_args, prep_bad).has_value());

            // Non-ASCII custom view names are rejected upfront (avoiding empty headers and
            // cross-platform Unicode filename aliasing).
            bad_spec.name = "\xC3\x89lan";
            long_name_args.view_specs = std::vector<agent::RenderViewSpec>{bad_spec};
            CHECK(render::prepareRenderRequest(jt_robot, long_name_args, prep_bad).has_value());

            // Non-integral font scale (811x456 -> font_size=19) with 64 'A' chars must truncate
            // strictly inside tile 0 without bleeding pixels into tile 1's header padding.
            agent::RenderSceneArgs trunc_args;
            trunc_args.output = (dir.path / "trunc_sheet.png").string();
            trunc_args.width = 811;
            trunc_args.height = 456;
            trunc_args.explicit_size = true;
            trunc_args.supersample = false;
            agent::RenderViewSpec long_ok;
            long_ok.name = std::string(64, 'A');
            long_ok.preset = "front";
            agent::RenderViewSpec second_ok;
            second_ok.name = "right";
            second_ok.preset = "right";
            trunc_args.view_specs = std::vector<agent::RenderViewSpec>{long_ok, second_ok};
            const agent::HookResult hr_trunc = session.render(jt_robot, trunc_args);
            REQUIRE(hr_trunc.ok);
            ScopedImage trunc_img(LoadImage(trunc_args.output.c_str()));
            REQUIRE(trunc_img.img.data != nullptr);
            CHECK(trunc_img.img.width == 1622);
            CHECK(trunc_img.img.height == 456);
            // Right padding margin of tile 0 (x in [803..809]) and left padding of tile 1
            // (x in [812..818]) must stay pure header background (no white label bleed).
            const int header_mid_y = 10;
            for (int px : {805, 807, 813, 815}) {
                const Color c = GetImageColor(trunc_img.img, px, header_mid_y);
                CHECK(c.r < 60);
                CHECK(c.g < 60);
                CHECK(c.b < 60);
            }

            // Distinct float angles formatting to identical 6-significant-digit tokens
            // ("az100_el20") disambiguate with a "_2" suffix.
            agent::RenderSceneArgs close_ang;
            close_ang.output = (dir.path / "close_ang.png").string();
            close_ang.views = std::vector<std::string>{"az=100.0001:el=20", "az=100.0002:el=20"};
            render::PreparedRender prep_close;
            REQUIRE_FALSE(
                render::prepareRenderRequest(jt_robot, close_ang, prep_close).has_value());
            REQUIRE(prep_close.views.size() == 2U);
            CHECK(prep_close.views[0].name == "az100_el20");
            CHECK(prep_close.views[1].name == "az100_el20_2");

            // Large azimuth formatting in scientific notation must strip '+' so '{view}' file
            // output stays valid ("az1e06_el20").
            agent::RenderSceneArgs sci_ang;
            sci_ang.output = (dir.path / "sci_{view}.png").string();
            agent::RenderViewSpec sci_v;
            sci_v.azimuth_deg = 1.0e6F;
            sci_v.elevation_deg = 20.0F;
            agent::RenderViewSpec front_v;
            front_v.preset = "front";
            sci_ang.view_specs = std::vector<agent::RenderViewSpec>{sci_v, front_v};
            render::PreparedRender prep_sci;
            REQUIRE_FALSE(render::prepareRenderRequest(jt_robot, sci_ang, prep_sci).has_value());
            CHECK(prep_sci.views[0].name == "az1e06_el20");

            // Pole view (el=90) at large coordinates (X=131072) with tight ortho height keeps a
            // non-degenerate camera basis and reports clipping accurately.
            auto far_robot = buildRobotChecked(R"(
                <robot name="far_pole_bot">
                    <link name="base_link">
                        <visual>
                            <origin xyz="131072 0 0" rpy="0 0 0"/>
                            <geometry><box size="1 1 1"/></geometry>
                        </visual>
                    </link>
                </robot>
            )");
            agent::RenderSceneArgs pole_args;
            pole_args.output = (dir.path / "far_pole.png").string();
            pole_args.azimuth_deg = 0.0F;
            pole_args.elevation_deg = 90.0F;
            pole_args.projection = "ortho";
            pole_args.ortho_height = 0.1F;
            pole_args.fail_on_clipping = true;
            render::PreparedRender prep_pole;
            REQUIRE_FALSE(
                render::prepareRenderRequest(far_robot, pole_args, prep_pole).has_value());
            CHECK(prep_pole.views[0].framing.clipped == true);
        }

        // 5. Portable case-insensitive {view} output aliasing detection ("Hero" vs "hero")
        //    applies across all platforms.
        {
            agent::RenderSceneArgs alias_args;
            alias_args.output = (dir.path / "alias_{view}.png").string();
            alias_args.overwrite = true;
            agent::RenderViewSpec v1;
            v1.name = "Hero";
            v1.preset = "front";
            agent::RenderViewSpec v2;
            v2.name = "hero";
            v2.preset = "right";
            alias_args.view_specs = std::vector<agent::RenderViewSpec>{v1, v2};
            render::PreparedRender prep_alias;
            auto alias_err = render::prepareRenderRequest(jt_robot, alias_args, prep_alias);
            REQUIRE(alias_err.has_value());
            CHECK(alias_err->error_code == "invalid_argument");
        }

        // 6. Empty joint focus with tight ortho_height does not report false clipping on
        //    the synthetic fallback framing cube.
        {
            auto empty_jt_robot = buildRobotChecked(R"(
                <robot name="empty_jt_bot">
                    <link name="base_link"/>
                    <link name="empty_child"/>
                    <joint name="empty_j" type="fixed">
                        <parent link="base_link"/>
                        <child link="empty_child"/>
                        <origin xyz="0.3 0.1 0.2"/>
                    </joint>
                </robot>
            )");
            agent::RenderSceneArgs ej_args;
            ej_args.output = (dir.path / "empty_joint.png").string();
            ej_args.width = 96;
            ej_args.height = 96;
            ej_args.explicit_size = true;
            ej_args.focus_joint = "empty_j";
            ej_args.projection = "ortho";
            ej_args.ortho_height = 0.1F;
            ej_args.supersample = false;
            const agent::HookResult hr_ej = session.render(empty_jt_robot, ej_args);
            REQUIRE(hr_ej.ok);
            const json ej_meta = json::parse(hr_ej.result_json);
            CHECK(ej_meta["framing"]["clipped"] == false);
            empty_jt_robot.reset();
        }

        // 7. Partial multi-file failure still reports the exact already-written path in
        //    written_paths.
        {
            const std::filesystem::path blocker2 = dir.path / "blocked_v2";
            {
                std::ofstream f(blocker2);
                f << "file";
            }
            agent::RenderSceneArgs partial_v2;
            partial_v2.output = (dir.path / "{view}" / "p2.png").string();
            agent::RenderViewSpec ok_v;
            ok_v.name = "ok_dir";
            ok_v.preset = "front";
            agent::RenderViewSpec bad_v;
            bad_v.name = "blocked_v2";
            bad_v.preset = "right";
            partial_v2.view_specs = std::vector<agent::RenderViewSpec>{ok_v, bad_v};
            partial_v2.width = 64;
            partial_v2.height = 64;
            partial_v2.explicit_size = true;
            partial_v2.supersample = false;
            const agent::HookResult hr_p2 = session.render(jt_robot, partial_v2);
            CHECK_FALSE(hr_p2.ok);
            CHECK(hr_p2.wrote_files);
            REQUIRE(hr_p2.written_paths.size() == 1U);
            CHECK(hr_p2.written_paths[0] == (dir.path / "ok_dir" / "p2.png").string());
        }

        // 8. Ground-shadow clipping detection & opt-in --frame-shadow auto-fit, focus_subtree
        //    framing scope, and blank-scene fail_on_clipping gate.
        {
            auto sub_robot = buildRobotChecked(R"(
                <robot name="subtree_shadow_bot">
                    <link name="base_link">
                        <visual>
                            <origin xyz="0 0 0.5"/>
                            <geometry><box size="0.4 0.4 1.0"/></geometry>
                        </visual>
                    </link>
                    <link name="wrist_link">
                        <visual>
                            <origin xyz="0 0 0.05"/>
                            <geometry><box size="0.1 0.1 0.1"/></geometry>
                        </visual>
                    </link>
                    <link name="finger_link">
                        <visual>
                            <origin xyz="0 0 0.25"/>
                            <geometry><box size="0.04 0.04 0.3"/></geometry>
                        </visual>
                    </link>
                    <joint name="j_wrist" type="revolute">
                        <parent link="base_link"/><child link="wrist_link"/>
                        <origin xyz="0 0 1.0"/><axis xyz="0 1 0"/>
                        <limit lower="-1" upper="1" effort="5" velocity="2"/>
                    </joint>
                    <joint name="j_finger" type="fixed">
                        <parent link="wrist_link"/><child link="finger_link"/>
                        <origin xyz="0 0 0.1"/>
                    </joint>
                </robot>
            )");

            // Tight top view with ground_shadow=true, frame_shadow=false: robot fits, shadow
            // extends past frame -> shadow_clipped=true while check_passed remains true.
            agent::RenderSceneArgs sh_only;
            sh_only.output = (dir.path / "shadow_clip_check.png").string();
            sh_only.width = 160;
            sh_only.height = 160;
            sh_only.explicit_size = true;
            sh_only.view = "top";
            sh_only.projection = "ortho";
            sh_only.margin = 0.02F;
            sh_only.lighting = "studio";
            sh_only.ground_shadow = true;
            sh_only.frame_shadow = false;
            sh_only.fail_on_clipping = true;
            sh_only.supersample = false;
            const agent::HookResult hr_sh_only = session.render(sub_robot, sh_only);
            REQUIRE(hr_sh_only.ok);
            const json m_sh_only = json::parse(hr_sh_only.result_json);
            CHECK(m_sh_only["framing_scope"] == "robot");
            CHECK(m_sh_only["framing"]["clipped"] == false);
            CHECK(m_sh_only["framing"]["shadow_clipped"] == true);
            CHECK(m_sh_only["any_shadow_clipped"] == true);
            CHECK(m_sh_only["check_passed"] == true);

            // Enabling frame_shadow=true auto-fits BOTH robot and shadow -> shadow_clipped=false!
            agent::RenderSceneArgs sh_fit = sh_only;
            sh_fit.output = (dir.path / "shadow_framed.png").string();
            sh_fit.frame_shadow = true;
            const agent::HookResult hr_sh_fit = session.render(sub_robot, sh_fit);
            REQUIRE(hr_sh_fit.ok);
            const json m_sh_fit = json::parse(hr_sh_fit.result_json);
            CHECK(m_sh_fit["framing"]["clipped"] == false);
            CHECK(m_sh_fit["framing"]["shadow_clipped"] == false);
            CHECK(m_sh_fit["any_shadow_clipped"] == false);
            CHECK(m_sh_fit["check_passed"] == true);
            CHECK(m_sh_fit["camera"]["ortho_height"].get<double>() >
                  m_sh_only["camera"]["ortho_height"].get<double>());

            // Exact analytical shadow silhouette for rotated cylinder (P1-1): r=1, len=1 at
            // (0,0,5) with yaw=pi/16, zero margin, default lighting (1.2, 0.8, 1.5 -> kx=-0.8,
            // ky=-0.533333): shadow + cylinder spans X in [-5.4, +1.0] (6.4 m) and Y in
            // [-3.9333, +1.0] (4.9333 m).
            auto cyl_sh_bot = buildRobotChecked(R"(
                <robot name="cyl_shadow_bot">
                    <link name="base_link">
                        <visual>
                            <origin xyz="0 0 5" rpy="0 0 0.19634954"/>
                            <geometry><cylinder radius="1" length="1"/></geometry>
                        </visual>
                        <collision>
                            <origin xyz="0 0 -10"/>
                            <geometry><box size="0.5 0.5 0.5"/></geometry>
                        </collision>
                    </link>
                </robot>
            )");
            agent::RenderSceneArgs cyl_sh;
            cyl_sh.output = (dir.path / "cyl_shadow_exact.png").string();
            cyl_sh.width = 160;
            cyl_sh.height = 160;
            cyl_sh.explicit_size = true;
            cyl_sh.view = "top";
            cyl_sh.projection = "ortho";
            cyl_sh.margin = 0.0F;
            cyl_sh.lighting = "default";
            cyl_sh.overlays = std::vector<std::string>{"visuals"};
            cyl_sh.ground_shadow = true;
            cyl_sh.frame_shadow = true;
            cyl_sh.fail_on_clipping = true;
            cyl_sh.supersample = false;
            render::PreparedRender prep_cyl_sh;
            REQUIRE_FALSE(
                render::prepareRenderRequest(cyl_sh_bot, cyl_sh, prep_cyl_sh).has_value());
            CHECK(prep_cyl_sh.opts.ground_shadow_z == doctest::Approx(0.0));
            // Exact analytical shadow extent covers full 6.4m X span ([-5.4, +1.0]) without 16-gon
            // underestimation (which gave 6.380785m at yaw=pi/16).
            CHECK(prep_cyl_sh.views[0].cam.fovy == doctest::Approx(6.4F).epsilon(1e-4));
            CHECK(prep_cyl_sh.views[0].framing.shadow_clipped == false);
            CHECK(prep_cyl_sh.views[0].framing.has_shadow_bounds);
            CHECK(prep_cyl_sh.views[0].framing.shadow_u_min == doctest::Approx(0.0F).epsilon(1e-3));

            // Focused root subtree produces the exact same ground_shadow_z and camera height as
            // whole-robot render, ignoring the hidden collision box at Z=-10 (P2-4).
            agent::RenderSceneArgs cyl_sh_foc = cyl_sh;
            cyl_sh_foc.focus_link = "base_link";
            cyl_sh_foc.focus_subtree = true;
            render::PreparedRender prep_cyl_foc;
            REQUIRE_FALSE(
                render::prepareRenderRequest(cyl_sh_bot, cyl_sh_foc, prep_cyl_foc).has_value());
            CHECK(prep_cyl_foc.opts.ground_shadow_z == doctest::Approx(0.0));
            CHECK(prep_cyl_foc.views[0].cam.fovy == doctest::Approx(prep_cyl_sh.views[0].cam.fovy));
            CHECK(prep_cyl_foc.framing_scope == "link_subtree");

            // Exact analytical perspective sphere-shadow bounds and auto-fit (pass 2 P1-1):
            // sphere r=1 at (0,0,2), perspective 2048x3072 fov=90, default lighting.
            // At eye=[-5.605, 0, 2] looking at [0,0,2], the continuous projected shadow ellipse
            // exceeds u=1.0001 on the right edge (sampled 32-gon underestimated u=0.999065).
            auto sph_sh_bot = buildRobotChecked(R"(
                <robot name="sph_shadow_persp">
                    <link name="base_link">
                        <visual>
                            <origin xyz="0 0 2"/>
                            <geometry><sphere radius="1"/></geometry>
                        </visual>
                    </link>
                </robot>
            )");
            agent::RenderSceneArgs sph_clip;
            sph_clip.output = (dir.path / "sph_shadow_persp_clip.png").string();
            sph_clip.width = 2048;
            sph_clip.height = 3072;
            sph_clip.explicit_size = true;
            sph_clip.projection = "persp";
            sph_clip.fov_deg = 90.0F;
            sph_clip.eye = Vector3{-5.605F, 0.0F, 2.0F};
            sph_clip.target = Vector3{0.0F, 0.0F, 2.0F};
            sph_clip.auto_fit = false;
            sph_clip.lighting = "default";
            sph_clip.overlays = std::vector<std::string>{"visuals"};
            sph_clip.ground_shadow = true;
            sph_clip.frame_shadow = true;
            sph_clip.fail_on_clipping = true;
            sph_clip.supersample = false;
            render::PreparedRender prep_sph_clip;
            REQUIRE_FALSE(
                render::prepareRenderRequest(sph_sh_bot, sph_clip, prep_sph_clip).has_value());
            CHECK(prep_sph_clip.views[0].framing.has_shadow_bounds);
            CHECK(prep_sph_clip.views[0].framing.shadow_u_max > 1.0005F);
            CHECK(prep_sph_clip.views[0].framing.shadow_clipped == true);
            CHECK(std::find(prep_sph_clip.views[0].framing.shadow_clipped_edges.begin(),
                            prep_sph_clip.views[0].framing.shadow_clipped_edges.end(),
                            "right") != prep_sph_clip.views[0].framing.shadow_clipped_edges.end());

            // With auto_fit=true and margin=0, exact frustum-plane support computes standoff >=
            // 5.610 m and guarantees shadow_clipped == false.
            agent::RenderSceneArgs sph_fit = sph_clip;
            sph_fit.auto_fit = true;
            sph_fit.margin = 0.0F;
            render::PreparedRender prep_sph_fit;
            REQUIRE_FALSE(
                render::prepareRenderRequest(sph_sh_bot, sph_fit, prep_sph_fit).has_value());
            CHECK(Vector3Distance(prep_sph_fit.views[0].cam.position,
                                  prep_sph_fit.views[0].cam.target) > 5.610F);
            CHECK(prep_sph_fit.views[0].framing.shadow_clipped == false);

            // Analytical near-plane barrel intersection for a rotated cylinder straddling z =
            // near_clip reports exact u_max = 1.005 and includes "right" in clipped_edges
            // (pass 3 P2-1).
            auto near_cyl_bot = buildRobotChecked(R"(
                <robot name="near_cyl_barrel">
                    <link name="base_link">
                        <visual>
                            <origin xyz="0 -0.015 0" rpy="1.5707963 0.19634954 0"/>
                            <geometry><cylinder radius="0.0101" length="0.02"/></geometry>
                        </visual>
                    </link>
                </robot>
            )");
            agent::RenderSceneArgs near_cyl_args;
            near_cyl_args.output = (dir.path / "near_cyl_barrel.png").string();
            near_cyl_args.width = 160;
            near_cyl_args.height = 160;
            near_cyl_args.explicit_size = true;
            near_cyl_args.projection = "persp";
            near_cyl_args.fov_deg = 90.0F;
            near_cyl_args.eye = Vector3{0.0F, 0.0F, 0.0F};
            near_cyl_args.target = Vector3{0.0F, -1.0F, 0.0F};
            near_cyl_args.auto_fit = false;
            near_cyl_args.overlays = std::vector<std::string>{"visuals"};
            near_cyl_args.supersample = false;
            render::PreparedRender prep_near_cyl;
            REQUIRE_FALSE(render::prepareRenderRequest(near_cyl_bot, near_cyl_args, prep_near_cyl)
                              .has_value());
            CHECK(prep_near_cyl.views[0].framing.clipped == true);
            CHECK(prep_near_cyl.views[0].framing.u_max == doctest::Approx(1.005F).epsilon(1e-3));
            CHECK(std::find(prep_near_cyl.views[0].framing.clipped_edges.begin(),
                            prep_near_cyl.views[0].framing.clipped_edges.end(),
                            "right") != prep_near_cyl.views[0].framing.clipped_edges.end());
            near_cyl_bot.reset();

            // focus_joint with focus_subtree=true frames wrist + finger_link (larger ortho
            // height than focus_subtree=false) while excluding a distant sibling link.
            auto sib_robot = buildRobotChecked(R"(
                <robot name="sibling_subtree_bot">
                    <link name="base_link">
                        <visual><geometry><box size="0.4 0.4 0.4"/></geometry></visual>
                    </link>
                    <link name="far_sibling">
                        <visual><geometry><box size="0.4 0.4 0.4"/></geometry></visual>
                    </link>
                    <link name="wrist_link">
                        <visual>
                            <origin xyz="0 0 0.05"/>
                            <geometry><box size="0.1 0.1 0.1"/></geometry>
                        </visual>
                    </link>
                    <link name="finger_link">
                        <visual>
                            <origin xyz="0 0 0.25"/>
                            <geometry><box size="0.04 0.04 0.3"/></geometry>
                        </visual>
                    </link>
                    <joint name="j_sib" type="fixed">
                        <parent link="base_link"/><child link="far_sibling"/>
                        <origin xyz="0 8 0"/>
                    </joint>
                    <joint name="j_wrist" type="revolute">
                        <parent link="base_link"/><child link="wrist_link"/>
                        <origin xyz="0 0 1.0"/><axis xyz="0 1 0"/>
                        <limit lower="-1" upper="1" effort="5" velocity="2"/>
                    </joint>
                    <joint name="j_finger" type="fixed">
                        <parent link="wrist_link"/><child link="finger_link"/>
                        <origin xyz="0 0 0.1"/>
                    </joint>
                </robot>
            )");
            agent::RenderSceneArgs fj_child;
            fj_child.output = (dir.path / "fj_child.png").string();
            fj_child.width = 128;
            fj_child.height = 128;
            fj_child.explicit_size = true;
            fj_child.view = "front";
            fj_child.projection = "ortho";
            fj_child.focus_joint = "j_wrist";
            fj_child.focus_subtree = false;
            fj_child.supersample = false;
            const agent::HookResult hr_fjc = session.render(sib_robot, fj_child);
            REQUIRE(hr_fjc.ok);
            const json m_fjc = json::parse(hr_fjc.result_json);
            CHECK(m_fjc["framing_scope"] == "joint_child");
            CHECK(m_fjc["focus_joint"] == "j_wrist");
            CHECK(m_fjc["focus_link"] == "wrist_link");

            agent::RenderSceneArgs fj_sub = fj_child;
            fj_sub.output = (dir.path / "fj_sub.png").string();
            fj_sub.focus_subtree = true;
            const agent::HookResult hr_fjs = session.render(sib_robot, fj_sub);
            REQUIRE(hr_fjs.ok);
            const json m_fjs = json::parse(hr_fjs.result_json);
            CHECK(m_fjs["framing_scope"] == "joint_subtree");
            CHECK(m_fjs["camera"]["ortho_height"].get<double>() >
                  m_fjc["camera"]["ortho_height"].get<double>() * 1.5);
            // Must exclude far_sibling at Y=8 (front-view screen width would otherwise be > 8 m).
            CHECK(m_fjs["camera"]["ortho_height"].get<double>() < 2.0);

            // Blank-scene QA gates (P1-2):
            // 1. Empty robot with fail_on_clipping=true -> valid=false, check_passed=false.
            auto blank_robot =
                buildRobotChecked(R"(<robot name="blank"><link name="base"/></robot>)");
            agent::RenderSceneArgs blank_args;
            blank_args.output = (dir.path / "blank_fail.png").string();
            blank_args.width = 96;
            blank_args.height = 96;
            blank_args.explicit_size = true;
            blank_args.fail_on_clipping = true;
            blank_args.supersample = false;
            const agent::HookResult hr_blank = session.render(blank_robot, blank_args);
            REQUIRE(hr_blank.ok);
            const json m_blank = json::parse(hr_blank.result_json);
            CHECK(m_blank["framing"]["valid"] == false);
            CHECK(m_blank["check_passed"] == false);
            REQUIRE_FALSE(hr_blank.warnings.empty());
            CHECK(hr_blank.warnings[0].find("No renderable geometry") != std::string::npos);

            // 2. Empty joint focus with fail_on_clipping=true -> valid=false, check_passed=false.
            auto empty_jt2 = buildRobotChecked(R"(
                <robot name="empty_jt_fail">
                    <link name="base_link"/>
                    <link name="empty_child"/>
                    <joint name="empty_j" type="fixed">
                        <parent link="base_link"/><child link="empty_child"/>
                        <origin xyz="0.3 0.1 0.2"/>
                    </joint>
                </robot>
            )");
            agent::RenderSceneArgs ej_fail = blank_args;
            ej_fail.output = (dir.path / "empty_jt_fail.png").string();
            ej_fail.focus_joint = "empty_j";
            const agent::HookResult hr_ej_fail = session.render(empty_jt2, ej_fail);
            REQUIRE(hr_ej_fail.ok);
            const json m_ej_fail = json::parse(hr_ej_fail.result_json);
            CHECK(m_ej_fail["framing"]["valid"] == false);
            CHECK(m_ej_fail["check_passed"] == false);
            REQUIRE_FALSE(hr_ej_fail.warnings.empty());
            CHECK(hr_ej_fail.warnings[0].find("joint_child") != std::string::npos);
            CHECK(hr_ej_fail.warnings[0].find("background/overlays") == std::string::npos);

            // 3. Disabled geometry overlays (overlays=["grid"]) with fail_on_clipping=true ->
            //    valid=false, check_passed=false even on a robot with visuals.
            agent::RenderSceneArgs hidden_args = blank_args;
            hidden_args.output = (dir.path / "hidden_overlays_fail.png").string();
            hidden_args.overlays = std::vector<std::string>{"grid"};
            const agent::HookResult hr_hidden = session.render(sub_robot, hidden_args);
            REQUIRE(hr_hidden.ok);
            const json m_hidden = json::parse(hr_hidden.result_json);
            CHECK(m_hidden["framing"]["valid"] == false);
            CHECK(m_hidden["check_passed"] == false);
            REQUIRE_FALSE(hr_hidden.warnings.empty());

            sph_sh_bot.reset();
            cyl_sh_bot.reset();
            sib_robot.reset();
            empty_jt2.reset();
            sub_robot.reset();
            blank_robot.reset();
        }

        jt_robot.reset();
    }

    // Unload robot GPU resources before closing the GL context.
    robot.reset();
    session.shutdown();
    session.shutdown();
}
