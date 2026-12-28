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

    // Unload robot GPU resources before closing the GL context.
    robot.reset();
    session.shutdown();
    session.shutdown();
}
