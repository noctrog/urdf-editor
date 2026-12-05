#include <command.h>
#include <doctest/doctest.h>
#include <raylib.h>
#include <robot.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <pugixml.hpp>
#include <string>

namespace {

std::string findResourcePath(const std::string& filename) {
    namespace fs = std::filesystem;
    const fs::path src_resources =
        fs::path(__FILE__).parent_path().parent_path() / "resources" / filename;
    for (const auto& candidate : {fs::path("resources") / filename,
                                  fs::path("..") / "resources" / filename, src_resources}) {
        if (fs::exists(candidate)) {
            return candidate.string();
        }
    }
    return src_resources.string();
}

struct ScopedTempFile {
    std::filesystem::path path;
    explicit ScopedTempFile(const std::string& name, const std::string& content)
        : path(std::filesystem::temp_directory_path() / name) {
        std::ofstream ofs(path);
        ofs << content;
    }
    ~ScopedTempFile() {
        std::error_code ec;
        std::filesystem::remove(path, ec);
    }
};

}  // namespace

TEST_CASE("buildRobot fails gracefully on missing or empty file path") {
    auto res_missing = urdf::buildRobot("/nonexistent/path/that/does/not/exist.urdf");
    CHECK_FALSE(res_missing.ok());
    CHECK_FALSE(static_cast<bool>(res_missing));
    CHECK_FALSE(res_missing.error.empty());

    auto res_null = urdf::buildRobot(nullptr);
    CHECK_FALSE(res_null.ok());
    CHECK_FALSE(res_null.error.empty());

    auto res_empty = urdf::buildRobot("");
    CHECK_FALSE(res_empty.ok());
    CHECK_FALSE(res_empty.error.empty());
}

TEST_CASE("buildRobotFromString fails gracefully on malformed XML") {
    auto res1 = urdf::buildRobotFromString("<robot><link name=\"a\"></robot>");
    CHECK_FALSE(res1.ok());
    CHECK_FALSE(res1.error.empty());

    auto res2 = urdf::buildRobotFromString("not xml at all");
    CHECK_FALSE(res2.ok());
    CHECK_FALSE(res2.error.empty());

    auto res3 = urdf::buildRobotFromString("");
    CHECK_FALSE(res3.ok());
    CHECK_FALSE(res3.error.empty());
}

TEST_CASE("buildRobotFromString rejects wrong root element") {
    auto res_sdf = urdf::buildRobotFromString(R"(<sdf version="1.6"><link name="a"/></sdf>)");
    CHECK_FALSE(res_sdf.ok());
    CHECK(res_sdf.error.find("robot") != std::string::npos);

    auto res_other = urdf::buildRobotFromString(R"(<not_robot/>)");
    CHECK_FALSE(res_other.ok());
    CHECK(res_other.error.find("robot") != std::string::npos);
}

TEST_CASE("buildRobotFromString detects cycles, self-loops, and multi-parent links") {
    SUBCASE("Full cycle A -> B -> A (no root link)") {
        const char* xml = R"(
            <robot name="cycle">
                <link name="A"/>
                <link name="B"/>
                <joint name="j1" type="fixed">
                    <parent link="A"/>
                    <child link="B"/>
                </joint>
                <joint name="j2" type="fixed">
                    <parent link="B"/>
                    <child link="A"/>
                </joint>
            </robot>
        )";
        auto res = urdf::buildRobotFromString(xml);
        CHECK_FALSE(res.ok());
        CHECK_FALSE(res.error.empty());
    }

    SUBCASE("Cycle in subtree root -> A -> B -> A") {
        const char* xml = R"(
            <robot name="subtree_cycle">
                <link name="root"/>
                <link name="A"/>
                <link name="B"/>
                <joint name="j0" type="fixed">
                    <parent link="root"/>
                    <child link="A"/>
                </joint>
                <joint name="j1" type="fixed">
                    <parent link="A"/>
                    <child link="B"/>
                </joint>
                <joint name="j2" type="fixed">
                    <parent link="B"/>
                    <child link="A"/>
                </joint>
            </robot>
        )";
        auto res = urdf::buildRobotFromString(xml);
        CHECK_FALSE(res.ok());
        CHECK(res.error.find("Cycle") != std::string::npos);
    }

    SUBCASE("Self-loop root -> root") {
        const char* xml = R"(
            <robot name="self_loop">
                <link name="root"/>
                <joint name="j0" type="fixed">
                    <parent link="root"/>
                    <child link="root"/>
                </joint>
            </robot>
        )";
        auto res = urdf::buildRobotFromString(xml);
        CHECK_FALSE(res.ok());
        CHECK_FALSE(res.error.empty());
    }

    SUBCASE("Self-loop on child link root -> A -> A") {
        const char* xml = R"(
            <robot name="child_self_loop">
                <link name="root"/>
                <link name="A"/>
                <joint name="j0" type="fixed">
                    <parent link="root"/>
                    <child link="A"/>
                </joint>
                <joint name="j1" type="fixed">
                    <parent link="A"/>
                    <child link="A"/>
                </joint>
            </robot>
        )";
        auto res = urdf::buildRobotFromString(xml);
        CHECK_FALSE(res.ok());
        CHECK_FALSE(res.error.empty());
    }

    SUBCASE("Diamond multi-parent DAG") {
        const char* xml = R"(
            <robot name="diamond">
                <link name="root"/>
                <link name="A"/>
                <link name="B"/>
                <link name="C"/>
                <joint name="j1" type="fixed"><parent link="root"/><child link="A"/></joint>
                <joint name="j2" type="fixed"><parent link="root"/><child link="B"/></joint>
                <joint name="j3" type="fixed"><parent link="A"/><child link="C"/></joint>
                <joint name="j4" type="fixed"><parent link="B"/><child link="C"/></joint>
            </robot>
        )";
        auto res = urdf::buildRobotFromString(xml);
        CHECK_FALSE(res.ok());
        CHECK(res.error.find("multiple-parent") != std::string::npos);
    }
}

TEST_CASE(
    "buildRobotFromString detects disconnected links, forests, duplicates, and unknown links") {
    SUBCASE("Base link plus disconnected orphan link") {
        const char* xml = R"(
            <robot name="orphan">
                <link name="base_link"/>
                <link name="lonely_link"/>
            </robot>
        )";
        auto res = urdf::buildRobotFromString(xml);
        CHECK_FALSE(res.ok());
        CHECK(res.error.find("Disconnected") != std::string::npos);
        CHECK(res.error.find("lonely_link") != std::string::npos);
    }

    SUBCASE("Two separate trees (forest)") {
        const char* xml = R"(
            <robot name="forest">
                <link name="a1"/>
                <link name="a2"/>
                <link name="b1"/>
                <link name="b2"/>
                <joint name="ja" type="fixed"><parent link="a1"/><child link="a2"/></joint>
                <joint name="jb" type="fixed"><parent link="b1"/><child link="b2"/></joint>
            </robot>
        )";
        auto res = urdf::buildRobotFromString(xml);
        CHECK_FALSE(res.ok());
        CHECK(res.error.find("Disconnected") != std::string::npos);
    }

    SUBCASE("Duplicate link names") {
        const char* xml = R"(
            <robot name="dup">
                <link name="base_link"/>
                <link name="base_link"/>
            </robot>
        )";
        auto res = urdf::buildRobotFromString(xml);
        CHECK_FALSE(res.ok());
        CHECK(res.error.find("Duplicate") != std::string::npos);
    }

    SUBCASE("Joint referencing unknown parent or child") {
        const char* xml_bad_parent = R"(
            <robot name="bad_ref">
                <link name="base_link"/>
                <joint name="j1" type="fixed">
                    <parent link="missing_parent"/>
                    <child link="base_link"/>
                </joint>
            </robot>
        )";
        auto res1 = urdf::buildRobotFromString(xml_bad_parent);
        CHECK_FALSE(res1.ok());
        CHECK(res1.error.find("missing_parent") != std::string::npos);

        const char* xml_bad_child = R"(
            <robot name="bad_ref2">
                <link name="base_link"/>
                <joint name="j1" type="fixed">
                    <parent link="base_link"/>
                    <child link="missing_child"/>
                </joint>
            </robot>
        )";
        auto res2 = urdf::buildRobotFromString(xml_bad_child);
        CHECK_FALSE(res2.ok());
        CHECK(res2.error.find("missing_child") != std::string::npos);
    }
}

TEST_CASE("buildRobotFromString rejects unnamed or malformed materials") {
    SUBCASE("Unnamed top-level material") {
        const char* xml = R"(
            <robot name="mat_test">
                <material><color rgba="1 0 0 1"/></material>
                <link name="base_link"/>
            </robot>
        )";
        auto res = urdf::buildRobotFromString(xml);
        CHECK_FALSE(res.ok());
        CHECK(res.error.find("name") != std::string::npos);
    }

    SUBCASE("Empty-name visual material without color or texture") {
        const char* xml = R"(
            <robot name="mat_test">
                <link name="base_link">
                    <visual>
                        <geometry><box size="1 1 1"/></geometry>
                        <material name=""/>
                    </visual>
                </link>
            </robot>
        )";
        auto res = urdf::buildRobotFromString(xml);
        CHECK_FALSE(res.ok());
        CHECK(res.error.find("name") != std::string::npos);
    }

    SUBCASE("Anonymous inline material with malformed color") {
        const char* xml = R"(
            <robot name="mat_test">
                <link name="base_link">
                    <visual>
                        <geometry><box size="1 1 1"/></geometry>
                        <material name=""><color rgba="1 0 bad 1"/></material>
                    </visual>
                </link>
            </robot>
        )";
        auto res = urdf::buildRobotFromString(xml);
        CHECK_FALSE(res.ok());
    }

    SUBCASE("Material with color missing rgba or bad rgba") {
        auto res1 = urdf::buildRobotFromString(R"(
            <robot name="m">
                <material name="bad"><color/></material>
                <link name="base_link"/>
            </robot>
        )");
        CHECK_FALSE(res1.ok());

        auto res2 = urdf::buildRobotFromString(R"(
            <robot name="m">
                <material name="bad"><color rgba="1 0 0"/></material>
                <link name="base_link"/>
            </robot>
        )");
        CHECK_FALSE(res2.ok());

        auto res3 = urdf::buildRobotFromString(R"(
            <robot name="m">
                <material name="bad"><texture/></material>
                <link name="base_link"/>
            </robot>
        )");
        CHECK_FALSE(res3.ok());
    }
}

TEST_CASE("buildRobotFromString rejects bad numbers, NaN, Inf, and missing attributes") {
    const char* bad_urdfs[] = {
        // Bad numbers
        R"(<robot name="r"><link name="a"><visual><geometry><box size="1 2 abc"/></geometry></visual></link></robot>)",
        R"(<robot name="r"><link name="a"><visual><origin xyz="1 2"/><geometry><box size="1 1 1"/></geometry></visual></link></robot>)",
        R"(<robot name="r"><link name="a"><visual><origin rpy="nan 0 0"/><geometry><box size="1 1 1"/></geometry></visual></link></robot>)",
        R"(<robot name="r"><link name="a"><visual><geometry><sphere radius="nan"/></geometry></visual></link></robot>)",
        R"(<robot name="r"><link name="a"><visual><geometry><sphere radius="inf"/></geometry></visual></link></robot>)",
        R"(<robot name="r"><link name="a"><visual><geometry><cylinder radius="1" length="bad"/></geometry></visual></link></robot>)",
        R"(<robot name="r"><link name="a"><visual><geometry><mesh filename="m.stl" scale="1 2"/></geometry></visual></link></robot>)",
        R"(<robot name="r"><link name="a"/><link name="b"/><joint name="j" type="revolute"><parent link="a"/><child link="b"/><limit lower="bad" upper="1" effort="1" velocity="1"/></joint></robot>)",
        R"(<robot name="r"><link name="a"/><link name="b"/><joint name="j" type="fixed"><parent link="a"/><child link="b"/><dynamics damping="bad"/></joint></robot>)",
        R"(<robot name="r"><link name="a"/><link name="b"/><joint name="j" type="revolute"><parent link="a"/><child link="b"/><axis xyz="1 0"/></joint></robot>)",
        R"(<robot name="r"><link name="a"><inertial><mass value="nan"/><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial></link></robot>)",
        R"(<robot name="r"><link name="a"><inertial><mass value="1"/><inertia ixx="bad" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial></link></robot>)",
        R"(<robot name="r"><link name="a"/><link name="b"/><joint name="j" type="revolute"><parent link="a"/><child link="b"/><mimic joint="other" multiplier="nan"/></joint></robot>)",
        R"(<robot name="r"><link name="a"/><link name="b"/><joint name="j" type="revolute"><parent link="a"/><child link="b"/><calibration rising="bad"/></joint></robot>)",
        R"(<robot name="r"><link name="a"/><link name="b"/><joint name="j" type="revolute"><parent link="a"/><child link="b"/><safety_controller k_velocity="bad"/></joint></robot>)",
        // Missing attributes
        R"(<robot name="r"><link/></robot>)",
        R"(<robot name="r"><link name="a"><visual><geometry><box/></geometry></visual></link></robot>)",
        R"(<robot name="r"><link name="a"><visual><geometry><sphere/></geometry></visual></link></robot>)",
        R"(<robot name="r"><link name="a"><visual><geometry><cylinder radius="1"/></geometry></visual></link></robot>)",
        R"(<robot name="r"><link name="a"><visual><geometry><mesh/></geometry></visual></link></robot>)",
        R"(<robot name="r"><link name="a"><visual><geometry><mesh filename=""/></geometry></visual></link></robot>)",
        R"(<robot name="r"><link name="a"/><link name="b"/><joint name="j" type="fixed"><parent link="a"/></joint></robot>)",
        R"(<robot name="r"><link name="a"/><link name="b"/><joint name="j"><parent link="a"/><child link="b"/></joint></robot>)",
        R"(<robot name="r"><link name="a"/><link name="b"/><joint name="j" type="revolute"><parent link="a"/><child link="b"/><axis/></joint></robot>)",
        R"(<robot name="r"><link name="a"/><link name="b"/><joint name="j" type="revolute"><parent link="a"/><child link="b"/><mimic/></joint></robot>)",
        R"(<robot name="r"><link name="a"><inertial><mass value="1"/></inertial></link></robot>)",
        R"(<robot name="r"><link name="a"><inertial><inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/></inertial></link></robot>)",
    };

    for (const char* xml : bad_urdfs) {
        CAPTURE(xml);
        auto res = urdf::buildRobotFromString(xml);
        CHECK_FALSE(res.ok());
        CHECK_FALSE(res.error.empty());
    }
}

TEST_CASE("parseGeometry rejects unknown or empty geometry without returning nullptr") {
    const char* bad_geoms[] = {
        R"(<geometry><capsule radius="1" length="2"/></geometry>)",
        R"(<geometry/>)",
    };
    for (const char* xml : bad_geoms) {
        CAPTURE(xml);
        pugi::xml_document doc;
        REQUIRE(doc.load_string(xml));
        auto res = urdf::parseGeometry(doc.first_child());
        CHECK_FALSE(res.ok());
        CHECK_FALSE(res.error.empty());
    }

    auto missing_geom_res =
        urdf::buildRobotFromString(R"(<robot name="r"><link name="a"><visual/></link></robot>)");
    CHECK_FALSE(missing_geom_res.ok());

    auto missing_col_geom_res =
        urdf::buildRobotFromString(R"(<robot name="r"><link name="a"><collision/></link></robot>)");
    CHECK_FALSE(missing_col_geom_res.ok());

    auto unknown_geom_robot = urdf::buildRobotFromString(
        R"(<robot name="r"><link name="a"><visual><geometry><capsule radius="1"/></geometry></visual></link></robot>)");
    CHECK_FALSE(unknown_geom_robot.ok());
}

TEST_CASE("String-parsing constructors default-initialize safely without aborting") {
    urdf::Box box("bad");
    CHECK(std::isfinite(box.size.x));
    CHECK(std::isfinite(box.size.y));
    CHECK(std::isfinite(box.size.z));

    urdf::Cylinder cyl(nullptr, "bad");
    CHECK(cyl.radius == doctest::Approx(0.0f));
    CHECK(cyl.length == doctest::Approx(0.0f));

    urdf::Sphere sph("nan");
    CHECK(std::isfinite(sph.radius));

    urdf::Axis ax("1 2");
    CHECK(ax.xyz.x == doctest::Approx(1.0f));
    CHECK(ax.xyz.y == doctest::Approx(0.0f));
    CHECK(ax.xyz.z == doctest::Approx(0.0f));

    urdf::Origin org("bad", nullptr);
    CHECK(org.xyz.x == doctest::Approx(0.0f));
    CHECK(org.rpy.x == doctest::Approx(0.0f));
}

TEST_CASE("Robot::buildGeometry and Robot::updateMaterial guard null geometry and empty models") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
    root->link.visual.push_back(urdf::Visual{});        // geometry.type == nullptr
    root->link.collision.push_back(urdf::Collision{});  // geometry.type == nullptr

    auto robot = std::make_shared<urdf::Robot>(root);
    robot->buildGeometry();
    REQUIRE(root->visual_models.size() == 1);
    REQUIRE(root->collision_models.size() == 1);
    CHECK(root->visual_models[0].materialCount == 0);
    CHECK(root->visual_models[0].materials == nullptr);

    // Must not dereference null materials
    robot->updateMaterial(root);
}

TEST_CASE("LoadRobotCommand preserves existing robot and fires on_error on failure") {
    auto initial_root = std::make_shared<urdf::LinkNode>(urdf::Link("initial_root"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(initial_root);
    Shader shader{};

    std::string callback_error;
    LoadRobotCommand fail_cmd("/nonexistent/bad_robot.urdf", robot, shader);
    fail_cmd.setOnError([&](const std::string& err) { callback_error = err; });

    fail_cmd.execute();

    CHECK(robot->getRoot() == initial_root);
    CHECK_FALSE(fail_cmd.error().empty());
    CHECK(callback_error == fail_cmd.error());

    // undo() after failed execute() must be a no-op and keep existing robot
    fail_cmd.undo();
    CHECK(robot->getRoot() == initial_root);
}

TEST_CASE("LoadRobotCommand replaces robot on valid URDF and supports undo/redo") {
    ScopedTempFile temp("urdf_editor_valid_test.urdf",
                        R"(<?xml version="1.0"?>
<robot name="valid_test">
    <link name="loaded_root"/>
</robot>)");

    auto initial_root = std::make_shared<urdf::LinkNode>(urdf::Link("initial_root"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(initial_root);
    Shader shader{};

    bool on_error_called = false;
    LoadRobotCommand ok_cmd(temp.path.string(), robot, shader);
    ok_cmd.setOnError([&](const std::string&) { on_error_called = true; });

    ok_cmd.execute();
    CHECK_FALSE(on_error_called);
    CHECK(ok_cmd.error().empty());
    REQUIRE(robot != nullptr);
    CHECK(robot->getRoot()->link.name == "loaded_root");

    ok_cmd.undo();
    CHECK(robot->getRoot() == initial_root);

    ok_cmd.execute();
    CHECK(robot->getRoot()->link.name == "loaded_root");
}

TEST_CASE("buildRobot succeeds on bundled simple.urdf and r2d2.urdf") {
    auto simple = urdf::buildRobot(findResourcePath("simple.urdf").c_str());
    CAPTURE(simple.error);
    REQUIRE(simple.ok());
    REQUIRE(*simple.value != nullptr);
    CHECK((*simple.value)->getRoot()->link.name == "base_link");

    auto r2d2 = urdf::buildRobot(findResourcePath("r2d2.urdf").c_str());
    CAPTURE(r2d2.error);
    REQUIRE(r2d2.ok());
    REQUIRE(*r2d2.value != nullptr);
    CHECK((*r2d2.value)->getRoot()->link.name == "base_link");
}
