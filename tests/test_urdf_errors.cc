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
    CHECK(root->visual_models[0]->materialCount == 0);
    CHECK(root->visual_models[0]->materials == nullptr);

    // Must not dereference null materials
    robot->updateMaterial(root);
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

TEST_CASE("Robot::validate reports errors for unloadable empty mesh filenames and mimic targets") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base"), nullptr);
    auto child = std::make_shared<urdf::LinkNode>(urdf::Link("arm"), nullptr);
    urdf::Joint j("j1", "base", "arm", "revolute");
    j.limit = urdf::Limit{-1.0F, 1.0F, 10.0F, 1.0F};
    j.mimic = urdf::Mimic{"", 1.0F, 0.0F};
    auto jn = std::make_shared<urdf::JointNode>(j, root, child);
    child->parent = jn;
    root->children.push_back(jn);

    urdf::Visual vis;
    vis.geometry.type = std::make_shared<urdf::Mesh>("");
    root->link.visual.push_back(vis);

    urdf::Robot robot(root);
    const auto msgs = robot.validate();

    bool found_mimic_err = false;
    bool found_mesh_err = false;
    for (const auto& m : msgs) {
        if (m.level == urdf::ValidationMessage::kError &&
            m.message.find("mimic") != std::string::npos) {
            found_mimic_err = true;
        }
        if (m.level == urdf::ValidationMessage::kError &&
            m.message.find("mesh filename") != std::string::npos) {
            found_mesh_err = true;
        }
    }
    CHECK(found_mimic_err);
    CHECK(found_mesh_err);
}

TEST_CASE("exportRobot writes atomically and rebases relative assets non-destructively") {
    namespace fs = std::filesystem;
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const fs::path base_dir =
        fs::temp_directory_path() / ("urdf_editor_rebase_atomic_" + std::to_string(stamp));
    const fs::path orig_dir = base_dir / "orig";
    const fs::path save_dir = base_dir / "saved" / "nested";
    const fs::path meshes_dir = orig_dir / "meshes";
    std::error_code ec;
    REQUIRE(fs::create_directories(meshes_dir, ec));
    REQUIRE(fs::create_directories(save_dir, ec));

    const fs::path mesh_file = meshes_dir / "part.stl";
    const fs::path tex_file = meshes_dir / "albedo.png";
    {
        std::ofstream mf(mesh_file);
        mf << "solid";
        std::ofstream tf(tex_file);
        tf << "png";
    }

    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base"), nullptr);
    urdf::Visual rel_vis;
    rel_vis.geometry.type =
        std::make_shared<urdf::Mesh>("meshes/part.stl", mesh_file.string(), Vector3{1, 1, 1});
    urdf::Visual pkg_vis;
    pkg_vis.geometry.type = std::make_shared<urdf::Mesh>("package://my_pkg/meshes/part.stl",
                                                         mesh_file.string(), Vector3{1, 1, 1});
    urdf::Visual abs_vis;
    abs_vis.geometry.type = std::make_shared<urdf::Mesh>(mesh_file.string().c_str(),
                                                         mesh_file.string(), Vector3{1, 1, 1});
    root->link.visual = {rel_vis, pkg_vis, abs_vis};

    urdf::Material mat;
    mat.name = "tex";
    mat.texture_file = "meshes/albedo.png";
    mat.resolved_texture_file = tex_file.string();

    urdf::Robot robot(root, {{"tex", mat}});
    robot.setUrdfDir(orig_dir.string());

    // Atomic export to saved/nested/ rebases relative assets without mutating robot in place.
    const fs::path out_file = save_dir / "robot.urdf";
    {
        std::ofstream seed(out_file);
        seed << "OLD_CONTENT";
    }
    REQUIRE(urdf::exportRobot(robot, out_file.string()));
    CHECK(robot.getUrdfDir() == orig_dir.string());

    auto reloaded = urdf::buildRobot(out_file.string().c_str());
    REQUIRE(reloaded.ok());
    const auto reloaded_root = (*reloaded.value)->getRoot();
    REQUIRE(reloaded_root->link.visual.size() == 3);
    auto rel_mesh =
        std::dynamic_pointer_cast<urdf::Mesh>(reloaded_root->link.visual[0].geometry.type);
    auto pkg_mesh =
        std::dynamic_pointer_cast<urdf::Mesh>(reloaded_root->link.visual[1].geometry.type);
    auto abs_mesh =
        std::dynamic_pointer_cast<urdf::Mesh>(reloaded_root->link.visual[2].geometry.type);
    REQUIRE(rel_mesh);
    REQUIRE(pkg_mesh);
    REQUIRE(abs_mesh);
    CHECK(rel_mesh->filename == "../../orig/meshes/part.stl");
    CHECK(fs::weakly_canonical(rel_mesh->resolved_path) == fs::weakly_canonical(mesh_file));
    CHECK(pkg_mesh->filename == "package://my_pkg/meshes/part.stl");
    CHECK(abs_mesh->filename == mesh_file.string());
    CHECK((*reloaded.value)->getMaterials().at("tex").texture_file ==
          std::optional<std::string>("../../orig/meshes/albedo.png"));

    // Updating urdf_dir after Save As also makes exportRobotToString() preview rebased paths.
    robot.setUrdfDir(save_dir.string());
    const std::string preview = urdf::exportRobotToString(robot);
    CHECK(preview.find("../../orig/meshes/part.stl") != std::string::npos);
    CHECK(preview.find("../../orig/meshes/albedo.png") != std::string::npos);

    // Verify no leftover temp files remain in save_dir.
    size_t file_count = 0;
    for (const auto& entry : fs::directory_iterator(save_dir)) {
        (void)entry;
        ++file_count;
    }
    CHECK(file_count == 1);

    // Failed export to nonexistent directory returns false cleanly without touching robot.
    CHECK_FALSE(urdf::exportRobot(robot, (save_dir / "no_such_dir" / "out.urdf").string()));
    CHECK(robot.getUrdfDir() == save_dir.string());

#ifdef _WIN32
    // Cross-drive Save As must emit the resolved absolute path rather than a broken relative path.
    const std::string cross_drive = urdf::formatAssetPathForDir(
        "meshes/part.stl", "C:/orig/meshes/part.stl", "C:/orig", "D:/other");
    CHECK(cross_drive == "C:/orig/meshes/part.stl");
#endif

    // Virtual clone() produces independent deep copies for all 4 concrete geometry types.
    auto box_copy = std::dynamic_pointer_cast<urdf::Box>(urdf::Box(Vector3{1, 2, 3}).clone());
    REQUIRE(box_copy);
    CHECK(box_copy->size.y == doctest::Approx(2.0F));
    auto cyl_copy = std::dynamic_pointer_cast<urdf::Cylinder>(urdf::Cylinder("0.5", "2.0").clone());
    REQUIRE(cyl_copy);
    CHECK(cyl_copy->length == doctest::Approx(2.0F));
    auto sph_copy = std::dynamic_pointer_cast<urdf::Sphere>(urdf::Sphere(0.75F).clone());
    REQUIRE(sph_copy);
    CHECK(sph_copy->radius == doctest::Approx(0.75F));
    auto mesh_copy = std::dynamic_pointer_cast<urdf::Mesh>(rel_mesh->clone());
    REQUIRE(mesh_copy);
    CHECK(mesh_copy->filename == rel_mesh->filename);

    fs::remove_all(base_dir, ec);
}
