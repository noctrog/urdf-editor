#include <doctest/doctest.h>
#include <editor_utils.h>
#include <raymath.h>

#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

TEST_CASE("editor::snapOrigin snaps translation and rotation cleanly") {
    const float pos_step = 0.05F;
    const float rot_step = 15.0F * DEG2RAD;
    const urdf::Origin raw({0.123F, -0.01F, -0.276F},
                           {16.0F * DEG2RAD, -7.0F * DEG2RAD, 44.0F * DEG2RAD});

    const urdf::Origin snapped = editor::snapOrigin(raw, pos_step, rot_step);

    CHECK(snapped.xyz.x == doctest::Approx(0.10F));
    CHECK(snapped.xyz.y == doctest::Approx(0.0F));
    CHECK_FALSE(std::signbit(snapped.xyz.y));  // Avoid -0.0f
    CHECK(snapped.xyz.z == doctest::Approx(-0.30F));

    CHECK(snapped.rpy.x == doctest::Approx(15.0F * DEG2RAD));
    CHECK(snapped.rpy.y == doctest::Approx(0.0F));
    CHECK(snapped.rpy.z == doctest::Approx(45.0F * DEG2RAD));
}

TEST_CASE("editor::snapValue passes through when step <= 0") {
    CHECK(editor::snapValue(0.1234F, 0.0F) == doctest::Approx(0.1234F));
    CHECK(editor::snapValue(-2.5F, -1.0F) == doctest::Approx(-2.5F));

    const urdf::Origin raw({0.123F, -0.017F, 0.089F}, {0.11F, 0.22F, 0.33F});
    const urdf::Origin pos_only = editor::snapOrigin(raw, 0.05F, 0.0F);
    CHECK(pos_only.xyz.x == doctest::Approx(0.10F));
    CHECK(pos_only.rpy.x == doctest::Approx(raw.rpy.x));
    CHECK(pos_only.rpy.y == doctest::Approx(raw.rpy.y));
    CHECK(pos_only.rpy.z == doctest::Approx(raw.rpy.z));

    const urdf::Origin rot_only = editor::snapOrigin(raw, 0.0F, 15.0F * DEG2RAD);
    CHECK(rot_only.xyz.x == doctest::Approx(raw.xyz.x));
    CHECK(rot_only.xyz.y == doctest::Approx(raw.xyz.y));
    CHECK(rot_only.xyz.z == doctest::Approx(raw.xyz.z));
    CHECK(rot_only.rpy.x == doctest::Approx(0.0F));
}

TEST_CASE("editor::hasUrdfExtension matches case-insensitively") {
    CHECK(editor::hasUrdfExtension("/tmp/robot.urdf"));
    CHECK(editor::hasUrdfExtension("/tmp/ROBOT.URDF"));
    CHECK(editor::hasUrdfExtension("arm.Xml"));
    CHECK_FALSE(editor::hasUrdfExtension("/tmp/mesh.stl"));
    CHECK_FALSE(editor::hasUrdfExtension("/tmp/readme.md"));
    CHECK_FALSE(editor::hasUrdfExtension("no_extension"));
}

TEST_CASE("editor recent files: deduplicates, orders by recency, and caps size") {
    std::vector<std::string> recent;
    editor::addRecentFile(recent, "/tmp/a.urdf", 3);
    editor::addRecentFile(recent, "/tmp/b.urdf", 3);
    editor::addRecentFile(recent, "/tmp/c.urdf", 3);
    REQUIRE(recent.size() == 3);
    CHECK(recent[0] == editor::normalizeRecentPath("/tmp/c.urdf"));
    CHECK(recent[2] == editor::normalizeRecentPath("/tmp/a.urdf"));

    // Re-adding an existing entry moves it to front without growing the list.
    editor::addRecentFile(recent, "/tmp/a.urdf", 3);
    REQUIRE(recent.size() == 3);
    CHECK(recent[0] == editor::normalizeRecentPath("/tmp/a.urdf"));
    CHECK(recent[1] == editor::normalizeRecentPath("/tmp/c.urdf"));

    // Adding a 4th distinct file drops the oldest entry.
    editor::addRecentFile(recent, "/tmp/d.urdf", 3);
    REQUIRE(recent.size() == 3);
    CHECK(recent[0] == editor::normalizeRecentPath("/tmp/d.urdf"));
    CHECK(recent[2] == editor::normalizeRecentPath("/tmp/c.urdf"));
}

TEST_CASE("editor recent files: save and load round-trip on disk") {
    const std::filesystem::path tmp_dir =
        std::filesystem::temp_directory_path() / "urdf_editor_recent_test";
    const std::filesystem::path storage = tmp_dir / "nested" / "recent.txt";
    std::error_code ec;
    std::filesystem::remove_all(tmp_dir, ec);

    const std::vector<std::string> saved = {editor::normalizeRecentPath("/path/one.urdf"),
                                            editor::normalizeRecentPath("/path/two.urdf")};
    REQUIRE(editor::saveRecentFiles(storage, saved));

    const std::vector<std::string> loaded = editor::loadRecentFiles(storage);
    CHECK(loaded == saved);

    // Loading a non-existent path safely returns empty.
    CHECK(editor::loadRecentFiles(tmp_dir / "missing.txt").empty());

    // Paths containing newlines or CR are rejected to protect recent.txt format.
    std::vector<std::string> bad_list;
    editor::addRecentFile(bad_list, "/tmp/good.urdf");
    editor::addRecentFile(bad_list, "/tmp/bad\nline.urdf");
    editor::addRecentFile(bad_list, "/tmp/bad\rline.urdf");
    CHECK(bad_list.size() == 1);

    // Loading deduplicates unnormalized paths and strips CRLF / empty lines.
    const std::filesystem::path crlf_file = tmp_dir / "crlf.txt";
    {
        std::ofstream out(crlf_file, std::ios::binary);
        out << "\r\n/path/./one.urdf\r\n/path/one.urdf\r\n/path/two.urdf\r\n";
    }
    const std::vector<std::string> parsed = editor::loadRecentFiles(crlf_file, 2);
    REQUIRE(parsed.size() == 2);
    CHECK(parsed[0] == editor::normalizeRecentPath("/path/one.urdf"));
    CHECK(parsed[1] == editor::normalizeRecentPath("/path/two.urdf"));

    std::filesystem::remove_all(tmp_dir, ec);
}

TEST_CASE("editor angle display unit conversion round-trips cleanly") {
    CHECK(editor::radiansToDisplayAngle(PI * 0.5F, false) == doctest::Approx(PI * 0.5F));
    CHECK(editor::radiansToDisplayAngle(PI * 0.5F, true) == doctest::Approx(90.0F));
    CHECK(editor::displayAngleToRadians(180.0F, true) == doctest::Approx(PI));
    CHECK(editor::displayAngleToRadians(1.25F, false) == doctest::Approx(1.25F));

    const Vector3 rpy{PI * 0.25F, -PI * 0.5F, PI};
    const Vector3 deg = editor::radiansToDisplayAngles(rpy, true);
    CHECK(deg.x == doctest::Approx(45.0F));
    CHECK(deg.y == doctest::Approx(-90.0F));
    CHECK(deg.z == doctest::Approx(180.0F));

    const Vector3 back = editor::displayAnglesToRadians(deg, true);
    CHECK(back.x == doctest::Approx(rpy.x));
    CHECK(back.y == doctest::Approx(rpy.y));
    CHECK(back.z == doctest::Approx(rpy.z));
}

TEST_CASE("editor joint pose capture, apply, YAML round-trip, and sweep math") {
    const std::string xml = R"(
        <robot name="pose_bot">
            <link name="base"/>
            <link name="arm"/>
            <link name="finger"/>
            <link name="fixed_tip"/>
            <joint name="shoulder" type="revolute">
                <parent link="base"/><child link="arm"/>
                <limit lower="-1.0" upper="1.0" effort="10" velocity="1"/>
            </joint>
            <joint name="mimic_finger" type="revolute">
                <parent link="arm"/><child link="finger"/>
                <limit lower="-2.0" upper="2.0" effort="10" velocity="1"/>
                <mimic joint="shoulder" multiplier="0.5" offset="0.1"/>
            </joint>
            <joint name="tip_fixed" type="fixed">
                <parent link="arm"/><child link="fixed_tip"/>
            </joint>
        </robot>
    )";
    auto res = urdf::buildRobotFromString(xml);
    REQUIRE(res.ok());
    auto robot = *res.value;

    // Set shoulder to 0.5, capture should include only articulated non-mimic joints.
    const std::map<std::string, float> input{
        {"shoulder", 0.5F}, {"mimic_finger", 1.5F}, {"tip_fixed", 0.2F}, {"unknown", 0.3F}};
    CHECK(editor::applyJointPositions(*robot, input, true) == 1);
    const auto captured = editor::captureJointPositions(*robot);
    REQUIRE(captured.size() == 1);
    CHECK(captured.at("shoulder") == doctest::Approx(0.5F));

    // Clamping to revolute limits works when enabled.
    CHECK(editor::applyJointPositions(*robot, {{"shoulder", 5.0F}}, true) == 1);
    CHECK(editor::captureJointPositions(*robot).at("shoulder") == doctest::Approx(1.0F));

    // YAML round-trip including UTF-8 BOM, comments, special characters (#, :, leading -),
    // quotes, list prefix, and invalid lines.
    const std::map<std::string, float> special_pose{
        {"shoulder", 0.75F}, {"wrist", -0.25F}, {"arm#1", 0.33333334F}, {"-lead", -0.5F}};
    const std::string yaml = editor::formatJointPositionsYaml(special_pose);
    const auto parsed = editor::parseJointPositionsYaml(
        "\xEF\xBB\xBF"
        "\"arm:base\": 0.5\n# header comment\n" +
        yaml + "- 'elbow': 1.25 # trailing\nbad_line\nnan_joint: nan\n");
    REQUIRE(parsed.size() == 6);
    CHECK(parsed.at("arm:base") == doctest::Approx(0.5F));
    CHECK(parsed.at("shoulder") == doctest::Approx(0.75F));
    CHECK(parsed.at("wrist") == doctest::Approx(-0.25F));
    CHECK(parsed.at("arm#1") == doctest::Approx(0.33333334F));
    CHECK(parsed.at("-lead") == doctest::Approx(-0.5F));
    CHECK(parsed.at("elbow") == doctest::Approx(1.25F));

    // Sweep midpoint and extrema.
    CHECK(editor::evaluateJointSweepPosition(-1.0F, 3.0F, 0.0F) == doctest::Approx(1.0F));
    CHECK(editor::evaluateJointSweepPosition(-1.0F, 3.0F, PI * 0.5F) == doctest::Approx(3.0F));
    CHECK(editor::evaluateJointSweepPosition(-1.0F, 3.0F, -PI * 0.5F) == doctest::Approx(-1.0F));

    // Nonexistent mtime query safely returns nullopt.
    CHECK_FALSE(editor::queryFileMtime("/nonexistent_urdf_editor_mtime_check.urdf").has_value());
}

TEST_CASE("editor::jointMotionRange handles locked, normal, continuous, and invalid limits") {
    // Locked revolute joint (lower == upper) stays locked at that value.
    urdf::Joint locked_rev("j_locked", "a", "b", "revolute");
    locked_rev.limit = urdf::Limit{0.5F, 0.5F, 10.0F, 1.0F};
    const auto r_locked = editor::jointMotionRange(locked_rev);
    CHECK(r_locked.locked);
    CHECK(r_locked.min == doctest::Approx(0.5F));
    CHECK(r_locked.max == doctest::Approx(0.5F));

    // Normal prismatic joint uses declared limits.
    urdf::Joint prism("j_prism", "a", "b", "prismatic");
    prism.limit = urdf::Limit{-0.25F, 0.75F, 10.0F, 1.0F};
    const auto r_prism = editor::jointMotionRange(prism);
    CHECK_FALSE(r_prism.locked);
    CHECK(r_prism.min == doctest::Approx(-0.25F));
    CHECK(r_prism.max == doctest::Approx(0.75F));

    // Continuous joint ignores limits and defaults to [-PI, PI].
    urdf::Joint cont("j_cont", "a", "b", "continuous");
    cont.limit = urdf::Limit{0.0F, 0.0F, 10.0F, 1.0F};
    const auto r_cont = editor::jointMotionRange(cont);
    CHECK_FALSE(r_cont.locked);
    CHECK(r_cont.min == doctest::Approx(-PI));
    CHECK(r_cont.max == doctest::Approx(PI));

    // Reversed limits fall back to default range (not locked).
    urdf::Joint reversed("j_rev_bad", "a", "b", "prismatic");
    reversed.limit = urdf::Limit{2.0F, -2.0F, 10.0F, 1.0F};
    const auto r_bad = editor::jointMotionRange(reversed, 1.5F);
    CHECK_FALSE(r_bad.locked);
    CHECK(r_bad.min == doctest::Approx(-1.5F));
    CHECK(r_bad.max == doctest::Approx(1.5F));
}

TEST_CASE("editor::robotContainsNode and isOriginRefValidForNode reconcile detached tree state") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base"), nullptr);
    auto arm = std::make_shared<urdf::LinkNode>(urdf::Link("arm"), nullptr);
    auto joint =
        std::make_shared<urdf::JointNode>(urdf::Joint("j1", "base", "arm", "fixed"), root, arm);
    arm->parent = joint;
    root->children.push_back(joint);

    auto orphan = std::make_shared<urdf::LinkNode>(urdf::Link("orphan"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);

    CHECK(editor::robotContainsNode(*robot, root));
    CHECK(editor::robotContainsNode(*robot, joint));
    CHECK(editor::robotContainsNode(*robot, arm));
    CHECK_FALSE(editor::robotContainsNode(*robot, orphan));
    CHECK_FALSE(editor::robotContainsNode(*robot, nullptr));

    // Detaching joint removes both the joint and its child subtree from membership.
    root->children.clear();
    CHECK(editor::robotContainsNode(*robot, root));
    CHECK_FALSE(editor::robotContainsNode(*robot, joint));
    CHECK_FALSE(editor::robotContainsNode(*robot, arm));

    // OriginRef validation tracks visual/collision bounds and inertial presence.
    urdf::OriginRef vis_ref{urdf::OriginRef::Kind::kVisual, 0};
    urdf::OriginRef col_ref{urdf::OriginRef::Kind::kCollision, 0};
    urdf::OriginRef in_ref{urdf::OriginRef::Kind::kInertial, 0};
    CHECK_FALSE(editor::isOriginRefValidForNode(root, vis_ref));
    CHECK_FALSE(editor::isOriginRefValidForNode(root, col_ref));
    CHECK_FALSE(editor::isOriginRefValidForNode(root, in_ref));
    CHECK_FALSE(editor::isOriginRefValidForNode(joint, vis_ref));

    root->link.visual.emplace_back();
    root->link.collision.emplace_back();
    root->link.inertial = urdf::Inertial{};
    CHECK(editor::isOriginRefValidForNode(root, vis_ref));
    CHECK(editor::isOriginRefValidForNode(root, col_ref));
    CHECK(editor::isOriginRefValidForNode(root, in_ref));

    root->link.visual.clear();
    root->link.collision.clear();
    root->link.inertial.reset();
    CHECK_FALSE(editor::isOriginRefValidForNode(root, vis_ref));
    CHECK_FALSE(editor::isOriginRefValidForNode(root, col_ref));
    CHECK_FALSE(editor::isOriginRefValidForNode(root, in_ref));
}
