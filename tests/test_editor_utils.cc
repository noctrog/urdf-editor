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
