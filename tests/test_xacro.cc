#include <doctest/doctest.h>
#include <editor_utils.h>
#include <robot.h>
#include <xacro.h>

#include <filesystem>
#include <fstream>
#include <string>

#ifndef _WIN32
#include <sys/stat.h>
#endif

namespace {

struct ScopedTempDir {
    std::filesystem::path dir;
    explicit ScopedTempDir(const std::string& name)
        : dir(std::filesystem::temp_directory_path() / name) {
        std::error_code ec;
        std::filesystem::remove_all(dir, ec);
        std::filesystem::create_directories(dir, ec);
    }
    ~ScopedTempDir() {
        std::error_code ec;
        std::filesystem::remove_all(dir, ec);
    }
};

}  // namespace

TEST_CASE("editor::isXacroPath and hasUrdfExtension recognize .xacro files") {
    CHECK(editor::isXacroPath("/tmp/bot.xacro"));
    CHECK(editor::isXacroPath("/tmp/bot.urdf.xacro"));
    CHECK(editor::isXacroPath("/tmp/BOT.XACRO"));
    CHECK_FALSE(editor::isXacroPath("/tmp/bot.urdf"));
    CHECK_FALSE(editor::isXacroPath("/tmp/bot.xml"));

    CHECK(editor::hasUrdfExtension("/tmp/bot.urdf.xacro"));
    CHECK(editor::hasUrdfExtension("/tmp/bot.xacro"));
}

TEST_CASE("urdf::parseXacroArgs extracts unique xacro:arg declarations in order") {
    ScopedTempDir tmp("urdf_editor_test_xacro_args");
    const auto xacro_file = tmp.dir / "sample.urdf.xacro";
    {
        std::ofstream out(xacro_file);
        out << R"(<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="demo">
  <xacro:arg name="prefix" default="left_"/>
  <xacro:arg name="use_sim" default="true"/>
  <xacro:arg name="prefix" default="ignored_dup"/>
  <xacro:arg name="empty_default"/>
  <link name="base_link"/>
</robot>
)";
    }

    const auto args = urdf::parseXacroArgs(xacro_file.string());
    REQUIRE(args.size() == 3);
    CHECK(args[0].name == "prefix");
    CHECK(args[0].default_value == "left_");
    CHECK(args[0].has_default);
    CHECK(args[1].name == "use_sim");
    CHECK(args[1].default_value == "true");
    CHECK(args[1].has_default);
    CHECK(args[2].name == "empty_default");
    CHECK(args[2].default_value.empty());
    CHECK_FALSE(args[2].has_default);

    // Missing file safely returns empty.
    CHECK(urdf::parseXacroArgs((tmp.dir / "missing.xacro").string()).empty());
}

TEST_CASE("urdf::expandXacroFile reports missing file and missing executable cleanly") {
    CHECK_FALSE(urdf::xacroInstallHint().empty());
    CHECK_FALSE(urdf::xacroInstallCommand().empty());

    ScopedTempDir tmp("urdf_editor_test_xacro_missing");
    const auto missing = tmp.dir / "does_not_exist.xacro";
    const auto res_file = urdf::expandXacroFile(missing.string());
    CHECK_FALSE(res_file.ok);
    CHECK_FALSE(res_file.executable_not_found);

    const auto existing = tmp.dir / "bot.urdf.xacro";
    {
        std::ofstream out(existing);
        out << "<robot name='bot'><link name='base'/></robot>\n";
    }
    const auto res_exe =
        urdf::expandXacroFile(existing.string(), {}, "urdf_editor_nonexistent_xacro_binary_xyz");
    CHECK_FALSE(res_exe.ok);
    CHECK(res_exe.executable_not_found);
    CHECK(res_exe.error.find("xacro") != std::string::npos);
}

#ifndef _WIN32
TEST_CASE("urdf::expandXacroFile expands via executable, passes args safely, and captures stderr") {
    ScopedTempDir tmp("urdf_editor_test_xacro_exec");
    const auto xacro_file = tmp.dir / "my robot.urdf.xacro";
    {
        std::ofstream out(xacro_file);
        out << "<robot name='stub'/>\n";
    }

    // Mock xacro executable that verifies spaced path + verbatim arg passing and ignores flag-like
    // invalid arg names.
    const auto mock_ok = tmp.dir / "mock_xacro.sh";
    {
        std::ofstream out(mock_ok);
        out << "#!/bin/sh\n"
            << "if [ ! -f \"$1\" ]; then echo \"missing input\" >&2; exit 2; fi\n"
            << "if [ \"$#\" -ne 2 ]; then echo \"unexpected arg count: $#\" >&2; exit 3; fi\n"
            << "if [ \"$2\" != \"prefix:=a b\" ]; then echo \"bad arg: $2\" >&2; exit 4; fi\n"
            << "echo '<robot name=\"expanded_bot\"><link name=\"base_link\"/></robot>'\n";
    }
    REQUIRE(chmod(mock_ok.c_str(), 0755) == 0);

    const auto res = urdf::expandXacroFile(xacro_file.string(),
                                           {{"prefix", "a b"}, {"-o", "evil"}, {"bad:=name", "1"}},
                                           mock_ok.string());
    REQUIRE(res.ok);
    CHECK_FALSE(res.executable_not_found);
    auto parsed = urdf::buildRobotFromString(res.xml, tmp.dir.string());
    REQUIRE(parsed.ok());
    CHECK((*parsed.value)->getName() == "expanded_bot");

    // Failing executable propagates stderr cleanly.
    const auto mock_fail = tmp.dir / "mock_fail.sh";
    {
        std::ofstream out(mock_fail);
        out << "#!/bin/sh\n"
            << "echo 'undefined macro: foo' >&2\n"
            << "exit 1\n";
    }
    REQUIRE(chmod(mock_fail.c_str(), 0755) == 0);

    const auto fail_res = urdf::expandXacroFile(xacro_file.string(), {}, mock_fail.string());
    CHECK_FALSE(fail_res.ok);
    CHECK_FALSE(fail_res.executable_not_found);
    CHECK(fail_res.error.find("undefined macro: foo") != std::string::npos);

    // Exit 0 with empty stdout must be reported as an error rather than empty XML.
    const auto mock_empty = tmp.dir / "mock_empty.sh";
    {
        std::ofstream out(mock_empty);
        out << "#!/bin/sh\nexit 0\n";
    }
    REQUIRE(chmod(mock_empty.c_str(), 0755) == 0);
    const auto empty_res = urdf::expandXacroFile(xacro_file.string(), {}, mock_empty.string());
    CHECK_FALSE(empty_res.ok);
    CHECK_FALSE(empty_res.executable_not_found);
    CHECK(empty_res.error.find("empty") != std::string::npos);

    // Missing non-xacro Python dependency must surface as a real error, not executable_not_found.
    const auto mock_dep = tmp.dir / "mock_dep.sh";
    {
        std::ofstream out(mock_dep);
        out << "#!/bin/sh\necho \"ModuleNotFoundError: No module named 'yaml'\" >&2\nexit 1\n";
    }
    REQUIRE(chmod(mock_dep.c_str(), 0755) == 0);
    const auto dep_res = urdf::expandXacroFile(xacro_file.string(), {}, mock_dep.string());
    CHECK_FALSE(dep_res.ok);
    CHECK_FALSE(dep_res.executable_not_found);
    CHECK(dep_res.error.find("yaml") != std::string::npos);
}
#endif
