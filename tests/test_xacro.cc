#include <doctest/doctest.h>
#include <editor_utils.h>
#include <robot.h>
#include <xacro.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>
#include <utility>

#ifndef _WIN32
#include <signal.h>
#include <stdlib.h>
#include <sys/stat.h>
#endif

namespace {

struct ScopedTempDir {
    std::filesystem::path dir;
    bool owned = false;

    explicit ScopedTempDir(const std::string& prefix) {
        static std::atomic<uint64_t> counter{0};
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        const std::filesystem::path base = std::filesystem::temp_directory_path();
        for (int attempt = 0; attempt < 32; ++attempt) {
            const std::filesystem::path candidate =
                base / (prefix + "_" + std::to_string(stamp) + "_" + std::to_string(++counter));
            std::error_code ec;
            if (std::filesystem::create_directory(candidate, ec) && !ec) {
                dir = candidate;
                owned = true;
                break;
            }
        }
        REQUIRE(owned);
    }

    ~ScopedTempDir() {
        if (owned) {
            std::error_code ec;
            std::filesystem::remove_all(dir, ec);
        }
    }

    ScopedTempDir(const ScopedTempDir&) = delete;
    ScopedTempDir& operator=(const ScopedTempDir&) = delete;
};

#ifndef _WIN32
struct ScopedEnvVar {
    std::string name;
    std::optional<std::string> original;

    ScopedEnvVar(std::string var_name, const std::string& new_value) : name(std::move(var_name)) {
        if (const char* current = std::getenv(name.c_str())) {
            original = current;
        }
        REQUIRE(setenv(name.c_str(), new_value.c_str(), 1) == 0);
    }

    ~ScopedEnvVar() {
        if (original.has_value()) {
            CHECK(setenv(name.c_str(), original->c_str(), 1) == 0);
        } else {
            CHECK(unsetenv(name.c_str()) == 0);
        }
    }

    ScopedEnvVar(const ScopedEnvVar&) = delete;
    ScopedEnvVar& operator=(const ScopedEnvVar&) = delete;
};

void writeExecutableScript(const std::filesystem::path& script_path, const std::string& body) {
    {
        std::ofstream out(script_path);
        REQUIRE(out.good());
        out << body;
    }
    REQUIRE(chmod(script_path.c_str(), 0755) == 0);
}
#endif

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

TEST_CASE(
    "urdf::parseXacroArgs handles comments, malformed XML, includes, nesting, and empty defaults") {
    ScopedTempDir tmp("urdf_editor_test_xacro_args_edges");

    CHECK(urdf::parseXacroArgs("").empty());
    CHECK(urdf::parseXacroArgs(tmp.dir.string()).empty());

    const auto malformed = tmp.dir / "malformed.xacro";
    {
        std::ofstream out(malformed);
        out << "<robot><xacro:arg name=\"broken\" default=\"1\"";
    }
    CHECK(urdf::parseXacroArgs(malformed.string()).empty());

    const auto no_args = tmp.dir / "plain.urdf.xacro";
    {
        std::ofstream out(no_args);
        out << "<?xml version=\"1.0\"?><robot name=\"plain\"><link name=\"base\"/></robot>\n";
    }
    CHECK(urdf::parseXacroArgs(no_args.string()).empty());

    // parseXacroArgs scans only the target file, not <xacro:include> targets.
    const auto included = tmp.dir / "sub.xacro";
    {
        std::ofstream out(included);
        out << R"(<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:arg name="included_only" default="99"/>
</robot>
)";
    }

    const auto complex_file = tmp.dir / "complex.urdf.xacro";
    {
        std::ofstream out(complex_file);
        out << R"(<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="complex">
  <!-- <xacro:arg name="commented_out" default="ignored"/> -->
  <xacro:include filename="sub.xacro"/>
  <xacro:arg default="missing_name_attr"/>
  <xacro:arg name="" default="empty_name_attr"/>
  <xacro:arg name="explicit_empty" default=""/>
  <xacro:if value="true">
    <xacro:arg name="nested_arg" default="42"/>
    <xacro:arg name="explicit_empty" default="dup_ignored"/>
  </xacro:if>
  <xacro:macro name="arm">
    <xacro:arg name="macro_arg"/>
    <xacro:arg name="nested_arg" default="second_dup"/>
  </xacro:macro>
  <link name="base_link"/>
</robot>
)";
    }

    const auto parsed = urdf::parseXacroArgs(complex_file.string());
    REQUIRE(parsed.size() == 3);

    CHECK(parsed[0].name == "explicit_empty");
    CHECK(parsed[0].default_value.empty());
    CHECK(parsed[0].has_default);

    CHECK(parsed[1].name == "nested_arg");
    CHECK(parsed[1].default_value == "42");
    CHECK(parsed[1].has_default);

    CHECK(parsed[2].name == "macro_arg");
    CHECK(parsed[2].default_value.empty());
    CHECK_FALSE(parsed[2].has_default);
}

TEST_CASE("urdf::expandXacroFile rejects empty and directory input paths") {
    ScopedTempDir tmp("urdf_editor_test_xacro_bad_input");

    const auto empty_path_res = urdf::expandXacroFile("");
    CHECK_FALSE(empty_path_res.ok);
    CHECK_FALSE(empty_path_res.executable_not_found);
    CHECK(empty_path_res.error.find("not found") != std::string::npos);

    const auto dir_path_res = urdf::expandXacroFile(tmp.dir.string());
    CHECK_FALSE(dir_path_res.ok);
    CHECK_FALSE(dir_path_res.executable_not_found);
    CHECK(dir_path_res.error.find("not found") != std::string::npos);
}

#ifndef _WIN32
TEST_CASE(
    "urdf::expandXacroFile handles arg filtering, empty stderr, large output, spawn errors, and "
    "signals") {
    ScopedTempDir tmp("urdf_editor_test_xacro_errors");
    const auto xacro_file = tmp.dir / "bot.urdf.xacro";
    {
        std::ofstream out(xacro_file);
        out << "<robot name='stub'><link name='base'/></robot>\n";
    }

    const auto mock_filter = tmp.dir / "mock_filter.sh";
    writeExecutableScript(
        mock_filter,
        "#!/bin/sh\n"
        "if [ \"$#\" -ne 2 ]; then echo \"bad count: $#\" >&2; exit 2; fi\n"
        "if [ \"$2\" != \"empty_val:=\" ]; then echo \"bad arg: $2\" >&2; exit 3; fi\n"
        "echo '<robot name=\"filtered\"><link name=\"base\"/></robot>'\n");
    const auto filter_res = urdf::expandXacroFile(
        xacro_file.string(),
        {{"", "skip_empty_key"}, {"--inorder", "1"}, {"bad:=k", "2"}, {"empty_val", ""}},
        mock_filter.string());
    REQUIRE(filter_res.ok);
    CHECK(filter_res.xml.find("filtered") != std::string::npos);

    const auto mock_ws = tmp.dir / "mock_ws.sh";
    writeExecutableScript(mock_ws, "#!/bin/sh\necho '   '\necho ''\nexit 0\n");
    const auto ws_res = urdf::expandXacroFile(xacro_file.string(), {}, mock_ws.string());
    CHECK_FALSE(ws_res.ok);
    CHECK_FALSE(ws_res.executable_not_found);
    CHECK(ws_res.error.find("empty") != std::string::npos);

    const auto mock_silent_fail = tmp.dir / "mock_silent_fail.sh";
    writeExecutableScript(mock_silent_fail, "#!/bin/sh\nexit 7\n");
    const auto silent_res =
        urdf::expandXacroFile(xacro_file.string(), {}, mock_silent_fail.string());
    CHECK_FALSE(silent_res.ok);
    CHECK_FALSE(silent_res.executable_not_found);
    CHECK(silent_res.error == "xacro exited with code 7.");

    const auto mock_padded_err = tmp.dir / "mock_padded_err.sh";
    writeExecutableScript(mock_padded_err,
                          "#!/bin/sh\necho '   padded stderr error   ' >&2\nexit 3\n");
    const auto padded_res =
        urdf::expandXacroFile(xacro_file.string(), {}, mock_padded_err.string());
    CHECK_FALSE(padded_res.ok);
    CHECK_FALSE(padded_res.executable_not_found);
    CHECK(padded_res.error == "xacro failed (exit code 3):\npadded stderr error");

    // Emit >70 KiB interleaved on BOTH stdout and stderr (exceeding typical 64 KiB OS pipe
    // buffers on both streams) to verify concurrent pipe draining doesn't deadlock.
    const auto mock_large = tmp.dir / "mock_large.sh";
    writeExecutableScript(
        mock_large,
        "#!/bin/sh\n"
        "chunk='0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef'\n"
        "chunk=\"$chunk$chunk$chunk$chunk$chunk$chunk$chunk$chunk$chunk$chunk$chunk$chunk$chunk$"
        "chunk$chunk$chunk\"\n"
        "echo '<robot name=\"large_bot\">'\n"
        "i=0\n"
        "while [ $i -lt 80 ]; do\n"
        "  printf 'stderr_pad_%s\\n' \"$chunk\" >&2\n"
        "  printf '<!-- %s -->\\n' \"$chunk\"\n"
        "  i=$((i + 1))\n"
        "done\n"
        "echo '<link name=\"base_link\"/></robot>'\n");
    const auto large_res = urdf::expandXacroFile(xacro_file.string(), {}, mock_large.string());
    REQUIRE(large_res.ok);
    CHECK(large_res.xml.size() > 75000);
    auto large_parsed = urdf::buildRobotFromString(large_res.xml, tmp.dir.string());
    REQUIRE(large_parsed.ok());
    CHECK((*large_parsed.value)->getName() == "large_bot");

    const auto noexec = tmp.dir / "not_executable.sh";
    {
        std::ofstream out(noexec);
        out << "#!/bin/sh\necho hi\n";
    }
    REQUIRE(chmod(noexec.c_str(), 0644) == 0);
    const auto noexec_res = urdf::expandXacroFile(xacro_file.string(), {}, noexec.string());
    CHECK_FALSE(noexec_res.ok);
    CHECK_FALSE(noexec_res.executable_not_found);
    CHECK(noexec_res.error.find("Failed to execute") != std::string::npos);

    const auto dir_exe_res = urdf::expandXacroFile(xacro_file.string(), {}, tmp.dir.string());
    CHECK_FALSE(dir_exe_res.ok);
    CHECK_FALSE(dir_exe_res.executable_not_found);
    CHECK(dir_exe_res.error.find("Failed to execute") != std::string::npos);

    const auto mock_sig = tmp.dir / "mock_sig.sh";
    writeExecutableScript(mock_sig, "#!/bin/sh\nkill -9 $$\n");
    const auto sig_res = urdf::expandXacroFile(xacro_file.string(), {}, mock_sig.string());
    CHECK_FALSE(sig_res.ok);
    CHECK_FALSE(sig_res.executable_not_found);
    CHECK(sig_res.error == "xacro exited with code " + std::to_string(128 + SIGKILL) + ".");

    const auto empty_exe_res = urdf::expandXacroFile(xacro_file.string(), {}, "");
    CHECK_FALSE(empty_exe_res.ok);
    CHECK(empty_exe_res.executable_not_found);
    CHECK(empty_exe_res.error == urdf::xacroInstallHint());
}

TEST_CASE("urdf::expandXacroFile resolves PATH and falls back to python3 -m xacro") {
    ScopedTempDir tmp("urdf_editor_test_xacro_path_fallback");
    const auto xacro_file = tmp.dir / "bot.urdf.xacro";
    {
        std::ofstream out(xacro_file);
        out << "<robot name='stub'><link name='base'/></robot>\n";
    }

    {
        const auto bin_dir = tmp.dir / "bin_direct";
        std::filesystem::create_directories(bin_dir);
        writeExecutableScript(
            bin_dir / "xacro",
            "#!/bin/sh\n"
            "if [ \"$#\" -ne 2 ] || [ \"$2\" != \"side:=left\" ]; then exit 4; fi\n"
            "echo '<robot name=\"direct_xacro\"><link name=\"base\"/></robot>'\n");

        ScopedEnvVar path_guard("PATH", bin_dir.string());
        const auto res = urdf::expandXacroFile(xacro_file.string(), {{"side", "left"}});
        REQUIRE(res.ok);
        CHECK_FALSE(res.executable_not_found);
        auto parsed = urdf::buildRobotFromString(res.xml, tmp.dir.string());
        REQUIRE(parsed.ok());
        CHECK((*parsed.value)->getName() == "direct_xacro");
    }

    {
        const auto empty_bin = tmp.dir / "bin_empty";
        std::filesystem::create_directories(empty_bin);

        ScopedEnvVar path_guard("PATH", empty_bin.string());
        const auto res = urdf::expandXacroFile(xacro_file.string());
        CHECK_FALSE(res.ok);
        CHECK(res.executable_not_found);
        CHECK(res.error == urdf::xacroInstallHint());
    }

    {
        const auto bin_dir = tmp.dir / "bin_py_nomod_quoted";
        std::filesystem::create_directories(bin_dir);
        writeExecutableScript(bin_dir / "python3",
                              "#!/bin/sh\n"
                              "echo \"/usr/bin/python3: No module named 'xacro'\" >&2\n"
                              "exit 1\n");

        ScopedEnvVar path_guard("PATH", bin_dir.string());
        const auto res = urdf::expandXacroFile(xacro_file.string());
        CHECK_FALSE(res.ok);
        CHECK(res.executable_not_found);
        CHECK(res.error == urdf::xacroInstallHint());
    }

    {
        const auto bin_dir = tmp.dir / "bin_py_nomod_unquoted";
        std::filesystem::create_directories(bin_dir);
        writeExecutableScript(bin_dir / "python3",
                              "#!/bin/sh\n"
                              "echo 'No module named xacro' >&2\n"
                              "exit 1\n");

        ScopedEnvVar path_guard("PATH", bin_dir.string());
        const auto res = urdf::expandXacroFile(xacro_file.string());
        CHECK_FALSE(res.ok);
        CHECK(res.executable_not_found);
        CHECK(res.error == urdf::xacroInstallHint());
    }

    {
        const auto bin_dir = tmp.dir / "bin_py_err";
        std::filesystem::create_directories(bin_dir);
        writeExecutableScript(bin_dir / "python3",
                              "#!/bin/sh\n"
                              "echo 'XacroException: undefined property foo' >&2\n"
                              "exit 2\n");

        ScopedEnvVar path_guard("PATH", bin_dir.string());
        const auto res = urdf::expandXacroFile(xacro_file.string());
        CHECK_FALSE(res.ok);
        CHECK_FALSE(res.executable_not_found);
        CHECK(res.error.find("exit code 2") != std::string::npos);
        CHECK(res.error.find("undefined property foo") != std::string::npos);
    }

    {
        const auto bin_dir = tmp.dir / "bin_py_ok";
        std::filesystem::create_directories(bin_dir);
        writeExecutableScript(
            bin_dir / "python3",
            "#!/bin/sh\n"
            "if [ \"$1\" != \"-m\" ] || [ \"$2\" != \"xacro\" ]; then echo 'bad mod' >&2; exit 2; "
            "fi\n"
            "if [ ! -f \"$3\" ]; then echo 'missing file' >&2; exit 3; fi\n"
            "if [ \"$4\" != \"arm:=right\" ]; then echo \"bad arg: $4\" >&2; exit 4; fi\n"
            "echo '<robot name=\"fallback_bot\"><link name=\"base_link\"/></robot>'\n");

        ScopedEnvVar path_guard("PATH", bin_dir.string());
        const auto res = urdf::expandXacroFile(xacro_file.string(), {{"arm", "right"}});
        REQUIRE(res.ok);
        CHECK_FALSE(res.executable_not_found);
        auto parsed = urdf::buildRobotFromString(res.xml, tmp.dir.string());
        REQUIRE(parsed.ok());
        CHECK((*parsed.value)->getName() == "fallback_bot");
    }
}
#endif
