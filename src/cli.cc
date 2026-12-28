#include <agent_ipc.h>
#include <agent_protocol.h>
#include <cli.h>
#include <command.h>
#include <editor_utils.h>
#include <embedded_skill.h>
#include <fmt/format.h>
#include <robot.h>
#include <scene_renderer.h>
#include <xacro.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <climits>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <loguru.hpp>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace cli {

using json = nlohmann::json;

namespace {

// Parses a loguru verbosity token such as "INFO", "WARNING", "OFF", or an integer ("2", "-1").
std::optional<loguru::Verbosity> parseVerbosityToken(const std::string& token) {
    if (token.empty()) return std::nullopt;
    const loguru::Verbosity named = loguru::get_verbosity_from_name(token.c_str());
    if (named != loguru::Verbosity_INVALID) {
        return named;
    }
    char* end = nullptr;
    errno = 0;
    const long num = std::strtol(token.c_str(), &end, 10);
    if (errno != ERANGE && end != token.c_str() && *end == '\0' && num >= loguru::Verbosity_OFF &&
        num <= loguru::Verbosity_MAX) {
        return static_cast<loguru::Verbosity>(num);
    }
    return std::nullopt;
}

// Returns true if token names a supported headless or live CLI subcommand.
bool isKnownSubcommand(const std::string& token) {
    static const std::set<std::string> kSubcommands = {
        "capabilities",    "live",           "skill",           "tree",
        "get-robot",       "get-link",       "get-joint",       "get-materials",
        "get-pose",        "get-transform",  "bounds",          "validate",
        "stats",           "self-collision", "export-urdf",     "rename-robot",
        "add-joint",       "delete-link",    "delete-joint",    "reparent-joint",
        "rename-link",     "rename-joint",   "clone-subtree",   "mirror-subtree",
        "update-link",     "update-joint",   "compute-inertia", "fit-collision",
        "add-compound",    "material-add",   "material-update", "material-rename",
        "material-delete", "set-pose",       "render",          "batch",
        "request",
    };
    return kSubcommands.count(token) > 0;
}

// Returns true if cmd mutates the robot and unconditionally requires a headless persistence
// target (-o, --in-place, or --dry-run).
bool isMutatingSubcommand(const std::string& cmd) {
    if (!agent::isMutatingCommand(cmd)) return false;
    // Session/view commands and preview-by-default commands do not unconditionally write URDF.
    static const std::set<std::string> kNonUnconditionalHeadlessWrite = {
        "new",           "open",     "reload", "save", "undo", "redo", "compute-inertia",
        "fit-collision", "set-pose", "select",
    };
    return kNonUnconditionalHeadlessWrite.count(cmd) == 0;
}

// Returns the operand arity (0 or 1) for command-specific flags so pass-1 headless option
// splitting never mistakes a flag's value (e.g. `--link base_link`) for the input URDF path.
int commandOptionArity(const std::string& cmd, const std::string& flag) {
    if (flag == "--focus") return (cmd == "render") ? 1 : 0;
    static const std::set<std::string> kValueFlags = {
        "--args",
        "--args-file",
        "--link",
        "--joint",
        "--links",
        "--joints",
        "--parent",
        "--name",
        "--child-link",
        "--type",
        "--old-name",
        "--new-name",
        "--axis",
        "--xyz",
        "--rpy",
        "--find",
        "--replace",
        "--mirror-mesh-scale",
        "--patch",
        "--patch-file",
        "--from",
        "--index",
        "--indices",
        "--mass-fractions",
        "--visual",
        "--replace-index",
        "--mass",
        "--shape",
        "--material",
        "--name-prefix",
        "--rgba",
        "--texture",
        "--set",
        "--yaml",
        "--steps",
        "--file",
        "--view",
        "--views",
        "--eye",
        "--target",
        "--azimuth",
        "--elevation",
        "--focus-link",
        "--focus-joint",
        "--lighting",
        "--overlays",
        "--size",
        "--margin",
        "--ortho-height",
        "--fov",
        "--bg",
        "--xacro-arg",
        "--min-tested-pairs",
    };
    return kValueFlags.count(flag) > 0 ? 1 : 0;
}

// Returns true if path ends with a case-insensitive ".urdf" or ".xml" extension.
bool isUrdfOrXmlExtension(const std::string& path) {
    std::string ext = std::filesystem::path(path).extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return ext == ".urdf" || ext == ".xml";
}

// Converts a relative path to an absolute path resolved against the CLI's current directory.
std::string makeAbsolutePath(const std::string& path) {
    if (path.empty() || path == "-") return path;
    std::error_code ec;
    const std::filesystem::path abs = std::filesystem::absolute(std::filesystem::path(path), ec);
    return ec ? path : abs.lexically_normal().string();
}

// Resolves relative/drive-relative prefixes before the first '{view}' segment so platform
// canonicalization (notably Windows GetFullPathNameW inside std::filesystem::absolute) never
// collapses '..' components across '{view}' before server-side template validation.
std::string makeAbsoluteTemplatePath(const std::string& path) {
    if (path.empty() || path == "-") return path;
    const std::filesystem::path raw(path);
    if (raw.is_absolute()) return path;

    std::filesystem::path prefix;
    std::filesystem::path suffix;
    bool in_suffix = false;
    for (const auto& part : raw) {
        if (!in_suffix && part.string().find("{view}") != std::string::npos) {
            in_suffix = true;
        }
        if (in_suffix) {
            suffix /= part;
        } else {
            prefix /= part;
        }
    }
    std::error_code ec;
    const std::filesystem::path base =
        prefix.empty() ? std::filesystem::current_path(ec) : std::filesystem::absolute(prefix, ec);
    if (ec) return path;
    return suffix.empty() ? base.string() : (base / suffix).string();
}

// Normalizes CLI-supplied relative filesystem operands inside a live request envelope (including
// nested batch steps) against the CLI's current working directory before IPC forwarding.
void normalizeLiveRequestPaths(json& obj) {
    if (!obj.is_object() || !obj.contains("cmd") || !obj["cmd"].is_string() ||
        !obj.contains("args") || !obj["args"].is_object()) {
        return;
    }
    const std::string cmd = obj["cmd"].get<std::string>();
    json& args = obj["args"];
    if ((cmd == "open" || cmd == "save") && args.contains("path") && args["path"].is_string()) {
        const std::string p = args["path"].get<std::string>();
        if (!p.empty()) args["path"] = makeAbsolutePath(p);
    } else if (cmd == "render" && args.contains("output") && args["output"].is_string()) {
        const std::string p = args["output"].get<std::string>();
        if (!p.empty()) {
            args["output"] = (p.find("{view}") != std::string::npos) ? makeAbsoluteTemplatePath(p)
                                                                     : makeAbsolutePath(p);
        }
    } else if (cmd == "export-urdf" && args.contains("target_dir") &&
               args["target_dir"].is_string()) {
        const std::string p = args["target_dir"].get<std::string>();
        if (!p.empty()) args["target_dir"] = makeAbsolutePath(p);
    } else if (cmd == "batch" && args.contains("commands") && args["commands"].is_array()) {
        for (auto& step : args["commands"]) {
            normalizeLiveRequestPaths(step);
        }
    }
}

// Returns true when val is empty or looks like another flag instead of an option operand.
bool isMissingOptionOperand(const std::string& val, bool allow_dash) {
    if (val.empty()) return true;
    if (allow_dash && val == "-") return false;
    return val[0] == '-';
}

// Flushes out and reports a write error on err if the stream failed.
int flushOutput(std::ostream& out, std::ostream& err) {
    out.flush();
    if (!out.good()) {
        err << "Error: failed to write output.\n";
        return 1;
    }
    return 0;
}

// Reads text from a file path, or from `in` (defaulting to std::cin) when path == "-".
bool readTextFromPathOrStdin(const std::string& path, std::istream* in, std::string& out_text,
                             std::string& err_msg) {
    if (path == "-") {
        std::istream& src = in ? *in : std::cin;
        std::ostringstream ss;
        ss << src.rdbuf();
        out_text = ss.str();
        return true;
    }
    std::ifstream f(path, std::ios::binary);
    if (!f.is_open()) {
        err_msg = fmt::format("Could not open '{}'.", path);
        return false;
    }
    std::ostringstream ss;
    ss << f.rdbuf();
    out_text = ss.str();
    return true;
}

// Parses a CLI JSON fragment using the exact same strict rules as the protocol dispatcher
// (no duplicate keys, bounded depth, no NUL bytes, no numeric overflow).
bool parseStrictJsonArg(const std::string& raw, const char* label, json& out, std::ostream& err) {
    std::string strict_err;
    if (!agent::validateStrictJson(raw, strict_err)) {
        err << "Error: invalid JSON in " << label << ": " << strict_err << '\n';
        return false;
    }
    try {
        out = json::parse(raw);
    } catch (const std::exception& e) {
        err << "Error: invalid JSON in " << label << ": " << e.what() << '\n';
        return false;
    }
    return true;
}

// Parses exactly expected_count comma-separated finite doubles (C locale) into a JSON array.
bool parseCsvDoubles(const std::string& s, size_t expected_count, json& out_arr) {
    std::vector<double> vals;
    std::istringstream iss(s);
    iss.imbue(std::locale::classic());
    std::string tok;
    while (std::getline(iss, tok, ',')) {
        tok = editor::trimWhitespace(tok);
        if (tok.empty()) return false;
        std::istringstream num(tok);
        num.imbue(std::locale::classic());
        double v = 0.0;
        char extra = '\0';
        if (!(num >> v) || (num >> extra) || !std::isfinite(v)) return false;
        vals.push_back(v);
    }
    if (vals.size() != expected_count) return false;
    out_arr = vals;
    return true;
}

// Parses a single finite double in the classic C locale, rejecting trailing characters.
bool parseSingleDouble(const std::string& s, double& out) {
    std::istringstream num(editor::trimWhitespace(s));
    num.imbue(std::locale::classic());
    char extra = '\0';
    return (num >> out) && !(num >> extra) && std::isfinite(out);
}

// Parses a base-10 64-bit signed integer, rejecting trailing characters and range overflow.
bool parseSingleInt64(const std::string& s, int64_t& out) {
    const std::string trimmed = editor::trimWhitespace(s);
    if (trimmed.empty()) return false;
    char* end = nullptr;
    errno = 0;
    const long long val = std::strtoll(trimmed.c_str(), &end, 10);
    if (errno == ERANGE || !end || *end != '\0') return false;
    out = static_cast<int64_t>(val);
    return true;
}

// Parses a boolean CLI flag value ("true"/"1"/"yes" or "false"/"0"/"no").
bool parseBoolFlagValue(const std::string& s, bool& out) {
    if (s == "true" || s == "1" || s == "yes") {
        out = true;
        return true;
    }
    if (s == "false" || s == "0" || s == "no") {
        out = false;
        return true;
    }
    return false;
}

// Splits a "key=value" argument, rejecting empty or flag-like keys (and ':' if reject_colon).
bool parseKeyValueArg(const std::string& kv, std::string& key, std::string& val,
                      bool reject_colon) {
    const size_t eq = kv.find('=');
    if (eq == std::string::npos || eq == 0) return false;
    key = kv.substr(0, eq);
    if (key[0] == '-' || (reject_colon && key.find(':') != std::string::npos)) return false;
    val = kv.substr(eq + 1);
    return true;
}

// Evaluates both envelope ok and semantic check predicates (validate.valid,
// self-collision.collision_free) across top-level responses and all batch steps.
bool responsePassesSemanticChecks(const json& resp) {
    if (!resp.is_object() || !resp.contains("ok") || !resp["ok"].is_boolean() ||
        !resp["ok"].get<bool>()) {
        return false;
    }
    if (!resp.contains("cmd") || !resp["cmd"].is_string() || !resp.contains("result") ||
        !resp["result"].is_object()) {
        return true;
    }
    const std::string cmd = resp["cmd"].get<std::string>();
    const json& result = resp["result"];
    auto checkOne = [](const std::string& c, const json& r) -> bool {
        if (!r.is_object()) return true;
        if (c == "validate") {
            return r.contains("valid") && r["valid"].is_boolean() && r["valid"].get<bool>();
        }
        if (c == "self-collision") {
            const bool col_free = r.contains("collision_free") &&
                                  r["collision_free"].is_boolean() &&
                                  r["collision_free"].get<bool>();
            const bool meets_min = !r.contains("meets_min_tested_pairs") ||
                                   (r["meets_min_tested_pairs"].is_boolean() &&
                                    r["meets_min_tested_pairs"].get<bool>());
            const bool meets_full =
                !r.contains("meets_full_coverage") ||
                (r["meets_full_coverage"].is_boolean() && r["meets_full_coverage"].get<bool>());
            return col_free && meets_min && meets_full;
        }
        if (c == "render") {
            return !r.contains("check_passed") ||
                   (r["check_passed"].is_boolean() && r["check_passed"].get<bool>());
        }
        return true;
    };
    if (!checkOne(cmd, result)) return false;
    if (cmd == "batch" && result.contains("steps") && result["steps"].is_array()) {
        for (const auto& step : result["steps"]) {
            if (!step.is_object()) continue;
            if (!step.contains("ok") || !step["ok"].is_boolean() || !step["ok"].get<bool>()) {
                return false;
            }
            if (step.contains("cmd") && step["cmd"].is_string() && step.contains("result")) {
                if (!checkOne(step["cmd"].get<std::string>(), step["result"])) {
                    return false;
                }
            }
        }
    }
    return true;
}

// Loads a URDF or expands a .xacro input file for headless commands; returns nullptr on failure.
urdf::RobotPtr loadRobotFromDisk(const std::string& input_file,
                                 const std::vector<std::pair<std::string, std::string>>& xacro_args,
                                 std::string& error_out) {
    if (editor::isXacroPath(input_file)) {
        const urdf::XacroResult xres = urdf::expandXacroFile(input_file, xacro_args);
        if (!xres.ok) {
            error_out = xres.error;
            return nullptr;
        }
        std::error_code dir_ec;
        const std::filesystem::path abs_in = std::filesystem::absolute(input_file, dir_ec);
        const std::string urdf_dir = (!dir_ec ? abs_in : std::filesystem::path(input_file))
                                         .parent_path()
                                         .lexically_normal()
                                         .string();
        auto res = urdf::buildRobotFromString(xres.xml, urdf_dir);
        if (!res.value) {
            error_out = res.error;
            return nullptr;
        }
        return *res.value;
    }

    auto res = urdf::buildRobot(input_file.c_str());
    if (!res.value) {
        error_out = res.error;
        return nullptr;
    }
    return *res.value;
}

// Strictly parses joint positions from a JSON object ({"j1": 0.3} or {"joints": {"j1": 0.3}})
// or flat "joint_name: value" YAML lines. Rejects malformed lines, trailing tokens, overflow, and
// duplicate keys.
bool parsePoseTextStrict(const std::string& raw_text, const std::string& source_label,
                         std::map<std::string, float>& out_map, std::string& error_out) {
    out_map.clear();
    size_t bad_off = 0;
    if (!editor::isValidUtf8WithoutNul(raw_text, bad_off)) {
        error_out = fmt::format("pose file '{}' contains invalid UTF-8 or NUL byte at offset {}.",
                                source_label, bad_off);
        return false;
    }

    std::string no_bom = raw_text;
    editor::stripUtf8Bom(no_bom);
    // Only skip RFC 8259 JSON whitespace when sniffing '{' so forbidden control chars like \v/\f
    // are still rejected by strict JSON validation instead of stripped.
    size_t first_non_json_ws = 0;
    while (first_non_json_ws < no_bom.size() &&
           (no_bom[first_non_json_ws] == ' ' || no_bom[first_non_json_ws] == '\t' ||
            no_bom[first_non_json_ws] == '\r' || no_bom[first_non_json_ws] == '\n')) {
        ++first_non_json_ws;
    }
    if (first_non_json_ws == no_bom.size()) {
        error_out = fmt::format("pose file '{}' is empty.", source_label);
        return false;
    }

    if (no_bom[first_non_json_ws] == '{') {
        std::string json_err;
        if (!agent::validateStrictJson(no_bom, json_err)) {
            error_out = fmt::format("pose file '{}' has invalid JSON: {}", source_label, json_err);
            return false;
        }
        const json parsed = json::parse(no_bom, nullptr, /*allow_exceptions=*/false);
        if (parsed.is_discarded() || !parsed.is_object()) {
            error_out = fmt::format(
                "pose file '{}' must be a JSON object mapping joint names to "
                "numbers.",
                source_label);
            return false;
        }
        const json* mapping = &parsed;
        if (parsed.contains("joints") && parsed["joints"].is_object()) {
            if (parsed.size() > 1) {
                error_out = fmt::format(
                    "pose file '{}': cannot mix top-level 'joints' object with sibling joint "
                    "keys; use either {{\"joints\": {{...}}}} or a flat {{\"joint\": value}} "
                    "object.",
                    source_label);
                return false;
            }
            mapping = &parsed["joints"];
        }
        if (mapping->empty()) {
            error_out = fmt::format("pose file '{}' contains no joint entries.", source_label);
            return false;
        }
        for (auto it = mapping->begin(); it != mapping->end(); ++it) {
            if (it.key().empty()) {
                error_out =
                    fmt::format("pose file '{}' contains an empty joint name.", source_label);
                return false;
            }
            if (!it.value().is_number()) {
                error_out =
                    fmt::format("pose file '{}': value for joint '{}' must be a finite number.",
                                source_label, it.key());
                return false;
            }
            const double d = it.value().get<double>();
            if (!std::isfinite(d) ||
                std::abs(d) > static_cast<double>(std::numeric_limits<float>::max())) {
                error_out = fmt::format(
                    "pose file '{}': value for joint '{}' is out of finite "
                    "float range.",
                    source_label, it.key());
                return false;
            }
            out_map[it.key()] = static_cast<float>(d);
        }
        return true;
    }

    std::string yaml_err;
    if (!editor::parseJointPositionsYamlStrict(raw_text, out_map, yaml_err)) {
        error_out = fmt::format("pose file '{}': {}", source_label, yaml_err);
        return false;
    }
    return true;
}

// Reads joint positions from a JSON or flat YAML file and applies them strictly via
// ops::applyPose; rejects syntax errors, duplicate keys, unknown, non-articulated, or
// mimic-driven joints and surfaces clamping warnings.
bool applyPoseFile(const std::string& pose_file, urdf::Robot& robot, std::string& error_out,
                   std::vector<std::string>& warnings_out) {
    std::error_code ec;
    if (!std::filesystem::is_regular_file(pose_file, ec)) {
        error_out =
            fmt::format("pose file '{}' does not exist or is not a regular file.", pose_file);
        return false;
    }
    std::ifstream pose_in(pose_file, std::ios::binary);
    if (!pose_in.is_open()) {
        error_out = fmt::format("could not open pose file '{}'.", pose_file);
        return false;
    }
    std::ostringstream buf;
    buf << pose_in.rdbuf();
    std::map<std::string, float> pose_map;
    if (!parsePoseTextStrict(buf.str(), pose_file, pose_map, error_out)) {
        return false;
    }

    // Index joints to validate keys before applying any partial pose.
    std::map<std::string, urdf::JointNodePtr> joints_by_name;
    robot.forEveryJoint([&](const urdf::JointNodePtr& jn) {
        if (joints_by_name.count(jn->joint.name) == 0) {
            joints_by_name[jn->joint.name] = jn;
        }
    });
    std::vector<std::string> unknown;
    for (const auto& [name, val] : pose_map) {
        auto it = joints_by_name.find(name);
        if (it == joints_by_name.end()) {
            unknown.push_back(name);
            continue;
        }
        const urdf::Joint& jt = it->second->joint;
        if (!jt.isArticulated()) {
            error_out =
                fmt::format("joint '{}' in pose file '{}' is not articulated.", name, pose_file);
            return false;
        }
        if (jt.mimic && !jt.mimic->joint.empty()) {
            error_out = fmt::format(
                "joint '{}' in pose file '{}' is mimic-driven by '{}'; set '{}' instead.", name,
                pose_file, jt.mimic->joint, jt.mimic->joint);
            return false;
        }
        if (!std::isfinite(val)) {
            error_out = fmt::format("joint '{}' in pose file '{}' has a non-finite value.", name,
                                    pose_file);
            return false;
        }
    }
    if (!unknown.empty()) {
        std::string joined;
        for (size_t i = 0; i < unknown.size(); ++i) {
            if (i > 0) joined += ", ";
            joined += "'" + unknown[i] + "'";
        }
        error_out = fmt::format("unknown joint(s) in pose file '{}': {}.", pose_file, joined);
        return false;
    }

    const auto res =
        ops::applyPose(robot, pose_map, /*reset_first=*/false, /*clamp_to_limits=*/true);
    if (!res.ok) {
        error_out = res.error.message;
        return false;
    }
    if (res.value) {
        for (const auto& [name, clamped_val] : res.value->clamped) {
            const float requested = pose_map.at(name);
            warnings_out.push_back(
                fmt::format("Pose file '{}' clamped joint '{}' from {} to {} (joint limit).",
                            pose_file, name, requested, clamped_val));
        }
    }
    return true;
}

// Prints usage help for `live` IPC client subcommands and target-selection options to out.
void printLiveUsage(std::ostream& out) {
    out << "Usage: urdf-editor live <command> [options]\n\n"
        << "Target selection:\n"
        << "  --pid <pid>               Target a specific GUI PID (or set URDF_EDITOR_PID)\n"
        << "  --match-file <path>       Match instance with this file open (fails if unmatched)\n"
        << "  --timeout-ms <ms>         IPC timeout in milliseconds (default 10000)\n"
        << "  --expected-doc <id>       Fail with 'conflict' if active document_id differs\n"
        << "  --expected-rev <N>        Fail with 'conflict' if active document_revision "
           "differs\n\n"
        << "Discovery & session commands:\n"
        << "  live list [--pid <pid>]   List running agent-bridge GUI instances (optionally "
           "filtered)\n"
        << "  live status               Inspect open file, dirty flag, selection, revisions\n"
        << "  live new [--name N] [--discard-unsaved]\n"
        << "  live open <path> [--xacro-arg k=v] [--discard-unsaved]\n"
        << "  live reload [--discard-unsaved]\n"
        << "  live save [path | -o path] [--ignore-warnings] [--overwrite]\n"
        << "  live undo [--steps N] | live redo [--steps N]\n"
        << "  live select (--link L | --joint J | --none) [--focus]\n"
        << "  live render -o <out.png> [--overwrite] [--view "
           "iso|front|back|left|right|top|bottom]\n"
        << "              [--views iso,front,az=-35:el=20,back] (contact sheet, or '{view}' in -o "
           "for separate files)\n"
        << "              [--azimuth DEG --elevation DEG] [--eye x,y,z [--target x,y,z] "
           "[--auto-fit]]\n"
        << "              [--ortho|--persp] [--ortho-height M] [--fov DEG] [--margin F]\n"
        << "              [--bg #RRGGBB[AA]|r,g,b[,a]] [--focus|--focus-link L | --focus-joint J] "
           "[--focus-subtree]\n"
        << "              [--lighting default|studio] [--ground-shadow [--frame-shadow]] "
           "[--labels|--no-labels]\n"
        << "              [--fail-on-clipping] [--aa|--no-aa]\n"
        << "              [--overlays "
           "visuals,collisions,frames,inertials,grid,xray,self-collisions]\n"
        << "              (default overlays: visuals,grid; pass --overlays visuals for "
           "clean "
           "renders)\n"
        << "              [--size WxH]\n\n"
        << "Hidden bridge lifecycle:\n"
        << "  urdf-editor --headless [robot.urdf] &                  # start hidden bridge\n"
        << "  urdf-editor --agent-bridge --headless [robot.urdf] &   # explicit equivalent\n"
        << "  urdf-editor live list                                  # discover PID\n"
        << "  urdf-editor live status --pid <pid>                    # target explicitly\n"
        << "  kill -TERM <pid>                                       # clean shutdown\n\n"
        << "All inspect/structure/edit/batch commands work identically under `live <cmd>`.\n"
        << "Use `--args <json>`, `--args-file <path|->`, `--file <path>`, `--stdin`, `--summary`, "
           "or `--group-undo` (collapses batch edits into 1 undo step; on mid-batch failure "
           "applied steps remain as 1 undoable entry).\n";
}

// Parses typed flags for a subcommand into `args_json`. Returns 0 on success, 2 on usage error.
int parseCommandArgsJson(const std::string& cmd, const std::vector<std::string>& tokens,
                         json& args_json, std::istream* in, std::ostream& err,
                         bool allow_positional_path_for_open_save,
                         std::vector<std::string>* referenced_input_files = nullptr) {
    args_json = json::object();
    json pose_joints = json::object();
    json xacro_args = json::array();
    bool has_pose_joints = false;
    bool strict_flag_set = false;

    auto trackInput = [&](const std::string& p) {
        if (referenced_input_files && !p.empty() && p != "-") {
            referenced_input_files->push_back(p);
        }
    };

    static const std::map<std::string, const char*> kStringFlags = {
        {"--link", "link"},
        {"--joint", "joint"},
        {"--parent", "parent"},
        {"--name", "name"},
        {"--child-link", "child_link"},
        {"--type", "type"},
        {"--old-name", "old_name"},
        {"--new-name", "new_name"},
        {"--find", "find"},
        {"--replace", "replace"},
        {"--from", "from"},
        {"--view", "view"},
        {"--focus-link", "focus"},
        {"--focus-joint", "focus_joint"},
        {"--lighting", "lighting"},
        {"--material", "material"},
        {"--name-prefix", "name_prefix"},
    };
    static const std::map<std::string, std::pair<const char*, bool>> kBoolFlags = {
        {"--preserve-world", {"preserve_world_transform", true}},
        {"--strict", {"strict", true}},
        {"--apply", {"apply", true}},
        {"--all", {"all", true}},
        {"--aa", {"supersample", true}},
        {"--supersample", {"supersample", true}},
        {"--no-aa", {"supersample", false}},
        {"--no-supersample", {"supersample", false}},
        {"--auto-fit", {"auto_fit", true}},
        {"--labels", {"labels", true}},
        {"--no-labels", {"labels", false}},
        {"--fail-on-clipping", {"fail_on_clipping", true}},
        {"--ground-shadow", {"ground_shadow", true}},
        {"--frame-shadow", {"frame_shadow", true}},
        {"--focus-subtree", {"focus_subtree", true}},
        {"--require-full-coverage", {"require_full_coverage", true}},
        {"--reset", {"reset", true}},
        {"--no-clamp", {"clamp", false}},
        {"--discard-unsaved", {"discard_unsaved", true}},
        {"--ignore-warnings", {"ignore_warnings", true}},
        {"--overwrite", {"overwrite", true}},
        {"--none", {"none", true}},
        {"--summary", {"summary", true}},
        {"--group-undo", {"group_undo", true}},
    };
    static const std::map<std::string, const char*> kUintFlags = {
        {"--index", "index"},
        {"--visual", "visual_index"},
        {"--replace-index", "replace_index"},
        {"--steps", "steps"},
        {"--min-tested-pairs", "min_tested_pairs"},
    };

    for (size_t i = 0; i < tokens.size(); ++i) {
        const std::string& tok = tokens[i];
        auto needVal = [&](const char* flag) -> std::optional<std::string> {
            if (i + 1 >= tokens.size()) {
                err << "Error: " << flag << " requires a value.\n";
                return std::nullopt;
            }
            return tokens[++i];
        };

        if (auto sit = kStringFlags.find(tok); sit != kStringFlags.end()) {
            auto v = needVal(tok.c_str());
            if (!v) return 2;
            args_json[sit->second] = *v;
        } else if (auto bit = kBoolFlags.find(tok); bit != kBoolFlags.end()) {
            if (tok == "--strict") {
                if (args_json.contains("strict") && args_json["strict"].is_boolean() &&
                    !args_json["strict"].get<bool>()) {
                    err << "Error: conflicting --strict flag and 'strict: false' in --args.\n";
                    return 2;
                }
                strict_flag_set = true;
            }
            args_json[bit->second.first] = bit->second.second;
        } else if (auto uit = kUintFlags.find(tok); uit != kUintFlags.end()) {
            auto v = needVal(tok.c_str());
            if (!v) return 2;
            int64_t n = 0;
            if (!parseSingleInt64(*v, n) || n < 0) {
                err << "Error: " << tok << " expects a non-negative integer.\n";
                return 2;
            }
            args_json[uit->second] = n;
        } else if (tok == "--args" || tok == "--args-file") {
            auto v = needVal(tok.c_str());
            if (!v) return 2;
            std::string raw = *v;
            if (tok == "--args-file") {
                trackInput(*v);
                std::string rerr;
                if (!readTextFromPathOrStdin(*v, in, raw, rerr)) {
                    err << "Error: " << rerr << '\n';
                    return 2;
                }
            }
            json parsed;
            if (!parseStrictJsonArg(raw, tok.c_str(), parsed, err)) return 2;
            if (!parsed.is_object()) {
                err << "Error: " << tok << " must contain a JSON object.\n";
                return 2;
            }
            if (strict_flag_set && parsed.contains("strict") && parsed["strict"].is_boolean() &&
                !parsed["strict"].get<bool>()) {
                err << "Error: conflicting --strict flag and 'strict: false' in " << tok << ".\n";
                return 2;
            }
            if (parsed.contains("joints") && args_json.contains("joints")) {
                if (!args_json["joints"].is_object() || !parsed["joints"].is_object()) {
                    err << "Error: 'joints' in " << tok << " must be a JSON object.\n";
                    return 2;
                }
                for (auto it = parsed["joints"].begin(); it != parsed["joints"].end(); ++it) {
                    if (args_json["joints"].contains(it.key())) {
                        err << "Error: duplicate joint '" << it.key()
                            << "' across multiple --args/--args-file inputs.\n";
                        return 2;
                    }
                    args_json["joints"][it.key()] = it.value();
                }
                parsed.erase("joints");
            }
            args_json.update(parsed);
        } else if (tok == "--axis") {
            auto v = needVal("--axis");
            if (!v) return 2;
            if (cmd == "mirror-subtree") {
                args_json["axis"] = *v;
            } else {
                json arr;
                if (!parseCsvDoubles(*v, 3, arr)) {
                    err << "Error: --axis expects x,y,z numbers.\n";
                    return 2;
                }
                args_json["axis"] = std::move(arr);
            }
        } else if (tok == "--xyz" || tok == "--rpy") {
            auto v = needVal(tok.c_str());
            if (!v) return 2;
            json arr;
            if (!parseCsvDoubles(*v, 3, arr)) {
                err << "Error: " << tok << " expects 3 comma-separated numbers.\n";
                return 2;
            }
            if (!args_json.contains("origin") || !args_json["origin"].is_object()) {
                args_json["origin"] = json::object();
            }
            args_json["origin"][tok == "--xyz" ? "xyz" : "rpy"] = std::move(arr);
        } else if (tok == "--mirror-mesh-scale") {
            auto v = needVal("--mirror-mesh-scale");
            if (!v) return 2;
            bool b = true;
            if (!parseBoolFlagValue(*v, b)) {
                err << "Error: --mirror-mesh-scale expects true or false.\n";
                return 2;
            }
            args_json["mirror_mesh_scale"] = b;
        } else if (tok == "--patch" || tok == "--patch-file") {
            auto v = needVal(tok.c_str());
            if (!v) return 2;
            std::string raw = *v;
            if (tok == "--patch-file") {
                trackInput(*v);
                std::string rerr;
                if (!readTextFromPathOrStdin(*v, in, raw, rerr)) {
                    err << "Error: " << rerr << '\n';
                    return 2;
                }
            }
            json parsed;
            if (!parseStrictJsonArg(raw, tok.c_str(), parsed, err)) return 2;
            args_json["patch"] = std::move(parsed);
        } else if (tok == "--mass") {
            auto v = needVal("--mass");
            if (!v) return 2;
            double m = 0.0;
            if (!parseSingleDouble(*v, m)) {
                err << "Error: --mass expects a finite number.\n";
                return 2;
            }
            args_json["mass"] = m;
        } else if (tok == "--rgba") {
            auto v = needVal("--rgba");
            if (!v) return 2;
            if (*v == "null") {
                args_json["rgba"] = nullptr;
            } else {
                json arr;
                if (!parseCsvDoubles(*v, 4, arr)) {
                    err << "Error: --rgba expects r,g,b,a numbers (or 'null').\n";
                    return 2;
                }
                args_json["rgba"] = std::move(arr);
            }
        } else if (tok == "--texture") {
            auto v = needVal("--texture");
            if (!v) return 2;
            args_json["texture_file"] = (*v == "null") ? json(nullptr) : json(*v);
        } else if (tok == "--set") {
            auto v = needVal("--set");
            if (!v) return 2;
            std::string k;
            std::string val_str;
            double num = 0.0;
            if (!parseKeyValueArg(*v, k, val_str, /*reject_colon=*/false) ||
                !parseSingleDouble(val_str, num)) {
                err << "Error: --set expects joint=value with a finite number.\n";
                return 2;
            }
            if (pose_joints.contains(k)) {
                err << "Error: duplicate joint '" << k << "' specified via --set/--yaml.\n";
                return 2;
            }
            pose_joints[k] = num;
            has_pose_joints = true;
        } else if (tok == "--yaml") {
            auto v = needVal("--yaml");
            if (!v) return 2;
            trackInput(*v);
            std::string raw;
            std::string rerr;
            if (!readTextFromPathOrStdin(*v, in, raw, rerr)) {
                err << "Error: " << rerr << '\n';
                return 2;
            }
            std::map<std::string, float> parsed_pose;
            std::string perr;
            if (!parsePoseTextStrict(raw, *v, parsed_pose, perr)) {
                err << "Error: " << perr << '\n';
                return 2;
            }
            for (const auto& [k, val] : parsed_pose) {
                if (pose_joints.contains(k)) {
                    err << "Error: duplicate joint '" << k << "' specified via --set/--yaml.\n";
                    return 2;
                }
                pose_joints[k] = static_cast<double>(val);
                has_pose_joints = true;
            }
        } else if (tok == "--file" || tok == "--stdin") {
            std::string path = "-";
            if (tok == "--file") {
                auto v = needVal("--file");
                if (!v) return 2;
                path = *v;
                trackInput(path);
            }
            if (cmd == "batch") {
                std::string raw;
                std::string rerr;
                if (!readTextFromPathOrStdin(path, in, raw, rerr)) {
                    err << "Error: " << rerr << '\n';
                    return 2;
                }
                json parsed;
                if (!parseStrictJsonArg(raw, "batch input", parsed, err)) return 2;
                if (parsed.is_array()) {
                    args_json["commands"] = std::move(parsed);
                } else if (parsed.is_object() && parsed.contains("commands")) {
                    args_json.update(parsed);
                } else {
                    err << "Error: batch input must be a JSON array or {\"commands\": [...]}.\n";
                    return 2;
                }
            } else {
                args_json["path"] = path;
            }
        } else if (tok == "--focus") {
            if (cmd == "render") {
                auto v = needVal("--focus");
                if (!v) return 2;
                args_json["focus"] = *v;
            } else {
                args_json["focus"] = true;
            }
        } else if (tok == "-o" || tok == "--output") {
            auto v = needVal(tok.c_str());
            if (!v) return 2;
            if (v->empty()) {
                err << "Error: " << tok << " requires a non-empty path.\n";
                return 2;
            }
            args_json[cmd == "save" ? "path" : "output"] = *v;
        } else if (tok == "--shape") {
            auto v = needVal("--shape");
            if (!v) return 2;
            if (cmd == "add-compound") {
                json parsed;
                if (!parseStrictJsonArg(*v, "--shape", parsed, err)) return 2;
                args_json["shape"] = std::move(parsed);
            } else {
                args_json["shape"] = *v;
            }
        } else if (tok == "--indices" || tok == "--mass-fractions") {
            const bool is_indices = (tok == "--indices");
            auto v = needVal(tok.c_str());
            if (!v) return 2;
            const char* expected = is_indices ? "comma-separated non-negative integers"
                                              : "comma-separated finite numbers";
            if (v->empty() || v->back() == ',') {
                err << "Error: " << tok << " expects " << expected << ".\n";
                return 2;
            }
            json list = json::array();
            std::istringstream iss(*v);
            std::string item;
            while (std::getline(iss, item, ',')) {
                item = editor::trimWhitespace(item);
                if (item.empty()) {
                    err << "Error: " << tok << " expects " << expected << ".\n";
                    return 2;
                }
                if (is_indices) {
                    int64_t n = 0;
                    if (!parseSingleInt64(item, n) || n < 0) {
                        err << "Error: " << tok << " expects " << expected << ".\n";
                        return 2;
                    }
                    list.push_back(n);
                } else {
                    double d = 0.0;
                    if (!parseSingleDouble(item, d)) {
                        err << "Error: " << tok << " expects " << expected << ".\n";
                        return 2;
                    }
                    list.push_back(d);
                }
            }
            args_json[is_indices ? "indices" : "mass_fractions"] = std::move(list);
        } else if (tok == "--eye" || tok == "--target") {
            auto v = needVal(tok.c_str());
            if (!v) return 2;
            if (tok == "--target" && cmd == "add-compound") {
                args_json["target"] = *v;
            } else {
                json arr;
                if (!parseCsvDoubles(*v, 3, arr)) {
                    err << "Error: " << tok << " expects x,y,z numbers.\n";
                    return 2;
                }
                args_json[tok == "--eye" ? "eye" : "target"] = std::move(arr);
            }
        } else if (tok == "--ortho" || tok == "--persp") {
            args_json["projection"] = (tok == "--ortho") ? "ortho" : "persp";
        } else if (tok == "--overlays" || tok == "--views" || tok == "--links" ||
                   tok == "--joints") {
            auto v = needVal(tok.c_str());
            if (!v) return 2;
            json list = json::array();
            std::istringstream iss(*v);
            std::string item;
            while (std::getline(iss, item, ',')) {
                item = editor::trimWhitespace(item);
                if (!item.empty()) list.push_back(item);
            }
            const char* key = (tok == "--overlays") ? "overlays"
                              : (tok == "--views")  ? "views"
                              : (tok == "--links")  ? "links"
                                                    : "joints";
            args_json[key] = std::move(list);
        } else if (tok == "--margin" || tok == "--ortho-height" || tok == "--fov" ||
                   tok == "--azimuth" || tok == "--elevation") {
            auto v = needVal(tok.c_str());
            if (!v) return 2;
            double val = 0.0;
            if (!parseSingleDouble(*v, val)) {
                err << "Error: " << tok << " expects a finite number.\n";
                return 2;
            }
            const char* key = (tok == "--margin")         ? "margin"
                              : (tok == "--ortho-height") ? "ortho_height"
                              : (tok == "--fov")          ? "fov_deg"
                              : (tok == "--azimuth")      ? "azimuth_deg"
                                                          : "elevation_deg";
            args_json[key] = val;
        } else if (tok == "--bg") {
            auto v = needVal("--bg");
            if (!v) return 2;
            if (!v->empty() && (*v)[0] == '#') {
                args_json["background"] = *v;
            } else {
                json arr;
                if (parseCsvDoubles(*v, 4, arr) || parseCsvDoubles(*v, 3, arr)) {
                    args_json["background"] = std::move(arr);
                } else {
                    err << "Error: --bg expects '#RRGGBB', '#RRGGBBAA', or r,g,b[,a] in [0,1].\n";
                    return 2;
                }
            }
        } else if (tok == "--size") {
            auto v = needVal("--size");
            if (!v) return 2;
            const size_t x = v->find('x');
            if (x == std::string::npos) {
                err << "Error: --size expects WxH (e.g. 1280x720).\n";
                return 2;
            }
            int64_t w = 0;
            int64_t h = 0;
            if (!parseSingleInt64(v->substr(0, x), w) || !parseSingleInt64(v->substr(x + 1), h) ||
                w <= 0 || h <= 0) {
                err << "Error: --size expects positive WxH integers.\n";
                return 2;
            }
            args_json["width"] = w;
            args_json["height"] = h;
        } else if (tok == "--xacro-arg") {
            auto v = needVal("--xacro-arg");
            if (!v) return 2;
            std::string k;
            std::string val;
            if (!parseKeyValueArg(*v, k, val, /*reject_colon=*/true)) {
                err << "Error: --xacro-arg expects name=value, got '" << *v << "'.\n";
                return 2;
            }
            xacro_args.push_back({{"name", k}, {"value", val}});
        } else if (tok == "--json") {
            // Structured subcommands always emit JSON; accept --json cleanly.
        } else if (!tok.empty() && tok[0] != '-' && allow_positional_path_for_open_save &&
                   (cmd == "open" || cmd == "save") && !args_json.contains("path")) {
            args_json["path"] = tok;
        } else {
            err << "Error: unknown or unexpected argument '" << tok << "' for command '" << cmd
                << "'.\n";
            return 2;
        }
    }

    if (has_pose_joints) {
        if (args_json.contains("joints")) {
            if (!args_json["joints"].is_object()) {
                err << "Error: 'joints' in --args must be a JSON object.\n";
                return 2;
            }
            for (auto it = pose_joints.begin(); it != pose_joints.end(); ++it) {
                if (args_json["joints"].contains(it.key())) {
                    err << "Error: duplicate joint '" << it.key()
                        << "' specified in both --args and --set/--yaml.\n";
                    return 2;
                }
                args_json["joints"][it.key()] = it.value();
            }
        } else {
            args_json["joints"] = std::move(pose_joints);
        }
    }
    if (!xacro_args.empty()) {
        args_json["xacro_args"] = std::move(xacro_args);
    }
    return 0;
}

// Handles `skill [show]` and `skill install` to print or install the bundled SKILL.md.
int runSkillSubcommand(const std::vector<std::string>& args, std::ostream& out, std::ostream& err) {
    if (args.size() < 2 || args[1] == "show") {
        out << embedded_skill::kSkillMarkdown;
        return flushOutput(out, err);
    }
    if (args[1] == "-h" || args[1] == "--help") {
        out << "Usage:\n"
            << "  urdf-editor skill [show]                                 Print bundled SKILL.md\n"
            << "  urdf-editor skill install [--dir <path>] [--overwrite]   Install SKILL.md into "
               "~/.agents/skills/urdf-editor/\n";
        return flushOutput(out, err);
    }
    if (args[1] == "install") {
        std::filesystem::path base_dir;
        bool overwrite = false;
        for (size_t i = 2; i < args.size(); ++i) {
            if (args[i] == "--dir") {
                if (i + 1 >= args.size() || args[i + 1].empty()) {
                    err << "Error: --dir requires a path.\n";
                    return 2;
                }
                base_dir = std::filesystem::path(args[++i]);
            } else if (args[i] == "--overwrite") {
                overwrite = true;
            } else {
                err << "Error: unknown option '" << args[i] << "' for 'skill install'.\n";
                return 2;
            }
        }
        if (base_dir.empty()) {
#ifdef _WIN32
            char* buf = nullptr;
            size_t len = 0;
            if (_dupenv_s(&buf, &len, "USERPROFILE") == 0 && buf != nullptr) {
                base_dir = std::filesystem::path(buf) / ".agents" / "skills";
                std::free(buf);
            }
#else
            if (const char* home = std::getenv("HOME"); home && *home) {
                base_dir = std::filesystem::path(home) / ".agents" / "skills";
            }
#endif
        }
        if (base_dir.empty()) {
            err << "Error: could not determine home directory; specify --dir <path>.\n";
            return 1;
        }
        const std::filesystem::path skill_dir = base_dir / "urdf-editor";
        const std::filesystem::path dest = skill_dir / "SKILL.md";
        std::error_code ec;
        std::filesystem::create_directories(skill_dir, ec);
        if (ec) {
            err << "Error: failed to create '" << skill_dir.string() << "': " << ec.message()
                << '\n';
            return 1;
        }
        const std::string content(embedded_skill::kSkillMarkdown);
        const bool dest_exists = std::filesystem::exists(dest, ec);
        if (ec) {
            err << "Error: failed to inspect '" << dest.string() << "': " << ec.message() << '\n';
            return 1;
        }
        bool identical_existing = false;
        if (dest_exists && !overwrite) {
            std::ifstream existing(dest, std::ios::binary);
            std::ostringstream ss;
            if (existing.is_open()) ss << existing.rdbuf();
            if (!existing.is_open() || ss.str() != content) {
                err << "Error: '" << dest.string()
                    << "' already exists with different content (pass --overwrite to replace "
                       "it).\n";
                return 1;
            }
            identical_existing = true;
        }
        if (!identical_existing) {
            bool already_exists = false;
            std::string write_err;
            if (!ipc::writeFileAtomically(dest, content, /*allow_replace=*/overwrite,
                                          already_exists, write_err)) {
                if (already_exists) {
                    err << "Error: '" << dest.string()
                        << "' already exists (pass --overwrite to replace it).\n";
                } else {
                    err << "Error: " << write_err << '\n';
                }
                return 1;
            }
        }
        json j = {{"ok", true}, {"installed", dest.string()}};
        out << j.dump(2) << '\n';
        out.flush();
        return out.good() ? 0 : 1;
    }

    err << "Error: unknown skill subcommand '" << args[1] << "'. Use 'show' or 'install'.\n";
    return 2;
}

// Handles `live ...` subcommands: lists bridge instances or resolves a target GUI and forwards
// an NDJSON request over IPC.
int runLiveSubcommand(const std::vector<std::string>& args, std::ostream& out, std::ostream& err,
                      std::istream* in) {
    if (args.size() < 2 || args[1] == "-h" || args[1] == "--help") {
        printLiveUsage(out);
        return flushOutput(out, err);
    }

    auto parsePidOperand = [&](size_t& idx, std::optional<int64_t>& dst) -> bool {
        if (idx + 1 >= args.size()) {
            err << "Error: --pid requires an integer PID.\n";
            return false;
        }
        int64_t p = 0;
        if (!parseSingleInt64(args[++idx], p) || p <= 0) {
            err << "Error: --pid must be a positive integer.\n";
            return false;
        }
        dst = p;
        return true;
    };

    const std::string& sub = args[1];
    if (sub == "list") {
        std::optional<int64_t> filter_pid;
        for (size_t i = 2; i < args.size(); ++i) {
            if (args[i] == "--pid") {
                if (!parsePidOperand(i, filter_pid)) return 2;
            } else {
                err << "Error: unknown option '" << args[i] << "' for 'live list'.\n";
                return 2;
            }
        }
        const auto instances = ipc::listInstances();
        json arr = json::array();
        for (const auto& inst : instances) {
            if (filter_pid && inst.pid != *filter_pid) continue;
            arr.push_back({{"protocol", inst.protocol},
                           {"instance_id", inst.instance_id},
                           {"pid", inst.pid},
                           {"endpoint", inst.endpoint},
                           {"file", inst.file},
                           {"xacro_source", inst.xacro_source},
                           {"robot_name", inst.robot_name},
                           {"reachable", inst.reachable}});
        }
        json resp = {
            {"protocol", agent::kProtocolVersion}, {"ok", true}, {"instances", std::move(arr)}};
        out << resp.dump(2) << '\n';
        out.flush();
        return out.good() ? 0 : 1;
    }

    std::optional<int64_t> explicit_pid;
    std::optional<std::string> match_file;
    std::optional<std::string> expected_doc;
    std::optional<int64_t> expected_rev;
    int timeout_ms = 10000;
    std::vector<std::string> cmd_tokens;

    std::string raw_request_json;
    std::string raw_request_file;

    for (size_t i = 2; i < args.size(); ++i) {
        const std::string& a = args[i];
        if (a == "--pid") {
            if (!parsePidOperand(i, explicit_pid)) return 2;
        } else if (a == "--match-file") {
            if (i + 1 >= args.size() || args[i + 1].empty()) {
                err << "Error: --match-file requires a non-empty path.\n";
                return 2;
            }
            match_file = makeAbsolutePath(args[++i]);
        } else if (a == "--timeout-ms") {
            if (i + 1 >= args.size()) {
                err << "Error: --timeout-ms requires a positive integer.\n";
                return 2;
            }
            int64_t t = 0;
            if (!parseSingleInt64(args[++i], t) || t <= 0 || t > INT_MAX) {
                err << "Error: --timeout-ms must be a positive 32-bit integer.\n";
                return 2;
            }
            timeout_ms = static_cast<int>(t);
        } else if (a == "--expected-doc") {
            if (i + 1 >= args.size() || args[i + 1].empty()) {
                err << "Error: --expected-doc requires a non-empty document ID.\n";
                return 2;
            }
            expected_doc = args[++i];
        } else if (a == "--expected-rev") {
            if (i + 1 >= args.size()) {
                err << "Error: --expected-rev requires a non-negative integer.\n";
                return 2;
            }
            int64_t r = 0;
            if (!parseSingleInt64(args[++i], r) || r < 0) {
                err << "Error: --expected-rev must be a non-negative integer.\n";
                return 2;
            }
            expected_rev = r;
        } else if (sub == "request" && a == "--json") {
            if (i + 1 >= args.size()) {
                err << "Error: --json requires a JSON request string.\n";
                return 2;
            }
            raw_request_json = args[++i];
        } else if (sub == "request" && (a == "--file" || a == "--stdin")) {
            if (a == "--stdin") {
                raw_request_file = "-";
            } else {
                if (i + 1 >= args.size()) {
                    err << "Error: --file requires a path (or '-').\n";
                    return 2;
                }
                raw_request_file = args[++i];
            }
        } else {
            cmd_tokens.push_back(a);
        }
    }

    json req_obj;
    if (sub == "request") {
        if (!cmd_tokens.empty()) {
            err << "Error: unexpected argument '" << cmd_tokens[0] << "' for 'live request'.\n";
            return 2;
        }
        if (!raw_request_file.empty()) {
            std::string rerr;
            if (!readTextFromPathOrStdin(raw_request_file, in, raw_request_json, rerr)) {
                err << "Error: " << rerr << '\n';
                return 2;
            }
        }
        if (raw_request_json.empty()) {
            err << "Error: 'live request' requires --json <str>, --file <path>, or --stdin.\n";
            return 2;
        }
        if (!parseStrictJsonArg(raw_request_json, "live request", req_obj, err)) {
            return 2;
        }
        if (!req_obj.is_object()) {
            err << "Error: live request JSON must be an object.\n";
            return 2;
        }
        if (expected_doc) {
            if (req_obj.contains("expected_document_id") &&
                (!req_obj["expected_document_id"].is_string() ||
                 req_obj["expected_document_id"].get<std::string>() != *expected_doc)) {
                err << "Error: --expected-doc conflicts with 'expected_document_id' in raw "
                       "request.\n";
                return 2;
            }
            req_obj["expected_document_id"] = *expected_doc;
        }
        if (expected_rev) {
            if (req_obj.contains("expected_revision") &&
                (!req_obj["expected_revision"].is_number_integer() ||
                 req_obj["expected_revision"].get<int64_t>() != *expected_rev)) {
                err << "Error: --expected-rev conflicts with 'expected_revision' in raw request.\n";
                return 2;
            }
            req_obj["expected_revision"] = *expected_rev;
        }
        normalizeLiveRequestPaths(req_obj);
    } else {
        json cmd_args;
        if (const int rc = parseCommandArgsJson(sub, cmd_tokens, cmd_args, in, err,
                                                /*allow_positional_path_for_open_save=*/true);
            rc != 0) {
            return rc;
        }
        req_obj = {
            {"protocol", agent::kProtocolVersion},
            {"cmd", sub},
            {"args", std::move(cmd_args)},
        };
        normalizeLiveRequestPaths(req_obj);
        if (expected_doc) req_obj["expected_document_id"] = *expected_doc;
        if (expected_rev) req_obj["expected_revision"] = *expected_rev;
    }

    const ipc::TargetResolution target = ipc::resolveTargetInstance(explicit_pid, match_file);
    if (!target.ok) {
        json candidates = json::array();
        for (const auto& c : target.candidates) {
            candidates.push_back({{"pid", c.pid},
                                  {"instance_id", c.instance_id},
                                  {"file", c.file},
                                  {"robot_name", c.robot_name},
                                  {"reachable", c.reachable}});
        }
        json err_json = {
            {"protocol", agent::kProtocolVersion},
            {"ok", false},
            {"error", {{"code", target.error_code}, {"message", target.error_message}}},
            {"instances", std::move(candidates)},
        };
        out << err_json.dump(2) << '\n';
        return 1;
    }

    // Bind the matched document_id into the request envelope when --match-file selected the
    // instance so a concurrent document switch before execution fails cleanly with 'conflict'.
    if (match_file && !target.target.document_id.empty() &&
        !req_obj.contains("expected_document_id")) {
        req_obj["expected_document_id"] = target.target.document_id;
    }

    const ipc::ClientResult client_res =
        ipc::sendRequest(target.target.endpoint, req_obj.dump(), timeout_ms);
    if (!client_res.ok) {
        json err_json = {
            {"protocol", agent::kProtocolVersion},
            {"ok", false},
            {"error", {{"code", client_res.error_code}, {"message", client_res.error_message}}},
        };
        out << err_json.dump(2) << '\n';
        return 1;
    }

    const json parsed = json::parse(client_res.response_json, nullptr, /*allow_exceptions=*/false);
    if (parsed.is_discarded()) {
        out << client_res.response_json << '\n';
        return 1;
    }
    out << parsed.dump(2) << '\n';
    if (flushOutput(out, err) != 0) return 1;
    return responsePassesSemanticChecks(parsed) ? 0 : 1;
}

// Executes a headless CLI subcommand: loads or creates the robot, dispatches the request,
// evaluates semantic checks, and persists any URDF or rendered output.
int runHeadlessSubcommand(const std::vector<std::string>& args,
                          std::optional<loguru::Verbosity> initial_verbosity, std::ostream& out,
                          std::ostream& err, std::istream* in) {
    const std::string& cmd = args[0];
    if (cmd == "capabilities") {
        out << agent::buildCapabilitiesJson(/*pretty=*/true) << '\n';
        return flushOutput(out, err);
    }
    if (cmd == "skill") {
        return runSkillSubcommand(args, out, err);
    }
    if (cmd == "live") {
        return runLiveSubcommand(args, out, err, in);
    }

    std::string input_file;
    bool create_new = false;
    std::string new_robot_name = "robot";
    std::string output_file;
    bool in_place = false;
    bool dry_run = false;
    bool overwrite = false;
    std::string pose_file;
    std::vector<std::pair<std::string, std::string>> xacro_args;
    std::optional<loguru::Verbosity> verbosity = initial_verbosity;
    std::string raw_request_json;
    std::string raw_request_file;
    std::vector<std::string> cmd_tokens;

    for (size_t i = 1; i < args.size(); ++i) {
        const std::string& a = args[i];
        if (a == "-h" || a == "--help") {
            printUsage(out);
            return flushOutput(out, err);
        }
        if (a == "-v") {
            if (i + 1 < args.size()) {
                if (const auto parsed_v = parseVerbosityToken(args[i + 1])) {
                    verbosity = parsed_v;
                    ++i;
                    continue;
                }
            }
            verbosity = loguru::Verbosity_INFO;
            continue;
        }
        if (a == "--new") {
            create_new = true;
            if (i + 1 < args.size() && !args[i + 1].empty() && args[i + 1][0] != '-') {
                new_robot_name = args[++i];
            }
        } else if (a == "-o" || a == "--output") {
            if (cmd == "render") {
                cmd_tokens.push_back(a);
                if (i + 1 < args.size()) {
                    cmd_tokens.push_back(args[++i]);
                }
                continue;
            }
            if (i + 1 >= args.size() || isMissingOptionOperand(args[i + 1], true)) {
                err << "Error: " << a << " requires a non-empty output path (or '-').\n";
                return 2;
            }
            output_file = args[++i];
        } else if (a == "--in-place") {
            in_place = true;
        } else if (a == "--dry-run") {
            dry_run = true;
        } else if (a == "--overwrite") {
            if (cmd == "render") {
                cmd_tokens.push_back(a);
                continue;
            }
            overwrite = true;
        } else if (a == "--pose") {
            if (i + 1 >= args.size() || isMissingOptionOperand(args[i + 1], false)) {
                err << "Error: --pose requires a non-empty file path.\n";
                return 2;
            }
            pose_file = args[++i];
        } else if (a == "--xacro-arg") {
            if (i + 1 >= args.size() || isMissingOptionOperand(args[i + 1], false)) {
                err << "Error: --xacro-arg requires a name=value argument.\n";
                return 2;
            }
            std::string k;
            std::string v;
            if (!parseKeyValueArg(args[++i], k, v, /*reject_colon=*/true)) {
                err << "Error: --xacro-arg expects a valid name=value, got '" << args[i] << "'.\n";
                return 2;
            }
            xacro_args.emplace_back(std::move(k), std::move(v));
        } else if (cmd == "request" && a == "--json") {
            if (i + 1 >= args.size()) {
                err << "Error: --json requires a JSON request string.\n";
                return 2;
            }
            raw_request_json = args[++i];
        } else if (cmd == "request" && (a == "--file" || a == "--stdin")) {
            if (a == "--stdin") {
                raw_request_file = "-";
            } else {
                if (i + 1 >= args.size()) {
                    err << "Error: --file requires a path.\n";
                    return 2;
                }
                raw_request_file = args[++i];
            }
        } else if (!a.empty() && a[0] == '-' && commandOptionArity(cmd, a) == 1) {
            // Keep value-taking command flags paired with their operand so the operand is never
            // mistaken for the positional input URDF file.
            cmd_tokens.push_back(a);
            if (i + 1 < args.size()) {
                cmd_tokens.push_back(args[++i]);
            }
        } else if (!a.empty() && a[0] != '-' && input_file.empty() && !create_new) {
            input_file = a;
        } else {
            cmd_tokens.push_back(a);
        }
    }

    if (input_file.empty() && !create_new) {
        err << "Error: missing input URDF/Xacro file (or pass --new [robot_name]).\n";
        return 2;
    }
    if (!input_file.empty() && create_new) {
        err << "Error: cannot combine an input file with --new.\n";
        return 2;
    }
    if (create_new && !pose_file.empty()) {
        err << "Error: --pose cannot be combined with --new (a new robot has no joints).\n";
        return 2;
    }
    if (!xacro_args.empty() && (create_new || !editor::isXacroPath(input_file))) {
        err << "Error: --xacro-arg can only be used with a .xacro input file.\n";
        return 2;
    }

    std::string req_json_str;
    std::string effective_cmd = cmd;
    bool needs_persistence = isMutatingSubcommand(cmd);
    std::vector<std::string> extra_input_files;
    if (!raw_request_file.empty() && raw_request_file != "-") {
        extra_input_files.push_back(raw_request_file);
    }

    if (cmd == "request") {
        if (!cmd_tokens.empty()) {
            err << "Error: unexpected argument '" << cmd_tokens[0] << "' for 'request'.\n";
            return 2;
        }
        if (!raw_request_file.empty()) {
            std::string rerr;
            if (!readTextFromPathOrStdin(raw_request_file, in, raw_request_json, rerr)) {
                err << "Error: " << rerr << '\n';
                return 2;
            }
        }
        if (raw_request_json.empty()) {
            err << "Error: 'request' requires --json <str>, --file <path>, or --stdin.\n";
            return 2;
        }
        req_json_str = raw_request_json;
        std::string strict_err;
        if (agent::validateStrictJson(req_json_str, strict_err)) {
            const json parsed = json::parse(req_json_str, nullptr, /*allow_exceptions=*/false);
            if (!parsed.is_discarded() && parsed.is_object() && parsed.contains("cmd") &&
                parsed["cmd"].is_string()) {
                effective_cmd = parsed["cmd"].get<std::string>();
                needs_persistence = isMutatingSubcommand(effective_cmd);
                if ((effective_cmd == "compute-inertia" || effective_cmd == "fit-collision") &&
                    parsed.contains("args") && parsed["args"].is_object() &&
                    parsed["args"].contains("apply") && parsed["args"]["apply"].is_boolean() &&
                    parsed["args"]["apply"].get<bool>()) {
                    needs_persistence = true;
                }
            }
        }
    } else {
        json cmd_args;
        if (const int rc = parseCommandArgsJson(cmd, cmd_tokens, cmd_args, in, err,
                                                /*allow_positional_path_for_open_save=*/false,
                                                &extra_input_files);
            rc != 0) {
            return rc;
        }
        if ((cmd == "compute-inertia" || cmd == "fit-collision") && cmd_args.contains("apply") &&
            cmd_args["apply"].is_boolean() && cmd_args["apply"].get<bool>()) {
            needs_persistence = true;
        }
        json envelope = {
            {"protocol", agent::kProtocolVersion},
            {"cmd", cmd},
            {"args", std::move(cmd_args)},
        };
        req_json_str = envelope.dump();
    }

    if (effective_cmd == "render" && (in_place || dry_run)) {
        err << "Error: --in-place and --dry-run do not apply to 'render' (pass -o <out.png>).\n";
        return 2;
    }

    // Centralized persistence policy checks.
    if (in_place && !output_file.empty()) {
        err << "Error: cannot combine --in-place with -o/--output.\n";
        return 2;
    }
    if (in_place && (create_new || !isUrdfOrXmlExtension(input_file))) {
        err << "Error: --in-place is only allowed for existing .urdf/.xml files (never .xacro, "
               "other formats, or --new).\n";
        return 2;
    }
    if (!output_file.empty() && output_file != "-" && editor::isXacroPath(output_file)) {
        err << "Error: refusing to write URDF XML to a .xacro destination '" << output_file
            << "'.\n";
        return 2;
    }
    if (needs_persistence && !dry_run && !in_place && output_file.empty()) {
        err << "Error: mutating headless command '" << cmd
            << "' requires -o <out.urdf>, --in-place, or --dry-run.\n";
        return 2;
    }
    const std::string write_dest = in_place ? input_file : output_file;
    if (!dry_run && !write_dest.empty() && write_dest != "-") {
        if (!in_place) {
            if (!input_file.empty() && editor::pathsReferToSameFile(input_file, write_dest)) {
                err << "Error: output path must not overwrite the input file (use --in-place to "
                       "modify a URDF in place).\n";
                return 2;
            }
            if (!pose_file.empty() && editor::pathsReferToSameFile(pose_file, write_dest)) {
                err << "Error: output path must not overwrite the pose file.\n";
                return 2;
            }
            for (const std::string& extra_in : extra_input_files) {
                if (editor::pathsReferToSameFile(extra_in, write_dest)) {
                    err << "Error: output path must not overwrite input file '" << extra_in
                        << "'.\n";
                    return 2;
                }
            }
            std::error_code ec;
            const bool dest_exists = std::filesystem::exists(write_dest, ec);
            if (ec) {
                err << "Error: could not inspect output path '" << write_dest
                    << "': " << ec.message() << '\n';
                return 2;
            }
            if (dest_exists && !overwrite) {
                err << "Error: output file '" << write_dest
                    << "' already exists (pass --overwrite to replace it).\n";
                return 2;
            }
        }
    }

    // RAII guard restoring loguru's global stderr verbosity on scope exit.
    struct VerbosityGuard {
        // Prior stderr verbosity to restore upon destruction.
        loguru::Verbosity saved;
        ~VerbosityGuard() { loguru::g_stderr_verbosity = saved; }
    } verbosity_guard{loguru::g_stderr_verbosity};
    loguru::g_stderr_verbosity = verbosity.value_or(loguru::Verbosity_WARNING);

    // Declare HeadlessRenderSession BEFORE robot and history so all GPU models and detached undo
    // resources are released while the hidden OpenGL context (if opened) is still active.
    render::HeadlessRenderSession render_session;
    urdf::RobotPtr robot;
    std::vector<std::string> pose_warnings;
    if (create_new) {
        if (auto msg = editor::validatePersistedNameError(new_robot_name, "--new robot name",
                                                          /*allow_empty=*/true)) {
            err << "Error: " << *msg << '\n';
            return 2;
        }
        auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
        robot = std::make_shared<urdf::Robot>(root);
        robot->setName(new_robot_name);
        std::error_code cwd_ec;
        const auto cwd = std::filesystem::current_path(cwd_ec);
        if (!cwd_ec) {
            robot->setUrdfDir(cwd.string());
        }
        robot->forwardKinematics();
    } else {
        auto emitEarlyErr = [&](const std::string& code, const std::string& msg) {
            const std::string raw =
                agent::makeErrorResponseJson("", cmd, code, msg, "", "", 0, 0, /*pretty=*/true);
            json env = json::parse(raw, nullptr, /*allow_exceptions=*/false);
            if (!env.is_discarded() && env.is_object()) {
                env["output_written"] = false;
                env["written_paths"] = json::array();
                out << env.dump(2) << '\n';
            } else {
                out << raw << '\n';
            }
        };
        std::string load_err;
        robot = loadRobotFromDisk(input_file, xacro_args, load_err);
        if (!robot) {
            emitEarlyErr("load_failed", load_err);
            return 1;
        }
        robot->forwardKinematics();
        if (!pose_file.empty()) {
            std::string pose_err;
            if (!applyPoseFile(pose_file, *robot, pose_err, pose_warnings)) {
                emitEarlyErr("pose_failed", pose_err);
                return 1;
            }
        }
    }

    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};
    agent::ExecutionHooks hooks;
    bool any_render_written = false;
    std::vector<std::string> written_paths;
    hooks.on_render = [&](const agent::RenderSceneArgs& render_args) -> agent::HookResult {
        auto rejectRender = [](const std::string& code, const std::string& msg,
                               const std::string& field = "output") {
            agent::HookResult hr;
            hr.ok = false;
            hr.error_code = code;
            hr.error_field = field;
            hr.error_message = msg;
            return hr;
        };
        if (dry_run) {
            return rejectRender("dry_run", "Refusing to write render PNG during --dry-run.", "");
        }
        for (const std::string& out_path : render::expandRenderOutputPaths(render_args)) {
            if (!input_file.empty() && editor::pathsReferToSameFile(out_path, input_file)) {
                return rejectRender("invalid_argument",
                                    "Refusing to overwrite the input file with a render.");
            }
            if (!pose_file.empty() && editor::pathsReferToSameFile(out_path, pose_file)) {
                return rejectRender("invalid_argument",
                                    "Refusing to overwrite the pose file with a render.");
            }
            if (!write_dest.empty() && write_dest != "-" &&
                editor::pathsReferToSameFile(out_path, write_dest)) {
                return rejectRender("invalid_argument",
                                    "Refusing to overwrite the URDF output file with a render.");
            }
            for (const std::string& extra_in : extra_input_files) {
                if (editor::pathsReferToSameFile(out_path, extra_in)) {
                    return rejectRender(
                        "invalid_argument",
                        fmt::format("Refusing to overwrite input file '{}' with a render.",
                                    extra_in));
                }
            }
        }
        agent::HookResult hr = render_session.render(robot, render_args, &ctx.shader);
        if (hr.wrote_files) any_render_written = true;
        for (const std::string& wp : hr.written_paths) {
            written_paths.push_back(wp);
        }
        return hr;
    };
    const agent::DispatchResult dr =
        agent::executeRequest(req_json_str, ctx, hooks, /*pretty=*/true);

    auto emitAnnotatedJson = [&](const std::string& raw_json, bool output_written,
                                 std::optional<bool> check_passed) -> int {
        json env = json::parse(raw_json, nullptr, /*allow_exceptions=*/false);
        if (!env.is_discarded() && env.is_object()) {
            env["output_written"] = output_written;
            env["written_paths"] = written_paths;
            if (check_passed.has_value()) {
                env["check_passed"] = *check_passed;
            }
            if (!pose_warnings.empty()) {
                if (!env.contains("warnings") || !env["warnings"].is_array()) {
                    env["warnings"] = json::array();
                }
                for (const auto& w : pose_warnings) {
                    env["warnings"].push_back(w);
                }
            }
            out << env.dump(2) << '\n';
        } else {
            out << raw_json << '\n';
        }
        return flushOutput(out, err);
    };

    const json parsed_resp = json::parse(dr.json, nullptr, /*allow_exceptions=*/false);
    const bool is_render_check =
        (effective_cmd == "render" && !parsed_resp.is_discarded() && parsed_resp.is_object() &&
         parsed_resp.contains("check_passed") && parsed_resp["check_passed"].is_boolean());
    const bool is_check_cmd = (effective_cmd == "validate" || effective_cmd == "self-collision" ||
                               effective_cmd == "batch" || is_render_check);

    if (!dr.ok) {
        std::optional<bool> failed_check;
        if (effective_cmd == "batch" && !parsed_resp.is_discarded() &&
            parsed_resp.contains("error") && parsed_resp["error"].is_object() &&
            parsed_resp["error"].contains("code") && parsed_resp["error"]["code"].is_string()) {
            const std::string ec = parsed_resp["error"]["code"].get<std::string>();
            if (ec == "validation_failed" || ec == "collision_failed" || ec == "framing_clipped") {
                failed_check = false;
            }
        }
        (void)emitAnnotatedJson(dr.json, /*output_written=*/any_render_written, failed_check);
        return 1;
    }

    // Evaluate semantic check outcomes (validate / self-collision, including batch steps)
    // BEFORE persisting any file or returning stdout early.
    const bool checks_ok = !parsed_resp.is_discarded() && responsePassesSemanticChecks(parsed_resp);
    if (!checks_ok) {
        (void)emitAnnotatedJson(dr.json, /*output_written=*/any_render_written,
                                is_check_cmd ? std::optional<bool>(false) : std::nullopt);
        return 1;
    }

    bool output_written = any_render_written;
    if (!dry_run && !write_dest.empty()) {
        if (write_dest == "-") {
            for (const auto& w : pose_warnings) {
                err << "Warning: " << w << '\n';
            }
            if (!parsed_resp.is_discarded() && parsed_resp.is_object()) {
                auto emitWarnings = [&](const json& obj) {
                    if (!obj.contains("warnings") || !obj["warnings"].is_array()) return;
                    for (const auto& w : obj["warnings"]) {
                        if (w.is_string()) {
                            err << "Warning: " << w.get<std::string>() << '\n';
                        }
                    }
                };
                emitWarnings(parsed_resp);
                if (parsed_resp.contains("result") && parsed_resp["result"].is_object() &&
                    parsed_resp["result"].contains("steps") &&
                    parsed_resp["result"]["steps"].is_array()) {
                    for (const auto& step : parsed_resp["result"]["steps"]) {
                        if (step.is_object()) emitWarnings(step);
                    }
                }
            }
            out << urdf::exportRobotToString(*robot);
            return flushOutput(out, err);
        }
        bool already_exists = false;
        if (!urdf::exportRobot(*robot, write_dest, /*allow_replace=*/in_place || overwrite,
                               &already_exists)) {
            const std::string err_json = agent::makeErrorResponseJson(
                "", cmd, already_exists ? "file_exists" : "write_failed",
                already_exists ? fmt::format("Output file '{}' already exists (pass --overwrite "
                                             "to replace it).",
                                             write_dest)
                               : fmt::format("Failed to write URDF to '{}'.", write_dest),
                "", "", history.revision(), robot->poseRevision(), /*pretty=*/true);
            (void)emitAnnotatedJson(err_json, /*output_written=*/any_render_written,
                                    is_check_cmd ? std::optional<bool>(true) : std::nullopt);
            return 1;
        }
        output_written = true;
        written_paths.push_back(write_dest);
        if (effective_cmd == "export-urdf") {
            json exported_resp = {
                {"protocol", agent::kProtocolVersion},
                {"ok", true},
                {"cmd", "export-urdf"},
                {"changed", false},
                {"output_written", true},
                {"written_paths", written_paths},
                {"result", {{"exported", write_dest}}},
            };
            out << exported_resp.dump(2) << '\n';
            return flushOutput(out, err);
        }
    }

    return emitAnnotatedJson(dr.json, output_written,
                             is_check_cmd ? std::optional<bool>(true) : std::nullopt);
}

}  // namespace

bool shouldRunHeadless(int argc, char* argv[]) {
    bool saw_positional = false;
    for (int i = 1; i < argc; ++i) {
        if (!argv[i]) continue;
        const std::string arg(argv[i]);
        if (arg == "-v") {
            if (i + 1 < argc && argv[i + 1] && parseVerbosityToken(argv[i + 1]).has_value()) {
                ++i;
            }
            continue;
        }
        if (arg == "--agent-bridge" || arg == "--headless") {
            continue;
        }
        if (!arg.empty() && arg[0] == '-') {
            return true;
        }
        if (!saw_positional) {
            saw_positional = true;
            if (!editor::hasUrdfExtension(arg) && isKnownSubcommand(arg)) {
                return true;
            }
        }
    }
    return false;
}

void printUsage(std::ostream& out, const std::string& prog_name) {
    out << "Usage:\n"
        << "  " << prog_name
        << " [--agent-bridge] [--headless] [robot.urdf|robot.xacro]   Launch GUI / hidden bridge\n"
        << "  " << prog_name
        << " <command> <file|--new [name]> [options]                  Headless JSON CLI\n"
        << "  " << prog_name
        << " live <command> [options]                                 Control live bridge\n"
        << "  " << prog_name
        << " capabilities | skill [show|install]                      Agent discovery\n\n"
        << "Global options:\n"
        << "  -h, --help                Show this help message and exit\n"
        << "  -v [level]                Set log verbosity (e.g. INFO, WARNING, 1)\n\n"
        << "Commands (all emit structured JSON):\n"
        << "  Inspect:   tree, get-robot, get-link, get-joint, get-materials, get-pose,\n"
        << "             get-transform [--link L|--joint J|--links L1,L2|--joints J1,J2], bounds,\n"
        << "             validate [--strict], stats, self-collision [--min-tested-pairs N]\n"
        << "             [--require-full-coverage], export-urdf\n"
        << "  Structure: rename-robot, add-joint, delete-link, delete-joint, reparent-joint,\n"
        << "             rename-link, rename-joint, clone-subtree [--find S --replace R\n"
        << "             --xyz x,y,z --rpy r,p,y], mirror-subtree\n"
        << "  Edit:      update-link, update-joint, compute-inertia [--all|--indices i,j\n"
        << "             [--mass-fractions f0,f1]], fit-collision, add-compound --shape JSON\n"
        << "             [--target visual|collision|both] [--material M] [--name-prefix P],\n"
        << "             material-add, material-update, material-rename, material-delete\n"
        << "  Pose/View: set-pose [--strict], render, select (live)\n"
        << "  Session:   live list [--pid P], live status, live new, live open, live reload,\n"
        << "             live save, live undo, live redo, batch [--summary] [--group-undo], "
           "request\n\n"
        << "Headless & input options:\n"
        << "  --new [name]              Start from a new empty robot (default root: base_link)\n"
        << "  --pose <file.json|yaml>   Apply >=1 joint positions from strict JSON or flat YAML\n"
        << "  --xacro-arg <name=value>  Pass a <xacro:arg> override for .xacro inputs\n"
        << "  --args <json>             Pass structured JSON args for any subcommand\n"
        << "  --args-file <path|->      Read structured JSON args from file or stdin\n"
        << "  --file <path> | --stdin   Batch/request JSON input source\n"
        << "  --summary                 Omit per-step mutation payloads in batch output\n"
        << "  --group-undo              Collapse batch document edits into one undo step "
           "(excludes set-pose)\n"
        << "  -o, --output <out|->      Write URDF (or PNG for 'render'); '-' writes raw XML\n"
        << "  --in-place                Overwrite the input .urdf/.xml file atomically\n"
        << "  --overwrite               Allow -o to replace an existing file\n"
        << "  --dry-run                 Validate & return result JSON without writing\n\n"
        << "Render options (headless 'render' and 'live render'):\n"
        << "  --view iso|front|back|left|right|top|bottom   Preset camera view\n"
        << "  --views iso,front,az=-35:el=20,back           Multi-view sheet (or '{view}' in -o)\n"
        << "  --azimuth DEG --elevation DEG                 Auto-framed custom spherical view\n"
        << "  --eye x,y,z [--target x,y,z] [--auto-fit]     Explicit camera (auto-fit keeps dir)\n"
        << "  --ortho|--persp [--ortho-height M|--fov DEG]  Projection & scale/FOV\n"
        << "  --margin F                Viewport framing margin in [0, 0.45) (default 0.08; "
           "ignored "
           "with explicit --ortho-height or perspective --eye without --auto-fit)\n"
        << "  --bg #RRGGBB[AA]|r,g,b[,a]  Background color (default LIGHTGRAY, or #E8ECF0 studio)\n"
        << "  --lighting default|studio Lighting rig preset (default: default)\n"
        << "  --ground-shadow           Draw planar projected ground shadow & report shadow "
           "bounds\n"
        << "  --frame-shadow            With --ground-shadow: include shadow in auto-fit & clip "
           "checks\n"
        << "  --labels | --no-labels    Toggle non-overlapping contact-sheet label bars\n"
        << "  --fail-on-clipping        Exit 1 with check_passed=false if any view clips or is "
           "empty (still writes PNG)\n"
        << "  --aa | --no-aa            Force or disable 2x supersampling (default: auto <=2048)\n"
        << "  --focus|--focus-link <L>  Frame a specific link instead of the whole robot\n"
        << "  --focus-joint <J>         Center on a joint origin and frame its child link\n"
        << "  --focus-subtree           With --focus/--focus-joint: include all descendant links\n"
        << "  --overlays visuals,collisions,frames,inertials,grid,xray,self-collisions\n"
        << "                            (default: visuals,grid; use --overlays visuals for "
           "clean renders)\n"
        << "  --size WxH                Image/tile dimensions in 64..4096 (default 1024x768; "
           "640x480/tile on contact sheets)\n\n"
        << "Run '" << prog_name << " live --help' or '" << prog_name
        << " capabilities' for live IPC and full nested JSON schemas.\n";
}

int runHeadless(const std::vector<std::string>& args, std::ostream& out, std::ostream& err,
                std::istream* in) {
    // Peel off optional leading -v [level] flags before the subcommand or --help.
    std::optional<loguru::Verbosity> leading_verbosity;
    size_t idx = 0;
    while (idx < args.size() && args[idx] == "-v") {
        if (idx + 1 < args.size()) {
            if (const auto parsed_v = parseVerbosityToken(args[idx + 1])) {
                leading_verbosity = parsed_v;
                idx += 2;
                continue;
            }
        }
        leading_verbosity = loguru::Verbosity_INFO;
        ++idx;
    }

    if (idx >= args.size() || args[idx] == "-h" || args[idx] == "--help") {
        printUsage(out);
        return flushOutput(out, err);
    }

    const std::string& first = args[idx];
    if (isKnownSubcommand(first)) {
        std::vector<std::string> sub_args(args.begin() + static_cast<std::ptrdiff_t>(idx),
                                          args.end());
        return runHeadlessSubcommand(sub_args, leading_verbosity, out, err, in);
    }

    if (first == "--headless") {
        err << "Error: '--headless' launches the hidden IPC bridge only when passed directly to "
               "'urdf-editor --headless [robot.urdf]' (not as a headless CLI subcommand).\n";
        return 2;
    }

    if (!first.empty() && first[0] == '-') {
        err << "Error: unknown option '" << first << "'.\n";
    } else {
        err << "Error: unknown command '" << first << "'.\n";
    }
    printUsage(err);
    return 2;
}

}  // namespace cli
