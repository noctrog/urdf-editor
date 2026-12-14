#include <cli.h>
#include <editor_utils.h>
#include <fmt/format.h>
#include <robot.h>
#include <xacro.h>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <loguru.hpp>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace cli {

namespace {

// Escapes input for safe embedding inside a JSON string literal.
std::string jsonEscape(const std::string& input) {
    std::string out;
    out.reserve(input.size() + 8);
    for (char ch : input) {
        const auto c = static_cast<unsigned char>(ch);
        switch (c) {
            case '"':
                out += "\\\"";
                break;
            case '\\':
                out += "\\\\";
                break;
            case '\b':
                out += "\\b";
                break;
            case '\f':
                out += "\\f";
                break;
            case '\n':
                out += "\\n";
                break;
            case '\r':
                out += "\\r";
                break;
            case '\t':
                out += "\\t";
                break;
            default:
                if (c < 0x20) {
                    out += fmt::format("\\u{:04x}", static_cast<unsigned int>(c));
                } else {
                    out.push_back(ch);
                }
                break;
        }
    }
    return out;
}

// Returns v widened to double, or 0.0 when v is NaN or infinite (for valid JSON/text output).
double finiteOrZero(float v) { return std::isfinite(v) ? static_cast<double>(v) : 0.0; }

// Parses a loguru verbosity token such as "INFO", "WARNING", "OFF", or an integer ("2", "-1").
std::optional<loguru::Verbosity> parseVerbosityToken(const std::string& token) {
    if (token.empty()) return std::nullopt;
    const loguru::Verbosity named = loguru::get_verbosity_from_name(token.c_str());
    if (named != loguru::Verbosity_INVALID) {
        return named;
    }
    char* end = nullptr;
    const long num = std::strtol(token.c_str(), &end, 10);
    if (end != token.c_str() && *end == '\0' && num >= loguru::Verbosity_OFF &&
        num <= loguru::Verbosity_MAX) {
        return static_cast<loguru::Verbosity>(num);
    }
    return std::nullopt;
}

// Returns true if paths a and b refer to the same file on disk (including symlinks/hardlinks).
bool pathsResolveToSameFile(const std::string& a, const std::string& b) {
    std::error_code ec;
    const std::filesystem::path pa(a);
    const std::filesystem::path pb(b);
    if (std::filesystem::exists(pa, ec) && !ec && std::filesystem::exists(pb, ec) && !ec) {
        if (std::filesystem::equivalent(pa, pb, ec) && !ec) return true;
    }
    ec.clear();
    const std::filesystem::path ca = std::filesystem::weakly_canonical(pa, ec);
    std::error_code ec2;
    const std::filesystem::path cb = std::filesystem::weakly_canonical(pb, ec2);
    if (!ec && !ec2) {
        return ca == cb;
    }
    return pa.lexically_normal() == pb.lexically_normal();
}

// Parsed headless CLI flags and file operands.
struct Options {
    bool help = false;
    std::optional<loguru::Verbosity> verbosity;
    bool validate = false;
    bool strict = false;
    bool stats = false;
    bool self_collision = false;
    bool json = false;
    std::string input_file;
    std::string pose_file;
    std::string export_urdf;
    std::vector<std::pair<std::string, std::string>> xacro_args;
};

// Aggregated validation, statistics, and self-collision results for one headless run.
struct ReportData {
    std::vector<urdf::ValidationMessage> validation_msgs;
    size_t error_count = 0;
    size_t warning_count = 0;
    urdf::RobotStats stats;
    urdf::Robot::CenterOfMass com;
    urdf::SelfCollisionReport collision_report;

    // Returns true when validation found no errors (and no warnings when strict is enabled).
    bool validationOk(bool strict) const {
        return error_count == 0 && (!strict || warning_count == 0);
    }

    // Returns true when no self-collisions occurred and no collision geometries were skipped.
    bool selfCollisionOk() const {
        return collision_report.pairs.empty() && collision_report.skipped_geometries.empty();
    }
};

// Returns true when val is empty or looks like another flag instead of an option operand.
bool isMissingOptionOperand(const std::string& val, bool allow_dash) {
    if (val.empty()) return true;
    if (allow_dash && val == "-") return false;
    return val[0] == '-';
}

// Parses headless CLI flags from args into opt. Returns 0 on success or 2 on usage error.
int parseOptions(const std::vector<std::string>& args, Options& opt, std::ostream& err) {
    for (size_t i = 0; i < args.size(); ++i) {
        const std::string& arg = args[i];
        if (arg == "-h" || arg == "--help") {
            opt.help = true;
            return 0;
        }
        if (arg == "-v") {
            if (i + 1 < args.size()) {
                if (const auto parsed_v = parseVerbosityToken(args[i + 1])) {
                    opt.verbosity = parsed_v;
                    ++i;
                    continue;
                }
            }
            opt.verbosity = loguru::Verbosity_INFO;
            continue;
        }
        if (arg == "--validate") {
            opt.validate = true;
        } else if (arg == "--strict") {
            opt.strict = true;
        } else if (arg == "--stats") {
            opt.stats = true;
        } else if (arg == "--self-collision") {
            opt.self_collision = true;
        } else if (arg == "--json") {
            opt.json = true;
        } else if (arg == "--pose") {
            if (i + 1 >= args.size() || isMissingOptionOperand(args[i + 1], false)) {
                err << "Error: --pose requires a non-empty file path.\n";
                return 2;
            }
            opt.pose_file = args[++i];
        } else if (arg == "--export-urdf") {
            if (i + 1 >= args.size() || isMissingOptionOperand(args[i + 1], true)) {
                err << "Error: --export-urdf requires a non-empty output path (or '-' for "
                       "stdout).\n";
                return 2;
            }
            opt.export_urdf = args[++i];
        } else if (arg == "--xacro-arg") {
            if (i + 1 >= args.size() || isMissingOptionOperand(args[i + 1], false)) {
                err << "Error: --xacro-arg requires a name=value argument.\n";
                return 2;
            }
            const std::string& kv = args[++i];
            const size_t eq = kv.find('=');
            const std::string name = (eq != std::string::npos) ? kv.substr(0, eq) : "";
            if (eq == std::string::npos || name.empty() || name[0] == '-' ||
                name.find(':') != std::string::npos) {
                err << "Error: --xacro-arg expects a valid name=value, got '" << kv << "'.\n";
                return 2;
            }
            opt.xacro_args.emplace_back(name, kv.substr(eq + 1));
        } else if (!arg.empty() && arg[0] == '-') {
            err << "Error: unknown option '" << arg << "'. Use --help for usage.\n";
            return 2;
        } else {
            if (!opt.input_file.empty()) {
                err << "Error: multiple input files specified ('" << opt.input_file << "' and '"
                    << arg << "').\n";
                return 2;
            }
            opt.input_file = arg;
        }
    }

    if (opt.input_file.empty()) {
        err << "Error: missing input URDF or .xacro file.\n";
        return 2;
    }
    const bool has_report_action = opt.validate || opt.stats || opt.self_collision;
    if (!has_report_action && opt.export_urdf.empty()) {
        err << "Error: specify at least one action (--validate, --stats, --self-collision, or "
               "--export-urdf).\n";
        return 2;
    }
    if (opt.strict && !opt.validate) {
        err << "Error: --strict requires --validate.\n";
        return 2;
    }
    if (!opt.xacro_args.empty() && !editor::isXacroPath(opt.input_file)) {
        err << "Error: --xacro-arg can only be used with a .xacro input file.\n";
        return 2;
    }
    if (opt.export_urdf == "-" && (has_report_action || opt.json)) {
        err << "Error: --export-urdf - cannot be combined with --validate, --stats, "
               "--self-collision, or --json (stdout would mix XML and report output).\n";
        return 2;
    }
    if (!opt.export_urdf.empty() && opt.export_urdf != "-") {
        for (const std::string* input_path : {&opt.input_file, &opt.pose_file}) {
            if (!input_path->empty() && pathsResolveToSameFile(*input_path, opt.export_urdf)) {
                err << "Error: --export-urdf output path must not overwrite the input file '"
                    << *input_path << "'.\n";
                return 2;
            }
        }
    }
    return 0;
}

// Writes a runtime error to err and, when --json is active, emits a structured JSON error payload.
void reportRuntimeError(const Options& opt, const std::string& message, std::ostream& out,
                        std::ostream& err) {
    err << "Error: " << message << '\n';
    if (opt.json) {
        out << "{\n"
            << "  \"ok\": false,\n"
            << "  \"file\": \"" << jsonEscape(opt.input_file) << "\",\n"
            << "  \"error\": \"" << jsonEscape(message) << "\"\n"
            << "}\n";
    }
}

// Loads a URDF or expands a .xacro input file for headless inspection; returns nullptr on failure.
urdf::RobotPtr loadRobotForCli(const Options& opt, std::string& error_out) {
    if (editor::isXacroPath(opt.input_file)) {
        const urdf::XacroResult xres = urdf::expandXacroFile(opt.input_file, opt.xacro_args);
        if (!xres.ok) {
            error_out = xres.error;
            return nullptr;
        }
        std::error_code dir_ec;
        const std::filesystem::path abs_in = std::filesystem::absolute(opt.input_file, dir_ec);
        const std::string urdf_dir = (!dir_ec ? abs_in : std::filesystem::path(opt.input_file))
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

    auto res = urdf::buildRobot(opt.input_file.c_str());
    if (!res.value) {
        error_out = res.error;
        return nullptr;
    }
    return *res.value;
}

// Reads joint positions from a YAML file and applies them to robot; returns false on error.
bool applyPoseFile(const std::string& pose_file, urdf::Robot& robot, std::string& error_out) {
    std::error_code ec;
    if (!std::filesystem::is_regular_file(pose_file, ec)) {
        error_out =
            fmt::format("pose file '{}' does not exist or is not a regular file.", pose_file);
        return false;
    }
    std::ifstream pose_in(pose_file);
    if (!pose_in.is_open()) {
        error_out = fmt::format("could not open pose file '{}'.", pose_file);
        return false;
    }
    std::ostringstream buf;
    buf << pose_in.rdbuf();
    const auto pose_map = editor::parseJointPositionsYaml(buf.str());
    if (pose_map.empty()) {
        error_out =
            fmt::format("pose file '{}' contains no valid 'joint: value' entries.", pose_file);
        return false;
    }
    if (editor::applyJointPositions(robot, pose_map, true) == 0) {
        error_out = fmt::format(
            "none of the joints in pose file '{}' matched an articulated joint in the robot.",
            pose_file);
        return false;
    }
    return true;
}

// Serializes the requested validation, stats, and self-collision results to out as JSON.
void writeJsonReport(const Options& opt, const urdf::Robot& robot, const ReportData& data, bool ok,
                     std::ostream& out) {
    out << "{\n"
        << "  \"ok\": " << (ok ? "true" : "false") << ",\n"
        << "  \"file\": \"" << jsonEscape(opt.input_file) << "\",\n"
        << "  \"robot\": \"" << jsonEscape(robot.getName()) << "\"";

    if (opt.validate) {
        out << ",\n  \"validation\": {\n"
            << "    \"ok\": " << (data.validationOk(opt.strict) ? "true" : "false") << ",\n"
            << "    \"errors\": " << data.error_count << ",\n"
            << "    \"warnings\": " << data.warning_count << ",\n"
            << "    \"messages\": [";
        for (size_t i = 0; i < data.validation_msgs.size(); ++i) {
            const auto& m = data.validation_msgs[i];
            out << (i == 0 ? "\n" : ",\n") << "      {\"level\": \""
                << (m.level == urdf::ValidationMessage::kError ? "error" : "warning")
                << "\", \"message\": \"" << jsonEscape(m.message) << "\"}";
        }
        out << (data.validation_msgs.empty() ? "]\n  }" : "\n    ]\n  }");
    }

    if (opt.stats) {
        out << ",\n  \"stats\": {\n"
            << "    \"links\": " << data.stats.link_count << ",\n"
            << "    \"joints\": " << data.stats.joint_count << ",\n"
            << "    \"dof\": " << data.stats.dof_count << ",\n"
            << fmt::format("    \"total_mass\": {:.6f},\n", finiteOrZero(data.stats.total_mass));
        if (data.com.total_mass > 0.0F) {
            out << fmt::format("    \"center_of_mass\": [{:.6f}, {:.6f}, {:.6f}],\n",
                               finiteOrZero(data.com.position.x), finiteOrZero(data.com.position.y),
                               finiteOrZero(data.com.position.z));
        } else {
            out << "    \"center_of_mass\": null,\n";
        }
        out << "    \"has_bounds\": " << (data.stats.has_bounds ? "true" : "false") << ",\n";
        if (data.stats.has_bounds) {
            out << fmt::format("    \"bounds_size\": [{:.6f}, {:.6f}, {:.6f}]\n",
                               finiteOrZero(data.stats.bounds_size.x),
                               finiteOrZero(data.stats.bounds_size.y),
                               finiteOrZero(data.stats.bounds_size.z));
        } else {
            out << "    \"bounds_size\": null\n";
        }
        out << "  }";
    }

    if (opt.self_collision) {
        const auto& pairs = data.collision_report.pairs;
        const auto& skipped = data.collision_report.skipped_geometries;
        out << ",\n  \"self_collisions\": {\n"
            << "    \"ok\": " << (data.selfCollisionOk() ? "true" : "false") << ",\n"
            << "    \"complete\": " << (skipped.empty() ? "true" : "false") << ",\n"
            << "    \"count\": " << pairs.size() << ",\n"
            << "    \"pairs\": [";
        for (size_t i = 0; i < pairs.size(); ++i) {
            const std::string a = pairs[i].link_a ? pairs[i].link_a->link.name : "";
            const std::string b = pairs[i].link_b ? pairs[i].link_b->link.name : "";
            out << (i == 0 ? "\n" : ",\n") << "      [\"" << jsonEscape(a) << "\", \""
                << jsonEscape(b) << "\"]";
        }
        out << (pairs.empty() ? "],\n" : "\n    ],\n");
        out << "    \"skipped_geometries\": [";
        for (size_t i = 0; i < skipped.size(); ++i) {
            out << (i == 0 ? "\n" : ",\n") << "      \"" << jsonEscape(skipped[i]) << "\"";
        }
        out << (skipped.empty() ? "]\n  }" : "\n    ]\n  }");
    }

    out << "\n}\n";
}

// Writes human-readable validation, stats, and self-collision results to out.
void writeTextReport(const Options& opt, const urdf::Robot& robot, const ReportData& data,
                     std::ostream& out) {
    if (opt.validate) {
        for (const auto& msg : data.validation_msgs) {
            out << (msg.level == urdf::ValidationMessage::kError ? "[ERROR] " : "[WARNING] ")
                << msg.message << '\n';
        }
        out << fmt::format("Validation: {} error(s), {} warning(s)\n", data.error_count,
                           data.warning_count);
    }

    if (opt.stats) {
        out << fmt::format("Robot: {}\n", robot.getName());
        out << fmt::format("Links: {}  Joints: {} ({} DOF)  Mass: {:.4f} kg\n",
                           data.stats.link_count, data.stats.joint_count, data.stats.dof_count,
                           finiteOrZero(data.stats.total_mass));
        if (data.com.total_mass > 0.0F) {
            out << fmt::format("Center of Mass: ({:.4f}, {:.4f}, {:.4f}) m\n",
                               finiteOrZero(data.com.position.x), finiteOrZero(data.com.position.y),
                               finiteOrZero(data.com.position.z));
        }
        if (data.stats.has_bounds) {
            out << fmt::format(
                "Bounds: {:.4f} x {:.4f} x {:.4f} m\n", finiteOrZero(data.stats.bounds_size.x),
                finiteOrZero(data.stats.bounds_size.y), finiteOrZero(data.stats.bounds_size.z));
        }
    }

    if (opt.self_collision) {
        const auto& pairs = data.collision_report.pairs;
        const auto& skipped = data.collision_report.skipped_geometries;
        out << fmt::format("Self-collisions: {}\n", pairs.size());
        for (const auto& pair : pairs) {
            if (!pair.link_a || !pair.link_b) continue;
            out << fmt::format("  {} <-> {}\n", pair.link_a->link.name, pair.link_b->link.name);
        }
        if (!skipped.empty()) {
            out << fmt::format("Skipped collision geometries: {}\n", skipped.size());
            for (const auto& reason : skipped) {
                out << "  [INCOMPLETE] " << reason << '\n';
            }
        }
    }
}

}  // namespace

bool shouldRunHeadless(int argc, char* argv[]) {
    for (int i = 1; i < argc; ++i) {
        if (!argv[i]) continue;
        const std::string arg(argv[i]);
        if (arg == "-v") {
            if (i + 1 < argc && argv[i + 1] && parseVerbosityToken(argv[i + 1]).has_value()) {
                ++i;
            }
            continue;
        }
        if (!arg.empty() && arg[0] == '-') {
            return true;
        }
    }
    return false;
}

void printUsage(std::ostream& out, const std::string& prog_name) {
    out << "Usage: " << prog_name << " [options] <robot.urdf|robot.xacro>\n\n"
        << "When invoked without headless flags, launches the interactive 3D GUI.\n\n"
        << "Headless CLI options:\n"
        << "  -h, --help                Show this help message and exit\n"
        << "  -v [level]                Set log verbosity (e.g. INFO, WARNING, 1)\n"
        << "  --validate                Validate URDF structure (exit 1 on errors)\n"
        << "  --strict                  Treat validation warnings as errors (requires --validate)\n"
        << "  --stats                   Print link/joint/DOF counts, mass, CoM, and bounds\n"
        << "  --self-collision          Check non-adjacent links using OBB/sphere SAT bounds\n"
        << "                            (exit 1 on collisions or unreadable collision meshes)\n"
        << "  --pose <file.yaml>        Apply joint positions from YAML before checks\n"
        << "  --xacro-arg <name=value>  Pass a <xacro:arg> override for .xacro inputs\n"
        << "  --export-urdf <out|->     Export normalized URDF to file (or '-' for stdout)\n"
        << "  --json                    Format --validate/--stats/--self-collision as JSON\n";
}

int runHeadless(const std::vector<std::string>& args, std::ostream& out, std::ostream& err) {
    Options opt;
    if (const int parse_rc = parseOptions(args, opt, err); parse_rc != 0) {
        return parse_rc;
    }
    if (opt.help) {
        printUsage(out);
        out.flush();
        if (!out.good()) {
            err << "Error: failed to write output.\n";
            return 1;
        }
        return 0;
    }

    // Suppress noisy INFO logs in headless mode unless the user explicitly requested verbosity.
    struct VerbosityGuard {
        loguru::Verbosity saved;
        ~VerbosityGuard() { loguru::g_stderr_verbosity = saved; }
    } verbosity_guard{loguru::g_stderr_verbosity};
    loguru::g_stderr_verbosity = opt.verbosity.value_or(loguru::Verbosity_WARNING);

    std::string runtime_error;
    urdf::RobotPtr robot = loadRobotForCli(opt, runtime_error);
    if (!robot) {
        reportRuntimeError(opt, runtime_error, out, err);
        return 1;
    }

    if (!opt.pose_file.empty()) {
        if (!applyPoseFile(opt.pose_file, *robot, runtime_error)) {
            reportRuntimeError(opt, runtime_error, out, err);
            return 1;
        }
    } else {
        robot->forwardKinematics();
    }

    bool failed = false;
    ReportData data;
    if (opt.validate) {
        data.validation_msgs = robot->validate();
        for (const auto& msg : data.validation_msgs) {
            if (msg.level == urdf::ValidationMessage::kError) {
                ++data.error_count;
            } else {
                ++data.warning_count;
            }
        }
        if (!data.validationOk(opt.strict)) {
            failed = true;
        }
    }
    if (opt.stats) {
        data.stats = urdf::computeRobotStats(*robot);
        data.com = robot->computeCenterOfMass();
    }
    if (opt.self_collision) {
        data.collision_report = urdf::detectSelfCollisionsDetailed(*robot);
        if (!data.selfCollisionOk()) {
            failed = true;
        }
    }

    if (!opt.export_urdf.empty() && !failed) {
        if (opt.export_urdf == "-") {
            out << urdf::exportRobotToString(*robot);
        } else if (!urdf::exportRobot(*robot, opt.export_urdf)) {
            reportRuntimeError(opt, fmt::format("failed to export URDF to '{}'.", opt.export_urdf),
                               out, err);
            return 1;
        }
    }

    if (opt.validate || opt.stats || opt.self_collision) {
        if (opt.json) {
            writeJsonReport(opt, *robot, data, !failed, out);
        } else {
            writeTextReport(opt, *robot, data, out);
        }
    }

    out.flush();
    if (!out.good()) {
        err << "Error: failed to write output.\n";
        return 1;
    }
    return failed ? 1 : 0;
}

}  // namespace cli
