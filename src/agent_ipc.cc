#include <agent_ipc.h>
#include <fmt/format.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <loguru.hpp>
#include <nlohmann/json.hpp>
#include <random>
#include <sstream>
#include <utility>
#include <vector>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
// clang-format off
#include <windows.h>
#include <sddl.h>
// clang-format on
#else
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/un.h>
#include <unistd.h>

#include <csignal>
#endif

namespace ipc {

using json = nlohmann::json;

namespace {

// Maximum number of concurrent connected IPC clients (and named-pipe instances on Windows).
constexpr size_t kMaxClients = 8;
// Maximum accepted NDJSON response line size in bytes (16 MiB).
constexpr size_t kMaxResponseBytes = 16 * 1024 * 1024;  // 16 MiB
// Default deadline for a connected client to send a complete NDJSON request frame.
constexpr auto kClientReadTimeout = std::chrono::seconds(5);
// Default deadline for a complete buffered frame waiting to be dispatched by poll().
constexpr auto kClientQueueTimeout = std::chrono::seconds(30);
// Default deadline for flushing a serialized response back to a client.
constexpr auto kClientWriteTimeout = std::chrono::seconds(5);
#ifdef _WIN32
// Grace period waiting for a Win32 pipe client to close after receiving its response.
constexpr auto kDrainTimeout = std::chrono::seconds(2);
// Per-client overlapped ReadFile staging buffer size in bytes on Windows.
constexpr size_t kWinIoBufSize = 16384;
// Upper bound on immediate ReadFile iterations per client per poll() tick on Windows.
constexpr size_t kWinMaxReadsPerPoll = 64;
#endif

// Framing status of the first LF-delimited request buffered from a client.
enum class FrameState { kIncomplete, kReady, kTooLarge };

// Evaluates the first LF-delimited frame in read_buf independently of trailing pipelined bytes.
// Searches for '\n' starting at search_from so incremental reads remain O(N).
FrameState inspectIncomingFrame(const std::string& read_buf, size_t search_from, size_t& nl_out) {
    if (nl_out == std::string::npos) {
        nl_out = read_buf.find('\n', search_from);
    }
    if (nl_out != std::string::npos) {
        const size_t payload_len =
            (nl_out > 0 && read_buf[nl_out - 1] == '\r') ? (nl_out - 1) : nl_out;
        return payload_len > kMaxRequestBytes ? FrameState::kTooLarge : FrameState::kReady;
    }
    // Without '\n', at most one trailing '\r' may precede the terminating '\n'.
    const size_t max_incomplete =
        (!read_buf.empty() && read_buf.back() == '\r') ? (kMaxRequestBytes + 1) : kMaxRequestBytes;
    return read_buf.size() > max_incomplete ? FrameState::kTooLarge : FrameState::kIncomplete;
}

// Serializes a newline-terminated NDJSON error envelope for transport-level failures.
std::string makeTransportErrorResponse(const std::string& code, const std::string& message) {
    json resp = {
        {"protocol", kProtocolVersion},
        {"ok", false},
        {"error", {{"code", code}, {"message", message}}},
    };
    return resp.dump() + "\n";
}

// Extracts the first line from read_buf, invokes handler with exception safety, and ensures a
// trailing newline on the returned NDJSON response.
std::string dispatchFramedRequest(const std::string& read_buf, size_t nl,
                                  const BridgeServer::RequestHandler& handler) {
    std::string line = read_buf.substr(0, nl);
    if (!line.empty() && line.back() == '\r') line.pop_back();
    std::string resp;
    try {
        resp = handler(line);
    } catch (const std::exception& e) {
        resp = makeTransportErrorResponse("internal_error", e.what());
    } catch (...) {
        resp = makeTransportErrorResponse("internal_error",
                                          "Unexpected error while handling IPC request.");
    }
    if (resp.empty() || resp.back() != '\n') resp.push_back('\n');
    return resp;
}

// Returns the value of environment variable name, or an empty string if unset.
std::string getEnvString(const char* name) {
#ifdef _WIN32
    char* buf = nullptr;
    size_t len = 0;
    if (_dupenv_s(&buf, &len, name) == 0 && buf != nullptr) {
        std::string val(buf);
        std::free(buf);
        return val;
    }
    return {};
#else
    if (const char* v = std::getenv(name); v && *v) {
        return std::string(v);
    }
    return {};
#endif
}

// Returns the current OS process ID.
int64_t currentPid() {
#ifdef _WIN32
    return static_cast<int64_t>(GetCurrentProcessId());
#else
    return static_cast<int64_t>(getpid());
#endif
}

// Returns true if id is an 8-to-64-character hexadecimal instance identifier.
bool isValidInstanceId(const std::string& id) {
    if (id.size() < 8 || id.size() > 64) return false;
    return std::all_of(id.begin(), id.end(),
                       [](unsigned char ch) { return std::isxdigit(ch) != 0; });
}

// Computes the expected IPC endpoint path (Unix socket or Win32 named pipe) for an instance.
std::string expectedEndpointFor(const std::filesystem::path& runtime_dir, int64_t pid,
                                const std::string& instance_id) {
#ifdef _WIN32
    (void)runtime_dir;
    return fmt::format("\\\\.\\pipe\\urdf-editor-{}-{}", pid, instance_id.substr(0, 8));
#else
    return (runtime_dir / fmt::format("{}-{}.sock", pid, instance_id.substr(0, 8))).string();
#endif
}

// Returns true if we can confirm that pid is definitely no longer running.
bool isPidConfirmedDead(int64_t pid) {
    if (pid <= 0) return true;
#ifdef _WIN32
    HANDLE h = OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, FALSE, static_cast<DWORD>(pid));
    if (!h) {
        return GetLastError() == ERROR_INVALID_PARAMETER;
    }
    DWORD exit_code = 0;
    const bool dead = GetExitCodeProcess(h, &exit_code) && exit_code != STILL_ACTIVE;
    CloseHandle(h);
    return dead;
#else
    if (kill(static_cast<pid_t>(pid), 0) == -1) {
        return errno == ESRCH;
    }
    return false;
#endif
}

}  // namespace

bool publishTempFile(const std::filesystem::path& tmp, const std::filesystem::path& dest,
                     bool allow_replace, bool& already_exists_out, std::string& error_out) {
    already_exists_out = false;
#ifdef _WIN32
    const DWORD flags = allow_replace ? MOVEFILE_REPLACE_EXISTING : 0;
    if (!MoveFileExW(tmp.c_str(), dest.c_str(), flags)) {
        const DWORD err = GetLastError();
        already_exists_out = (err == ERROR_ALREADY_EXISTS || err == ERROR_FILE_EXISTS);
        std::error_code rm_ec;
        std::filesystem::remove(tmp, rm_ec);
        error_out = already_exists_out
                        ? fmt::format("Destination '{}' already exists.", dest.string())
                        : fmt::format("Failed to move '{}' into place (Win32 error {}).",
                                      dest.string(), err);
        return false;
    }
    return true;
#else
    if (!allow_replace) {
        if (link(tmp.c_str(), dest.c_str()) != 0) {
            const int saved_err = errno;
            already_exists_out = (saved_err == EEXIST);
            std::error_code rm_ec;
            std::filesystem::remove(tmp, rm_ec);
            error_out = already_exists_out
                            ? fmt::format("Destination '{}' already exists.", dest.string())
                            : fmt::format("Failed to publish '{}': {}", dest.string(),
                                          std::strerror(saved_err));
            return false;
        }
        std::error_code rm_ec;
        std::filesystem::remove(tmp, rm_ec);
        return true;
    }
    std::error_code ec;
    std::filesystem::rename(tmp, dest, ec);
    if (ec) {
        std::error_code rm_ec;
        std::filesystem::remove(tmp, rm_ec);
        error_out = fmt::format("Failed to replace '{}': {}", dest.string(), ec.message());
        return false;
    }
    return true;
#endif
}

bool writeFileAtomically(const std::filesystem::path& dest, const std::string& content,
                         bool allow_replace, bool& already_exists_out, std::string& error_out,
                         bool private_mode) {
    already_exists_out = false;
    const std::filesystem::path dir =
        dest.has_parent_path() ? dest.parent_path() : std::filesystem::path(".");
    const std::filesystem::path tmp =
        dir / fmt::format(".{}.tmp.{}.{}", dest.filename().string(), currentPid(),
                          generateRandomId().substr(0, 8));
    {
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        if (!out.is_open()) {
            error_out =
                fmt::format("Failed to open temporary file '{}' for writing.", tmp.string());
            return false;
        }
        out.write(content.data(), static_cast<std::streamsize>(content.size()));
        out.flush();
        if (!out.good()) {
            out.close();
            std::error_code ec;
            std::filesystem::remove(tmp, ec);
            error_out = fmt::format("Failed to write temporary file '{}'.", tmp.string());
            return false;
        }
        out.close();
        if (out.fail()) {
            std::error_code ec;
            std::filesystem::remove(tmp, ec);
            error_out = fmt::format("Failed to close temporary file '{}'.", tmp.string());
            return false;
        }
    }
#ifndef _WIN32
    if (private_mode && chmod(tmp.c_str(), 0600) != 0) {
        const int saved_err = errno;
        std::error_code ec;
        std::filesystem::remove(tmp, ec);
        error_out = fmt::format("Failed to chmod '{}': {}", tmp.string(), std::strerror(saved_err));
        return false;
    }
#else
    (void)private_mode;
#endif
    return publishTempFile(tmp, dest, allow_replace, already_exists_out, error_out);
}

namespace {

// Validates that an existing runtime directory is a real, private user-owned directory.
bool validateSecureRuntimeDir(const std::filesystem::path& dir, std::string& error_out) {
    if (dir.empty()) {
        error_out = "Could not determine runtime directory for agent IPC.";
        return false;
    }
#ifdef _WIN32
    std::error_code ec;
    const auto st = std::filesystem::symlink_status(dir, ec);
    if (ec || !std::filesystem::is_directory(st) || std::filesystem::is_symlink(st)) {
        error_out = fmt::format("Runtime path '{}' is not a real directory.", dir.string());
        return false;
    }
    return true;
#else
    struct stat st = {};
    if (lstat(dir.c_str(), &st) != 0) {
        error_out = fmt::format("Cannot stat runtime directory '{}': {}", dir.string(),
                                std::strerror(errno));
        return false;
    }
    if (!S_ISDIR(st.st_mode)) {
        error_out = fmt::format("Runtime path '{}' is not a real directory.", dir.string());
        return false;
    }
    if (st.st_uid != geteuid()) {
        error_out =
            fmt::format("Runtime directory '{}' is not owned by the current user.", dir.string());
        return false;
    }
    if ((st.st_mode & 0077) != 0) {
        error_out = fmt::format("Runtime directory '{}' has unsafe permissions ({:o}).",
                                dir.string(), static_cast<unsigned>(st.st_mode & 0777));
        return false;
    }
    return true;
#endif
}

// Ensures runtime_dir exists with private owner-only permissions (0700 on POSIX).
bool ensureSecureRuntimeDir(const std::filesystem::path& dir, std::string& error_out) {
    if (dir.empty()) {
        error_out = "Could not determine runtime directory for agent IPC.";
        return false;
    }
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    if (ec) {
        error_out =
            fmt::format("Failed to create runtime directory '{}': {}", dir.string(), ec.message());
        return false;
    }
#ifndef _WIN32
    struct stat st = {};
    if (lstat(dir.c_str(), &st) != 0) {
        error_out = fmt::format("Cannot stat runtime directory '{}': {}", dir.string(),
                                std::strerror(errno));
        return false;
    }
    if (!S_ISDIR(st.st_mode)) {
        error_out = fmt::format("Runtime path '{}' is not a real directory.", dir.string());
        return false;
    }
    if (st.st_uid != geteuid()) {
        error_out =
            fmt::format("Runtime directory '{}' is not owned by the current user.", dir.string());
        return false;
    }
    if ((st.st_mode & 0077) != 0) {
        if (chmod(dir.c_str(), 0700) != 0) {
            error_out = fmt::format("Failed to restrict permissions on '{}': {}", dir.string(),
                                    std::strerror(errno));
            return false;
        }
    }
#endif
    return validateSecureRuntimeDir(dir, error_out);
}

// Parses and validates a <pid>.json registry file, verifying ownership, schema, protocol
// version, optional filename-to-PID match, and expected endpoint path.
std::optional<InstanceInfo> readRegistryFile(const std::filesystem::path& path,
                                             const std::filesystem::path& runtime_dir,
                                             bool require_filename_match) {
#ifndef _WIN32
    struct stat st = {};
    if (lstat(path.c_str(), &st) != 0 || !S_ISREG(st.st_mode) || st.st_uid != geteuid()) {
        return std::nullopt;
    }
#else
    std::error_code st_ec;
    const auto st = std::filesystem::symlink_status(path, st_ec);
    if (st_ec || !std::filesystem::is_regular_file(st) || std::filesystem::is_symlink(st)) {
        return std::nullopt;
    }
#endif
    std::ifstream in(path);
    if (!in.is_open()) return std::nullopt;
    std::ostringstream ss;
    ss << in.rdbuf();
    try {
        json j = json::parse(ss.str());
        if (!j.is_object()) return std::nullopt;
        if (!j.contains("protocol") || !j["protocol"].is_number_integer() ||
            !j.contains("instance_id") || !j["instance_id"].is_string() || !j.contains("pid") ||
            !j["pid"].is_number_integer() || !j.contains("endpoint") ||
            !j["endpoint"].is_string()) {
            return std::nullopt;
        }
        InstanceInfo info;
        info.protocol = j["protocol"].get<int>();
        info.instance_id = j["instance_id"].get<std::string>();
        info.pid = j["pid"].get<int64_t>();
        info.endpoint = j["endpoint"].get<std::string>();
        if (j.contains("file") && j["file"].is_string()) {
            info.file = j["file"].get<std::string>();
        }
        if (j.contains("xacro_source") && j["xacro_source"].is_string()) {
            info.xacro_source = j["xacro_source"].get<std::string>();
        }
        if (j.contains("robot_name") && j["robot_name"].is_string()) {
            info.robot_name = j["robot_name"].get<std::string>();
        }
        if (info.protocol != kProtocolVersion || !isValidInstanceId(info.instance_id) ||
            info.pid <= 0 || info.endpoint.empty()) {
            return std::nullopt;
        }
        if (require_filename_match && path.filename() != fmt::format("{}.json", info.pid)) {
            return std::nullopt;
        }
        if (!runtime_dir.empty()) {
            const std::string expected =
                expectedEndpointFor(runtime_dir, info.pid, info.instance_id);
            if (info.endpoint != expected) {
                return std::nullopt;
            }
        }
        return info;
    } catch (const std::exception&) {
        return std::nullopt;
    }
}

// Returns true if two non-empty paths refer to the same location after weak canonicalization
// (falling back to lexical normalization).
bool pathsMatchCanonical(const std::string& a, const std::string& b) {
    if (a.empty() || b.empty()) return false;
    std::error_code ec1;
    std::error_code ec2;
    const auto ca = std::filesystem::weakly_canonical(std::filesystem::path(a), ec1);
    const auto cb = std::filesystem::weakly_canonical(std::filesystem::path(b), ec2);
    if (!ec1 && !ec2) return ca == cb;
    return std::filesystem::path(a).lexically_normal() ==
           std::filesystem::path(b).lexically_normal();
}

#ifndef _WIN32
// Configures a Unix domain socket fd for non-blocking I/O, close-on-exec, and no SIGPIPE.
bool configureSocketFd(int fd) {
    const int flags = fcntl(fd, F_GETFL, 0);
    if (flags < 0 || fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) return false;
    const int fd_flags = fcntl(fd, F_GETFD, 0);
    if (fd_flags < 0 || fcntl(fd, F_SETFD, fd_flags | FD_CLOEXEC) < 0) return false;
#ifdef SO_NOSIGPIPE
    int one = 1;
    (void)setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
    return true;
}

// Verifies via OS peer credentials that the Unix socket peer runs as the current effective UID.
bool verifyPeerOwner(int fd) {
#if defined(__APPLE__)
    uid_t peer_uid = 0;
    gid_t peer_gid = 0;
    if (getpeereid(fd, &peer_uid, &peer_gid) != 0) return false;
    return peer_uid == geteuid();
#elif defined(__linux__)
    struct ucred cred = {};
    socklen_t len = sizeof(cred);
    if (getsockopt(fd, SOL_SOCKET, SO_PEERCRED, &cred, &len) != 0) return false;
    return cred.uid == geteuid();
#else
    (void)fd;
    return true;
#endif
}

// Sends bytes on a Unix socket while suppressing SIGPIPE via MSG_NOSIGNAL where available.
ssize_t sendNoSigpipe(int fd, const char* data, size_t len) {
#ifdef MSG_NOSIGNAL
    return send(fd, data, len, MSG_NOSIGNAL);
#else
    return send(fd, data, len, 0);
#endif
}

// Safely removes a stale Unix socket only after verifying it is a user-owned socket inside dir.
void removeOwnedSocketIfPresent(const std::filesystem::path& sock_path,
                                const std::filesystem::path& expected_dir) {
    if (sock_path.parent_path() != expected_dir) return;
    struct stat st = {};
    if (lstat(sock_path.c_str(), &st) != 0) return;
    if (!S_ISSOCK(st.st_mode) || st.st_uid != geteuid()) return;
    std::error_code rm_ec;
    std::filesystem::remove(sock_path, rm_ec);
}
#endif  // !_WIN32

}  // namespace

std::string generateRandomId() {
    std::random_device rd;
    std::mt19937_64 gen(rd());
    std::uniform_int_distribution<uint64_t> dist;
    return fmt::format("{:016x}{:016x}", dist(gen), dist(gen));
}

std::filesystem::path defaultRuntimeDir() {
    if (const std::string override_dir = getEnvString("URDF_EDITOR_RUNTIME_DIR");
        !override_dir.empty()) {
        return std::filesystem::path(override_dir);
    }
#ifdef _WIN32
    if (const std::string local = getEnvString("LOCALAPPDATA"); !local.empty()) {
        return std::filesystem::path(local) / "urdf-editor" / "instances";
    }
    return std::filesystem::temp_directory_path() / "urdf-editor-instances";
#elif defined(__APPLE__)
    const std::string suffix = fmt::format("urdf-editor-{}", static_cast<unsigned long>(getuid()));
    if (const std::string tmpdir = getEnvString("TMPDIR"); !tmpdir.empty()) {
        const std::filesystem::path candidate = std::filesystem::path(tmpdir) / suffix;
        // Reserve room for "/<pid>-<id>.sock" within macOS sun_path (104 bytes including NUL).
        if (candidate.string().size() + 28 < sizeof(sockaddr_un::sun_path)) {
            return candidate;
        }
    }
    return std::filesystem::path("/tmp") / suffix;
#else
    if (const std::string xdg = getEnvString("XDG_RUNTIME_DIR"); !xdg.empty()) {
        const std::filesystem::path candidate = std::filesystem::path(xdg) / "urdf-editor";
        if (candidate.string().size() + 28 < sizeof(sockaddr_un::sun_path)) {
            return candidate;
        }
    }
    return std::filesystem::path("/tmp") /
           fmt::format("urdf-editor-{}", static_cast<unsigned long>(getuid()));
#endif
}

std::vector<InstanceInfo> listInstances(const std::filesystem::path& runtime_dir_in) {
    const std::filesystem::path dir = runtime_dir_in.empty() ? defaultRuntimeDir() : runtime_dir_in;
    std::vector<InstanceInfo> out;
    std::string dir_err;
    if (!validateSecureRuntimeDir(dir, dir_err)) {
        return out;
    }

    std::error_code ec;
    for (const auto& entry : std::filesystem::directory_iterator(dir, ec)) {
        if (ec) break;
        std::error_code st_ec;
        const auto st = entry.symlink_status(st_ec);
        if (st_ec || !std::filesystem::is_regular_file(st) || std::filesystem::is_symlink(st)) {
            continue;
        }
        if (entry.path().extension() != ".json") continue;
        auto info = readRegistryFile(entry.path(), dir, /*require_filename_match=*/true);
        if (!info) continue;

        if (isPidConfirmedDead(info->pid)) {
            std::error_code rm_ec;
            std::filesystem::remove(entry.path(), rm_ec);
#ifndef _WIN32
            removeOwnedSocketIfPresent(std::filesystem::path(info->endpoint), dir);
#endif
            continue;
        }

        // Probe liveness with a short timeout; require a valid status payload before marking
        // reachable so stale registry metadata is never trusted for file matching.
        const ClientResult probe =
            sendRequest(info->endpoint, R"({"protocol":1,"cmd":"status","args":{}})", 500);
        if (probe.ok) {
            const json resp = json::parse(probe.response_json, nullptr, /*allow_exceptions=*/false);
            if (!resp.is_discarded() && resp.is_object() && resp.contains("ok") &&
                resp["ok"].is_boolean() && resp["ok"].get<bool>() && resp.contains("result") &&
                resp["result"].is_object()) {
                const json& r = resp["result"];
                const bool valid_types =
                    (!r.contains("file") || r["file"].is_string()) &&
                    (!r.contains("xacro_source") || r["xacro_source"].is_string()) &&
                    (!r.contains("robot_name") || r["robot_name"].is_string()) &&
                    (!r.contains("document_id") || r["document_id"].is_string()) &&
                    (!resp.contains("document_id") || resp["document_id"].is_string());
                if (valid_types) {
                    info->reachable = true;
                    info->file = r.contains("file") ? r["file"].get<std::string>() : "";
                    info->xacro_source =
                        r.contains("xacro_source") ? r["xacro_source"].get<std::string>() : "";
                    info->robot_name =
                        r.contains("robot_name") ? r["robot_name"].get<std::string>() : "";
                    if (r.contains("document_id")) {
                        info->document_id = r["document_id"].get<std::string>();
                    } else if (resp.contains("document_id")) {
                        info->document_id = resp["document_id"].get<std::string>();
                    } else {
                        info->document_id.clear();
                    }
                }
            }
        }
        out.push_back(std::move(*info));
    }

    std::sort(out.begin(), out.end(),
              [](const InstanceInfo& a, const InstanceInfo& b) { return a.pid < b.pid; });
    return out;
}

TargetResolution resolveTargetInstance(std::optional<int64_t> explicit_pid,
                                       const std::optional<std::string>& match_file,
                                       const std::filesystem::path& runtime_dir) {
    TargetResolution res;
    if (match_file && match_file->empty()) {
        res.error_code = "invalid_argument";
        res.error_message = "--match-file cannot be empty.";
        return res;
    }
    res.candidates = listInstances(runtime_dir);

    if (!explicit_pid) {
        const std::string env_pid = getEnvString("URDF_EDITOR_PID");
        if (!env_pid.empty()) {
            char* end = nullptr;
            errno = 0;
            const long long parsed = std::strtoll(env_pid.c_str(), &end, 10);
            if (errno == ERANGE || !end || *end != '\0' || parsed <= 0) {
                res.error_code = "invalid_argument";
                res.error_message =
                    fmt::format("URDF_EDITOR_PID='{}' is not a valid positive PID.", env_pid);
                return res;
            }
            explicit_pid = static_cast<int64_t>(parsed);
        }
    }

    if (explicit_pid) {
        for (const auto& inst : res.candidates) {
            if (inst.pid == *explicit_pid) {
                if (match_file) {
                    if (!inst.reachable) {
                        res.error_code = "connection_failed";
                        res.error_message = fmt::format(
                            "Instance PID {} could not be verified against '{}' (status probe "
                            "failed).",
                            *explicit_pid, *match_file);
                        return res;
                    }
                    if (!pathsMatchCanonical(inst.file, *match_file) &&
                        !pathsMatchCanonical(inst.xacro_source, *match_file)) {
                        res.error_code = "conflict";
                        res.error_message = fmt::format(
                            "Instance PID {} does not have '{}' open (active file: '{}').",
                            *explicit_pid, *match_file,
                            !inst.xacro_source.empty() ? inst.xacro_source : inst.file);
                        return res;
                    }
                }
                res.ok = true;
                res.target = inst;
                return res;
            }
        }
        res.error_code = "instance_not_found";
        res.error_message =
            fmt::format("No running urdf-editor agent bridge with PID {}.", *explicit_pid);
        return res;
    }

    if (res.candidates.empty()) {
        res.error_code = "no_instances";
        res.error_message =
            "No running urdf-editor instances with the Agent Bridge enabled. Launch with "
            "'urdf-editor --agent-bridge [file]' or enable Tools -> Enable Agent Bridge.";
        return res;
    }

    if (match_file) {
        std::vector<InstanceInfo> matched;
        bool had_unreachable_match = false;
        for (const auto& inst : res.candidates) {
            if (pathsMatchCanonical(inst.file, *match_file) ||
                pathsMatchCanonical(inst.xacro_source, *match_file)) {
                if (inst.reachable) {
                    matched.push_back(inst);
                } else {
                    had_unreachable_match = true;
                }
            }
        }
        if (matched.size() == 1) {
            res.ok = true;
            res.target = matched[0];
            return res;
        }
        if (matched.size() > 1) {
            res.candidates = std::move(matched);
            res.error_code = "ambiguous";
            res.error_message = fmt::format(
                "Multiple urdf-editor instances have '{}' open; specify --pid.", *match_file);
            return res;
        }
        res.error_code = had_unreachable_match ? "connection_failed" : "instance_not_found";
        res.error_message =
            had_unreachable_match
                ? fmt::format(
                      "Instance matching '{}' could not be verified (status probe failed); "
                      "specify --pid explicitly.",
                      *match_file)
                : fmt::format("No reachable urdf-editor instance has '{}' open.", *match_file);
        return res;
    }

    if (res.candidates.size() == 1) {
        res.ok = true;
        res.target = res.candidates[0];
        return res;
    }

    res.error_code = "ambiguous";
    res.error_message = fmt::format(
        "Found {} running urdf-editor instances; specify --pid <pid> or URDF_EDITOR_PID.",
        res.candidates.size());
    return res;
}

ClientResult sendRequest(const std::string& endpoint, const std::string& request_json,
                         int timeout_ms) {
    ClientResult res;
    auto fail = [&](const char* code, std::string msg) -> ClientResult {
        res.error_code = code;
        res.error_message = std::move(msg);
        return res;
    };
    if (endpoint.empty()) return fail("connection_failed", "Empty IPC endpoint.");
    if (request_json.find('\n') != std::string::npos ||
        request_json.find('\r') != std::string::npos) {
        return fail("invalid_argument", "NDJSON request must not contain embedded newlines.");
    }
    const std::string wire = request_json + "\n";

#ifdef _WIN32
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(std::max(timeout_ms, 50));
    HANDLE pipe = INVALID_HANDLE_VALUE;
    while (true) {
        pipe = CreateFileA(endpoint.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr,
                           OPEN_EXISTING, FILE_FLAG_OVERLAPPED, nullptr);
        if (pipe != INVALID_HANDLE_VALUE) break;
        const DWORD err = GetLastError();
        if (err != ERROR_PIPE_BUSY) {
            return fail(
                "connection_failed",
                fmt::format("Failed to connect to pipe '{}' (Win32 error {}).", endpoint, err));
        }
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            return fail("timeout", "Timed out waiting for urdf-editor named pipe.");
        }
        const DWORD rem = static_cast<DWORD>(
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
        WaitNamedPipeA(endpoint.c_str(), std::min<DWORD>(rem, 100));
    }

    // RAII guard closing a Win32 HANDLE on scope exit.
    struct HandleGuard {
        // Owned Win32 handle, or INVALID_HANDLE_VALUE/nullptr if empty.
        HANDLE h = INVALID_HANDLE_VALUE;
        ~HandleGuard() {
            if (h != INVALID_HANDLE_VALUE && h != nullptr) CloseHandle(h);
        }
    };
    HandleGuard pipe_guard{pipe};
    HANDLE ev = CreateEventA(nullptr, TRUE, FALSE, nullptr);
    if (!ev) return fail("connection_failed", "Failed to create Win32 event handle.");
    HandleGuard ev_guard{ev};

    auto cancelAndDrain = [&](OVERLAPPED& ov) {
        CancelIoEx(pipe, &ov);
        DWORD ignored = 0;
        // Wait for cancellation/completion before OVERLAPPED and I/O buffers leave scope.
        (void)GetOverlappedResult(pipe, &ov, &ignored, TRUE);
    };

    auto isPipeReadClosed = [](DWORD err) {
        return err == ERROR_BROKEN_PIPE || err == ERROR_PIPE_NOT_CONNECTED;
    };

    auto waitIo = [&](OVERLAPPED& ov, DWORD& transferred, bool allow_pipe_close) -> bool {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            cancelAndDrain(ov);
            res.error_code = "timeout";
            res.error_message = "IPC request timed out.";
            return false;
        }
        const DWORD rem = static_cast<DWORD>(
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
        if (WaitForSingleObject(ov.hEvent, rem) != WAIT_OBJECT_0) {
            cancelAndDrain(ov);
            res.error_code = "timeout";
            res.error_message = "IPC request timed out.";
            return false;
        }
        if (!GetOverlappedResult(pipe, &ov, &transferred, FALSE)) {
            const DWORD err = GetLastError();
            if (allow_pipe_close && isPipeReadClosed(err)) {
                transferred = 0;
                return true;
            }
            res.error_code = "io_error";
            res.error_message = fmt::format("Win32 pipe I/O failed (error {}).", err);
            return false;
        }
        return true;
    };

    size_t sent = 0;
    while (sent < wire.size()) {
        ResetEvent(ev);
        OVERLAPPED ov{};
        ov.hEvent = ev;
        DWORD written = 0;
        const DWORD chunk = static_cast<DWORD>(wire.size() - sent);
        if (!WriteFile(pipe, wire.data() + sent, chunk, nullptr, &ov)) {
            const DWORD err = GetLastError();
            if (err != ERROR_IO_PENDING) {
                return fail("io_error", fmt::format("Failed to write to pipe (error {}).", err));
            }
            if (!waitIo(ov, written, /*allow_pipe_close=*/false)) return res;
        } else if (!GetOverlappedResult(pipe, &ov, &written, FALSE)) {
            return fail("io_error", fmt::format("Failed to retrieve pipe write result (error {}).",
                                                GetLastError()));
        }
        sent += written;
    }

    std::string recv_buf;
    char chunk_buf[4096];
    while (true) {
        ResetEvent(ev);
        OVERLAPPED ov{};
        ov.hEvent = ev;
        DWORD got = 0;
        if (!ReadFile(pipe, chunk_buf, sizeof(chunk_buf), nullptr, &ov)) {
            const DWORD err = GetLastError();
            if (isPipeReadClosed(err)) break;
            if (err != ERROR_IO_PENDING) {
                return fail("io_error", fmt::format("Failed to read from pipe (error {}).", err));
            }
            if (!waitIo(ov, got, /*allow_pipe_close=*/true)) return res;
        } else if (!GetOverlappedResult(pipe, &ov, &got, FALSE)) {
            const DWORD err = GetLastError();
            if (isPipeReadClosed(err)) break;
            return fail("io_error",
                        fmt::format("Failed to retrieve pipe read result (error {}).", err));
        }
        if (got == 0) break;
        const size_t prev_len = recv_buf.size();
        recv_buf.append(chunk_buf, got);
        const size_t nl = recv_buf.find('\n', prev_len);
        if (nl != std::string::npos) {
            if (nl > kMaxResponseBytes) {
                return fail("response_too_large", "Response exceeded maximum allowed size.");
            }
            res.ok = true;
            res.response_json = recv_buf.substr(0, nl);
            return res;
        }
        if (recv_buf.size() > kMaxResponseBytes) {
            return fail("response_too_large", "Response exceeded maximum allowed size.");
        }
    }
    return fail("connection_closed", "Connection closed before receiving a complete response.");
#else
    if (endpoint.size() >= sizeof(sockaddr_un::sun_path)) {
        return fail("invalid_argument", "Socket path exceeds platform sun_path limit.");
    }
    const int fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0)
        return fail("connection_failed", fmt::format("socket() failed: {}", std::strerror(errno)));
    // RAII guard closing a POSIX file descriptor on scope exit.
    struct FdGuard {
        // Owned file descriptor, or -1 if empty.
        int fd = -1;
        ~FdGuard() {
            if (fd >= 0) close(fd);
        }
    } guard{fd};

    if (!configureSocketFd(fd)) {
        return fail("connection_failed",
                    fmt::format("Failed to configure socket: {}", std::strerror(errno)));
    }

    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, endpoint.c_str(), sizeof(addr.sun_path) - 1);

    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(std::max(timeout_ms, 50));

    auto waitReady = [&](short events) -> bool {
        while (true) {
            const auto now = std::chrono::steady_clock::now();
            if (now >= deadline) {
                res.error_code = "timeout";
                res.error_message = "IPC request timed out.";
                return false;
            }
            const int rem_ms = static_cast<int>(
                std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
            pollfd pfd{};
            pfd.fd = fd;
            pfd.events = events;
            const int rc = ::poll(&pfd, 1, std::max(1, rem_ms));
            if (rc > 0) return true;
            if (rc == 0) {
                res.error_code = "timeout";
                res.error_message = "IPC request timed out.";
                return false;
            }
            if (errno == EINTR) continue;
            res.error_code = "io_error";
            res.error_message = fmt::format("poll() failed: {}", std::strerror(errno));
            return false;
        }
    };

    while (true) {
        if (connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0) break;
        const int err = errno;
        if (err == EINTR) continue;
        if (err == EAGAIN) {
            // On Linux AF_UNIX nonblocking sockets, EAGAIN means the listen queue is temporarily
            // full and no connection attempt was queued; retry connect() until deadline.
            const auto now = std::chrono::steady_clock::now();
            if (now >= deadline) {
                return fail("timeout", "Timed out waiting for urdf-editor IPC socket.");
            }
            const int rem_ms = static_cast<int>(
                std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
            (void)::poll(nullptr, 0, std::min(rem_ms, 5));
            continue;
        }
        if (err != EINPROGRESS) {
            return fail("connection_failed",
                        fmt::format("connect('{}') failed: {}", endpoint, std::strerror(err)));
        }
        if (!waitReady(POLLOUT)) return res;
        int so_err = 0;
        socklen_t so_len = sizeof(so_err);
        if (getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_err, &so_len) != 0 || so_err != 0) {
            return fail("connection_failed",
                        fmt::format("connect('{}') failed: {}", endpoint,
                                    std::strerror(so_err != 0 ? so_err : errno)));
        }
        break;
    }

    if (!verifyPeerOwner(fd)) {
        return fail("connection_failed",
                    "Refusing connection to IPC endpoint not owned by the current user.");
    }

    size_t sent = 0;
    while (sent < wire.size()) {
        const ssize_t n = sendNoSigpipe(fd, wire.data() + sent, wire.size() - sent);
        if (n > 0) {
            sent += static_cast<size_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            if (!waitReady(POLLOUT)) return res;
            continue;
        }
        return fail("io_error", fmt::format("send() failed: {}", std::strerror(errno)));
    }

    std::string recv_buf;
    char buf[4096];
    while (true) {
        const ssize_t n = recv(fd, buf, sizeof(buf), 0);
        if (n > 0) {
            const size_t prev_len = recv_buf.size();
            recv_buf.append(buf, static_cast<size_t>(n));
            const size_t nl = recv_buf.find('\n', prev_len);
            if (nl != std::string::npos) {
                if (nl > kMaxResponseBytes) {
                    return fail("response_too_large", "Response exceeded maximum allowed size.");
                }
                res.ok = true;
                res.response_json = recv_buf.substr(0, nl);
                return res;
            }
            if (recv_buf.size() > kMaxResponseBytes) {
                return fail("response_too_large", "Response exceeded maximum allowed size.");
            }
            continue;
        }
        if (n == 0) break;
        if (errno == EINTR) continue;
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            if (!waitReady(POLLIN)) return res;
            continue;
        }
        return fail("io_error", fmt::format("recv() failed: {}", std::strerror(errno)));
    }

    return fail("connection_closed", "Connection closed before receiving a complete response.");
#endif
}

// Platform-specific IPC server state, client connection pool, and registry management for
// BridgeServer.
struct BridgeServer::Impl {
    // True while the server is bound, listening, and accepting client connections.
    bool running = false;
    // Process ID published in this instance's registry entry and endpoint name.
    int64_t pid = 0;
    // Random hex session identifier published in the registry and endpoint name.
    std::string instance_id;
    // Active Unix domain socket path or Win32 named pipe path.
    std::string endpoint;
    // Owner-only runtime directory containing registry files and Unix sockets.
    std::filesystem::path runtime_dir;
    // Full path to this instance's <pid>.json registry file.
    std::filesystem::path registry_path;
    // Published active URDF file path.
    std::string meta_file;
    // Published .xacro source path when loaded from xacro.
    std::string meta_xacro;
    // Published active robot name.
    std::string meta_robot_name;
    // True when cached metadata differs from what is published on disk and needs a retry.
    bool meta_dirty = false;
    // Most recent IPC or registry error diagnostic.
    std::string last_error;
    // Per-client deadline for receiving a complete request frame.
    std::chrono::milliseconds read_timeout = kClientReadTimeout;
    // Per-client deadline while a complete frame awaits dispatch.
    std::chrono::milliseconds queue_timeout = kClientQueueTimeout;
    // Per-client deadline for flushing a response frame.
    std::chrono::milliseconds write_timeout = kClientWriteTimeout;

#ifdef _WIN32
    // Per-slot state machine for an overlapped Win32 named-pipe server connection.
    struct PipeClient {
        // Lifecycle phase of a Win32 pipe slot from listening through async cancel teardown.
        enum class State { kConnecting, kReading, kQueued, kWriting, kDraining, kCancelling };
        // Named-pipe instance handle (INVALID_HANDLE_VALUE once closed).
        HANDLE pipe = INVALID_HANDLE_VALUE;
        // Manual-reset event signaled when the active overlapped I/O operation completes.
        HANDLE ev = nullptr;
        // Overlapped I/O state; must remain pinned in memory while io_pending is true.
        OVERLAPPED ov{};
        // Current connection phase.
        State state = State::kConnecting;
        // True while an async Win32 pipe operation is in flight referencing ov and io_buf.
        bool io_pending = false;
        // Staging buffer populated by overlapped ReadFile calls.
        char io_buf[kWinIoBufSize]{};
        // Accumulated request bytes received on this pipe.
        std::string read_buf;
        // Index of the first '\n' in read_buf, or npos until seen.
        size_t frame_nl = std::string::npos;
        // Serialized NDJSON response waiting to be written.
        std::string write_buf;
        // Number of bytes of write_buf already written.
        size_t write_offset = 0;
        // Monotonic deadline for the current active phase.
        std::chrono::steady_clock::time_point deadline;
    };
    // Active and listening Win32 pipe slots (heap-allocated to keep OVERLAPPED addresses stable).
    std::vector<std::unique_ptr<PipeClient>> clients;
    // Owner-only Win32 security descriptor allocated via SDDL and freed with LocalFree.
    SECURITY_DESCRIPTOR* sec_desc = nullptr;
    // Security attributes referencing sec_desc for CreateNamedPipeA.
    SECURITY_ATTRIBUTES sec_attrs{};
    // True when sec_desc and sec_attrs have been initialized.
    bool has_sec = false;

    // Releases the SDDL-allocated security descriptor and clears security state.
    void freeSecurity() {
        if (sec_desc) {
            LocalFree(sec_desc);
            sec_desc = nullptr;
        }
        has_sec = false;
    }

    // Builds a current-user-only DACL from the process token for CreateNamedPipeA.
    bool initSecurity(std::string& error_out) {
        // Resolve the actual current user SID from the process token rather than relying on OW.
        HANDLE token = nullptr;
        if (!OpenProcessToken(GetCurrentProcess(), TOKEN_QUERY, &token)) {
            error_out = fmt::format("OpenProcessToken failed (error {}).", GetLastError());
            return false;
        }
        DWORD needed = 0;
        (void)GetTokenInformation(token, TokenUser, nullptr, 0, &needed);
        if (needed == 0) {
            const DWORD err = GetLastError();
            CloseHandle(token);
            error_out = fmt::format("GetTokenInformation(size) failed (error {}).", err);
            return false;
        }
        std::vector<unsigned char> buf(needed);
        if (!GetTokenInformation(token, TokenUser, buf.data(), needed, &needed)) {
            const DWORD err = GetLastError();
            CloseHandle(token);
            error_out = fmt::format("GetTokenInformation failed (error {}).", err);
            return false;
        }
        CloseHandle(token);
        const auto* token_user = reinterpret_cast<const TOKEN_USER*>(buf.data());
        LPSTR sid_str = nullptr;
        if (!ConvertSidToStringSidA(token_user->User.Sid, &sid_str) || !sid_str) {
            error_out = fmt::format("ConvertSidToStringSidA failed (error {}).", GetLastError());
            return false;
        }
        const std::string sddl = fmt::format("D:(A;;GA;;;{})", sid_str);
        LocalFree(sid_str);

        PSECURITY_DESCRIPTOR sd = nullptr;
        if (!ConvertStringSecurityDescriptorToSecurityDescriptorA(sddl.c_str(), SDDL_REVISION_1,
                                                                  &sd, nullptr)) {
            error_out = fmt::format("Failed to create Win32 security descriptor (error {}).",
                                    GetLastError());
            return false;
        }
        sec_desc = static_cast<SECURITY_DESCRIPTOR*>(sd);
        sec_attrs.nLength = sizeof(SECURITY_ATTRIBUTES);
        sec_attrs.lpSecurityDescriptor = sec_desc;
        sec_attrs.bInheritHandle = FALSE;
        has_sec = true;
        return true;
    }

    // Allocates one overlapped named-pipe instance and initiates waiting for a client connection.
    std::unique_ptr<PipeClient> createListeningPipe(std::string& error_out) {
        auto c = std::make_unique<PipeClient>();
        c->ev = CreateEventA(nullptr, TRUE, FALSE, nullptr);
        if (!c->ev) {
            error_out = "Failed to create overlapped pipe event.";
            return nullptr;
        }
        c->pipe = CreateNamedPipeA(
            endpoint.c_str(), PIPE_ACCESS_DUPLEX | FILE_FLAG_OVERLAPPED,
            PIPE_TYPE_BYTE | PIPE_READMODE_BYTE | PIPE_WAIT | PIPE_REJECT_REMOTE_CLIENTS,
            static_cast<DWORD>(kMaxClients + 1), 65536, 65536, 0, has_sec ? &sec_attrs : nullptr);
        if (c->pipe == INVALID_HANDLE_VALUE) {
            CloseHandle(c->ev);
            error_out =
                fmt::format("CreateNamedPipe('{}') failed (error {}).", endpoint, GetLastError());
            return nullptr;
        }
        c->ov = {};
        c->ov.hEvent = c->ev;
        c->state = PipeClient::State::kConnecting;
        if (!ConnectNamedPipe(c->pipe, &c->ov)) {
            const DWORD err = GetLastError();
            if (err == ERROR_IO_PENDING) {
                c->io_pending = true;
            } else if (err == ERROR_PIPE_CONNECTED) {
                // Client connected between CreateNamedPipe and ConnectNamedPipe; no pending I/O.
                c->state = PipeClient::State::kReading;
                c->io_pending = false;
                c->deadline = std::chrono::steady_clock::now() + read_timeout;
            } else {
                CloseHandle(c->pipe);
                CloseHandle(c->ev);
                error_out = fmt::format("ConnectNamedPipe failed (error {}).", err);
                return nullptr;
            }
        } else {
            c->state = PipeClient::State::kReading;
            c->io_pending = false;
            c->deadline = std::chrono::steady_clock::now() + read_timeout;
        }
        return c;
    }

    // Begins non-blocking cancellation when overlapped I/O is still in flight; returns true
    // when the client is safe to close and destroy immediately.
    static bool requestCloseOrCancel(PipeClient& c) {
        if (!c.io_pending) {
            finalizeClosedClient(c);
            return true;
        }
        if (c.state != PipeClient::State::kCancelling) {
            c.state = PipeClient::State::kCancelling;
            if (c.pipe != INVALID_HANDLE_VALUE) {
                CancelIoEx(c.pipe, &c.ov);
            }
        }
        return false;
    }

    // Closes handles only after no overlapped I/O references c.ov or c.io_buf.
    static void finalizeClosedClient(PipeClient& c) {
        if (c.pipe != INVALID_HANDLE_VALUE) {
            DisconnectNamedPipe(c.pipe);
            CloseHandle(c.pipe);
            c.pipe = INVALID_HANDLE_VALUE;
        }
        if (c.ev) {
            CloseHandle(c.ev);
            c.ev = nullptr;
        }
        c.io_pending = false;
    }

    // Blocking shutdown helper: cancels and waits for overlapped completion before freeing storage.
    static void closeClientSync(PipeClient& c) {
        if (c.pipe != INVALID_HANDLE_VALUE && c.io_pending) {
            CancelIoEx(c.pipe, &c.ov);
            DWORD ignored = 0;
            (void)GetOverlappedResult(c.pipe, &c.ov, &ignored, TRUE);
            c.io_pending = false;
        }
        finalizeClosedClient(c);
    }
#else
    // Per-connection non-blocking state for a POSIX Unix domain socket client.
    struct PosixClient {
        // Connected client socket fd (-1 once closed).
        int fd = -1;
        // Accumulated request bytes received from the client.
        std::string read_buf;
        // Index of the first '\n' in read_buf, or npos until seen.
        size_t frame_nl = std::string::npos;
        // True once a complete, size-valid request frame is buffered and awaiting dispatch.
        bool frame_ready = false;
        // Serialized NDJSON response waiting to be flushed.
        std::string write_buf;
        // Number of bytes of write_buf already sent.
        size_t write_offset = 0;
        // True while flushing write_buf back to the client.
        bool writing = false;
        // Monotonic deadline for the active read, queue, or write phase.
        std::chrono::steady_clock::time_point deadline;
    };
    // Non-blocking listening Unix domain socket fd (-1 when stopped).
    int listen_fd = -1;
    // Currently connected POSIX client slots.
    std::vector<PosixClient> clients;
#endif

    // Atomically writes this instance's JSON metadata to registry_path with owner-only permissions.
    bool publishRegistry(std::string& error_out) {
        if (registry_path.empty()) {
            error_out = "Registry path is not configured.";
            return false;
        }
        std::string payload;
        try {
            json j = {
                {"protocol", kProtocolVersion},
                {"instance_id", instance_id},
                {"pid", pid},
                {"endpoint", endpoint},
                {"file", meta_file},
                {"xacro_source", meta_xacro},
                {"robot_name", meta_robot_name},
            };
            payload = j.dump(2) + "\n";
        } catch (const std::exception& e) {
            error_out = fmt::format("Failed to serialize registry metadata: {}", e.what());
            last_error = error_out;
            meta_dirty = true;
            return false;
        }
        bool ignored_exists = false;
        if (!writeFileAtomically(registry_path, payload, /*allow_replace=*/true, ignored_exists,
                                 error_out, /*private_mode=*/true)) {
            last_error = error_out;
            meta_dirty = true;
            return false;
        }
        meta_dirty = false;
        last_error.clear();
        return true;
    }

    // Removes registry_path only if it still matches this server's instance_id.
    void removeOwnRegistry() {
        if (registry_path.empty()) return;
        if (auto existing = readRegistryFile(registry_path, runtime_dir,
                                             /*require_filename_match=*/true);
            existing && existing->instance_id == instance_id) {
            std::error_code ec;
            std::filesystem::remove(registry_path, ec);
        }
    }
};

BridgeServer::BridgeServer() : impl_(std::make_unique<Impl>()) {}

BridgeServer::~BridgeServer() { stop(); }

bool BridgeServer::start(std::string& error_out, const std::filesystem::path& runtime_dir_in) {
    if (impl_->running) return true;
    auto fail = [&](std::string msg) {
        error_out = std::move(msg);
        impl_->last_error = error_out;
        return false;
    };

    impl_->runtime_dir = runtime_dir_in.empty() ? defaultRuntimeDir() : runtime_dir_in;
    if (!ensureSecureRuntimeDir(impl_->runtime_dir, error_out)) {
        impl_->last_error = error_out;
        return false;
    }

    impl_->pid = currentPid();
    impl_->instance_id = generateRandomId();
    impl_->registry_path = impl_->runtime_dir / fmt::format("{}.json", impl_->pid);
    impl_->endpoint = expectedEndpointFor(impl_->runtime_dir, impl_->pid, impl_->instance_id);

#ifdef _WIN32
    if (!impl_->initSecurity(error_out)) {
        impl_->last_error = error_out;
        return false;
    }
    auto listener = impl_->createListeningPipe(error_out);
    if (!listener) {
        impl_->freeSecurity();
        impl_->last_error = error_out;
        return false;
    }
    impl_->clients.push_back(std::move(listener));
#else
    const std::filesystem::path sock_path(impl_->endpoint);
    if (impl_->endpoint.size() >= sizeof(sockaddr_un::sun_path)) {
        return fail(fmt::format("Socket path '{}' exceeds platform limit ({} bytes).",
                                impl_->endpoint, sizeof(sockaddr_un::sun_path) - 1));
    }
    removeOwnedSocketIfPresent(sock_path, impl_->runtime_dir);

    const int fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) return fail(fmt::format("socket() failed: {}", std::strerror(errno)));
    if (!configureSocketFd(fd)) {
        const int saved_err = errno;
        close(fd);
        return fail(
            fmt::format("Failed to configure listening socket: {}", std::strerror(saved_err)));
    }

    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, impl_->endpoint.c_str(), sizeof(addr.sun_path) - 1);

    const mode_t old_umask = umask(0077);
    const int bind_rc = bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
    umask(old_umask);
    if (bind_rc != 0) {
        const int saved_err = errno;
        close(fd);
        return fail(
            fmt::format("bind('{}') failed: {}", impl_->endpoint, std::strerror(saved_err)));
    }
    (void)chmod(impl_->endpoint.c_str(), 0600);

    // Use SOMAXCONN so bursts arriving between GUI frame ticks queue in the kernel instead of
    // returning ECONNREFUSED/EAGAIN while active accepted clients remain capped at kMaxClients.
    if (listen(fd, std::max<int>(SOMAXCONN, static_cast<int>(kMaxClients))) != 0) {
        const int saved_err = errno;
        close(fd);
        removeOwnedSocketIfPresent(sock_path, impl_->runtime_dir);
        return fail(fmt::format("listen() failed: {}", std::strerror(saved_err)));
    }
    impl_->listen_fd = fd;
#endif

    impl_->running = true;
    if (!impl_->publishRegistry(error_out)) {
        stop();
        impl_->last_error = error_out;
        return false;
    }
    return true;
}

void BridgeServer::stop() {
    if (!impl_->running) return;
    impl_->running = false;
    impl_->meta_dirty = false;

    impl_->removeOwnRegistry();

#ifdef _WIN32
    for (auto& c : impl_->clients) {
        if (c) Impl::closeClientSync(*c);
    }
    impl_->clients.clear();
    impl_->freeSecurity();
#else
    for (auto& c : impl_->clients) {
        if (c.fd >= 0) close(c.fd);
    }
    impl_->clients.clear();
    if (impl_->listen_fd >= 0) {
        close(impl_->listen_fd);
        impl_->listen_fd = -1;
    }
    if (!impl_->endpoint.empty()) {
        removeOwnedSocketIfPresent(std::filesystem::path(impl_->endpoint), impl_->runtime_dir);
    }
#endif
    impl_->endpoint.clear();
}

bool BridgeServer::isRunning() const { return impl_->running; }

bool BridgeServer::updateMetadata(const std::string& file, const std::string& xacro_source,
                                  const std::string& robot_name) {
    if (!impl_->meta_dirty && impl_->meta_file == file && impl_->meta_xacro == xacro_source &&
        impl_->meta_robot_name == robot_name) {
        return true;
    }
    impl_->meta_file = file;
    impl_->meta_xacro = xacro_source;
    impl_->meta_robot_name = robot_name;
    if (!impl_->running) {
        impl_->meta_dirty = true;
        return true;
    }
    std::string err;
    if (!impl_->publishRegistry(err)) {
        LOG_F(WARNING, "Agent bridge registry update failed: %s", err.c_str());
        return false;
    }
    return true;
}

size_t BridgeServer::poll(const RequestHandler& handler, size_t max_requests) {
    if (!impl_->running || !handler) return 0;
    if (impl_->meta_dirty) {
        std::string pub_err;
        (void)impl_->publishRegistry(pub_err);
    }
    size_t dispatched = 0;
    const auto io_now = std::chrono::steady_clock::now();

#ifdef _WIN32
    auto pumpWinWrite = [](Impl::PipeClient& c, std::chrono::steady_clock::time_point now) -> bool {
        if (now >= c.deadline) return true;
        if (c.io_pending && WaitForSingleObject(c.ev, 0) == WAIT_OBJECT_0) {
            DWORD written = 0;
            c.io_pending = false;
            if (GetOverlappedResult(c.pipe, &c.ov, &written, FALSE)) {
                c.write_offset += written;
            } else {
                return true;
            }
        }
        while (!c.io_pending && c.write_offset < c.write_buf.size()) {
            ResetEvent(c.ev);
            c.ov = {};
            c.ov.hEvent = c.ev;
            DWORD written = 0;
            const DWORD rem = static_cast<DWORD>(c.write_buf.size() - c.write_offset);
            if (WriteFile(c.pipe, c.write_buf.data() + c.write_offset, rem, nullptr, &c.ov)) {
                if (!GetOverlappedResult(c.pipe, &c.ov, &written, FALSE)) {
                    return true;
                }
                c.write_offset += written;
            } else if (GetLastError() == ERROR_IO_PENDING) {
                c.io_pending = true;
            } else {
                return true;
            }
        }
        if (!c.io_pending && c.write_offset >= c.write_buf.size()) {
            // Wait for the client to finish reading and close its handle before calling
            // DisconnectNamedPipe, which would otherwise discard unread pipe bytes.
            c.state = Impl::PipeClient::State::kDraining;
            c.deadline = now + kDrainTimeout;
        }
        return false;
    };

    // Phase 1: advance non-blocking I/O and classify ready frames across all clients before any
    // synchronous handler executes so a slow handler cannot expire another client's read deadline.
    bool has_listener = false;
    auto ensureWinListener = [&]() {
        while (!has_listener && impl_->clients.size() <= kMaxClients) {
            std::string err;
            if (auto next = impl_->createListeningPipe(err)) {
                has_listener = (next->state == Impl::PipeClient::State::kConnecting);
                impl_->clients.push_back(std::move(next));
            } else {
                impl_->last_error = err;
                LOG_F(WARNING, "Agent bridge listener creation failed: %s", err.c_str());
                break;
            }
        }
    };

    for (size_t i = 0; i < impl_->clients.size();) {
        auto& c = *impl_->clients[i];
        bool want_close = false;

        if (c.state == Impl::PipeClient::State::kCancelling) {
            if (!c.io_pending || WaitForSingleObject(c.ev, 0) == WAIT_OBJECT_0) {
                DWORD ignored = 0;
                if (c.io_pending) {
                    (void)GetOverlappedResult(c.pipe, &c.ov, &ignored, FALSE);
                    c.io_pending = false;
                }
                if (!has_listener && impl_->clients.size() == 1) {
                    ensureWinListener();
                }
                Impl::finalizeClosedClient(*impl_->clients[i]);
                impl_->clients.erase(impl_->clients.begin() + static_cast<std::ptrdiff_t>(i));
                continue;
            }
            ++i;
            continue;
        }

        if (c.state == Impl::PipeClient::State::kConnecting) {
            has_listener = true;
            if (WaitForSingleObject(c.ev, 0) == WAIT_OBJECT_0) {
                DWORD dummy = 0;
                c.io_pending = false;
                if (GetOverlappedResult(c.pipe, &c.ov, &dummy, FALSE)) {
                    c.state = Impl::PipeClient::State::kReading;
                    c.deadline = io_now + impl_->read_timeout;
                    has_listener = false;
                } else {
                    has_listener = false;
                    want_close = true;
                }
            }
        }

        if (!want_close && c.state == Impl::PipeClient::State::kReading) {
            if (io_now >= c.deadline) {
                want_close = true;
            } else {
                FrameState frame = FrameState::kIncomplete;
                if (c.io_pending && WaitForSingleObject(c.ev, 0) == WAIT_OBJECT_0) {
                    DWORD got = 0;
                    c.io_pending = false;
                    if (GetOverlappedResult(c.pipe, &c.ov, &got, FALSE) && got > 0) {
                        const size_t prev_len = c.read_buf.size();
                        c.read_buf.append(c.io_buf, got);
                        frame = inspectIncomingFrame(c.read_buf, prev_len, c.frame_nl);
                    } else {
                        want_close = true;
                    }
                }
                // Drain immediately available chunks up to a bounded per-frame budget so a 1 MiB
                // frame completes well within the client timeout even at low FPS.
                for (size_t iter = 0;
                     !want_close && !c.io_pending && frame == FrameState::kIncomplete &&
                     iter < kWinMaxReadsPerPoll;
                     ++iter) {
                    ResetEvent(c.ev);
                    c.ov = {};
                    c.ov.hEvent = c.ev;
                    DWORD got = 0;
                    if (ReadFile(c.pipe, c.io_buf, sizeof(c.io_buf), nullptr, &c.ov)) {
                        if (!GetOverlappedResult(c.pipe, &c.ov, &got, FALSE) || got == 0) {
                            want_close = true;
                            break;
                        }
                        const size_t prev_len = c.read_buf.size();
                        c.read_buf.append(c.io_buf, got);
                        frame = inspectIncomingFrame(c.read_buf, prev_len, c.frame_nl);
                    } else if (GetLastError() == ERROR_IO_PENDING) {
                        c.io_pending = true;
                    } else {
                        want_close = true;
                    }
                }
                if (!want_close && !c.io_pending) {
                    if (frame == FrameState::kTooLarge) {
                        c.write_buf = makeTransportErrorResponse(
                            "request_too_large", "Request exceeds maximum allowed size.");
                        c.write_offset = 0;
                        c.state = Impl::PipeClient::State::kWriting;
                        c.deadline = io_now + impl_->write_timeout;
                    } else if (frame == FrameState::kReady) {
                        c.state = Impl::PipeClient::State::kQueued;
                        c.deadline = io_now + impl_->queue_timeout;
                    }
                }
            }
        }

        if (!want_close && c.state == Impl::PipeClient::State::kWriting) {
            want_close = pumpWinWrite(c, io_now);
        }

        if (!want_close && c.state == Impl::PipeClient::State::kDraining) {
            if (io_now >= c.deadline) {
                want_close = true;
            } else {
                if (c.io_pending && WaitForSingleObject(c.ev, 0) == WAIT_OBJECT_0) {
                    DWORD got = 0;
                    c.io_pending = false;
                    // Discard trailing pipelined bytes (got > 0); only close on EOF / broken pipe.
                    if (!GetOverlappedResult(c.pipe, &c.ov, &got, FALSE) || got == 0) {
                        want_close = true;
                    }
                }
                for (size_t iter = 0; !want_close && !c.io_pending && iter < kWinMaxReadsPerPoll;
                     ++iter) {
                    ResetEvent(c.ev);
                    c.ov = {};
                    c.ov.hEvent = c.ev;
                    DWORD got = 0;
                    if (ReadFile(c.pipe, c.io_buf, sizeof(c.io_buf), nullptr, &c.ov)) {
                        if (!GetOverlappedResult(c.pipe, &c.ov, &got, FALSE) || got == 0) {
                            want_close = true;
                            break;
                        }
                        // Discard trailing pipelined input while waiting for peer closure.
                    } else if (GetLastError() == ERROR_IO_PENDING) {
                        c.io_pending = true;
                    } else {
                        // ERROR_BROKEN_PIPE: client closed after consuming the response.
                        want_close = true;
                    }
                }
            }
        }

        if (want_close) {
            // Keep at least one named-pipe instance open in the kernel so concurrent CreateFileA()
            // clients never see ERROR_FILE_NOT_FOUND between closing the last handle and creating
            // the replacement listener.
            if (!has_listener && impl_->clients.size() == 1) {
                ensureWinListener();
            }
            if (Impl::requestCloseOrCancel(*impl_->clients[i])) {
                impl_->clients.erase(impl_->clients.begin() + static_cast<std::ptrdiff_t>(i));
                continue;
            }
        }
        ++i;
    }

    // Phase 2: dispatch queued frames within budget and flush newly produced responses immediately.
    for (size_t i = 0; i < impl_->clients.size();) {
        auto& c = *impl_->clients[i];
        bool want_close = false;
        if (c.state == Impl::PipeClient::State::kQueued) {
            if (std::chrono::steady_clock::now() >= c.deadline) {
                want_close = true;
            } else if (dispatched < max_requests) {
                c.write_buf = dispatchFramedRequest(c.read_buf, c.frame_nl, handler);
                c.write_offset = 0;
                c.state = Impl::PipeClient::State::kWriting;
                const auto write_now = std::chrono::steady_clock::now();
                c.deadline = write_now + impl_->write_timeout;
                ++dispatched;
                want_close = pumpWinWrite(c, write_now);
            }
        }
        if (want_close) {
            if (!has_listener && impl_->clients.size() == 1) {
                ensureWinListener();
            }
            if (Impl::requestCloseOrCancel(*impl_->clients[i])) {
                impl_->clients.erase(impl_->clients.begin() + static_cast<std::ptrdiff_t>(i));
                continue;
            }
        }
        ++i;
    }

    ensureWinListener();
#else
    auto flushPosixWrite = [](Impl::PosixClient& c,
                              std::chrono::steady_clock::time_point now) -> bool {
        if (now >= c.deadline) return true;
        while (c.write_offset < c.write_buf.size()) {
            const ssize_t n = sendNoSigpipe(c.fd, c.write_buf.data() + c.write_offset,
                                            c.write_buf.size() - c.write_offset);
            if (n > 0) {
                c.write_offset += static_cast<size_t>(n);
                continue;
            }
            if (n < 0 && errno == EINTR) continue;
            if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return false;
            return true;
        }
        return c.write_offset >= c.write_buf.size();
    };

    // Phase 1: accept connections, collect/classify available reads, and flush already-writing
    // clients before any synchronous handler runs so a slow handler cannot expire another client.
    while (impl_->clients.size() < kMaxClients) {
        const int cfd = accept(impl_->listen_fd, nullptr, nullptr);
        if (cfd < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (!configureSocketFd(cfd) || !verifyPeerOwner(cfd)) {
            close(cfd);
            continue;
        }
        Impl::PosixClient client;
        client.fd = cfd;
        client.deadline = io_now + impl_->read_timeout;
        impl_->clients.push_back(std::move(client));
    }

    for (size_t i = 0; i < impl_->clients.size();) {
        auto& c = impl_->clients[i];
        bool drop = false;

        if (!c.writing && !c.frame_ready) {
            if (io_now >= c.deadline) {
                drop = true;
            } else {
                char buf[4096];
                while (true) {
                    const ssize_t n = recv(c.fd, buf, sizeof(buf), 0);
                    if (n > 0) {
                        const size_t prev_len = c.read_buf.size();
                        c.read_buf.append(buf, static_cast<size_t>(n));
                        const FrameState frame =
                            inspectIncomingFrame(c.read_buf, prev_len, c.frame_nl);
                        if (frame == FrameState::kTooLarge) {
                            c.write_buf = makeTransportErrorResponse(
                                "request_too_large", "Request exceeds maximum allowed size.");
                            c.write_offset = 0;
                            c.writing = true;
                            c.deadline = io_now + impl_->write_timeout;
                            break;
                        }
                        if (frame == FrameState::kReady) {
                            c.frame_ready = true;
                            c.deadline = io_now + impl_->queue_timeout;
                            break;
                        }
                        continue;
                    }
                    if (n == 0) {
                        drop = true;
                        break;
                    }
                    if (errno == EINTR) continue;
                    if (errno == EAGAIN || errno == EWOULDBLOCK) break;
                    drop = true;
                    break;
                }
            }
        }

        if (!drop && c.writing) {
            drop = flushPosixWrite(c, io_now);
        }

        if (drop) {
            close(c.fd);
            impl_->clients.erase(impl_->clients.begin() + static_cast<std::ptrdiff_t>(i));
        } else {
            ++i;
        }
    }

    // Phase 2: dispatch queued complete frames within max_requests and flush each new response
    // immediately with a fresh post-handler write deadline.
    for (size_t i = 0; i < impl_->clients.size();) {
        auto& c = impl_->clients[i];
        bool drop = false;
        if (!c.writing && c.frame_ready) {
            if (std::chrono::steady_clock::now() >= c.deadline) {
                drop = true;
            } else if (dispatched < max_requests) {
                c.write_buf = dispatchFramedRequest(c.read_buf, c.frame_nl, handler);
                c.write_offset = 0;
                c.writing = true;
                const auto write_now = std::chrono::steady_clock::now();
                c.deadline = write_now + impl_->write_timeout;
                ++dispatched;
                drop = flushPosixWrite(c, write_now);
            }
        }
        if (drop) {
            close(c.fd);
            impl_->clients.erase(impl_->clients.begin() + static_cast<std::ptrdiff_t>(i));
        } else {
            ++i;
        }
    }
#endif
    return dispatched;
}

void BridgeServer::setClientTimeouts(std::chrono::milliseconds read_timeout,
                                     std::chrono::milliseconds queue_timeout,
                                     std::chrono::milliseconds write_timeout) {
    impl_->read_timeout = std::max(read_timeout, std::chrono::milliseconds(1));
    impl_->queue_timeout = std::max(queue_timeout, std::chrono::milliseconds(1));
    impl_->write_timeout = std::max(write_timeout, std::chrono::milliseconds(1));
}

size_t BridgeServer::queuedCount() const {
    size_t count = 0;
    for (const auto& c : impl_->clients) {
#ifdef _WIN32
        if (c->state == Impl::PipeClient::State::kQueued) ++count;
#else
        if (!c.writing && c.frame_ready) ++count;
#endif
    }
    return count;
}

const std::string& BridgeServer::instanceId() const { return impl_->instance_id; }

const std::string& BridgeServer::endpoint() const { return impl_->endpoint; }

int64_t BridgeServer::pid() const { return impl_->pid; }

const std::string& BridgeServer::lastError() const { return impl_->last_error; }

}  // namespace ipc
