#pragma once

#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace ipc {

// Wire protocol version and maximum single-request NDJSON payload size (shared by IPC and
// protocol).
constexpr int kProtocolVersion = 1;
constexpr size_t kMaxRequestBytes = 1024 * 1024;  // 1 MiB

// Metadata published for one active live-bridge GUI instance.
struct InstanceInfo {
    int protocol = 1;
    std::string instance_id;
    int64_t pid = 0;
    std::string endpoint;
    std::string file;
    std::string xacro_source;
    std::string robot_name;
    std::string document_id;
    bool reachable = false;
};

// Outcome of sending one NDJSON request to a live GUI bridge.
struct ClientResult {
    bool ok = false;
    std::string response_json;
    std::string error_code;
    std::string error_message;
};

// Outcome of resolving which running GUI instance should receive a live command.
struct TargetResolution {
    bool ok = false;
    InstanceInfo target;
    std::vector<InstanceInfo> candidates;
    std::string error_code;
    std::string error_message;
};

// Returns the per-user runtime directory for instance registry files and sockets.
// Honors URDF_EDITOR_RUNTIME_DIR when set (primarily for isolated tests).
std::filesystem::path defaultRuntimeDir();

// Generates a random hex identifier suitable for instance_id or document_id.
std::string generateRandomId();

// Atomically publishes an existing sibling temporary file to dest.
// When allow_replace is false, uses kernel-atomic no-replace semantics (POSIX link+unlink,
// Windows MoveFileExA without MOVEFILE_REPLACE_EXISTING) and sets already_exists_out on conflict.
bool publishTempFile(const std::filesystem::path& tmp, const std::filesystem::path& dest,
                     bool allow_replace, bool& already_exists_out, std::string& error_out);

// Writes content to a sibling temp file and publishes it atomically to dest.
bool writeFileAtomically(const std::filesystem::path& dest, const std::string& content,
                         bool allow_replace, bool& already_exists_out, std::string& error_out,
                         bool private_mode = false);

// Lists registered live-bridge instances in runtime_dir (defaulting to defaultRuntimeDir()),
// pruning only entries whose PID is confirmed dead and probing reachability.
std::vector<InstanceInfo> listInstances(const std::filesystem::path& runtime_dir = {});

// Resolves the target live GUI instance according to precedence:
//   1. explicit_pid (or URDF_EDITOR_PID env var) — fails closed if not found.
//   2. exact file path match when match_file is set — requires a reachable verified instance and
//      fails closed if unmatched or empty.
//   3. single live instance auto-selected.
//   4. otherwise fails with "no_instances" or "ambiguous" and populates candidates.
TargetResolution resolveTargetInstance(std::optional<int64_t> explicit_pid,
                                       const std::optional<std::string>& match_file = std::nullopt,
                                       const std::filesystem::path& runtime_dir = {});

// Sends one NDJSON request line to endpoint and waits up to timeout_ms for one NDJSON response.
ClientResult sendRequest(const std::string& endpoint, const std::string& request_json,
                         int timeout_ms = 10000);

// Non-blocking main-thread NDJSON IPC server hosted by the GUI when the agent bridge is active.
class BridgeServer {
   public:
    using RequestHandler = std::function<std::string(const std::string& request_json)>;

    BridgeServer();
    ~BridgeServer();
    BridgeServer(const BridgeServer&) = delete;
    BridgeServer& operator=(const BridgeServer&) = delete;

    // Starts listening on a per-user local endpoint and publishes the registry file.
    bool start(std::string& error_out, const std::filesystem::path& runtime_dir = {});
    // Stops listening, closes active connections, and removes our endpoint and registry entry.
    void stop();
    // Returns true if the server is currently listening.
    bool isRunning() const;

    // Updates the published registry metadata (file, xacro_source, robot_name) atomically.
    // Returns false and retains pending state for retry if publishing fails.
    bool updateMetadata(const std::string& file, const std::string& xacro_source,
                        const std::string& robot_name);

    // Polls non-blocking I/O and dispatches up to max_requests complete frames on the caller's
    // thread. Returns the number of requests dispatched.
    size_t poll(const RequestHandler& handler, size_t max_requests = 4);

    const std::string& instanceId() const;
    const std::string& endpoint() const;
    int64_t pid() const;
    const std::string& lastError() const;

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace ipc
