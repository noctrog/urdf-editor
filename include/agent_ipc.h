#pragma once

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace ipc {

// Wire protocol version shared between the IPC transport and agent protocol layer.
constexpr int kProtocolVersion = 1;
// Maximum allowed size in bytes of a single NDJSON request payload (1 MiB).
constexpr size_t kMaxRequestBytes = 1024 * 1024;  // 1 MiB

// Metadata published for one active live-bridge GUI instance.
struct InstanceInfo {
    // Wire protocol version advertised by the bridge instance.
    int protocol = 1;
    // Random hex identifier uniquely distinguishing this server session.
    std::string instance_id;
    // OS process ID of the GUI hosting the bridge.
    int64_t pid = 0;
    // Platform IPC endpoint path (Unix domain socket or Win32 named pipe).
    std::string endpoint;
    // Path to the currently open URDF file, or empty if unsaved/new.
    std::string file;
    // Original .xacro source path when the active robot was loaded via xacro expansion.
    std::string xacro_source;
    // Active robot's <robot name="..."> attribute.
    std::string robot_name;
    // Active document UUID populated from a live status probe.
    std::string document_id;
    // True if a short-timeout status probe succeeded and returned valid metadata.
    bool reachable = false;
};

// Outcome of sending one NDJSON request to a live GUI bridge.
struct ClientResult {
    // True if a complete NDJSON response line was received from the bridge.
    bool ok = false;
    // Raw NDJSON response line (without trailing newline) when ok is true.
    std::string response_json;
    // Machine-readable transport error code (e.g. "timeout", "connection_failed") on failure.
    std::string error_code;
    // Human-readable diagnostic message when ok is false.
    std::string error_message;
};

// Outcome of resolving which running GUI instance should receive a live command.
struct TargetResolution {
    // True if a single target instance was unambiguously resolved.
    bool ok = false;
    // Selected instance metadata when ok is true.
    InstanceInfo target;
    // Discovered (or matching, on ambiguity) bridge instances sorted by PID.
    std::vector<InstanceInfo> candidates;
    // Machine-readable error code (e.g. "no_instances", "ambiguous", "conflict") on failure.
    std::string error_code;
    // Human-readable explanation when ok is false.
    std::string error_message;
};

// Returns the per-user runtime directory for instance registry files and sockets.
// Honors URDF_EDITOR_RUNTIME_DIR when set (primarily for isolated tests).
std::filesystem::path defaultRuntimeDir();

// Generates a random 128-bit hex identifier suitable for instance_id or document_id.
std::string generateRandomId();

// Atomically publishes an existing sibling temporary file to dest.
// When allow_replace is false, uses kernel-atomic no-replace semantics (POSIX link+unlink,
// Windows MoveFileExW without MOVEFILE_REPLACE_EXISTING) and sets already_exists_out on conflict.
//
// Args:
//   tmp: Existing temporary file in the same directory/filesystem as dest.
//   dest: Target destination path to publish to.
//   allow_replace: When false, fails atomically if dest already exists.
//   already_exists_out: Set to true if publication failed due to an existing dest.
//   error_out: Populated with an error message on failure.
//
// Returns:
//   True on success; on failure, removes tmp and returns false.
bool publishTempFile(const std::filesystem::path& tmp, const std::filesystem::path& dest,
                     bool allow_replace, bool& already_exists_out, std::string& error_out);

// Writes content to a sibling temp file and publishes it atomically to dest.
//
// Args:
//   dest: Destination file path.
//   content: Exact bytes to write.
//   allow_replace: When false, refuses to overwrite an existing dest.
//   already_exists_out: Set to true if publishing failed because dest already exists.
//   error_out: Populated with an error message on failure.
//   private_mode: When true on POSIX, restricts file permissions to 0600 before publishing.
//
// Returns:
//   True if content was written and atomically published to dest.
bool writeFileAtomically(const std::filesystem::path& dest, const std::string& content,
                         bool allow_replace, bool& already_exists_out, std::string& error_out,
                         bool private_mode = false);

// Lists registered live-bridge instances in runtime_dir (defaulting to defaultRuntimeDir()),
// pruning only entries whose PID is confirmed dead and probing reachability.
//
// Args:
//   runtime_dir: Optional runtime directory override; empty uses defaultRuntimeDir().
//
// Returns:
//   Discovered instances sorted by ascending PID.
std::vector<InstanceInfo> listInstances(const std::filesystem::path& runtime_dir = {});

// Resolves the target live GUI instance according to precedence:
//   1. explicit_pid (or URDF_EDITOR_PID env var) — fails closed if not found.
//   2. exact file path match when match_file is set — requires a reachable verified instance and
//      fails closed if unmatched or empty.
//   3. single live instance auto-selected.
//   4. otherwise fails with "no_instances" or "ambiguous" and populates candidates.
//
// Args:
//   explicit_pid: Optional PID filter overriding URDF_EDITOR_PID and auto-selection.
//   match_file: Optional file path that must match an open URDF or xacro source on the target.
//   runtime_dir: Optional runtime directory override; empty uses defaultRuntimeDir().
//
// Returns:
//   TargetResolution with ok=true and target populated on success, or error details and
//   candidates on failure.
TargetResolution resolveTargetInstance(std::optional<int64_t> explicit_pid,
                                       const std::optional<std::string>& match_file = std::nullopt,
                                       const std::filesystem::path& runtime_dir = {});

// Sends one NDJSON request line to endpoint and waits up to timeout_ms for one NDJSON response.
//
// Args:
//   endpoint: Platform IPC endpoint (Unix domain socket path or Win32 named pipe).
//   request_json: Single-line JSON request without embedded CR/LF characters.
//   timeout_ms: Overall connect/write/read deadline in milliseconds (clamped to >= 50 ms).
//
// Returns:
//   ClientResult containing the raw response line on success or error_code/error_message.
ClientResult sendRequest(const std::string& endpoint, const std::string& request_json,
                         int timeout_ms = 10000);

// Non-blocking main-thread NDJSON IPC server hosted by the GUI when the agent bridge is active.
class BridgeServer {
   public:
    // Callback invoked synchronously on poll()'s thread with one NDJSON request line (no trailing
    // newline) and returning one NDJSON response line.
    using RequestHandler = std::function<std::string(const std::string& request_json)>;

    // Constructs a stopped BridgeServer.
    BridgeServer();
    // Stops the server if running and cleans up its endpoint and registry file.
    ~BridgeServer();
    BridgeServer(const BridgeServer&) = delete;
    BridgeServer& operator=(const BridgeServer&) = delete;

    // Starts listening on a per-user local endpoint and publishes the registry file.
    //
    // Args:
    //   error_out: Populated with a diagnostic message if startup fails.
    //   runtime_dir: Optional runtime directory override; empty uses defaultRuntimeDir().
    //
    // Returns:
    //   True if the server is listening and its registry file was published.
    bool start(std::string& error_out, const std::filesystem::path& runtime_dir = {});
    // Stops listening, closes active connections, and removes our endpoint and registry entry.
    void stop();
    // Returns true if the server is currently listening.
    bool isRunning() const;

    // Updates the published registry metadata (file, xacro_source, robot_name) atomically.
    // Returns false and retains pending state for retry if publishing fails.
    //
    // Args:
    //   file: Path to the active URDF file, or empty if unsaved.
    //   xacro_source: Original .xacro path if expanded from xacro, or empty.
    //   robot_name: Active robot name.
    //
    // Returns:
    //   True if metadata is up to date (or queued while stopped); false if registry write failed.
    bool updateMetadata(const std::string& file, const std::string& xacro_source,
                        const std::string& robot_name);

    // Polls non-blocking I/O and dispatches up to max_requests complete frames on the caller's
    // thread.
    // Note: once a complete frame is buffered and queued, it may still execute even if the client
    // disconnects before its turn; disconnection is observed when sending the response.
    //
    // Args:
    //   handler: Request handler callback invoked for each dispatched frame.
    //   max_requests: Maximum number of queued requests to dispatch during this call.
    //
    // Returns:
    //   Number of requests dispatched in this poll cycle.
    size_t poll(const RequestHandler& handler, size_t max_requests = 4);

    // Overrides per-phase client I/O deadlines (clamped to >= 1 ms each).
    //
    // Args:
    //   read_timeout: Deadline for receiving a complete request frame after connect.
    //   queue_timeout: Deadline for a buffered complete frame awaiting dispatch.
    //   write_timeout: Deadline for flushing a response frame back to the client.
    void setClientTimeouts(std::chrono::milliseconds read_timeout,
                           std::chrono::milliseconds queue_timeout,
                           std::chrono::milliseconds write_timeout);

    // Returns the number of connected clients with complete frames currently queued for dispatch.
    size_t queuedCount() const;

    // Returns the random hex session identifier assigned on start().
    const std::string& instanceId() const;
    // Returns the active IPC endpoint path, or empty when stopped.
    const std::string& endpoint() const;
    // Returns the OS process ID published for this server instance.
    int64_t pid() const;
    // Returns the most recent IPC or registry error message, or empty if none.
    const std::string& lastError() const;

   private:
    struct Impl;
    // Pimpl holding platform-specific sockets/pipes, client slots, and registry state.
    std::unique_ptr<Impl> impl_;
};

}  // namespace ipc
