#include <agent_ipc.h>
#include <doctest/doctest.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <nlohmann/json.hpp>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifndef _WIN32
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/un.h>
#include <unistd.h>

#include <csignal>
#else
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

namespace {

using json = nlohmann::json;

int64_t currentTestPid() {
#ifdef _WIN32
    return static_cast<int64_t>(GetCurrentProcessId());
#else
    return static_cast<int64_t>(getpid());
#endif
}

class ScopedTempDir {
   public:
    explicit ScopedTempDir(const std::string& prefix) {
        static std::atomic<uint64_t> counter{0};
        const std::string leaf =
            prefix + "_" + std::to_string(currentTestPid()) + "_" + std::to_string(++counter);
        std::filesystem::path base = std::filesystem::temp_directory_path();
#ifndef _WIN32
        // Keep Unix domain socket paths well below macOS sun_path (104 bytes).
        if ((base / leaf).string().size() > 64) {
            base = std::filesystem::path("/tmp");
        }
#endif
        path = base / leaf;
        std::error_code ec;
        owned_ = std::filesystem::create_directories(path, ec) && !ec;
        REQUIRE(owned_);
#ifndef _WIN32
        REQUIRE(chmod(path.c_str(), 0700) == 0);
#endif
    }

    ~ScopedTempDir() {
        if (!owned_) return;
#ifndef _WIN32
        (void)chmod(path.c_str(), 0700);
#endif
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
    }

    ScopedTempDir(const ScopedTempDir&) = delete;
    ScopedTempDir& operator=(const ScopedTempDir&) = delete;

    std::filesystem::path path;

   private:
    bool owned_ = false;
};

class ScopedEnvVar {
   public:
    explicit ScopedEnvVar(const char* var_name) : name_(var_name) {
        if (const char* cur = std::getenv(name_.c_str())) {
            had_original_ = true;
            original_value_ = cur;
        }
    }

    ~ScopedEnvVar() {
        if (had_original_) {
            CHECK(setRaw(original_value_));
        } else {
            CHECK(unsetRaw());
        }
    }

    ScopedEnvVar(const ScopedEnvVar&) = delete;
    ScopedEnvVar& operator=(const ScopedEnvVar&) = delete;

    void set(const std::string& val) const { REQUIRE(setRaw(val)); }

    void unset() const { REQUIRE(unsetRaw()); }

   private:
    bool setRaw(const std::string& val) const {
#ifdef _WIN32
        return _putenv_s(name_.c_str(), val.c_str()) == 0;
#else
        return setenv(name_.c_str(), val.c_str(), 1) == 0;
#endif
    }

    bool unsetRaw() const {
#ifdef _WIN32
        return _putenv_s(name_.c_str(), "") == 0;
#else
        return unsetenv(name_.c_str()) == 0;
#endif
    }
    std::string name_;
    bool had_original_ = false;
    std::string original_value_;
};

struct ThreadJoiner {
    std::atomic<bool>& stop;
    std::thread& thread;
    ~ThreadJoiner() {
        stop.store(true);
        if (thread.joinable()) thread.join();
    }
};

void writeTextFile(const std::filesystem::path& file_path, const std::string& content) {
    std::ofstream out(file_path, std::ios::binary | std::ios::trunc);
    REQUIRE(out.is_open());
    out.write(content.data(), static_cast<std::streamsize>(content.size()));
    out.close();
    REQUIRE(!out.fail());
}

std::string readTextFile(const std::filesystem::path& file_path) {
    std::ifstream in(file_path, std::ios::binary);
    REQUIRE(in.is_open());
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

#ifndef _WIN32

class ScopedFd {
   public:
    ScopedFd() = default;
    explicit ScopedFd(int raw_fd) : fd_(raw_fd) {}
    ~ScopedFd() { reset(); }

    ScopedFd(const ScopedFd&) = delete;
    ScopedFd& operator=(const ScopedFd&) = delete;

    ScopedFd(ScopedFd&& other) noexcept : fd_(other.fd_) { other.fd_ = -1; }
    ScopedFd& operator=(ScopedFd&& other) noexcept {
        if (this != &other) {
            reset();
            fd_ = other.fd_;
            other.fd_ = -1;
        }
        return *this;
    }

    int get() const { return fd_; }
    bool valid() const { return fd_ >= 0; }

    void reset(int new_fd = -1) {
        if (fd_ >= 0) close(fd_);
        fd_ = new_fd;
    }

   private:
    int fd_ = -1;
};

bool sendAllRaw(int fd, const std::string& data) {
    size_t sent = 0;
    while (sent < data.size()) {
#ifdef MSG_NOSIGNAL
        const ssize_t n = send(fd, data.data() + sent, data.size() - sent, MSG_NOSIGNAL);
#else
        const ssize_t n = send(fd, data.data() + sent, data.size() - sent, 0);
#endif
        if (n > 0) {
            sent += static_cast<size_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            pollfd pfd{};
            pfd.fd = fd;
            pfd.events = POLLOUT;
            if (::poll(&pfd, 1, 500) <= 0) return false;
            continue;
        }
        return false;
    }
    return true;
}

size_t sendRawBounded(int fd, const std::string& data,
                      std::chrono::steady_clock::time_point deadline,
                      const std::atomic<bool>& cancel) {
    size_t sent = 0;
    while (sent < data.size() && !cancel.load()) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) break;
#ifdef MSG_NOSIGNAL
        const ssize_t n = send(fd, data.data() + sent, data.size() - sent, MSG_NOSIGNAL);
#else
        const ssize_t n = send(fd, data.data() + sent, data.size() - sent, 0);
#endif
        if (n > 0) {
            sent += static_cast<size_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            const int rem_ms = static_cast<int>(
                std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
            pollfd pfd{};
            pfd.fd = fd;
            pfd.events = POLLOUT;
            if (::poll(&pfd, 1, std::clamp(rem_ms, 1, 25)) < 0 && errno != EINTR) break;
            continue;
        }
        break;
    }
    return sent;
}

std::optional<std::string> recvLineRaw(int fd, int timeout_ms = 500) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    std::string buf;
    char chunk[4096];
    while (true) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) return std::nullopt;
        const int rem_ms = static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
        pollfd pfd{};
        pfd.fd = fd;
        pfd.events = POLLIN;
        const int rc = ::poll(&pfd, 1, std::max(1, rem_ms));
        if (rc < 0 && errno == EINTR) continue;
        if (rc <= 0) return std::nullopt;
        const ssize_t n = recv(fd, chunk, sizeof(chunk), 0);
        if (n > 0) {
            buf.append(chunk, static_cast<size_t>(n));
            const size_t nl = buf.find('\n');
            if (nl != std::string::npos) {
                return buf.substr(0, nl);
            }
            continue;
        }
        if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) continue;
        return std::nullopt;
    }
}

std::filesystem::path makeExpectedSocketPath(const std::filesystem::path& runtime_dir, int64_t pid,
                                             const std::string& instance_id) {
    return runtime_dir / (std::to_string(pid) + "-" + instance_id.substr(0, 8) + ".sock");
}

ScopedFd createBoundUnixSocket(const std::filesystem::path& sock_path) {
    const std::string path_str = sock_path.string();
    REQUIRE(path_str.size() < sizeof(sockaddr_un::sun_path));
    ScopedFd fd(socket(AF_UNIX, SOCK_STREAM, 0));
    REQUIRE(fd.valid());
    const int flags = fcntl(fd.get(), F_GETFL, 0);
    REQUIRE(flags >= 0);
    REQUIRE(fcntl(fd.get(), F_SETFL, flags | O_NONBLOCK) == 0);
#ifdef SO_NOSIGPIPE
    int one = 1;
    (void)setsockopt(fd.get(), SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::memcpy(addr.sun_path, path_str.c_str(), path_str.size() + 1);
    REQUIRE(bind(fd.get(), reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
    REQUIRE(listen(fd.get(), 8) == 0);
    return fd;
}

ScopedFd connectUnixSocket(const std::string& endpoint, bool non_blocking = false) {
    REQUIRE(endpoint.size() < sizeof(sockaddr_un::sun_path));
    ScopedFd fd(socket(AF_UNIX, SOCK_STREAM, 0));
    REQUIRE(fd.valid());
#ifdef SO_NOSIGPIPE
    int one = 1;
    (void)setsockopt(fd.get(), SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::memcpy(addr.sun_path, endpoint.c_str(), endpoint.size() + 1);
    REQUIRE(connect(fd.get(), reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
    if (non_blocking) {
        const int flags = fcntl(fd.get(), F_GETFL, 0);
        REQUIRE(flags >= 0);
        REQUIRE(fcntl(fd.get(), F_SETFL, flags | O_NONBLOCK) == 0);
    }
    return fd;
}

int64_t findDeadPid(int64_t start_pid = 999999) {
    for (int64_t candidate = start_pid; candidate > start_pid - 500; --candidate) {
        if (kill(static_cast<pid_t>(candidate), 0) == -1 && errno == ESRCH) {
            return candidate;
        }
    }
    FAIL("Could not locate an unused dead PID for registry pruning test");
    return -1;
}

// In-process Unix-socket responder for discovery and transport tests without spawning subprocesses.
class MockIpcServer {
   public:
    using ConnHandler = std::function<void(int client_fd, const std::atomic<bool>& stop_flag)>;

    MockIpcServer(const std::filesystem::path& runtime_dir, int64_t fake_pid,
                  const std::string& instance_id, ConnHandler conn_handler,
                  bool write_registry = true, const std::string& meta_file = "",
                  const std::string& meta_xacro = "", const std::string& meta_robot = "")
        : sock_path_(makeExpectedSocketPath(runtime_dir, fake_pid, instance_id)),
          registry_path_(runtime_dir / (std::to_string(fake_pid) + ".json")),
          conn_handler_(std::move(conn_handler)) {
        listen_fd_ = createBoundUnixSocket(sock_path_);
        if (write_registry) {
            const json reg = {
                {"protocol", ipc::kProtocolVersion},
                {"instance_id", instance_id},
                {"pid", fake_pid},
                {"endpoint", sock_path_.string()},
                {"file", meta_file},
                {"xacro_source", meta_xacro},
                {"robot_name", meta_robot},
            };
            writeTextFile(registry_path_, reg.dump() + "\n");
        }
        thread_ = std::thread([this]() { serveLoop(); });
    }

    ~MockIpcServer() {
        stop_.store(true);
        if (thread_.joinable()) thread_.join();
        listen_fd_.reset();
        std::error_code ec;
        std::filesystem::remove(sock_path_, ec);
        std::filesystem::remove(registry_path_, ec);
    }

    MockIpcServer(const MockIpcServer&) = delete;
    MockIpcServer& operator=(const MockIpcServer&) = delete;

    std::string endpoint() const { return sock_path_.string(); }

   private:
    void serveLoop() {
        while (!stop_.load()) {
            pollfd pfd{};
            pfd.fd = listen_fd_.get();
            pfd.events = POLLIN;
            const int rc = ::poll(&pfd, 1, 10);
            if (rc <= 0) continue;
            const int cfd = accept(listen_fd_.get(), nullptr, nullptr);
            if (cfd < 0) continue;
            ScopedFd client_guard(cfd);
#ifdef SO_NOSIGPIPE
            int one = 1;
            (void)setsockopt(cfd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
            if (conn_handler_) {
                conn_handler_(cfd, stop_);
            }
        }
    }

    std::filesystem::path sock_path_;
    std::filesystem::path registry_path_;
    ConnHandler conn_handler_;
    ScopedFd listen_fd_;
    std::atomic<bool> stop_{false};
    std::thread thread_;
};

#endif  // !_WIN32

}  // namespace

TEST_CASE("ipc::defaultRuntimeDir honors env overrides and platform path-length fallback") {
    const std::string id1 = ipc::generateRandomId();
    const std::string id2 = ipc::generateRandomId();
    CHECK(id1.size() == 32);
    CHECK(id2.size() == 32);
    CHECK(id1 != id2);
    CHECK(std::all_of(id1.begin(), id1.end(),
                      [](unsigned char ch) { return std::isxdigit(ch) != 0; }));

    ScopedEnvVar runtime_env("URDF_EDITOR_RUNTIME_DIR");
    runtime_env.set("/tmp/custom_urdf_ipc_dir");
    CHECK(ipc::defaultRuntimeDir() == std::filesystem::path("/tmp/custom_urdf_ipc_dir"));

    runtime_env.unset();
#if defined(__APPLE__)
    ScopedEnvVar tmpdir_env("TMPDIR");
    const std::string suffix =
        "urdf-editor-" + std::to_string(static_cast<unsigned long>(getuid()));

    tmpdir_env.set("/tmp/ut");
    CHECK(ipc::defaultRuntimeDir() == std::filesystem::path("/tmp/ut") / suffix);

    // TMPDIR long enough to exceed sun_path safety margin falls back to /tmp/<suffix>.
    tmpdir_env.set("/tmp/" + std::string(80, 'x'));
    CHECK(ipc::defaultRuntimeDir() == std::filesystem::path("/tmp") / suffix);

    tmpdir_env.unset();
    CHECK(ipc::defaultRuntimeDir() == std::filesystem::path("/tmp") / suffix);
#elif !defined(_WIN32)
    ScopedEnvVar xdg_env("XDG_RUNTIME_DIR");
    const std::string fallback_suffix =
        "urdf-editor-" + std::to_string(static_cast<unsigned long>(getuid()));

    xdg_env.set("/tmp/xdg");
    CHECK(ipc::defaultRuntimeDir() == std::filesystem::path("/tmp/xdg") / "urdf-editor");

    xdg_env.set("/tmp/" + std::string(90, 'x'));
    CHECK(ipc::defaultRuntimeDir() == std::filesystem::path("/tmp") / fallback_suffix);

    xdg_env.unset();
    CHECK(ipc::defaultRuntimeDir() == std::filesystem::path("/tmp") / fallback_suffix);
#endif
}

TEST_CASE("ipc::publishTempFile and writeFileAtomically handle conflicts, modes, and failures") {
    ScopedTempDir dir("uipc_atom");
    const std::filesystem::path dest = dir.path / "target.json";

    bool already_exists = true;
    std::string err;
    REQUIRE(ipc::writeFileAtomically(dest, "first\n", /*allow_replace=*/false, already_exists, err,
                                     /*private_mode=*/true));
    CHECK_FALSE(already_exists);
    CHECK(readTextFile(dest) == "first\n");
#ifndef _WIN32
    struct stat st = {};
    REQUIRE(lstat(dest.c_str(), &st) == 0);
    CHECK((st.st_mode & 0777) == 0600);
#endif

    already_exists = false;
    err.clear();
    CHECK_FALSE(ipc::writeFileAtomically(dest, "second\n", /*allow_replace=*/false, already_exists,
                                         err, /*private_mode=*/false));
    CHECK(already_exists);
    CHECK(err.find("already exists") != std::string::npos);
    CHECK(readTextFile(dest) == "first\n");

    already_exists = true;
    err.clear();
    REQUIRE(ipc::writeFileAtomically(dest, "replaced\n", /*allow_replace=*/true, already_exists,
                                     err, /*private_mode=*/true));
    CHECK_FALSE(already_exists);
    CHECK(readTextFile(dest) == "replaced\n");

    already_exists = true;
    err.clear();
    CHECK_FALSE(ipc::writeFileAtomically(dir.path / "no_such_dir" / "x.json", "data", true,
                                         already_exists, err));
    CHECK_FALSE(already_exists);
    CHECK_FALSE(err.empty());

    already_exists = true;
    err.clear();
    CHECK_FALSE(ipc::publishTempFile(dir.path / "missing_tmp_1", dir.path / "out1.json",
                                     /*allow_replace=*/false, already_exists, err));
    CHECK_FALSE(already_exists);
    CHECK_FALSE(err.empty());
#ifdef _WIN32
    CHECK(err.find("Failed to move") != std::string::npos);
#else
    CHECK(err.find("Failed to publish") != std::string::npos);
#endif

    already_exists = true;
    err.clear();
    CHECK_FALSE(ipc::publishTempFile(dir.path / "missing_tmp_2", dir.path / "out2.json",
                                     /*allow_replace=*/true, already_exists, err));
    CHECK_FALSE(already_exists);
    CHECK_FALSE(err.empty());
#ifdef _WIN32
    CHECK(err.find("Failed to move") != std::string::npos);
#else
    CHECK(err.find("Failed to replace") != std::string::npos);
#endif

    const std::filesystem::path blocker_dir = dir.path / "blocker_dir";
    std::error_code mk_ec;
    REQUIRE(std::filesystem::create_directories(blocker_dir / "nested", mk_ec));
    const std::filesystem::path real_tmp = dir.path / "real.tmp";
    writeTextFile(real_tmp, "temp data\n");
    already_exists = true;
    err.clear();
    CHECK_FALSE(
        ipc::publishTempFile(real_tmp, blocker_dir, /*allow_replace=*/true, already_exists, err));
    CHECK_FALSE(already_exists);
    CHECK_FALSE(std::filesystem::exists(real_tmp));
    CHECK_FALSE(err.empty());
#ifdef _WIN32
    CHECK(err.find("Failed to move") != std::string::npos);
#else
    CHECK(err.find("Failed to replace") != std::string::npos);
#endif
}

#ifndef _WIN32

TEST_CASE("ipc runtime directory validation rejects unsafe paths and tightens loose modes") {
    ScopedTempDir base("uipc_sec");

    CHECK(ipc::listInstances(base.path / "does_not_exist").empty());

    const std::filesystem::path reg_file = base.path / "not_a_dir";
    writeTextFile(reg_file, "file\n");
    CHECK(ipc::listInstances(reg_file).empty());
    {
        ipc::BridgeServer srv;
        std::string err;
        CHECK_FALSE(srv.start(err, reg_file));
        CHECK_FALSE(err.empty());
        CHECK(srv.lastError() == err);
        CHECK_FALSE(srv.isRunning());
    }

    // Symlink to a valid 0700 directory must still be rejected by lstat(!S_ISDIR).
    const std::filesystem::path real_dir = base.path / "real_rt";
    std::error_code dir_ec;
    REQUIRE(std::filesystem::create_directories(real_dir, dir_ec));
    REQUIRE(chmod(real_dir.c_str(), 0700) == 0);
    const std::filesystem::path sym_dir = base.path / "sym_rt";
    std::filesystem::create_directory_symlink(real_dir, sym_dir, dir_ec);
    REQUIRE(!dir_ec);
    CHECK(ipc::listInstances(sym_dir).empty());
    {
        ipc::BridgeServer srv;
        std::string err;
        CHECK_FALSE(srv.start(err, sym_dir));
        CHECK(err.find("not a real directory") != std::string::npos);
        CHECK(srv.lastError() == err);
    }

    const std::filesystem::path loose_dir = base.path / "loose_rt";
    REQUIRE(std::filesystem::create_directories(loose_dir, dir_ec));
    REQUIRE(chmod(loose_dir.c_str(), 0755) == 0);
    {
        const int64_t live_pid = static_cast<int64_t>(getppid());
        const std::string id = "abcdef0123456789";
        const json reg = {
            {"protocol", ipc::kProtocolVersion},
            {"instance_id", id},
            {"pid", live_pid},
            {"endpoint", makeExpectedSocketPath(loose_dir, live_pid, id).string()},
        };
        writeTextFile(loose_dir / (std::to_string(live_pid) + ".json"), reg.dump() + "\n");
        CHECK(ipc::listInstances(loose_dir).empty());
    }
    {
        ipc::BridgeServer srv;
        std::string err;
        REQUIRE(srv.start(err, loose_dir));
        struct stat st = {};
        REQUIRE(lstat(loose_dir.c_str(), &st) == 0);
        CHECK((st.st_mode & 0777) == 0700);
        srv.stop();
    }

    // Foreign-owned real directory (/tmp resolved via canonical so macOS /private/tmp is a dir).
    if (geteuid() != 0) {
        std::error_code ec;
        const std::filesystem::path real_tmp = std::filesystem::canonical("/tmp", ec);
        struct stat tmp_st = {};
        if (!ec && lstat(real_tmp.c_str(), &tmp_st) == 0 && S_ISDIR(tmp_st.st_mode) &&
            tmp_st.st_uid != geteuid()) {
            CHECK(ipc::listInstances(real_tmp).empty());
            ipc::BridgeServer srv;
            std::string err;
            CHECK_FALSE(srv.start(err, real_tmp));
            CHECK(err.find("not owned by the current user") != std::string::npos);
            CHECK(srv.lastError() == err);
        }
    }
}

TEST_CASE("ipc::listInstances prunes dead PIDs, filters invalid entries, and validates probes") {
    ScopedTempDir dir("uipc_list");

    const int64_t dead1 = findDeadPid(999999);
    const std::string dead1_id = "1111222233334444";
    const std::filesystem::path dead1_sock = makeExpectedSocketPath(dir.path, dead1, dead1_id);
    const std::filesystem::path dead1_reg = dir.path / (std::to_string(dead1) + ".json");
    {
        ScopedFd stale_sock = createBoundUnixSocket(dead1_sock);
        stale_sock.reset();
        REQUIRE(std::filesystem::exists(dead1_sock));
    }
    writeTextFile(dead1_reg, json{{"protocol", 1},
                                  {"instance_id", dead1_id},
                                  {"pid", dead1},
                                  {"endpoint", dead1_sock.string()}}
                                 .dump());

    // Dead PID pointing at a regular file: prune JSON, leave non-socket untouched.
    const int64_t dead2 = findDeadPid(dead1 - 1);
    const std::string dead2_id = "aaaa5555bbbb6666";
    const std::filesystem::path dead2_fake_sock = makeExpectedSocketPath(dir.path, dead2, dead2_id);
    const std::filesystem::path dead2_reg = dir.path / (std::to_string(dead2) + ".json");
    writeTextFile(dead2_fake_sock, "not a socket\n");
    writeTextFile(dead2_reg, json{{"protocol", 1},
                                  {"instance_id", dead2_id},
                                  {"pid", dead2},
                                  {"endpoint", dead2_fake_sock.string()}}
                                 .dump());

    writeTextFile(dir.path / "notes.txt", "ignored\n");
    std::error_code dir_ec;
    REQUIRE(std::filesystem::create_directories(dir.path / "12345.json", dir_ec));
    writeTextFile(dir.path / "1001.json", "{corrupt json");
    writeTextFile(dir.path / "1002.json", "[]");
    writeTextFile(dir.path / "1003.json", R"({"protocol":1,"pid":1003})");
    writeTextFile(
        dir.path / "1004.json",
        json{{"protocol", 2},
             {"instance_id", "abcdef0123456789"},
             {"pid", 1004},
             {"endpoint", makeExpectedSocketPath(dir.path, 1004, "abcdef0123456789").string()}}
            .dump());
    writeTextFile(dir.path / "1005.json",
                  json{{"protocol", 1},
                       {"instance_id", "not_hex_zzzzzzzz"},
                       {"pid", 1005},
                       {"endpoint", (dir.path / "1005-not_hex_.sock").string()}}
                      .dump());
    writeTextFile(dir.path / "1006.json",
                  json{{"protocol", 1},
                       {"instance_id", "short"},
                       {"pid", 1006},
                       {"endpoint", (dir.path / "1006-short.sock").string()}}
                      .dump());
    writeTextFile(dir.path / "0.json", json{{"protocol", 1},
                                            {"instance_id", "abcdef0123456789"},
                                            {"pid", 0},
                                            {"endpoint", (dir.path / "0-abcdef01.sock").string()}}
                                           .dump());
    const int64_t live_ppid = static_cast<int64_t>(getppid());
    const int64_t mismatch_pid = (live_ppid == 55555) ? 55556 : 55555;
    writeTextFile(
        dir.path / (std::to_string(mismatch_pid) + ".json"),
        json{{"protocol", 1},
             {"instance_id", "abcdef0123456789"},
             {"pid", live_ppid},
             {"endpoint", makeExpectedSocketPath(dir.path, live_ppid, "abcdef0123456789").string()}}
            .dump());
    const std::filesystem::path symlink_target = dir.path / "hidden_target.txt";
    writeTextFile(
        symlink_target,
        json{{"protocol", 1},
             {"instance_id", "abcdef0123456789"},
             {"pid", live_ppid},
             {"endpoint", makeExpectedSocketPath(dir.path, live_ppid, "abcdef0123456789").string()}}
            .dump());
    std::filesystem::create_symlink(symlink_target,
                                    dir.path / (std::to_string(live_ppid) + ".json"), dir_ec);
    REQUIRE(!dir_ec);

    const auto empty_res = ipc::listInstances(dir.path);
    CHECK(empty_res.empty());
    CHECK_FALSE(std::filesystem::exists(dead1_reg));
    CHECK_FALSE(std::filesystem::exists(dead1_sock));
    CHECK_FALSE(std::filesystem::exists(dead2_reg));
    CHECK(std::filesystem::is_regular_file(dead2_fake_sock));

    std::filesystem::remove(dir.path / (std::to_string(live_ppid) + ".json"), dir_ec);

    // Top-level document_id fallback when result omits document_id.
    {
        ScopedTempDir probe_dir("uipc_prb1");
        MockIpcServer mock(
            probe_dir.path, live_ppid, "cafebabe00001111",
            [](int cfd, const std::atomic<bool>&) {
                (void)recvLineRaw(cfd, 200);
                const std::string reply = json{{"protocol", 1},
                                               {"ok", true},
                                               {"document_id", "top-level-doc"},
                                               {"result",
                                                {{"file", "/tmp/expanded.urdf"},
                                                 {"xacro_source", "/tmp/source.urdf.xacro"},
                                                 {"robot_name", "xacro_bot"}}}}
                                              .dump() +
                                          "\n";
                (void)sendAllRaw(cfd, reply);
            },
            /*write_registry=*/true, "/tmp/stale.urdf", "/tmp/stale.xacro", "stale_name");

        const auto list = ipc::listInstances(probe_dir.path);
        REQUIRE(list.size() == 1);
        CHECK(list[0].reachable);
        CHECK(list[0].document_id == "top-level-doc");
        CHECK(list[0].file == "/tmp/expanded.urdf");
        CHECK(list[0].xacro_source == "/tmp/source.urdf.xacro");
        CHECK(list[0].robot_name == "xacro_bot");
    }

    {
        ScopedTempDir probe_dir("uipc_prb2");
        MockIpcServer mock_no_doc(
            probe_dir.path, live_ppid, "deadbeef22223333", [](int cfd, const std::atomic<bool>&) {
                (void)recvLineRaw(cfd, 200);
                (void)sendAllRaw(cfd, R"({"protocol":1,"ok":true,"result":{"robot_name":"nodoc"}})"
                                      "\n");
            });

        const auto list = ipc::listInstances(probe_dir.path);
        REQUIRE(list.size() == 1);
        CHECK(list[0].reachable);
        CHECK(list[0].document_id.empty());
        CHECK(list[0].robot_name == "nodoc");
    }
    {
        ScopedTempDir probe_dir("uipc_prb3");
        MockIpcServer mock_bad_types(
            probe_dir.path, live_ppid, "deadbeef44445555", [](int cfd, const std::atomic<bool>&) {
                (void)recvLineRaw(cfd, 200);
                (void)sendAllRaw(cfd, R"({"protocol":1,"ok":true,"result":{"file":123}})"
                                      "\n");
            });

        const auto list = ipc::listInstances(probe_dir.path);
        REQUIRE(list.size() == 1);
        CHECK_FALSE(list[0].reachable);
    }
}

TEST_CASE(
    "ipc::resolveTargetInstance covers env PID, auto-select, ambiguity, xacro, and unreachable") {
    ScopedEnvVar env_pid("URDF_EDITOR_PID");
    env_pid.unset();

    {
        ScopedTempDir empty_dir("uipc_empty");
        const auto res = ipc::resolveTargetInstance(std::nullopt, std::nullopt, empty_dir.path);
        CHECK_FALSE(res.ok);
        CHECK(res.error_code == "no_instances");
        CHECK(res.candidates.empty());
    }

    {
        ScopedTempDir single_dir("uipc_one");
        ScopedTempDir files_dir("uipc_files");
        const std::filesystem::path real_urdf = files_dir.path / "bot.urdf";
        const std::filesystem::path real_xacro = files_dir.path / "bot.urdf.xacro";
        const std::filesystem::path link_urdf = files_dir.path / "alias.urdf";
        writeTextFile(real_urdf, "<robot name='b'/>\n");
        writeTextFile(real_xacro, "<robot name='b'/>\n");
        std::error_code sym_ec;
        std::filesystem::create_symlink(real_urdf, link_urdf, sym_ec);
        REQUIRE(!sym_ec);

        // Self-referential symlink forces weakly_canonical error -> lexically_normal fallback.
        const std::filesystem::path loop_sym = files_dir.path / "loop";
        std::filesystem::create_symlink(loop_sym, loop_sym, sym_ec);
        REQUIRE(!sym_ec);
        const std::string loop_file = (loop_sym / "robot.urdf").string();
        const std::string loop_file_dot = (loop_sym / "." / "robot.urdf").string();

        std::string active_file = real_urdf.string();
        std::string active_xacro = real_xacro.string();

        ipc::BridgeServer srv;
        std::string start_err;
        REQUIRE(srv.start(start_err, single_dir.path));
        srv.updateMetadata(active_file, active_xacro, "one_bot");

        std::atomic<bool> stop_flag{false};
        std::thread poller([&]() {
            while (!stop_flag.load()) {
                srv.poll([&](const std::string&) {
                    return json{{"protocol", 1},
                                {"ok", true},
                                {"result",
                                 {{"file", active_file},
                                  {"xacro_source", active_xacro},
                                  {"robot_name", "one_bot"},
                                  {"document_id", "doc-one"}}}}
                        .dump();
                });
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        });
        ThreadJoiner joiner{stop_flag, poller};

        const auto auto_res =
            ipc::resolveTargetInstance(std::nullopt, std::nullopt, single_dir.path);
        REQUIRE(auto_res.ok);
        CHECK(auto_res.target.pid == srv.pid());
        CHECK(auto_res.target.document_id == "doc-one");

        const auto alias_match = ipc::resolveTargetInstance(
            std::nullopt, std::optional<std::string>(link_urdf.string()), single_dir.path);
        REQUIRE(alias_match.ok);
        CHECK(alias_match.target.pid == srv.pid());

        const auto xacro_match = ipc::resolveTargetInstance(
            srv.pid(), std::optional<std::string>(real_xacro.string()), single_dir.path);
        REQUIRE(xacro_match.ok);
        CHECK(xacro_match.target.pid == srv.pid());

        const auto xacro_conflict = ipc::resolveTargetInstance(
            srv.pid(), std::optional<std::string>("/tmp/unrelated.urdf"), single_dir.path);
        CHECK_FALSE(xacro_conflict.ok);
        CHECK(xacro_conflict.error_code == "conflict");
        CHECK(xacro_conflict.error_message.find(real_xacro.string()) != std::string::npos);

        for (const char* bad_pid : {"abc", "0", "-5", "123abc", "99999999999999999999999999999"}) {
            env_pid.set(bad_pid);
            const auto bad_res =
                ipc::resolveTargetInstance(std::nullopt, std::nullopt, single_dir.path);
            CHECK_FALSE(bad_res.ok);
            CHECK(bad_res.error_code == "invalid_argument");
        }

        env_pid.set("not-a-pid");
        const auto override_res =
            ipc::resolveTargetInstance(srv.pid(), std::nullopt, single_dir.path);
        REQUIRE(override_res.ok);
        CHECK(override_res.target.pid == srv.pid());

        env_pid.set(std::to_string(srv.pid()));
        const auto env_ok = ipc::resolveTargetInstance(std::nullopt, std::nullopt, single_dir.path);
        REQUIRE(env_ok.ok);
        CHECK(env_ok.target.pid == srv.pid());
        env_pid.unset();

        stop_flag.store(true);
        poller.join();
        active_file = loop_file;
        active_xacro.clear();
        stop_flag.store(false);
        poller = std::thread([&]() {
            while (!stop_flag.load()) {
                srv.poll([&](const std::string&) {
                    return json{{"protocol", 1},
                                {"ok", true},
                                {"result", {{"file", active_file}, {"robot_name", "loop_bot"}}}}
                        .dump();
                });
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        });

        const auto loop_match = ipc::resolveTargetInstance(
            std::nullopt, std::optional<std::string>(loop_file_dot), single_dir.path);
        REQUIRE(loop_match.ok);
        CHECK(loop_match.target.pid == srv.pid());

        stop_flag.store(true);
        poller.join();
        srv.stop();
    }

    {
        ScopedTempDir multi_dir("uipc_multi");
        const int64_t other_pid = static_cast<int64_t>(getppid());
        REQUIRE(other_pid != currentTestPid());

        ipc::BridgeServer srv;
        std::string start_err;
        REQUIRE(srv.start(start_err, multi_dir.path));

        std::atomic<bool> stop_flag{false};
        std::thread poller([&]() {
            while (!stop_flag.load()) {
                srv.poll([](const std::string&) {
                    return json{{"protocol", 1},
                                {"ok", true},
                                {"result",
                                 {{"file", "/tmp/shared.urdf"},
                                  {"robot_name", "self_bot"},
                                  {"document_id", "doc-self"}}}}
                        .dump();
                });
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        });
        ThreadJoiner joiner{stop_flag, poller};

        MockIpcServer peer(
            multi_dir.path, other_pid, "feedface12345678",
            [](int cfd, const std::atomic<bool>&) {
                (void)recvLineRaw(cfd, 200);
                const std::string reply = json{{"protocol", 1},
                                               {"ok", true},
                                               {"result",
                                                {{"file", "/tmp/shared.urdf"},
                                                 {"xacro_source", "/tmp/peer_only.xacro"},
                                                 {"robot_name", "peer_bot"},
                                                 {"document_id", "doc-peer"}}}}
                                              .dump() +
                                          "\n";
                (void)sendAllRaw(cfd, reply);
            },
            /*write_registry=*/true, "/tmp/shared.urdf", "/tmp/peer_only.xacro", "peer_bot");

        const auto listed = ipc::listInstances(multi_dir.path);
        REQUIRE(listed.size() == 2);
        CHECK(listed[0].pid < listed[1].pid);
        CHECK(listed[0].reachable);
        CHECK(listed[1].reachable);

        const auto ambig = ipc::resolveTargetInstance(std::nullopt, std::nullopt, multi_dir.path);
        CHECK_FALSE(ambig.ok);
        CHECK(ambig.error_code == "ambiguous");
        CHECK(ambig.candidates.size() == 2);

        const auto file_ambig = ipc::resolveTargetInstance(
            std::nullopt, std::optional<std::string>("/tmp/shared.urdf"), multi_dir.path);
        CHECK_FALSE(file_ambig.ok);
        CHECK(file_ambig.error_code == "ambiguous");
        CHECK(file_ambig.candidates.size() == 2);

        const auto xacro_pick = ipc::resolveTargetInstance(
            std::nullopt, std::optional<std::string>("/tmp/peer_only.xacro"), multi_dir.path);
        REQUIRE(xacro_pick.ok);
        CHECK(xacro_pick.target.pid == other_pid);

        env_pid.set(std::to_string(other_pid));
        const auto env_pick =
            ipc::resolveTargetInstance(std::nullopt, std::nullopt, multi_dir.path);
        REQUIRE(env_pick.ok);
        CHECK(env_pick.target.pid == other_pid);
        env_pid.unset();

        stop_flag.store(true);
        poller.join();
        srv.stop();
    }

    {
        ScopedTempDir unreach_dir("uipc_unr");
        const int64_t live_pid = static_cast<int64_t>(getppid());
        const std::string id = "0123456789abcdef";
        writeTextFile(
            unreach_dir.path / (std::to_string(live_pid) + ".json"),
            json{{"protocol", 1},
                 {"instance_id", id},
                 {"pid", live_pid},
                 {"endpoint", makeExpectedSocketPath(unreach_dir.path, live_pid, id).string()},
                 {"file", "/tmp/unverified.urdf"}}
                .dump());

        const auto pid_file = ipc::resolveTargetInstance(
            live_pid, std::optional<std::string>("/tmp/unverified.urdf"), unreach_dir.path);
        CHECK_FALSE(pid_file.ok);
        CHECK(pid_file.error_code == "connection_failed");

        const auto file_only = ipc::resolveTargetInstance(
            std::nullopt, std::optional<std::string>("/tmp/unverified.urdf"), unreach_dir.path);
        CHECK_FALSE(file_only.ok);
        CHECK(file_only.error_code == "connection_failed");

        // Explicit PID without file match succeeds; transport fails when the caller connects.
        const auto pid_only = ipc::resolveTargetInstance(live_pid, std::nullopt, unreach_dir.path);
        REQUIRE(pid_only.ok);
        CHECK_FALSE(pid_only.target.reachable);
    }
}

#endif  // !_WIN32

TEST_CASE("ipc::sendRequest validates inputs and handles transport errors and framing") {
    {
        const auto r = ipc::sendRequest("", R"({"cmd":"status"})", 100);
        CHECK_FALSE(r.ok);
        CHECK(r.error_code == "connection_failed");
    }
    {
        const auto r = ipc::sendRequest("/tmp/any.sock", "{\"cmd\":\"a\"}\n{\"cmd\":\"b\"}", 100);
        CHECK_FALSE(r.ok);
        CHECK(r.error_code == "invalid_argument");
    }
    {
        const auto r = ipc::sendRequest("/tmp/any.sock", "{\"cmd\":\"a\"}\r", 100);
        CHECK_FALSE(r.ok);
        CHECK(r.error_code == "invalid_argument");
    }

#ifndef _WIN32
    {
        const std::string long_ep = "/tmp/" + std::string(sizeof(sockaddr_un::sun_path), 'a');
        const auto r = ipc::sendRequest(long_ep, R"({"cmd":"status"})", 100);
        CHECK_FALSE(r.ok);
        CHECK(r.error_code == "invalid_argument");
    }

    {
        ScopedTempDir dir("uipc_noconn");
        const auto r =
            ipc::sendRequest((dir.path / "missing.sock").string(), R"({"cmd":"status"})", 100);
        CHECK_FALSE(r.ok);
        CHECK(r.error_code == "connection_failed");
    }

    {
        ScopedTempDir dir("uipc_to");
        MockIpcServer silent(
            dir.path, currentTestPid(), "1111111122222222",
            [](int cfd, const std::atomic<bool>& stop_flag) {
                (void)recvLineRaw(cfd, 100);
                for (int i = 0; i < 40 && !stop_flag.load(); ++i) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(5));
                }
            },
            /*write_registry=*/false);

        const auto r = ipc::sendRequest(silent.endpoint(), R"({"cmd":"slow"})", 70);
        CHECK_FALSE(r.ok);
        CHECK(r.error_code == "timeout");
    }

    {
        ScopedTempDir dir("uipc_eof");
        MockIpcServer empty_closer(
            dir.path, currentTestPid(), "3333333344444444",
            [](int cfd, const std::atomic<bool>&) { (void)recvLineRaw(cfd, 100); },
            /*write_registry=*/false);

        const auto r = ipc::sendRequest(empty_closer.endpoint(), R"({"cmd":"eof"})", 2000);
        CHECK_FALSE(r.ok);
        CHECK(r.error_code == "connection_closed");
    }
    {
        ScopedTempDir dir("uipc_peof");
        MockIpcServer partial_closer(
            dir.path, currentTestPid(), "5555555566666666",
            [](int cfd, const std::atomic<bool>&) {
                (void)recvLineRaw(cfd, 1000);
                (void)sendAllRaw(cfd, R"({"protocol":1,"ok":true)");
            },
            /*write_registry=*/false);

        const auto r = ipc::sendRequest(partial_closer.endpoint(), R"({"cmd":"peof"})", 2000);
        CHECK_FALSE(r.ok);
        CHECK(r.error_code == "connection_closed");
    }

    {
        ScopedTempDir dir("uipc_chk");
        MockIpcServer chunked(
            dir.path, currentTestPid(), "7777777788888888",
            [](int cfd, const std::atomic<bool>&) {
                (void)recvLineRaw(cfd, 1000);
                (void)sendAllRaw(cfd, R"({"protocol":1,)");
                std::this_thread::sleep_for(std::chrono::milliseconds(15));
                (void)sendAllRaw(cfd, R"("ok":true,"chunked":1})"
                                      "\n");
            },
            /*write_registry=*/false);

        const auto r = ipc::sendRequest(chunked.endpoint(), R"({"cmd":"chunked"})", 2000);
        REQUIRE(r.ok);
        const json resp = json::parse(r.response_json);
        CHECK(resp["ok"] == true);
        CHECK(resp["chunked"] == 1);
    }

    {
        ScopedTempDir dir("uipc_big");
        MockIpcServer flood(
            dir.path, currentTestPid(), "99999999aaaaaaaa",
            [](int cfd, const std::atomic<bool>& stop_flag) {
                (void)recvLineRaw(cfd, 1000);
                const std::string block(65536, 'x');
                size_t total = 0;
                const size_t limit = (16U * 1024U * 1024U) + 131072U;
                while (total < limit && !stop_flag.load()) {
                    if (!sendAllRaw(cfd, block)) break;
                    total += block.size();
                }
            },
            /*write_registry=*/false);

        const auto r = ipc::sendRequest(flood.endpoint(), R"({"cmd":"flood"})", 5000);
        CHECK_FALSE(r.ok);
        CHECK(r.error_code == "response_too_large");
    }
#endif  // !_WIN32
}

TEST_CASE("ipc::BridgeServer lifecycle, metadata retry, framing, errors, and concurrency") {
    {
        ipc::BridgeServer idle_srv;
        CHECK_FALSE(idle_srv.isRunning());
        CHECK(idle_srv.poll([](const std::string&) { return "{}"; }) == 0);
        idle_srv.stop();
    }

#ifndef _WIN32
    {
        ScopedTempDir base("uipc_long");
        const std::filesystem::path deep = base.path / std::string(45, 'a') / std::string(45, 'b');
        ipc::BridgeServer srv;
        std::string err;
        CHECK_FALSE(srv.start(err, deep));
        CHECK(err.find("exceeds platform limit") != std::string::npos);
        CHECK(srv.lastError() == err);
        CHECK_FALSE(srv.isRunning());
    }
#endif

    {
        ScopedTempDir dir("uipc_pubf");
        const std::filesystem::path reg_blocker =
            dir.path / (std::to_string(currentTestPid()) + ".json");
        std::error_code mk_ec;
        REQUIRE(std::filesystem::create_directories(reg_blocker / "keep", mk_ec));

        ipc::BridgeServer srv;
        std::string err;
        CHECK_FALSE(srv.start(err, dir.path));
        CHECK_FALSE(err.empty());
        CHECK(srv.lastError() == err);
        CHECK_FALSE(srv.isRunning());
        CHECK(srv.endpoint().empty());
    }

    {
        ScopedTempDir dir("uipc_meta");
        ScopedEnvVar rt_env("URDF_EDITOR_RUNTIME_DIR");
        rt_env.set(dir.path.string());

        ipc::BridgeServer srv;
        REQUIRE(srv.updateMetadata("/tmp/pre.urdf", "/tmp/pre.xacro", "pre_bot"));

        std::string err;
        REQUIRE(srv.start(err));
        CHECK(srv.isRunning());
        CHECK(srv.instanceId().size() == 32);
        CHECK(srv.lastError().empty());

        const std::string original_id = srv.instanceId();
        const std::string original_ep = srv.endpoint();
        REQUIRE(srv.start(err));
        CHECK(srv.instanceId() == original_id);
        CHECK(srv.endpoint() == original_ep);

        const std::filesystem::path reg_path = dir.path / (std::to_string(srv.pid()) + ".json");
        {
            const json reg = json::parse(readTextFile(reg_path));
            CHECK(reg["file"] == "/tmp/pre.urdf");
            CHECK(reg["xacro_source"] == "/tmp/pre.xacro");
            CHECK(reg["robot_name"] == "pre_bot");
        }

        CHECK(srv.updateMetadata("/tmp/pre.urdf", "/tmp/pre.xacro", "pre_bot"));

        // Block <pid>.json with a directory to force updateMetadata() to defer until poll().
        std::error_code fs_ec;
        REQUIRE(std::filesystem::remove(reg_path, fs_ec));
        REQUIRE(std::filesystem::create_directories(reg_path / "block", fs_ec));
        CHECK_FALSE(srv.updateMetadata("/tmp/retried.urdf", "", "retried_bot"));
        CHECK_FALSE(srv.lastError().empty());

        REQUIRE(std::filesystem::remove_all(reg_path, fs_ec) > 0);
        CHECK(srv.poll(ipc::BridgeServer::RequestHandler{}) == 0);
        CHECK(srv.poll([](const std::string&) { return "{}\n"; }) == 0);
        {
            const json reg = json::parse(readTextFile(reg_path));
            CHECK(reg["file"] == "/tmp/retried.urdf");
            CHECK(reg["robot_name"] == "retried_bot");
        }

        // stop() must not delete <pid>.json when another instance_id owns it.
        // Flip only the last hex char so the 8-char endpoint prefix stays valid in
        // readRegistryFile(), forcing removeOwnRegistry() to rely on instance_id ownership.
        std::string other_id = srv.instanceId();
        REQUIRE(other_id.size() == 32);
        other_id.back() = (other_id.back() == '0') ? '1' : '0';
        REQUIRE(other_id != srv.instanceId());
        writeTextFile(reg_path, json{{"protocol", 1},
                                     {"instance_id", other_id},
                                     {"pid", srv.pid()},
                                     {"endpoint", original_ep}}
                                    .dump());
        srv.stop();
        CHECK_FALSE(srv.isRunning());
        CHECK(std::filesystem::is_regular_file(reg_path));
#ifndef _WIN32
        CHECK_FALSE(std::filesystem::exists(original_ep));
#endif

        // Verify stop() DOES remove <pid>.json when the registry belongs to this server.
        REQUIRE(std::filesystem::remove(reg_path, fs_ec));
        REQUIRE(srv.start(err));
        REQUIRE(std::filesystem::is_regular_file(reg_path));
        srv.stop();
        CHECK_FALSE(srv.isRunning());
        CHECK_FALSE(std::filesystem::exists(reg_path));
    }

    {
        ScopedTempDir dir("uipc_proto");
        ipc::BridgeServer srv;
        std::string err;
        REQUIRE(srv.start(err, dir.path));

        {
            std::atomic<bool> stop_flag{false};
            std::thread poller([&]() {
                while (!stop_flag.load()) {
                    srv.poll([](const std::string& req) -> std::string {
                        if (req.size() == ipc::kMaxRequestBytes) {
                            return json{{"ok", true}, {"len", req.size()}}.dump();
                        }
                        const json j = json::parse(req);
                        const std::string cmd = j.value("cmd", "");
                        if (cmd == "throw_std") throw std::runtime_error("boom_std");
                        if (cmd == "throw_int") throw 42;
                        if (cmd == "empty_resp") return "";
                        return json{{"ok", true}, {"echo", cmd}}.dump();
                    });
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
            });
            ThreadJoiner joiner{stop_flag, poller};

            const auto r_std = ipc::sendRequest(srv.endpoint(), R"({"cmd":"throw_std"})", 3000);
            REQUIRE(r_std.ok);
            const json j_std = json::parse(r_std.response_json);
            CHECK(j_std["ok"] == false);
            CHECK(j_std["error"]["code"] == "internal_error");
            CHECK(j_std["error"]["message"] == "boom_std");

            const auto r_int = ipc::sendRequest(srv.endpoint(), R"({"cmd":"throw_int"})", 3000);
            REQUIRE(r_int.ok);
            const json j_int = json::parse(r_int.response_json);
            CHECK(j_int["ok"] == false);
            CHECK(j_int["error"]["code"] == "internal_error");
            CHECK(j_int["error"]["message"].get<std::string>().find("Unexpected error") !=
                  std::string::npos);

            const auto r_empty = ipc::sendRequest(srv.endpoint(), R"({"cmd":"empty_resp"})", 3000);
            REQUIRE(r_empty.ok);
            CHECK(r_empty.response_json.empty());

            // Exact kMaxRequestBytes payload + '\n' succeeds.
            const std::string exact_req(ipc::kMaxRequestBytes, 'b');
            const auto r_exact = ipc::sendRequest(srv.endpoint(), exact_req, 5000);
            REQUIRE(r_exact.ok);
            const json j_exact = json::parse(r_exact.response_json);
            CHECK(j_exact["ok"] == true);
            CHECK(j_exact["len"] == ipc::kMaxRequestBytes);

            // kMaxRequestBytes + 1 payload triggers request_too_large.
            const std::string huge_req(ipc::kMaxRequestBytes + 1, 'a');
            const auto r_big = ipc::sendRequest(srv.endpoint(), huge_req, 5000);
            REQUIRE(r_big.ok);
            const json j_big = json::parse(r_big.response_json);
            CHECK(j_big["ok"] == false);
            CHECK(j_big["error"]["code"] == "request_too_large");

            constexpr int kNumThreads = 6;
            std::vector<std::thread> workers;
            std::vector<ipc::ClientResult> results(kNumThreads);
            for (int i = 0; i < kNumThreads; ++i) {
                workers.emplace_back([&, i]() {
                    results[static_cast<size_t>(i)] = ipc::sendRequest(
                        srv.endpoint(), json{{"cmd", "worker_" + std::to_string(i)}}.dump(), 3000);
                });
            }
            for (auto& w : workers) w.join();
            for (int i = 0; i < kNumThreads; ++i) {
                const auto& cr = results[static_cast<size_t>(i)];
                REQUIRE(cr.ok);
                const json jr = json::parse(cr.response_json);
                CHECK(jr["ok"] == true);
                CHECK(jr["echo"] == "worker_" + std::to_string(i));
            }

            stop_flag.store(true);
            poller.join();
        }

        // Portable deferred-dispatch, read-vs-queue timeout survival, and queue-expiry tests
        // (runs on both Windows named pipes and POSIX):
        {
            struct ScopedJoin {
                std::thread& thr;
                ~ScopedJoin() {
                    if (thr.joinable()) thr.join();
                }
            };

            srv.setClientTimeouts(std::chrono::milliseconds(80), std::chrono::milliseconds(5000),
                                  std::chrono::milliseconds(2000));
            std::atomic<int> handler_calls{0};
            ipc::ClientResult deferred_res;
            std::atomic<bool> client_done{false};
            std::thread client_thr([&]() {
                deferred_res = ipc::sendRequest(srv.endpoint(), R"({"cmd":"deferred"})", 5000);
                client_done.store(true);
            });
            ScopedJoin join_deferred{client_thr};
            auto count_handler = [&](const std::string& req) {
                ++handler_calls;
                return req;
            };
            // Poll with budget=0 until the frame is definitively buffered in the queued state.
            const auto queue_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            while (srv.queuedCount() < 1 && !client_done.load() &&
                   std::chrono::steady_clock::now() < queue_deadline) {
                CHECK(srv.poll(count_handler, /*max_requests=*/0) == 0);
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            std::string client_diag = "client still running";
            if (srv.queuedCount() != 1 && client_done.load()) {
                client_thr.join();
                std::ostringstream oss;
                oss << "client exited early: ok=" << deferred_res.ok
                    << " code=" << deferred_res.error_code << " msg=" << deferred_res.error_message
                    << " resp=" << deferred_res.response_json << " srv_err=" << srv.lastError();
                client_diag = oss.str();
            }
            INFO(client_diag);
            REQUIRE(srv.queuedCount() == 1);
            CHECK(handler_calls.load() == 0);
            CHECK_FALSE(client_done.load());

            // Wait past read_timeout (80ms) while still inside queue_timeout (5000ms) to prove
            // the queued deadline replaced the read deadline.
            std::this_thread::sleep_for(std::chrono::milliseconds(110));
            CHECK(srv.poll(count_handler, /*max_requests=*/0) == 0);
            CHECK(srv.queuedCount() == 1);

            const auto drain_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
            while (!client_done.load() && std::chrono::steady_clock::now() < drain_deadline) {
                (void)srv.poll(count_handler, /*max_requests=*/1);
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            client_thr.join();
            REQUIRE(deferred_res.ok);
            CHECK(deferred_res.response_json == R"({"cmd":"deferred"})");
            CHECK(handler_calls.load() == 1);
            CHECK(srv.queuedCount() == 0);

            // Queue-timeout expiry drops an undispatched queued frame instead of hanging forever.
            srv.setClientTimeouts(std::chrono::milliseconds(1000), std::chrono::milliseconds(60),
                                  std::chrono::milliseconds(1000));
            std::atomic<int> expired_calls{0};
            ipc::ClientResult expired_res;
            std::atomic<bool> expired_done{false};
            std::thread exp_thr([&]() {
                expired_res = ipc::sendRequest(srv.endpoint(), R"({"cmd":"expire_me"})", 3000);
                expired_done.store(true);
            });
            ScopedJoin join_expired{exp_thr};
            auto exp_handler = [&](const std::string& req) {
                ++expired_calls;
                return req;
            };
            const auto exp_q_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            while (srv.queuedCount() < 1 && std::chrono::steady_clock::now() < exp_q_deadline) {
                CHECK(srv.poll(exp_handler, /*max_requests=*/0) == 0);
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            REQUIRE(srv.queuedCount() == 1);
            std::this_thread::sleep_for(std::chrono::milliseconds(90));
            CHECK(srv.poll(exp_handler, /*max_requests=*/1) == 0);
            const auto exp_close_deadline =
                std::chrono::steady_clock::now() + std::chrono::seconds(2);
            while (!expired_done.load() && std::chrono::steady_clock::now() < exp_close_deadline) {
                (void)srv.poll(exp_handler, /*max_requests=*/1);
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            exp_thr.join();
            CHECK_FALSE(expired_res.ok);
            CHECK(expired_res.error_code == "connection_closed");
            CHECK(expired_calls.load() == 0);
            CHECK(srv.queuedCount() == 0);

            // Portable slow-handler test: deterministically queue both frames before enabling
            // dispatch so both clients are ready when the first handler exceeds read_timeout.
            srv.setClientTimeouts(std::chrono::milliseconds(80), std::chrono::milliseconds(5000),
                                  std::chrono::milliseconds(2000));
            ipc::ClientResult slow_r1;
            ipc::ClientResult slow_r2;
            std::atomic<bool> done1{false};
            std::atomic<bool> done2{false};
            std::thread t1([&]() {
                slow_r1 = ipc::sendRequest(srv.endpoint(), R"({"cmd":"slow1"})", 5000);
                done1.store(true);
            });
            ScopedJoin join_t1{t1};
            std::thread t2([&]() {
                slow_r2 = ipc::sendRequest(srv.endpoint(), R"({"cmd":"slow2"})", 5000);
                done2.store(true);
            });
            ScopedJoin join_t2{t2};
            std::atomic<int> slow_calls{0};
            auto slow_handler = [&](const std::string& req) {
                if (++slow_calls == 1) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(120));
                }
                return req;
            };
            const auto both_queued_deadline =
                std::chrono::steady_clock::now() + std::chrono::seconds(2);
            while (srv.queuedCount() < 2 &&
                   std::chrono::steady_clock::now() < both_queued_deadline) {
                CHECK(srv.poll(slow_handler, /*max_requests=*/0) == 0);
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            REQUIRE(srv.queuedCount() == 2);
            const auto slow_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
            while ((!done1.load() || !done2.load()) &&
                   std::chrono::steady_clock::now() < slow_deadline) {
                (void)srv.poll(slow_handler, /*max_requests=*/2);
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            t1.join();
            t2.join();
            REQUIRE(slow_r1.ok);
            REQUIRE(slow_r2.ok);
            CHECK(slow_r1.response_json == R"({"cmd":"slow1"})");
            CHECK(slow_r2.response_json == R"({"cmd":"slow2"})");

            srv.setClientTimeouts(std::chrono::seconds(5), std::chrono::seconds(30),
                                  std::chrono::seconds(5));
        }

#ifdef _WIN32
        // Windows named-pipe pipelining regression: send >16 KiB trailing data (exceeding
        // kWinIoBufSize=16 KiB while fitting inside the 64 KiB pipe buffer) so trailing bytes
        // genuinely remain for kDraining to discard without prematurely disconnecting the pipe.
        {
            std::atomic<bool> stop_flag{false};
            std::thread poller([&]() {
                while (!stop_flag.load()) {
                    srv.poll([](const std::string& req) { return req; });
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
            });
            ThreadJoiner joiner{stop_flag, poller};

            HANDLE pipe = CreateFileA(srv.endpoint().c_str(), GENERIC_READ | GENERIC_WRITE, 0,
                                      nullptr, OPEN_EXISTING, 0, nullptr);
            REQUIRE(pipe != INVALID_HANDLE_VALUE);
            struct ScopedPipe {
                HANDLE h;
                ~ScopedPipe() {
                    if (h != INVALID_HANDLE_VALUE) CloseHandle(h);
                }
            } pipe_guard{pipe};

            const std::string pipelined = std::string(R"({"cmd":"win_pipe"})"
                                                      "\n") +
                                          std::string(24U * 1024U, 'q');
            DWORD written = 0;
            REQUIRE(WriteFile(pipe, pipelined.data(), static_cast<DWORD>(pipelined.size()),
                              &written, nullptr));
            REQUIRE(written == pipelined.size());

            // Give the server multiple poll cycles to write the reply and drain trailing bytes
            // before the client reads its response.
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            std::string reply;
            char buf[256];
            DWORD got = 0;
            while (reply.find('\n') == std::string::npos &&
                   ReadFile(pipe, buf, sizeof(buf), &got, nullptr) && got > 0) {
                reply.append(buf, got);
            }
            const size_t nl = reply.find('\n');
            REQUIRE(nl != std::string::npos);
            CHECK(reply.substr(0, nl) == R"({"cmd":"win_pipe"})");
        }
#endif

#ifndef _WIN32
        // Exact single-poll slow-handler regression: both clients connect and write before the
        // first poll(), client A's handler exceeds read_timeout, and client B still completes in
        // the same poll() because Phase 1 classified B as queued before A's handler ran.
        {
            srv.setClientTimeouts(std::chrono::milliseconds(80), std::chrono::milliseconds(5000),
                                  std::chrono::milliseconds(2000));
            ScopedFd ca = connectUnixSocket(srv.endpoint());
            ScopedFd cb = connectUnixSocket(srv.endpoint());
            REQUIRE(sendAllRaw(ca.get(), R"({"id":"a"})"
                                         "\n"));
            REQUIRE(sendAllRaw(cb.get(), R"({"id":"b"})"
                                         "\n"));
            int call_idx = 0;
            const size_t n = srv.poll(
                [&](const std::string& req) {
                    if (++call_idx == 1) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(120));
                    }
                    return req;
                },
                /*max_requests=*/2);
            CHECK(n == 2);
            const auto ra = recvLineRaw(ca.get(), 2000);
            const auto rb = recvLineRaw(cb.get(), 2000);
            REQUIRE(ra.has_value());
            REQUIRE(rb.has_value());
            CHECK(*ra == R"({"id":"a"})");
            CHECK(*rb == R"({"id":"b"})");
            srv.setClientTimeouts(std::chrono::seconds(5), std::chrono::seconds(30),
                                  std::chrono::seconds(5));
        }

        {
            std::string seen;
            ScopedFd client = connectUnixSocket(srv.endpoint());
            REQUIRE(sendAllRaw(client.get(), R"({"cmd":"crlf"})"
                                             "\r\n"));
            CHECK(srv.poll([&](const std::string& req) {
                seen = req;
                return R"({"ok":true})";
            }) == 1);
            CHECK(seen == R"({"cmd":"crlf"})");
            const auto reply = recvLineRaw(client.get(), 2000);
            REQUIRE(reply.has_value());
            CHECK(*reply == R"({"ok":true})");
        }

        // Exact kMaxRequestBytes payload with CRLF and pipelined trailing bytes both succeed,
        // whereas kMaxRequestBytes + 1 with CRLF fails with request_too_large.
        // Use nonblocking sockets with bounded cancellation so sender threads can never hang.
        {
            std::string exact_crlf(ipc::kMaxRequestBytes, 'c');
            exact_crlf += "\r\n";
            ScopedFd client = connectUnixSocket(srv.endpoint(), /*non_blocking=*/true);
            std::atomic<bool> cancel_send{false};
            size_t sent_bytes = 0;
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            std::thread sender([&]() {
                sent_bytes = sendRawBounded(client.get(), exact_crlf, deadline, cancel_send);
            });
            size_t seen_len = 0;
            while (seen_len == 0 && std::chrono::steady_clock::now() < deadline) {
                (void)srv.poll([&](const std::string& req) {
                    seen_len = req.size();
                    return R"({"ok":true})";
                });
                if (seen_len == 0) std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            cancel_send.store(true);
            sender.join();
            CHECK(sent_bytes == exact_crlf.size());
            CHECK(seen_len == ipc::kMaxRequestBytes);
            const auto reply = recvLineRaw(client.get(), 2000);
            REQUIRE(reply.has_value());
            CHECK(*reply == R"({"ok":true})");
        }
        {
            std::string pipelined(ipc::kMaxRequestBytes, 'p');
            pipelined += "\n";
            pipelined += std::string(4096, 'q');
            ScopedFd client = connectUnixSocket(srv.endpoint(), /*non_blocking=*/true);
            std::atomic<bool> cancel_send{false};
            size_t sent_bytes = 0;
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            std::thread sender([&]() {
                sent_bytes = sendRawBounded(client.get(), pipelined, deadline, cancel_send);
            });
            size_t seen_len = 0;
            while (seen_len == 0 && std::chrono::steady_clock::now() < deadline) {
                (void)srv.poll([&](const std::string& req) {
                    seen_len = req.size();
                    return R"({"ok":true})";
                });
                if (seen_len == 0) std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            const auto reply = recvLineRaw(client.get(), 2000);
            cancel_send.store(true);
            (void)shutdown(client.get(), SHUT_WR);
            sender.join();
            CHECK(sent_bytes >= ipc::kMaxRequestBytes + 1);
            CHECK(seen_len == ipc::kMaxRequestBytes);
            REQUIRE(reply.has_value());
            CHECK(*reply == R"({"ok":true})");
        }
        {
            std::string over_crlf(ipc::kMaxRequestBytes + 1, 'o');
            over_crlf += "\r\n";
            ScopedFd client = connectUnixSocket(srv.endpoint(), /*non_blocking=*/true);
            std::atomic<bool> cancel_send{false};
            size_t sent_bytes = 0;
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            std::thread sender([&]() {
                sent_bytes = sendRawBounded(client.get(), over_crlf, deadline, cancel_send);
            });
            std::optional<std::string> reply;
            while (!reply.has_value() && std::chrono::steady_clock::now() < deadline) {
                (void)srv.poll([](const std::string&) { return R"({"ok":true})"; });
                reply = recvLineRaw(client.get(), 20);
            }
            cancel_send.store(true);
            (void)shutdown(client.get(), SHUT_WR);
            sender.join();
            CHECK(sent_bytes > ipc::kMaxRequestBytes);
            REQUIRE(reply.has_value());
            const json j = json::parse(*reply);
            CHECK(j["ok"] == false);
            CHECK(j["error"]["code"] == "request_too_large");
        }

        {
            std::string seen;
            ScopedFd client = connectUnixSocket(srv.endpoint());
            REQUIRE(sendAllRaw(client.get(), R"({"cmd":)"));
            CHECK(srv.poll([&](const std::string& req) {
                seen = req;
                return R"({"ok":true})";
            }) == 0);
            CHECK(seen.empty());
            REQUIRE(sendAllRaw(client.get(), R"("frag"})"
                                             "\n"));
            CHECK(srv.poll([&](const std::string& req) {
                seen = req;
                return R"({"ok":true})";
            }) == 1);
            CHECK(seen == R"({"cmd":"frag"})");
            const auto reply = recvLineRaw(client.get(), 2000);
            REQUIRE(reply.has_value());
            CHECK(*reply == R"({"ok":true})");
        }

        {
            int calls = 0;
            ScopedFd client = connectUnixSocket(srv.endpoint());
            REQUIRE(sendAllRaw(client.get(), R"({"partial":1)"));
            CHECK(srv.poll([&](const std::string&) {
                ++calls;
                return R"({"ok":true})";
            }) == 0);
            client.reset();
            CHECK(srv.poll([&](const std::string&) {
                ++calls;
                return R"({"ok":true})";
            }) == 0);
            CHECK(calls == 0);
        }

        // 512 KiB exceeds typical Unix socket buffers to exercise EAGAIN partial writes.
        {
            const std::string payload(512U * 1024U, 'z');
            const std::string expected_line =
                std::string(R"({"ok":true,"data":")") + payload + R"("})";
            ScopedFd client = connectUnixSocket(srv.endpoint(), /*non_blocking=*/true);
            REQUIRE(sendAllRaw(client.get(), R"({"cmd":"large"})"
                                             "\n"));

            auto large_handler = [&](const std::string&) { return expected_line; };
            CHECK(srv.poll(large_handler) == 1);

            std::string received;
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            char chunk[16384];
            while (received.find('\n') == std::string::npos &&
                   std::chrono::steady_clock::now() < deadline) {
                while (true) {
                    const ssize_t n = recv(client.get(), chunk, sizeof(chunk), 0);
                    if (n > 0) {
                        received.append(chunk, static_cast<size_t>(n));
                        continue;
                    }
                    break;
                }
                if (received.find('\n') == std::string::npos) {
                    (void)srv.poll(large_handler);
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
            }
            const size_t nl = received.find('\n');
            REQUIRE(nl != std::string::npos);
            CHECK(received.substr(0, nl) == expected_line);
        }

        // Drop client mid-buffered write to exercise EPIPE handling.
        {
            const std::string payload(512U * 1024U, 'q');
            ScopedFd client = connectUnixSocket(srv.endpoint(), /*non_blocking=*/true);
            REQUIRE(sendAllRaw(client.get(), R"({"cmd":"abort_read"})"
                                             "\n"));
            auto large_handler = [&](const std::string&) { return payload; };
            CHECK(srv.poll(large_handler) == 1);
            client.reset();
            CHECK(srv.poll(large_handler) == 0);
        }

        // Half-close c2/c3 to verify deferred buffered frames survive SHUT_WR under max_requests.
        {
            ScopedFd c1 = connectUnixSocket(srv.endpoint());
            ScopedFd c2 = connectUnixSocket(srv.endpoint());
            ScopedFd c3 = connectUnixSocket(srv.endpoint());
            REQUIRE(sendAllRaw(c1.get(), R"({"id":1})"
                                         "\n"));
            REQUIRE(sendAllRaw(c2.get(), R"({"id":2})"
                                         "\n"));
            REQUIRE(sendAllRaw(c3.get(), R"({"id":3})"
                                         "\n"));
            CHECK(shutdown(c2.get(), SHUT_WR) == 0);
            CHECK(shutdown(c3.get(), SHUT_WR) == 0);

            auto echo_handler = [](const std::string& req) { return req; };
            CHECK(srv.poll(echo_handler, /*max_requests=*/1) == 1);
            CHECK(srv.poll(echo_handler, /*max_requests=*/2) == 2);

            const auto r1 = recvLineRaw(c1.get(), 2000);
            const auto r2 = recvLineRaw(c2.get(), 2000);
            const auto r3 = recvLineRaw(c3.get(), 2000);
            REQUIRE(r1.has_value());
            REQUIRE(r2.has_value());
            REQUIRE(r3.has_value());
            CHECK(*r1 == R"({"id":1})");
            CHECK(*r2 == R"({"id":2})");
            CHECK(*r3 == R"({"id":3})");
        }

        {
            ScopedFd active1 = connectUnixSocket(srv.endpoint(), /*non_blocking=*/true);
            ScopedFd active2 = connectUnixSocket(srv.endpoint(), /*non_blocking=*/true);
            CHECK(srv.poll([](const std::string&) { return "{}"; }) == 0);
            srv.stop();
            CHECK_FALSE(srv.isRunning());
            for (const int fd : {active1.get(), active2.get()}) {
                pollfd pfd{};
                pfd.fd = fd;
                pfd.events = POLLIN;
                REQUIRE(::poll(&pfd, 1, 1000) > 0);
                char byte = 0;
                CHECK(recv(fd, &byte, 1, 0) == 0);
            }
        }
#endif  // !_WIN32
    }
}
