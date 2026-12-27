#include <fmt/format.h>
#include <xacro.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <functional>
#include <pugixml.hpp>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace urdf {

namespace {

// Maximum wall-clock runtime for a single xacro subprocess invocation, in milliseconds.
constexpr int kXacroTimeoutMs = 15000;
// Per-stream (stdout/stderr) byte capture cap to guard against runaway subprocess output.
constexpr size_t kMaxOutputBytes = 64U * 1024U * 1024U;

// Outcome of running an external subprocess with captured stdout/stderr and timeout handling.
struct ProcessResult {
    // True if the executable was not found on PATH or at the specified path.
    bool not_found = false;
    // True if the subprocess was terminated after exceeding kXacroTimeoutMs.
    bool timed_out = false;
    // True if OS process or pipe setup failed for a reason other than not_found.
    bool spawn_error = false;
    // Subprocess exit status (or 128 + signal on POSIX), or -1 if unavailable.
    int exit_code = -1;
    // Captured stdout bytes (truncated at kMaxOutputBytes).
    std::string stdout_data;
    // Captured stderr bytes (truncated at kMaxOutputBytes).
    std::string stderr_data;
    // OS error message when spawn_error is true.
    std::string spawn_error_msg;
};

// Strips leading and trailing ASCII whitespace characters from s.
std::string trimWhitespace(std::string s) {
    auto isSpace = [](unsigned char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n'; };
    while (!s.empty() && isSpace(static_cast<unsigned char>(s.front()))) s.erase(s.begin());
    while (!s.empty() && isSpace(static_cast<unsigned char>(s.back()))) s.pop_back();
    return s;
}

// Recursively walks node collecting distinct <xacro:arg> declarations in document order.
void collectXacroArgs(const pugi::xml_node& node, std::set<std::string>& seen,
                      std::vector<XacroArg>& out) {
    for (pugi::xml_node child = node.first_child(); child; child = child.next_sibling()) {
        if (child.type() != pugi::node_element) continue;
        if (std::strcmp(child.name(), "xacro:arg") == 0) {
            const std::string name = child.attribute("name").as_string();
            if (!name.empty() && seen.insert(name).second) {
                const pugi::xml_attribute def_attr = child.attribute("default");
                out.push_back(XacroArg{name, def_attr.as_string(), !def_attr.empty()});
            }
        }
        collectXacroArgs(child, seen, out);
    }
}

#ifdef _WIN32

// Converts a UTF-8 string into a Windows UTF-16 std::wstring.
std::wstring utf8ToWide(const std::string& s) {
    if (s.empty()) return {};
    const int needed =
        MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), nullptr, 0);
    if (needed <= 0) return {};
    std::wstring out(static_cast<size_t>(needed), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), out.data(), needed);
    return out;
}

// Converts a UTF-8 path string to a std::filesystem::path using wide characters on Windows.
std::filesystem::path toFsPath(const std::string& utf8_path) {
    return std::filesystem::path(utf8ToWide(utf8_path));
}

// Move-disabled RAII wrapper around a Win32 HANDLE that closes valid handles on destruction.
struct ScopedHandle {
    // Owned Win32 handle, or nullptr / INVALID_HANDLE_VALUE when empty.
    HANDLE h = nullptr;

    ScopedHandle() = default;
    explicit ScopedHandle(HANDLE handle) : h(handle) {}
    ScopedHandle(const ScopedHandle&) = delete;
    ScopedHandle& operator=(const ScopedHandle&) = delete;
    ~ScopedHandle() { reset(); }

    // Closes any currently held handle and replaces it with next.
    void reset(HANDLE next = nullptr) {
        if (h != nullptr && h != INVALID_HANDLE_VALUE) {
            CloseHandle(h);
        }
        h = next;
    }
    // Returns true if the stored handle is neither null nor INVALID_HANDLE_VALUE.
    bool valid() const { return h != nullptr && h != INVALID_HANDLE_VALUE; }
};

// Quotes a single command-line argument according to Win32 CommandLineToArgvW rules.
std::wstring quoteWinArg(const std::wstring& arg) {
    if (!arg.empty() && arg.find_first_of(L" \t\n\v\"") == std::wstring::npos) {
        return arg;
    }
    std::wstring quoted = L"\"";
    size_t backslashes = 0;
    for (wchar_t ch : arg) {
        if (ch == L'\\') {
            ++backslashes;
        } else if (ch == L'"') {
            quoted.append(backslashes * 2 + 1, L'\\');
            quoted.push_back(L'"');
            backslashes = 0;
        } else {
            quoted.append(backslashes, L'\\');
            quoted.push_back(ch);
            backslashes = 0;
        }
    }
    quoted.append(backslashes * 2, L'\\');
    quoted.push_back(L'"');
    return quoted;
}

// Drains a Win32 pipe handle into out until EOF, capping stored bytes at kMaxOutputBytes.
void readWinPipe(HANDLE handle, std::string& out) {
    std::array<char, 4096> buf{};
    DWORD bytes_read = 0;
    while (ReadFile(handle, buf.data(), static_cast<DWORD>(buf.size()), &bytes_read, nullptr) &&
           bytes_read > 0) {
        if (out.size() < kMaxOutputBytes) {
            const size_t take =
                std::min(static_cast<size_t>(bytes_read), kMaxOutputBytes - out.size());
            out.append(buf.data(), take);
        }
    }
}

// Spawns argv directly via CreateProcessW (no shell), capturing stdout/stderr with a timeout.
ProcessResult runProcess(const std::vector<std::string>& argv) {
    ProcessResult res;
    if (argv.empty()) {
        res.spawn_error = true;
        res.spawn_error_msg = "Empty command.";
        return res;
    }

    SECURITY_ATTRIBUTES sa{};
    sa.nLength = sizeof(sa);
    sa.bInheritHandle = TRUE;

    ScopedHandle stdout_r;
    ScopedHandle stdout_w;
    ScopedHandle stderr_r;
    ScopedHandle stderr_w;
    if (!CreatePipe(&stdout_r.h, &stdout_w.h, &sa, 0) ||
        !CreatePipe(&stderr_r.h, &stderr_w.h, &sa, 0)) {
        res.spawn_error = true;
        res.spawn_error_msg = "Failed to create subprocess pipes.";
        return res;
    }
    SetHandleInformation(stdout_r.h, HANDLE_FLAG_INHERIT, 0);
    SetHandleInformation(stderr_r.h, HANDLE_FLAG_INHERIT, 0);

    ScopedHandle nul_in(CreateFileW(L"NUL", GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE, &sa,
                                    OPEN_EXISTING, 0, nullptr));

    // Kill the entire process tree when the Job Object closes so grandchildren cannot keep pipe
    // write ends open after a timeout.
    ScopedHandle job(CreateJobObjectW(nullptr, nullptr));
    if (job.valid()) {
        JOBOBJECT_EXTENDED_LIMIT_INFORMATION jeli{};
        jeli.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
        SetInformationJobObject(job.h, JobObjectExtendedLimitInformation, &jeli, sizeof(jeli));
    }

    std::wstring cmdline;
    for (size_t i = 0; i < argv.size(); ++i) {
        if (i > 0) cmdline.push_back(L' ');
        cmdline += quoteWinArg(utf8ToWide(argv[i]));
    }

    STARTUPINFOW si{};
    si.cb = sizeof(si);
    si.dwFlags = STARTF_USESTDHANDLES;
    si.hStdOutput = stdout_w.h;
    si.hStdError = stderr_w.h;
    si.hStdInput = nul_in.valid() ? nul_in.h : nullptr;

    PROCESS_INFORMATION pi{};
    const BOOL created =
        CreateProcessW(nullptr, cmdline.data(), nullptr, nullptr, TRUE,
                       CREATE_NO_WINDOW | CREATE_SUSPENDED, nullptr, nullptr, &si, &pi);
    stdout_w.reset();
    stderr_w.reset();
    nul_in.reset();

    if (!created) {
        const DWORD err = GetLastError();
        if (err == ERROR_FILE_NOT_FOUND || err == ERROR_PATH_NOT_FOUND ||
            err == ERROR_CANT_ACCESS_FILE) {
            res.not_found = true;
        } else {
            res.spawn_error = true;
            res.spawn_error_msg = fmt::format("Failed to launch '{}' (Win32 error {}).", argv[0],
                                              static_cast<unsigned long>(err));
        }
        return res;
    }

    ScopedHandle proc_h(pi.hProcess);
    ScopedHandle thread_h(pi.hThread);
    if (job.valid()) {
        AssignProcessToJobObject(job.h, proc_h.h);
    }
    ResumeThread(thread_h.h);

    std::thread out_thread(readWinPipe, stdout_r.h, std::ref(res.stdout_data));
    std::thread err_thread(readWinPipe, stderr_r.h, std::ref(res.stderr_data));

    const DWORD wait_rc = WaitForSingleObject(proc_h.h, static_cast<DWORD>(kXacroTimeoutMs));
    if (wait_rc == WAIT_OBJECT_0) {
        DWORD code = 1;
        if (GetExitCodeProcess(proc_h.h, &code)) {
            res.exit_code = static_cast<int>(code);
        }
    } else {
        // Terminate entire tree via Job Object (falling back to TerminateProcess) so pipe readers
        // always observe EOF and join cleanly.
        if (job.valid()) {
            job.reset();
        } else {
            TerminateProcess(proc_h.h, 1);
        }
        WaitForSingleObject(proc_h.h, 2000);
        if (wait_rc == WAIT_TIMEOUT) {
            res.timed_out = true;
        } else {
            res.spawn_error = true;
            res.spawn_error_msg = fmt::format("Failed waiting for '{}' (Win32 wait status {}).",
                                              argv[0], static_cast<unsigned long>(wait_rc));
        }
    }

    out_thread.join();
    err_thread.join();
    return res;
}

#else

// Converts a UTF-8 path string to a std::filesystem::path on POSIX platforms.
std::filesystem::path toFsPath(const std::string& utf8_path) {
    return std::filesystem::path(utf8_path);
}

// Move-disabled RAII wrapper around a POSIX file descriptor.
struct ScopedFd {
    // Owned POSIX file descriptor, or -1 when closed.
    int fd = -1;

    ScopedFd() = default;
    explicit ScopedFd(int f) : fd(f) {}
    ScopedFd(const ScopedFd&) = delete;
    ScopedFd& operator=(const ScopedFd&) = delete;
    ~ScopedFd() { reset(); }

    // Closes any open descriptor and replaces it with next.
    void reset(int next = -1) {
        if (fd >= 0) close(fd);
        fd = next;
    }
};

// Creates a pipe and binds both ends to ScopedFd instances.
bool makePipe(ScopedFd& read_end, ScopedFd& write_end) {
    int fds[2] = {-1, -1};
    if (pipe(fds) != 0) return false;
    read_end.reset(fds[0]);
    write_end.reset(fds[1]);
    return true;
}

// Spawns argv directly via fork/execvp (no shell), capturing stdout/stderr with a timeout.
ProcessResult runProcess(const std::vector<std::string>& argv) {
    ProcessResult res;
    if (argv.empty()) {
        res.spawn_error = true;
        res.spawn_error_msg = "Empty command.";
        return res;
    }

    ScopedFd stdout_r;
    ScopedFd stdout_w;
    ScopedFd stderr_r;
    ScopedFd stderr_w;
    ScopedFd exec_err_r;
    ScopedFd exec_err_w;
    if (!makePipe(stdout_r, stdout_w) || !makePipe(stderr_r, stderr_w) ||
        !makePipe(exec_err_r, exec_err_w)) {
        res.spawn_error = true;
        res.spawn_error_msg = fmt::format("Failed to create pipes: {}", std::strerror(errno));
        return res;
    }
    // Keep exec_err_w >= 3 so dup2(1/2) in the child can never clobber it even if the parent
    // started with stdout/stderr closed (e.g. macOS Finder / desktop launchers).
    if (exec_err_w.fd < 3) {
        const int moved = fcntl(exec_err_w.fd, F_DUPFD_CLOEXEC, 3);
        if (moved < 0) {
            res.spawn_error = true;
            res.spawn_error_msg = fmt::format("Failed to dup error pipe: {}", std::strerror(errno));
            return res;
        }
        exec_err_w.reset(moved);
    } else {
        fcntl(exec_err_w.fd, F_SETFD, FD_CLOEXEC);
    }

    std::vector<char*> c_argv;
    c_argv.reserve(argv.size() + 1);
    for (const auto& arg : argv) {
        c_argv.push_back(const_cast<char*>(arg.c_str()));
    }
    c_argv.push_back(nullptr);

    const pid_t pid = fork();
    if (pid < 0) {
        res.spawn_error = true;
        res.spawn_error_msg = fmt::format("Failed to fork process: {}", std::strerror(errno));
        return res;
    }

    if (pid == 0) {
        setpgid(0, 0);
        stdout_r.reset();
        stderr_r.reset();
        exec_err_r.reset();

        const int devnull = open("/dev/null", O_RDONLY);
        if (devnull >= 0) {
            if (devnull != STDIN_FILENO) {
                dup2(devnull, STDIN_FILENO);
                close(devnull);
            }
        }

        // Handle rare case where stdout_w == STDERR_FILENO before dup2.
        int out_fd = stdout_w.fd;
        int err_fd = stderr_w.fd;
        if (err_fd == STDOUT_FILENO) {
            const int tmp = dup(err_fd);
            if (tmp >= 0) {
                close(err_fd);
                err_fd = tmp;
            }
        }
        if (out_fd != STDOUT_FILENO) {
            dup2(out_fd, STDOUT_FILENO);
            close(out_fd);
        }
        if (err_fd != STDERR_FILENO) {
            dup2(err_fd, STDERR_FILENO);
            close(err_fd);
        }

        execvp(c_argv[0], c_argv.data());
        const int exec_errno = errno;
        const ssize_t ignored = write(exec_err_w.fd, &exec_errno, sizeof(exec_errno));
        (void)ignored;
        _exit(127);
    }

    stdout_w.reset();
    stderr_w.reset();
    exec_err_w.reset();

    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(kXacroTimeoutMs);
    std::array<char, 4096> buf{};

    while (stdout_r.fd >= 0 || stderr_r.fd >= 0) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            res.timed_out = true;
            kill(-pid, SIGKILL);
            break;
        }
        const int remaining_ms = static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());

        std::array<pollfd, 2> fds{};
        nfds_t nfds = 0;
        int out_idx = -1;
        int err_idx = -1;
        if (stdout_r.fd >= 0) {
            out_idx = static_cast<int>(nfds);
            fds[nfds++] = {stdout_r.fd, POLLIN, 0};
        }
        if (stderr_r.fd >= 0) {
            err_idx = static_cast<int>(nfds);
            fds[nfds++] = {stderr_r.fd, POLLIN, 0};
        }

        const int ready = poll(fds.data(), nfds, std::max(1, remaining_ms));
        if (ready < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (ready == 0) {
            res.timed_out = true;
            kill(-pid, SIGKILL);
            break;
        }

        auto drain = [&](int idx, ScopedFd& sfd, std::string& dst) {
            if (idx < 0) return;
            const short revents = fds[static_cast<size_t>(idx)].revents;
            if ((revents & (POLLIN | POLLHUP | POLLERR | POLLNVAL)) == 0) return;
            const ssize_t n = read(sfd.fd, buf.data(), buf.size());
            if (n > 0) {
                if (dst.size() < kMaxOutputBytes) {
                    const size_t take =
                        std::min(static_cast<size_t>(n), kMaxOutputBytes - dst.size());
                    dst.append(buf.data(), take);
                }
            } else if (n == 0 || (n < 0 && errno != EINTR)) {
                sfd.reset();
            }
        };

        drain(out_idx, stdout_r, res.stdout_data);
        drain(err_idx, stderr_r, res.stderr_data);
    }

    stdout_r.reset();
    stderr_r.reset();

    // Read exec_err_pipe completely (handling EINTR and short reads).
    int exec_errno = 0;
    size_t err_read = 0;
    while (err_read < sizeof(exec_errno)) {
        const ssize_t n = read(exec_err_r.fd, reinterpret_cast<char*>(&exec_errno) + err_read,
                               sizeof(exec_errno) - err_read);
        if (n > 0) {
            err_read += static_cast<size_t>(n);
        } else if (n == 0) {
            break;
        } else if (errno != EINTR) {
            break;
        }
    }
    exec_err_r.reset();

    // Wait with deadline even if the child closed stdout/stderr before hanging.
    int status = 0;
    for (;;) {
        const pid_t w = waitpid(pid, &status, WNOHANG);
        if (w == pid) break;
        if (w < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (std::chrono::steady_clock::now() >= deadline) {
            res.timed_out = true;
            kill(-pid, SIGKILL);
            while (waitpid(pid, &status, 0) < 0 && errno == EINTR) {
            }
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    if (err_read == sizeof(exec_errno) && exec_errno != 0) {
        if (exec_errno == ENOENT) {
            res.not_found = true;
        } else {
            res.spawn_error = true;
            res.spawn_error_msg =
                fmt::format("Failed to execute '{}': {}", argv[0], std::strerror(exec_errno));
        }
        return res;
    }

    if (WIFEXITED(status)) {
        res.exit_code = WEXITSTATUS(status);
    } else if (WIFSIGNALED(status)) {
        res.exit_code = 128 + WTERMSIG(status);
    }
    return res;
}

#endif

// Returns true when a fallback Python xacro invocation failed because python/xacro is absent.
bool isMissingXacroFallback(const ProcessResult& proc) {
    if (proc.not_found) return true;
    if (proc.exit_code == 0) return false;
    if (proc.stderr_data.find("No module named 'xacro'") != std::string::npos ||
        proc.stderr_data.find("No module named xacro") != std::string::npos) {
        return true;
    }
#ifdef _WIN32
    // Windows 10/11 Microsoft Store python.exe App Execution Alias exits 9009 with a stub message.
    if (proc.exit_code == 9009 &&
        proc.stderr_data.find("Python was not found") != std::string::npos) {
        return true;
    }
#endif
    return false;
}

}  // namespace

std::vector<XacroArg> parseXacroArgs(const std::string& xacro_path) {
    std::vector<XacroArg> args;
    std::error_code ec;
    const std::filesystem::path fs_path = toFsPath(xacro_path);
    if (xacro_path.empty() || !std::filesystem::is_regular_file(fs_path, ec)) return args;

    pugi::xml_document doc;
    if (!doc.load_file(fs_path.c_str())) return args;
    std::set<std::string> seen;
    collectXacroArgs(doc, seen, args);
    return args;
}

std::string xacroInstallCommand() {
#ifdef _WIN32
    return "py -m pip install xacro";
#elif defined(__APPLE__)
    return "pip3 install xacro";
#else
    return "pip install xacro";
#endif
}

std::string xacroInstallHint() {
#ifdef _WIN32
    return "The 'xacro' tool was not found in PATH.\n\n"
           "To open .xacro files on Windows, install Python (with \"Add Python to PATH\" enabled) "
           "and run:\n"
           "  py -m pip install xacro\n\n"
           "Then restart URDF Editor and try opening the file again.";
#elif defined(__APPLE__)
    return "The 'xacro' tool was not found in PATH.\n\n"
           "To open .xacro files on macOS, install the Python xacro package:\n"
           "  pip3 install xacro\n"
           "(or with pipx: pipx install xacro)\n\n"
           "Make sure your Python scripts directory is in PATH, then try opening the file again.";
#else
    return "The 'xacro' tool was not found in PATH.\n\n"
           "To open .xacro files on Linux, install the Python xacro package:\n"
           "  pip install xacro\n"
           "(or via ROS: sudo apt install ros-$ROS_DISTRO-xacro, then source setup.bash)\n\n"
           "Make sure 'xacro' is in PATH, then try opening the file again.";
#endif
}

XacroResult expandXacroFile(const std::string& xacro_path,
                            const std::vector<std::pair<std::string, std::string>>& args,
                            const std::string& executable) {
    XacroResult out;
    std::error_code ec;
    if (xacro_path.empty() || !std::filesystem::is_regular_file(toFsPath(xacro_path), ec)) {
        out.error = fmt::format("Xacro file not found: '{}'", xacro_path);
        return out;
    }

    auto makeArgv = [&](std::vector<std::string> prefix) {
        prefix.push_back(xacro_path);
        for (const auto& [k, v] : args) {
            // Skip invalid arg names (e.g. leading '-' could be parsed as a CLI flag by xacro).
            if (!k.empty() && k[0] != '-' && k.find(":=") == std::string::npos) {
                prefix.push_back(fmt::format("{}:={}", k, v));
            }
        }
        return prefix;
    };

    ProcessResult proc = runProcess(makeArgv({executable}));

    // If the default "xacro" binary wasn't found in PATH, fall back to running the Python module
    // directly (common when pip's user scripts directory isn't on PATH).
    if (proc.not_found && executable == "xacro") {
#ifdef _WIN32
        const std::vector<std::vector<std::string>> fallbacks = {
            {"py", "-m", "xacro"},
            {"python", "-m", "xacro"},
        };
#else
        const std::vector<std::vector<std::string>> fallbacks = {
            {"python3", "-m", "xacro"},
        };
#endif
        for (const auto& fb : fallbacks) {
            ProcessResult fb_proc = runProcess(makeArgv(fb));
            if (isMissingXacroFallback(fb_proc)) {
                continue;
            }
            proc = std::move(fb_proc);
            break;
        }
    }

    if (proc.not_found) {
        out.executable_not_found = true;
        out.error = xacroInstallHint();
        return out;
    }
    if (proc.spawn_error) {
        out.error = proc.spawn_error_msg;
        return out;
    }
    if (proc.timed_out) {
        out.error = fmt::format("xacro timed out after {} seconds while expanding '{}'.",
                                kXacroTimeoutMs / 1000, xacro_path);
        return out;
    }
    if (proc.exit_code != 0) {
        const std::string details = trimWhitespace(proc.stderr_data);
        out.error = details.empty()
                        ? fmt::format("xacro exited with code {}.", proc.exit_code)
                        : fmt::format("xacro failed (exit code {}):\n{}", proc.exit_code, details);
        return out;
    }
    if (trimWhitespace(proc.stdout_data).empty()) {
        out.error = "xacro succeeded but produced empty URDF output.";
        return out;
    }

    out.ok = true;
    out.xml = std::move(proc.stdout_data);
    return out;
}

}  // namespace urdf
