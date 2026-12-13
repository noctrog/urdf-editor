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
#include <utility>
#include <vector>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>

#include <thread>
#else
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace urdf {

namespace {

constexpr int kXacroTimeoutMs = 15000;
constexpr size_t kMaxOutputBytes = 64U * 1024U * 1024U;

struct ProcessResult {
    bool not_found = false;
    bool timed_out = false;
    bool spawn_error = false;
    int exit_code = -1;
    std::string stdout_data;
    std::string stderr_data;
    std::string spawn_error_msg;
};

std::string trimWhitespace(std::string s) {
    auto isSpace = [](unsigned char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n'; };
    while (!s.empty() && isSpace(static_cast<unsigned char>(s.front()))) s.erase(s.begin());
    while (!s.empty() && isSpace(static_cast<unsigned char>(s.back()))) s.pop_back();
    return s;
}

void collectXacroArgs(const pugi::xml_node& node, std::set<std::string>& seen,
                      std::vector<XacroArg>& out) {
    for (pugi::xml_node child = node.first_child(); child; child = child.next_sibling()) {
        if (child.type() != pugi::node_element) continue;
        if (std::strcmp(child.name(), "xacro:arg") == 0) {
            const std::string name = child.attribute("name").as_string();
            if (!name.empty() && seen.insert(name).second) {
                out.push_back(XacroArg{name, child.attribute("default").as_string()});
            }
        }
        collectXacroArgs(child, seen, out);
    }
}

#ifdef _WIN32

std::wstring utf8ToWide(const std::string& s) {
    if (s.empty()) return {};
    const int needed =
        MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), nullptr, 0);
    if (needed <= 0) return {};
    std::wstring out(static_cast<size_t>(needed), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), out.data(), needed);
    return out;
}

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

    HANDLE stdout_r = nullptr;
    HANDLE stdout_w = nullptr;
    HANDLE stderr_r = nullptr;
    HANDLE stderr_w = nullptr;
    if (!CreatePipe(&stdout_r, &stdout_w, &sa, 0) || !CreatePipe(&stderr_r, &stderr_w, &sa, 0)) {
        if (stdout_r) CloseHandle(stdout_r);
        if (stdout_w) CloseHandle(stdout_w);
        if (stderr_r) CloseHandle(stderr_r);
        if (stderr_w) CloseHandle(stderr_w);
        res.spawn_error = true;
        res.spawn_error_msg = "Failed to create subprocess pipes.";
        return res;
    }
    SetHandleInformation(stdout_r, HANDLE_FLAG_INHERIT, 0);
    SetHandleInformation(stderr_r, HANDLE_FLAG_INHERIT, 0);

    std::wstring cmdline;
    for (size_t i = 0; i < argv.size(); ++i) {
        if (i > 0) cmdline.push_back(L' ');
        cmdline += quoteWinArg(utf8ToWide(argv[i]));
    }

    STARTUPINFOW si{};
    si.cb = sizeof(si);
    si.dwFlags = STARTF_USESTDHANDLES;
    si.hStdOutput = stdout_w;
    si.hStdError = stderr_w;
    si.hStdInput = GetStdHandle(STD_INPUT_HANDLE);

    PROCESS_INFORMATION pi{};
    const BOOL created = CreateProcessW(nullptr, cmdline.data(), nullptr, nullptr, TRUE,
                                        CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi);
    CloseHandle(stdout_w);
    CloseHandle(stderr_w);

    if (!created) {
        const DWORD err = GetLastError();
        CloseHandle(stdout_r);
        CloseHandle(stderr_r);
        if (err == ERROR_FILE_NOT_FOUND || err == ERROR_PATH_NOT_FOUND) {
            res.not_found = true;
        } else {
            res.spawn_error = true;
            res.spawn_error_msg = fmt::format("Failed to launch '{}' (Win32 error {}).", argv[0],
                                              static_cast<unsigned long>(err));
        }
        return res;
    }

    std::thread out_thread(readWinPipe, stdout_r, std::ref(res.stdout_data));
    std::thread err_thread(readWinPipe, stderr_r, std::ref(res.stderr_data));

    const DWORD wait_rc = WaitForSingleObject(pi.hProcess, static_cast<DWORD>(kXacroTimeoutMs));
    if (wait_rc == WAIT_TIMEOUT) {
        TerminateProcess(pi.hProcess, 1);
        WaitForSingleObject(pi.hProcess, 2000);
        res.timed_out = true;
    } else {
        DWORD code = 1;
        if (GetExitCodeProcess(pi.hProcess, &code)) {
            res.exit_code = static_cast<int>(code);
        }
    }

    out_thread.join();
    err_thread.join();
    CloseHandle(stdout_r);
    CloseHandle(stderr_r);
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);
    return res;
}

#else

void closeFd(int& fd) {
    if (fd >= 0) {
        close(fd);
        fd = -1;
    }
}

ProcessResult runProcess(const std::vector<std::string>& argv) {
    ProcessResult res;
    if (argv.empty()) {
        res.spawn_error = true;
        res.spawn_error_msg = "Empty command.";
        return res;
    }

    int stdout_pipe[2] = {-1, -1};
    int stderr_pipe[2] = {-1, -1};
    int exec_err_pipe[2] = {-1, -1};
    if (pipe(stdout_pipe) != 0 || pipe(stderr_pipe) != 0 || pipe(exec_err_pipe) != 0) {
        closeFd(stdout_pipe[0]);
        closeFd(stdout_pipe[1]);
        closeFd(stderr_pipe[0]);
        closeFd(stderr_pipe[1]);
        closeFd(exec_err_pipe[0]);
        closeFd(exec_err_pipe[1]);
        res.spawn_error = true;
        res.spawn_error_msg = fmt::format("Failed to create pipes: {}", std::strerror(errno));
        return res;
    }
    fcntl(exec_err_pipe[1], F_SETFD, FD_CLOEXEC);

    std::vector<char*> c_argv;
    c_argv.reserve(argv.size() + 1);
    for (const auto& arg : argv) {
        c_argv.push_back(const_cast<char*>(arg.c_str()));
    }
    c_argv.push_back(nullptr);

    const pid_t pid = fork();
    if (pid < 0) {
        const int err = errno;
        closeFd(stdout_pipe[0]);
        closeFd(stdout_pipe[1]);
        closeFd(stderr_pipe[0]);
        closeFd(stderr_pipe[1]);
        closeFd(exec_err_pipe[0]);
        closeFd(exec_err_pipe[1]);
        res.spawn_error = true;
        res.spawn_error_msg = fmt::format("Failed to fork process: {}", std::strerror(err));
        return res;
    }

    if (pid == 0) {
        close(stdout_pipe[0]);
        close(stderr_pipe[0]);
        close(exec_err_pipe[0]);
        dup2(stdout_pipe[1], STDOUT_FILENO);
        dup2(stderr_pipe[1], STDERR_FILENO);
        close(stdout_pipe[1]);
        close(stderr_pipe[1]);

        execvp(c_argv[0], c_argv.data());
        const int exec_errno = errno;
        const ssize_t ignored = write(exec_err_pipe[1], &exec_errno, sizeof(exec_errno));
        (void)ignored;
        _exit(127);
    }

    closeFd(stdout_pipe[1]);
    closeFd(stderr_pipe[1]);
    closeFd(exec_err_pipe[1]);

    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(kXacroTimeoutMs);
    std::array<char, 4096> buf{};

    while (stdout_pipe[0] >= 0 || stderr_pipe[0] >= 0) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            res.timed_out = true;
            kill(pid, SIGKILL);
            break;
        }
        const int remaining_ms = static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());

        std::array<pollfd, 2> fds{};
        nfds_t nfds = 0;
        int out_idx = -1;
        int err_idx = -1;
        if (stdout_pipe[0] >= 0) {
            out_idx = static_cast<int>(nfds);
            fds[nfds++] = {stdout_pipe[0], POLLIN, 0};
        }
        if (stderr_pipe[0] >= 0) {
            err_idx = static_cast<int>(nfds);
            fds[nfds++] = {stderr_pipe[0], POLLIN, 0};
        }

        const int ready = poll(fds.data(), nfds, std::max(1, remaining_ms));
        if (ready < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (ready == 0) {
            res.timed_out = true;
            kill(pid, SIGKILL);
            break;
        }

        auto drain = [&](int idx, int& fd, std::string& dst) {
            if (idx < 0) return;
            const short revents = fds[static_cast<size_t>(idx)].revents;
            if ((revents & (POLLIN | POLLHUP | POLLERR)) == 0) return;
            const ssize_t n = read(fd, buf.data(), buf.size());
            if (n > 0) {
                if (dst.size() < kMaxOutputBytes) {
                    const size_t take =
                        std::min(static_cast<size_t>(n), kMaxOutputBytes - dst.size());
                    dst.append(buf.data(), take);
                }
            } else if (n == 0 || (n < 0 && errno != EINTR)) {
                closeFd(fd);
            }
        };

        drain(out_idx, stdout_pipe[0], res.stdout_data);
        drain(err_idx, stderr_pipe[0], res.stderr_data);
    }

    closeFd(stdout_pipe[0]);
    closeFd(stderr_pipe[0]);

    int exec_errno = 0;
    const ssize_t err_bytes = read(exec_err_pipe[0], &exec_errno, sizeof(exec_errno));
    closeFd(exec_err_pipe[0]);

    int status = 0;
    while (waitpid(pid, &status, 0) < 0 && errno == EINTR) {
    }

    if (err_bytes == static_cast<ssize_t>(sizeof(exec_errno)) && exec_errno != 0) {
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

bool isMissingPythonModule(const ProcessResult& proc) {
    return proc.stderr_data.find("No module named") != std::string::npos;
}

}  // namespace

std::vector<XacroArg> parseXacroArgs(const std::string& xacro_path) {
    std::vector<XacroArg> args;
    pugi::xml_document doc;
    if (!doc.load_file(xacro_path.c_str())) return args;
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
    if (xacro_path.empty() || !std::filesystem::is_regular_file(xacro_path, ec)) {
        out.error = fmt::format("Xacro file not found: '{}'", xacro_path);
        return out;
    }

    auto makeArgv = [&](std::vector<std::string> prefix) {
        prefix.push_back(xacro_path);
        for (const auto& [k, v] : args) {
            if (!k.empty()) {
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
            if (fb_proc.not_found || isMissingPythonModule(fb_proc)) {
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
