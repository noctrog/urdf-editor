#pragma once

#include <robot.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace editor {

constexpr size_t kMaxRecentFiles = 10;

// Snaps a scalar value to the nearest multiple of step, avoiding negative zero.
inline float snapValue(float value, float step) {
    if (step <= 0.0F) return value;
    const float snapped = std::round(value / step) * step;
    return (snapped == 0.0F) ? 0.0F : snapped;
}

// Snaps translation (xyz) and Euler angles (rpy) to the given increments.
inline urdf::Origin snapOrigin(const urdf::Origin& origin, float pos_step, float rot_step_rad) {
    urdf::Origin out = origin;
    out.xyz.x = snapValue(origin.xyz.x, pos_step);
    out.xyz.y = snapValue(origin.xyz.y, pos_step);
    out.xyz.z = snapValue(origin.xyz.z, pos_step);
    out.rpy.x = snapValue(origin.rpy.x, rot_step_rad);
    out.rpy.y = snapValue(origin.rpy.y, rot_step_rad);
    out.rpy.z = snapValue(origin.rpy.z, rot_step_rad);
    return out;
}

// Converts an angle in radians to the active display unit (degrees or radians).
inline float radiansToDisplayAngle(float rad, bool degrees) {
    return degrees ? rad * RAD2DEG : rad;
}

// Converts an angle in the active display unit (degrees or radians) back to radians.
inline float displayAngleToRadians(float display_val, bool degrees) {
    return degrees ? display_val * DEG2RAD : display_val;
}

// Converts Euler RPY angles (radians) to the active display unit.
inline Vector3 radiansToDisplayAngles(Vector3 rpy, bool degrees) {
    return degrees ? Vector3{rpy.x * RAD2DEG, rpy.y * RAD2DEG, rpy.z * RAD2DEG} : rpy;
}

// Converts Euler RPY angles from the active display unit back to radians.
inline Vector3 displayAnglesToRadians(Vector3 disp, bool degrees) {
    return degrees ? Vector3{disp.x * DEG2RAD, disp.y * DEG2RAD, disp.z * DEG2RAD} : disp;
}

// Returns the lowercased file extension of path (including leading dot, if any).
inline std::string lowercaseExtension(const std::string& path) {
    std::string ext = std::filesystem::path(path).extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return ext;
}

// Returns true if path has a .xacro extension (case-insensitive, including .urdf.xacro).
inline bool isXacroPath(const std::string& path) { return lowercaseExtension(path) == ".xacro"; }

// Returns true if path has a .urdf, .xml, or .xacro extension (case-insensitive).
inline bool hasUrdfExtension(const std::string& path) {
    const std::string ext = lowercaseExtension(path);
    return ext == ".urdf" || ext == ".xml" || ext == ".xacro";
}

// Returns the platform-appropriate file path for persisting the recent-files list.
inline std::filesystem::path defaultRecentFilesPath() {
#ifdef _WIN32
    auto getWinEnv = [](const char* name) -> std::string {
        char* buf = nullptr;
        size_t len = 0;
        if (_dupenv_s(&buf, &len, name) == 0 && buf != nullptr) {
            std::string val(buf);
            std::free(buf);
            return val;
        }
        return {};
    };
    if (const std::string appdata = getWinEnv("APPDATA"); !appdata.empty()) {
        return std::filesystem::path(appdata) / "urdf-editor" / "recent.txt";
    }
    if (const std::string profile = getWinEnv("USERPROFILE"); !profile.empty()) {
        return std::filesystem::path(profile) / "AppData" / "Roaming" / "urdf-editor" /
               "recent.txt";
    }
#else
    if (const char* xdg = std::getenv("XDG_CONFIG_HOME"); xdg && *xdg) {
        return std::filesystem::path(xdg) / "urdf-editor" / "recent.txt";
    }
    if (const char* home = std::getenv("HOME"); home && *home) {
        return std::filesystem::path(home) / ".config" / "urdf-editor" / "recent.txt";
    }
#endif
    return {};
}

// Normalizes a file path for deduplication in the recent-files list.
// Rejects paths containing CR/LF so the newline-delimited storage file stays well-formed.
inline std::string normalizeRecentPath(const std::string& path) {
    if (path.empty() || path.find('\n') != std::string::npos ||
        path.find('\r') != std::string::npos) {
        return {};
    }
    std::error_code ec;
    const std::filesystem::path canonical = std::filesystem::weakly_canonical(path, ec);
    if (!ec && !canonical.empty()) {
        return canonical.string();
    }
    ec.clear();
    const std::filesystem::path abs = std::filesystem::absolute(path, ec);
    return ec ? path : abs.lexically_normal().string();
}

// Inserts path at the front of list, deduplicating and capping at max_entries.
inline void addRecentFile(std::vector<std::string>& list, const std::string& path,
                          size_t max_entries = kMaxRecentFiles) {
    const std::string normalized = normalizeRecentPath(path);
    if (normalized.empty() || max_entries == 0) return;

    list.erase(std::remove(list.begin(), list.end(), normalized), list.end());
    list.insert(list.begin(), normalized);
    if (list.size() > max_entries) {
        list.resize(max_entries);
    }
}

// Loads a newline-delimited list of recent files from disk, normalizing and deduplicating entries.
inline std::vector<std::string> loadRecentFiles(const std::filesystem::path& storage_path,
                                                size_t max_entries = kMaxRecentFiles) {
    std::vector<std::string> list;
    if (storage_path.empty() || max_entries == 0) return list;

    std::ifstream in(storage_path);
    if (!in.is_open()) return list;

    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        const std::string normalized = normalizeRecentPath(line);
        if (normalized.empty()) continue;
        if (std::find(list.begin(), list.end(), normalized) == list.end()) {
            list.push_back(normalized);
            if (list.size() >= max_entries) break;
        }
    }
    return list;
}

// Saves a recent-files list to disk, creating parent directories if needed.
inline bool saveRecentFiles(const std::filesystem::path& storage_path,
                            const std::vector<std::string>& list) {
    if (storage_path.empty()) return false;

    std::error_code ec;
    const std::filesystem::path parent = storage_path.parent_path();
    if (!parent.empty()) {
        std::filesystem::create_directories(parent, ec);
        if (ec) return false;
    }

    std::ofstream out(storage_path, std::ios::trunc);
    if (!out.is_open()) return false;
    for (const auto& entry : list) {
        if (entry.empty() || entry.find('\n') != std::string::npos ||
            entry.find('\r') != std::string::npos) {
            continue;
        }
        out << entry << '\n';
    }
    return out.good();
}

}  // namespace editor
