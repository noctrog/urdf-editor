#pragma once

#include <robot.h>

#include <algorithm>
#include <cctype>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <locale>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace editor {

// Default maximum number of entries retained in the recent-files list.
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

// Returns true if s is valid UTF-8 containing only XML 1.0 Char codepoints
// (U+0009, U+000A, U+000D, U+0020..U+D7FF, U+E000..U+FFFD, U+10000..U+10FFFF).
inline bool isValidXmlString(const std::string& s) {
    size_t i = 0;
    const size_t n = s.size();
    while (i < n) {
        const unsigned char b0 = static_cast<unsigned char>(s[i]);
        uint32_t cp = 0;
        if (b0 < 0x80) {
            cp = b0;
            ++i;
        } else if ((b0 & 0xE0) == 0xC0) {
            if (i + 1 >= n) return false;
            const unsigned char b1 = static_cast<unsigned char>(s[i + 1]);
            if ((b1 & 0xC0) != 0x80) return false;
            cp = ((static_cast<uint32_t>(b0 & 0x1F) << 6) | static_cast<uint32_t>(b1 & 0x3F));
            if (cp < 0x80) return false;  // Overlong encoding.
            i += 2;
        } else if ((b0 & 0xF0) == 0xE0) {
            if (i + 2 >= n) return false;
            const unsigned char b1 = static_cast<unsigned char>(s[i + 1]);
            const unsigned char b2 = static_cast<unsigned char>(s[i + 2]);
            if ((b1 & 0xC0) != 0x80 || (b2 & 0xC0) != 0x80) return false;
            cp = ((static_cast<uint32_t>(b0 & 0x0F) << 12) |
                  (static_cast<uint32_t>(b1 & 0x3F) << 6) | static_cast<uint32_t>(b2 & 0x3F));
            if (cp < 0x800) return false;  // Overlong encoding.
            i += 3;
        } else if ((b0 & 0xF8) == 0xF0) {
            if (i + 3 >= n) return false;
            const unsigned char b1 = static_cast<unsigned char>(s[i + 1]);
            const unsigned char b2 = static_cast<unsigned char>(s[i + 2]);
            const unsigned char b3 = static_cast<unsigned char>(s[i + 3]);
            if ((b1 & 0xC0) != 0x80 || (b2 & 0xC0) != 0x80 || (b3 & 0xC0) != 0x80) return false;
            cp = ((static_cast<uint32_t>(b0 & 0x07) << 18) |
                  (static_cast<uint32_t>(b1 & 0x3F) << 12) |
                  (static_cast<uint32_t>(b2 & 0x3F) << 6) | static_cast<uint32_t>(b3 & 0x3F));
            if (cp < 0x10000 || cp > 0x10FFFF) return false;
            i += 4;
        } else {
            return false;
        }
        const bool xml_ok =
            (cp == 0x09 || cp == 0x0A || cp == 0x0D || (cp >= 0x20 && cp <= 0xD7FF) ||
             (cp >= 0xE000 && cp <= 0xFFFD) || (cp >= 0x10000 && cp <= 0x10FFFF));
        if (!xml_ok) return false;
    }
    return true;
}

// Maximum UTF-8 byte length permitted for persisted URDF identifiers.
inline constexpr size_t kMaxPersistedNameBytes = 272;

// Validates a persisted URDF identifier (empty check, byte cap, and XML 1.0 character validity).
//
// Args:
//   value: Identifier string to validate.
//   label: Human-readable field label used in error messages (e.g. "Link name").
//   allow_empty: Whether an empty string is considered valid.
//   max_bytes: Maximum permitted UTF-8 byte length.
//
// Returns:
//   Error message string on failure, or std::nullopt when valid.
inline std::optional<std::string> validatePersistedNameError(
    const std::string& value, const char* label, bool allow_empty = false,
    size_t max_bytes = kMaxPersistedNameBytes) {
    if (!allow_empty && value.empty()) {
        return std::string(label) + " cannot be empty.";
    }
    if (value.size() > max_bytes) {
        return std::string(label) + " exceeds maximum length of " + std::to_string(max_bytes) +
               " bytes.";
    }
    if (!isValidXmlString(value)) {
        return std::string(label) + " contains invalid XML characters.";
    }
    return std::nullopt;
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

// Returns true if target is a link or joint currently attached to robot's tree.
inline bool robotContainsNode(const urdf::Robot& robot, const urdf::TreeNodePtr& target) {
    if (!target) return false;
    const urdf::LinkNodePtr root = robot.getRoot();
    if (!root) return false;
    const urdf::TreeNode* target_ptr = target.get();
    std::vector<const urdf::LinkNode*> stack{root.get()};
    while (!stack.empty()) {
        const urdf::LinkNode* link = stack.back();
        stack.pop_back();
        if (link == target_ptr) return true;
        for (const auto& joint : link->children) {
            if (!joint) continue;
            if (joint.get() == target_ptr) return true;
            if (joint->child) stack.push_back(joint->child.get());
        }
    }
    return false;
}

// Returns true if ref currently addresses an existing slot on node (when node is a LinkNode).
inline bool isOriginRefValidForNode(const urdf::TreeNodePtr& node, const urdf::OriginRef& ref) {
    if (!ref.isValid()) return false;
    const auto link = std::dynamic_pointer_cast<urdf::LinkNode>(node);
    if (!link) return false;
    return ref.resolve(link) != nullptr || ref.resolveOptional(link) != nullptr;
}

// Captures the current joint positions (q) for all articulated non-mimic joints by name.
inline std::map<std::string, float> captureJointPositions(const urdf::Robot& robot) {
    std::map<std::string, float> positions;
    robot.forEveryJoint([&](const urdf::JointNodePtr& j) {
        if (j->joint.isArticulated() && !j->joint.isMimic()) {
            positions[j->joint.name] = j->q;
        }
    });
    return positions;
}

// Applies saved joint positions by name to articulated non-mimic joints and recomputes forward
// kinematics when at least one joint matched.
//
// Args:
//   robot: Robot whose joint positions will be updated.
//   positions: Map from joint name to target value in radians (revolute/continuous) or meters.
//   clamp_to_limits: Whether to clamp revolute/prismatic values to valid [lower, upper] bounds.
//
// Returns:
//   Number of joints whose position was updated.
inline size_t applyJointPositions(urdf::Robot& robot, const std::map<std::string, float>& positions,
                                  bool clamp_to_limits = true) {
    size_t applied = 0;
    robot.forEveryJoint([&](const urdf::JointNodePtr& j) {
        if (!j->joint.isArticulated() || j->joint.isMimic()) return;
        auto it = positions.find(j->joint.name);
        if (it == positions.end() || !std::isfinite(it->second)) return;
        float val = it->second;
        if (clamp_to_limits &&
            (j->joint.type == urdf::Joint::kRevolute || j->joint.type == urdf::Joint::kPrismatic)) {
            if (const auto& lim = j->joint.limit; lim && lim->upper >= lim->lower) {
                val = std::clamp(val, lim->lower, lim->upper);
            }
        }
        j->q = val;
        ++applied;
    });
    if (applied > 0) {
        robot.forwardKinematics();
    }
    return applied;
}

// Queries a file's last-write timestamp without throwing; returns std::nullopt on error.
inline std::optional<std::filesystem::file_time_type> queryFileMtime(const std::string& path) {
    if (path.empty()) return std::nullopt;
    std::error_code ec;
    const auto mtime = std::filesystem::last_write_time(std::filesystem::path(path), ec);
    if (ec) return std::nullopt;
    return mtime;
}

// Trims leading and trailing ASCII whitespace from s.
inline std::string trimWhitespace(std::string s) {
    const auto is_space = [](unsigned char c) { return std::isspace(c) != 0; };
    s.erase(s.begin(), std::find_if(s.begin(), s.end(), [&](char c) {
                return !is_space(static_cast<unsigned char>(c));
            }));
    s.erase(std::find_if(s.rbegin(), s.rend(),
                         [&](char c) { return !is_space(static_cast<unsigned char>(c)); })
                .base(),
            s.end());
    return s;
}

// Motion bounds for an articulated joint in internal units (radians or meters).
struct JointRange {
    // Lower motion bound in radians (revolute/continuous) or meters (prismatic).
    float min = 0.0F;
    // Upper motion bound in radians (revolute/continuous) or meters (prismatic).
    float max = 0.0F;
    // True when explicit joint limits lock the joint to a single value (min == max).
    bool locked = false;
};

// Returns the physical motion bounds for a joint in internal units (radians or meters).
// Respects locked limits (lower == upper) so sliders, sweeps, and randomization share one
// consistent source of truth.
inline JointRange jointMotionRange(const urdf::Joint& joint, float default_prismatic_range = 1.0F) {
    float min_val = (joint.type == urdf::Joint::kPrismatic) ? -default_prismatic_range : -PI;
    float max_val = (joint.type == urdf::Joint::kPrismatic) ? default_prismatic_range : PI;
    bool locked = false;
    if (joint.limit && joint.type != urdf::Joint::kContinuous) {
        const float lo = joint.limit->lower;
        const float hi = joint.limit->upper;
        constexpr float kMaxBound = (FLT_MAX * 0.5F) / RAD2DEG;
        if (std::isfinite(lo) && std::isfinite(hi) && hi >= lo && lo >= -kMaxBound &&
            hi <= kMaxBound && std::isfinite(hi - lo)) {
            min_val = lo;
            max_val = hi;
            locked = (hi == lo);
        }
    }
    return {min_val, max_val, locked};
}

// Evaluates a smooth sinusoidal sweep position between min_val and max_val at phase_rad.
inline float evaluateJointSweepPosition(float min_val, float max_val, float phase_rad) {
    if (!(max_val > min_val)) return min_val;
    const float mid = 0.5F * min_val + 0.5F * max_val;
    const float half = 0.5F * max_val - 0.5F * min_val;
    return mid + half * std::sin(phase_rad);
}

// Serializes a map of joint positions to a simple "joint_name: value" YAML snippet.
inline std::string formatJointPositionsYaml(const std::map<std::string, float>& positions) {
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss.precision(9);
    for (const auto& [name, val] : positions) {
        const bool needs_quote =
            name.empty() || std::isspace(static_cast<unsigned char>(name.front())) != 0 ||
            std::isspace(static_cast<unsigned char>(name.back())) != 0 || name.front() == '-' ||
            name.find_first_of(":#\"'\\") != std::string::npos;
        if (needs_quote) {
            oss << '"';
            for (char c : name) {
                if (c == '"' || c == '\\') oss << '\\';
                oss << c;
            }
            oss << '"';
        } else {
            oss << name;
        }
        oss << ": " << (val == 0.0F ? 0.0F : val) << '\n';
    }
    return oss.str();
}

// Parses "joint_name: value" YAML lines using locale-independent numeric parsing
// (ignoring comments, blank lines, and invalid numbers).
inline std::map<std::string, float> parseJointPositionsYaml(const std::string& text) {
    std::string input = text;
    if (input.size() >= 3 && static_cast<unsigned char>(input[0]) == 0xEF &&
        static_cast<unsigned char>(input[1]) == 0xBB &&
        static_cast<unsigned char>(input[2]) == 0xBF) {
        input.erase(0, 3);
    }

    auto stripCommentOutsideQuotes = [](const std::string& raw) -> std::string {
        char quote = '\0';
        bool escaped = false;
        for (size_t i = 0; i < raw.size(); ++i) {
            const char c = raw[i];
            if (escaped) {
                escaped = false;
                continue;
            }
            if (quote == '"' && c == '\\') {
                escaped = true;
                continue;
            }
            if (quote != '\0') {
                if (c == quote) quote = '\0';
                continue;
            }
            if (c == '"' || c == '\'') {
                quote = c;
            } else if (c == '#') {
                return raw.substr(0, i);
            }
        }
        return raw;
    };

    auto unquoteKey = [](std::string key) -> std::string {
        if (key.size() >= 2 && key.front() == '"' && key.back() == '"') {
            std::string unescaped;
            unescaped.reserve(key.size() - 2);
            for (size_t i = 1; i + 1 < key.size(); ++i) {
                if (key[i] == '\\' && i + 2 < key.size()) {
                    ++i;
                }
                unescaped.push_back(key[i]);
            }
            return unescaped;
        }
        if (key.size() >= 2 && key.front() == '\'' && key.back() == '\'') {
            return key.substr(1, key.size() - 2);
        }
        return key;
    };

    std::map<std::string, float> out;
    std::istringstream iss(input);
    std::string line;
    while (std::getline(iss, line)) {
        line = trimWhitespace(stripCommentOutsideQuotes(line));
        if (line.empty()) continue;
        if (line.size() >= 2 && line[0] == '-' &&
            std::isspace(static_cast<unsigned char>(line[1]))) {
            line = trimWhitespace(line.substr(2));
        }

        // Use rfind so namespaced or quoted joint names containing ':' still split cleanly.
        const size_t colon = line.rfind(':');
        if (colon == std::string::npos) continue;
        const std::string key = unquoteKey(trimWhitespace(line.substr(0, colon)));
        const std::string val_str = trimWhitespace(line.substr(colon + 1));
        if (key.empty() || val_str.empty()) continue;

        std::istringstream num_in(val_str);
        num_in.imbue(std::locale::classic());
        float val = 0.0F;
        char trailing = '\0';
        if ((num_in >> val) && !(num_in >> trailing) && std::isfinite(val)) {
            out[key] = val;
        }
    }
    return out;
}

// Strips a leading UTF-8 byte-order mark (EF BB BF) in place if present.
inline void stripUtf8Bom(std::string& text) {
    if (text.size() >= 3 && static_cast<unsigned char>(text[0]) == 0xEF &&
        static_cast<unsigned char>(text[1]) == 0xBB &&
        static_cast<unsigned char>(text[2]) == 0xBF) {
        text.erase(0, 3);
    }
}

// Validates that text contains well-formed UTF-8 without embedded NUL bytes.
//
// Args:
//   text: Input byte sequence to validate.
//   bad_offset: Receives the zero-based byte index of the first invalid byte on failure.
//
// Returns:
//   True when every byte belongs to a valid non-NUL UTF-8 code point; false otherwise.
inline bool isValidUtf8WithoutNul(const std::string& text, size_t& bad_offset) {
    const size_t n = text.size();
    size_t i = 0;
    while (i < n) {
        const unsigned char b0 = static_cast<unsigned char>(text[i]);
        if (b0 == 0x00) {
            bad_offset = i;
            return false;
        }
        if (b0 <= 0x7F) {
            ++i;
            continue;
        }
        size_t len = 0;
        uint32_t cp = 0;
        uint32_t min_cp = 0;
        if (b0 >= 0xC2 && b0 <= 0xDF) {
            len = 2;
            cp = b0 & 0x1FU;
            min_cp = 0x80U;
        } else if (b0 >= 0xE0 && b0 <= 0xEF) {
            len = 3;
            cp = b0 & 0x0FU;
            min_cp = 0x800U;
        } else if (b0 >= 0xF0 && b0 <= 0xF4) {
            len = 4;
            cp = b0 & 0x07U;
            min_cp = 0x10000U;
        } else {
            bad_offset = i;
            return false;
        }
        if (i + len > n) {
            bad_offset = i;
            return false;
        }
        for (size_t k = 1; k < len; ++k) {
            const unsigned char bk = static_cast<unsigned char>(text[i + k]);
            if ((bk & 0xC0U) != 0x80U) {
                bad_offset = i + k;
                return false;
            }
            cp = (cp << 6) | (bk & 0x3FU);
        }
        if (cp < min_cp || cp > 0x10FFFFU || (cp >= 0xD800U && cp <= 0xDFFFU)) {
            bad_offset = i;
            return false;
        }
        i += len;
    }
    return true;
}

// Strictly parses flat "joint_name: value" YAML lines using locale-independent numeric parsing.
// Rejects invalid UTF-8, embedded NUL bytes, malformed quotes/escapes, trailing tokens (e.g.
// "1.6rad" or "1.6#rad"), non-finite/overflow values, and duplicate keys.
//
// Args:
//   text: Raw flat YAML text.
//   out: Cleared before parsing; populated on success and cleared again on any failure.
//   error_out: Populated with a diagnostic message (with line number for line-level errors).
//
// Returns:
//   True when at least one valid entry was parsed without errors; false otherwise.
inline bool parseJointPositionsYamlStrict(const std::string& text,
                                          std::map<std::string, float>& out,
                                          std::string& error_out) {
    out.clear();
    size_t bad_off = 0;
    if (!isValidUtf8WithoutNul(text, bad_off)) {
        error_out = "contains invalid UTF-8 or NUL byte at offset " + std::to_string(bad_off) + ".";
        return false;
    }

    std::string input = text;
    stripUtf8Bom(input);

    auto failLine = [&](size_t line_no, const std::string& msg) -> bool {
        out.clear();
        error_out = "line " + std::to_string(line_no) + ": " + msg;
        return false;
    };

    // Reject vertical-tab and form-feed control characters in strict YAML lines.
    auto trimYamlHorizontalWs = [](const std::string& s) -> std::string {
        size_t b = 0;
        while (b < s.size() && (s[b] == ' ' || s[b] == '\t')) ++b;
        size_t e = s.size();
        while (e > b && (s[e - 1] == ' ' || s[e - 1] == '\t')) --e;
        return s.substr(b, e - b);
    };

    // Strips a YAML comment ('#' at start of line or preceded by horizontal whitespace outside
    // quotes).
    auto stripCommentOutsideQuotes = [](const std::string& raw) -> std::string {
        char quote = '\0';
        bool escaped = false;
        for (size_t i = 0; i < raw.size(); ++i) {
            const char c = raw[i];
            if (escaped) {
                escaped = false;
                continue;
            }
            if (quote == '"' && c == '\\') {
                escaped = true;
                continue;
            }
            if (quote == '\'' && c == '\'' && i + 1 < raw.size() && raw[i + 1] == '\'') {
                ++i;
                continue;
            }
            if (quote != '\0') {
                if (c == quote) quote = '\0';
                continue;
            }
            if (c == '"' || c == '\'') {
                quote = c;
            } else if (c == '#' && (i == 0 || raw[i - 1] == ' ' || raw[i - 1] == '\t')) {
                return raw.substr(0, i);
            }
        }
        return raw;
    };

    std::map<std::string, size_t> seen_line;
    std::istringstream iss(input);
    std::string raw_line;
    size_t line_no = 0;
    while (std::getline(iss, raw_line)) {
        ++line_no;
        if (!raw_line.empty() && raw_line.back() == '\r') {
            raw_line.pop_back();
        }
        for (unsigned char ch : raw_line) {
            if (ch < 0x20 && ch != '\t') {
                return failLine(line_no, "contains forbidden control character.");
            }
        }
        std::string line = trimYamlHorizontalWs(stripCommentOutsideQuotes(raw_line));
        if (line.empty()) continue;
        if (line.size() >= 2 && line[0] == '-' && (line[1] == ' ' || line[1] == '\t')) {
            line = trimYamlHorizontalWs(line.substr(2));
        }

        std::string key;
        std::string val_str;
        if (!line.empty() && (line.front() == '"' || line.front() == '\'')) {
            const char q = line.front();
            size_t pos = 1;
            bool closed = false;
            while (pos < line.size()) {
                const char c = line[pos];
                if (q == '"') {
                    if (c == '\\') {
                        if (pos + 1 >= line.size()) {
                            return failLine(line_no, "unterminated escape in double-quoted key.");
                        }
                        const char esc = line[++pos];
                        switch (esc) {
                            case '"':
                                key.push_back('"');
                                break;
                            case '\\':
                                key.push_back('\\');
                                break;
                            case '/':
                                key.push_back('/');
                                break;
                            case 't':
                                key.push_back('\t');
                                break;
                            case 'n':
                                key.push_back('\n');
                                break;
                            case 'r':
                                key.push_back('\r');
                                break;
                            case 'b':
                                key.push_back('\b');
                                break;
                            case 'f':
                                key.push_back('\f');
                                break;
                            default: {
                                const unsigned char ub = static_cast<unsigned char>(esc);
                                if (ub >= 0x20 && ub <= 0x7E) {
                                    return failLine(line_no, std::string("unsupported escape '\\") +
                                                                 esc + "' in quoted joint name.");
                                }
                                return failLine(
                                    line_no,
                                    "unsupported non-ASCII or control escape in quoted joint "
                                    "name.");
                            }
                        }
                        ++pos;
                        continue;
                    }
                    if (c == '"') {
                        closed = true;
                        ++pos;
                        break;
                    }
                    key.push_back(c);
                    ++pos;
                } else {
                    if (c == '\'') {
                        if (pos + 1 < line.size() && line[pos + 1] == '\'') {
                            key.push_back('\'');
                            pos += 2;
                            continue;
                        }
                        closed = true;
                        ++pos;
                        break;
                    }
                    key.push_back(c);
                    ++pos;
                }
            }
            if (!closed) {
                return failLine(line_no, "unterminated quoted joint name.");
            }
            while (pos < line.size() && (line[pos] == ' ' || line[pos] == '\t')) {
                ++pos;
            }
            if (pos >= line.size() || line[pos] != ':') {
                return failLine(line_no, "expected ':' after quoted joint name.");
            }
            val_str = trimYamlHorizontalWs(line.substr(pos + 1));
        } else {
            const size_t colon = line.find(':');
            if (colon == std::string::npos) {
                return failLine(line_no, "expected 'joint_name: value' (got '" + line + "').");
            }
            key = trimYamlHorizontalWs(line.substr(0, colon));
            val_str = trimYamlHorizontalWs(line.substr(colon + 1));
            if (key.find('"') != std::string::npos || key.find('\'') != std::string::npos) {
                return failLine(line_no,
                                "unexpected quote inside unquoted joint name '" + key + "'.");
            }
        }

        if (key.empty()) {
            return failLine(line_no, "empty joint name.");
        }
        if (val_str.empty()) {
            return failLine(line_no, "missing numeric value for joint '" + key + "'.");
        }
        if (auto prev = seen_line.find(key); prev != seen_line.end()) {
            return failLine(line_no, "duplicate joint '" + key + "' (first defined on line " +
                                         std::to_string(prev->second) + ").");
        }

        std::istringstream num_in(val_str);
        num_in.imbue(std::locale::classic());
        double dval = 0.0;
        char trailing = '\0';
        if (!(num_in >> dval) || (num_in >> trailing) || !std::isfinite(dval) ||
            std::abs(dval) > static_cast<double>(std::numeric_limits<float>::max())) {
            return failLine(line_no, "invalid numeric value '" + val_str + "' for joint '" + key +
                                         "' (expected a finite number in radians/meters).");
        }
        seen_line[key] = line_no;
        out[key] = static_cast<float>(dval);
    }
    if (out.empty()) {
        error_out = "contains no 'joint: value' entries.";
        return false;
    }
    return true;
}

// Checks whether two path strings refer to the same file on disk (handling symlinks/hardlinks
// when both exist, and falling back to weakly_canonical / lexical normalization otherwise).
//
// Args:
//   a: First file path (empty or "-" never matches).
//   b: Second file path (empty or "-" never matches).
//
// Returns:
//   True if both paths resolve to the same filesystem entry.
inline bool pathsReferToSameFile(const std::string& a, const std::string& b) {
    if (a.empty() || b.empty() || a == "-" || b == "-") return false;
    std::error_code ec;
    const std::filesystem::path pa(a);
    const std::filesystem::path pb(b);
    if (std::filesystem::exists(pa, ec) && !ec && std::filesystem::exists(pb, ec) && !ec) {
        if (std::filesystem::equivalent(pa, pb, ec) && !ec) return true;
    }
    std::error_code ec1;
    std::error_code ec2;
    const std::filesystem::path ca = std::filesystem::weakly_canonical(pa, ec1);
    const std::filesystem::path cb = std::filesystem::weakly_canonical(pb, ec2);
    if (!ec1 && !ec2) return ca == cb;
    return pa.lexically_normal() == pb.lexically_normal();
}

}  // namespace editor
