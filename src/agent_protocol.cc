#include <agent_protocol.h>
#include <editor_utils.h>
#include <fmt/format.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace agent {

using json = nlohmann::json;

namespace {

// Maximum allowed JSON object/array nesting depth to guard against deeply nested payloads.
constexpr int kMaxJsonDepth = 32;

// Serializes JSON safely without throwing on non-UTF-8 bytes in error diagnostics.
std::string dumpSafeJson(const json& j, int indent) {
    return j.dump(indent, ' ', false, json::error_handler_t::replace);
}

// Rejects invalid UTF-8 / embedded NUL bytes and checks depth / duplicate keys while parsing JSON.
bool parseStrictJson(const std::string& input, json& out, std::string& error_out) {
    if (input.size() > kMaxRequestBytes) {
        error_out = fmt::format("Request exceeds maximum size ({} bytes).", kMaxRequestBytes);
        return false;
    }
    size_t bad_off = 0;
    if (!editor::isValidUtf8WithoutNul(input, bad_off)) {
        error_out =
            fmt::format("Request JSON contains invalid UTF-8 or NUL byte at offset {}.", bad_off);
        return false;
    }

    bool dup_key = false;
    std::string dup_key_name;
    bool nul_str = false;
    bool too_deep = false;
    std::vector<std::set<std::string>> key_stack;

    json::parser_callback_t cb = [&](int depth, json::parse_event_t event, json& parsed) -> bool {
        if (depth > kMaxJsonDepth) {
            too_deep = true;
            return false;
        }
        if (event == json::parse_event_t::object_start) {
            key_stack.emplace_back();
        } else if (event == json::parse_event_t::object_end) {
            if (!key_stack.empty()) key_stack.pop_back();
        } else if (event == json::parse_event_t::key) {
            if (!key_stack.empty() && parsed.is_string()) {
                const std::string k = parsed.get<std::string>();
                if (k.find('\0') != std::string::npos) {
                    nul_str = true;
                    return false;
                }
                if (!key_stack.back().insert(k).second) {
                    dup_key = true;
                    dup_key_name = k;
                    return false;
                }
            }
        } else if (event == json::parse_event_t::value && parsed.is_string()) {
            const std::string& s = parsed.get_ref<const std::string&>();
            if (s.find('\0') != std::string::npos) {
                nul_str = true;
                return false;
            }
        }
        return true;
    };

    auto checkFlags = [&]() -> bool {
        if (too_deep) {
            error_out = fmt::format("JSON nesting exceeds maximum depth ({}).", kMaxJsonDepth);
            return false;
        }
        if (nul_str) {
            error_out = "JSON string or key contains a NUL character.";
            return false;
        }
        if (dup_key) {
            error_out = fmt::format("Duplicate JSON key '{}'.", dup_key_name);
            return false;
        }
        return true;
    };

    try {
        out = json::parse(input, cb, /*allow_exceptions=*/true);
    } catch (const json::exception& e) {
        if (checkFlags()) {
            error_out = fmt::format("Invalid JSON: {}", e.what());
        }
        return false;
    }
    return checkFlags();
}

// Rejects unknown object keys so typos never fail silently.
std::optional<ops::OpError> rejectUnknownKeys(const json& obj, const std::set<std::string>& allowed,
                                              const std::string& prefix) {
    if (!obj.is_object()) {
        return ops::OpError{"invalid_argument", prefix, "Expected a JSON object."};
    }
    for (auto it = obj.begin(); it != obj.end(); ++it) {
        if (allowed.count(it.key()) == 0) {
            const std::string field = prefix.empty() ? it.key() : (prefix + "." + it.key());
            return ops::OpError{"invalid_argument", field,
                                fmt::format("Unknown field '{}'.", field)};
        }
    }
    return std::nullopt;
}

// Parses a finite JSON number within float range; rejects NaN, Inf, non-numbers, and overflow.
bool readStrictFloat(const json& val, float& out, const std::string& field, ops::OpError& err) {
    if (!val.is_number()) {
        err = {"invalid_argument", field, "Expected a finite number."};
        return false;
    }
    const double d = val.get<double>();
    if (!std::isfinite(d) || std::abs(d) > static_cast<double>(std::numeric_limits<float>::max())) {
        err = {"invalid_argument", field, "Number is out of finite float range."};
        return false;
    }
    out = static_cast<float>(d);
    return true;
}

// Parses a non-negative integer JSON value into size_t without implicit narrowing or coercion.
bool readStrictSize(const json& val, size_t& out, const std::string& field, ops::OpError& err) {
    if (val.is_number_unsigned()) {
        const uint64_t u = val.get<uint64_t>();
        if (u > static_cast<uint64_t>(std::numeric_limits<size_t>::max())) {
            err = {"invalid_argument", field, "Integer is out of range."};
            return false;
        }
        out = static_cast<size_t>(u);
        return true;
    }
    if (val.is_number_integer()) {
        const int64_t s = val.get<int64_t>();
        if (s < 0) {
            err = {"invalid_argument", field, "Expected a non-negative integer."};
            return false;
        }
        out = static_cast<size_t>(s);
        return true;
    }
    err = {"invalid_argument", field, "Expected a non-negative integer."};
    return false;
}

// Parses an integer JSON value and verifies it lies within the inclusive range [min_v, max_v].
bool readStrictIntRange(const json& val, int min_v, int max_v, int& out, const std::string& field,
                        ops::OpError& err) {
    if (val.is_number_unsigned()) {
        const uint64_t u = val.get<uint64_t>();
        if (u > static_cast<uint64_t>(max_v) || static_cast<int64_t>(u) < min_v) {
            err = {"invalid_argument", field,
                   fmt::format("Integer must be between {} and {}.", min_v, max_v)};
            return false;
        }
        out = static_cast<int>(u);
        return true;
    }
    if (val.is_number_integer()) {
        const int64_t s = val.get<int64_t>();
        if (s < min_v || s > max_v) {
            err = {"invalid_argument", field,
                   fmt::format("Integer must be between {} and {}.", min_v, max_v)};
            return false;
        }
        out = static_cast<int>(s);
        return true;
    }
    err = {"invalid_argument", field,
           fmt::format("Expected an integer between {} and {}.", min_v, max_v)};
    return false;
}

// Parses a JSON string and rejects any embedded NUL characters.
bool readStrictString(const json& val, std::string& out, const std::string& field,
                      ops::OpError& err) {
    if (!val.is_string()) {
        err = {"invalid_argument", field, "Expected a string."};
        return false;
    }
    out = val.get<std::string>();
    if (out.find('\0') != std::string::npos) {
        err = {"invalid_argument", field, "String cannot contain NUL characters."};
        return false;
    }
    return true;
}

// Parses a strict JSON boolean without accepting numeric or string truthy values.
bool readStrictBool(const json& val, bool& out, const std::string& field, ops::OpError& err) {
    if (!val.is_boolean()) {
        err = {"invalid_argument", field, "Expected a boolean."};
        return false;
    }
    out = val.get<bool>();
    return true;
}

// Extracts a required string field from obj, optionally rejecting empty strings.
bool requireString(const json& obj, const char* key, std::string& out, ops::OpError& err,
                   const std::string& field_override = "", bool non_empty = false) {
    const std::string field = field_override.empty() ? std::string(key) : field_override;
    if (!obj.contains(key)) {
        err = {"invalid_argument", field,
               fmt::format("Missing required {}string field '{}'.", non_empty ? "non-empty " : "",
                           key)};
        return false;
    }
    if (!readStrictString(obj[key], out, field, err)) return false;
    if (non_empty && out.empty()) {
        err = {"invalid_argument", field,
               fmt::format("Missing required non-empty string field '{}'.", key)};
        return false;
    }
    return true;
}

// Reads an optional float field from obj if present, leaving out unchanged when omitted.
bool readOptFloat(const json& obj, const char* key, float& out, const std::string& prefix,
                  ops::OpError& err) {
    if (!obj.contains(key)) return true;
    const std::string field = prefix.empty() ? std::string(key) : (prefix + "." + key);
    return readStrictFloat(obj[key], out, field, err);
}

// Reads an optional boolean field from obj if present, leaving out unchanged when omitted.
bool readOptBool(const json& obj, const char* key, bool& out, ops::OpError& err) {
    return !obj.contains(key) || readStrictBool(obj[key], out, key, err);
}

// Reads an optional string field from obj if present, leaving out unchanged when omitted.
bool readOptString(const json& obj, const char* key, std::string& out, ops::OpError& err) {
    return !obj.contains(key) || readStrictString(obj[key], out, key, err);
}

// Reads an optional non-negative integer field from obj if present, leaving out unchanged.
bool readOptSize(const json& obj, const char* key, size_t& out, ops::OpError& err) {
    return !obj.contains(key) || readStrictSize(obj[key], out, key, err);
}

// Reads an optional field from obj via reader into out, treating missing or null as unset.
template <typename T, typename Reader>
bool readOptNullable(const json& obj, const char* key, const std::string& field,
                     std::optional<T>& out, T val, Reader&& reader, ops::OpError& err) {
    if (!obj.contains(key) || obj[key].is_null()) return true;
    if (!reader(obj[key], val, field, err)) return false;
    out = std::move(val);
    return true;
}

// Reads a tri-state patch field from obj: omitted leaves unchanged, null clears, value sets.
template <typename T, typename Reader>
bool readOptionalPatch(const json& obj, const char* key, const std::string& field,
                       ops::OptionalPatch<T>& out, T val, Reader&& reader, ops::OpError& err) {
    if (!obj.contains(key)) return true;
    if (obj[key].is_null()) {
        out = ops::OptionalPatch<T>::Clear();
        return true;
    }
    if (!reader(obj[key], val, field, err)) return false;
    out = ops::OptionalPatch<T>::Set(std::move(val));
    return true;
}

// Parses a 3-element JSON array of finite floats [x, y, z] into a Vector3.
bool readVec3(const json& val, Vector3& out, const std::string& field, ops::OpError& err) {
    if (!val.is_array() || val.size() != 3) {
        err = {"invalid_argument", field, "Expected a 3-element numeric array [x, y, z]."};
        return false;
    }
    return readStrictFloat(val[0], out.x, field + "[0]", err) &&
           readStrictFloat(val[1], out.y, field + "[1]", err) &&
           readStrictFloat(val[2], out.z, field + "[2]", err);
}

// Parses a 4-element JSON array of finite floats [r, g, b, a] into a Vector4.
bool readVec4(const json& val, Vector4& out, const std::string& field, ops::OpError& err) {
    if (!val.is_array() || val.size() != 4) {
        err = {"invalid_argument", field, "Expected a 4-element numeric array [r, g, b, a]."};
        return false;
    }
    return readStrictFloat(val[0], out.x, field + "[0]", err) &&
           readStrictFloat(val[1], out.y, field + "[1]", err) &&
           readStrictFloat(val[2], out.z, field + "[2]", err) &&
           readStrictFloat(val[3], out.w, field + "[3]", err);
}

// Parses a 3-element axis direction vector [x, y, z] into a urdf::Axis.
bool readAxis(const json& val, urdf::Axis& out, const std::string& field, ops::OpError& err) {
    return readVec3(val, out.xyz, field, err);
}

// Parses a URDF origin object {xyz?, rpy?} in meters and radians, defaulting unset fields to 0.
bool readOrigin(const json& val, urdf::Origin& out, const std::string& field, ops::OpError& err) {
    if (auto unk = rejectUnknownKeys(val, {"xyz", "rpy"}, field)) {
        err = *unk;
        return false;
    }
    out = urdf::Origin{};
    if (val.contains("xyz") && !readVec3(val["xyz"], out.xyz, field + ".xyz", err)) return false;
    if (val.contains("rpy") && !readVec3(val["rpy"], out.rpy, field + ".rpy", err)) return false;
    return true;
}

// Parses a discriminated URDF geometry object (box, cylinder, sphere, or mesh).
bool readGeometry(const json& val, urdf::Geometry& out, const std::string& field,
                  ops::OpError& err) {
    if (!val.is_object()) {
        err = {"invalid_argument", field, "Geometry must be a JSON object."};
        return false;
    }
    if (!val.contains("type")) {
        err = {"invalid_argument", field + ".type", "Geometry requires a 'type' field."};
        return false;
    }
    std::string type;
    if (!readStrictString(val["type"], type, field + ".type", err)) return false;

    if (type == "box") {
        if (auto unk = rejectUnknownKeys(val, {"type", "size"}, field)) {
            err = *unk;
            return false;
        }
        if (!val.contains("size")) {
            err = {"invalid_argument", field + ".size", "Box geometry requires 'size' [x, y, z]."};
            return false;
        }
        Vector3 sz{};
        if (!readVec3(val["size"], sz, field + ".size", err)) return false;
        out = urdf::Geometry(urdf::Box(sz));
        return true;
    }
    if (type == "cylinder") {
        if (auto unk = rejectUnknownKeys(val, {"type", "radius", "length"}, field)) {
            err = *unk;
            return false;
        }
        if (!val.contains("radius") || !val.contains("length")) {
            err = {"invalid_argument", field, "Cylinder geometry requires 'radius' and 'length'."};
            return false;
        }
        float r = 0.0F;
        float len = 0.0F;
        if (!readStrictFloat(val["radius"], r, field + ".radius", err)) return false;
        if (!readStrictFloat(val["length"], len, field + ".length", err)) return false;
        out = urdf::Geometry(urdf::Cylinder(r, len));
        return true;
    }
    if (type == "sphere") {
        if (auto unk = rejectUnknownKeys(val, {"type", "radius"}, field)) {
            err = *unk;
            return false;
        }
        if (!val.contains("radius")) {
            err = {"invalid_argument", field + ".radius", "Sphere geometry requires 'radius'."};
            return false;
        }
        float r = 0.0F;
        if (!readStrictFloat(val["radius"], r, field + ".radius", err)) return false;
        out = urdf::Geometry(urdf::Sphere(r));
        return true;
    }
    if (type == "mesh") {
        if (auto unk = rejectUnknownKeys(val, {"type", "filename", "scale"}, field)) {
            err = *unk;
            return false;
        }
        if (!val.contains("filename")) {
            err = {"invalid_argument", field + ".filename", "Mesh geometry requires 'filename'."};
            return false;
        }
        std::string filename;
        if (!readStrictString(val["filename"], filename, field + ".filename", err)) return false;
        Vector3 scale{1.0F, 1.0F, 1.0F};
        if (val.contains("scale") && !readVec3(val["scale"], scale, field + ".scale", err)) {
            return false;
        }
        out = urdf::Geometry(urdf::Mesh(filename.c_str(), "", scale));
        return true;
    }

    err = {"invalid_argument", field + ".type",
           fmt::format("Unsupported geometry type '{}'. Expected box, cylinder, sphere, or mesh.",
                       type)};
    return false;
}

// Parses a symmetric 3x3 inertia tensor object {ixx, iyy, izz, ixy, ixz, iyz} in kg*m^2.
bool readInertia(const json& val, urdf::Inertia& out, const std::string& field, ops::OpError& err) {
    if (auto unk = rejectUnknownKeys(val, {"ixx", "iyy", "izz", "ixy", "ixz", "iyz"}, field)) {
        err = *unk;
        return false;
    }
    out = urdf::Inertia(0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F);
    return readOptFloat(val, "ixx", out.ixx, field, err) &&
           readOptFloat(val, "iyy", out.iyy, field, err) &&
           readOptFloat(val, "izz", out.izz, field, err) &&
           readOptFloat(val, "ixy", out.ixy, field, err) &&
           readOptFloat(val, "ixz", out.ixz, field, err) &&
           readOptFloat(val, "iyz", out.iyz, field, err);
}

// Parses a URDF inertial object {origin?, mass?, inertia?}.
bool readInertial(const json& val, urdf::Inertial& out, const std::string& field,
                  ops::OpError& err) {
    if (auto unk = rejectUnknownKeys(val, {"origin", "mass", "inertia"}, field)) {
        err = *unk;
        return false;
    }
    out = urdf::Inertial{};
    if (val.contains("origin") && !readOrigin(val["origin"], out.origin, field + ".origin", err)) {
        return false;
    }
    if (!readOptFloat(val, "mass", out.mass, field, err)) return false;
    if (val.contains("inertia") &&
        !readInertia(val["inertia"], out.inertia, field + ".inertia", err)) {
        return false;
    }
    return true;
}

// Parses a complete URDF visual spec {name?, origin?, geometry?, material?}; defaults to box.
bool readVisualFull(const json& val, urdf::Visual& out, const std::string& field,
                    ops::OpError& err) {
    if (auto unk = rejectUnknownKeys(val, {"name", "origin", "geometry", "material"}, field)) {
        err = *unk;
        return false;
    }
    if (!readOptNullable(val, "name", field + ".name", out.name, std::string{}, readStrictString,
                         err) ||
        !readOptNullable(val, "origin", field + ".origin", out.origin, urdf::Origin{}, readOrigin,
                         err) ||
        !readOptNullable(val, "material", field + ".material", out.material_name, std::string{},
                         readStrictString, err)) {
        return false;
    }
    if (val.contains("geometry")) {
        return readGeometry(val["geometry"], out.geometry, field + ".geometry", err);
    }
    out.geometry = urdf::Geometry(urdf::Box{});
    return true;
}

// Parses a complete URDF collision spec {name?, origin?, geometry?}; defaults geometry to box.
bool readCollisionFull(const json& val, urdf::Collision& out, const std::string& field,
                       ops::OpError& err) {
    if (auto unk = rejectUnknownKeys(val, {"name", "origin", "geometry"}, field)) {
        err = *unk;
        return false;
    }
    if (!readOptNullable(val, "name", field + ".name", out.name, std::string{}, readStrictString,
                         err) ||
        !readOptNullable(val, "origin", field + ".origin", out.origin, urdf::Origin{}, readOrigin,
                         err)) {
        return false;
    }
    if (val.contains("geometry")) {
        return readGeometry(val["geometry"], out.geometry, field + ".geometry", err);
    }
    out.geometry = urdf::Geometry(urdf::Box{});
    return true;
}

// Parses a URDF joint limit object {lower?, upper?, effort?, velocity?}.
// When allow_null_pos_limits is true (continuous joints), explicit null lower/upper fields are
// accepted so JSON emitted by get-joint round-trips cleanly through update-joint/add-joint.
bool readLimitWithNullPolicy(const json& val, urdf::Limit& out, const std::string& field,
                             bool allow_null_pos_limits, ops::OpError& err) {
    if (auto unk = rejectUnknownKeys(val, {"lower", "upper", "effort", "velocity"}, field)) {
        err = *unk;
        return false;
    }
    float lower = 0.0F;
    float upper = 0.0F;
    float effort = 0.0F;
    float velocity = 0.0F;
    auto readPosBound = [&](const char* key, float& dst) -> bool {
        if (!val.contains(key)) return true;
        if (allow_null_pos_limits && val[key].is_null()) {
            dst = 0.0F;
            return true;
        }
        return readOptFloat(val, key, dst, field, err);
    };
    if (!readPosBound("lower", lower) || !readPosBound("upper", upper) ||
        !readOptFloat(val, "effort", effort, field, err) ||
        !readOptFloat(val, "velocity", velocity, field, err)) {
        return false;
    }
    out = urdf::Limit(lower, upper, effort, velocity);
    return true;
}

// Parses a URDF joint dynamics object {damping?, friction?}.
bool readDynamics(const json& val, urdf::Dynamics& out, const std::string& field,
                  ops::OpError& err) {
    if (auto unk = rejectUnknownKeys(val, {"damping", "friction"}, field)) {
        err = *unk;
        return false;
    }
    out = urdf::Dynamics{};
    return readOptFloat(val, "damping", out.damping, field, err) &&
           readOptFloat(val, "friction", out.friction, field, err);
}

// Parses a URDF mimic joint specification {joint, multiplier?, offset?}.
bool readMimic(const json& val, urdf::Mimic& out, const std::string& field, ops::OpError& err) {
    if (auto unk = rejectUnknownKeys(val, {"joint", "multiplier", "offset"}, field)) {
        err = *unk;
        return false;
    }
    out = urdf::Mimic{};
    return requireString(val, "joint", out.joint, err, field + ".joint") &&
           readOptFloat(val, "multiplier", out.multiplier, field, err) &&
           readOptFloat(val, "offset", out.offset, field, err);
}

// Parses a URDF joint calibration object {rising?, falling?}.
bool readCalibration(const json& val, urdf::Calibration& out, const std::string& field,
                     ops::OpError& err) {
    if (auto unk = rejectUnknownKeys(val, {"rising", "falling"}, field)) {
        err = *unk;
        return false;
    }
    out = urdf::Calibration{};
    return readOptFloat(val, "rising", out.rising, field, err) &&
           readOptFloat(val, "falling", out.falling, field, err);
}

// Parses a URDF safety_controller object {k_velocity?, k_position?, soft_*_limit?}.
bool readSafetyController(const json& val, urdf::SafetyController& out, const std::string& field,
                          ops::OpError& err) {
    if (auto unk = rejectUnknownKeys(
            val, {"k_velocity", "k_position", "soft_lower_limit", "soft_upper_limit"}, field)) {
        err = *unk;
        return false;
    }
    out = urdf::SafetyController{};
    return readOptFloat(val, "k_velocity", out.k_velocity, field, err) &&
           readOptFloat(val, "k_position", out.k_position, field, err) &&
           readOptFloat(val, "soft_lower_limit", out.soft_lower_limit, field, err) &&
           readOptFloat(val, "soft_upper_limit", out.soft_upper_limit, field, err);
}

// Serialization helpers (returning null for non-finite floats instead of fabricating 0).

// Converts a float to a JSON number, or null if NaN/Inf so non-finite values are not hidden.
json numOrNull(float v) { return std::isfinite(v) ? json(static_cast<double>(v)) : json(nullptr); }

// Serializes a Vector3 as a 3-element JSON array [x, y, z].
json vec3ToJson(const Vector3& v) {
    return json::array({numOrNull(v.x), numOrNull(v.y), numOrNull(v.z)});
}

// Serializes a Vector4 as a 4-element JSON array [r, g, b, a].
json vec4ToJson(const Vector4& v) {
    return json::array({numOrNull(v.x), numOrNull(v.y), numOrNull(v.z), numOrNull(v.w)});
}

// Serializes a urdf::Origin as {xyz, rpy} in meters and radians.
json originToJson(const urdf::Origin& o) {
    return json{{"xyz", vec3ToJson(o.xyz)}, {"rpy", vec3ToJson(o.rpy)}};
}

// Serializes a urdf::Geometry variant as a discriminated JSON object (or null if empty).
json geometryToJson(const urdf::Geometry& geom) {
    if (const auto* b = geom.as<urdf::Box>()) {
        return json{{"type", "box"}, {"size", vec3ToJson(b->size)}};
    }
    if (const auto* c = geom.as<urdf::Cylinder>()) {
        return json{{"type", "cylinder"},
                    {"radius", numOrNull(c->radius)},
                    {"length", numOrNull(c->length)}};
    }
    if (const auto* s = geom.as<urdf::Sphere>()) {
        return json{{"type", "sphere"}, {"radius", numOrNull(s->radius)}};
    }
    if (const auto* m = geom.as<urdf::Mesh>()) {
        return json{{"type", "mesh"},
                    {"filename", m->filename},
                    {"resolved_path", m->resolved_path},
                    {"scale", vec3ToJson(m->scale)}};
    }
    return nullptr;
}

// Serializes a urdf::Inertial (origin, mass, and 6 inertia tensor components).
json inertialToJson(const urdf::Inertial& in) {
    return json{
        {"origin", originToJson(in.origin)},
        {"mass", numOrNull(in.mass)},
        {"inertia",
         {{"ixx", numOrNull(in.inertia.ixx)},
          {"iyy", numOrNull(in.inertia.iyy)},
          {"izz", numOrNull(in.inertia.izz)},
          {"ixy", numOrNull(in.inertia.ixy)},
          {"ixz", numOrNull(in.inertia.ixz)},
          {"iyz", numOrNull(in.inertia.iyz)}}},
    };
}

// Serializes a urdf::Visual with nullable name, origin, and material fields.
json visualToJson(const urdf::Visual& v) {
    json j;
    j["name"] = v.name ? json(*v.name) : json(nullptr);
    j["origin"] = v.origin ? originToJson(*v.origin) : json(nullptr);
    j["geometry"] = geometryToJson(v.geometry);
    j["material"] = v.material_name ? json(*v.material_name) : json(nullptr);
    return j;
}

// Serializes a urdf::Collision with nullable name and origin fields.
json collisionToJson(const urdf::Collision& c) {
    json j;
    j["name"] = c.name ? json(*c.name) : json(nullptr);
    j["origin"] = c.origin ? originToJson(*c.origin) : json(nullptr);
    j["geometry"] = geometryToJson(c.geometry);
    return j;
}

// Serializes a link node including topology, inertial, visuals, collisions, and world pose.
json linkToJson(const urdf::LinkNodePtr& ln) {
    json visuals = json::array();
    for (const auto& v : ln->link.visual) visuals.push_back(visualToJson(v));
    json collisions = json::array();
    for (const auto& c : ln->link.collision) collisions.push_back(collisionToJson(c));

    json child_joints = json::array();
    for (const auto& cj : ln->children) {
        if (cj) child_joints.push_back(cj->joint.name);
    }
    auto pj = ln->parent.lock();

    const auto& inertial = ln->link.inertial;
    return json{
        {"name", ln->link.name},
        {"parent_joint", pj ? json(pj->joint.name) : json(nullptr)},
        {"child_joints", std::move(child_joints)},
        {"inertial", inertial ? inertialToJson(*inertial) : json(nullptr)},
        {"visuals", std::move(visuals)},
        {"collisions", std::move(collisions)},
        {"world_transform",
         {{"xyz", vec3ToJson(urdf::PosFromMatrix(ln->w_T_l))},
          {"rpy", vec3ToJson(urdf::MatrixToXYZ(ln->w_T_l))}}},
    };
}

// Serializes a joint node including type, connectivity, current q, and optional URDF blocks.
json jointToJson(const urdf::JointNodePtr& jn) {
    const urdf::Joint& jt = jn->joint;
    json j;
    j["name"] = jt.name;
    j["type"] = ops::jointTypeToString(jt.type);
    j["parent"] = jt.parent;
    j["child"] = jt.child;
    j["q"] = numOrNull(jn->q);
    j["origin"] = jt.origin ? originToJson(*jt.origin) : json(nullptr);
    j["axis"] = jt.axis ? vec3ToJson(jt.axis->xyz) : json(nullptr);
    const bool has_pos_limits = jt.type != urdf::Joint::kContinuous;
    j["limit"] = jt.limit
                     ? json{{"lower", has_pos_limits ? numOrNull(jt.limit->lower) : json(nullptr)},
                            {"upper", has_pos_limits ? numOrNull(jt.limit->upper) : json(nullptr)},
                            {"effort", numOrNull(jt.limit->effort)},
                            {"velocity", numOrNull(jt.limit->velocity)}}
                     : json(nullptr);
    j["dynamics"] = jt.dynamics ? json{{"damping", numOrNull(jt.dynamics->damping)},
                                       {"friction", numOrNull(jt.dynamics->friction)}}
                                : json(nullptr);
    j["mimic"] = jt.mimic ? json{{"joint", jt.mimic->joint},
                                 {"multiplier", numOrNull(jt.mimic->multiplier)},
                                 {"offset", numOrNull(jt.mimic->offset)}}
                          : json(nullptr);
    j["calibration"] = jt.calibration ? json{{"rising", numOrNull(jt.calibration->rising)},
                                             {"falling", numOrNull(jt.calibration->falling)}}
                                      : json(nullptr);
    j["safety_controller"] =
        jt.safety_controller
            ? json{{"k_velocity", numOrNull(jt.safety_controller->k_velocity)},
                   {"k_position", numOrNull(jt.safety_controller->k_position)},
                   {"soft_lower_limit", numOrNull(jt.safety_controller->soft_lower_limit)},
                   {"soft_upper_limit", numOrNull(jt.safety_controller->soft_upper_limit)}}
            : json(nullptr);
    return j;
}

// Serializes a global urdf::Material entry with RGBA and raw/resolved texture paths.
json materialToJson(const urdf::Material& m) {
    return json{
        {"name", m.name},
        {"rgba", m.rgba ? vec4ToJson(*m.rgba) : json(nullptr)},
        {"texture_file", m.texture_file ? json(*m.texture_file) : json(nullptr)},
        {"resolved_texture_file",
         m.resolved_texture_file ? json(*m.resolved_texture_file) : json(nullptr)},
    };
}

// Recursively serializes the kinematic tree rooted at link with per-node summary counts.
json buildTreeNodeJson(const urdf::LinkNodePtr& link) {
    json children = json::array();
    for (const auto& jn : link->children) {
        if (!jn || !jn->child) continue;
        children.push_back(json{
            {"joint", jn->joint.name},
            {"type", ops::jointTypeToString(jn->joint.type)},
            {"q", numOrNull(jn->q)},
            {"child", buildTreeNodeJson(jn->child)},
        });
    }
    return json{
        {"link", link->link.name},
        {"visuals", link->link.visual.size()},
        {"collisions", link->link.collision.size()},
        {"has_inertial", link->link.inertial.has_value()},
        {"children", std::move(children)},
    };
}

// Serializes an ops::TransformInfo as xyz, rpy, and a row-major 4x4 homogeneous matrix.
json transformToJson(const ops::TransformInfo& tf) {
    const Matrix& m = tf.matrix;
    return json{
        {"xyz", vec3ToJson(tf.xyz)},
        {"rpy", vec3ToJson(tf.rpy)},
        {"matrix",
         json::array({
             json::array({numOrNull(m.m0), numOrNull(m.m4), numOrNull(m.m8), numOrNull(m.m12)}),
             json::array({numOrNull(m.m1), numOrNull(m.m5), numOrNull(m.m9), numOrNull(m.m13)}),
             json::array({numOrNull(m.m2), numOrNull(m.m6), numOrNull(m.m10), numOrNull(m.m14)}),
             json::array({numOrNull(m.m3), numOrNull(m.m7), numOrNull(m.m11), numOrNull(m.m15)}),
         })},
    };
}

// Serializes an ops::BoundsInfo axis-aligned bounding box and skipped-geometry diagnostics.
json boundsToJson(const ops::BoundsInfo& b) {
    return json{
        {"valid", b.valid},
        {"min", b.valid ? vec3ToJson(b.min_pt) : json(nullptr)},
        {"max", b.valid ? vec3ToJson(b.max_pt) : json(nullptr)},
        {"size", b.valid ? vec3ToJson(b.size) : json(nullptr)},
        {"center", b.valid ? vec3ToJson(b.center) : json(nullptr)},
        {"skipped_geometries", b.skipped_geometries},
    };
}

// Serializes clone/mirror subtree results including root names, old->new name maps, and
// mirrored joint axes (always emitted for mirror-subtree, even as {} on fixed-only subtrees).
json subtreeResultToJson(const urdf::SubtreeCloneResult& sr, bool include_joint_axes) {
    json out{
        {"root_joint", sr.joint ? json(sr.joint->joint.name) : json(nullptr)},
        {"root_link",
         (sr.joint && sr.joint->child) ? json(sr.joint->child->link.name) : json(nullptr)},
        {"link_map", sr.link_map},
        {"joint_map", sr.joint_map},
    };
    if (include_joint_axes) {
        json axes = json::object();
        for (const auto& [jname, ax] : sr.mirrored_joint_axes) {
            axes[jname] = vec3ToJson(ax);
        }
        out["joint_axes"] = std::move(axes);
    }
    return out;
}

// Returns the active document ID from hooks, or an empty string in headless mode.
std::string getDocId(const ExecutionHooks& hooks) {
    return hooks.get_document_id ? hooks.get_document_id() : std::string{};
}

// Returns the current document revision from hooks, falling back to undo history revision.
uint64_t getDocRev(const ops::EditContext& ctx, const ExecutionHooks& hooks) {
    if (hooks.get_document_revision) return hooks.get_document_revision();
    return ctx.history ? ctx.history->revision() : 0;
}

// Returns the active robot's pose revision counter (0 if no robot is loaded).
uint64_t getPoseRev(const ops::EditContext& ctx, const ExecutionHooks& hooks) {
    const urdf::RobotPtr active = hooks.get_active_robot ? hooks.get_active_robot() : ctx.robot;
    return active ? active->poseRevision() : 0;
}

// Best-effort metadata reader used exclusively when constructing error envelopes so a failing
// hook never double-throws out of dispatchRequest().
struct SafeErrorMetadata {
    std::string doc_id;
    uint64_t doc_rev = 0;
    uint64_t pose_rev = 0;
};

SafeErrorMetadata readSafeErrorMetadata(const ops::EditContext& ctx, const ExecutionHooks& hooks) {
    SafeErrorMetadata meta;
    try {
        meta.doc_id = getDocId(hooks);
    } catch (...) {
        meta.doc_id.clear();
    }
    try {
        meta.doc_rev = getDocRev(ctx, hooks);
    } catch (...) {
        meta.doc_rev = ctx.history ? ctx.history->revision() : 0;
    }
    try {
        meta.pose_rev = getPoseRev(ctx, hooks);
    } catch (...) {
        meta.pose_rev = ctx.robot ? ctx.robot->poseRevision() : 0;
    }
    return meta;
}

// Builds a standard protocol success response envelope containing result and revision metadata.
json makeOkEnvelope(const std::string& id, const std::string& cmd, bool changed, json result,
                    const std::vector<std::string>& warnings, const ops::EditContext& ctx,
                    const ExecutionHooks& hooks) {
    json env;
    env["protocol"] = kProtocolVersion;
    env["ok"] = true;
    if (!id.empty()) env["id"] = id;
    env["cmd"] = cmd;
    env["changed"] = changed;
    env["document_id"] = getDocId(hooks);
    env["document_revision"] = getDocRev(ctx, hooks);
    env["pose_revision"] = getPoseRev(ctx, hooks);
    if (!warnings.empty()) env["warnings"] = warnings;
    env["result"] = std::move(result);
    return env;
}

// Builds a standard protocol error response envelope with code, optional field, and revisions.
json makeErrEnvelope(const std::string& id, const std::string& cmd, const std::string& code,
                     const std::string& message, const std::string& field,
                     const std::string& doc_id, uint64_t doc_rev, uint64_t pose_rev,
                     bool changed = false) {
    json err;
    err["code"] = code;
    if (!field.empty()) err["field"] = field;
    err["message"] = message;
    json env;
    env["protocol"] = kProtocolVersion;
    env["ok"] = false;
    if (!id.empty()) env["id"] = id;
    if (!cmd.empty()) env["cmd"] = cmd;
    env["changed"] = changed;
    env["document_id"] = doc_id;
    env["document_revision"] = doc_rev;
    env["pose_revision"] = pose_rev;
    env["error"] = std::move(err);
    return env;
}

// Internal outcome of executing one parsed command before wrapping in a protocol envelope.
struct SingleResult {
    // True when the command succeeded; false populates error.
    bool ok = false;
    // True when the command mutated robot, document, or viewport state.
    bool changed = false;
    // Command-specific JSON result payload (may also hold partial batch results on failure).
    json result;
    // Structured error details populated when ok == false.
    ops::OpError error;
    // Non-fatal warnings emitted during command execution.
    std::vector<std::string> warnings;
};

// Returns true when cmd is a recognized protocol command name.
bool isKnownCommand(const std::string& cmd) {
    static const std::set<std::string> kKnown = {
        "capabilities",
        "status",
        "new",
        "open",
        "reload",
        "save",
        "undo",
        "redo",
        "select",
        "render",
        "batch",
        "tree",
        "get-robot",
        "get-link",
        "get-joint",
        "get-materials",
        "get-pose",
        "get-transform",
        "bounds",
        "validate",
        "stats",
        "self-collision",
        "export-urdf",
        "rename-robot",
        "add-joint",
        "delete-link",
        "delete-joint",
        "reparent-joint",
        "rename-link",
        "rename-joint",
        "clone-subtree",
        "mirror-subtree",
        "update-link",
        "update-joint",
        "compute-inertia",
        "fit-collision",
        "add-compound",
        "material-add",
        "material-update",
        "material-rename",
        "material-delete",
        "set-pose",
    };
    return kKnown.count(cmd) > 0;
}

// Evaluates whether a single validate, self-collision, or render result payload passed its
// semantic check.
bool singleCheckResultPassed(const std::string& cmd, const json& r) {
    if (!r.is_object()) return true;
    if (cmd == "validate") {
        return r.contains("valid") && r["valid"].is_boolean() && r["valid"].get<bool>();
    }
    if (cmd == "self-collision") {
        const bool col_free = r.contains("collision_free") && r["collision_free"].is_boolean() &&
                              r["collision_free"].get<bool>();
        const bool meets_min =
            !r.contains("meets_min_tested_pairs") ||
            (r["meets_min_tested_pairs"].is_boolean() && r["meets_min_tested_pairs"].get<bool>());
        const bool meets_full =
            !r.contains("meets_full_coverage") ||
            (r["meets_full_coverage"].is_boolean() && r["meets_full_coverage"].get<bool>());
        return col_free && meets_min && meets_full;
    }
    if (cmd == "render") {
        return !r.contains("check_passed") ||
               (r["check_passed"].is_boolean() && r["check_passed"].get<bool>());
    }
    return true;
}

// Computes the top-level check_passed flag for validate, self-collision, render (when
// fail_on_clipping is enabled), and batch responses.
std::optional<bool> computeCheckPassed(const std::string& cmd, const SingleResult& sr) {
    if (cmd == "validate" || cmd == "self-collision") {
        if (!sr.ok) return std::nullopt;
        return singleCheckResultPassed(cmd, sr.result);
    }
    if (cmd == "render") {
        if (!sr.ok || !sr.result.is_object() || !sr.result.contains("check_passed") ||
            !sr.result["check_passed"].is_boolean()) {
            return std::nullopt;
        }
        return sr.result["check_passed"].get<bool>();
    }
    if (cmd == "batch") {
        if (!sr.ok) {
            if (sr.error.code == "validation_failed" || sr.error.code == "collision_failed" ||
                sr.error.code == "framing_clipped") {
                return false;
            }
            return std::nullopt;
        }
        if (sr.result.is_object() && sr.result.contains("steps") && sr.result["steps"].is_array()) {
            for (const auto& step : sr.result["steps"]) {
                if (!step.is_object()) continue;
                if (!step.contains("ok") || !step["ok"].is_boolean() || !step["ok"].get<bool>()) {
                    return false;
                }
                if (step.contains("cmd") && step["cmd"].is_string() && step.contains("result")) {
                    if (!singleCheckResultPassed(step["cmd"].get<std::string>(), step["result"])) {
                        return false;
                    }
                }
            }
        }
        return true;
    }
    return std::nullopt;
}

// Dispatches a single already-parsed command + args object against ctx and hooks.
// Rejects nested "batch" commands when in_batch is true.
SingleResult dispatchSingle(const std::string& cmd, const json& args, ops::EditContext& ctx,
                            const ExecutionHooks& hooks, bool in_batch) {
    SingleResult out;
    if (!isKnownCommand(cmd)) {
        const std::string msg =
            (cmd == "instances")
                ? "Unknown command 'instances'. Use 'live list' to list running instances."
                : fmt::format("Unknown command '{}'.", cmd);
        out.error = {"unknown_command", "cmd", msg};
        return out;
    }
    if (!args.is_object()) {
        out.error = {"invalid_argument", "args", "Command 'args' must be a JSON object."};
        return out;
    }

    auto fail = [&](const std::string& code, const std::string& msg,
                    const std::string& field = "") {
        out.ok = false;
        out.error = {code, field, msg};
        return out;
    };
    auto failOp = [&](const ops::OpError& e) {
        out.ok = false;
        out.error = e;
        return out;
    };
    auto finishHook = [&](HookResult hr, bool sync_robot_after) -> SingleResult {
        if (!hr.ok) return fail(hr.error_code, hr.error_message, hr.error_field);
        if (sync_robot_after && hooks.get_active_robot) {
            ctx.robot = hooks.get_active_robot();
        }
        out.ok = true;
        out.changed = hr.changed;
        out.warnings = std::move(hr.warnings);
        if (!hr.result_json.empty()) {
            out.result = json::parse(hr.result_json);
        } else {
            out.result = json::object();
        }
        return out;
    };

    if (cmd == "capabilities") {
        if (auto unk = rejectUnknownKeys(args, {}, "args")) return failOp(*unk);
        out.ok = true;
        out.result = json::parse(buildCapabilitiesJson(false));
        return out;
    }

    // Live-session hooks (all arguments strictly validated here before invoking typed hooks).
    if (cmd == "status") {
        if (auto unk = rejectUnknownKeys(args, {}, "args")) return failOp(*unk);
        if (!hooks.on_status) {
            return fail("live_only", "'status' is only supported against a live GUI instance.");
        }
        return finishHook(hooks.on_status(), /*sync_robot_after=*/false);
    }
    if (cmd == "new") {
        if (auto unk = rejectUnknownKeys(args, {"name", "discard_unsaved"}, "args")) {
            return failOp(*unk);
        }
        if (!hooks.on_new) {
            return fail("live_only",
                        "'new' is only supported against a live GUI instance (use --new for "
                        "headless CLI).");
        }
        NewDocArgs parsed;
        ops::OpError err;
        if (!readOptString(args, "name", parsed.name, err) ||
            !readOptBool(args, "discard_unsaved", parsed.discard_unsaved, err)) {
            return failOp(err);
        }
        if (auto msg = editor::validatePersistedNameError(parsed.name, "Robot name",
                                                          /*allow_empty=*/true)) {
            return fail("invalid_argument", *msg, "name");
        }
        return finishHook(hooks.on_new(parsed), /*sync_robot_after=*/true);
    }
    if (cmd == "open") {
        if (auto unk = rejectUnknownKeys(args, {"path", "xacro_args", "discard_unsaved"}, "args")) {
            return failOp(*unk);
        }
        if (!hooks.on_open) {
            return fail("live_only", "'open' is only supported against a live GUI instance.");
        }
        OpenDocArgs parsed;
        ops::OpError err;
        if (!requireString(args, "path", parsed.path, err, "path", /*non_empty=*/true) ||
            !readOptBool(args, "discard_unsaved", parsed.discard_unsaved, err)) {
            return failOp(err);
        }
        if (args.contains("xacro_args")) {
            if (!args["xacro_args"].is_array()) {
                return fail("invalid_argument", "'xacro_args' must be an array.", "xacro_args");
            }
            for (size_t i = 0; i < args["xacro_args"].size(); ++i) {
                const json& item = args["xacro_args"][i];
                const std::string fp = fmt::format("xacro_args[{}]", i);
                if (auto unk = rejectUnknownKeys(item, {"name", "value"}, fp)) return failOp(*unk);
                std::string k;
                std::string v;
                if (!requireString(item, "name", k, err, fp + ".name") ||
                    !requireString(item, "value", v, err, fp + ".value")) {
                    return failOp(err);
                }
                parsed.xacro_args.emplace_back(std::move(k), std::move(v));
            }
        }
        return finishHook(hooks.on_open(parsed), /*sync_robot_after=*/true);
    }
    if (cmd == "reload") {
        if (auto unk = rejectUnknownKeys(args, {"discard_unsaved"}, "args")) return failOp(*unk);
        if (!hooks.on_reload) {
            return fail("live_only", "'reload' is only supported against a live GUI instance.");
        }
        ReloadDocArgs parsed;
        ops::OpError err;
        if (!readOptBool(args, "discard_unsaved", parsed.discard_unsaved, err)) return failOp(err);
        return finishHook(hooks.on_reload(parsed), /*sync_robot_after=*/true);
    }
    if (cmd == "save") {
        if (auto unk = rejectUnknownKeys(args, {"path", "ignore_warnings", "overwrite"}, "args")) {
            return failOp(*unk);
        }
        if (!hooks.on_save) {
            return fail("live_only",
                        "'save' is only supported against a live GUI instance (use -o / --in-place "
                        "for headless CLI).");
        }
        SaveDocArgs parsed;
        ops::OpError err;
        if (args.contains("path")) {
            std::string p;
            if (!readStrictString(args["path"], p, "path", err)) return failOp(err);
            if (p.empty()) {
                return fail("invalid_argument", "Save 'path' cannot be an empty string.", "path");
            }
            parsed.path = std::move(p);
        }
        if (!readOptBool(args, "ignore_warnings", parsed.ignore_warnings, err) ||
            !readOptBool(args, "overwrite", parsed.overwrite, err)) {
            return failOp(err);
        }
        return finishHook(hooks.on_save(parsed), /*sync_robot_after=*/false);
    }
    if (cmd == "select") {
        if (auto unk = rejectUnknownKeys(args, {"link", "joint", "none", "focus"}, "args")) {
            return failOp(*unk);
        }
        if (!hooks.on_select) {
            return fail("live_only", "'select' is only supported against a live GUI instance.");
        }
        SelectNodeArgs parsed;
        ops::OpError err;
        if (!readOptBool(args, "none", parsed.clear, err) ||
            !readOptBool(args, "focus", parsed.focus, err)) {
            return failOp(err);
        }
        const bool has_link = args.contains("link") && !args["link"].is_null();
        const bool has_joint = args.contains("joint") && !args["joint"].is_null();
        if (has_link && !readStrictString(args["link"], parsed.link, "link", err)) {
            return failOp(err);
        }
        if (has_joint && !readStrictString(args["joint"], parsed.joint, "joint", err)) {
            return failOp(err);
        }
        if ((parsed.clear ? 1 : 0) + (has_link ? 1 : 0) + (has_joint ? 1 : 0) != 1) {
            return fail("invalid_argument",
                        "Specify exactly one of 'link', 'joint', or 'none': true.");
        }
        return finishHook(hooks.on_select(parsed), /*sync_robot_after=*/false);
    }
    if (cmd == "render") {
        if (auto unk = rejectUnknownKeys(args, {"output",        "width",
                                                "height",        "view",
                                                "views",         "projection",
                                                "focus",         "focus_joint",
                                                "focus_subtree", "azimuth_deg",
                                                "elevation_deg", "eye",
                                                "target",        "auto_fit",
                                                "overlays",      "margin",
                                                "ortho_height",  "fov_deg",
                                                "background",    "supersample",
                                                "labels",        "fail_on_clipping",
                                                "ground_shadow", "frame_shadow",
                                                "lighting",      "overwrite"},
                                         "args")) {
            return failOp(*unk);
        }
        if (!hooks.on_render) {
            return fail("render_unavailable",
                        "Offscreen rendering requires an active OpenGL context.");
        }
        RenderSceneArgs parsed;
        ops::OpError err;
        parsed.explicit_size = args.contains("width") || args.contains("height");
        parsed.explicit_view = args.contains("view");
        if (!requireString(args, "output", parsed.output, err, "output", /*non_empty=*/true) ||
            (args.contains("width") &&
             !readStrictIntRange(args["width"], kMinRenderDim, kMaxRenderDim, parsed.width, "width",
                                 err)) ||
            (args.contains("height") &&
             !readStrictIntRange(args["height"], kMinRenderDim, kMaxRenderDim, parsed.height,
                                 "height", err)) ||
            !readOptString(args, "view", parsed.view, err) ||
            !readOptString(args, "projection", parsed.projection, err) ||
            !readOptFloat(args, "margin", parsed.margin, "", err) ||
            !readOptBool(args, "focus_subtree", parsed.focus_subtree, err) ||
            !readOptBool(args, "auto_fit", parsed.auto_fit, err) ||
            !readOptBool(args, "labels", parsed.show_labels, err) ||
            !readOptBool(args, "fail_on_clipping", parsed.fail_on_clipping, err) ||
            !readOptBool(args, "ground_shadow", parsed.ground_shadow, err) ||
            !readOptBool(args, "frame_shadow", parsed.frame_shadow, err) ||
            !readOptString(args, "lighting", parsed.lighting, err) ||
            !readOptBool(args, "overwrite", parsed.overwrite, err)) {
            return failOp(err);
        }
        if (args.contains("auto_fit") && !args.contains("eye")) {
            return fail("invalid_argument", "'auto_fit' requires 'eye'.", "auto_fit");
        }
        if (args.contains("frame_shadow") && !parsed.ground_shadow &&
            (parsed.frame_shadow || !args.contains("ground_shadow"))) {
            return fail("invalid_argument", "'frame_shadow' requires 'ground_shadow' to be true.",
                        "frame_shadow");
        }
        if (args.contains("views")) {
            if (!args["views"].is_array() || args["views"].empty()) {
                return fail("invalid_argument",
                            "'views' must be a non-empty array of view names or view objects.",
                            "views");
            }
            if (args["views"].size() > 12) {
                return fail("invalid_argument", "'views' supports at most 12 views.", "views");
            }
            bool any_object = false;
            for (const auto& item : args["views"]) {
                if (item.is_object()) {
                    any_object = true;
                    break;
                }
            }
            if (!any_object) {
                std::vector<std::string> vs;
                vs.reserve(args["views"].size());
                for (size_t i = 0; i < args["views"].size(); ++i) {
                    std::string s;
                    if (!readStrictString(args["views"][i], s, fmt::format("views[{}]", i), err)) {
                        return failOp(err);
                    }
                    vs.push_back(std::move(s));
                }
                parsed.views = std::move(vs);
            } else {
                std::vector<RenderViewSpec> specs;
                specs.reserve(args["views"].size());
                for (size_t i = 0; i < args["views"].size(); ++i) {
                    const json& item = args["views"][i];
                    const std::string fp = fmt::format("views[{}]", i);
                    RenderViewSpec spec;
                    if (item.is_string()) {
                        if (!readStrictString(item, spec.preset, fp, err)) return failOp(err);
                    } else if (item.is_object()) {
                        if (auto unk =
                                rejectUnknownKeys(item,
                                                  {"name", "view", "azimuth_deg", "elevation_deg",
                                                   "eye", "target", "auto_fit"},
                                                  fp)) {
                            return failOp(*unk);
                        }
                        if (!readOptString(item, "name", spec.name, err) ||
                            !readOptString(item, "view", spec.preset, err) ||
                            !readOptBool(item, "auto_fit", spec.auto_fit, err)) {
                            if (!err.field.empty()) err.field = fp + "." + err.field;
                            return failOp(err);
                        }
                        if (item.contains("name")) {
                            bool name_ok = !spec.name.empty() && spec.name.size() <= 64;
                            for (unsigned char c : spec.name) {
                                if (c < 0x20 || c > 0x7E) name_ok = false;
                            }
                            if (!name_ok) {
                                return fail(
                                    "invalid_argument",
                                    "Custom view 'name' must be 1..64 printable ASCII bytes.",
                                    fp + ".name");
                            }
                        }
                        if (item.contains("auto_fit") && !item.contains("eye")) {
                            return fail("invalid_argument",
                                        "'auto_fit' is only valid when 'eye' is specified.",
                                        fp + ".auto_fit");
                        }
                        if (item.contains("azimuth_deg")) {
                            float az = 0.0F;
                            if (!readStrictFloat(item["azimuth_deg"], az, fp + ".azimuth_deg",
                                                 err)) {
                                return failOp(err);
                            }
                            spec.azimuth_deg = az;
                        }
                        if (item.contains("elevation_deg")) {
                            float el = 0.0F;
                            if (!readStrictFloat(item["elevation_deg"], el, fp + ".elevation_deg",
                                                 err)) {
                                return failOp(err);
                            }
                            spec.elevation_deg = el;
                        }
                        if (item.contains("eye")) {
                            Vector3 eye{};
                            if (!readVec3(item["eye"], eye, fp + ".eye", err)) return failOp(err);
                            spec.eye = eye;
                        }
                        if (item.contains("target")) {
                            Vector3 tgt{};
                            if (!readVec3(item["target"], tgt, fp + ".target", err)) {
                                return failOp(err);
                            }
                            spec.target = tgt;
                        }
                    } else {
                        return fail("invalid_argument",
                                    "Each entry in 'views' must be a string or a view object.", fp);
                    }
                    specs.push_back(std::move(spec));
                }
                parsed.view_specs = std::move(specs);
            }
        }
        if (args.contains("azimuth_deg")) {
            float az = 0.0F;
            if (!readStrictFloat(args["azimuth_deg"], az, "azimuth_deg", err)) return failOp(err);
            parsed.azimuth_deg = az;
        }
        if (args.contains("elevation_deg")) {
            float el = 0.0F;
            if (!readStrictFloat(args["elevation_deg"], el, "elevation_deg", err)) {
                return failOp(err);
            }
            parsed.elevation_deg = el;
        }
        if (args.contains("supersample")) {
            bool ss = false;
            if (!readStrictBool(args["supersample"], ss, "supersample", err)) return failOp(err);
            parsed.supersample = ss;
        }
        if (args.contains("ortho_height")) {
            float oh = 0.0F;
            if (!readStrictFloat(args["ortho_height"], oh, "ortho_height", err)) return failOp(err);
            parsed.ortho_height = oh;
        }
        if (args.contains("fov_deg")) {
            float fov = 0.0F;
            if (!readStrictFloat(args["fov_deg"], fov, "fov_deg", err)) return failOp(err);
            parsed.fov_deg = fov;
        }
        if (args.contains("background")) {
            const json& bg = args["background"];
            auto toByte = [](float f) -> unsigned char {
                return static_cast<unsigned char>(std::lround(std::clamp(f, 0.0F, 1.0F) * 255.0F));
            };
            if (bg.is_string()) {
                const std::string hex = bg.get<std::string>();
                auto parseHexByte = [&](size_t pos, unsigned char& out_b) -> bool {
                    auto hexVal = [](char c) -> int {
                        if (c >= '0' && c <= '9') return c - '0';
                        if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
                        if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
                        return -1;
                    };
                    const int hi = hexVal(hex[pos]);
                    const int lo = hexVal(hex[pos + 1]);
                    if (hi < 0 || lo < 0) return false;
                    out_b = static_cast<unsigned char>((hi << 4) | lo);
                    return true;
                };
                unsigned char r = 0;
                unsigned char g = 0;
                unsigned char b = 0;
                unsigned char a = 255;
                const bool ok_len = (hex.size() == 7 || hex.size() == 9) && hex[0] == '#';
                if (!ok_len || !parseHexByte(1, r) || !parseHexByte(3, g) || !parseHexByte(5, b) ||
                    (hex.size() == 9 && !parseHexByte(7, a))) {
                    return fail("invalid_argument",
                                "'background' hex string must be '#RRGGBB' or '#RRGGBBAA'.",
                                "background");
                }
                parsed.background = Color{r, g, b, a};
            } else if (bg.is_array() && (bg.size() == 3 || bg.size() == 4)) {
                float c[4] = {0.0F, 0.0F, 0.0F, 1.0F};
                for (size_t i = 0; i < bg.size(); ++i) {
                    if (!readStrictFloat(bg[i], c[i], fmt::format("background[{}]", i), err)) {
                        return failOp(err);
                    }
                    if (c[i] < 0.0F || c[i] > 1.0F) {
                        return fail("invalid_argument",
                                    "'background' color channels must be in [0, 1].", "background");
                    }
                }
                parsed.background = Color{toByte(c[0]), toByte(c[1]), toByte(c[2]), toByte(c[3])};
            } else {
                return fail("invalid_argument",
                            "'background' must be [r,g,b], [r,g,b,a] in [0,1], or '#RRGGBB'.",
                            "background");
            }
        }
        if (parsed.projection != "persp" && parsed.projection != "ortho") {
            return fail("invalid_argument", "'projection' must be 'persp' or 'ortho'.",
                        "projection");
        }
        if (parsed.lighting != "default" && parsed.lighting != "studio") {
            return fail("invalid_argument", "'lighting' must be 'default' or 'studio'.",
                        "lighting");
        }
        if (args.contains("focus")) {
            std::string f;
            if (!readStrictString(args["focus"], f, "focus", err) || f.empty()) {
                return err.code.empty() ? fail("invalid_argument",
                                               "'focus' must be a non-empty string.", "focus")
                                        : failOp(err);
            }
            parsed.focus_link = std::move(f);
        }
        if (args.contains("focus_joint")) {
            std::string fj;
            if (!readStrictString(args["focus_joint"], fj, "focus_joint", err) || fj.empty()) {
                return err.code.empty()
                           ? fail("invalid_argument", "'focus_joint' must be a non-empty string.",
                                  "focus_joint")
                           : failOp(err);
            }
            parsed.focus_joint = std::move(fj);
        }
        if (args.contains("focus_subtree") && !parsed.focus_link && !parsed.focus_joint) {
            return fail("invalid_argument", "'focus_subtree' requires 'focus' or 'focus_joint'.",
                        "focus_subtree");
        }
        if (args.contains("eye")) {
            Vector3 eye{};
            if (!readVec3(args["eye"], eye, "eye", err)) return failOp(err);
            parsed.eye = eye;
        }
        if (args.contains("target")) {
            Vector3 target{};
            if (!readVec3(args["target"], target, "target", err)) return failOp(err);
            parsed.target = target;
        }
        if (args.contains("overlays")) {
            if (!args["overlays"].is_array()) {
                return fail("invalid_argument", "'overlays' must be an array of strings.",
                            "overlays");
            }
            std::vector<std::string> ovs;
            for (size_t i = 0; i < args["overlays"].size(); ++i) {
                std::string s;
                if (!readStrictString(args["overlays"][i], s, fmt::format("overlays[{}]", i),
                                      err)) {
                    return failOp(err);
                }
                ovs.push_back(std::move(s));
            }
            parsed.overlays = std::move(ovs);
        }
        return finishHook(hooks.on_render(parsed), /*sync_robot_after=*/false);
    }

    if (cmd == "batch") {
        if (in_batch) {
            return fail("invalid_argument", "Nested 'batch' commands are not allowed.", "commands");
        }
        if (auto unk = rejectUnknownKeys(
                args, {"commands", "stop_on_check_failure", "summary", "group_undo"}, "args")) {
            return failOp(*unk);
        }
        bool stop_on_check_failure = true;
        bool summary = false;
        bool group_undo = false;
        ops::OpError batch_err;
        if (!readOptBool(args, "stop_on_check_failure", stop_on_check_failure, batch_err) ||
            !readOptBool(args, "summary", summary, batch_err) ||
            !readOptBool(args, "group_undo", group_undo, batch_err)) {
            return failOp(batch_err);
        }
        if (!args.contains("commands") || !args["commands"].is_array()) {
            return fail("invalid_argument", "'commands' must be a JSON array.", "commands");
        }
        const auto& cmds = args["commands"];
        if (cmds.size() > kMaxBatchSteps) {
            return fail("invalid_argument",
                        fmt::format("Batch exceeds maximum step limit ({}).", kMaxBatchSteps),
                        "commands");
        }
        if (group_undo) {
            static const std::set<std::string> kForbiddenInUndoGroup = {
                "new", "open", "reload", "undo", "redo",
            };
            for (size_t i = 0; i < cmds.size(); ++i) {
                if (cmds[i].is_object() && cmds[i].contains("cmd") && cmds[i]["cmd"].is_string()) {
                    const std::string c = cmds[i]["cmd"].get<std::string>();
                    if (kForbiddenInUndoGroup.count(c) > 0) {
                        return fail("invalid_argument",
                                    fmt::format("Command '{}' cannot be used inside a batch with "
                                                "'group_undo': true.",
                                                c),
                                    fmt::format("commands[{}].cmd", i));
                    }
                }
            }
        }
        const size_t undo_before = ctx.history ? ctx.history->undoCount() : 0;
        if (group_undo && ctx.history) {
            ctx.history->breakMerge();
        }
        auto finalizeUndoGroup = [&]() -> size_t {
            if (!ctx.history) return 0;
            if (group_undo) {
                ctx.history->collapseTail(undo_before);
            }
            const size_t undo_after = ctx.history->undoCount();
            return (undo_after > undo_before) ? (undo_after - undo_before) : 0;
        };
        json steps_out = json::array();
        bool any_changed = false;
        const uint64_t rev_before = ctx.history ? ctx.history->revision() : 0;
        // Wrap post-mutation callbacks so any applied mutation or pose edit marks any_changed
        // before caller callbacks run (and even if a callback throws).
        ExecutionHooks step_hooks = hooks;
        if (hooks.on_mutated) {
            step_hooks.on_mutated = [&]() {
                any_changed = true;
                hooks.on_mutated();
            };
        }
        if (hooks.on_pose_changed) {
            step_hooks.on_pose_changed = [&]() {
                any_changed = true;
                hooks.on_pose_changed();
            };
        }
        auto failBatchStep = [&](size_t i, const std::string& sub_cmd, const std::string& code,
                                 const std::string& field, const std::string& msg,
                                 json failed_step_result = nullptr,
                                 std::vector<std::string> failed_step_warnings = {}) {
            if (ctx.history && ctx.history->revision() != rev_before) {
                any_changed = true;
            }
            const size_t undo_steps = finalizeUndoGroup();
            json failed_entry = {{"index", i},
                                 {"cmd", sub_cmd},
                                 {"ok", false},
                                 {"error", {{"code", code}, {"field", field}, {"message", msg}}}};
            if (!failed_step_result.is_null()) {
                failed_entry["result"] = std::move(failed_step_result);
            }
            if (!failed_step_warnings.empty()) {
                failed_entry["warnings"] = std::move(failed_step_warnings);
            }
            steps_out.push_back(std::move(failed_entry));
            out.ok = false;
            out.changed = any_changed;
            out.error = {code,
                         field.empty() ? fmt::format("commands[{}]", i)
                                       : fmt::format("commands[{}].{}", i, field),
                         sub_cmd.empty()
                             ? fmt::format("Batch failed at step {}: {}", i, msg)
                             : fmt::format("Batch failed at step {} ('{}'): {}", i, sub_cmd, msg)};
            out.result = json{{"completed", i},
                              {"total", cmds.size()},
                              {"failed_index", i},
                              {"undo_steps", undo_steps},
                              {"steps", std::move(steps_out)}};
            return out;
        };

        for (size_t i = 0; i < cmds.size(); ++i) {
            std::string sub_cmd;
            SingleResult sr;
            try {
                if (step_hooks.get_active_robot) {
                    ctx.robot = step_hooks.get_active_robot();
                }
                const json& step = cmds[i];
                if (!step.is_object()) {
                    return failBatchStep(i, "", "invalid_argument", "",
                                         "Each batch step must be a JSON object.");
                }
                if (auto unk = rejectUnknownKeys(step, {"cmd", "args"}, "")) {
                    return failBatchStep(i, "", unk->code, unk->field, unk->message);
                }
                ops::OpError step_err;
                if (!step.contains("cmd") ||
                    !readStrictString(step["cmd"], sub_cmd, "cmd", step_err)) {
                    return failBatchStep(i, "", "invalid_argument", "cmd",
                                         step_err.code.empty()
                                             ? "Each batch step must contain a string 'cmd'."
                                             : step_err.message);
                }
                const json sub_args = step.contains("args") ? step["args"] : json::object();
                sr = dispatchSingle(sub_cmd, sub_args, ctx, step_hooks, /*in_batch=*/true);
            } catch (const std::exception& e) {
                return failBatchStep(i, sub_cmd, "internal_error", "", e.what());
            } catch (...) {
                return failBatchStep(i, sub_cmd, "internal_error", "",
                                     "Unexpected error while executing batch step.");
            }
            if (!sr.ok) {
                if (sr.changed) any_changed = true;
                return failBatchStep(i, sub_cmd, sr.error.code, sr.error.field, sr.error.message,
                                     nullptr, std::move(sr.warnings));
            }
            if (sr.changed) any_changed = true;
            if (stop_on_check_failure) {
                if (sub_cmd == "validate" && sr.result.contains("valid") &&
                    sr.result["valid"].is_boolean() && !sr.result["valid"].get<bool>()) {
                    return failBatchStep(i, sub_cmd, "validation_failed", "",
                                         "Validation check failed.", std::move(sr.result),
                                         std::move(sr.warnings));
                }
                if (sub_cmd == "self-collision" && !singleCheckResultPassed(sub_cmd, sr.result)) {
                    const bool meets_min = !sr.result.contains("meets_min_tested_pairs") ||
                                           (sr.result["meets_min_tested_pairs"].is_boolean() &&
                                            sr.result["meets_min_tested_pairs"].get<bool>());
                    const bool meets_full = !sr.result.contains("meets_full_coverage") ||
                                            (sr.result["meets_full_coverage"].is_boolean() &&
                                             sr.result["meets_full_coverage"].get<bool>());
                    return failBatchStep(i, sub_cmd, "collision_failed", "",
                                         (!meets_min || !meets_full)
                                             ? "Self-collision coverage check failed."
                                             : "Self-collision check failed.",
                                         std::move(sr.result), std::move(sr.warnings));
                }
                if (sub_cmd == "render" && sr.result.contains("check_passed") &&
                    sr.result["check_passed"].is_boolean() &&
                    !sr.result["check_passed"].get<bool>()) {
                    return failBatchStep(i, sub_cmd, "framing_clipped", "",
                                         "Render framing check failed.", std::move(sr.result),
                                         std::move(sr.warnings));
                }
            }
            json step_entry{
                {"index", i},
                {"cmd", sub_cmd},
                {"ok", true},
                {"changed", sr.changed},
            };
            static const std::set<std::string> kKeepSummaryResultCmds = {
                "status",        "capabilities",   "tree",           "get-robot",     "get-link",
                "get-joint",     "get-materials",  "get-pose",       "get-transform", "bounds",
                "validate",      "stats",          "self-collision", "export-urdf",   "render",
                "clone-subtree", "mirror-subtree", "add-compound",
            };
            const bool is_preview =
                !sr.changed && (sub_cmd == "compute-inertia" || sub_cmd == "fit-collision");
            const bool keep_result =
                !summary || kKeepSummaryResultCmds.count(sub_cmd) > 0 || is_preview;
            if (keep_result) {
                step_entry["result"] = std::move(sr.result);
            }
            if (!sr.warnings.empty()) step_entry["warnings"] = std::move(sr.warnings);
            steps_out.push_back(std::move(step_entry));
        }
        const size_t undo_steps = finalizeUndoGroup();
        out.ok = true;
        out.changed = any_changed;
        out.result = json{{"completed", cmds.size()},
                          {"total", cmds.size()},
                          {"undo_steps", undo_steps},
                          {"steps", std::move(steps_out)}};
        return out;
    }

    // All remaining commands require a loaded robot.
    if (!ctx.robot) {
        return fail("no_robot", "No robot is loaded.");
    }

    // --- Inspection & analysis ---
    if (cmd == "tree") {
        if (auto unk = rejectUnknownKeys(args, {}, "args")) return failOp(*unk);
        out.ok = true;
        out.result = json{
            {"robot", ctx.robot->getName()},
            {"root",
             ctx.robot->getRoot() ? buildTreeNodeJson(ctx.robot->getRoot()) : json(nullptr)},
        };
        return out;
    }

    if (cmd == "get-robot") {
        if (auto unk = rejectUnknownKeys(args, {}, "args")) return failOp(*unk);
        json links = json::array();
        json joints = json::array();
        json mats = json::array();
        ctx.robot->forEveryLink(
            [&](const urdf::LinkNodePtr& l) { links.push_back(linkToJson(l)); });
        ctx.robot->forEveryJoint(
            [&](const urdf::JointNodePtr& j) { joints.push_back(jointToJson(j)); });
        for (const auto& [name, mat] : ctx.robot->getMaterials()) {
            (void)name;
            mats.push_back(materialToJson(mat));
        }
        out.ok = true;
        out.result = json{
            {"name", ctx.robot->getName()},
            {"root", ctx.robot->getRoot() ? json(ctx.robot->getRoot()->link.name) : json(nullptr)},
            {"links", std::move(links)},
            {"joints", std::move(joints)},
            {"materials", std::move(mats)},
            {"transmissions_count", ctx.robot->getTransmissions().size()},
            {"extra_xml_count", ctx.robot->getExtraXml().size()},
        };
        return out;
    }

    if (cmd == "get-link") {
        if (auto unk = rejectUnknownKeys(args, {"link"}, "args")) return failOp(*unk);
        std::string name;
        ops::OpError err;
        if (!requireString(args, "link", name, err)) return failOp(err);
        auto found = ops::findLinkStrict(*ctx.robot, name);
        if (!found.ok || !found.value) return failOp(found.error);
        out.ok = true;
        out.result = linkToJson(*found.value);
        return out;
    }

    if (cmd == "get-joint") {
        if (auto unk = rejectUnknownKeys(args, {"joint"}, "args")) return failOp(*unk);
        std::string name;
        ops::OpError err;
        if (!requireString(args, "joint", name, err)) return failOp(err);
        auto found = ops::findJointStrict(*ctx.robot, name);
        if (!found.ok || !found.value) return failOp(found.error);
        out.ok = true;
        out.result = jointToJson(*found.value);
        return out;
    }

    if (cmd == "get-materials") {
        if (auto unk = rejectUnknownKeys(args, {}, "args")) return failOp(*unk);
        json mats = json::array();
        for (const auto& [name, mat] : ctx.robot->getMaterials()) {
            (void)name;
            mats.push_back(materialToJson(mat));
        }
        out.ok = true;
        out.result = json{{"materials", std::move(mats)}};
        return out;
    }

    if (cmd == "get-pose") {
        if (auto unk = rejectUnknownKeys(args, {}, "args")) return failOp(*unk);
        json joints = json::array();
        for (const auto& e : ops::getPose(*ctx.robot)) {
            joints.push_back(json{
                {"name", e.name},
                {"type", ops::jointTypeToString(e.type)},
                {"q", numOrNull(e.q)},
                {"is_mimic", e.is_mimic},
                {"mimic_joint", e.is_mimic ? json(e.mimic_joint) : json(nullptr)},
                {"lower", e.lower ? numOrNull(*e.lower) : json(nullptr)},
                {"upper", e.upper ? numOrNull(*e.upper) : json(nullptr)},
            });
        }
        out.ok = true;
        out.result = json{{"joints", std::move(joints)}};
        return out;
    }

    if (cmd == "get-transform") {
        if (auto unk = rejectUnknownKeys(args, {"link", "joint", "links", "joints"}, "args")) {
            return failOp(*unk);
        }
        const bool has_link = args.contains("link") && !args["link"].is_null();
        const bool has_joint = args.contains("joint") && !args["joint"].is_null();
        const bool has_links = args.contains("links") && !args["links"].is_null();
        const bool has_joints = args.contains("joints") && !args["joints"].is_null();
        const bool any_single = has_link || has_joint;
        const bool any_multi = has_links || has_joints;
        if (any_single && any_multi) {
            return fail("invalid_argument",
                        "Cannot combine single 'link'/'joint' with multi-target 'links'/'joints'.");
        }
        if (!any_single && !any_multi) {
            return fail("invalid_argument",
                        "Specify one of 'link', 'joint', or multi-target 'links'/'joints'.");
        }
        ops::OpError err;
        if (any_single) {
            if (has_link == has_joint) {
                return fail("invalid_argument", "Specify exactly one of 'link' or 'joint'.");
            }
            if (has_link) {
                std::string name;
                if (!readStrictString(args["link"], name, "link", err)) return failOp(err);
                auto res = ops::getLinkTransform(*ctx.robot, name);
                if (!res.ok || !res.value) return failOp(res.error);
                out.ok = true;
                out.result = transformToJson(*res.value);
                out.result["target_type"] = "link";
                out.result["target"] = name;
                return out;
            }
            std::string name;
            if (!readStrictString(args["joint"], name, "joint", err)) return failOp(err);
            auto res = ops::getJointTransform(*ctx.robot, name);
            if (!res.ok || !res.value) return failOp(res.error);
            out.ok = true;
            out.result = transformToJson(*res.value);
            out.result["target_type"] = "joint";
            out.result["target"] = name;
            return out;
        }

        json multi_result = json::object();
        auto collectTransforms = [&](const char* key, const char* kind_label,
                                     auto getter) -> std::optional<ops::OpError> {
            if (!args[key].is_array() || args[key].empty()) {
                return ops::OpError{
                    "invalid_argument", key,
                    fmt::format("'{}' must be a non-empty array of {} names.", key, kind_label)};
            }
            json out_map = json::object();
            for (size_t i = 0; i < args[key].size(); ++i) {
                std::string name;
                const std::string field = fmt::format("{}[{}]", key, i);
                if (!readStrictString(args[key][i], name, field, err)) return err;
                auto res = getter(*ctx.robot, name);
                if (!res.ok || !res.value) {
                    ops::OpError mapped = res.error;
                    mapped.field = field;
                    return mapped;
                }
                out_map[name] = transformToJson(*res.value);
            }
            multi_result[key] = std::move(out_map);
            return std::nullopt;
        };
        if (has_links) {
            if (auto e = collectTransforms("links", "link", ops::getLinkTransform)) {
                return failOp(*e);
            }
        }
        if (has_joints) {
            if (auto e = collectTransforms("joints", "joint", ops::getJointTransform)) {
                return failOp(*e);
            }
        }
        out.ok = true;
        out.result = std::move(multi_result);
        return out;
    }

    if (cmd == "bounds") {
        if (auto unk = rejectUnknownKeys(args, {"link"}, "args")) return failOp(*unk);
        std::optional<std::string> link_name;
        if (args.contains("link") && !args["link"].is_null()) {
            std::string name;
            ops::OpError err;
            if (!readStrictString(args["link"], name, "link", err)) return failOp(err);
            link_name = std::move(name);
        }
        auto res = ops::computeBounds(*ctx.robot, link_name);
        if (!res.ok || !res.value) return failOp(res.error);
        out.ok = true;
        out.result = boundsToJson(*res.value);
        return out;
    }

    if (cmd == "validate") {
        if (auto unk = rejectUnknownKeys(args, {"strict"}, "args")) return failOp(*unk);
        bool strict = false;
        ops::OpError err;
        if (args.contains("strict") && !readStrictBool(args["strict"], strict, "strict", err)) {
            return failOp(err);
        }
        const auto msgs = ctx.robot->validate();
        size_t errors = 0;
        size_t warnings = 0;
        json list = json::array();
        for (const auto& m : msgs) {
            const bool is_err = (m.level == urdf::ValidationMessage::kError);
            if (is_err) {
                ++errors;
            } else {
                ++warnings;
            }
            list.push_back(json{{"level", is_err ? "error" : "warning"}, {"message", m.message}});
        }
        out.ok = true;
        out.result = json{
            {"valid", errors == 0 && (!strict || warnings == 0)},
            {"strict", strict},
            {"errors", errors},
            {"warnings", warnings},
            {"messages", std::move(list)},
        };
        return out;
    }

    if (cmd == "stats") {
        if (auto unk = rejectUnknownKeys(args, {}, "args")) return failOp(*unk);
        const urdf::RobotStats st = urdf::computeRobotStats(*ctx.robot);
        const urdf::Robot::CenterOfMass com = ctx.robot->computeCenterOfMass();
        out.ok = true;
        out.result = json{
            {"robot", ctx.robot->getName()},
            {"links", st.link_count},
            {"joints", st.joint_count},
            {"dof", st.dof_count},
            {"total_mass", numOrNull(st.total_mass)},
            {"center_of_mass", com.total_mass > 0.0F ? vec3ToJson(com.position) : json(nullptr)},
            {"has_bounds", st.has_bounds},
            {"bounds_min", st.has_bounds ? vec3ToJson(st.bounds_min) : json(nullptr)},
            {"bounds_max", st.has_bounds ? vec3ToJson(st.bounds_max) : json(nullptr)},
            {"bounds_size", st.has_bounds ? vec3ToJson(st.bounds_size) : json(nullptr)},
            {"skipped_geometries", st.skipped_geometries},
        };
        return out;
    }

    if (cmd == "self-collision") {
        if (auto unk =
                rejectUnknownKeys(args, {"min_tested_pairs", "require_full_coverage"}, "args")) {
            return failOp(*unk);
        }
        std::optional<size_t> min_tested_pairs;
        bool require_full_coverage = false;
        ops::OpError err;
        if (args.contains("min_tested_pairs")) {
            size_t min_p = 0;
            if (!readStrictSize(args["min_tested_pairs"], min_p, "min_tested_pairs", err)) {
                return failOp(err);
            }
            min_tested_pairs = min_p;
        }
        if (!readOptBool(args, "require_full_coverage", require_full_coverage, err)) {
            return failOp(err);
        }
        const urdf::SelfCollisionReport rep = urdf::detectSelfCollisionsDetailed(*ctx.robot);
        const size_t links_without_collision = (rep.total_links >= rep.links_with_collision)
                                                   ? (rep.total_links - rep.links_with_collision)
                                                   : 0;
        const bool full_coverage = (links_without_collision == 0) &&
                                   (rep.tested_pairs == rep.eligible_pairs) &&
                                   rep.skipped_geometries.empty();
        const bool meets_min_tested_pairs =
            !min_tested_pairs || rep.tested_pairs >= *min_tested_pairs;
        const bool meets_full_coverage = !require_full_coverage || full_coverage;
        if (rep.eligible_pairs == 0) {
            out.warnings.push_back("No non-adjacent link pairs exist to test for self-collision.");
        }
        json pairs = json::array();
        json contacts = json::array();
        for (const auto& p : rep.pairs) {
            const std::string name_a = p.link_a ? p.link_a->link.name : "";
            const std::string name_b = p.link_b ? p.link_b->link.name : "";
            pairs.push_back(json::array({name_a, name_b}));
            contacts.push_back({
                {"link_a", name_a},
                {"link_b", name_b},
                {"collision_index_a", p.collision_index_a},
                {"collision_index_b", p.collision_index_b},
                {"penetration_depth", p.penetration_depth},
                {"normal", vec3ToJson(p.normal)},
                {"contact_point", vec3ToJson(p.contact_point)},
            });
        }
        out.ok = true;
        out.result = json{
            {"collision_free", rep.pairs.empty() && rep.skipped_geometries.empty()},
            {"complete", rep.skipped_geometries.empty()},
            {"meets_min_tested_pairs", meets_min_tested_pairs},
            {"meets_full_coverage", meets_full_coverage},
            {"algorithm", "obb_sphere_sat"},
            {"count", rep.pairs.size()},
            {"pairs", std::move(pairs)},
            {"contacts", std::move(contacts)},
            {"skipped_geometries", rep.skipped_geometries},
            {"coverage",
             {{"total_links", rep.total_links},
              {"links_with_collision", rep.links_with_collision},
              {"links_without_collision", links_without_collision},
              {"links_without_collision_names", rep.links_without_collision_names},
              {"collision_geometries", rep.collision_geometries},
              {"candidate_pairs", rep.candidate_pairs},
              {"eligible_pairs", rep.eligible_pairs},
              {"tested_pairs", rep.tested_pairs},
              {"excluded_adjacent_pairs", rep.excluded_adjacent_pairs},
              {"full_coverage", full_coverage}}},
        };
        if (min_tested_pairs) {
            out.result["min_tested_pairs"] = *min_tested_pairs;
        }
        if (require_full_coverage) {
            out.result["require_full_coverage"] = true;
        }
        return out;
    }

    if (cmd == "export-urdf") {
        if (auto unk = rejectUnknownKeys(args, {"target_dir"}, "args")) return failOp(*unk);
        std::string target_dir;
        ops::OpError err;
        if (args.contains("target_dir") && !args["target_dir"].is_null() &&
            !readStrictString(args["target_dir"], target_dir, "target_dir", err)) {
            return failOp(err);
        }
        out.ok = true;
        out.result = json{{"xml", urdf::exportRobotToString(*ctx.robot, target_dir)}};
        return out;
    }

    // --- Mutations ---
    if (cmd == "rename-robot") {
        if (auto unk = rejectUnknownKeys(args, {"name"}, "args")) return failOp(*unk);
        std::string name;
        ops::OpError err;
        if (!requireString(args, "name", name, err)) return failOp(err);
        auto res = ops::renameRobot(ctx, name);
        if (!res.ok) return failOp(res.error);
        if (res.changed && hooks.on_mutated) hooks.on_mutated();
        out.ok = true;
        out.changed = res.changed;
        out.result = json{{"name", ctx.robot->getName()}};
        return out;
    }

    if (cmd == "add-joint") {
        if (auto unk =
                rejectUnknownKeys(args,
                                  {"parent", "name", "child_link", "type", "origin", "axis",
                                   "limit", "dynamics", "mimic", "calibration", "safety_controller",
                                   "child_inertial", "child_visuals", "child_collisions"},
                                  "args")) {
            return failOp(*unk);
        }
        ops::AddJointSpec spec;
        ops::OpError err;
        if (!requireString(args, "parent", spec.parent_link, err) ||
            !requireString(args, "name", spec.joint_name, err) ||
            !requireString(args, "child_link", spec.child_link, err)) {
            return failOp(err);
        }
        if (args.contains("type")) {
            std::string type_str;
            if (!readStrictString(args["type"], type_str, "type", err)) return failOp(err);
            auto parsed = ops::parseJointType(type_str);
            if (!parsed) {
                return fail("invalid_argument",
                            fmt::format("Unsupported joint type '{}'.", type_str), "type");
            }
            spec.type = *parsed;
        }
        const bool allow_null_pos_limits = (spec.type == urdf::Joint::kContinuous);
        auto parseLimit = [allow_null_pos_limits](const json& v, urdf::Limit& lim_out,
                                                  const std::string& f, ops::OpError& e) {
            return readLimitWithNullPolicy(v, lim_out, f, allow_null_pos_limits, e);
        };
        if (!readOptNullable(args, "origin", "origin", spec.origin, urdf::Origin{}, readOrigin,
                             err) ||
            !readOptNullable(args, "axis", "axis", spec.axis, urdf::Axis{}, readAxis, err) ||
            !readOptNullable(args, "limit", "limit", spec.limit,
                             urdf::Limit(0.0F, 0.0F, 0.0F, 0.0F), parseLimit, err) ||
            !readOptNullable(args, "dynamics", "dynamics", spec.dynamics, urdf::Dynamics{},
                             readDynamics, err) ||
            !readOptNullable(args, "mimic", "mimic", spec.mimic, urdf::Mimic{}, readMimic, err) ||
            !readOptNullable(args, "calibration", "calibration", spec.calibration,
                             urdf::Calibration{}, readCalibration, err) ||
            !readOptNullable(args, "safety_controller", "safety_controller", spec.safety_controller,
                             urdf::SafetyController{}, readSafetyController, err) ||
            !readOptNullable(args, "child_inertial", "child_inertial", spec.child_inertial,
                             urdf::Inertial{}, readInertial, err)) {
            return failOp(err);
        }
        if (args.contains("child_visuals")) {
            if (!args["child_visuals"].is_array()) {
                return fail("invalid_argument", "'child_visuals' must be a JSON array.",
                            "child_visuals");
            }
            for (size_t i = 0; i < args["child_visuals"].size(); ++i) {
                urdf::Visual v;
                if (!readVisualFull(args["child_visuals"][i], v,
                                    fmt::format("child_visuals[{}]", i), err)) {
                    return failOp(err);
                }
                spec.child_visuals.push_back(std::move(v));
            }
        }
        if (args.contains("child_collisions")) {
            if (!args["child_collisions"].is_array()) {
                return fail("invalid_argument", "'child_collisions' must be a JSON array.",
                            "child_collisions");
            }
            for (size_t i = 0; i < args["child_collisions"].size(); ++i) {
                urdf::Collision c;
                if (!readCollisionFull(args["child_collisions"][i], c,
                                       fmt::format("child_collisions[{}]", i), err)) {
                    return failOp(err);
                }
                spec.child_collisions.push_back(std::move(c));
            }
        }

        auto res = ops::addJoint(ctx, spec);
        if (!res.ok || !res.value) {
            ops::OpError mapped = res.error;
            if (mapped.field == "joint_name") {
                mapped.field = "name";
            } else if (mapped.field == "parent_link") {
                mapped.field = "parent";
            } else if (mapped.field.rfind("child.inertial", 0) == 0) {
                mapped.field.replace(0, 14, "child_inertial");
            } else if (mapped.field.rfind("child.visuals", 0) == 0) {
                mapped.field.replace(0, 13, "child_visuals");
            } else if (mapped.field.rfind("child.collisions", 0) == 0) {
                mapped.field.replace(0, 16, "child_collisions");
            }
            return failOp(mapped);
        }
        if (res.changed && hooks.on_mutated) hooks.on_mutated();
        out.ok = true;
        out.changed = res.changed;
        out.warnings = std::move(res.warnings);
        out.result = json{{"joint", res.value->joint_name}, {"child_link", res.value->child_link}};
        return out;
    }

    if (cmd == "delete-link" || cmd == "delete-joint") {
        const char* key = (cmd == "delete-link") ? "link" : "joint";
        if (auto unk = rejectUnknownKeys(args, {key}, "args")) return failOp(*unk);
        std::string name;
        ops::OpError err;
        if (!requireString(args, key, name, err)) return failOp(err);
        auto res =
            (cmd == "delete-link") ? ops::deleteLink(ctx, name) : ops::deleteJoint(ctx, name);
        if (!res.ok || !res.value) return failOp(res.error);
        if (res.changed && hooks.on_mutated) hooks.on_mutated();
        out.ok = true;
        out.changed = res.changed;
        out.warnings = std::move(res.warnings);
        out.result = json{{"root_joint", res.value->root_joint},
                          {"deleted_links", res.value->deleted_links},
                          {"deleted_joints", res.value->deleted_joints}};
        return out;
    }

    if (cmd == "reparent-joint") {
        if (auto unk =
                rejectUnknownKeys(args, {"joint", "parent", "preserve_world_transform"}, "args")) {
            return failOp(*unk);
        }
        std::string jname;
        std::string pname;
        bool preserve_world = false;
        ops::OpError err;
        if (!requireString(args, "joint", jname, err) ||
            !requireString(args, "parent", pname, err) ||
            !readOptBool(args, "preserve_world_transform", preserve_world, err)) {
            return failOp(err);
        }
        auto res = ops::reparentJoint(ctx, jname, pname, preserve_world);
        if (!res.ok) return failOp(res.error);
        if (res.changed && hooks.on_mutated) hooks.on_mutated();
        out.ok = true;
        out.changed = res.changed;
        out.result = json{{"joint", jname}, {"parent", pname}};
        return out;
    }

    if (cmd == "rename-link" || cmd == "rename-joint" || cmd == "material-rename") {
        if (auto unk = rejectUnknownKeys(args, {"old_name", "new_name"}, "args")) {
            return failOp(*unk);
        }
        std::string old_name;
        std::string new_name;
        ops::OpError err;
        if (!requireString(args, "old_name", old_name, err) ||
            !requireString(args, "new_name", new_name, err)) {
            return failOp(err);
        }
        auto res = (cmd == "rename-link")    ? ops::renameLink(ctx, old_name, new_name)
                   : (cmd == "rename-joint") ? ops::renameJoint(ctx, old_name, new_name)
                                             : ops::renameMaterial(ctx, old_name, new_name);
        if (!res.ok) return failOp(res.error);
        if (res.changed && hooks.on_mutated) hooks.on_mutated();
        out.ok = true;
        out.changed = res.changed;
        out.warnings = std::move(res.warnings);
        out.result = json{{"old_name", old_name}, {"new_name", new_name}};
        return out;
    }

    if (cmd == "clone-subtree") {
        if (auto unk = rejectUnknownKeys(args, {"link", "find", "replace", "origin"}, "args")) {
            return failOp(*unk);
        }
        std::string link_name;
        ops::OpError err;
        if (!requireString(args, "link", link_name, err)) return failOp(err);
        urdf::CloneOptions opts;
        if ((args.contains("find") && !args["find"].is_null() &&
             !readStrictString(args["find"], opts.find_str, "find", err)) ||
            (args.contains("replace") && !args["replace"].is_null() &&
             !readStrictString(args["replace"], opts.replace_str, "replace", err))) {
            return failOp(err);
        }
        if (args.contains("origin") && !args["origin"].is_null()) {
            urdf::Origin origin;
            if (!readOrigin(args["origin"], origin, "origin", err)) return failOp(err);
            opts.root_origin = origin;
        }
        auto res = ops::cloneSubtree(ctx, link_name, opts);
        if (!res.ok || !res.value) return failOp(res.error);
        if (res.changed && hooks.on_mutated) hooks.on_mutated();
        out.ok = true;
        out.changed = res.changed;
        out.result = subtreeResultToJson(*res.value, /*include_joint_axes=*/false);
        return out;
    }

    if (cmd == "mirror-subtree") {
        if (auto unk = rejectUnknownKeys(
                args, {"link", "axis", "find", "replace", "mirror_mesh_scale"}, "args")) {
            return failOp(*unk);
        }
        std::string link_name;
        ops::OpError err;
        if (!requireString(args, "link", link_name, err)) return failOp(err);
        urdf::MirrorOptions opts;
        if (args.contains("axis")) {
            std::string ax;
            if (!readStrictString(args["axis"], ax, "axis", err)) return failOp(err);
            if (ax == "x" || ax == "X") {
                opts.axis = urdf::MirrorAxis::kX;
            } else if (ax == "y" || ax == "Y") {
                opts.axis = urdf::MirrorAxis::kY;
            } else if (ax == "z" || ax == "Z") {
                opts.axis = urdf::MirrorAxis::kZ;
            } else {
                return fail("invalid_argument", "Mirror 'axis' must be 'x', 'y', or 'z'.", "axis");
            }
        }
        if ((args.contains("find") && !args["find"].is_null() &&
             !readStrictString(args["find"], opts.find_str, "find", err)) ||
            (args.contains("replace") && !args["replace"].is_null() &&
             !readStrictString(args["replace"], opts.replace_str, "replace", err)) ||
            !readOptBool(args, "mirror_mesh_scale", opts.mirror_mesh_scale, err)) {
            return failOp(err);
        }
        auto res = ops::mirrorSubtree(ctx, link_name, opts);
        if (!res.ok || !res.value) return failOp(res.error);
        if (res.changed && hooks.on_mutated) hooks.on_mutated();
        out.ok = true;
        out.changed = res.changed;
        out.result = subtreeResultToJson(*res.value, /*include_joint_axes=*/true);
        return out;
    }

    if (cmd == "update-link") {
        if (auto unk = rejectUnknownKeys(args, {"link", "patch"}, "args")) return failOp(*unk);
        std::string link_name;
        ops::OpError err;
        if (!requireString(args, "link", link_name, err)) return failOp(err);
        if (!args.contains("patch") || !args["patch"].is_object()) {
            return fail("invalid_argument", "Missing required JSON object 'patch'.", "patch");
        }
        const json& p = args["patch"];
        if (auto unk = rejectUnknownKeys(p, {"inertial", "visuals", "collisions"}, "patch")) {
            return failOp(*unk);
        }
        ops::LinkPatch patch;
        if (p.contains("inertial")) {
            if (p["inertial"].is_null()) {
                patch.inertial = ops::OptionalPatch<ops::InertialPatch>::Clear();
            } else {
                if (auto unk = rejectUnknownKeys(p["inertial"], {"origin", "mass", "inertia"},
                                                 "patch.inertial")) {
                    return failOp(*unk);
                }
                ops::InertialPatch ip;
                if (p["inertial"].contains("origin")) {
                    urdf::Origin o;
                    if (!readOrigin(p["inertial"]["origin"], o, "patch.inertial.origin", err)) {
                        return failOp(err);
                    }
                    ip.origin = o;
                }
                if (p["inertial"].contains("mass")) {
                    float m = 0.0F;
                    if (!readStrictFloat(p["inertial"]["mass"], m, "patch.inertial.mass", err)) {
                        return failOp(err);
                    }
                    ip.mass = m;
                }
                if (p["inertial"].contains("inertia")) {
                    urdf::Inertia in(0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F);
                    if (!readInertia(p["inertial"]["inertia"], in, "patch.inertial.inertia", err)) {
                        return failOp(err);
                    }
                    ip.inertia = in;
                }
                patch.inertial = ops::OptionalPatch<ops::InertialPatch>::Set(ip);
            }
        }
        auto parseGeomPatchOps = [&](const char* key, const char* label, auto& dest_vec,
                                     bool allow_material) -> std::optional<ops::OpError> {
            using OpT = typename std::decay_t<decltype(dest_vec)>::value_type;
            if (!p.contains(key)) return std::nullopt;
            if (!p[key].is_array()) {
                return ops::OpError{"invalid_argument", std::string("patch.") + key,
                                    fmt::format("'patch.{}' must be an array.", key)};
            }
            const std::set<std::string> allowed =
                allow_material
                    ? std::set<std::string>{"op", "index", "name", "origin", "geometry", "material"}
                    : std::set<std::string>{"op", "index", "name", "origin", "geometry"};
            for (size_t i = 0; i < p[key].size(); ++i) {
                const json& item = p[key][i];
                const std::string fp = fmt::format("patch.{}[{}]", key, i);
                if (auto unk = rejectUnknownKeys(item, allowed, fp)) return unk;
                std::string op_str;
                if (!requireString(item, "op", op_str, err, fp + ".op")) {
                    return ops::OpError{"invalid_argument", fp + ".op",
                                        fmt::format("{} op requires string 'op' "
                                                    "(append|update|remove).",
                                                    label)};
                }
                OpT op_out;
                if (op_str == "append") {
                    op_out.kind = OpT::Kind::kAppend;
                    if (item.contains("index")) {
                        return ops::OpError{
                            "invalid_argument", fp + ".index",
                            fmt::format("{} append does not accept 'index'.", label)};
                    }
                } else if (op_str == "update") {
                    op_out.kind = OpT::Kind::kUpdate;
                } else if (op_str == "remove") {
                    op_out.kind = OpT::Kind::kRemove;
                    if (auto unk_rm = rejectUnknownKeys(item, {"op", "index"}, fp)) return unk_rm;
                } else {
                    return ops::OpError{"invalid_argument", fp + ".op",
                                        fmt::format("Unknown {} op '{}'. Use append, update, or "
                                                    "remove.",
                                                    label, op_str)};
                }
                if (op_out.kind != OpT::Kind::kAppend) {
                    if (!item.contains("index") ||
                        !readStrictSize(item["index"], op_out.index, fp + ".index", err)) {
                        return err.code.empty()
                                   ? ops::OpError{"invalid_argument", fp + ".index",
                                                  fmt::format("{} update/remove requires 'index'.",
                                                              label)}
                                   : err;
                    }
                }
                if (!readOptionalPatch(item, "name", fp + ".name", op_out.name, std::string{},
                                       readStrictString, err) ||
                    !readOptionalPatch(item, "origin", fp + ".origin", op_out.origin,
                                       urdf::Origin{}, readOrigin, err)) {
                    return err;
                }
                if (item.contains("geometry")) {
                    urdf::Geometry g;
                    if (!readGeometry(item["geometry"], g, fp + ".geometry", err)) return err;
                    op_out.geometry = std::move(g);
                }
                if constexpr (std::is_same_v<OpT, ops::VisualPatchOp>) {
                    if (!readOptionalPatch(item, "material", fp + ".material", op_out.material_name,
                                           std::string{}, readStrictString, err)) {
                        return err;
                    }
                }
                dest_vec.push_back(std::move(op_out));
            }
            return std::nullopt;
        };
        if (auto perr = parseGeomPatchOps("visuals", "Visual", patch.visuals, true)) {
            return failOp(*perr);
        }
        if (auto perr = parseGeomPatchOps("collisions", "Collision", patch.collisions, false)) {
            return failOp(*perr);
        }

        auto res = ops::updateLink(ctx, link_name, patch);
        if (!res.ok) return failOp(res.error);
        if (res.changed && hooks.on_mutated) hooks.on_mutated();
        auto updated = ops::findLinkStrict(*ctx.robot, link_name);
        out.ok = true;
        out.changed = res.changed;
        out.result =
            (updated.ok && updated.value) ? linkToJson(*updated.value) : json{{"link", link_name}};
        return out;
    }

    if (cmd == "update-joint") {
        if (auto unk = rejectUnknownKeys(args, {"joint", "patch"}, "args")) return failOp(*unk);
        std::string joint_name;
        ops::OpError err;
        if (!requireString(args, "joint", joint_name, err)) return failOp(err);
        if (!args.contains("patch") || !args["patch"].is_object()) {
            return fail("invalid_argument", "Missing required JSON object 'patch'.", "patch");
        }
        const json& p = args["patch"];
        if (auto unk = rejectUnknownKeys(p,
                                         {"type", "origin", "axis", "limit", "dynamics", "mimic",
                                          "calibration", "safety_controller"},
                                         "patch")) {
            return failOp(*unk);
        }
        ops::JointPatch patch;
        if (p.contains("type")) {
            std::string type_str;
            if (!readStrictString(p["type"], type_str, "patch.type", err)) return failOp(err);
            auto parsed = ops::parseJointType(type_str);
            if (!parsed) {
                return fail("invalid_argument",
                            fmt::format("Unsupported joint type '{}'.", type_str), "patch.type");
            }
            patch.type = parsed;
        }
        urdf::Joint::Type effective_type = urdf::Joint::kFixed;
        if (patch.type) {
            effective_type = *patch.type;
        } else if (auto existing = ops::findJointStrict(*ctx.robot, joint_name);
                   existing.ok && existing.value) {
            effective_type = (*existing.value)->joint.type;
        }
        const bool allow_null_pos_limits = (effective_type == urdf::Joint::kContinuous);
        auto parseLimit = [allow_null_pos_limits](const json& v, urdf::Limit& lim_out,
                                                  const std::string& f, ops::OpError& e) {
            return readLimitWithNullPolicy(v, lim_out, f, allow_null_pos_limits, e);
        };
        if (!readOptionalPatch(p, "origin", "patch.origin", patch.origin, urdf::Origin{},
                               readOrigin, err) ||
            !readOptionalPatch(p, "axis", "patch.axis", patch.axis, urdf::Axis{}, readAxis, err) ||
            !readOptionalPatch(p, "limit", "patch.limit", patch.limit,
                               urdf::Limit(0.0F, 0.0F, 0.0F, 0.0F), parseLimit, err) ||
            !readOptionalPatch(p, "dynamics", "patch.dynamics", patch.dynamics, urdf::Dynamics{},
                               readDynamics, err) ||
            !readOptionalPatch(p, "mimic", "patch.mimic", patch.mimic, urdf::Mimic{}, readMimic,
                               err) ||
            !readOptionalPatch(p, "calibration", "patch.calibration", patch.calibration,
                               urdf::Calibration{}, readCalibration, err) ||
            !readOptionalPatch(p, "safety_controller", "patch.safety_controller",
                               patch.safety_controller, urdf::SafetyController{},
                               readSafetyController, err)) {
            return failOp(err);
        }

        auto res = ops::updateJoint(ctx, joint_name, patch);
        if (!res.ok) return failOp(res.error);
        if (res.changed && hooks.on_mutated) hooks.on_mutated();
        auto updated = ops::findJointStrict(*ctx.robot, joint_name);
        out.ok = true;
        out.changed = res.changed;
        out.result = (updated.ok && updated.value) ? jointToJson(*updated.value)
                                                   : json{{"joint", joint_name}};
        return out;
    }

    if (cmd == "compute-inertia") {
        if (auto unk = rejectUnknownKeys(
                args,
                {"link", "from", "index", "indices", "all", "mass", "mass_fractions", "apply"},
                "args")) {
            return failOp(*unk);
        }
        std::string link_name;
        std::string from = "visual";
        size_t single_index = 0;
        bool all = false;
        float mass = 1.0F;
        bool apply = false;
        ops::OpError err;
        if (!requireString(args, "link", link_name, err) ||
            !readOptString(args, "from", from, err) ||
            !readOptSize(args, "index", single_index, err) || !readOptBool(args, "all", all, err) ||
            !readOptBool(args, "apply", apply, err)) {
            return failOp(err);
        }
        if (from != "visual" && from != "collision") {
            return fail("invalid_argument", "'from' must be 'visual' or 'collision'.", "from");
        }
        const bool has_index = args.contains("index");
        const bool has_indices = args.contains("indices");
        if ((all && (has_index || has_indices)) || (has_index && has_indices)) {
            return fail("invalid_argument",
                        "Specify at most one of 'index', 'indices', or 'all=true'.", "indices");
        }
        if (!args.contains("mass") || !readStrictFloat(args["mass"], mass, "mass", err)) {
            return failOp(err.code.empty()
                              ? ops::OpError{"invalid_argument", "mass",
                                             "Missing required positive numeric field 'mass'."}
                              : err);
        }

        std::vector<size_t> indices;
        if (all) {
            auto found = ops::findLinkStrict(*ctx.robot, link_name);
            if (!found.value) return failOp(found.error);
            const size_t n = (from == "visual") ? (*found.value)->link.visual.size()
                                                : (*found.value)->link.collision.size();
            if (n == 0) {
                return fail("out_of_range",
                            fmt::format("Link '{}' has no {} geometries.", link_name, from), "all");
            }
            indices.reserve(n);
            for (size_t i = 0; i < n; ++i) indices.push_back(i);
        } else if (has_indices) {
            if (!args["indices"].is_array() || args["indices"].empty()) {
                return fail("invalid_argument",
                            "'indices' must be a non-empty array of unsigned integers.", "indices");
            }
            indices.reserve(args["indices"].size());
            for (size_t i = 0; i < args["indices"].size(); ++i) {
                size_t idx = 0;
                if (!readStrictSize(args["indices"][i], idx, fmt::format("indices[{}]", i), err)) {
                    return failOp(err);
                }
                indices.push_back(idx);
            }
        } else {
            indices.push_back(single_index);
        }

        std::vector<float> mass_fractions;
        if (args.contains("mass_fractions")) {
            if (!args["mass_fractions"].is_array() || args["mass_fractions"].empty()) {
                return fail("invalid_argument",
                            "'mass_fractions' must be a non-empty array of positive numbers.",
                            "mass_fractions");
            }
            mass_fractions.reserve(args["mass_fractions"].size());
            for (size_t i = 0; i < args["mass_fractions"].size(); ++i) {
                float f = 0.0F;
                if (!readStrictFloat(args["mass_fractions"][i], f,
                                     fmt::format("mass_fractions[{}]", i), err)) {
                    return failOp(err);
                }
                mass_fractions.push_back(f);
            }
        }

        auto res = ops::computeLinkInertia(ctx, link_name, from == "visual", indices, mass, apply,
                                           mass_fractions);
        if (!res.ok || !res.value) {
            ops::OpError mapped = res.error;
            if (!has_indices && !all && mapped.field == "indices[0]") {
                mapped.field = "index";
            } else if (all && mapped.field.rfind("indices[", 0) == 0) {
                mapped.field = "all";
            }
            return failOp(mapped);
        }
        if (res.changed && hooks.on_mutated) hooks.on_mutated();
        urdf::Inertial proposed;
        proposed.origin = urdf::Origin(res.value->inertial.center_of_mass, Vector3Zero());
        proposed.mass = res.value->mass;
        proposed.inertia = res.value->inertial.inertia;
        out.ok = true;
        out.changed = res.changed;
        out.warnings = std::move(res.warnings);
        const char* assumptions =
            (res.value->inertial.has_overlap && res.value->inertial.overlap_is_approximate)
                ? "possible_overlapping_solids_obb_bound_additive_approximation"
                : (res.value->inertial.has_overlap
                       ? "overlapping_solids_additive_approximation_double_counts_overlap"
                       : (res.value->used_indices.size() > 1
                              ? "non_overlapping_uniform_solids_combined_via_parallel_axis"
                              : "uniform_density_closed_solid_in_link_frame"));
        json overlap_pairs_json = json::array();
        for (const auto& op : res.value->overlapping_pairs) {
            overlap_pairs_json.push_back(json{{"indices", json::array({op.first, op.second})},
                                              {"approximate", op.approximate}});
        }
        out.result = json{
            {"applied", res.value->applied},
            {"used_indices", res.value->used_indices},
            {"weighting", res.value->weighting},
            {"overlap_detected", res.value->inertial.has_overlap},
            {"overlap_is_approximate", res.value->inertial.overlap_is_approximate},
            {"overlapping_pairs", std::move(overlap_pairs_json)},
            {"volume", numOrNull(res.value->inertial.volume)},
            {"assumptions", assumptions},
            {"inertial", inertialToJson(proposed)},
        };
        return out;
    }

    if (cmd == "fit-collision") {
        if (auto unk = rejectUnknownKeys(
                args, {"link", "visual_index", "shape", "apply", "replace_index"}, "args")) {
            return failOp(*unk);
        }
        std::string link_name;
        size_t visual_index = 0;
        std::string shape_str = "box";
        bool apply = false;
        std::optional<size_t> replace_index;
        ops::OpError err;
        if (!requireString(args, "link", link_name, err) ||
            !readOptSize(args, "visual_index", visual_index, err) ||
            !readOptString(args, "shape", shape_str, err) ||
            !readOptBool(args, "apply", apply, err)) {
            return failOp(err);
        }
        urdf::FitCollisionShape shape = urdf::FitCollisionShape::kBoundingBox;
        if (shape_str == "copy") {
            shape = urdf::FitCollisionShape::kCopyVisual;
        } else if (shape_str == "box") {
            shape = urdf::FitCollisionShape::kBoundingBox;
        } else if (shape_str == "cylinder") {
            shape = urdf::FitCollisionShape::kBoundingCylinder;
        } else if (shape_str == "sphere") {
            shape = urdf::FitCollisionShape::kBoundingSphere;
        } else {
            return fail("invalid_argument", "'shape' must be copy, box, cylinder, or sphere.",
                        "shape");
        }
        if (args.contains("replace_index") && !args["replace_index"].is_null()) {
            size_t ridx = 0;
            if (!readStrictSize(args["replace_index"], ridx, "replace_index", err)) {
                return failOp(err);
            }
            replace_index = ridx;
        }
        auto res = ops::fitLinkCollision(ctx, link_name, visual_index, shape, apply, replace_index);
        if (!res.ok || !res.value) return failOp(res.error);
        if (res.changed && hooks.on_mutated) hooks.on_mutated();
        out.ok = true;
        out.changed = res.changed;
        out.result = json{
            {"applied", res.value->applied},
            {"collision_index",
             res.value->collision_index ? json(*res.value->collision_index) : json(nullptr)},
            {"collision", collisionToJson(res.value->collision)},
        };
        return out;
    }

    if (cmd == "add-compound") {
        if (auto unk = rejectUnknownKeys(
                args, {"link", "target", "shape", "origin", "material", "name_prefix"}, "args")) {
            return failOp(*unk);
        }
        std::string link_name;
        std::string target = "visual";
        std::optional<urdf::Origin> origin;
        std::optional<std::string> material;
        std::string name_prefix;
        ops::OpError err;
        if (!requireString(args, "link", link_name, err) ||
            !readOptString(args, "target", target, err) ||
            !readOptNullable(args, "origin", "origin", origin, urdf::Origin{}, readOrigin, err) ||
            !readOptNullable(args, "material", "material", material, std::string{},
                             readStrictString, err) ||
            !readOptString(args, "name_prefix", name_prefix, err)) {
            return failOp(err);
        }
        if (!args.contains("shape") || !args["shape"].is_object()) {
            return fail("invalid_argument", "'shape' must be a JSON object.", "shape");
        }
        const json& shape_json = args["shape"];
        std::string shape_type;
        if (!requireString(shape_json, "type", shape_type, err)) {
            err.field = "shape." + err.field;
            return failOp(err);
        }

        ops::CompoundShapeSpec spec;
        if (shape_type == "capsule") {
            if (auto unk = rejectUnknownKeys(shape_json, {"type", "radius", "length"}, "shape")) {
                return failOp(*unk);
            }
            spec.kind = ops::CompoundShapeSpec::Kind::kCapsule;
            if (!shape_json.contains("radius") ||
                !readStrictFloat(shape_json["radius"], spec.radius, "shape.radius", err) ||
                !shape_json.contains("length") ||
                !readStrictFloat(shape_json["length"], spec.length, "shape.length", err)) {
                if (err.code.empty()) {
                    return fail("invalid_argument", "Capsule shape requires 'radius' and 'length'.",
                                "shape");
                }
                return failOp(err);
            }
        } else if (shape_type == "rounded_box") {
            if (auto unk = rejectUnknownKeys(shape_json, {"type", "size", "radius"}, "shape")) {
                return failOp(*unk);
            }
            spec.kind = ops::CompoundShapeSpec::Kind::kRoundedBox;
            if (!shape_json.contains("size") ||
                !readVec3(shape_json["size"], spec.size, "shape.size", err) ||
                !shape_json.contains("radius") ||
                !readStrictFloat(shape_json["radius"], spec.radius, "shape.radius", err)) {
                if (err.code.empty()) {
                    return fail("invalid_argument",
                                "Rounded box shape requires 'size' and 'radius'.", "shape");
                }
                return failOp(err);
            }
        } else if (shape_type == "label") {
            if (auto unk = rejectUnknownKeys(
                    shape_json, {"type", "text", "height", "thickness", "stroke_width", "align"},
                    "shape")) {
                return failOp(*unk);
            }
            spec.kind = ops::CompoundShapeSpec::Kind::kLabel;
            if (!requireString(shape_json, "text", spec.text, err)) {
                err.field = "shape." + err.field;
                return failOp(err);
            }
            if (!readOptFloat(shape_json, "height", spec.height, "shape", err) ||
                !readOptFloat(shape_json, "thickness", spec.thickness, "shape", err) ||
                !readOptString(shape_json, "align", spec.align, err)) {
                if (err.field == "align") err.field = "shape.align";
                return failOp(err);
            }
            if (shape_json.contains("stroke_width")) {
                float sw = 0.0F;
                if (!readStrictFloat(shape_json["stroke_width"], sw, "shape.stroke_width", err)) {
                    return failOp(err);
                }
                spec.stroke_width = sw;
            }
        } else if (shape_type == "tapered_cylinder") {
            if (auto unk = rejectUnknownKeys(
                    shape_json, {"type", "bottom_radius", "top_radius", "length", "segments"},
                    "shape")) {
                return failOp(*unk);
            }
            spec.kind = ops::CompoundShapeSpec::Kind::kTaperedCylinder;
            if (!shape_json.contains("bottom_radius") ||
                !readStrictFloat(shape_json["bottom_radius"], spec.bottom_radius,
                                 "shape.bottom_radius", err) ||
                !shape_json.contains("top_radius") ||
                !readStrictFloat(shape_json["top_radius"], spec.top_radius, "shape.top_radius",
                                 err) ||
                !shape_json.contains("length") ||
                !readStrictFloat(shape_json["length"], spec.length, "shape.length", err)) {
                if (err.code.empty()) {
                    return fail("invalid_argument",
                                "Tapered cylinder shape requires 'bottom_radius', 'top_radius', "
                                "and 'length'.",
                                "shape");
                }
                return failOp(err);
            }
            if (shape_json.contains("segments")) {
                if (!readStrictSize(shape_json["segments"], spec.segments, "shape.segments", err)) {
                    return failOp(err);
                }
            }
        } else {
            return fail("invalid_argument",
                        "Unsupported compound shape type '" + shape_type +
                            "'. Expected capsule, rounded_box, tapered_cylinder, or label.",
                        "shape.type");
        }

        auto res =
            ops::addCompoundToLink(ctx, link_name, spec, target, origin, material, name_prefix);
        if (!res.ok || !res.value) return failOp(res.error);
        if (res.changed && hooks.on_mutated) hooks.on_mutated();
        out.ok = true;
        out.changed = res.changed;
        out.result = json{
            {"link", link_name},
            {"target", target},
            {"shape_type", shape_type},
            {"primitive_count", res.value->primitive_count},
            {"visual_indices", res.value->visual_indices},
            {"collision_indices", res.value->collision_indices},
        };
        return out;
    }

    if (cmd == "material-add") {
        if (auto unk = rejectUnknownKeys(args, {"name", "rgba", "texture_file"}, "args")) {
            return failOp(*unk);
        }
        urdf::Material mat;
        ops::OpError err;
        if (!requireString(args, "name", mat.name, err) ||
            !readOptNullable(args, "rgba", "rgba", mat.rgba, Vector4{}, readVec4, err) ||
            !readOptNullable(args, "texture_file", "texture_file", mat.texture_file, std::string{},
                             readStrictString, err)) {
            return failOp(err);
        }
        auto res = ops::addMaterial(ctx, mat);
        if (!res.ok) return failOp(res.error);
        if (res.changed && hooks.on_mutated) hooks.on_mutated();
        out.ok = true;
        out.changed = res.changed;
        out.result = materialToJson(ctx.robot->getMaterials().at(mat.name));
        return out;
    }

    if (cmd == "material-update") {
        if (auto unk = rejectUnknownKeys(args, {"name", "rgba", "texture_file"}, "args")) {
            return failOp(*unk);
        }
        std::string name;
        ops::OptionalPatch<Vector4> rgba;
        ops::OptionalPatch<std::string> tex;
        ops::OpError err;
        if (!requireString(args, "name", name, err) ||
            !readOptionalPatch(args, "rgba", "rgba", rgba, Vector4{}, readVec4, err) ||
            !readOptionalPatch(args, "texture_file", "texture_file", tex, std::string{},
                               readStrictString, err)) {
            return failOp(err);
        }
        auto res = ops::updateMaterial(ctx, name, rgba, tex);
        if (!res.ok) return failOp(res.error);
        if (res.changed && hooks.on_mutated) hooks.on_mutated();
        out.ok = true;
        out.changed = res.changed;
        out.result = materialToJson(ctx.robot->getMaterials().at(name));
        return out;
    }

    if (cmd == "material-delete") {
        if (auto unk = rejectUnknownKeys(args, {"name"}, "args")) return failOp(*unk);
        std::string name;
        ops::OpError err;
        if (!requireString(args, "name", name, err)) return failOp(err);
        auto res = ops::deleteMaterial(ctx, name);
        if (!res.ok) return failOp(res.error);
        if (res.changed && hooks.on_mutated) hooks.on_mutated();
        out.ok = true;
        out.changed = res.changed;
        out.warnings = std::move(res.warnings);
        out.result = json{{"deleted", name}};
        return out;
    }

    if (cmd == "set-pose") {
        if (auto unk = rejectUnknownKeys(args, {"joints", "reset", "clamp", "strict"}, "args")) {
            unk->message +=
                " (wrap joint targets in {\"joints\": {...}}, or use --yaml / --set for flat "
                "mappings)";
            return failOp(*unk);
        }
        bool reset = false;
        bool clamp = true;
        bool strict = false;
        ops::OpError err;
        if (!readOptBool(args, "reset", reset, err) || !readOptBool(args, "clamp", clamp, err) ||
            !readOptBool(args, "strict", strict, err)) {
            return failOp(err);
        }
        std::map<std::string, float> targets;
        if (args.contains("joints")) {
            if (!args["joints"].is_object()) {
                return fail("invalid_argument",
                            "'joints' must be a JSON object mapping name -> value.", "joints");
            }
            for (auto it = args["joints"].begin(); it != args["joints"].end(); ++it) {
                float val = 0.0F;
                if (!readStrictFloat(it.value(), val, "joints." + it.key(), err)) {
                    return failOp(err);
                }
                targets[it.key()] = val;
            }
        }
        auto res = ops::applyPose(*ctx.robot, targets, reset, clamp, strict);
        if (!res.ok || !res.value) return failOp(res.error);
        if (res.changed && hooks.on_pose_changed) hooks.on_pose_changed();
        out.ok = true;
        out.changed = res.changed;
        out.result = json{
            {"applied", res.value->applied},
            {"clamped", res.value->clamped},
            {"changed_joints", res.value->changed_joints},
            {"unknown", res.value->unknown},
            {"mimic_driven", res.value->mimic_driven},
            {"rejected", res.value->rejected},
            {"effective", res.value->effective},
        };
        return out;
    }

    if (cmd == "undo" || cmd == "redo") {
        if (auto unk = rejectUnknownKeys(args, {"steps"}, "args")) return failOp(*unk);
        size_t steps = 1;
        ops::OpError err;
        if (!readOptSize(args, "steps", steps, err)) return failOp(err);
        auto res = (cmd == "undo") ? ops::undoSteps(ctx, steps) : ops::redoSteps(ctx, steps);
        if (!res.ok || !res.value) return failOp(res.error);
        if (res.changed && hooks.on_mutated) hooks.on_mutated();
        out.ok = true;
        out.changed = res.changed;
        out.warnings = std::move(res.warnings);
        out.result = json{
            {"performed", *res.value},
            {"can_undo", ctx.history ? ctx.history->canUndo() : false},
            {"can_redo", ctx.history ? ctx.history->canRedo() : false},
            {"undo_depth", ctx.history ? ctx.history->undoCount() : 0},
            {"redo_depth", ctx.history ? ctx.history->redoCount() : 0},
        };
        return out;
    }

    return fail("unknown_command", fmt::format("Unknown command '{}'.", cmd), "cmd");
}

}  // namespace

bool isMutatingCommand(const std::string& cmd) {
    static const std::set<std::string> kMutating = {
        "new",
        "open",
        "reload",
        "save",
        "undo",
        "redo",
        "rename-robot",
        "add-joint",
        "delete-link",
        "delete-joint",
        "reparent-joint",
        "rename-link",
        "rename-joint",
        "clone-subtree",
        "mirror-subtree",
        "update-link",
        "update-joint",
        "compute-inertia",
        "fit-collision",
        "add-compound",
        "material-add",
        "material-update",
        "material-rename",
        "material-delete",
        "set-pose",
        "select",
        "batch",
    };
    return kMutating.count(cmd) > 0;
}

bool validateStrictJson(const std::string& input, std::string& error_out) {
    json parsed;
    return parseStrictJson(input, parsed, error_out);
}

std::string makeErrorResponseJson(const std::string& id, const std::string& cmd,
                                  const std::string& code, const std::string& message,
                                  const std::string& field, const std::string& document_id,
                                  uint64_t document_revision, uint64_t pose_revision, bool pretty) {
    json env = makeErrEnvelope(id, cmd, code, message, field, document_id, document_revision,
                               pose_revision);
    return dumpSafeJson(env, pretty ? 2 : -1);
}

std::string buildCapabilitiesJson(bool pretty) {
    json schemas = {
        {"status", json::object()},
        {"new", {{"name", "string?"}, {"discard_unsaved", "bool?"}}},
        {"open",
         {{"path", "string"}, {"xacro_args", "[{name,value}]?"}, {"discard_unsaved", "bool?"}}},
        {"reload", {{"discard_unsaved", "bool?"}}},
        {"save", {{"path", "string?"}, {"ignore_warnings", "bool?"}, {"overwrite", "bool?"}}},
        {"undo", {{"steps", "uint?"}}},
        {"redo", {{"steps", "uint?"}}},
        {"capabilities", json::object()},
        {"tree", json::object()},
        {"get-robot", json::object()},
        {"get-link", {{"link", "string"}}},
        {"get-joint", {{"joint", "string"}}},
        {"get-materials", json::object()},
        {"get-pose", json::object()},
        {"get-transform",
         {{"link", "string?"},
          {"joint", "string?"},
          {"links", "[string]?(multi-link query; mutually exclusive with link/joint)"},
          {"joints", "[string]?(multi-joint query; mutually exclusive with link/joint)"}}},
        {"bounds", {{"link", "string?"}}},
        {"validate", {{"strict", "bool?"}}},
        {"stats", json::object()},
        {"self-collision",
         {{"min_tested_pairs", "uint?(fail check if tested_pairs < N)"},
          {"require_full_coverage",
           "bool?(fail check unless links_without_collision == 0, tested_pairs == eligible_pairs, "
           "and no skipped geometries)"}}},
        {"export-urdf", {{"target_dir", "string?"}}},
        {"rename-robot", {{"name", "string"}}},
        {"add-joint",
         {{"parent", "string"},
          {"name", "string"},
          {"child_link", "string"},
          {"type", "revolute|continuous|prismatic|fixed|floating|planar?"},
          {"origin", "origin?"},
          {"axis", "[x,y,z]?"},
          {"limit",
           "{lower?,upper?,effort?,velocity?}?(fields default to 0 when omitted; lower/upper "
           "omitted or null for continuous)"},
          {"dynamics", "{damping,friction}?"},
          {"mimic", "{joint,multiplier?,offset?}?"},
          {"calibration", "{rising?,falling?}?"},
          {"safety_controller", "{k_velocity?,k_position?,soft_lower_limit?,soft_upper_limit?}?"},
          {"child_inertial", "{origin?,mass,inertia?}?"},
          {"child_visuals", "[{name?,origin?,geometry?,material?}]?"},
          {"child_collisions", "[{name?,origin?,geometry?}]?"}}},
        {"delete-link", {{"link", "string"}}},
        {"delete-joint", {{"joint", "string"}}},
        {"reparent-joint",
         {{"joint", "string"}, {"parent", "string"}, {"preserve_world_transform", "bool?"}}},
        {"rename-link", {{"old_name", "string"}, {"new_name", "string"}}},
        {"rename-joint", {{"old_name", "string"}, {"new_name", "string"}}},
        {"clone-subtree",
         {{"link", "string"},
          {"find", "string?"},
          {"replace", "string?"},
          {"origin", "origin?(overrides cloned root joint origin)"}}},
        {"mirror-subtree",
         {{"link", "string"},
          {"axis", "x|y|z?"},
          {"find", "string?"},
          {"replace", "string?"},
          {"mirror_mesh_scale", "bool?"}}},
        {"update-link",
         {{"link", "string"},
          {"patch",
           "{inertial?,visuals?:[{op,index?,name?,origin?,geometry?,material?}],collisions?:[{op,"
           "index?,name?,origin?,geometry?}]}"}}},
        {"update-joint",
         {{"joint", "string"},
          {"patch",
           "{type?,origin?,axis?,limit?,dynamics?,mimic?,calibration?,safety_controller?}"}}},
        {"compute-inertia",
         {{"link", "string"},
          {"from", "visual|collision?"},
          {"index", "uint?(mutually exclusive with indices/all)"},
          {"indices", "[uint]?(combine multiple shapes via parallel-axis theorem)"},
          {"all", "bool?(combine all shapes on the link)"},
          {"mass", "float>0"},
          {"mass_fractions", "[float>0]?(optional weights summing to 1.0, matching shape count)"},
          {"apply", "bool?"}}},
        {"fit-collision",
         {{"link", "string"},
          {"visual_index", "uint?"},
          {"shape", "copy|box|cylinder|sphere?"},
          {"apply", "bool?"},
          {"replace_index", "uint?"}}},
        {"add-compound",
         {{"link", "string"},
          {"target", "visual|collision|both?(default visual; label requires visual)"},
          {"shape", "compound_shape"},
          {"origin", "origin?"},
          {"material",
           fmt::format("string(existing global material, <={} bytes)?(visual/both only)",
                       ops::kMaxPersistedNameBytes)},
          {"name_prefix",
           fmt::format("string(<={} bytes, valid XML)?", ops::kMaxCompoundNamePrefixBytes)}}},
        {"material-add", {{"name", "string"}, {"rgba", "[r,g,b,a]?"}, {"texture_file", "string?"}}},
        {"material-update",
         {{"name", "string"}, {"rgba", "[r,g,b,a]|null?"}, {"texture_file", "string|null?"}}},
        {"material-rename", {{"old_name", "string"}, {"new_name", "string"}}},
        {"material-delete", {{"name", "string"}}},
        {"set-pose",
         {{"joints", "{name:float}?"},
          {"reset", "bool?"},
          {"clamp", "bool?"},
          {"strict", "bool?(default false; fail atomically on unknown, mimic, or fixed joints)"}}},
        {"select",
         {{"link", "string?"}, {"joint", "string?"}, {"none", "bool?"}, {"focus", "bool?"}}},
        {"render",
         {{"output",
           "string(.png; include '{view}' with 'views' for per-view files, else contact sheet)"},
          {"width", fmt::format("int[{}..{}]?(default 1024)", kMinRenderDim, kMaxRenderDim)},
          {"height", fmt::format("int[{}..{}]?(default 768)", kMinRenderDim, kMaxRenderDim)},
          {"view", "iso|front|back|left|right|top|bottom?(default iso)"},
          {"views",
           "[preset|'az=<deg>:el=<deg>'|render_view_spec]?(1..12 unique views; default tile "
           "640x480 for contact sheet)"},
          {"projection", "persp|ortho?(default persp)"},
          {"focus", "string?(link name; mutually exclusive with focus_joint)"},
          {"focus_joint", "string?(joint name; centers on joint origin and frames child link)"},
          {"focus_subtree",
           "bool?(with focus or focus_joint: frame target link plus all descendant links)"},
          {"azimuth_deg", "float?(Z-up degrees, 0=+X front, +90=+Y left; auto-framed)"},
          {"elevation_deg", "float[-90..90]?(degrees above XY horizon; auto-framed)"},
          {"eye", "vec3?"},
          {"target", "vec3?"},
          {"auto_fit", "bool?(with eye: keep eye->target direction and auto-fit distance/height)"},
          {"overlays",
           "[visuals|collisions|frames|inertials|grid|xray|self-collisions]?(default "
           "[visuals,grid]; pass [visuals] for a clean render)"},
          {"margin", "float[0..0.45)?(default 0.08)"},
          {"ortho_height", "float>0?(ortho only, meters)"},
          {"fov_deg", "float(1..170)?(persp only, default 45)"},
          {"background", "render_background?(default LIGHTGRAY, or #E8ECF0 with studio lighting)"},
          {"supersample", "bool?(default auto 2x when 2*tile<=4096, else 1x; false disables SSAA)"},
          {"labels", "bool?(contact sheet non-overlapping top label bar; default true)"},
          {"fail_on_clipping",
           "bool?(default false; sets check_passed=false if any view clips or has no renderable "
           "geometry; still writes the diagnostic PNG)"},
          {"ground_shadow",
           "bool?(default false; draws planar ground shadow and reports shadow "
           "clipping in framing)"},
          {"frame_shadow",
           "bool?(with ground_shadow: include projected shadow in auto-fit and fail_on_clipping)"},
          {"lighting", "default|studio?(default 'default'; 'studio' adds balanced fill/rim light)"},
          {"overwrite", "bool?(default false)"}}},
        {"batch",
         {{"commands", "[{cmd,args?}]"},
          {"stop_on_check_failure", "bool?(default true)"},
          {"summary",
           "bool?(default false; omits bulky per-step mutation results, preserves read-only, "
           "preview, add-compound indices, and clone/mirror name maps)"},
          {"group_undo",
           "bool?(default false; collapses all undoable document edits in the batch into one "
           "undo step; on mid-batch failure earlier edits remain as 1 undoable step; pose changes "
           "via set-pose remain outside undo history; forbids new/open/reload/undo/redo inside "
           "the batch)"}}},
    };
    json types = {
        {"vec3", "[x, y, z] finite numbers"},
        {"origin", {{"xyz", "vec3?(default [0,0,0])"}, {"rpy", "vec3?(default [0,0,0])"}}},
        {"geometry",
         {{"box", {{"type", "box"}, {"size", "[sx, sy, sz] > 0"}}},
          {"cylinder", {{"type", "cylinder"}, {"radius", "float>0"}, {"length", "float>0"}}},
          {"sphere", {{"type", "sphere"}, {"radius", "float>0"}}},
          {"mesh",
           {{"type", "mesh"},
            {"filename", "string(non-empty)"},
            {"scale", "vec3?(non-zero, default [1,1,1])"}}}}},
        {"compound_shape",
         {{"capsule",
           {{"type", "capsule"},
            {"radius", "float>0"},
            {"length", "float>0(cylindrical length between sphere centers along local Z)"}}},
          {"rounded_box",
           {{"type", "rounded_box"},
            {"size", "[sx, sy, sz] > 0(outer dimensions)"},
            {"radius", "float(0 < 2*radius < min(size))"}}},
          {"tapered_cylinder",
           {{"type", "tapered_cylinder"},
            {"bottom_radius", "float>=0(at z=-length/2; at least one radius > 0)"},
            {"top_radius", "float>=0(at z=+length/2; 0 produces a cone)"},
            {"length", "float>0(total height along local Z)"},
            {"segments",
             fmt::format("uint[2..{}]?(default 8; non-overlapping coaxial cylinder slices)",
                         ops::kMaxTaperedSegments)}}},
          {"label",
           {{"type", "label"},
            {"text",
             fmt::format("string(1..{} chars, <= {} strokes, >=1 visible char; A-Z/a-z normalized "
                         "to uppercase, 0-9, space, - _ . : / +; local XY, +X right, +Y up)",
                         ops::kMaxLabelChars, ops::kMaxLabelPrimitives)},
            {"height", "float>0?(default 0.05)"},
            {"thickness", "float>0?(default 0.002)"},
            {"stroke_width", "float(0 < w <= 0.5*height)?(default 0.14*height)"},
            {"align", "left|center|right?(default center)"}}}}},
        {"render_view_spec",
         {{"name", "string?(label and '{view}' filename token)"},
          {"view", "iso|front|back|left|right|top|bottom|'az=<deg>:el=<deg>'?"},
          {"azimuth_deg", "float?"},
          {"elevation_deg", "float[-90..90]?"},
          {"eye", "vec3?"},
          {"target", "vec3?(requires eye)"},
          {"auto_fit", "bool?(requires eye)"}}},
        {"inertia",
         {{"ixx", "float>=0"},
          {"iyy", "float>=0"},
          {"izz", "float>=0"},
          {"ixy", "float?(default 0)"},
          {"ixz", "float?(default 0)"},
          {"iyz", "float?(default 0)"}}},
        {"inertial", {{"origin", "origin?"}, {"mass", "float>0"}, {"inertia", "inertia?"}}},
        {"visual",
         {{"name", "string?"},
          {"origin", "origin?"},
          {"geometry", "geometry"},
          {"material", "string?(global material name)"}}},
        {"collision", {{"name", "string?"}, {"origin", "origin?"}, {"geometry", "geometry"}}},
        {"visual_patch_op",
         {{"op", "append|update|remove"},
          {"index", "uint(required for update/remove; forbidden for append)"},
          {"name", "string|null?(append/update)"},
          {"origin", "origin|null?(append/update)"},
          {"geometry", "geometry?(append defaults to unit box; update)"},
          {"material", "string|null?(append/update)"}}},
        {"collision_patch_op",
         {{"op", "append|update|remove"},
          {"index", "uint(required for update/remove; forbidden for append)"},
          {"name", "string|null?(append/update)"},
          {"origin", "origin|null?(append/update)"},
          {"geometry", "geometry?(append defaults to unit box; update)"}}},
        {"link_patch",
         {{"inertial", "inertial|null?"},
          {"visuals", "[visual_patch_op]?"},
          {"collisions", "[collision_patch_op]?"}}},
        {"joint_patch",
         {{"type", "revolute|continuous|prismatic|fixed|floating|planar?"},
          {"origin", "origin|null?"},
          {"axis", "vec3|null?"},
          {"limit",
           "{lower?,upper?,effort?,velocity?}|null?(lower/upper checked on revolute/prismatic "
           "only)"},
          {"dynamics", "{damping,friction}|null?"},
          {"mimic", "{joint,multiplier?,offset?}|null?"},
          {"calibration", "{rising?,falling?}|null?"},
          {"safety_controller",
           "{k_velocity?,k_position?,soft_lower_limit?,soft_upper_limit?}|null?"}}},
        {"render_background", "'#RRGGBB', '#RRGGBBAA', [r,g,b], or [r,g,b,a] in [0,1]"},
        {"pose_file",
         "Non-empty JSON object {\"joint\": value} or {\"joints\": {\"joint\": value}} "
         "(preferred; empty {} or {\"joints\": {}} and mixing 'joints' with sibling keys are "
         "rejected), or strict flat YAML 'joint: value' (rejects malformed values, duplicate "
         "keys, unknown, non-articulated, and mimic-driven joints; clamps out-of-range values "
         "with a warning)"},
        {"pose_yaml",
         "Non-empty strict flat YAML mapping 'joint_name: <radians_or_meters>' (also accepts JSON "
         "objects; rejects empty files, malformed values, and duplicate keys; --pose always "
         "enforces strict joint checks, while set-pose --yaml enforces them when --strict is "
         "passed)"},
    };
    // Parse the Draft 2020-12 schema from a raw JSON literal (then patch compile-time bounds)
    // to keep AST depth flat for compiler and clang-tidy static analysis.
    json json_schema = json::parse(R"JSON({
        "$schema": "https://json-schema.org/draft/2020-12/schema",
        "title": "urdf-editor Agent Protocol",
        "$ref": "#/$defs/request_envelope",
        "$defs": {
            "vec3": {
                "type": "array",
                "items": {"type": "number"},
                "minItems": 3,
                "maxItems": 3
            },
            "pos_vec3": {
                "type": "array",
                "items": {"type": "number", "exclusiveMinimum": 0},
                "minItems": 3,
                "maxItems": 3
            },
            "origin": {
                "type": "object",
                "additionalProperties": false,
                "properties": {
                    "xyz": {"$ref": "#/$defs/vec3"},
                    "rpy": {"$ref": "#/$defs/vec3"}
                }
            },
            "render_background": {
                "oneOf": [
                    {"type": "string", "pattern": "^#[0-9A-Fa-f]{6}([0-9A-Fa-f]{2})?$"},
                    {"type": "array", "items": {"type": "number", "minimum": 0, "maximum": 1}, "minItems": 3, "maxItems": 4}
                ]
            },
            "geometry": {
                "oneOf": [
                    {
                        "type": "object",
                        "additionalProperties": false,
                        "required": ["type", "size"],
                        "properties": {
                            "type": {"const": "box"},
                            "size": {"$ref": "#/$defs/pos_vec3"}
                        }
                    },
                    {
                        "type": "object",
                        "additionalProperties": false,
                        "required": ["type", "radius", "length"],
                        "properties": {
                            "type": {"const": "cylinder"},
                            "radius": {"type": "number", "exclusiveMinimum": 0},
                            "length": {"type": "number", "exclusiveMinimum": 0}
                        }
                    },
                    {
                        "type": "object",
                        "additionalProperties": false,
                        "required": ["type", "radius"],
                        "properties": {
                            "type": {"const": "sphere"},
                            "radius": {"type": "number", "exclusiveMinimum": 0}
                        }
                    },
                    {
                        "type": "object",
                        "additionalProperties": false,
                        "required": ["type", "filename"],
                        "properties": {
                            "type": {"const": "mesh"},
                            "filename": {"type": "string", "minLength": 1},
                            "scale": {"$ref": "#/$defs/vec3"}
                        }
                    }
                ]
            },
            "compound_shape": {
                "oneOf": [
                    {
                        "type": "object",
                        "additionalProperties": false,
                        "required": ["type", "radius", "length"],
                        "properties": {
                            "type": {"const": "capsule"},
                            "radius": {"type": "number", "exclusiveMinimum": 0},
                            "length": {"type": "number", "exclusiveMinimum": 0}
                        }
                    },
                    {
                        "type": "object",
                        "additionalProperties": false,
                        "required": ["type", "size", "radius"],
                        "properties": {
                            "type": {"const": "rounded_box"},
                            "size": {"$ref": "#/$defs/pos_vec3"},
                            "radius": {"type": "number", "exclusiveMinimum": 0}
                        }
                    },
                    {
                        "type": "object",
                        "additionalProperties": false,
                        "required": ["type", "bottom_radius", "top_radius", "length"],
                        "anyOf": [
                            {"properties": {"bottom_radius": {"type": "number", "exclusiveMinimum": 0}}},
                            {"properties": {"top_radius": {"type": "number", "exclusiveMinimum": 0}}}
                        ],
                        "properties": {
                            "type": {"const": "tapered_cylinder"},
                            "bottom_radius": {"type": "number", "minimum": 0},
                            "top_radius": {"type": "number", "minimum": 0},
                            "length": {"type": "number", "exclusiveMinimum": 0},
                            "segments": {"type": "integer", "minimum": 2, "maximum": 32}
                        }
                    },
                    {
                        "type": "object",
                        "additionalProperties": false,
                        "required": ["type", "text"],
                        "properties": {
                            "type": {"const": "label"},
                            "text": {"type": "string", "minLength": 1, "maxLength": 64},
                            "height": {"type": "number", "exclusiveMinimum": 0},
                            "thickness": {"type": "number", "exclusiveMinimum": 0},
                            "stroke_width": {"type": "number", "exclusiveMinimum": 0},
                            "align": {"enum": ["left", "center", "right"]}
                        }
                    }
                ]
            },
            "render_view_spec": {
                "oneOf": [
                    {"type": "string", "minLength": 1, "maxLength": 64, "pattern": "^[ -~]{1,64}$"},
                    {
                        "type": "object",
                        "additionalProperties": false,
                        "required": ["view"],
                        "properties": {
                            "name": {"type": "string", "minLength": 1, "maxLength": 64, "pattern": "^[ -~]{1,64}$"},
                            "view": {"type": "string", "minLength": 1}
                        }
                    },
                    {
                        "type": "object",
                        "additionalProperties": false,
                        "anyOf": [
                            {"required": ["azimuth_deg"]},
                            {"required": ["elevation_deg"]}
                        ],
                        "properties": {
                            "name": {"type": "string", "minLength": 1, "maxLength": 64, "pattern": "^[ -~]{1,64}$"},
                            "azimuth_deg": {"type": "number"},
                            "elevation_deg": {"type": "number", "minimum": -90, "maximum": 90}
                        }
                    },
                    {
                        "type": "object",
                        "additionalProperties": false,
                        "required": ["eye"],
                        "properties": {
                            "name": {"type": "string", "minLength": 1, "maxLength": 64, "pattern": "^[ -~]{1,64}$"},
                            "eye": {"$ref": "#/$defs/vec3"},
                            "target": {"$ref": "#/$defs/vec3"},
                            "auto_fit": {"type": "boolean"}
                        }
                    }
                ]
            },
            "render_args": {
                "type": "object",
                "additionalProperties": false,
                "required": ["output"],
                "dependentRequired": {
                    "auto_fit": ["eye"],
                    "target": ["eye"],
                    "frame_shadow": ["ground_shadow"]
                },
                "allOf": [
                    {"not": {"required": ["focus", "focus_joint"]}},
                    {
                        "if": {"required": ["focus_subtree"]},
                        "then": {"anyOf": [{"required": ["focus"]}, {"required": ["focus_joint"]}]}
                    },
                    {
                        "if": {"properties": {"frame_shadow": {"const": true}}, "required": ["frame_shadow"]},
                        "then": {"properties": {"ground_shadow": {"const": true}}, "required": ["ground_shadow"]}
                    },
                    {"not": {"required": ["view", "views"]}},
                    {"not": {"required": ["view", "eye"]}},
                    {"not": {"required": ["view", "azimuth_deg"]}},
                    {"not": {"required": ["view", "elevation_deg"]}},
                    {"not": {"required": ["views", "eye"]}},
                    {"not": {"required": ["views", "azimuth_deg"]}},
                    {"not": {"required": ["views", "elevation_deg"]}},
                    {"not": {"required": ["eye", "azimuth_deg"]}},
                    {"not": {"required": ["eye", "elevation_deg"]}},
                    {
                        "if": {"properties": {"projection": {"const": "ortho"}}, "required": ["projection"]},
                        "then": {"not": {"required": ["fov_deg"]}}
                    },
                    {
                        "if": {"not": {"properties": {"projection": {"const": "ortho"}}, "required": ["projection"]}},
                        "then": {"not": {"required": ["ortho_height"]}}
                    }
                ],
                "properties": {
                    "output": {"type": "string", "minLength": 1},
                    "width": {"type": "integer", "minimum": 64, "maximum": 4096},
                    "height": {"type": "integer", "minimum": 64, "maximum": 4096},
                    "view": {"enum": ["iso", "front", "back", "left", "right", "top", "bottom"]},
                    "views": {"type": "array", "minItems": 1, "maxItems": 12, "items": {"$ref": "#/$defs/render_view_spec"}},
                    "projection": {"enum": ["persp", "ortho"]},
                    "focus": {"type": "string", "minLength": 1},
                    "focus_joint": {"type": "string", "minLength": 1},
                    "focus_subtree": {"type": "boolean"},
                    "azimuth_deg": {"type": "number"},
                    "elevation_deg": {"type": "number", "minimum": -90, "maximum": 90},
                    "eye": {"$ref": "#/$defs/vec3"},
                    "target": {"$ref": "#/$defs/vec3"},
                    "auto_fit": {"type": "boolean"},
                    "overlays": {"type": "array", "items": {"enum": ["visuals", "collisions", "frames", "inertials", "grid", "xray", "self-collisions"]}},
                    "margin": {"type": "number", "minimum": 0, "exclusiveMaximum": 0.45},
                    "ortho_height": {"type": "number", "exclusiveMinimum": 0},
                    "fov_deg": {"type": "number", "exclusiveMinimum": 1, "exclusiveMaximum": 170},
                    "background": {"$ref": "#/$defs/render_background"},
                    "supersample": {"type": "boolean"},
                    "labels": {"type": "boolean"},
                    "fail_on_clipping": {"type": "boolean"},
                    "ground_shadow": {"type": "boolean"},
                    "frame_shadow": {"type": "boolean"},
                    "lighting": {"enum": ["default", "studio"]},
                    "overwrite": {"type": "boolean"}
                }
            },
            "batch_args": {
                "type": "object",
                "additionalProperties": false,
                "required": ["commands"],
                "allOf": [
                    {
                        "if": {"properties": {"group_undo": {"const": true}}, "required": ["group_undo"]},
                        "then": {
                            "properties": {
                                "commands": {
                                    "items": {
                                        "properties": {
                                            "cmd": {"not": {"enum": ["new", "open", "reload", "undo", "redo"]}}
                                        }
                                    }
                                }
                            }
                        }
                    }
                ],
                "properties": {
                    "commands": {
                        "type": "array",
                        "maxItems": 2000,
                        "items": {
                            "type": "object",
                            "additionalProperties": false,
                            "required": ["cmd"],
                            "properties": {
                                "cmd": {"type": "string"},
                                "args": {"type": "object"}
                            }
                        }
                    },
                    "stop_on_check_failure": {"type": "boolean"},
                    "summary": {"type": "boolean"},
                    "group_undo": {"type": "boolean"}
                }
            },
            "request_envelope": {
                "type": "object",
                "description": "Request envelope schema plus reusable $defs for geometry, compound_shape, render_args, and batch_args (enforced for cmd='render' and cmd='batch'; see 'commands' for all other per-command argument contracts).",
                "additionalProperties": false,
                "required": ["cmd"],
                "allOf": [
                    {
                        "if": {"properties": {"cmd": {"const": "render"}}},
                        "then": {"required": ["args"], "properties": {"args": {"$ref": "#/$defs/render_args"}}}
                    },
                    {
                        "if": {"properties": {"cmd": {"const": "batch"}}},
                        "then": {"required": ["args"], "properties": {"args": {"$ref": "#/$defs/batch_args"}}}
                    }
                ],
                "properties": {
                    "protocol": {"const": 1},
                    "id": {"type": "string"},
                    "cmd": {"type": "string"},
                    "args": {"type": "object"},
                    "expected_document_id": {"type": "string", "minLength": 1},
                    "expected_revision": {"type": "integer", "minimum": 0}
                }
            }
        }
    })JSON");
    json& defs = json_schema["$defs"];
    defs["compound_shape"]["oneOf"][2]["properties"]["segments"]["maximum"] =
        ops::kMaxTaperedSegments;
    defs["compound_shape"]["oneOf"][3]["properties"]["text"]["maxLength"] = ops::kMaxLabelChars;
    defs["render_args"]["properties"]["width"]["minimum"] = kMinRenderDim;
    defs["render_args"]["properties"]["width"]["maximum"] = kMaxRenderDim;
    defs["render_args"]["properties"]["height"]["minimum"] = kMinRenderDim;
    defs["render_args"]["properties"]["height"]["maximum"] = kMaxRenderDim;
    defs["batch_args"]["properties"]["commands"]["maxItems"] = kMaxBatchSteps;
    defs["request_envelope"]["properties"]["protocol"]["const"] = kProtocolVersion;
    json cap = {
        {"protocol", kProtocolVersion},
        {"units",
         {{"length", "meters"},
          {"angle", "radians"},
          {"mass", "kilograms"},
          {"inertia", "kg*m^2"},
          {"euler", "URDF fixed-axis XYZ / intrinsic ZYX (R = Rz(yaw)*Ry(pitch)*Rx(roll))"},
          {"default_root_link", "base_link"}}},
        {"camera_axes",
         {{"up", "+Z"},
          {"front", "camera at +X looking toward origin (screen-right is +Y; az=0, el=0)"},
          {"back", "camera at -X looking toward origin (screen-right is -Y; az=180, el=0)"},
          {"right", "camera at -Y looking toward origin (screen-right is +X; az=-90, el=0)"},
          {"left", "camera at +Y looking toward origin (screen-right is -X; az=90, el=0)"},
          {"top", "camera at +Z looking down (screen-right is +X; az=-90, el=90)"},
          {"bottom", "camera at -Z looking up (az=-90, el=-90)"},
          {"iso", "camera at normalized (+1, -1, +1) (az=-45, el=35.26)"}}},
        {"exit_codes",
         {{"0", "Command succeeded and semantic checks (validate/self-collision/render) passed"},
          {"1",
           "Command failed, IPC error, or semantic check returned check_passed=false (inspect "
           "stdout JSON)"},
          {"2", "CLI flag or usage error (inspect stderr)"}}},
        {"modes",
         {{"headless",
           "All inspect/structure/edit/view(except select)/batch commands, including "
           "windowless 'render'"},
          {"live",
           "All commands including session (status/new/open/reload/save/undo/redo) and "
           "select over local IPC"}}},
        {"limits", {{"max_request_bytes", kMaxRequestBytes}, {"max_batch_steps", kMaxBatchSteps}}},
        {"commands",
         {
             {"session", json::array({"status", "new", "open", "reload", "save", "undo", "redo"})},
             {"inspect", json::array({"capabilities", "tree", "get-robot", "get-link", "get-joint",
                                      "get-materials", "get-pose", "get-transform", "bounds",
                                      "validate", "stats", "self-collision", "export-urdf"})},
             {"structure", json::array({"rename-robot", "add-joint", "delete-link", "delete-joint",
                                        "reparent-joint", "rename-link", "rename-joint",
                                        "clone-subtree", "mirror-subtree"})},
             {"edit", json::array({"update-link", "update-joint", "compute-inertia",
                                   "fit-collision", "add-compound", "material-add",
                                   "material-update", "material-rename", "material-delete"})},
             {"view", json::array({"set-pose", "select", "render"})},
             {"batch", json::array({"batch"})},
         }},
        {"types", std::move(types)},
        {"command_args", std::move(schemas)},
        {"json_schema", std::move(json_schema)},
        {"concurrency",
         {{"expected_document_id", "optional string; fails with code 'conflict' if mismatched"},
          {"expected_revision", "optional integer; fails with code 'conflict' if mismatched"}}},
    };
    return cap.dump(pretty ? 2 : -1);
}

DispatchResult executeRequest(const std::string& request_json, ops::EditContext& ctx,
                              const ExecutionHooks& hooks, bool pretty) {
    const int indent = pretty ? 2 : -1;
    std::string id;
    std::string cmd;
    bool response_changed = false;
    const uint64_t start_rev = ctx.history ? ctx.history->revision() : 0;
    try {
        if (hooks.get_active_robot) {
            ctx.robot = hooks.get_active_robot();
        }
        const std::string cur_doc_id = getDocId(hooks);
        const uint64_t cur_doc_rev = getDocRev(ctx, hooks);
        const uint64_t cur_pose_rev = getPoseRev(ctx, hooks);
        auto failReq = [&](const std::string& code, const std::string& msg,
                           const std::string& field = "") -> DispatchResult {
            return {false, false,
                    dumpSafeJson(makeErrEnvelope(id, cmd, code, msg, field, cur_doc_id, cur_doc_rev,
                                                 cur_pose_rev),
                                 indent)};
        };

        json req;
        std::string parse_err;
        if (!parseStrictJson(request_json, req, parse_err)) {
            return failReq("invalid_json", parse_err);
        }
        if (!req.is_object()) {
            return failReq("invalid_argument", "Request must be a JSON object.");
        }

        ops::OpError field_err;
        if (req.contains("id") && !req["id"].is_null() &&
            !readStrictString(req["id"], id, "id", field_err)) {
            return failReq(field_err.code, field_err.message, field_err.field);
        }

        if (auto unk = rejectUnknownKeys(
                req, {"protocol", "id", "cmd", "args", "expected_document_id", "expected_revision"},
                "")) {
            return failReq(unk->code, unk->message, unk->field);
        }

        if (req.contains("protocol")) {
            bool proto_ok = false;
            if (req["protocol"].is_number_unsigned()) {
                proto_ok =
                    (req["protocol"].get<uint64_t>() == static_cast<uint64_t>(kProtocolVersion));
            } else if (req["protocol"].is_number_integer()) {
                proto_ok =
                    (req["protocol"].get<int64_t>() == static_cast<int64_t>(kProtocolVersion));
            }
            if (!proto_ok) {
                return failReq(
                    "unsupported_protocol",
                    fmt::format("Unsupported protocol version; expected {}.", kProtocolVersion),
                    "protocol");
            }
        }

        if (!requireString(req, "cmd", cmd, field_err)) {
            return failReq(field_err.code, field_err.message, field_err.field);
        }
        const json args = req.contains("args") ? req["args"] : json::object();

        // Check active GUI editing transaction before mutating live state.
        if (isMutatingCommand(cmd) && hooks.check_busy) {
            if (auto busy_reason = hooks.check_busy()) {
                return failReq("busy", *busy_reason);
            }
        }

        // Optimistic concurrency guards (omitting disables; null or invalid types are rejected).
        if (req.contains("expected_document_id")) {
            std::string expected_id;
            if (!readStrictString(req["expected_document_id"], expected_id, "expected_document_id",
                                  field_err)) {
                return failReq(field_err.code, field_err.message, field_err.field);
            }
            if (expected_id.empty()) {
                return failReq("invalid_argument", "'expected_document_id' cannot be empty.",
                               "expected_document_id");
            }
            if (!cur_doc_id.empty() && expected_id != cur_doc_id) {
                return failReq("conflict",
                               fmt::format("Document changed (expected '{}', current '{}').",
                                           expected_id, cur_doc_id),
                               "expected_document_id");
            }
        }
        if (req.contains("expected_revision")) {
            size_t expected_rev = 0;
            if (!readStrictSize(req["expected_revision"], expected_rev, "expected_revision",
                                field_err)) {
                return failReq(field_err.code, field_err.message, field_err.field);
            }
            if (static_cast<uint64_t>(expected_rev) != cur_doc_rev) {
                return failReq("conflict",
                               fmt::format("Document revision mismatch (expected {}, current {}).",
                                           expected_rev, cur_doc_rev),
                               "expected_revision");
            }
        }

        ExecutionHooks tracked_hooks = hooks;
        if (hooks.on_mutated) {
            tracked_hooks.on_mutated = [&]() {
                response_changed = true;
                hooks.on_mutated();
            };
        }
        if (hooks.on_pose_changed) {
            tracked_hooks.on_pose_changed = [&]() {
                response_changed = true;
                hooks.on_pose_changed();
            };
        }
        auto trackHookResult = [&](HookResult hr) -> HookResult {
            if (hr.ok && hr.changed) response_changed = true;
            return hr;
        };
        if (hooks.on_new) {
            tracked_hooks.on_new = [&](const NewDocArgs& a) {
                return trackHookResult(hooks.on_new(a));
            };
        }
        if (hooks.on_open) {
            tracked_hooks.on_open = [&](const OpenDocArgs& a) {
                return trackHookResult(hooks.on_open(a));
            };
        }
        if (hooks.on_reload) {
            tracked_hooks.on_reload = [&](const ReloadDocArgs& a) {
                return trackHookResult(hooks.on_reload(a));
            };
        }
        if (hooks.on_save) {
            tracked_hooks.on_save = [&](const SaveDocArgs& a) {
                return trackHookResult(hooks.on_save(a));
            };
        }
        if (hooks.on_select) {
            tracked_hooks.on_select = [&](const SelectNodeArgs& a) {
                return trackHookResult(hooks.on_select(a));
            };
        }
        if (hooks.on_render) {
            tracked_hooks.on_render = [&](const RenderSceneArgs& a) {
                return trackHookResult(hooks.on_render(a));
            };
        }

        SingleResult sr = dispatchSingle(cmd, args, ctx, tracked_hooks, /*in_batch=*/false);
        if (sr.changed) response_changed = true;
        const std::optional<bool> check_passed = computeCheckPassed(cmd, sr);
        if (!sr.ok) {
            const SafeErrorMetadata em = readSafeErrorMetadata(ctx, hooks);
            json env = makeErrEnvelope(id, cmd, sr.error.code, sr.error.message, sr.error.field,
                                       em.doc_id, em.doc_rev, em.pose_rev, response_changed);
            if (check_passed.has_value()) {
                env["check_passed"] = *check_passed;
            }
            if (!sr.result.is_null()) {
                env["result"] = std::move(sr.result);
            }
            return {false, response_changed, dumpSafeJson(env, indent)};
        }

        json env =
            makeOkEnvelope(id, cmd, sr.changed, std::move(sr.result), sr.warnings, ctx, hooks);
        if (check_passed.has_value()) {
            env["check_passed"] = *check_passed;
        }
        return {true, sr.changed, dumpSafeJson(env, indent)};
    } catch (const std::exception& e) {
        if (ctx.history && ctx.history->revision() != start_rev) {
            response_changed = true;
        }
        const SafeErrorMetadata em = readSafeErrorMetadata(ctx, hooks);
        json env = makeErrEnvelope(id, cmd, "internal_error", e.what(), "", em.doc_id, em.doc_rev,
                                   em.pose_rev, response_changed);
        return {false, response_changed, dumpSafeJson(env, indent)};
    } catch (...) {
        if (ctx.history && ctx.history->revision() != start_rev) {
            response_changed = true;
        }
        const SafeErrorMetadata em = readSafeErrorMetadata(ctx, hooks);
        json env =
            makeErrEnvelope(id, cmd, "internal_error", "Unexpected error while executing request.",
                            "", em.doc_id, em.doc_rev, em.pose_rev, response_changed);
        return {false, response_changed, dumpSafeJson(env, indent)};
    }
}

}  // namespace agent
