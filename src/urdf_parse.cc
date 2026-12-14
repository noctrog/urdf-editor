#include <fmt/format.h>
#include <raylib.h>
#include <robot.h>

#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <loguru.hpp>
#include <map>
#include <set>
#include <sstream>
#include <utility>

#include "urdf_parse_utils.h"

namespace urdf {
using std::string;

bool tryParseFloat(const char* s, float& f) {
    if (!s) return false;
    std::stringstream iss(s);
    float tmp = 0.0F;
    iss >> tmp;
    if (!iss || !(iss >> std::ws).eof() || !std::isfinite(tmp)) {
        return false;
    }
    f = tmp;
    return true;
}

bool tryParseVec3(const char* s, Vector3& vec) {
    if (!s) return false;
    std::stringstream iss(s);
    Vector3 tmp{};
    iss >> tmp.x >> tmp.y >> tmp.z;
    if (!iss || !(iss >> std::ws).eof() || !std::isfinite(tmp.x) || !std::isfinite(tmp.y) ||
        !std::isfinite(tmp.z)) {
        return false;
    }
    vec = tmp;
    return true;
}

bool tryParseVec4(const char* s, Vector4& vec) {
    if (!s) return false;
    std::stringstream iss(s);
    Vector4 tmp{};
    iss >> tmp.x >> tmp.y >> tmp.z >> tmp.w;
    if (!iss || !(iss >> std::ws).eof() || !std::isfinite(tmp.x) || !std::isfinite(tmp.y) ||
        !std::isfinite(tmp.z) || !std::isfinite(tmp.w)) {
        return false;
    }
    vec = tmp;
    return true;
}

// Strips leading and trailing ASCII whitespace from raw (returning "" for null).
static std::string trimAscii(const char* raw) {
    if (!raw) return "";
    std::string s(raw);
    size_t start = 0;
    while (start < s.size() && std::isspace(static_cast<unsigned char>(s[start]))) ++start;
    size_t end = s.size();
    while (end > start && std::isspace(static_cast<unsigned char>(s[end - 1]))) --end;
    return s.substr(start, end - start);
}

// Returns true if dir contains a ROS package.xml whose <name> matches package_name.
static bool isRequestedPackage(const std::filesystem::path& dir, const std::string& package_name) {
    if (package_name.empty()) return false;
    std::error_code ec;
    const std::filesystem::path manifest_path = dir / "package.xml";
    if (!std::filesystem::is_regular_file(manifest_path, ec)) return false;

    pugi::xml_document manifest;
    if (!manifest.load_file(manifest_path.c_str())) return false;
    return trimAscii(manifest.child("package").child("name").text().as_string()) == package_name;
}

// Splits a platform PATH-style environment variable and invokes fn until it returns true.
template <typename Fn>
static void forEachEnvPathEntry(const char* env_var, Fn&& fn) {
    const char* raw = std::getenv(env_var);
    if (!raw || raw[0] == '\0') return;
#ifdef _WIN32
    constexpr char kPathListSep = ';';
#else
    constexpr char kPathListSep = ':';
#endif
    std::stringstream ss(raw);
    std::string entry;
    while (std::getline(ss, entry, kPathListSep)) {
        if (entry.empty()) continue;
        if (fn(std::filesystem::path(entry))) return;
    }
}

std::string resolveFilePath(const std::string& mesh_filename, const std::string& urdf_dir) {
    namespace fs = std::filesystem;

    const std::string package_prefix = "package://";
    if (mesh_filename.rfind(package_prefix, 0) == 0) {
        std::string remainder = mesh_filename.substr(package_prefix.size());
        auto slash_pos = remainder.find('/');
        std::string package_name = remainder.substr(0, slash_pos);
        std::string relative_path =
            (slash_pos != std::string::npos) ? remainder.substr(slash_pos + 1) : "";

        // 1. Check ancestors of urdf_dir for the requested package (works without ROS env).
        fs::path dir = urdf_dir;
        while (!dir.empty()) {
            if (isRequestedPackage(dir, package_name)) {
                return (dir / relative_path).lexically_normal().string();
            }
            fs::path parent = dir.parent_path();
            if (parent == dir) break;
            dir = parent;
        }

        // 2. Search ROS 1 ROS_PACKAGE_PATH (entries may be package roots or parent directories).
        std::string resolved;
        forEachEnvPathEntry("ROS_PACKAGE_PATH", [&](const fs::path& root) {
            if (isRequestedPackage(root, package_name)) {
                resolved = (root / relative_path).lexically_normal().string();
                return true;
            }
            if (isRequestedPackage(root / package_name, package_name)) {
                resolved = (root / package_name / relative_path).lexically_normal().string();
                return true;
            }
            return false;
        });
        if (!resolved.empty()) return resolved;

        // 3. Search ROS 2 AMENT_PREFIX_PATH (<prefix>/share/<package_name>).
        forEachEnvPathEntry("AMENT_PREFIX_PATH", [&](const fs::path& prefix) {
            fs::path pkg_dir = prefix / "share" / package_name;
            if (isRequestedPackage(pkg_dir, package_name)) {
                resolved = (pkg_dir / relative_path).lexically_normal().string();
                return true;
            }
            return false;
        });
        if (!resolved.empty()) return resolved;

        // 4. Check sibling packages along ancestor directories (unsourced multi-package
        // workspaces).
        dir = urdf_dir;
        while (!dir.empty()) {
            fs::path sibling = dir / package_name;
            if (isRequestedPackage(sibling, package_name)) {
                return (sibling / relative_path).lexically_normal().string();
            }
            fs::path parent = dir.parent_path();
            if (parent == dir) break;
            dir = parent;
        }

        LOG_F(WARNING, "Could not find package '%s' for '%s', treating as relative to URDF dir",
              package_name.c_str(), mesh_filename.c_str());
        return (fs::path(urdf_dir) / relative_path).lexically_normal().string();
    }

    if (fs::path(mesh_filename).is_absolute()) {
        return mesh_filename;
    }

    return (fs::path(urdf_dir) / mesh_filename).lexically_normal().string();
}

// Parses <color> and <texture> child elements of mat_node into mat; returns an error string or "".
static std::string parseMaterialFields(const pugi::xml_node& mat_node, Material& mat);
// Internal link parser supporting promoted anonymous inline materials via anonymous_material_names.
static ParseResult<Link> parseLinkInternal(
    const pugi::xml_node& xml_node, const std::string& urdf_dir,
    const std::map<const void*, std::string>* anonymous_material_names);

// Generates a unique synthetic material name for an unnamed inline <visual><material> element.
static std::string makeAnonymousInlineMaterialName(const std::map<std::string, Material>& materials,
                                                   size_t& counter) {
    std::string name;
    do {
        name = fmt::format("__inline_material_{}", counter++);
    } while (materials.find(name) != materials.end());
    return name;
}

// Builds a validated Robot tree and global material table from a parsed URDF XML document.
static ParseResult<RobotPtr> buildRobotFromDoc(const pugi::xml_document& doc,
                                               const std::string& urdf_dir) {
    pugi::xml_node robot_el = doc.document_element();
    if (!robot_el || robot_el.name() != std::string("robot")) {
        const char* found = robot_el ? robot_el.name() : "(empty)";
        return {std::nullopt, fmt::format("URDF root element must be <robot>, found <{}>", found)};
    }

    std::string robot_name = robot_el.attribute("name").as_string();
    if (robot_name.empty()) {
        robot_name = "robot";
    }

    // Global definitions take precedence; inline definitions are promoted only
    // when they introduce a material not already present in the global map.
    std::map<std::string, Material> materials;
    for (pugi::xml_node mat : robot_el.children("material")) {
        auto mat_res = parseMaterial(mat);
        if (!mat_res.value) return {std::nullopt, mat_res.error};
        if (const auto& parsed_mat = *mat_res.value) {
            materials.insert({parsed_mat->name, *parsed_mat});
        }
    }

    // Promote visual-local definitions because the editor stores materials globally.
    // CAD exporters (e.g. SolidWorks) often emit inline materials with an empty or
    // omitted name; synthesize stable internal names for those without mutating doc.
    std::map<const void*, std::string> anonymous_material_names;
    size_t anonymous_material_count = 0;
    for (const pugi::xml_node& link : robot_el.children("link")) {
        for (const pugi::xml_node& vis : link.children("visual")) {
            const pugi::xml_node& mat_node = vis.child("material");
            if (mat_node && (mat_node.child("color") || mat_node.child("texture"))) {
                const char* raw_name = mat_node.attribute("name").as_string();
                if (!raw_name || std::strlen(raw_name) == 0) {
                    Material mat;
                    mat.name = makeAnonymousInlineMaterialName(materials, anonymous_material_count);
                    std::string err = parseMaterialFields(mat_node, mat);
                    if (!err.empty()) return {std::nullopt, err};
                    anonymous_material_names[mat_node.internal_object()] = mat.name;
                    materials.insert({mat.name, std::move(mat)});
                } else {
                    auto mat_res = parseMaterial(mat_node);
                    if (!mat_res.value) return {std::nullopt, mat_res.error};
                    if (const auto& parsed_mat = *mat_res.value) {
                        materials.insert({parsed_mat->name, *parsed_mat});
                    }
                }
            }
        }
    }
    // Keep resolved texture paths separately so the original URI/relative path
    // is preserved verbatim for URDF export.
    for (auto& [name, mat] : materials) {
        if (mat.texture_file && !mat.texture_file->empty()) {
            mat.resolved_texture_file = resolveFilePath(*mat.texture_file, urdf_dir);
        }
    }

    // Preserve transmission and other unrecognized top-level <robot> XML elements
    // (such as <gazebo>, <ros2_control>, <sensor>) for lossless round trips.
    std::vector<std::string> transmissions;
    std::vector<std::string> extra_xml;
    for (const pugi::xml_node& child : robot_el.children()) {
        if (child.type() != pugi::node_element) continue;
        const std::string tag = child.name();
        if (tag == "transmission") {
            std::ostringstream oss;
            child.print(oss);
            transmissions.push_back(oss.str());
        } else if (tag != "link" && tag != "joint" && tag != "material") {
            std::ostringstream oss;
            child.print(oss);
            extra_xml.push_back(oss.str());
        }
    }

    // Index links by name so each indexed joint can validate and attach its endpoints.
    std::map<std::string, Link> link_hash;
    for (const pugi::xml_node& link_node : robot_el.children("link")) {
        auto link_res = parseLinkInternal(link_node, urdf_dir, &anonymous_material_names);
        if (!link_res.value) return {std::nullopt, link_res.error};
        Link& l = *link_res.value;
        if (link_hash.find(l.name) != link_hash.end()) {
            return {std::nullopt, fmt::format("Duplicate link name '{}'", l.name)};
        }
        link_hash.insert({l.name, std::move(l)});
    }

    if (link_hash.empty()) {
        return {std::nullopt, "No root link found (missing links or cycle in joint hierarchy)"};
    }

    // Index joints by parent before breadth-first tree construction.
    std::map<std::string, std::vector<Joint>> joint_p_hash;
    for (const pugi::xml_node& joint_node : robot_el.children("joint")) {
        auto joint_res = parseJoint(joint_node);
        if (!joint_res.value) return {std::nullopt, joint_res.error};
        const Joint& j = *joint_res.value;
        if (link_hash.find(j.parent) == link_hash.end()) {
            return {std::nullopt, fmt::format("Joint '{}' references unknown parent link '{}'",
                                              j.name, j.parent)};
        }
        if (link_hash.find(j.child) == link_hash.end()) {
            return {std::nullopt,
                    fmt::format("Joint '{}' references unknown child link '{}'", j.name, j.child)};
        }
        joint_p_hash[j.parent].push_back(j);
    }

    pugi::xml_node root_link = findRoot(doc);
    if (root_link.empty()) {
        return {std::nullopt, "No root link found (missing links or cycle in joint hierarchy)"};
    }

    std::string root_name = root_link.attribute("name").as_string();
    auto root_it = link_hash.find(root_name);
    if (root_it == link_hash.end()) {
        return {std::nullopt, "No root link found (missing links or cycle in joint hierarchy)"};
    }

    auto tree_root = std::make_shared<LinkNode>();
    tree_root->link = root_it->second;
    tree_root->w_T_l = MatrixIdentity();

    std::set<std::string> visited_links{tree_root->link.name};
    std::deque<LinkNodePtr> deq{tree_root};
    while (!deq.empty()) {
        LinkNodePtr current_root = deq.front();
        deq.pop_front();

        const auto it = joint_p_hash.find(current_root->link.name);
        if (it == joint_p_hash.end()) {
            continue;
        }

        for (const auto& joint : it->second) {
            if (!visited_links.insert(joint.child).second) {
                return {
                    std::nullopt,
                    fmt::format("Cycle or multiple-parent link detected at joint '{}' -> link '{}'",
                                joint.name, joint.child)};
            }
            auto joint_node = std::make_shared<JointNode>(JointNode{joint, current_root, nullptr});
            auto child_node =
                std::make_shared<LinkNode>(LinkNode{link_hash.at(joint.child), joint_node});
            joint_node->child = child_node;
            current_root->children.push_back(joint_node);
            deq.push_back(child_node);
        }
    }

    if (visited_links.size() != link_hash.size()) {
        std::string unreachable;
        for (const auto& [name, link] : link_hash) {
            if (visited_links.count(name) == 0) {
                if (!unreachable.empty()) unreachable += ", ";
                unreachable += name;
            }
        }
        return {std::nullopt, fmt::format("Disconnected link(s) unreachable from root '{}': {}",
                                          tree_root->link.name, unreachable)};
    }

    RobotPtr robot = std::make_shared<Robot>(tree_root, materials);
    robot->setName(std::move(robot_name));
    robot->setTransmissions(std::move(transmissions));
    robot->setExtraXml(std::move(extra_xml));
    robot->setUrdfDir(urdf_dir);

    LOG_F(INFO, "URDF Tree built successfully!");

    return {robot, ""};
}

ParseResult<RobotPtr> buildRobot(const char* urdf_file) {
    if (!urdf_file || std::strlen(urdf_file) == 0) {
        return {std::nullopt, "Failed to load '': empty file path"};
    }

    pugi::xml_document doc;
    pugi::xml_parse_result result = doc.load_file(urdf_file);
    if (!result) {
        return {std::nullopt,
                fmt::format("Failed to load '{}': {}", urdf_file, result.description())};
    }

    LOG_F(INFO, "Building robot from: %s", urdf_file);
    std::error_code ec;
    const std::filesystem::path abs_file = std::filesystem::absolute(urdf_file, ec);
    const std::filesystem::path file_path = !ec ? abs_file : std::filesystem::path(urdf_file);
    const std::string urdf_dir = file_path.parent_path().lexically_normal().string();
    return buildRobotFromDoc(doc, urdf_dir);
}

ParseResult<RobotPtr> buildRobotFromString(const std::string& xml, const std::string& urdf_dir) {
    pugi::xml_document doc;
    pugi::xml_parse_result result = doc.load_string(xml.c_str());
    if (!result) {
        return {std::nullopt, fmt::format("Failed to parse URDF XML: {}", result.description())};
    }
    return buildRobotFromDoc(doc, urdf_dir);
}

pugi::xml_node findRoot(const pugi::xml_document& doc) {
    pugi::xml_node robot_el = doc.document_element();
    if (!robot_el || robot_el.name() != std::string("robot")) {
        return {};
    }

    pugi::xml_node root_link;
    std::set<std::string> child_link_names;

    for (const pugi::xml_node joint : robot_el.children("joint")) {
        child_link_names.insert(joint.child("child").attribute("link").value());
    }
    for (const pugi::xml_node link : robot_el.children("link")) {
        if (child_link_names.find(link.attribute("name").value()) == child_link_names.end()) {
            root_link = link;
            break;
        }
    }

    return root_link;
}

static ParseResult<Link> parseLinkInternal(
    const pugi::xml_node& xml_node, const std::string& urdf_dir,
    const std::map<const void*, std::string>* anonymous_material_names) {
    pugi::xml_attribute name_attr = xml_node.attribute("name");
    if (!name_attr || std::strlen(name_attr.as_string()) == 0) {
        return {std::nullopt, "Link is missing required 'name' attribute"};
    }
    Link link(name_attr.as_string());

    auto inertial_res = parseInertial(xml_node.child("inertial"));
    if (!inertial_res.value) {
        return {std::nullopt, fmt::format("Link '{}': {}", link.name, inertial_res.error)};
    }
    link.inertial = *inertial_res.value;

    for (const auto& vis_node : xml_node.children("visual")) {
        Visual vis{};

        // --- Name
        std::string visual_name = vis_node.attribute("name").as_string();
        if (!visual_name.empty()) vis.name = visual_name;

        // --- Origin
        auto ori_res = parseOrigin(vis_node.child("origin"));
        if (!ori_res.value) {
            return {std::nullopt, fmt::format("Link '{}': visual {}", link.name, ori_res.error)};
        }
        vis.origin = *ori_res.value;

        // --- Geometry
        auto geom_res = parseGeometry(vis_node.child("geometry"), urdf_dir);
        if (!geom_res.value) {
            return {std::nullopt, fmt::format("Link '{}': visual {}", link.name, geom_res.error)};
        }
        vis.geometry = *geom_res.value;

        // --- Material
        if (const auto& mat_node = vis_node.child("material")) {
            std::string mat_name = mat_node.attribute("name").as_string();
            if (mat_name.empty()) {
                if (anonymous_material_names) {
                    auto it = anonymous_material_names->find(mat_node.internal_object());
                    if (it != anonymous_material_names->end()) {
                        vis.material_name = it->second;
                    }
                }
                if (!vis.material_name) {
                    return {std::nullopt,
                            fmt::format("Link '{}': visual <material> must have a non-empty 'name' "
                                        "attribute",
                                        link.name)};
                }
            } else {
                if (mat_node.child("color") || mat_node.child("texture")) {
                    auto mat_res = parseMaterial(mat_node);
                    if (!mat_res) {
                        return {std::nullopt,
                                fmt::format("Link '{}': visual {}", link.name, mat_res.error)};
                    }
                }
                vis.material_name = mat_name;
            }
        }

        link.visual.push_back(vis);
    }

    for (const auto& col_node : xml_node.children("collision")) {
        Collision col{};

        // --- Name
        std::string collision_name = col_node.attribute("name").as_string();
        if (!collision_name.empty()) col.name = collision_name;

        // --- Origin
        auto ori_res = parseOrigin(col_node.child("origin"));
        if (!ori_res.value) {
            return {std::nullopt, fmt::format("Link '{}': collision {}", link.name, ori_res.error)};
        }
        col.origin = *ori_res.value;

        // --- Geometry
        auto geom_res = parseGeometry(col_node.child("geometry"), urdf_dir);
        if (!geom_res.value) {
            return {std::nullopt,
                    fmt::format("Link '{}': collision {}", link.name, geom_res.error)};
        }
        col.geometry = *geom_res.value;

        link.collision.push_back(col);
    }

    return {link, ""};
}

ParseResult<Link> parseLink(const pugi::xml_node& xml_node, const std::string& urdf_dir) {
    return parseLinkInternal(xml_node, urdf_dir, nullptr);
}

ParseResult<Joint> parseJoint(const pugi::xml_node& xml_node) {
    pugi::xml_attribute name_attr = xml_node.attribute("name");
    if (!name_attr || std::strlen(name_attr.as_string()) == 0) {
        return {std::nullopt, "Joint is missing required 'name' attribute"};
    }
    const char* joint_name = name_attr.as_string();

    pugi::xml_attribute type_attr = xml_node.attribute("type");
    const std::string joint_type = type_attr ? type_attr.as_string() : "";
    if (joint_type.empty()) {
        return {std::nullopt,
                fmt::format("Joint '{}': missing required 'type' attribute", joint_name)};
    }
    if (joint_type != "revolute" && joint_type != "continuous" && joint_type != "prismatic" &&
        joint_type != "fixed" && joint_type != "floating" && joint_type != "planar") {
        return {std::nullopt,
                fmt::format("Joint '{}': unknown joint type '{}'", joint_name, joint_type)};
    }

    pugi::xml_node parent_node = xml_node.child("parent");
    pugi::xml_attribute parent_attr = parent_node.attribute("link");
    if (!parent_node || !parent_attr || std::strlen(parent_attr.as_string()) == 0) {
        return {std::nullopt,
                fmt::format("Joint '{}': missing required <parent link=\"...\"/>", joint_name)};
    }

    pugi::xml_node child_node = xml_node.child("child");
    pugi::xml_attribute child_attr = child_node.attribute("link");
    if (!child_node || !child_attr || std::strlen(child_attr.as_string()) == 0) {
        return {std::nullopt,
                fmt::format("Joint '{}': missing required <child link=\"...\"/>", joint_name)};
    }

    Joint joint(joint_name, parent_attr.as_string(), child_attr.as_string(), type_attr.as_string());

    auto origin_res = parseOrigin(xml_node.child("origin"));
    if (!origin_res.value) {
        return {std::nullopt, fmt::format("Joint '{}': {}", joint_name, origin_res.error)};
    }
    joint.origin = *origin_res.value;

    if (auto axis_node = xml_node.child("axis")) {
        pugi::xml_attribute xyz_attr = axis_node.attribute("xyz");
        if (!xyz_attr) {
            return {std::nullopt,
                    fmt::format("Joint '{}': <axis> is missing 'xyz' attribute", joint_name)};
        }
        Vector3 xyz{};
        if (!tryParseVec3(xyz_attr.as_string(), xyz)) {
            return {std::nullopt, fmt::format("Joint '{}': invalid <axis> xyz '{}'", joint_name,
                                              xyz_attr.as_string())};
        }
        joint.axis = Axis(xyz);
    }

    auto parseOptionalFloatAttr = [&](const pugi::xml_node& node, const char* tag,
                                      const char* attr_name, float default_val,
                                      float& out) -> std::string {
        out = default_val;
        pugi::xml_attribute attr = node.attribute(attr_name);
        if (!attr) return "";
        if (!tryParseFloat(attr.as_string(), out)) {
            return fmt::format("Joint '{}': invalid <{}> '{}' value '{}'", joint_name, tag,
                               attr_name, attr.as_string());
        }
        return "";
    };

    if (auto dynamics_node = xml_node.child("dynamics")) {
        float damping = 0.0F;
        float friction = 0.0F;
        if (auto err = parseOptionalFloatAttr(dynamics_node, "dynamics", "damping", 0.0F, damping);
            !err.empty()) {
            return {std::nullopt, err};
        }
        if (auto err =
                parseOptionalFloatAttr(dynamics_node, "dynamics", "friction", 0.0F, friction);
            !err.empty()) {
            return {std::nullopt, err};
        }
        joint.dynamics = Dynamics(damping, friction);
    }

    if (auto limit_node = xml_node.child("limit")) {
        float lower = 0.0F;
        float upper = 0.0F;
        float effort = 0.0F;
        float velocity = 0.0F;
        if (auto err = parseOptionalFloatAttr(limit_node, "limit", "lower", 0.0F, lower);
            !err.empty()) {
            return {std::nullopt, err};
        }
        if (auto err = parseOptionalFloatAttr(limit_node, "limit", "upper", 0.0F, upper);
            !err.empty()) {
            return {std::nullopt, err};
        }
        if (auto err = parseOptionalFloatAttr(limit_node, "limit", "effort", 0.0F, effort);
            !err.empty()) {
            return {std::nullopt, err};
        }
        if (auto err = parseOptionalFloatAttr(limit_node, "limit", "velocity", 0.0F, velocity);
            !err.empty()) {
            return {std::nullopt, err};
        }
        joint.limit = Limit(lower, upper, effort, velocity);
    }

    if (auto mimic_node = xml_node.child("mimic")) {
        pugi::xml_attribute m_joint = mimic_node.attribute("joint");
        if (!m_joint || std::strlen(m_joint.as_string()) == 0) {
            return {std::nullopt,
                    fmt::format("Joint '{}': <mimic> is missing required 'joint' attribute",
                                joint_name)};
        }
        Mimic m;
        m.joint = m_joint.as_string();
        if (auto err =
                parseOptionalFloatAttr(mimic_node, "mimic", "multiplier", 1.0F, m.multiplier);
            !err.empty()) {
            return {std::nullopt, err};
        }
        if (auto err = parseOptionalFloatAttr(mimic_node, "mimic", "offset", 0.0F, m.offset);
            !err.empty()) {
            return {std::nullopt, err};
        }
        joint.mimic = m;
    }

    if (auto cal_node = xml_node.child("calibration")) {
        Calibration c;
        if (auto err = parseOptionalFloatAttr(cal_node, "calibration", "rising", 0.0F, c.rising);
            !err.empty()) {
            return {std::nullopt, err};
        }
        if (auto err = parseOptionalFloatAttr(cal_node, "calibration", "falling", 0.0F, c.falling);
            !err.empty()) {
            return {std::nullopt, err};
        }
        joint.calibration = c;
    }

    if (auto sc_node = xml_node.child("safety_controller")) {
        SafetyController sc;
        if (auto err = parseOptionalFloatAttr(sc_node, "safety_controller", "k_velocity", 0.0F,
                                              sc.k_velocity);
            !err.empty()) {
            return {std::nullopt, err};
        }
        if (auto err = parseOptionalFloatAttr(sc_node, "safety_controller", "k_position", 0.0F,
                                              sc.k_position);
            !err.empty()) {
            return {std::nullopt, err};
        }
        if (auto err = parseOptionalFloatAttr(sc_node, "safety_controller", "soft_lower_limit",
                                              0.0F, sc.soft_lower_limit);
            !err.empty()) {
            return {std::nullopt, err};
        }
        if (auto err = parseOptionalFloatAttr(sc_node, "safety_controller", "soft_upper_limit",
                                              0.0F, sc.soft_upper_limit);
            !err.empty()) {
            return {std::nullopt, err};
        }
        joint.safety_controller = sc;
    }

    return {joint, ""};
}

ParseResult<std::optional<Origin>> parseOrigin(const pugi::xml_node& xml_node) {
    if (!xml_node) return {std::optional<Origin>{std::nullopt}, ""};
    Origin origin;
    if (auto xyz_attr = xml_node.attribute("xyz")) {
        const char* val = xyz_attr.as_string();
        if (std::strlen(val) > 0 && !tryParseVec3(val, origin.xyz)) {
            return {std::nullopt, fmt::format("Invalid <origin> xyz attribute '{}'", val)};
        }
    }
    if (auto rpy_attr = xml_node.attribute("rpy")) {
        const char* val = rpy_attr.as_string();
        if (std::strlen(val) > 0 && !tryParseVec3(val, origin.rpy)) {
            return {std::nullopt, fmt::format("Invalid <origin> rpy attribute '{}'", val)};
        }
    }
    return {std::optional<Origin>{origin}, ""};
}

ParseResult<std::optional<Inertial>> parseInertial(const pugi::xml_node& xml_node) {
    if (!xml_node) return {std::optional<Inertial>{std::nullopt}, ""};

    auto origin_res = parseOrigin(xml_node.child("origin"));
    if (!origin_res.value) return {std::nullopt, origin_res.error};

    pugi::xml_node mass_node = xml_node.child("mass");
    if (!mass_node || !mass_node.attribute("value")) {
        return {std::nullopt, "<inertial> is missing <mass value=\"...\"/>"};
    }
    float mass = 0.0F;
    const char* mass_str = mass_node.attribute("value").as_string();
    if (!tryParseFloat(mass_str, mass)) {
        return {std::nullopt, fmt::format("Invalid <mass> value '{}'", mass_str)};
    }

    pugi::xml_node inertia_node = xml_node.child("inertia");
    if (!inertia_node) {
        return {std::nullopt, "<inertial> is missing <inertia .../>"};
    }

    auto parseInertiaAttr = [&](const char* attr_name, float& out) -> std::string {
        pugi::xml_attribute attr = inertia_node.attribute(attr_name);
        if (!attr) {
            return fmt::format("<inertia> is missing required '{}' attribute", attr_name);
        }
        if (!tryParseFloat(attr.as_string(), out)) {
            return fmt::format("Invalid <inertia> '{}' value '{}'", attr_name, attr.as_string());
        }
        return "";
    };

    float ixx = 0.0F, iyy = 0.0F, izz = 0.0F, ixy = 0.0F, ixz = 0.0F, iyz = 0.0F;
    if (auto err = parseInertiaAttr("ixx", ixx); !err.empty()) return {std::nullopt, err};
    if (auto err = parseInertiaAttr("iyy", iyy); !err.empty()) return {std::nullopt, err};
    if (auto err = parseInertiaAttr("izz", izz); !err.empty()) return {std::nullopt, err};
    if (auto err = parseInertiaAttr("ixy", ixy); !err.empty()) return {std::nullopt, err};
    if (auto err = parseInertiaAttr("ixz", ixz); !err.empty()) return {std::nullopt, err};
    if (auto err = parseInertiaAttr("iyz", iyz); !err.empty()) return {std::nullopt, err};

    Inertial inertial("0 0 0", "0 0 0", mass, ixx, iyy, izz, ixy, ixz, iyz);
    inertial.origin = (*origin_res.value).value_or(Origin{});
    return {std::optional<Inertial>{inertial}, ""};
}

ParseResult<Geometry> parseGeometry(const pugi::xml_node& geom_node, const std::string& urdf_dir) {
    if (!geom_node) {
        return {std::nullopt, "Missing <geometry> tag"};
    }

    Geometry geom;
    if (auto box_node = geom_node.child("box")) {
        pugi::xml_attribute size_attr = box_node.attribute("size");
        if (!size_attr) {
            return {std::nullopt, "<box> is missing required 'size' attribute"};
        }
        Vector3 size{};
        if (!tryParseVec3(size_attr.as_string(), size)) {
            return {std::nullopt, fmt::format("Invalid <box> size '{}'", size_attr.as_string())};
        }
        geom.type = std::make_shared<Box>(size);
    } else if (auto cyl_node = geom_node.child("cylinder")) {
        pugi::xml_attribute radius_attr = cyl_node.attribute("radius");
        pugi::xml_attribute length_attr = cyl_node.attribute("length");
        if (!radius_attr || !length_attr) {
            return {std::nullopt, "<cylinder> is missing required 'radius' or 'length' attribute"};
        }
        float radius = 0.0F;
        float length = 0.0F;
        if (!tryParseFloat(radius_attr.as_string(), radius)) {
            return {std::nullopt,
                    fmt::format("Invalid <cylinder> radius '{}'", radius_attr.as_string())};
        }
        if (!tryParseFloat(length_attr.as_string(), length)) {
            return {std::nullopt,
                    fmt::format("Invalid <cylinder> length '{}'", length_attr.as_string())};
        }
        auto cyl = std::make_shared<Cylinder>();
        cyl->radius = radius;
        cyl->length = length;
        geom.type = cyl;
    } else if (auto sph_node = geom_node.child("sphere")) {
        pugi::xml_attribute radius_attr = sph_node.attribute("radius");
        if (!radius_attr) {
            return {std::nullopt, "<sphere> is missing required 'radius' attribute"};
        }
        float radius = 0.0F;
        if (!tryParseFloat(radius_attr.as_string(), radius)) {
            return {std::nullopt,
                    fmt::format("Invalid <sphere> radius '{}'", radius_attr.as_string())};
        }
        geom.type = std::make_shared<Sphere>(radius);
    } else if (auto mesh_node = geom_node.child("mesh")) {
        pugi::xml_attribute fn_attr = mesh_node.attribute("filename");
        if (!fn_attr || std::strlen(fn_attr.as_string()) == 0) {
            return {std::nullopt, "<mesh> is missing required non-empty 'filename' attribute"};
        }
        std::string filename = fn_attr.as_string();
        std::string resolved = resolveFilePath(filename, urdf_dir);
        LOG_F(1, "Mesh: %s -> %s", filename.c_str(), resolved.c_str());
        Vector3 scale{1.0f, 1.0f, 1.0f};
        if (auto scale_attr = mesh_node.attribute("scale")) {
            if (!tryParseVec3(scale_attr.as_string(), scale)) {
                return {std::nullopt,
                        fmt::format("Invalid <mesh> scale '{}'", scale_attr.as_string())};
            }
        }
        geom.type = std::make_shared<Mesh>(filename.c_str(), resolved, scale);
    } else {
        return {std::nullopt,
                "<geometry> has unknown or missing shape tag (expected box, cylinder, sphere, or "
                "mesh)"};
    }

    return {geom, ""};
}

static std::string parseMaterialFields(const pugi::xml_node& mat_node, Material& mat) {
    if (auto color_node = mat_node.child("color")) {
        pugi::xml_attribute rgba_attr = color_node.attribute("rgba");
        if (!rgba_attr) {
            return fmt::format("Material '{}': <color> is missing 'rgba' attribute", mat.name);
        }
        Vector4 rgba{};
        if (!tryParseVec4(rgba_attr.as_string(), rgba)) {
            return fmt::format("Material '{}': invalid <color> rgba '{}'", mat.name,
                               rgba_attr.as_string());
        }
        mat.rgba = rgba;
    }

    if (auto texture_node = mat_node.child("texture")) {
        pugi::xml_attribute fn_attr = texture_node.attribute("filename");
        if (!fn_attr || std::strlen(fn_attr.as_string()) == 0) {
            return fmt::format("Material '{}': <texture> is missing non-empty 'filename' attribute",
                               mat.name);
        }
        mat.texture_file = fn_attr.as_string();
    }

    return "";
}

ParseResult<std::optional<Material>> parseMaterial(const pugi::xml_node& mat_node) {
    if (!mat_node) return {std::optional<Material>{std::nullopt}, ""};

    Material mat;
    mat.name = mat_node.attribute("name").as_string();
    if (mat.name.empty()) {
        return {std::nullopt, "Material must have a non-empty 'name' attribute"};
    }

    std::string err = parseMaterialFields(mat_node, mat);
    if (!err.empty()) {
        return {std::nullopt, err};
    }

    return {std::optional<Material>{mat}, ""};
}

Link xmlNodeToLink(const pugi::xml_node& xml_node, const std::string& urdf_dir) {
    auto res = parseLink(xml_node, urdf_dir);
    if (!res.value) {
        LOG_F(WARNING, "xmlNodeToLink failed: %s", res.error.c_str());
        return Link{};
    }
    return *res.value;
}

Joint xmlNodeToJoint(const pugi::xml_node& xml_node) {
    auto res = parseJoint(xml_node);
    if (!res.value) {
        LOG_F(WARNING, "xmlNodeToJoint failed: %s", res.error.c_str());
        return Joint("", "", "", "fixed");
    }
    return *res.value;
}

std::optional<Origin> xmlNodeToOrigin(const pugi::xml_node& xml_node) {
    auto res = parseOrigin(xml_node);
    if (!res.value) {
        LOG_F(WARNING, "xmlNodeToOrigin failed: %s", res.error.c_str());
        return std::nullopt;
    }
    return *res.value;
}

std::optional<Inertial> xmlNodeToInertial(const pugi::xml_node& xml_node) {
    auto res = parseInertial(xml_node);
    if (!res.value) {
        LOG_F(WARNING, "xmlNodeToInertial failed: %s", res.error.c_str());
        return std::nullopt;
    }
    return *res.value;
}

Geometry xmlNodeToGeometry(const pugi::xml_node& geom_node, const std::string& urdf_dir) {
    auto res = parseGeometry(geom_node, urdf_dir);
    if (!res.value) {
        LOG_F(WARNING, "xmlNodeToGeometry failed: %s", res.error.c_str());
        return Geometry{};
    }
    return *res.value;
}

std::optional<Material> xmlNodeToMaterial(const pugi::xml_node& mat_node) {
    auto res = parseMaterial(mat_node);
    if (!res.value) {
        LOG_F(WARNING, "xmlNodeToMaterial failed: %s", res.error.c_str());
        return std::nullopt;
    }
    return *res.value;
}

}  // namespace urdf
