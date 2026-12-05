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

static std::string trimAscii(const char* raw) {
    if (!raw) return "";
    std::string s(raw);
    size_t start = 0;
    while (start < s.size() && std::isspace(static_cast<unsigned char>(s[start]))) ++start;
    size_t end = s.size();
    while (end > start && std::isspace(static_cast<unsigned char>(s[end - 1]))) --end;
    return s.substr(start, end - start);
}

static bool isRequestedPackage(const std::filesystem::path& dir, const std::string& package_name) {
    if (package_name.empty()) return false;
    std::error_code ec;
    const std::filesystem::path manifest_path = dir / "package.xml";
    if (!std::filesystem::is_regular_file(manifest_path, ec)) return false;

    pugi::xml_document manifest;
    if (!manifest.load_file(manifest_path.c_str())) return false;
    return trimAscii(manifest.child("package").child("name").text().as_string()) == package_name;
}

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
                return (dir / relative_path).string();
            }
            fs::path parent = dir.parent_path();
            if (parent == dir) break;
            dir = parent;
        }

        // 2. Search ROS 1 ROS_PACKAGE_PATH (entries may be package roots or parent directories).
        std::string resolved;
        forEachEnvPathEntry("ROS_PACKAGE_PATH", [&](const fs::path& root) {
            if (isRequestedPackage(root, package_name)) {
                resolved = (root / relative_path).string();
                return true;
            }
            if (isRequestedPackage(root / package_name, package_name)) {
                resolved = (root / package_name / relative_path).string();
                return true;
            }
            return false;
        });
        if (!resolved.empty()) return resolved;

        // 3. Search ROS 2 AMENT_PREFIX_PATH (<prefix>/share/<package_name>).
        forEachEnvPathEntry("AMENT_PREFIX_PATH", [&](const fs::path& prefix) {
            fs::path pkg_dir = prefix / "share" / package_name;
            if (isRequestedPackage(pkg_dir, package_name)) {
                resolved = (pkg_dir / relative_path).string();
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
                return (sibling / relative_path).string();
            }
            fs::path parent = dir.parent_path();
            if (parent == dir) break;
            dir = parent;
        }

        LOG_F(WARNING, "Could not find package '%s' for '%s', treating as relative to URDF dir",
              package_name.c_str(), mesh_filename.c_str());
        return (fs::path(urdf_dir) / relative_path).string();
    }

    if (fs::path(mesh_filename).is_absolute()) {
        return mesh_filename;
    }

    return (fs::path(urdf_dir) / mesh_filename).string();
}

static std::string parseMaterialFields(const pugi::xml_node& mat_node, Material& mat);
static ParseResult<Link> parseLinkInternal(
    const pugi::xml_node& xml_node, const std::string& urdf_dir,
    const std::map<const void*, std::string>* anonymous_material_names);

static std::string makeAnonymousInlineMaterialName(const std::map<std::string, Material>& materials,
                                                   size_t& counter) {
    std::string name;
    do {
        name = fmt::format("__inline_material_{}", counter++);
    } while (materials.find(name) != materials.end());
    return name;
}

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
        if (!mat_res) return {std::nullopt, mat_res.error};
        if (*mat_res.value) {
            materials.insert({(*mat_res.value)->name, **mat_res.value});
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
                    if (!mat_res) return {std::nullopt, mat_res.error};
                    if (*mat_res.value) {
                        materials.insert({(*mat_res.value)->name, **mat_res.value});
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
        if (!link_res) return {std::nullopt, link_res.error};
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
        if (!joint_res) return {std::nullopt, joint_res.error};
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
    while (not deq.empty()) {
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
    std::string urdf_dir = std::filesystem::path(urdf_file).parent_path().string();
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
    if (!inertial_res) {
        return {std::nullopt, fmt::format("Link '{}': {}", link.name, inertial_res.error)};
    }
    link.inertial = *inertial_res.value;

    for (const auto& vis_node : xml_node.children("visual")) {
        Visual vis{};

        // --- Name
        std::string visual_name = vis_node.attribute("name").as_string();
        if (not visual_name.empty()) vis.name = visual_name;

        // --- Origin
        auto ori_res = parseOrigin(vis_node.child("origin"));
        if (!ori_res) {
            return {std::nullopt, fmt::format("Link '{}': visual {}", link.name, ori_res.error)};
        }
        vis.origin = *ori_res.value;

        // --- Geometry
        auto geom_res = parseGeometry(vis_node.child("geometry"), urdf_dir);
        if (!geom_res) {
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
        if (not collision_name.empty()) col.name = collision_name;

        // --- Origin
        auto ori_res = parseOrigin(col_node.child("origin"));
        if (!ori_res) {
            return {std::nullopt, fmt::format("Link '{}': collision {}", link.name, ori_res.error)};
        }
        col.origin = *ori_res.value;

        // --- Geometry
        auto geom_res = parseGeometry(col_node.child("geometry"), urdf_dir);
        if (!geom_res) {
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
    if (!type_attr || std::strlen(type_attr.as_string()) == 0) {
        return {std::nullopt,
                fmt::format("Joint '{}': missing required 'type' attribute", joint_name)};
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
    if (!origin_res) {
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
    if (!origin_res) return {std::nullopt, origin_res.error};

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
    if (!res) {
        LOG_F(WARNING, "xmlNodeToLink failed: %s", res.error.c_str());
        return Link{};
    }
    return *res.value;
}

Joint xmlNodeToJoint(const pugi::xml_node& xml_node) {
    auto res = parseJoint(xml_node);
    if (!res) {
        LOG_F(WARNING, "xmlNodeToJoint failed: %s", res.error.c_str());
        return Joint("", "", "", "fixed");
    }
    return *res.value;
}

std::optional<Origin> xmlNodeToOrigin(const pugi::xml_node& xml_node) {
    auto res = parseOrigin(xml_node);
    if (!res) {
        LOG_F(WARNING, "xmlNodeToOrigin failed: %s", res.error.c_str());
        return std::nullopt;
    }
    return *res.value;
}

std::optional<Inertial> xmlNodeToInertial(const pugi::xml_node& xml_node) {
    auto res = parseInertial(xml_node);
    if (!res) {
        LOG_F(WARNING, "xmlNodeToInertial failed: %s", res.error.c_str());
        return std::nullopt;
    }
    return *res.value;
}

Geometry xmlNodeToGeometry(const pugi::xml_node& geom_node, const std::string& urdf_dir) {
    auto res = parseGeometry(geom_node, urdf_dir);
    if (!res) {
        LOG_F(WARNING, "xmlNodeToGeometry failed: %s", res.error.c_str());
        return Geometry{};
    }
    return *res.value;
}

std::optional<Material> xmlNodeToMaterial(const pugi::xml_node& mat_node) {
    auto res = parseMaterial(mat_node);
    if (!res) {
        LOG_F(WARNING, "xmlNodeToMaterial failed: %s", res.error.c_str());
        return std::nullopt;
    }
    return *res.value;
}

static void serializeRobotToDoc(const Robot& robot, pugi::xml_document& out_doc) {
    const LinkNodePtr root_node = robot.getRoot();

    pugi::xml_node robot_root = out_doc.append_child("robot");
    const std::string& robot_name = robot.getName();
    robot_root.append_attribute("name") = robot_name.empty() ? "robot" : robot_name.c_str();

    if (root_node) {
        // Write links first so their serialized order is stable and independent of joints.
        std::deque<LinkNodePtr> deq{root_node};
        while (not deq.empty()) {
            auto current_link = deq.front();
            deq.pop_front();

            pugi::xml_node link_node = robot_root.append_child("link");
            linkToXmlNode(link_node, current_link->link);

            for (const auto& joint : current_link->children) {
                deq.push_back(joint->child);
            }
        }

        // Write joints in a separate pass because they are children of links in memory.
        deq = std::deque<LinkNodePtr>{root_node};
        while (not deq.empty()) {
            auto current_link = deq.front();
            deq.pop_front();

            for (const auto& joint : current_link->children) {
                pugi::xml_node joint_node = robot_root.append_child("joint");
                jointToXmlNode(joint_node, joint->joint);

                deq.push_back(joint->child);
            }
        }
    }

    // Materials are global URDF children rather than nested visual properties.
    for (const auto& mat : robot.getMaterials()) {
        pugi::xml_node mat_node = robot_root.append_child("material");
        materialToXmlNode(mat_node, mat.second);
    }

    auto appendRawXml = [&](const std::vector<std::string>& snippets) {
        for (const auto& raw_xml : snippets) {
            pugi::xml_document raw_doc;
            raw_doc.load_string(raw_xml.c_str());
            if (raw_doc.first_child()) {
                robot_root.append_copy(raw_doc.first_child());
            }
        }
    };

    // Reparse preserved XML before copying it into this document's ownership.
    appendRawXml(robot.getTransmissions());
    appendRawXml(robot.getExtraXml());
}

std::string exportRobotToString(const Robot& robot) {
    pugi::xml_document out_doc;
    serializeRobotToDoc(robot, out_doc);
    std::ostringstream oss;
    out_doc.save(oss);
    return oss.str();
}

bool exportRobot(const Robot& robot, std::string out_filename) {
    pugi::xml_document out_doc;
    serializeRobotToDoc(robot, out_doc);

    if (!out_doc.save_file(out_filename.c_str())) {
        LOG_F(ERROR, "File %s could not be opened or written!", out_filename.c_str());
        return false;
    }
    return true;
}

void linkToXmlNode(pugi::xml_node& xml_node, const Link& link) {
    xml_node.set_name("link");
    xml_node.append_attribute("name") = link.name.c_str();

    if (link.inertial) {
        pugi::xml_node inertial_node = xml_node.append_child("inertial");
        inertialToXmlNode(inertial_node, *link.inertial);
    }

    for (const Visual& vis : link.visual) {
        pugi::xml_node visual_node = xml_node.append_child("visual");
        if (vis.name) {
            visual_node.append_attribute("name") = vis.name->c_str();
        }
        if (vis.origin) {
            pugi::xml_node origin_node = visual_node.append_child("origin");
            originToXmlNode(origin_node, *vis.origin);
        }
        pugi::xml_node geometry_node = visual_node.append_child("geometry");
        geometryToXmlNode(geometry_node, vis.geometry);
        if (vis.material_name) {
            visual_node.append_child("material").append_attribute("name") =
                vis.material_name->c_str();
        }
    }

    for (const Collision& col : link.collision) {
        pugi::xml_node collision_node = xml_node.append_child("collision");

        if (col.name) {
            collision_node.append_attribute("name") = col.name->c_str();
        }

        if (col.origin) {
            pugi::xml_node origin_node = collision_node.append_child("origin");
            originToXmlNode(origin_node, *col.origin);
        }

        pugi::xml_node geometry_node = collision_node.append_child("geometry");
        geometryToXmlNode(geometry_node, col.geometry);
    }

    if (not xml_node) LOG_F(ERROR, "Link node is empty!");
}

void jointToXmlNode(pugi::xml_node& joint_node, const Joint& joint) {
    joint_node.set_name("joint");
    joint_node.append_attribute("name") = joint.name.c_str();
    switch (joint.type) {
        case Joint::kRevolute:
            joint_node.append_attribute("type") = "revolute";
            break;
        case Joint::kContinuous:
            joint_node.append_attribute("type") = "continuous";
            break;
        case Joint::kPrismatic:
            joint_node.append_attribute("type") = "prismatic";
            break;
        case Joint::kFixed:
            joint_node.append_attribute("type") = "fixed";
            break;
        case Joint::kFloating:
            joint_node.append_attribute("type") = "floating";
            break;
        case Joint::kPlanar:
            joint_node.append_attribute("type") = "planar";
            break;
        default:
            LOG_F(ERROR, "Unknown joint type.");
    }

    pugi::xml_node parent_node = joint_node.append_child("parent");
    parent_node.append_attribute("link") = joint.parent.c_str();
    pugi::xml_node child_node = joint_node.append_child("child");
    child_node.append_attribute("link") = joint.child.c_str();

    if (joint.origin) {
        pugi::xml_node origin_node = joint_node.append_child("origin");
        originToXmlNode(origin_node, *joint.origin);
    }

    if (joint.axis) {
        pugi::xml_node axis_node = joint_node.append_child("axis");
        axis_node.append_attribute("xyz") =
            fmt::format("{} {} {}", joint.axis->xyz.x, joint.axis->xyz.y, joint.axis->xyz.z)
                .c_str();
    }

    if (joint.dynamics) {
        pugi::xml_node dynamics_node = joint_node.append_child("dynamics");
        dynamics_node.append_attribute("damping") = joint.dynamics->damping;
        dynamics_node.append_attribute("friction") = joint.dynamics->friction;
    }

    if (joint.limit) {
        pugi::xml_node limit_node = joint_node.append_child("limit");
        limit_node.append_attribute("lower") = joint.limit->lower;
        limit_node.append_attribute("upper") = joint.limit->upper;
        limit_node.append_attribute("effort") = joint.limit->effort;
        limit_node.append_attribute("velocity") = joint.limit->velocity;
    }

    if (joint.mimic) {
        pugi::xml_node mimic_node = joint_node.append_child("mimic");
        mimic_node.append_attribute("joint") = joint.mimic->joint.c_str();
        mimic_node.append_attribute("multiplier") = joint.mimic->multiplier;
        mimic_node.append_attribute("offset") = joint.mimic->offset;
    }

    if (joint.calibration) {
        pugi::xml_node cal_node = joint_node.append_child("calibration");
        cal_node.append_attribute("rising") = joint.calibration->rising;
        cal_node.append_attribute("falling") = joint.calibration->falling;
    }

    if (joint.safety_controller) {
        pugi::xml_node sc_node = joint_node.append_child("safety_controller");
        sc_node.append_attribute("k_velocity") = joint.safety_controller->k_velocity;
        sc_node.append_attribute("k_position") = joint.safety_controller->k_position;
        sc_node.append_attribute("soft_lower_limit") = joint.safety_controller->soft_lower_limit;
        sc_node.append_attribute("soft_upper_limit") = joint.safety_controller->soft_upper_limit;
    }
}

void inertialToXmlNode(pugi::xml_node& xml_node, const Inertial& inertial) {
    xml_node.set_name("inertial");

    pugi::xml_node mass_node = xml_node.append_child("mass");
    mass_node.append_attribute("value") = inertial.mass;

    pugi::xml_node inertia_node = xml_node.append_child("inertia");
    inertia_node.append_attribute("ixx") = inertial.inertia.ixx;
    inertia_node.append_attribute("iyy") = inertial.inertia.iyy;
    inertia_node.append_attribute("izz") = inertial.inertia.izz;
    inertia_node.append_attribute("ixy") = inertial.inertia.ixy;
    inertia_node.append_attribute("ixz") = inertial.inertia.ixz;
    inertia_node.append_attribute("iyz") = inertial.inertia.iyz;

    pugi::xml_node origin_node = xml_node.append_child("origin");
    originToXmlNode(origin_node, inertial.origin);
}

void originToXmlNode(pugi::xml_node& xml_node, const Origin& origin) {
    xml_node.set_name("origin");

    xml_node.append_attribute("xyz") =
        fmt::format("{} {} {}", origin.xyz.x, origin.xyz.y, origin.xyz.z).c_str();
    xml_node.append_attribute("rpy") =
        fmt::format("{} {} {}", origin.rpy.x, origin.rpy.y, origin.rpy.z).c_str();
}

void geometryToXmlNode(pugi::xml_node& xml_node, const Geometry& geometry) {
    xml_node.set_name("geometry");

    if (auto box = std::dynamic_pointer_cast<Box>(geometry.type)) {
        pugi::xml_node box_node = xml_node.append_child("box");
        box_node.append_attribute("size") =
            fmt::format("{} {} {}", box->size.x, box->size.y, box->size.z).c_str();
    } else if (auto cylinder = std::dynamic_pointer_cast<Cylinder>(geometry.type)) {
        pugi::xml_node cylinder_node = xml_node.append_child("cylinder");
        cylinder_node.append_attribute("radius") = fmt::format("{}", cylinder->radius).c_str();
        cylinder_node.append_attribute("length") = fmt::format("{}", cylinder->length).c_str();
    } else if (auto sphere = std::dynamic_pointer_cast<Sphere>(geometry.type)) {
        pugi::xml_node sphere_node = xml_node.append_child("sphere");
        sphere_node.append_attribute("radius") = fmt::format("{}", sphere->radius).c_str();
    } else if (auto mesh = std::dynamic_pointer_cast<Mesh>(geometry.type)) {
        pugi::xml_node mesh_node = xml_node.append_child("mesh");
        mesh_node.append_attribute("filename") = mesh->filename.c_str();
        if (mesh->scale.x != 1.0f || mesh->scale.y != 1.0f || mesh->scale.z != 1.0f) {
            mesh_node.append_attribute("scale") =
                fmt::format("{} {} {}", mesh->scale.x, mesh->scale.y, mesh->scale.z).c_str();
        }
    } else {
        LOG_F(WARNING, "Geometry type not implemented yet");
    }
}

void materialToXmlNode(pugi::xml_node& xml_node, const Material& material) {
    xml_node.set_name("material");
    xml_node.append_attribute("name") = material.name.c_str();
    if (material.rgba) {
        pugi::xml_node color_node = xml_node.append_child("color");
        color_node.append_attribute("rgba") =
            fmt::format("{} {} {} {}", material.rgba->x, material.rgba->y, material.rgba->z,
                        material.rgba->w)
                .c_str();
    }
    if (material.texture_file) {
        pugi::xml_node texture_node = xml_node.append_child("texture");
        texture_node.append_attribute("filename") = material.texture_file->c_str();
    }
}

}  // namespace urdf
