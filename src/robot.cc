#include <external/par_shapes.h>
#include <fmt/format.h>
#include <import_mesh.h>
#include <raylib.h>
#include <raymath.h>
#include <rlgl.h>
#include <robot.h>

#include <cfloat>
#include <cmath>
#include <cstring>
#include <deque>
#include <filesystem>
#include <functional>
#include <loguru.hpp>
#include <map>
#include <set>
#include <sstream>
#include <utility>

namespace urdf {
using std::string;

constexpr float kDefaultGeometrySize = 1.0F;
constexpr int kMeshSubdivisions = 32;

static inline Matrix MatMul(const Matrix& left, const Matrix& right) {
    // raylib's MatrixMultiply arguments are reversed relative to the
    // mathematical expression: MatrixMultiply(a, b) computes b * a.
    return MatrixMultiply(right, left);
}

static Matrix geometryLocalTransform(const Geometry& geometry) {
    const auto mesh = std::dynamic_pointer_cast<Mesh>(geometry.type);
    if (!mesh) return MatrixIdentity();

    return MatrixScale(mesh->scale.x, mesh->scale.y, mesh->scale.z);
}

static bool tryParseFloat(const char* s, float& f) {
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

static bool tryParseVec3(const char* s, Vector3& vec) {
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

static bool tryParseVec4(const char* s, Vector4& vec) {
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

std::string resolveFilePath(const std::string& mesh_filename, const std::string& urdf_dir) {
    namespace fs = std::filesystem;

    const std::string package_prefix = "package://";
    if (mesh_filename.rfind(package_prefix, 0) == 0) {
        std::string remainder = mesh_filename.substr(package_prefix.size());
        auto slash_pos = remainder.find('/');
        std::string relative_path =
            (slash_pos != std::string::npos) ? remainder.substr(slash_pos + 1) : "";

        // The package name is not needed: package.xml identifies the package
        // root, and the remainder is relative to that root.
        fs::path dir = urdf_dir;
        while (!dir.empty()) {
            if (fs::exists(dir / "package.xml")) {
                return (dir / relative_path).string();
            }
            fs::path parent = dir.parent_path();
            if (parent == dir) break;
            dir = parent;
        }

        LOG_F(WARNING, "Could not find package.xml for '%s', treating as relative to URDF dir",
              mesh_filename.c_str());
        return (fs::path(urdf_dir) / relative_path).string();
    }

    if (fs::path(mesh_filename).is_absolute()) {
        return mesh_filename;
    }

    return (fs::path(urdf_dir) / mesh_filename).string();
}

Origin::Origin() : xyz{}, rpy{} {}

Origin::Origin(const char* xyz_s, const char* rpy_s) {
    xyz.x = xyz.y = xyz.z = 0.0F;
    rpy.x = rpy.y = rpy.z = 0.0F;

    if (!xyz_s || std::strlen(xyz_s) == 0) {
        LOG_F(WARNING, "Origin xyz is empty");
    } else if (!tryParseVec3(xyz_s, xyz)) {
        LOG_F(WARNING, "Invalid origin xyz: '%s'", xyz_s);
    }

    if (!rpy_s || std::strlen(rpy_s) == 0) {
        LOG_F(WARNING, "Origin rpy is empty");
    } else if (!tryParseVec3(rpy_s, rpy)) {
        LOG_F(WARNING, "Invalid origin rpy: '%s'", rpy_s);
    }
}

Origin::Origin(const Vector3& xyz, const Vector3& rpy) : xyz(xyz), rpy(rpy) {}

Matrix Origin::toMatrix() const {
    Matrix rot_mat{MatrixRotateZYX(rpy)};
    Matrix pos_mat{MatrixTranslate(xyz.x, xyz.y, xyz.z)};
    return MatrixMultiply(rot_mat, pos_mat);
}

Box::Box() { size.x = size.y = size.z = kDefaultGeometrySize; }

Box::Box(const char* _size) {
    size.x = size.y = size.z = kDefaultGeometrySize;
    if (!_size || !tryParseVec3(_size, size)) {
        LOG_F(WARNING, "Invalid box size: '%s'", _size ? _size : "(null)");
    }
}

Box::Box(const Vector3& size) : size(size) {}

Model Box::generateGeometry() {
    ::Mesh mesh = GenMeshCube(size.x, size.y, size.z);
    return LoadModelFromMesh(mesh);
}

Cylinder::Cylinder() { radius = length = kDefaultGeometrySize; }

Cylinder::Cylinder(const char* _radius, const char* _length) {
    radius = length = 0.0F;
    if (_radius && !tryParseFloat(_radius, radius)) {
        LOG_F(WARNING, "Invalid cylinder radius: '%s'", _radius);
    }
    if (_length && !tryParseFloat(_length, length)) {
        LOG_F(WARNING, "Invalid cylinder length: '%s'", _length);
    }
}

Model Cylinder::generateGeometry() {
    ::Mesh mesh = GenMeshCenteredCylinder(radius, length, kMeshSubdivisions);
    return LoadModelFromMesh(mesh);
}

Sphere::Sphere() { radius = kDefaultGeometrySize; }

Sphere::Sphere(const char* _radius) {
    radius = kDefaultGeometrySize;
    if (!_radius || !tryParseFloat(_radius, radius)) {
        LOG_F(WARNING, "Invalid sphere radius: '%s'", _radius ? _radius : "(null)");
    }
}

Sphere::Sphere(float _radius) : radius(_radius) {}

Model Sphere::generateGeometry() {
    ::Mesh mesh = GenMeshSphere(radius, kMeshSubdivisions, kMeshSubdivisions);
    return LoadModelFromMesh(mesh);
}

Mesh::Mesh(const char* filename, const std::string& resolved_path, const Vector3& scale)
    : filename(filename ? filename : ""),
      resolved_path(resolved_path.empty() ? (filename ? filename : "") : resolved_path),
      scale(scale) {}

Model Mesh::generateGeometry() {
    Model model = LoadModelFromFile(resolved_path);
    model.transform = MatrixMultiply(MatrixScale(scale.x, scale.y, scale.z), model.transform);
    return model;
}

Inertia::Inertia(float ixx, float iyy, float izz, float ixy, float ixz, float iyz)
    : ixx(ixx), iyy(iyy), izz(izz), ixy(ixy), ixz(ixz), iyz(iyz) {}

Inertial::Inertial(const char* xyz, const char* rpy, float mass, float ixx, float iyy, float izz,
                   float ixy, float ixz, float iyz)
    : origin(xyz, rpy), mass(mass), inertia(ixx, iyy, izz, ixy, ixz, iyz) {}

Axis::Axis() : xyz{1.0F, 0.0F, 0.0F} {}

Axis::Axis(const Vector3& _xyz) : xyz(_xyz) {}

Axis::Axis(const char* s_xyz) : xyz{1.0F, 0.0F, 0.0F} {
    if (!s_xyz || !tryParseVec3(s_xyz, xyz)) {
        LOG_F(WARNING, "Invalid axis xyz: '%s'", s_xyz ? s_xyz : "(null)");
    }
}

Dynamics::Dynamics() : damping(0.0F), friction(0.0F) {}

Dynamics::Dynamics(float _damping, float _friction) : damping(_damping), friction(_friction) {}

Limit::Limit(float _lower, float _upper, float _effort, float _velocity)
    : lower(_lower), upper(_upper), effort(_effort), velocity(_velocity) {}

Link::Link(string name) : name(std::move(name)) {}

Joint::Joint(const char* _name, const char* _parent, const char* _child, const char* _type)
    : name(_name ? _name : ""), parent(_parent ? _parent : ""), child(_child ? _child : "") {
    std::string stype(_type ? _type : "");
    if (stype == "revolute") {
        type = kRevolute;
    } else if (stype == "continuous") {
        type = kContinuous;
    } else if (stype == "prismatic") {
        type = kPrismatic;
    } else if (stype == "fixed") {
        type = kFixed;
    } else if (stype == "floating") {
        type = kFloating;
    } else if (stype == "planar") {
        type = kPlanar;
    } else {
        LOG_F(WARNING, "Unknown joint type: %s", _type);
        type = kFixed;
    }
}

LinkNode::LinkNode() : link("New link"), w_T_l(MatrixIdentity()) {}

LinkNode::LinkNode(Link link, JointNodePtr parent_joint)
    : link(std::move(link)), parent(parent_joint), w_T_l(MatrixIdentity()) {}

void LinkNode::addVisual() {
    link.visual.emplace_back();
    link.visual.back().geometry.type = std::make_shared<urdf::Box>();
    visual_models.push_back(link.visual.back().geometry.type->generateGeometry());
}

void LinkNode::deleteVisual(int i) {
    link.visual.erase(link.visual.begin() + i);
    UnloadModel(visual_models[i]);
    visual_models.erase(visual_models.begin() + i);
}

void LinkNode::addCollision() {
    link.collision.emplace_back();
    link.collision.back().geometry.type = std::make_shared<urdf::Box>();
    collision_models.push_back(link.collision.back().geometry.type->generateGeometry());
}

void LinkNode::deleteCollision(int i) {
    link.collision.erase(link.collision.begin() + i);
    UnloadModel(collision_models[i]);
    collision_models.erase(collision_models.begin() + i);
}

JointNode::JointNode(Joint joint, LinkNodePtr parent, LinkNodePtr child)
    : joint(std::move(joint)), parent(parent), child(std::move(child)) {}

Inertia computeInertia(float mass, const GeometryTypePtr& geometry) {
    if (auto box = std::dynamic_pointer_cast<Box>(geometry)) {
        float x2 = box->size.x * box->size.x;
        float y2 = box->size.y * box->size.y;
        float z2 = box->size.z * box->size.z;
        float k = mass / 12.0f;
        return Inertia(k * (y2 + z2), k * (x2 + z2), k * (x2 + y2), 0, 0, 0);
    }
    if (auto cyl = std::dynamic_pointer_cast<Cylinder>(geometry)) {
        float r2 = cyl->radius * cyl->radius;
        float h2 = cyl->length * cyl->length;
        float ixx = mass / 12.0f * (3.0f * r2 + h2);
        float izz = mass * r2 / 2.0f;
        return Inertia(ixx, ixx, izz, 0, 0, 0);
    }
    if (auto sph = std::dynamic_pointer_cast<Sphere>(geometry)) {
        float r2 = sph->radius * sph->radius;
        float val = 2.0f / 5.0f * mass * r2;
        return Inertia(val, val, val, 0, 0, 0);
    }
    return Inertia(0, 0, 0, 0, 0, 0);
}

GeometryTypePtr cloneGeometry(const GeometryTypePtr& src) {
    if (auto box = std::dynamic_pointer_cast<Box>(src)) {
        return std::make_shared<Box>(box->size);
    }
    if (auto cyl = std::dynamic_pointer_cast<Cylinder>(src)) {
        auto c = std::make_shared<Cylinder>();
        c->radius = cyl->radius;
        c->length = cyl->length;
        return c;
    }
    if (auto sph = std::dynamic_pointer_cast<Sphere>(src)) {
        return std::make_shared<Sphere>(sph->radius);
    }
    if (auto mesh = std::dynamic_pointer_cast<Mesh>(src)) {
        return std::make_shared<Mesh>(mesh->filename.c_str(), mesh->resolved_path, mesh->scale);
    }
    if (src) {
        return src->clone();
    }
    return nullptr;
}

static std::string deduplicateName(const std::string& base, const std::set<std::string>& existing) {
    if (existing.count(base) == 0) return base;
    std::string candidate = base + "_copy";
    if (existing.count(candidate) == 0) return candidate;
    for (int i = 2;; ++i) {
        candidate = base + "_copy" + std::to_string(i);
        if (existing.count(candidate) == 0) return candidate;
    }
}

JointNodePtr cloneSubtree(const LinkNodePtr& source, const LinkNodePtr& attach_parent,
                          const RobotPtr& robot) {
    // Names are global within a URDF, so reserve every existing name before
    // cloning any nodes.
    std::set<std::string> link_names;
    std::set<std::string> joint_names;
    robot->forEveryLink([&](const LinkNodePtr& l) { link_names.insert(l->link.name); });
    robot->forEveryJoint([&](const JointNodePtr& j) { joint_names.insert(j->joint.name); });

    // Clone the source joint's child link, then repeat for each descendant.
    std::function<JointNodePtr(const JointNodePtr&, const LinkNodePtr&)> recurse =
        [&](const JointNodePtr& src_joint, const LinkNodePtr& new_parent) -> JointNodePtr {
        const LinkNodePtr& src_link = src_joint->child;

        // Geometry uses shared pointers, so each visual and collision needs an
        // independent geometry object instead of a shallow copy.
        Link new_link;
        std::string link_name = deduplicateName(src_link->link.name, link_names);
        link_names.insert(link_name);
        new_link.name = link_name;
        new_link.inertial = src_link->link.inertial;

        for (const Visual& vis : src_link->link.visual) {
            Visual new_vis = vis;
            new_vis.geometry.type = cloneGeometry(vis.geometry.type);
            new_link.visual.push_back(new_vis);
        }
        for (const Collision& col : src_link->link.collision) {
            Collision new_col = col;
            new_col.geometry.type = cloneGeometry(col.geometry.type);
            new_link.collision.push_back(new_col);
        }

        auto new_link_node = std::make_shared<LinkNode>(std::move(new_link), nullptr);

        // Rebuild the joint endpoints because the cloned link has a new name.
        std::string jname = deduplicateName(src_joint->joint.name, joint_names);
        joint_names.insert(jname);
        Joint new_joint(jname.c_str(), new_parent->link.name.c_str(),
                        new_link_node->link.name.c_str(), "fixed");
        new_joint.type = src_joint->joint.type;
        new_joint.origin = src_joint->joint.origin;
        new_joint.axis = src_joint->joint.axis;
        new_joint.dynamics = src_joint->joint.dynamics;
        new_joint.limit = src_joint->joint.limit;
        new_joint.mimic = src_joint->joint.mimic;
        new_joint.calibration = src_joint->joint.calibration;
        new_joint.safety_controller = src_joint->joint.safety_controller;

        auto new_joint_node =
            std::make_shared<JointNode>(std::move(new_joint), new_parent, new_link_node);
        new_link_node->parent = new_joint_node;

        // Attach recursively cloned descendants beneath the new link.
        for (const auto& child_joint : src_link->children) {
            auto cloned_child = recurse(child_joint, new_link_node);
            new_link_node->children.push_back(cloned_child);
        }

        return new_joint_node;
    };

    // A root link has no incoming joint, so only non-root subtrees are cloneable.
    auto parent_joint = source->parent.lock();
    if (!parent_joint) return nullptr;
    return recurse(parent_joint, attach_parent);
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
    for (const pugi::xml_node& link : robot_el.children("link")) {
        for (const pugi::xml_node& vis : link.children("visual")) {
            const pugi::xml_node& mat_node = vis.child("material");
            if (mat_node && (mat_node.child("color") || mat_node.child("texture"))) {
                auto mat_res = parseMaterial(mat_node);
                if (!mat_res) return {std::nullopt, mat_res.error};
                if (*mat_res.value) {
                    materials.insert({(*mat_res.value)->name, **mat_res.value});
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
        auto link_res = parseLink(link_node, urdf_dir);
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

ParseResult<Link> parseLink(const pugi::xml_node& xml_node, const std::string& urdf_dir) {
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
                return {std::nullopt,
                        fmt::format(
                            "Link '{}': visual <material> must have a non-empty 'name' attribute",
                            link.name)};
            }
            if (mat_node.child("color") || mat_node.child("texture")) {
                auto mat_res = parseMaterial(mat_node);
                if (!mat_res) {
                    return {std::nullopt,
                            fmt::format("Link '{}': visual {}", link.name, mat_res.error)};
                }
            }
            vis.material_name = mat_name;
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

ParseResult<std::optional<Material>> parseMaterial(const pugi::xml_node& mat_node) {
    if (!mat_node) return {std::optional<Material>{std::nullopt}, ""};

    Material mat;
    mat.name = mat_node.attribute("name").as_string();
    if (mat.name.empty()) {
        return {std::nullopt, "Material must have a non-empty 'name' attribute"};
    }

    if (auto color_node = mat_node.child("color")) {
        pugi::xml_attribute rgba_attr = color_node.attribute("rgba");
        if (!rgba_attr) {
            return {std::nullopt,
                    fmt::format("Material '{}': <color> is missing 'rgba' attribute", mat.name)};
        }
        Vector4 rgba{};
        if (!tryParseVec4(rgba_attr.as_string(), rgba)) {
            return {std::nullopt, fmt::format("Material '{}': invalid <color> rgba '{}'", mat.name,
                                              rgba_attr.as_string())};
        }
        mat.rgba = rgba;
    }

    if (auto texture_node = mat_node.child("texture")) {
        pugi::xml_attribute fn_attr = texture_node.attribute("filename");
        if (!fn_attr || std::strlen(fn_attr.as_string()) == 0) {
            return {
                std::nullopt,
                fmt::format("Material '{}': <texture> is missing non-empty 'filename' attribute",
                            mat.name)};
        }
        mat.texture_file = fn_attr.as_string();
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

Robot::Robot(LinkNodePtr root, const std::map<std::string, Material>& materials)
    : root_(std::move(root)), materials_(materials) {}

Robot::~Robot() {
    auto func = [&](const LinkNodePtr& link) {
        for (const Model& mod : link->visual_models) {
            UnloadModel(mod);
        }
        for (const Model& mod : link->collision_models) {
            UnloadModel(mod);
        }
    };

    forEveryLink(func);

    for (auto& [name, tex] : loaded_textures_) {
        UnloadTexture(tex);
    }
}

void Robot::forwardKinematics() { forwardKinematics(root_); }

// Recursively computes forward kinematics from link.
//
// For each child joint, w_T_child = w_T_parent * p_T_joint * j_T_child,
// where p_T_joint is the joint origin and j_T_child is the joint motion.
// Visual and collision origins are then composed in the child-link frame.
void Robot::forwardKinematics(LinkNodePtr& link) {
    if (!link) return;

    // Walk up to the tree root so mimic targets in sibling branches can be resolved.
    LinkNodePtr tree_root = link;
    while (tree_root) {
        auto p_joint = tree_root->parent.lock();
        if (!p_joint) break;
        auto p_link = p_joint->parent.lock();
        if (!p_link) break;
        tree_root = p_link;
    }

    std::map<std::string, JointNodePtr> joints_by_name;
    {
        std::deque<LinkNodePtr> deq{tree_root};
        while (!deq.empty()) {
            auto cur = deq.front();
            deq.pop_front();
            for (const auto& jn : cur->children) {
                if (!jn) continue;
                joints_by_name[jn->joint.name] = jn;
                if (jn->child) deq.push_back(jn->child);
            }
        }
    }

    // Resolve effective joint positions, evaluating chained <mimic> relations safely.
    std::function<float(const JointNodePtr&, std::set<const JointNode*>&)> resolve_q =
        [&](const JointNodePtr& jn, std::set<const JointNode*>& visiting) -> float {
        if (!jn->joint.mimic || jn->joint.mimic->joint.empty()) {
            return jn->q;
        }
        auto it = joints_by_name.find(jn->joint.mimic->joint);
        if (it == joints_by_name.end() || !visiting.insert(jn.get()).second) {
            return jn->q;
        }
        float target_q = resolve_q(it->second, visiting);
        visiting.erase(jn.get());
        return jn->joint.mimic->multiplier * target_q + jn->joint.mimic->offset;
    };

    auto update_link_models = [](const LinkNodePtr& node) {
        for (size_t i = 0; i < node->visual_models.size() && i < node->link.visual.size(); ++i) {
            const Matrix l_t_v = originToMatrix(node->link.visual[i].origin);
            const Matrix v_t_geometry = geometryLocalTransform(node->link.visual[i].geometry);
            node->visual_models[i].transform = MatMul(node->w_T_l, MatMul(l_t_v, v_t_geometry));
        }

        for (size_t i = 0; i < node->collision_models.size() && i < node->link.collision.size();
             ++i) {
            const Matrix l_t_col = originToMatrix(node->link.collision[i].origin);
            const Matrix col_t_geometry = geometryLocalTransform(node->link.collision[i].geometry);
            node->collision_models[i].transform =
                MatMul(node->w_T_l, MatMul(l_t_col, col_t_geometry));
        }
    };

    update_link_models(link);

    std::function<void(LinkNodePtr&)> recursion = [&](LinkNodePtr& node) {
        const Matrix& w_t_p = node->w_T_l;

        for (auto& joint_node : node->children) {
            const Matrix p_t_j = originToMatrix(joint_node->joint.origin);
            Matrix j_t_c = MatrixIdentity();
            if (joint_node->joint.isArticulated()) {
                std::set<const JointNode*> visiting;
                float q_eff = resolve_q(joint_node, visiting);
                if (joint_node->joint.mimic && !joint_node->joint.mimic->joint.empty() &&
                    joints_by_name.count(joint_node->joint.mimic->joint) > 0) {
                    joint_node->q = q_eff;
                }

                // URDF spec default joint axis is (1, 0, 0).
                Vector3 ax =
                    joint_node->joint.axis ? joint_node->joint.axis->xyz : Vector3{1, 0, 0};
                const float ax_len = Vector3Length(ax);
                if (ax_len > 1e-6f) {
                    const Vector3 unit_ax = Vector3Scale(ax, 1.0f / ax_len);
                    if (joint_node->joint.type == Joint::kPrismatic) {
                        Vector3 d = Vector3Scale(unit_ax, q_eff);
                        j_t_c = MatrixTranslate(d.x, d.y, d.z);
                    } else {
                        j_t_c = MatrixRotate(unit_ax, q_eff);
                    }
                }
            }
            const Matrix w_t_c = MatMul(w_t_p, MatMul(p_t_j, j_t_c));
            joint_node->child->w_T_l = w_t_c;
            // Model transforms include their origin in the link frame and, for
            // meshes, the local scale specified by the URDF geometry.
            update_link_models(joint_node->child);

            recursion(joint_node->child);
        }
    };

    recursion(link);
}

Matrix Robot::originToMatrix(const std::optional<Origin>& origin) {
    return origin ? origin->toMatrix() : MatrixIdentity();
}

void Robot::buildGeometry() {
    loadTextures();

    auto func = [&](const LinkNodePtr& link) {
        // Visuals use the common shader and any referenced material.
        for (size_t i = 0; i < link->link.visual.size(); ++i) {
            if (!link->link.visual[i].geometry.type) {
                LOG_F(WARNING, "Link '%s': visual %zu has null geometry", link->link.name.c_str(),
                      i);
                link->visual_models.push_back(Model{});
                continue;
            }
            Model model = link->link.visual[i].geometry.type->generateGeometry();
            if (model.materialCount > 0 && model.materials != nullptr) {
                model.materials[0].shader = visual_shader_;
            }
            link->visual_models.push_back(model);
        }
        updateMaterial(link);

        // Collision models deliberately keep raylib's default material.
        for (size_t i = 0; i < link->link.collision.size(); ++i) {
            const Collision& col = link->link.collision[i];
            if (!col.geometry.type) {
                LOG_F(WARNING, "Link '%s': collision %zu has null geometry",
                      link->link.name.c_str(), i);
                link->collision_models.push_back(Model{});
                continue;
            }
            link->collision_models.push_back(col.geometry.type->generateGeometry());
        }
    };

    forEveryLink(func);
}

void Robot::loadTextures() {
    for (const auto& [name, mat] : materials_) {
        loadTextureForMaterial(name, mat);
    }
}

void Robot::reloadTexture(const std::string& material_name) {
    auto it = loaded_textures_.find(material_name);
    if (it != loaded_textures_.end()) {
        UnloadTexture(it->second);
        loaded_textures_.erase(it);
    }

    auto mat_it = materials_.find(material_name);
    if (mat_it != materials_.end()) {
        if (mat_it->second.texture_file && !mat_it->second.texture_file->empty()) {
            mat_it->second.resolved_texture_file =
                resolveFilePath(*mat_it->second.texture_file, urdf_dir_);
        } else {
            mat_it->second.resolved_texture_file = std::nullopt;
        }
        loadTextureForMaterial(material_name, mat_it->second);
    }
}

void Robot::renameTexture(const std::string& old_name, const std::string& new_name) {
    if (old_name == new_name) return;
    auto it = loaded_textures_.find(old_name);
    if (it == loaded_textures_.end()) return;

    auto dst = loaded_textures_.find(new_name);
    if (dst != loaded_textures_.end()) {
        UnloadTexture(dst->second);
        loaded_textures_.erase(dst);
    }

    Texture2D tex = it->second;
    loaded_textures_.erase(it);
    loaded_textures_[new_name] = tex;
}

void Robot::loadTextureForMaterial(const std::string& name, const Material& mat) {
    if (!mat.texture_file || mat.texture_file->empty()) return;

    const std::string path = (mat.resolved_texture_file && !mat.resolved_texture_file->empty())
                                 ? *mat.resolved_texture_file
                                 : resolveFilePath(*mat.texture_file, urdf_dir_);

    if (!std::filesystem::exists(path)) {
        LOG_F(WARNING, "Texture file not found for material '%s': %s", name.c_str(), path.c_str());
        return;
    }

    loaded_textures_[name] = LoadTexture(path.c_str());
}

void Robot::updateMaterial(const LinkNodePtr& link) {
    const Vector4 default_grey{0.5f, 0.5f, 0.5f, 1.0f};
    const Texture2D default_texture = {rlGetTextureIdDefault(), 1, 1, 1,
                                       PIXELFORMAT_UNCOMPRESSED_R8G8B8A8};

    for (size_t i = 0; i < link->link.visual.size(); ++i) {
        if (i >= link->visual_models.size()) break;
        if (link->visual_models[i].materialCount == 0 ||
            link->visual_models[i].materials == nullptr ||
            link->visual_models[i].materials[0].maps == nullptr) {
            continue;
        }

        Vector4 color = default_grey;
        Texture2D texture = default_texture;

        const auto& mat_name = link->link.visual[i].material_name;
        if (mat_name) {
            auto it = materials_.find(*mat_name);
            if (it != materials_.end() && it->second.rgba) {
                color = *it->second.rgba;
            }

            auto tex_it = loaded_textures_.find(*mat_name);
            if (tex_it != loaded_textures_.end()) {
                texture = tex_it->second;
            }
        }

        MaterialMap& diffuse = link->visual_models[i].materials[0].maps[MATERIAL_MAP_DIFFUSE];
        diffuse.color = ColorFromNormalized(color);
        diffuse.texture = texture;
    }
}

void Robot::draw(const LinkNodePtr& highlighted, const LinkNodePtr& selected,
                 bool show_collisions) const {
    auto draw_link = [&](const LinkNodePtr& link) {
        for (const Model& vm : link->visual_models) {
            if (vm.meshCount > 0) {
                if (highlighted.get() == link.get()) {
                    DrawModel(vm, Vector3Zero(), 1.0, RED);
                } else {
                    DrawModel(vm, Vector3Zero(), 1.0, WHITE);
                }
            }
        }
        if (show_collisions) {
            for (const Model& model : link->collision_models) {
                if (selected.get() == link.get()) {
                    DrawModelWires(model, Vector3Zero(), 1.0, GREEN);
                } else {
                    DrawModelWires(model, Vector3Zero(), 1.0, GRAY);
                }
            }
        }
    };

    forEveryLink(draw_link);
}

void Robot::setShader(const Shader& sh) {
    visual_shader_ = sh;

    auto func = [&](const LinkNodePtr& link) {
        for (Model& vm : link->visual_models) {
            if (vm.materialCount > 0) {
                if (::Material* mat = vm.materials) {
                    mat[0].shader = visual_shader_;
                }
            }
        }
    };

    forEveryLink(func);
}

void Robot::printTree() const {
    auto func = [](const LinkNodePtr& link) { LOG_F(INFO, "%s", link->link.name.c_str()); };
    forEveryLink(func);
}

LinkNodePtr Robot::getRoot() const { return root_; }

std::optional<HitResult> Robot::getLink(const Ray& ray, bool include_collisions) {
    float closest = FLT_MAX;
    std::optional<HitResult> result;

    forEveryLink([&](const LinkNodePtr& link) {
        // Test visual meshes
        for (int vi = 0; vi < static_cast<int>(link->visual_models.size()); vi++) {
            const Model& vm = link->visual_models[vi];
            for (int m = 0; m < vm.meshCount; m++) {
                RayCollision rc = GetRayCollisionMesh(ray, vm.meshes[m], vm.transform);
                if (rc.hit && rc.distance < closest) {
                    closest = rc.distance;
                    result = {link, HitResult::kVisual, vi};
                }
            }
        }
        // Test collision meshes only when collisions are visible/pickable
        if (include_collisions) {
            int num_collisions = static_cast<int>(link->collision_models.size());
            for (int i = 0; i < num_collisions; i++) {
                const Model& cm = link->collision_models[i];
                for (int m = 0; m < cm.meshCount; m++) {
                    RayCollision rc = GetRayCollisionMesh(ray, cm.meshes[m], cm.transform);
                    if (rc.hit && rc.distance < closest) {
                        closest = rc.distance;
                        result = {link, HitResult::kCollision, i};
                    }
                }
            }
        }
    });

    return result;
}

std::vector<ValidationMessage> Robot::validate() const {
    std::vector<ValidationMessage> msgs;

    // Build name indexes once so later checks can detect duplicates and references.
    std::map<std::string, int> link_name_counts;
    forEveryLink([&](const LinkNodePtr& link) { link_name_counts[link->link.name]++; });
    for (const auto& [name, count] : link_name_counts) {
        if (name.empty()) {
            msgs.push_back({ValidationMessage::kError, "Empty link name found"});
        }
        if (count > 1) {
            msgs.push_back(
                {ValidationMessage::kError, fmt::format("Duplicate link name: '{}'", name)});
        }
    }

    // Joint names are also required to be unique for mimic references.
    std::map<std::string, int> joint_name_counts;
    forEveryJoint([&](const JointNodePtr& joint) { joint_name_counts[joint->joint.name]++; });
    for (const auto& [name, count] : joint_name_counts) {
        if (name.empty()) {
            msgs.push_back({ValidationMessage::kError, "Empty joint name found"});
        }
        if (count > 1) {
            msgs.push_back(
                {ValidationMessage::kError, fmt::format("Duplicate joint name: '{}'", name)});
        }
    }

    // Check constraints that apply to individual joints.
    forEveryJoint([&](const JointNodePtr& jn) {
        const Joint& j = jn->joint;

        // URDF requires a limit for revolute and prismatic joints.
        if ((j.type == Joint::kRevolute || j.type == Joint::kPrismatic) && !j.limit) {
            msgs.push_back(
                {ValidationMessage::kError,
                 fmt::format("Joint '{}': revolute/prismatic requires <limit>", j.name)});
        }

        // A non-unit axis changes the effective displacement or rotation scale.
        if (j.axis) {
            float len = Vector3Length(j.axis->xyz);
            if (std::abs(len - 1.0f) > 0.01f) {
                msgs.push_back(
                    {ValidationMessage::kWarning,
                     fmt::format("Joint '{}': axis vector not unit length ({:.3f})", j.name, len)});
            }
        }

        // Reversed bounds are legal XML but not a useful finite joint range.
        if (j.limit && j.limit->lower >= j.limit->upper) {
            msgs.push_back({ValidationMessage::kWarning,
                            fmt::format("Joint '{}': limit lower ({}) >= upper ({})", j.name,
                                        j.limit->lower, j.limit->upper)});
        }

        // Mimic targets must resolve to an existing joint name.
        if (j.mimic && joint_name_counts.count(j.mimic->joint) == 0) {
            msgs.push_back({ValidationMessage::kWarning,
                            fmt::format("Joint '{}': mimic references non-existent joint '{}'",
                                        j.name, j.mimic->joint)});
        }
    });

    auto validateGeometry = [&](const Geometry& geom, const std::string& label) {
        if (!geom.type) {
            msgs.push_back({ValidationMessage::kError, fmt::format("{}: missing geometry", label)});
            return;
        }
        if (auto box = std::dynamic_pointer_cast<Box>(geom.type)) {
            if (box->size.x <= 0.0f || box->size.y <= 0.0f || box->size.z <= 0.0f) {
                msgs.push_back({ValidationMessage::kError,
                                fmt::format("{}: box dimensions must be positive ({}, {}, {})",
                                            label, box->size.x, box->size.y, box->size.z)});
            }
        } else if (auto cyl = std::dynamic_pointer_cast<Cylinder>(geom.type)) {
            if (cyl->radius <= 0.0f || cyl->length <= 0.0f) {
                msgs.push_back(
                    {ValidationMessage::kError,
                     fmt::format("{}: cylinder radius ({}) and length ({}) must be positive", label,
                                 cyl->radius, cyl->length)});
            }
        } else if (auto sph = std::dynamic_pointer_cast<Sphere>(geom.type)) {
            if (sph->radius <= 0.0f) {
                msgs.push_back(
                    {ValidationMessage::kError,
                     fmt::format("{}: sphere radius must be positive ({})", label, sph->radius)});
            }
        } else if (auto mesh = std::dynamic_pointer_cast<Mesh>(geom.type)) {
            if (mesh->filename.empty()) {
                msgs.push_back({ValidationMessage::kWarning,
                                fmt::format("{}: mesh filename is empty", label)});
            } else if (!std::filesystem::is_regular_file(mesh->resolved_path)) {
                msgs.push_back(
                    {ValidationMessage::kWarning,
                     fmt::format("{}: mesh file not found ('{}')", label, mesh->resolved_path)});
            }
            if (mesh->scale.x == 0.0f || mesh->scale.y == 0.0f || mesh->scale.z == 0.0f) {
                msgs.push_back({ValidationMessage::kWarning,
                                fmt::format("{}: mesh has zero scale component", label)});
            }
        }
    };

    // Check constraints that apply to links, inertia, geometries, and visual references.
    forEveryLink([&](const LinkNodePtr& ln) {
        // Non-positive mass or physically invalid inertia remains exportable for repair.
        if (ln->link.inertial) {
            if (ln->link.inertial->mass <= 0.0f) {
                msgs.push_back({ValidationMessage::kWarning,
                                fmt::format("Link '{}': zero or negative mass", ln->link.name)});
            }

            const Inertia& in = ln->link.inertial->inertia;
            const double d2 =
                static_cast<double>(in.ixx) * in.iyy - static_cast<double>(in.ixy) * in.ixy;
            const double d3 =
                static_cast<double>(in.ixx) *
                    (static_cast<double>(in.iyy) * in.izz - static_cast<double>(in.iyz) * in.iyz) -
                static_cast<double>(in.ixy) *
                    (static_cast<double>(in.ixy) * in.izz - static_cast<double>(in.iyz) * in.ixz) +
                static_cast<double>(in.ixz) *
                    (static_cast<double>(in.ixy) * in.iyz - static_cast<double>(in.iyy) * in.ixz);
            if (in.ixx <= 0.0f || in.iyy <= 0.0f || in.izz <= 0.0f || d2 <= 0.0 || d3 <= 0.0) {
                msgs.push_back({ValidationMessage::kWarning,
                                fmt::format("Link '{}': inertia tensor is not positive definite",
                                            ln->link.name)});
            } else if (in.ixx + in.iyy < in.izz - 1e-6f || in.ixx + in.izz < in.iyy - 1e-6f ||
                       in.iyy + in.izz < in.ixx - 1e-6f) {
                msgs.push_back(
                    {ValidationMessage::kWarning,
                     fmt::format("Link '{}': inertia tensor violates triangle inequality",
                                 ln->link.name)});
            }
        }

        // Validate visual geometries and material references.
        for (size_t i = 0; i < ln->link.visual.size(); ++i) {
            const auto& vis = ln->link.visual[i];
            validateGeometry(vis.geometry, fmt::format("Link '{}' visual {}", ln->link.name, i));
            if (vis.material_name && materials_.count(*vis.material_name) == 0) {
                msgs.push_back(
                    {ValidationMessage::kWarning,
                     fmt::format("Link '{}': visual references non-existent material '{}'",
                                 ln->link.name, *vis.material_name)});
            }
        }

        // Validate collision geometries.
        for (size_t i = 0; i < ln->link.collision.size(); ++i) {
            validateGeometry(ln->link.collision[i].geometry,
                             fmt::format("Link '{}' collision {}", ln->link.name, i));
        }
    });

    return msgs;
}

const std::map<std::string, Material>& Robot::getMaterials() const { return materials_; }

std::map<std::string, Material>& Robot::getMutableMaterials() { return materials_; }

const std::string& Robot::getName() const { return name_; }

std::string& Robot::getMutableName() { return name_; }

void Robot::setName(std::string name) { name_ = std::move(name); }

const std::vector<std::string>& Robot::getTransmissions() const { return transmissions_; }

void Robot::setTransmissions(std::vector<std::string> transmissions) {
    transmissions_ = std::move(transmissions);
}

const std::vector<std::string>& Robot::getExtraXml() const { return extra_xml_; }

void Robot::setExtraXml(std::vector<std::string> extra_xml) { extra_xml_ = std::move(extra_xml); }

const std::string& Robot::getUrdfDir() const { return urdf_dir_; }

void Robot::setUrdfDir(std::string urdf_dir) { urdf_dir_ = std::move(urdf_dir); }

void Robot::forEveryLink(const std::function<void(const LinkNodePtr&)>& func) const {
    std::deque<LinkNodePtr> deq{root_};

    while (not deq.empty()) {
        auto current_link = deq.front();
        deq.pop_front();

        func(current_link);

        for (const auto& joint : current_link->children) {
            deq.push_back(joint->child);
        }
    }
}

void Robot::forEveryJoint(const std::function<void(const JointNodePtr&)>& func) const {
    std::deque<LinkNodePtr> deq{root_};

    while (not deq.empty()) {
        auto current_link = deq.front();
        deq.pop_front();

        for (const auto& joint : current_link->children) {
            func(joint);
            deq.push_back(joint->child);
        }
    }
}

}  // namespace urdf
