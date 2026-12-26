#include <fmt/format.h>
#include <raylib.h>
#include <urdf_xml.h>

#include <atomic>
#include <chrono>
#include <deque>
#include <filesystem>
#include <fstream>
#include <loguru.hpp>
#include <sstream>
#include <string>
#include <type_traits>
#include <vector>

namespace urdf {

namespace {

// Holds directory context for non-destructive export-time rebasing of relative asset paths.
struct AssetExportContext {
    std::string urdf_dir;
    std::string target_dir;
};

// Appends a C-locale dot-formatted float attribute so decimal dots never become commas under
// LC_NUMERIC.
void setFloatAttr(pugi::xml_node& node, const char* name, float value) {
    node.append_attribute(name) = fmt::format("{}", value).c_str();
}

// Serializes a Geometry into xml_node, formatting relative mesh paths against ctx when present.
void geometryToXmlNodeImpl(pugi::xml_node& xml_node, const Geometry& geometry,
                           const AssetExportContext& ctx) {
    xml_node.set_name("geometry");

    std::visit(
        [&]([[maybe_unused]] const auto& shape) {
            using T = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<T, Box>) {
                pugi::xml_node box_node = xml_node.append_child("box");
                box_node.append_attribute("size") =
                    fmt::format("{} {} {}", shape.size.x, shape.size.y, shape.size.z).c_str();
            } else if constexpr (std::is_same_v<T, Cylinder>) {
                pugi::xml_node cylinder_node = xml_node.append_child("cylinder");
                setFloatAttr(cylinder_node, "radius", shape.radius);
                setFloatAttr(cylinder_node, "length", shape.length);
            } else if constexpr (std::is_same_v<T, Sphere>) {
                pugi::xml_node sphere_node = xml_node.append_child("sphere");
                setFloatAttr(sphere_node, "radius", shape.radius);
            } else if constexpr (std::is_same_v<T, Mesh>) {
                pugi::xml_node mesh_node = xml_node.append_child("mesh");
                const std::string exported_filename = formatAssetPathForDir(
                    shape.filename, shape.resolved_path, ctx.urdf_dir, ctx.target_dir);
                mesh_node.append_attribute("filename") = exported_filename.c_str();
                if (shape.scale.x != 1.0f || shape.scale.y != 1.0f || shape.scale.z != 1.0f) {
                    mesh_node.append_attribute("scale") =
                        fmt::format("{} {} {}", shape.scale.x, shape.scale.y, shape.scale.z)
                            .c_str();
                }
            } else {
                LOG_F(WARNING, "Geometry is empty");
            }
        },
        geometry.shape);
}

// Serializes a Link into xml_node, formatting relative mesh paths against ctx when present.
void linkToXmlNodeImpl(pugi::xml_node& xml_node, const Link& link, const AssetExportContext& ctx) {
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
        geometryToXmlNodeImpl(geometry_node, vis.geometry, ctx);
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
        geometryToXmlNodeImpl(geometry_node, col.geometry, ctx);
    }

    if (!xml_node) LOG_F(ERROR, "Link node is empty!");
}

// Serializes a Material into xml_node, formatting relative texture paths against ctx when present.
void materialToXmlNodeImpl(pugi::xml_node& xml_node, const Material& material,
                           const AssetExportContext& ctx) {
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
        const std::string resolved = material.resolved_texture_file.value_or(std::string{});
        const std::string exported_tex =
            formatAssetPathForDir(*material.texture_file, resolved, ctx.urdf_dir, ctx.target_dir);
        texture_node.append_attribute("filename") = exported_tex.c_str();
    }
}

}  // namespace

std::string formatAssetPathForDir(const std::string& original, const std::string& resolved,
                                  const std::string& urdf_dir, const std::string& target_dir) {
    namespace fs = std::filesystem;
    if (original.empty() || original.rfind("package://", 0) == 0) return original;
    if (fs::path(original).is_absolute() || target_dir.empty()) return original;

    fs::path asset_path;
    if (!resolved.empty() && fs::path(resolved).is_absolute()) {
        asset_path = fs::path(resolved);
    } else if (!urdf_dir.empty()) {
        asset_path = fs::path(resolveFilePath(original, urdf_dir));
    } else {
        return original;
    }

    auto toCanonicalOrAbs = [](const fs::path& p) -> fs::path {
        std::error_code ec;
        fs::path canon = fs::weakly_canonical(p, ec);
        if (!ec && !canon.empty()) return canon;
        ec.clear();
        fs::path abs = fs::absolute(p, ec);
        return (!ec && !abs.empty()) ? abs.lexically_normal() : p.lexically_normal();
    };

    const fs::path abs_asset = toCanonicalOrAbs(asset_path);
    const fs::path abs_target = toCanonicalOrAbs(fs::path(target_dir));
    const fs::path rel = abs_asset.lexically_relative(abs_target);
    if (!rel.empty()) {
        return rel.generic_string();
    }
    // Cross-root save (e.g., Windows C: -> D:): emit the resolved absolute path rather than a
    // broken relative filename.
    return abs_asset.generic_string();
}

// Populates out_doc with the <robot> XML tree (links, joints, materials, and preserved extensions).
static void serializeRobotToDoc(const Robot& robot, pugi::xml_document& out_doc,
                                const std::string& target_dir) {
    const LinkNodePtr root_node = robot.getRoot();
    const AssetExportContext export_ctx{robot.getUrdfDir(),
                                        target_dir.empty() ? robot.getUrdfDir() : target_dir};

    pugi::xml_node robot_root = out_doc.append_child("robot");
    const std::string& robot_name = robot.getName();
    robot_root.append_attribute("name") = robot_name.empty() ? "robot" : robot_name.c_str();

    if (root_node) {
        // Write links first so their serialized order is stable and independent of joints.
        std::deque<LinkNodePtr> deq{root_node};
        while (!deq.empty()) {
            auto current_link = deq.front();
            deq.pop_front();

            pugi::xml_node link_node = robot_root.append_child("link");
            linkToXmlNodeImpl(link_node, current_link->link, export_ctx);

            for (const auto& joint : current_link->children) {
                deq.push_back(joint->child);
            }
        }

        // Write joints in a separate pass because they are children of links in memory.
        deq = std::deque<LinkNodePtr>{root_node};
        while (!deq.empty()) {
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
        materialToXmlNodeImpl(mat_node, mat.second, export_ctx);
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

std::string exportRobotToString(const Robot& robot, const std::string& target_dir) {
    pugi::xml_document out_doc;
    serializeRobotToDoc(robot, out_doc, target_dir);
    std::ostringstream oss;
    out_doc.save(oss);
    return oss.str();
}

bool exportRobot(const Robot& robot, const std::string& out_filename) {
    if (out_filename.empty()) {
        LOG_F(ERROR, "Export filename cannot be empty.");
        return false;
    }

    const std::filesystem::path target_path(out_filename);
    const std::filesystem::path dir =
        target_path.has_parent_path() ? target_path.parent_path() : std::filesystem::path(".");
    std::error_code dir_ec;
    const std::filesystem::path abs_dir = std::filesystem::absolute(dir, dir_ec);
    const std::string export_dir = (!dir_ec ? abs_dir : dir).lexically_normal().string();
    const std::string xml = exportRobotToString(robot, export_dir);

    // Write to a sibling temporary file first and rename into place so interrupted or disk-full
    // writes never truncate an existing destination file.
    static std::atomic<uint64_t> counter{0};
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const std::filesystem::path tmp_path =
        dir / fmt::format(".{}.tmp.{}.{}", target_path.filename().string(), stamp, ++counter);

    {
        std::ofstream out(tmp_path, std::ios::binary | std::ios::trunc);
        if (!out.is_open()) {
            LOG_F(ERROR, "File %s could not be opened for writing!", out_filename.c_str());
            return false;
        }
        out.write(xml.data(), static_cast<std::streamsize>(xml.size()));
        out.flush();
        if (!out.good()) {
            out.close();
            std::error_code rm_ec;
            std::filesystem::remove(tmp_path, rm_ec);
            LOG_F(ERROR, "Failed while writing URDF to %s!", out_filename.c_str());
            return false;
        }
        out.close();
        if (out.fail()) {
            std::error_code rm_ec;
            std::filesystem::remove(tmp_path, rm_ec);
            LOG_F(ERROR, "Failed closing temporary URDF file for %s!", out_filename.c_str());
            return false;
        }
    }

    std::error_code ec;
    std::filesystem::rename(tmp_path, target_path, ec);
    if (ec) {
        std::error_code rm_ec;
        std::filesystem::remove(tmp_path, rm_ec);
        LOG_F(ERROR, "Could not replace %s: %s", out_filename.c_str(), ec.message().c_str());
        return false;
    }
    return true;
}

void linkToXmlNode(pugi::xml_node& xml_node, const Link& link) {
    linkToXmlNodeImpl(xml_node, link, {});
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
        setFloatAttr(dynamics_node, "damping", joint.dynamics->damping);
        setFloatAttr(dynamics_node, "friction", joint.dynamics->friction);
    }

    if (joint.limit) {
        pugi::xml_node limit_node = joint_node.append_child("limit");
        setFloatAttr(limit_node, "lower", joint.limit->lower);
        setFloatAttr(limit_node, "upper", joint.limit->upper);
        setFloatAttr(limit_node, "effort", joint.limit->effort);
        setFloatAttr(limit_node, "velocity", joint.limit->velocity);
    }

    if (joint.mimic) {
        pugi::xml_node mimic_node = joint_node.append_child("mimic");
        mimic_node.append_attribute("joint") = joint.mimic->joint.c_str();
        setFloatAttr(mimic_node, "multiplier", joint.mimic->multiplier);
        setFloatAttr(mimic_node, "offset", joint.mimic->offset);
    }

    if (joint.calibration) {
        pugi::xml_node cal_node = joint_node.append_child("calibration");
        setFloatAttr(cal_node, "rising", joint.calibration->rising);
        setFloatAttr(cal_node, "falling", joint.calibration->falling);
    }

    if (joint.safety_controller) {
        pugi::xml_node sc_node = joint_node.append_child("safety_controller");
        setFloatAttr(sc_node, "k_velocity", joint.safety_controller->k_velocity);
        setFloatAttr(sc_node, "k_position", joint.safety_controller->k_position);
        setFloatAttr(sc_node, "soft_lower_limit", joint.safety_controller->soft_lower_limit);
        setFloatAttr(sc_node, "soft_upper_limit", joint.safety_controller->soft_upper_limit);
    }
}

void inertialToXmlNode(pugi::xml_node& xml_node, const Inertial& inertial) {
    xml_node.set_name("inertial");

    pugi::xml_node mass_node = xml_node.append_child("mass");
    setFloatAttr(mass_node, "value", inertial.mass);

    pugi::xml_node inertia_node = xml_node.append_child("inertia");
    setFloatAttr(inertia_node, "ixx", inertial.inertia.ixx);
    setFloatAttr(inertia_node, "iyy", inertial.inertia.iyy);
    setFloatAttr(inertia_node, "izz", inertial.inertia.izz);
    setFloatAttr(inertia_node, "ixy", inertial.inertia.ixy);
    setFloatAttr(inertia_node, "ixz", inertial.inertia.ixz);
    setFloatAttr(inertia_node, "iyz", inertial.inertia.iyz);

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
    geometryToXmlNodeImpl(xml_node, geometry, {});
}

void materialToXmlNode(pugi::xml_node& xml_node, const Material& material) {
    materialToXmlNodeImpl(xml_node, material, {});
}

}  // namespace urdf
