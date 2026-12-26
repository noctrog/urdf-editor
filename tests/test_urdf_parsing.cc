#include <doctest/doctest.h>
#include <urdf_xml.h>

#include <clocale>
#include <cstdlib>
#include <filesystem>
#include <fstream>

namespace {

template <typename T>
T requireParse(urdf::ParseResult<T> res) {
    CAPTURE(res.error);
    REQUIRE(res.ok());
    return std::move(*res.value);
}

}  // namespace

TEST_CASE("Material round-trip (color)") {
    pugi::xml_document doc;
    doc.load_string(R"(<material name="red"><color rgba="1 0 0 1"/></material>)");
    pugi::xml_node node = doc.first_child();

    auto mat = requireParse(urdf::parseMaterial(node));
    REQUIRE(mat.has_value());
    CHECK(mat->name == "red");
    REQUIRE(mat->rgba.has_value());
    CHECK(mat->rgba->x == doctest::Approx(1.0f));
    CHECK(mat->rgba->y == doctest::Approx(0.0f));
    CHECK(mat->rgba->z == doctest::Approx(0.0f));
    CHECK(mat->rgba->w == doctest::Approx(1.0f));
    CHECK_FALSE(mat->texture_file.has_value());

    // Export
    pugi::xml_document out_doc;
    pugi::xml_node out_node = out_doc.append_child("material");
    urdf::materialToXmlNode(out_node, *mat);

    CHECK(std::string(out_node.attribute("name").as_string()) == "red");
    CHECK(std::string(out_node.child("color").attribute("rgba").as_string()) == "1 0 0 1");
}

TEST_CASE("Material with texture") {
    pugi::xml_document doc;
    doc.load_string(R"(<material name="tex_mat"><texture filename="foo.png"/></material>)");
    pugi::xml_node node = doc.first_child();

    auto mat = requireParse(urdf::parseMaterial(node));
    REQUIRE(mat.has_value());
    CHECK(mat->name == "tex_mat");
    CHECK_FALSE(mat->rgba.has_value());
    REQUIRE(mat->texture_file.has_value());
    CHECK(*mat->texture_file == "foo.png");
}

TEST_CASE("Origin round-trip") {
    pugi::xml_document doc;
    doc.load_string(R"(<origin xyz="1 2 3" rpy="0.1 0.2 0.3"/>)");
    pugi::xml_node node = doc.first_child();

    auto origin = requireParse(urdf::parseOrigin(node));
    REQUIRE(origin.has_value());
    CHECK(origin->xyz.x == doctest::Approx(1.0f));
    CHECK(origin->xyz.y == doctest::Approx(2.0f));
    CHECK(origin->xyz.z == doctest::Approx(3.0f));
    CHECK(origin->rpy.x == doctest::Approx(0.1f));
    CHECK(origin->rpy.y == doctest::Approx(0.2f));
    CHECK(origin->rpy.z == doctest::Approx(0.3f));

    // Export and parse back
    pugi::xml_document out_doc;
    pugi::xml_node out_node = out_doc.append_child("origin");
    urdf::originToXmlNode(out_node, *origin);

    auto origin2 = requireParse(urdf::parseOrigin(out_node));
    REQUIRE(origin2.has_value());
    CHECK(origin2->xyz.x == doctest::Approx(origin->xyz.x));
    CHECK(origin2->xyz.y == doctest::Approx(origin->xyz.y));
    CHECK(origin2->xyz.z == doctest::Approx(origin->xyz.z));
    CHECK(origin2->rpy.x == doctest::Approx(origin->rpy.x));
    CHECK(origin2->rpy.y == doctest::Approx(origin->rpy.y));
    CHECK(origin2->rpy.z == doctest::Approx(origin->rpy.z));
}

TEST_CASE("Joint round-trip") {
    const char* xml = R"(
        <joint name="joint1" type="revolute">
            <parent link="base"/>
            <child link="arm"/>
            <origin xyz="0 0 1" rpy="0 0 0.5"/>
            <axis xyz="0 0 1"/>
            <dynamics damping="0.5" friction="0.1"/>
            <limit lower="-1.57" upper="1.57" effort="10" velocity="2"/>
        </joint>
    )";

    pugi::xml_document doc;
    doc.load_string(xml);
    pugi::xml_node node = doc.first_child();

    urdf::Joint joint = requireParse(urdf::parseJoint(node));
    CHECK(joint.name == "joint1");
    CHECK(joint.type == urdf::Joint::kRevolute);
    CHECK(joint.parent == "base");
    CHECK(joint.child == "arm");

    REQUIRE(joint.origin.has_value());
    CHECK(joint.origin->xyz.z == doctest::Approx(1.0f));
    CHECK(joint.origin->rpy.z == doctest::Approx(0.5f));

    REQUIRE(joint.axis.has_value());
    CHECK(joint.axis->xyz.z == doctest::Approx(1.0f));

    REQUIRE(joint.dynamics.has_value());
    CHECK(joint.dynamics->damping == doctest::Approx(0.5f));
    CHECK(joint.dynamics->friction == doctest::Approx(0.1f));

    REQUIRE(joint.limit.has_value());
    CHECK(joint.limit->lower == doctest::Approx(-1.57f));
    CHECK(joint.limit->upper == doctest::Approx(1.57f));
    CHECK(joint.limit->effort == doctest::Approx(10.0f));
    CHECK(joint.limit->velocity == doctest::Approx(2.0f));

    // Export (jointToXmlNode writes the name attribute itself)
    pugi::xml_document out_doc;
    pugi::xml_node out_node = out_doc.append_child("joint");
    urdf::jointToXmlNode(out_node, joint);

    // Parse back
    urdf::Joint joint2 = requireParse(urdf::parseJoint(out_node));
    CHECK(joint2.name == "joint1");
    CHECK(joint2.type == urdf::Joint::kRevolute);
    CHECK(joint2.parent == "base");
    CHECK(joint2.child == "arm");
    REQUIRE(joint2.origin.has_value());
    CHECK(joint2.origin->xyz.z == doctest::Approx(1.0f));
    REQUIRE(joint2.axis.has_value());
    CHECK(joint2.axis->xyz.z == doctest::Approx(1.0f));
    REQUIRE(joint2.dynamics.has_value());
    CHECK(joint2.dynamics->damping == doctest::Approx(0.5f));
    REQUIRE(joint2.limit.has_value());
    CHECK(joint2.limit->lower == doctest::Approx(-1.57f));
}

TEST_CASE("Link with visual and collision") {
    const char* xml = R"(
        <link name="my_link">
            <visual>
                <origin xyz="0.1 0.2 0.3" rpy="0 0 0"/>
                <geometry>
                    <box size="1 2 3"/>
                </geometry>
                <material name="blue"/>
            </visual>
            <collision>
                <origin xyz="0 0 0" rpy="0 0 0"/>
                <geometry>
                    <box size="1 2 3"/>
                </geometry>
            </collision>
        </link>
    )";

    pugi::xml_document doc;
    doc.load_string(xml);
    pugi::xml_node node = doc.first_child();

    urdf::Link link = requireParse(urdf::parseLink(node));
    CHECK(link.name == "my_link");

    REQUIRE(link.visual.size() == 1);
    REQUIRE(link.visual[0].origin.has_value());
    CHECK(link.visual[0].origin->xyz.x == doctest::Approx(0.1f));
    CHECK(link.visual[0].origin->xyz.y == doctest::Approx(0.2f));
    CHECK(link.visual[0].origin->xyz.z == doctest::Approx(0.3f));

    REQUIRE(link.visual[0].material_name.has_value());
    CHECK(*link.visual[0].material_name == "blue");

    const auto* box = link.visual[0].geometry.as<urdf::Box>();
    REQUIRE(box != nullptr);
    CHECK(box->size.x == doctest::Approx(1.0f));
    CHECK(box->size.y == doctest::Approx(2.0f));
    CHECK(box->size.z == doctest::Approx(3.0f));

    REQUIRE(link.collision.size() == 1);

    // Export
    pugi::xml_document out_doc;
    pugi::xml_node out_node = out_doc.append_child("link");
    urdf::linkToXmlNode(out_node, link);

    // Parse back
    urdf::Link link2 = requireParse(urdf::parseLink(out_node));
    CHECK(link2.name == "my_link");
    REQUIRE(link2.visual.size() == 1);
    REQUIRE(link2.visual[0].material_name.has_value());
    CHECK(*link2.visual[0].material_name == "blue");
    CHECK(link2.collision.size() == 1);
}

TEST_CASE("jointToXmlNode name round-trips for all joint types") {
    const char* types[] = {"revolute", "continuous", "prismatic", "fixed", "floating", "planar"};

    for (const char* type : types) {
        CAPTURE(type);
        urdf::Joint joint("test_joint", "p", "c", type);

        pugi::xml_document doc;
        pugi::xml_node node = doc.append_child("joint");
        urdf::jointToXmlNode(node, joint);

        urdf::Joint parsed = requireParse(urdf::parseJoint(node));
        CHECK(parsed.name == "test_joint");
    }
}

TEST_CASE("findRoot identifies root link") {
    const char* xml = R"(
        <robot name="test_robot">
            <link name="base_link"/>
            <link name="child_link"/>
            <joint name="j1" type="fixed">
                <parent link="base_link"/>
                <child link="child_link"/>
            </joint>
        </robot>
    )";

    pugi::xml_document doc;
    doc.load_string(xml);

    pugi::xml_node root = urdf::findRoot(doc);
    REQUIRE_FALSE(root.empty());
    CHECK(std::string(root.attribute("name").as_string()) == "base_link");
}

TEST_CASE("Joint mimic round-trip") {
    const char* xml = R"(
        <joint name="j1" type="revolute">
            <parent link="base"/>
            <child link="arm"/>
            <mimic joint="j0" multiplier="2.5" offset="0.1"/>
        </joint>
    )";

    pugi::xml_document doc;
    doc.load_string(xml);
    urdf::Joint joint = requireParse(urdf::parseJoint(doc.first_child()));

    REQUIRE(joint.mimic.has_value());
    CHECK(joint.mimic->joint == "j0");
    CHECK(joint.mimic->multiplier == doctest::Approx(2.5f));
    CHECK(joint.mimic->offset == doctest::Approx(0.1f));

    // Export and re-parse
    pugi::xml_document out_doc;
    pugi::xml_node out_node = out_doc.append_child("joint");
    urdf::jointToXmlNode(out_node, joint);

    urdf::Joint j2 = requireParse(urdf::parseJoint(out_node));
    REQUIRE(j2.mimic.has_value());
    CHECK(j2.mimic->joint == "j0");
    CHECK(j2.mimic->multiplier == doctest::Approx(2.5f));
    CHECK(j2.mimic->offset == doctest::Approx(0.1f));
}

TEST_CASE("Joint mimic defaults") {
    const char* xml = R"(
        <joint name="j1" type="revolute">
            <parent link="base"/>
            <child link="arm"/>
            <mimic joint="j0"/>
        </joint>
    )";

    pugi::xml_document doc;
    doc.load_string(xml);
    urdf::Joint joint = requireParse(urdf::parseJoint(doc.first_child()));

    REQUIRE(joint.mimic.has_value());
    CHECK(joint.mimic->joint == "j0");
    CHECK(joint.mimic->multiplier == doctest::Approx(1.0f));
    CHECK(joint.mimic->offset == doctest::Approx(0.0f));
}

TEST_CASE("Joint calibration round-trip") {
    const char* xml = R"(
        <joint name="j1" type="revolute">
            <parent link="base"/>
            <child link="arm"/>
            <calibration rising="1.5" falling="2.5"/>
        </joint>
    )";

    pugi::xml_document doc;
    doc.load_string(xml);
    urdf::Joint joint = requireParse(urdf::parseJoint(doc.first_child()));

    REQUIRE(joint.calibration.has_value());
    CHECK(joint.calibration->rising == doctest::Approx(1.5f));
    CHECK(joint.calibration->falling == doctest::Approx(2.5f));

    // Export and re-parse
    pugi::xml_document out_doc;
    pugi::xml_node out_node = out_doc.append_child("joint");
    urdf::jointToXmlNode(out_node, joint);

    urdf::Joint j2 = requireParse(urdf::parseJoint(out_node));
    REQUIRE(j2.calibration.has_value());
    CHECK(j2.calibration->rising == doctest::Approx(1.5f));
    CHECK(j2.calibration->falling == doctest::Approx(2.5f));
}

TEST_CASE("Joint safety_controller round-trip") {
    const char* xml = R"(
        <joint name="j1" type="revolute">
            <parent link="base"/>
            <child link="arm"/>
            <safety_controller k_velocity="10.5" k_position="20.0"
                               soft_lower_limit="-1.0" soft_upper_limit="1.0"/>
        </joint>
    )";

    pugi::xml_document doc;
    doc.load_string(xml);
    urdf::Joint joint = requireParse(urdf::parseJoint(doc.first_child()));

    REQUIRE(joint.safety_controller.has_value());
    CHECK(joint.safety_controller->k_velocity == doctest::Approx(10.5f));
    CHECK(joint.safety_controller->k_position == doctest::Approx(20.0f));
    CHECK(joint.safety_controller->soft_lower_limit == doctest::Approx(-1.0f));
    CHECK(joint.safety_controller->soft_upper_limit == doctest::Approx(1.0f));

    // Export and re-parse
    pugi::xml_document out_doc;
    pugi::xml_node out_node = out_doc.append_child("joint");
    urdf::jointToXmlNode(out_node, joint);

    urdf::Joint j2 = requireParse(urdf::parseJoint(out_node));
    REQUIRE(j2.safety_controller.has_value());
    CHECK(j2.safety_controller->k_velocity == doctest::Approx(10.5f));
    CHECK(j2.safety_controller->k_position == doctest::Approx(20.0f));
    CHECK(j2.safety_controller->soft_lower_limit == doctest::Approx(-1.0f));
    CHECK(j2.safety_controller->soft_upper_limit == doctest::Approx(1.0f));
}

TEST_CASE("Joint safety_controller absent by default") {
    const char* xml = R"(
        <joint name="j1" type="fixed">
            <parent link="base"/>
            <child link="arm"/>
        </joint>
    )";

    pugi::xml_document doc;
    doc.load_string(xml);
    urdf::Joint joint = requireParse(urdf::parseJoint(doc.first_child()));

    CHECK_FALSE(joint.safety_controller.has_value());
}

TEST_CASE("Mesh scale round-trip") {
    const char* xml = R"(
        <geometry>
            <mesh filename="robot.stl" scale="2 3 4"/>
        </geometry>
    )";

    pugi::xml_document doc;
    doc.load_string(xml);
    urdf::Geometry geom = requireParse(urdf::parseGeometry(doc.first_child()));

    const auto* mesh = geom.as<urdf::Mesh>();
    REQUIRE(mesh != nullptr);
    CHECK(mesh->filename == "robot.stl");
    CHECK(mesh->scale.x == doctest::Approx(2.0f));
    CHECK(mesh->scale.y == doctest::Approx(3.0f));
    CHECK(mesh->scale.z == doctest::Approx(4.0f));

    // Export and re-parse
    pugi::xml_document out_doc;
    pugi::xml_node out_node = out_doc.append_child("geometry");
    urdf::geometryToXmlNode(out_node, geom);

    urdf::Geometry geom2 = requireParse(urdf::parseGeometry(out_node));
    const auto* mesh2 = geom2.as<urdf::Mesh>();
    REQUIRE(mesh2 != nullptr);
    CHECK(mesh2->scale.x == doctest::Approx(2.0f));
    CHECK(mesh2->scale.y == doctest::Approx(3.0f));
    CHECK(mesh2->scale.z == doctest::Approx(4.0f));
}

TEST_CASE("Mesh default scale not exported") {
    const urdf::Geometry geom(urdf::Mesh("test.stl"));

    pugi::xml_document doc;
    pugi::xml_node node = doc.append_child("geometry");
    urdf::geometryToXmlNode(node, geom);

    // scale attribute should not be present when it's the default {1,1,1}
    CHECK_FALSE(node.child("mesh").attribute("scale"));
}

TEST_CASE("Multiple visuals per link") {
    const char* xml = R"(
        <link name="multi_vis_link">
            <visual>
                <geometry><box size="1 1 1"/></geometry>
                <material name="red"/>
            </visual>
            <visual>
                <origin xyz="0 0 1" rpy="0 0 0"/>
                <geometry><sphere radius="0.5"/></geometry>
                <material name="blue"/>
            </visual>
        </link>
    )";

    pugi::xml_document doc;
    doc.load_string(xml);
    urdf::Link link = requireParse(urdf::parseLink(doc.first_child()));

    REQUIRE(link.visual.size() == 2);

    const auto* box = link.visual[0].geometry.as<urdf::Box>();
    REQUIRE(box != nullptr);
    CHECK(box->size.x == doctest::Approx(1.0f));
    REQUIRE(link.visual[0].material_name.has_value());
    CHECK(*link.visual[0].material_name == "red");

    const auto* sphere = link.visual[1].geometry.as<urdf::Sphere>();
    REQUIRE(sphere != nullptr);
    CHECK(sphere->radius == doctest::Approx(0.5f));
    REQUIRE(link.visual[1].origin.has_value());
    CHECK(link.visual[1].origin->xyz.z == doctest::Approx(1.0f));
    REQUIRE(link.visual[1].material_name.has_value());
    CHECK(*link.visual[1].material_name == "blue");

    // Export and re-parse
    pugi::xml_document out_doc;
    pugi::xml_node out_node = out_doc.append_child("link");
    urdf::linkToXmlNode(out_node, link);

    urdf::Link link2 = requireParse(urdf::parseLink(out_node));
    REQUIRE(link2.visual.size() == 2);
    CHECK(link2.visual[0].geometry.is<urdf::Box>());
    CHECK(link2.visual[1].geometry.is<urdf::Sphere>());
    REQUIRE(link2.visual[0].material_name.has_value());
    CHECK(*link2.visual[0].material_name == "red");
    REQUIRE(link2.visual[1].material_name.has_value());
    CHECK(*link2.visual[1].material_name == "blue");
}

TEST_CASE("Inline material promotion") {
    const std::string xml = R"(
        <robot name="test">
            <link name="base_link">
                <visual>
                    <geometry><box size="1 1 1"/></geometry>
                    <material name="inline_red">
                        <color rgba="1 0 0 1"/>
                    </material>
                </visual>
            </link>
        </robot>
    )";

    auto res = urdf::buildRobotFromString(xml);
    REQUIRE(res.ok());
    const auto& materials = (*res.value)->getMaterials();
    REQUIRE(materials.count("inline_red") == 1);
    REQUIRE(materials.at("inline_red").rgba.has_value());
    CHECK(materials.at("inline_red").rgba->x == doctest::Approx(1.0f));
    CHECK(materials.at("inline_red").rgba->y == doctest::Approx(0.0f));
}

TEST_CASE("Anonymous inline materials get unique synthesized names and round-trip") {
    const std::string xml = R"(
        <robot name="solidworks_bot">
            <material name="__inline_material_0">
                <color rgba="0.9 0.9 0.9 1"/>
            </material>
            <link name="base_link">
                <visual>
                    <geometry><box size="1 1 1"/></geometry>
                    <material name="">
                        <color rgba="0.1 0.2 0.3 1"/>
                    </material>
                </visual>
                <visual>
                    <geometry><sphere radius="0.5"/></geometry>
                    <material>
                        <texture filename="textures/metal.png"/>
                    </material>
                </visual>
            </link>
        </robot>
    )";

    auto res = urdf::buildRobotFromString(xml, "/robots/sw");
    REQUIRE(res.ok());
    urdf::RobotPtr robot = *res.value;
    REQUIRE(robot->getRoot()->link.visual.size() == 2);

    // Skips pre-existing __inline_material_0 and assigns __inline_material_1 and _2.
    REQUIRE(robot->getRoot()->link.visual[0].material_name.has_value());
    REQUIRE(robot->getRoot()->link.visual[1].material_name.has_value());
    const std::string name0 = *robot->getRoot()->link.visual[0].material_name;
    const std::string name1 = *robot->getRoot()->link.visual[1].material_name;
    CHECK(name0 == "__inline_material_1");
    CHECK(name1 == "__inline_material_2");

    const auto& materials = robot->getMaterials();
    REQUIRE(materials.count(name0) == 1);
    REQUIRE(materials.at(name0).rgba.has_value());
    CHECK(materials.at(name0).rgba->x == doctest::Approx(0.1f));
    CHECK(materials.at(name0).rgba->y == doctest::Approx(0.2f));
    CHECK(materials.at(name0).rgba->z == doctest::Approx(0.3f));

    REQUIRE(materials.count(name1) == 1);
    REQUIRE(materials.at(name1).texture_file.has_value());
    CHECK(*materials.at(name1).texture_file == "textures/metal.png");
    REQUIRE(materials.at(name1).resolved_texture_file.has_value());
    CHECK(std::filesystem::path(*materials.at(name1).resolved_texture_file) ==
          std::filesystem::path("/robots/sw") / "textures/metal.png");

    // Round-trip export/import preserves both synthesized materials cleanly.
    std::string exported = urdf::exportRobotToString(*robot);
    auto res2 = urdf::buildRobotFromString(exported, "/robots/sw");
    REQUIRE(res2.ok());
    CHECK((*res2.value)->getMaterials().size() == 3);
    CHECK((*res2.value)->getRoot()->link.visual[0].material_name == name0);
    CHECK((*res2.value)->getRoot()->link.visual[1].material_name == name1);
}

TEST_CASE("Inertial round-trip") {
    const char* xml = R"(
        <link name="test_link">
            <inertial>
                <origin xyz="1 2 3" rpy="0.1 0.2 0.3"/>
                <mass value="5.0"/>
                <inertia ixx="0.1" iyy="0.2" izz="0.3" ixy="0.01" ixz="0.02" iyz="0.03"/>
            </inertial>
        </link>
    )";

    pugi::xml_document doc;
    doc.load_string(xml);
    pugi::xml_node node = doc.first_child();

    urdf::Link link = requireParse(urdf::parseLink(node));
    REQUIRE(link.inertial.has_value());
    CHECK(link.inertial->mass == doctest::Approx(5.0f));
    CHECK(link.inertial->origin.xyz.x == doctest::Approx(1.0f));
    CHECK(link.inertial->origin.xyz.y == doctest::Approx(2.0f));
    CHECK(link.inertial->origin.xyz.z == doctest::Approx(3.0f));
    CHECK(link.inertial->origin.rpy.x == doctest::Approx(0.1f));
    CHECK(link.inertial->inertia.ixx == doctest::Approx(0.1f));
    CHECK(link.inertial->inertia.iyy == doctest::Approx(0.2f));
    CHECK(link.inertial->inertia.izz == doctest::Approx(0.3f));
    CHECK(link.inertial->inertia.ixy == doctest::Approx(0.01f));
    CHECK(link.inertial->inertia.ixz == doctest::Approx(0.02f));
    CHECK(link.inertial->inertia.iyz == doctest::Approx(0.03f));
}

// --- Validation tests ---

// Returns true if any validation message matches the given level and contains the substring.
static bool hasMessage(const std::vector<urdf::ValidationMessage>& msgs,
                       urdf::ValidationMessage::Level level, const std::string& substring) {
    for (const auto& m : msgs) {
        if (m.level == level && m.message.find(substring) != std::string::npos) return true;
    }
    return false;
}

// Build a minimal robot with a single root link and one child joint+link.
static urdf::RobotPtr buildTwoLinkRobot(const urdf::Joint& joint) {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
    auto child = std::make_shared<urdf::LinkNode>(urdf::Link("child_link"), nullptr);
    auto joint_node = std::make_shared<urdf::JointNode>(joint, root, child);
    child->parent = joint_node;
    root->children.push_back(joint_node);
    return std::make_shared<urdf::Robot>(root);
}

TEST_CASE("Validate: revolute joint missing limit is error") {
    auto robot = buildTwoLinkRobot(urdf::Joint("j1", "base_link", "child_link", "revolute"));
    auto msgs = robot->validate();
    CHECK(hasMessage(msgs, urdf::ValidationMessage::kError, "limit"));
}

TEST_CASE("Validate: non-unit axis is warning") {
    urdf::Joint j("j1", "base_link", "child_link", "fixed");
    j.axis = urdf::Axis(Vector3{2.0f, 0.0f, 0.0f});
    auto robot = buildTwoLinkRobot(j);
    auto msgs = robot->validate();
    CHECK(hasMessage(msgs, urdf::ValidationMessage::kWarning, "unit"));
}

TEST_CASE("Validate: valid robot has no messages") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);
    auto msgs = robot->validate();
    CHECK(msgs.empty());
}

TEST_CASE("Validate: duplicate link names") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
    auto child = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
    auto joint_node = std::make_shared<urdf::JointNode>(
        urdf::Joint("j1", "base_link", "base_link", "fixed"), root, child);
    child->parent = joint_node;
    root->children.push_back(joint_node);

    auto robot = std::make_shared<urdf::Robot>(root);
    auto msgs = robot->validate();
    CHECK(hasMessage(msgs, urdf::ValidationMessage::kError, "Duplicate link"));
}

TEST_CASE("Validate: limit lower >= upper is warning") {
    urdf::Joint j("j1", "base_link", "child_link", "revolute");
    j.limit = urdf::Limit(1.0f, 0.5f, 10.0f, 2.0f);  // lower > upper
    auto robot = buildTwoLinkRobot(j);
    auto msgs = robot->validate();
    CHECK(hasMessage(msgs, urdf::ValidationMessage::kWarning, "lower"));
}

TEST_CASE("Inline material reference-only not promoted") {
    const std::string xml = R"(
        <robot name="test">
            <link name="base_link">
                <visual>
                    <geometry><box size="1 1 1"/></geometry>
                    <material name="existing_mat"/>
                </visual>
            </link>
        </robot>
    )";

    auto res = urdf::buildRobotFromString(xml);
    REQUIRE(res.ok());
    // Reference-only materials (no color/texture children) should not be promoted
    CHECK((*res.value)->getMaterials().empty());
}

TEST_CASE("Export preserves robot name, texture paths, and extra XML elements") {
    const std::string xml = R"(
        <robot name="my_custom_bot">
            <material name="wood">
                <texture filename="package://my_pkg/textures/wood.png"/>
            </material>
            <material name="metal">
                <texture filename="textures/metal.png"/>
            </material>
            <link name="base_link">
                <visual>
                    <geometry><box size="1 1 1"/></geometry>
                    <material name="wood"/>
                </visual>
            </link>
            <transmission name="tx1">
                <type>transmission_interface/SimpleTransmission</type>
            </transmission>
            <gazebo reference="base_link">
                <material>Gazebo/Wood</material>
            </gazebo>
            <ros2_control name="GazeboSystem" type="system">
                <hardware>
                    <plugin>gazebo_ros2_control/GazeboSystem</plugin>
                </hardware>
            </ros2_control>
        </robot>
    )";

    auto res = urdf::buildRobotFromString(xml, "/some/urdf/dir");
    REQUIRE(res.ok());
    urdf::RobotPtr robot = *res.value;

    CHECK(robot->getName() == "my_custom_bot");
    REQUIRE(robot->getMaterials().count("wood") == 1);
    CHECK(*robot->getMaterials().at("wood").texture_file == "package://my_pkg/textures/wood.png");
    REQUIRE(robot->getMaterials().at("wood").resolved_texture_file.has_value());
    CHECK(*robot->getMaterials().at("wood").resolved_texture_file !=
          "package://my_pkg/textures/wood.png");

    REQUIRE(robot->getMaterials().count("metal") == 1);
    CHECK(*robot->getMaterials().at("metal").texture_file == "textures/metal.png");
    REQUIRE(robot->getMaterials().at("metal").resolved_texture_file.has_value());
    CHECK(std::filesystem::path(*robot->getMaterials().at("metal").resolved_texture_file) ==
          std::filesystem::path("/some/urdf/dir") / "textures/metal.png");

    CHECK(robot->getTransmissions().size() == 1);
    CHECK(robot->getExtraXml().size() == 2);

    // Export and parse back
    std::string exported = urdf::exportRobotToString(*robot);
    pugi::xml_document out_doc;
    REQUIRE(out_doc.load_string(exported.c_str()));
    pugi::xml_node out_robot = out_doc.child("robot");
    REQUIRE_FALSE(out_robot.empty());
    CHECK(std::string(out_robot.attribute("name").as_string()) == "my_custom_bot");
    CHECK_FALSE(out_robot.child("gazebo").empty());
    CHECK(std::string(out_robot.child("gazebo").attribute("reference").as_string()) == "base_link");
    CHECK_FALSE(out_robot.child("ros2_control").empty());
    CHECK_FALSE(out_robot.child("transmission").empty());

    // Re-parse exported XML and ensure full fidelity
    auto res2 = urdf::buildRobotFromString(exported, "/some/urdf/dir");
    REQUIRE(res2.ok());
    CHECK((*res2.value)->getName() == "my_custom_bot");
    CHECK(*(*res2.value)->getMaterials().at("wood").texture_file ==
          "package://my_pkg/textures/wood.png");
    CHECK(*(*res2.value)->getMaterials().at("metal").texture_file == "textures/metal.png");
    CHECK((*res2.value)->getTransmissions().size() == 1);
    CHECK((*res2.value)->getExtraXml().size() == 2);
}

TEST_CASE("Export writes default robot name when omitted") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);

    std::string exported = urdf::exportRobotToString(*robot);
    pugi::xml_document doc;
    REQUIRE(doc.load_string(exported.c_str()));
    CHECK(std::string(doc.child("robot").attribute("name").as_string()) == "robot");
}

TEST_CASE("exportRobot returns write status for valid and invalid paths") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);
    robot->setName("disk_bot");

    auto tmp_path = std::filesystem::temp_directory_path() / "urdf_editor_export_test.urdf";
    CHECK(urdf::exportRobot(*robot, tmp_path.string()));

    auto loaded = urdf::buildRobot(tmp_path.string().c_str());
    REQUIRE(loaded.ok());
    CHECK((*loaded.value)->getName() == "disk_bot");
    CHECK((*loaded.value)->getRoot()->link.name == "base");

    std::error_code ec;
    std::filesystem::remove(tmp_path, ec);

    // Nonexistent parent directory must return false.
    CHECK_FALSE(
        urdf::exportRobot(*robot, "/nonexistent_dir_urdf_editor_xyz/cannot_write_here.urdf"));
}

TEST_CASE("Validate: non-positive primitive geometry dimensions are errors") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
    urdf::Visual v_box;
    v_box.geometry = urdf::Geometry(urdf::Box(Vector3{1.0f, 0.0f, 1.0f}));
    root->link.visual.push_back(v_box);

    urdf::Visual v_cyl;
    v_cyl.geometry = urdf::Geometry(urdf::Cylinder(-0.2f, 1.0f));
    root->link.visual.push_back(v_cyl);

    urdf::Collision c_sph;
    c_sph.geometry = urdf::Geometry(urdf::Sphere(0.0f));
    root->link.collision.push_back(c_sph);

    auto robot = std::make_shared<urdf::Robot>(root);
    auto msgs = robot->validate();
    CHECK(hasMessage(msgs, urdf::ValidationMessage::kError, "box dimensions"));
    CHECK(hasMessage(msgs, urdf::ValidationMessage::kError, "cylinder radius"));
    CHECK(hasMessage(msgs, urdf::ValidationMessage::kError, "sphere radius"));
}

TEST_CASE("Validate: missing mesh file and zero scale produce warnings") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
    urdf::Visual v_mesh;
    v_mesh.geometry = urdf::Geometry(urdf::Mesh(
        "missing.stl", "/nonexistent_mesh_path_urdf_editor.stl", Vector3{1.0f, 0.0f, 1.0f}));
    root->link.visual.push_back(v_mesh);

    auto robot = std::make_shared<urdf::Robot>(root);
    auto msgs = robot->validate();
    CHECK(hasMessage(msgs, urdf::ValidationMessage::kWarning, "mesh file not found"));
    CHECK(hasMessage(msgs, urdf::ValidationMessage::kWarning, "zero scale"));
}

TEST_CASE("Validate: inertia tensor positive-definiteness and triangle inequality") {
    SUBCASE("Non-positive-definite inertia is warned") {
        auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
        root->link.inertial =
            urdf::Inertial("0 0 0", "0 0 0", 1.0f, 1.0f, 1.0f, 1.0f, 2.0f, 0.0f, 0.0f);
        auto robot = std::make_shared<urdf::Robot>(root);
        auto msgs = robot->validate();
        CHECK(hasMessage(msgs, urdf::ValidationMessage::kWarning, "positive definite"));
    }

    SUBCASE("Triangle-inequality violation is warned") {
        auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
        root->link.inertial =
            urdf::Inertial("0 0 0", "0 0 0", 1.0f, 1.0f, 1.0f, 5.0f, 0.0f, 0.0f, 0.0f);
        auto robot = std::make_shared<urdf::Robot>(root);
        auto msgs = robot->validate();
        CHECK(hasMessage(msgs, urdf::ValidationMessage::kWarning, "triangle inequality"));
    }

    SUBCASE("Physically valid inertia passes cleanly") {
        auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
        const urdf::Geometry box(urdf::Box(Vector3{1.0f, 2.0f, 3.0f}));
        urdf::Inertia in = urdf::computeInertia(2.0f, box);
        root->link.inertial =
            urdf::Inertial("0 0 0", "0 0 0", 2.0f, in.ixx, in.iyy, in.izz, in.ixy, in.ixz, in.iyz);
        auto robot = std::make_shared<urdf::Robot>(root);
        auto msgs = robot->validate();
        CHECK(msgs.empty());
    }
}

TEST_CASE("Sample URDF files round-trip cleanly via buildRobot and exportRobotToString") {
    const std::filesystem::path resources_dir =
        std::filesystem::path(URDF_EDITOR_SOURCE_DIR) / "resources";

    auto countNodes = [](const urdf::RobotPtr& robot) {
        int links = 0;
        int joints = 0;
        robot->forEveryLink([&](const urdf::LinkNodePtr&) { ++links; });
        robot->forEveryJoint([&](const urdf::JointNodePtr&) { ++joints; });
        return std::pair<int, int>{links, joints};
    };

    SUBCASE("simple.urdf") {
        auto res = urdf::buildRobot((resources_dir / "simple.urdf").string().c_str());
        REQUIRE(res.ok());
        urdf::RobotPtr robot = *res.value;
        CHECK(robot->getName() == "robot");
        CHECK(robot->validate().empty());

        auto [links1, joints1] = countNodes(robot);
        std::string exported = urdf::exportRobotToString(*robot);
        auto res2 = urdf::buildRobotFromString(exported, resources_dir.string());
        REQUIRE(res2.ok());
        auto [links2, joints2] = countNodes(*res2.value);
        CHECK(links2 == links1);
        CHECK(joints2 == joints1);
        CHECK((*res2.value)->getMaterials().size() == robot->getMaterials().size());
        CHECK((*res2.value)->validate().empty());
    }

    SUBCASE("r2d2.urdf") {
        auto res = urdf::buildRobot((resources_dir / "r2d2.urdf").string().c_str());
        REQUIRE(res.ok());
        urdf::RobotPtr robot = *res.value;
        CHECK(robot->getName() == "visual");
        CHECK(robot->validate().empty());

        auto [links1, joints1] = countNodes(robot);
        std::string exported = urdf::exportRobotToString(*robot);
        auto res2 = urdf::buildRobotFromString(exported, resources_dir.string());
        REQUIRE(res2.ok());
        auto [links2, joints2] = countNodes(*res2.value);
        CHECK(links2 == links1);
        CHECK(joints2 == joints1);
        CHECK((*res2.value)->getName() == "visual");
        CHECK((*res2.value)->validate().empty());
    }
}

TEST_CASE("resolveFilePath resolves package://, relative, and absolute paths") {
    namespace fs = std::filesystem;

    struct ScopedEnvVar {
        std::string name;
        bool had_old = false;
        std::string old_val;

        ScopedEnvVar(std::string var_name, const std::string& new_val) : name(std::move(var_name)) {
            if (const char* cur = std::getenv(name.c_str())) {
                had_old = true;
                old_val = cur;
            }
#ifdef _WIN32
            _putenv_s(name.c_str(), new_val.c_str());
#else
            setenv(name.c_str(), new_val.c_str(), 1);
#endif
        }

        ~ScopedEnvVar() {
#ifdef _WIN32
            _putenv_s(name.c_str(), had_old ? old_val.c_str() : "");
#else
            if (had_old)
                setenv(name.c_str(), old_val.c_str(), 1);
            else
                unsetenv(name.c_str());
#endif
        }
    };

    const fs::path resources_dir = fs::path(URDF_EDITOR_SOURCE_DIR) / "resources";

    // package:// matches resources/package.xml (<name>urdf_tutorial</name>).
    std::string pkg_path = urdf::resolveFilePath("package://urdf_tutorial/meshes/l_finger.dae",
                                                 resources_dir.string());
    CHECK(fs::exists(pkg_path));
    CHECK(fs::path(pkg_path) == resources_dir / "meshes/l_finger.dae");

    // Cross-package resolution via ROS_PACKAGE_PATH, AMENT_PREFIX_PATH, and sibling workspace dirs.
    fs::path tmp_root = fs::temp_directory_path() / "urdf_editor_pkg_resolve_test";
    std::error_code ec;
    fs::remove_all(tmp_root, ec);

    fs::create_directories(tmp_root / "ws/src/source_pkg/urdf");
    fs::create_directories(tmp_root / "ws/src/sibling_pkg/meshes");
    fs::create_directories(tmp_root / "ros1_pkgs/mesh_pkg/meshes");
    fs::create_directories(tmp_root / "ros2_install/share/ros2_pkg/meshes");

    std::ofstream(tmp_root / "ws/src/source_pkg/package.xml")
        << "<package><name>source_pkg</name></package>";
    std::ofstream(tmp_root / "ws/src/sibling_pkg/package.xml")
        << "<package><name>  sibling_pkg\n</name></package>";
    std::ofstream(tmp_root / "ros1_pkgs/mesh_pkg/package.xml")
        << "<package><name>mesh_pkg</name></package>";
    std::ofstream(tmp_root / "ros2_install/share/ros2_pkg/package.xml")
        << "<package><name>ros2_pkg</name></package>";

    const std::string urdf_dir = (tmp_root / "ws/src/source_pkg/urdf").string();

    {
        // Does NOT mistakenly match source_pkg's package.xml when requesting mesh_pkg.
        ScopedEnvVar ros1_env("ROS_PACKAGE_PATH", (tmp_root / "ros1_pkgs").string());
        std::string resolved =
            urdf::resolveFilePath("package://mesh_pkg/meshes/part.dae", urdf_dir);
        CHECK(fs::path(resolved) == tmp_root / "ros1_pkgs/mesh_pkg/meshes/part.dae");
    }

    {
        ScopedEnvVar ros2_env("AMENT_PREFIX_PATH", (tmp_root / "ros2_install").string());
        std::string resolved = urdf::resolveFilePath("package://ros2_pkg/meshes/arm.stl", urdf_dir);
        CHECK(fs::path(resolved) == tmp_root / "ros2_install/share/ros2_pkg/meshes/arm.stl");
    }

    {
        // Unsourced sibling package in ws/src resolves without env vars.
        ScopedEnvVar clear_ros1("ROS_PACKAGE_PATH", "");
        ScopedEnvVar clear_ros2("AMENT_PREFIX_PATH", "");
        std::string resolved =
            urdf::resolveFilePath("package://sibling_pkg/meshes/grip.obj", urdf_dir);
        CHECK(fs::path(resolved) == tmp_root / "ws/src/sibling_pkg/meshes/grip.obj");
    }

    fs::remove_all(tmp_root, ec);

    // package:// without a matching package falls back to relative to urdf_dir.
    std::string fallback_path =
        urdf::resolveFilePath("package://missing_pkg/meshes/foo.stl", "/tmp/no_pkg_xml_here");
    CHECK(fs::path(fallback_path) == fs::path("/tmp/no_pkg_xml_here") / "meshes/foo.stl");

    // Relative path resolves against urdf_dir.
    CHECK(fs::path(urdf::resolveFilePath("meshes/arm.stl", "/robots/bot")) ==
          fs::path("/robots/bot") / "meshes/arm.stl");

    // Absolute path is returned as-is.
    const std::string abs_path = (fs::temp_directory_path() / "part.dae").string();
    CHECK(urdf::resolveFilePath(abs_path, "/robots/bot") == abs_path);
}

TEST_CASE("Geometry value semantics and cloneSubtree produce deep independent copies") {
    CHECK_FALSE(urdf::Geometry{}.hasShape());

    urdf::Geometry orig_box(urdf::Box(Vector3{1.0f, 2.0f, 3.0f}));
    urdf::Geometry copy_box = orig_box;
    REQUIRE(copy_box.as<urdf::Box>() != nullptr);
    copy_box.as<urdf::Box>()->size.x = 9.0f;
    CHECK(orig_box.as<urdf::Box>()->size.x == doctest::Approx(1.0f));

    urdf::Geometry orig_cyl(urdf::Cylinder(0.25f, 1.5f));
    urdf::Geometry copy_cyl = orig_cyl;
    REQUIRE(copy_cyl.as<urdf::Cylinder>() != nullptr);
    CHECK(copy_cyl.as<urdf::Cylinder>()->radius == doctest::Approx(0.25f));
    CHECK(copy_cyl.as<urdf::Cylinder>()->length == doctest::Approx(1.5f));

    urdf::Geometry orig_sph(urdf::Sphere(0.75f));
    urdf::Geometry copy_sph = orig_sph;
    REQUIRE(copy_sph.as<urdf::Sphere>() != nullptr);
    CHECK(copy_sph.as<urdf::Sphere>()->radius == doctest::Approx(0.75f));

    urdf::Geometry orig_mesh(urdf::Mesh("part.stl", "/dir/part.stl", Vector3{2.0f, 3.0f, 4.0f}));
    urdf::Geometry copy_mesh = orig_mesh;
    REQUIRE(copy_mesh.as<urdf::Mesh>() != nullptr);
    CHECK(copy_mesh.as<urdf::Mesh>()->filename == "part.stl");
    CHECK(copy_mesh.as<urdf::Mesh>()->resolved_path == "/dir/part.stl");
    CHECK(copy_mesh.as<urdf::Mesh>()->scale.z == doctest::Approx(4.0f));

    // Subtree clone: root -> j_arm -> arm -> j_hand -> hand
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    auto arm = std::make_shared<urdf::LinkNode>(urdf::Link("arm"), nullptr);
    urdf::Visual v;
    v.geometry = orig_box;
    arm->link.visual.push_back(v);
    auto j_arm = std::make_shared<urdf::JointNode>(urdf::Joint("j_arm", "root", "arm", "revolute"),
                                                   root, arm);
    arm->parent = j_arm;
    root->children.push_back(j_arm);

    auto hand = std::make_shared<urdf::LinkNode>(urdf::Link("hand"), nullptr);
    auto j_hand =
        std::make_shared<urdf::JointNode>(urdf::Joint("j_hand", "arm", "hand", "fixed"), arm, hand);
    hand->parent = j_hand;
    arm->children.push_back(j_hand);

    auto robot = std::make_shared<urdf::Robot>(root);

    // Root link has no incoming joint and cannot be cloned.
    CHECK(urdf::cloneSubtree(root, root, robot) == nullptr);

    auto cloned = urdf::cloneSubtree(arm, root, robot);
    REQUIRE(cloned != nullptr);
    CHECK(cloned->joint.name == "j_arm_copy");
    CHECK(cloned->joint.parent == "root");
    CHECK(cloned->child->link.name == "arm_copy");
    CHECK(cloned->joint.child == "arm_copy");
    REQUIRE(cloned->child->link.visual.size() == 1);
    REQUIRE(cloned->child->link.visual[0].geometry.as<urdf::Box>() != nullptr);
    cloned->child->link.visual[0].geometry.as<urdf::Box>()->size.x = 7.0f;
    CHECK(arm->link.visual[0].geometry.as<urdf::Box>()->size.x == doctest::Approx(1.0f));
    REQUIRE(cloned->child->children.size() == 1);
    CHECK(cloned->child->children[0]->joint.name == "j_hand_copy");
    CHECK(cloned->child->children[0]->child->link.name == "hand_copy");
}

TEST_CASE("Transmissions round-trip cleanly through parse and export") {
    const std::string xml = R"(
        <robot name="tx_bot">
            <link name="base_link"/>
            <transmission name="trans1">
                <type>transmission_interface/SimpleTransmission</type>
                <joint name="joint1">
                    <hardwareInterface>hardware_interface/EffortJointInterface</hardwareInterface>
                </joint>
                <actuator name="motor1"><mechanicalReduction>50</mechanicalReduction></actuator>
            </transmission>
            <transmission name="trans2">
                <type>transmission_interface/DifferentialTransmission</type>
            </transmission>
        </robot>
    )";

    auto res = urdf::buildRobotFromString(xml);
    REQUIRE(res.ok());
    REQUIRE((*res.value)->getTransmissions().size() == 2);

    const std::string exported = urdf::exportRobotToString(**res.value);
    pugi::xml_document out_doc;
    REQUIRE(out_doc.load_string(exported.c_str()));
    pugi::xml_node first = out_doc.child("robot").child("transmission");
    REQUIRE_FALSE(first.empty());
    CHECK(std::string(first.attribute("name").as_string()) == "trans1");
    CHECK(std::string(first.child("actuator").child("mechanicalReduction").child_value()) == "50");
    pugi::xml_node second = first.next_sibling("transmission");
    REQUIRE_FALSE(second.empty());
    CHECK(std::string(second.attribute("name").as_string()) == "trans2");

    // Empty transmissions produce no <transmission> tags.
    auto empty_res = urdf::buildRobotFromString("<robot name='no_tx'><link name='base'/></robot>");
    REQUIRE(empty_res.ok());
    CHECK((*empty_res.value)->getTransmissions().empty());
    pugi::xml_document empty_doc;
    REQUIRE(empty_doc.load_string(urdf::exportRobotToString(**empty_res.value).c_str()));
    CHECK(empty_doc.child("robot").child("transmission").empty());
}

TEST_CASE("URDF parse and export remain C-locale dot-formatted under comma decimal locales") {
    // Save and restore process LC_NUMERIC if a comma-decimal locale is installed on the host.
    struct ScopedLocale {
        std::string saved;
        ScopedLocale() {
            if (const char* prev = std::setlocale(LC_NUMERIC, nullptr)) {
                saved = prev;
            }
            for (const char* loc : {"de_DE.UTF-8", "fr_FR.UTF-8", "es_ES.UTF-8", "de_DE", "fr_FR",
                                    "de-DE", "fr-FR"}) {
                if (std::setlocale(LC_NUMERIC, loc) != nullptr) {
                    break;
                }
            }
        }
        ~ScopedLocale() {
            if (!saved.empty()) {
                std::setlocale(LC_NUMERIC, saved.c_str());
            }
        }
    } guard;

    const std::string xml = R"(
        <robot name="locale_bot">
            <material name="paint"><color rgba="0.25 0.5 0.75 1.0"/></material>
            <link name="base">
                <inertial>
                    <origin xyz="0.25 0.5 0.75" rpy="0.1 0.2 0.3"/>
                    <mass value="1.5"/>
                    <inertia ixx="0.125" iyy="0.25" izz="0.375" ixy="0" ixz="0" iyz="0"/>
                </inertial>
                <visual>
                    <geometry><box size="0.5 1.25 2.5"/></geometry>
                    <material name="paint"/>
                </visual>
                <collision>
                    <geometry><cylinder radius="0.25" length="1.5"/></geometry>
                </collision>
            </link>
            <link name="arm">
                <visual><geometry><sphere radius="0.75"/></geometry></visual>
            </link>
            <joint name="j1" type="revolute">
                <parent link="base"/><child link="arm"/>
                <axis xyz="0.0 0.5 0.5"/>
                <dynamics damping="0.25" friction="0.5"/>
                <limit lower="-1.5" upper="1.5" effort="12.5" velocity="3.5"/>
                <mimic joint="j1" multiplier="1.25" offset="0.5"/>
                <calibration rising="0.25" falling="0.75"/>
                <safety_controller k_velocity="2.5" k_position="1.5"
                                   soft_lower_limit="-1.25" soft_upper_limit="1.25"/>
            </joint>
        </robot>
    )";
    auto res = urdf::buildRobotFromString(xml);
    REQUIRE(res.ok());
    const std::string exported = urdf::exportRobotToString(**res.value);
    CHECK(exported.find(',') == std::string::npos);
    CHECK(exported.find("1.5") != std::string::npos);
    CHECK(exported.find("0.25") != std::string::npos);
    CHECK(exported.find("0.75") != std::string::npos);

    auto res2 = urdf::buildRobotFromString(exported);
    REQUIRE(res2.ok());
    const auto root = (*res2.value)->getRoot();
    REQUIRE(root->link.inertial.has_value());
    CHECK(root->link.inertial->mass == doctest::Approx(1.5F));
    REQUIRE(root->link.visual.size() == 1);
    REQUIRE(root->link.visual[0].geometry.as<urdf::Box>() != nullptr);
    CHECK(root->link.visual[0].geometry.as<urdf::Box>()->size.y == doctest::Approx(1.25F));
    REQUIRE(root->link.collision.size() == 1);
    REQUIRE(root->link.collision[0].geometry.as<urdf::Cylinder>() != nullptr);
    CHECK(root->link.collision[0].geometry.as<urdf::Cylinder>()->radius == doctest::Approx(0.25F));
    REQUIRE(root->children.size() == 1);
    REQUIRE(root->children[0]->joint.limit.has_value());
    CHECK(root->children[0]->joint.limit->effort == doctest::Approx(12.5F));

    // Comma-formatted floats must be rejected even under a comma-decimal LC_NUMERIC locale.
    const std::string bad_comma_xml = R"(
        <robot name="bad_locale_bot">
            <link name="base">
                <inertial>
                    <mass value="1,5"/>
                    <inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/>
                </inertial>
            </link>
        </robot>
    )";
    CHECK_FALSE(urdf::buildRobotFromString(bad_comma_xml).ok());
}
