#include <doctest/doctest.h>
#include <robot.h>

#include <pugixml.hpp>
#include <string>
#include <vector>

// Helper: build a minimal Robot with one root link and set transmissions.
static urdf::RobotPtr buildRobotWithTransmissions(const std::vector<std::string>& transmissions) {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);
    robot->setTransmissions(transmissions);
    return robot;
}

TEST_CASE("Transmission storage: set and get") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);

    CHECK(robot->getTransmissions().empty());

    std::vector<std::string> txs = {"<transmission name=\"t1\"/>", "<transmission name=\"t2\"/>"};
    robot->setTransmissions(txs);

    REQUIRE(robot->getTransmissions().size() == 2);
    CHECK(robot->getTransmissions()[0] == txs[0]);
    CHECK(robot->getTransmissions()[1] == txs[1]);
}

TEST_CASE("Transmission export round-trip: single transmission") {
    std::string tx_xml =
        "<transmission name=\"trans1\">\n"
        "\t<type>transmission_interface/SimpleTransmission</type>\n"
        "\t<joint name=\"joint1\">\n"
        "\t\t<hardwareInterface>hardware_interface/EffortJointInterface"
        "</hardwareInterface>\n"
        "\t</joint>\n"
        "\t<actuator name=\"motor1\">\n"
        "\t\t<mechanicalReduction>50</mechanicalReduction>\n"
        "\t</actuator>\n"
        "</transmission>\n";

    auto robot = buildRobotWithTransmissions({tx_xml});
    std::string exported = urdf::exportRobotToString(*robot);

    pugi::xml_document out_doc;
    REQUIRE(out_doc.load_string(exported.c_str()));
    pugi::xml_node tx_node = out_doc.child("robot").child("transmission");
    REQUIRE_FALSE(tx_node.empty());
    CHECK(std::string(tx_node.attribute("name").as_string()) == "trans1");
    CHECK_FALSE(tx_node.child("type").empty());
    CHECK(std::string(tx_node.child("type").child_value()) ==
          "transmission_interface/SimpleTransmission");
    CHECK(std::string(tx_node.child("joint").attribute("name").as_string()) == "joint1");
    CHECK(std::string(tx_node.child("actuator").attribute("name").as_string()) == "motor1");
}

TEST_CASE("Transmission export round-trip: multiple transmissions") {
    std::vector<std::string> txs = {
        "<transmission name=\"t1\"><type>SimpleTransmission</type></transmission>\n",
        "<transmission name=\"t2\"><type>DifferentialTransmission</type></transmission>\n",
    };

    auto robot = buildRobotWithTransmissions(txs);
    std::string exported = urdf::exportRobotToString(*robot);

    pugi::xml_document out_doc;
    REQUIRE(out_doc.load_string(exported.c_str()));
    pugi::xml_node robot_root = out_doc.child("robot");

    int count = 0;
    for (auto child = robot_root.child("transmission"); child;
         child = child.next_sibling("transmission")) {
        count++;
    }
    CHECK(count == 2);

    pugi::xml_node first = robot_root.child("transmission");
    CHECK(std::string(first.attribute("name").as_string()) == "t1");
    pugi::xml_node second = first.next_sibling("transmission");
    CHECK(std::string(second.attribute("name").as_string()) == "t2");
}

TEST_CASE("Transmission export: no transmissions produces no elements") {
    auto robot = buildRobotWithTransmissions({});
    std::string exported = urdf::exportRobotToString(*robot);

    pugi::xml_document out_doc;
    REQUIRE(out_doc.load_string(exported.c_str()));
    CHECK(out_doc.child("robot").child("transmission").empty());
}

TEST_CASE("Transmission parse: extract from URDF XML via buildRobotFromString") {
    const std::string xml = R"(
        <robot name="test_robot">
            <link name="base_link"/>
            <transmission name="trans1">
                <type>transmission_interface/SimpleTransmission</type>
                <joint name="joint1">
                    <hardwareInterface>hardware_interface/EffortJointInterface</hardwareInterface>
                </joint>
                <actuator name="motor1">
                    <mechanicalReduction>50</mechanicalReduction>
                </actuator>
            </transmission>
            <transmission name="trans2">
                <type>transmission_interface/SimpleTransmission</type>
                <joint name="joint2">
                    <hardwareInterface>hardware_interface/VelocityJointInterface</hardwareInterface>
                </joint>
                <actuator name="motor2">
                    <mechanicalReduction>100</mechanicalReduction>
                </actuator>
            </transmission>
        </robot>
    )";

    auto res = urdf::buildRobotFromString(xml);
    REQUIRE(res.ok());
    const auto& transmissions = (*res.value)->getTransmissions();
    REQUIRE(transmissions.size() == 2);

    pugi::xml_document tx1_doc;
    REQUIRE(tx1_doc.load_string(transmissions[0].c_str()));
    CHECK(std::string(tx1_doc.first_child().attribute("name").as_string()) == "trans1");

    pugi::xml_document tx2_doc;
    REQUIRE(tx2_doc.load_string(transmissions[1].c_str()));
    CHECK(std::string(tx2_doc.first_child().attribute("name").as_string()) == "trans2");
}

TEST_CASE("Transmission parse: no transmissions in URDF") {
    const std::string xml = R"(
        <robot name="test_robot">
            <link name="base_link"/>
        </robot>
    )";

    auto res = urdf::buildRobotFromString(xml);
    REQUIRE(res.ok());
    CHECK((*res.value)->getTransmissions().empty());
}

TEST_CASE("Transmission full round-trip: buildRobotFromString then exportRobotToString") {
    const std::string xml = R"(
        <robot name="test_robot">
            <link name="base_link"/>
            <transmission name="trans1">
                <type>transmission_interface/SimpleTransmission</type>
                <joint name="joint1">
                    <hardwareInterface>hardware_interface/EffortJointInterface</hardwareInterface>
                </joint>
                <actuator name="motor1">
                    <mechanicalReduction>50</mechanicalReduction>
                </actuator>
            </transmission>
        </robot>
    )";

    auto res = urdf::buildRobotFromString(xml);
    REQUIRE(res.ok());
    REQUIRE((*res.value)->getTransmissions().size() == 1);

    std::string exported = urdf::exportRobotToString(**res.value);
    pugi::xml_document out_doc;
    REQUIRE(out_doc.load_string(exported.c_str()));

    pugi::xml_node out_tx = out_doc.child("robot").child("transmission");
    REQUIRE_FALSE(out_tx.empty());
    CHECK(std::string(out_tx.attribute("name").as_string()) == "trans1");
    CHECK(std::string(out_tx.child("type").child_value()) ==
          "transmission_interface/SimpleTransmission");
    CHECK(std::string(out_tx.child("joint").attribute("name").as_string()) == "joint1");
    CHECK(std::string(out_tx.child("joint").child("hardwareInterface").child_value()) ==
          "hardware_interface/EffortJointInterface");
    CHECK(std::string(out_tx.child("actuator").attribute("name").as_string()) == "motor1");
    CHECK(std::string(out_tx.child("actuator").child("mechanicalReduction").child_value()) == "50");
}
