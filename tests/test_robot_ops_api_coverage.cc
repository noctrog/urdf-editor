#include <command.h>
#include <doctest/doctest.h>
#include <robot.h>
#include <robot_ops_api.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace {

constexpr float kNan = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();

struct TempDir {
    std::filesystem::path path;

    explicit TempDir(const std::string& prefix) {
        static std::atomic<uint64_t> counter{0};
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        path = std::filesystem::temp_directory_path() /
               (prefix + "_" + std::to_string(stamp) + "_" + std::to_string(++counter));
        std::error_code ec;
        const bool created = std::filesystem::create_directories(path, ec) && !ec;
        REQUIRE(created);
    }

    ~TempDir() {
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
    }

    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;
};

void writeUnitCubeStl(const std::filesystem::path& file_path) {
    const char* stl = R"(solid cube
facet normal 0 0 1
 outer loop
  vertex -0.5 -0.5 0.5
  vertex 0.5 -0.5 0.5
  vertex 0.5 0.5 0.5
 endloop
endfacet
facet normal 0 0 1
 outer loop
  vertex -0.5 -0.5 0.5
  vertex 0.5 0.5 0.5
  vertex -0.5 0.5 0.5
 endloop
endfacet
facet normal 0 0 -1
 outer loop
  vertex -0.5 -0.5 -0.5
  vertex 0.5 0.5 -0.5
  vertex 0.5 -0.5 -0.5
 endloop
endfacet
facet normal 0 0 -1
 outer loop
  vertex -0.5 -0.5 -0.5
  vertex -0.5 0.5 -0.5
  vertex 0.5 0.5 -0.5
 endloop
endfacet
facet normal 1 0 0
 outer loop
  vertex 0.5 -0.5 -0.5
  vertex 0.5 0.5 -0.5
  vertex 0.5 0.5 0.5
 endloop
endfacet
facet normal 1 0 0
 outer loop
  vertex 0.5 -0.5 -0.5
  vertex 0.5 0.5 0.5
  vertex 0.5 -0.5 0.5
 endloop
endfacet
facet normal -1 0 0
 outer loop
  vertex -0.5 -0.5 -0.5
  vertex -0.5 0.5 0.5
  vertex -0.5 0.5 -0.5
 endloop
endfacet
facet normal -1 0 0
 outer loop
  vertex -0.5 -0.5 -0.5
  vertex -0.5 -0.5 0.5
  vertex -0.5 0.5 0.5
 endloop
endfacet
facet normal 0 1 0
 outer loop
  vertex -0.5 0.5 -0.5
  vertex -0.5 0.5 0.5
  vertex 0.5 0.5 0.5
 endloop
endfacet
facet normal 0 1 0
 outer loop
  vertex -0.5 0.5 -0.5
  vertex 0.5 0.5 0.5
  vertex 0.5 0.5 -0.5
 endloop
endfacet
facet normal 0 -1 0
 outer loop
  vertex -0.5 -0.5 -0.5
  vertex 0.5 -0.5 0.5
  vertex -0.5 -0.5 0.5
 endloop
endfacet
facet normal 0 -1 0
 outer loop
  vertex -0.5 -0.5 -0.5
  vertex 0.5 -0.5 -0.5
  vertex 0.5 -0.5 0.5
 endloop
endfacet
endsolid cube
)";
    std::ofstream out(file_path);
    REQUIRE(out.is_open());
    out << stl;
}

urdf::RobotPtr buildRobotChecked(const std::string& xml, const std::string& urdf_dir = "") {
    auto res = urdf::buildRobotFromString(xml, urdf_dir);
    REQUIRE(res.ok());
    REQUIRE(res.value.has_value());
    auto robot = *res.value;
    robot->forwardKinematics();
    return robot;
}

urdf::LinkNodePtr mustLink(const urdf::Robot& robot, const std::string& name) {
    auto res = ops::findLinkStrict(robot, name);
    REQUIRE(res.ok);
    REQUIRE(res.value.has_value());
    return *res.value;
}

urdf::JointNodePtr mustJoint(const urdf::Robot& robot, const std::string& name) {
    auto res = ops::findJointStrict(robot, name);
    REQUIRE(res.ok);
    REQUIRE(res.value.has_value());
    return *res.value;
}

urdf::RobotPtr makeRichArmRobot() {
    return buildRobotChecked(R"(
        <robot name="arm_bot">
            <material name="red">
                <color rgba="0.8 0.1 0.1 1.0"/>
            </material>
            <material name="unused_mat">
                <color rgba="0.2 0.2 0.2 1.0"/>
            </material>
            <link name="base">
                <visual name="base_vis">
                    <geometry><box size="0.5 0.5 0.2"/></geometry>
                    <material name="red"/>
                </visual>
                <collision name="base_col">
                    <geometry><box size="0.5 0.5 0.2"/></geometry>
                </collision>
            </link>
            <link name="upper">
                <visual name="upper_vis">
                    <origin xyz="0 0 0.25" rpy="0 0 0"/>
                    <geometry><box size="0.1 0.1 0.5"/></geometry>
                </visual>
                <collision name="upper_col">
                    <origin xyz="0 0 0.25" rpy="0 0 0"/>
                    <geometry><box size="0.1 0.1 0.5"/></geometry>
                </collision>
            </link>
            <link name="forearm">
                <visual name="forearm_vis">
                    <origin xyz="0 0 0.2" rpy="0 0 0"/>
                    <geometry><box size="0.1 0.1 0.4"/></geometry>
                </visual>
            </link>
            <link name="hand">
                <visual>
                    <geometry><sphere radius="0.05"/></geometry>
                </visual>
            </link>
            <joint name="shoulder" type="revolute">
                <parent link="base"/><child link="upper"/>
                <origin xyz="0 0 0.2" rpy="0 0 0"/>
                <axis xyz="0 1 0"/>
                <limit lower="-1.5" upper="1.5" effort="10" velocity="2"/>
            </joint>
            <joint name="elbow" type="revolute">
                <parent link="upper"/><child link="forearm"/>
                <origin xyz="0 0 0.5" rpy="0 0 0"/>
                <axis xyz="0 1 0"/>
                <limit lower="0.2" upper="1.8" effort="8" velocity="2"/>
            </joint>
            <joint name="wrist" type="fixed">
                <parent link="forearm"/><child link="hand"/>
                <origin xyz="0 0 0.4" rpy="0 0 0"/>
            </joint>
            <transmission name="tx_upper">
                <joint name="shoulder"/>
                <link name="upper"/>
            </transmission>
            <gazebo reference="upper"><material>Gazebo/Red</material></gazebo>
            <gazebo reference="shoulder"><provideFeedback>true</provideFeedback></gazebo>
        </robot>
    )");
}

class FailOnRedoCommand : public Command {
   public:
    explicit FailOnRedoCommand(int& counter) : counter_(counter) {}

    CommandResult execute() override {
        if (executions_ > 0) {
            return CommandResult::Rejected("redo_conflict", "simulated redo conflict");
        }
        ++executions_;
        ++counter_;
        return CommandResult::Applied();
    }

    void undo() override { --counter_; }

   private:
    int& counter_;
    int executions_ = 0;
};

}  // namespace

TEST_CASE("robot_ops_api: parseJointType and jointTypeToString cover all joint types") {
    CHECK(ops::parseJointType("revolute") == urdf::Joint::kRevolute);
    CHECK(ops::parseJointType("continuous") == urdf::Joint::kContinuous);
    CHECK(ops::parseJointType("prismatic") == urdf::Joint::kPrismatic);
    CHECK(ops::parseJointType("fixed") == urdf::Joint::kFixed);
    CHECK(ops::parseJointType("floating") == urdf::Joint::kFloating);
    CHECK(ops::parseJointType("planar") == urdf::Joint::kPlanar);
    CHECK_FALSE(ops::parseJointType("hinge").has_value());
    CHECK_FALSE(ops::parseJointType("").has_value());

    CHECK(std::string(ops::jointTypeToString(urdf::Joint::kRevolute)) == "revolute");
    CHECK(std::string(ops::jointTypeToString(urdf::Joint::kContinuous)) == "continuous");
    CHECK(std::string(ops::jointTypeToString(urdf::Joint::kPrismatic)) == "prismatic");
    CHECK(std::string(ops::jointTypeToString(urdf::Joint::kFixed)) == "fixed");
    CHECK(std::string(ops::jointTypeToString(urdf::Joint::kFloating)) == "floating");
    CHECK(std::string(ops::jointTypeToString(urdf::Joint::kPlanar)) == "planar");
    CHECK(std::string(ops::jointTypeToString(urdf::Joint::kNumJointTypes)) == "fixed");
}

TEST_CASE(
    "robot_ops_api: findLinkStrict and findJointStrict handle empty, missing, and ambiguous") {
    auto robot = makeRichArmRobot();

    auto empty_link = ops::findLinkStrict(*robot, "");
    CHECK_FALSE(empty_link.ok);
    CHECK(empty_link.error.code == "invalid_argument");
    CHECK(empty_link.error.field == "link");

    auto missing_link = ops::findLinkStrict(*robot, "no_such_link");
    CHECK_FALSE(missing_link.ok);
    CHECK(missing_link.error.code == "not_found");

    auto empty_joint = ops::findJointStrict(*robot, "");
    CHECK_FALSE(empty_joint.ok);
    CHECK(empty_joint.error.code == "invalid_argument");
    CHECK(empty_joint.error.field == "joint");

    auto missing_joint = ops::findJointStrict(*robot, "no_such_joint");
    CHECK_FALSE(missing_joint.ok);
    CHECK(missing_joint.error.code == "not_found");

    // Bypass ops validation to inject duplicate names for ambiguity detection.
    mustLink(*robot, "forearm")->link.name = "upper";
    auto dup_link = ops::findLinkStrict(*robot, "upper");
    CHECK_FALSE(dup_link.ok);
    CHECK(dup_link.error.code == "ambiguous");
    CHECK(dup_link.error.field == "link");

    mustJoint(*robot, "elbow")->joint.name = "shoulder";
    auto dup_joint = ops::findJointStrict(*robot, "shoulder");
    CHECK_FALSE(dup_joint.ok);
    CHECK(dup_joint.error.code == "ambiguous");
    CHECK(dup_joint.error.field == "joint");
}

TEST_CASE("robot_ops_api: getLinkTransform and getJointTransform compute transforms and validate") {
    auto robot = buildRobotChecked(R"(
        <robot name="tf_bot">
            <link name="base"/>
            <link name="mid"/>
            <link name="tip"/>
            <joint name="j1" type="fixed">
                <parent link="base"/><child link="mid"/>
                <origin xyz="1 2 3" rpy="0 0 1.5707963"/>
            </joint>
            <joint name="j2" type="fixed">
                <parent link="mid"/><child link="tip"/>
            </joint>
        </robot>
    )");

    auto missing_link = ops::getLinkTransform(*robot, "ghost");
    CHECK_FALSE(missing_link.ok);
    CHECK(missing_link.error.code == "not_found");

    auto missing_joint = ops::getJointTransform(*robot, "ghost_j");
    CHECK_FALSE(missing_joint.ok);
    CHECK(missing_joint.error.code == "not_found");

    auto j1_tf = ops::getJointTransform(*robot, "j1");
    REQUIRE(j1_tf.ok);
    CHECK(j1_tf.value->xyz.x == doctest::Approx(1.0));
    CHECK(j1_tf.value->xyz.y == doctest::Approx(2.0));
    CHECK(j1_tf.value->xyz.z == doctest::Approx(3.0));
    CHECK(j1_tf.value->rpy.z == doctest::Approx(1.5707963).epsilon(1e-4));

    // j2 has no explicit <origin>, so its frame equals its parent link's world transform.
    auto j2_tf = ops::getJointTransform(*robot, "j2");
    REQUIRE(j2_tf.ok);
    CHECK(j2_tf.value->xyz.x == doctest::Approx(1.0));
    CHECK(j2_tf.value->xyz.y == doctest::Approx(2.0));
    CHECK(j2_tf.value->xyz.z == doctest::Approx(3.0));
    CHECK(j2_tf.value->rpy.z == doctest::Approx(1.5707963).epsilon(1e-4));

    mustLink(*robot, "mid")->w_T_l.m12 = kNan;
    auto bad_link_tf = ops::getLinkTransform(*robot, "mid");
    CHECK_FALSE(bad_link_tf.ok);
    CHECK(bad_link_tf.error.code == "invalid_argument");

    auto bad_joint_tf = ops::getJointTransform(*robot, "j2");
    CHECK_FALSE(bad_joint_tf.ok);
    CHECK(bad_joint_tf.error.code == "invalid_argument");
}

TEST_CASE(
    "robot_ops_api: computeBounds covers missing link, skipped geometry, and float overflow") {
    auto robot = makeRichArmRobot();

    auto missing = ops::computeBounds(*robot, std::string("missing_link"));
    CHECK_FALSE(missing.ok);
    CHECK(missing.error.code == "not_found");

    auto base = mustLink(*robot, "base");
    base->link.visual.push_back(urdf::Visual{});
    auto single = ops::computeBounds(*robot, std::string("base"));
    REQUIRE(single.ok);
    CHECK(single.value->valid);
    CHECK(single.value->skipped_geometries == 1);
    CHECK(single.value->size.x == doctest::Approx(0.5));
    CHECK(single.value->size.y == doctest::Approx(0.5));
    CHECK(single.value->size.z == doctest::Approx(0.2));

    {
        auto vis_ov = buildRobotChecked(R"(
            <robot name="ov_vis">
                <link name="base">
                    <visual>
                        <origin xyz="2.5e38 0 0" rpy="0 0 0"/>
                        <geometry><box size="1 1 1"/></geometry>
                    </visual>
                </link>
            </robot>
        )");
        mustLink(*vis_ov, "base")->w_T_l = MatrixTranslate(2.5e38F, 0.0F, 0.0F);
        auto res = ops::computeBounds(*vis_ov);
        CHECK_FALSE(res.ok);
        CHECK(res.error.code == "invalid_argument");
    }

    {
        auto col_ov = buildRobotChecked(R"(
            <robot name="ov_col">
                <link name="base">
                    <collision>
                        <origin xyz="2.5e38 0 0" rpy="0 0 0"/>
                        <geometry><box size="1 1 1"/></geometry>
                    </collision>
                </link>
            </robot>
        )");
        mustLink(*col_ov, "base")->w_T_l = MatrixTranslate(2.5e38F, 0.0F, 0.0F);
        auto res = ops::computeBounds(*col_ov);
        CHECK_FALSE(res.ok);
        CHECK(res.error.code == "invalid_argument");
    }

    // Individual corners are finite, but max - min exceeds FLT_MAX.
    {
        auto span_ov = buildRobotChecked(R"(
            <robot name="ov_span">
                <link name="base">
                    <visual>
                        <origin xyz="-2.5e38 0 0" rpy="0 0 0"/>
                        <geometry><box size="1 1 1"/></geometry>
                    </visual>
                    <visual>
                        <origin xyz="2.5e38 0 0" rpy="0 0 0"/>
                        <geometry><box size="1 1 1"/></geometry>
                    </visual>
                </link>
            </robot>
        )");
        auto res = ops::computeBounds(*span_ov);
        CHECK_FALSE(res.ok);
        CHECK(res.error.code == "invalid_argument");
    }
}

TEST_CASE(
    "robot_ops_api: getPose and applyPose cover reset, clamping, mimic, rejections, and overflow") {
    auto robot = buildRobotChecked(R"(
        <robot name="pose_bot">
            <link name="base"/>
            <link name="l_rev"/>
            <link name="l_cont"/>
            <link name="l_mim"/>
            <link name="l_fix"/>
            <joint name="j_rev" type="revolute">
                <parent link="base"/><child link="l_rev"/>
                <axis xyz="0 0 1"/>
                <limit lower="0.5" upper="2.0" effort="10" velocity="2"/>
            </joint>
            <joint name="j_cont" type="continuous">
                <parent link="base"/><child link="l_cont"/>
                <axis xyz="0 1 0"/>
            </joint>
            <joint name="j_mim" type="revolute">
                <parent link="base"/><child link="l_mim"/>
                <axis xyz="0 0 1"/>
                <limit lower="-10" upper="10" effort="10" velocity="2"/>
                <mimic joint="j_rev" multiplier="2.0" offset="0.1"/>
            </joint>
            <joint name="j_fix" type="fixed">
                <parent link="base"/><child link="l_fix"/>
            </joint>
        </robot>
    )");

    auto initial_pose = ops::getPose(*robot);
    REQUIRE(initial_pose.size() == 3);
    bool saw_rev = false;
    bool saw_cont = false;
    bool saw_mim = false;
    for (const auto& entry : initial_pose) {
        if (entry.name == "j_rev") {
            saw_rev = true;
            CHECK(entry.type == urdf::Joint::kRevolute);
            CHECK_FALSE(entry.is_mimic);
            REQUIRE(entry.lower.has_value());
            REQUIRE(entry.upper.has_value());
            CHECK(*entry.lower == doctest::Approx(0.5));
            CHECK(*entry.upper == doctest::Approx(2.0));
        } else if (entry.name == "j_cont") {
            saw_cont = true;
            CHECK(entry.type == urdf::Joint::kContinuous);
            CHECK_FALSE(entry.lower.has_value());
            CHECK_FALSE(entry.upper.has_value());
        } else if (entry.name == "j_mim") {
            saw_mim = true;
            CHECK(entry.is_mimic);
            CHECK(entry.mimic_joint == "j_rev");
        }
    }
    CHECK(saw_rev);
    CHECK(saw_cont);
    CHECK(saw_mim);

    auto applied = ops::applyPose(*robot,
                                  {{"j_rev", 5.0F},
                                   {"j_cont", kNan},
                                   {"j_mim", 1.0F},
                                   {"j_fix", 0.5F},
                                   {"no_such_joint", 0.2F}},
                                  /*reset_first=*/false, /*clamp_to_limits=*/true);
    REQUIRE(applied.ok);
    CHECK(applied.changed);
    CHECK(applied.value->applied.at("j_rev") == doctest::Approx(2.0));
    CHECK(applied.value->clamped.at("j_rev") == doctest::Approx(2.0));
    REQUIRE(applied.value->unknown.size() == 1);
    CHECK(applied.value->unknown[0] == "no_such_joint");
    REQUIRE(applied.value->mimic_driven.size() == 1);
    CHECK(applied.value->mimic_driven[0] == "j_mim");
    CHECK(applied.value->rejected.count("j_fix") == 1);
    CHECK(applied.value->rejected.count("j_cont") == 1);
    // mimic: 2.0 * 2.0 + 0.1
    CHECK(applied.value->effective.at("j_mim") == doctest::Approx(4.1));

    // Reset clamps 0.0 into j_rev's [0.5, 2.0] limit -> 0.5; mimic becomes 2.0 * 0.5 + 0.1 = 1.1.
    mustJoint(*robot, "j_cont")->q = 1.25F;
    auto reset_res = ops::applyPose(*robot, {}, /*reset_first=*/true, /*clamp_to_limits=*/true);
    REQUIRE(reset_res.ok);
    CHECK(reset_res.changed);
    CHECK(mustJoint(*robot, "j_rev")->q == doctest::Approx(0.5));
    CHECK(mustJoint(*robot, "j_cont")->q == doctest::Approx(0.0));
    CHECK(mustJoint(*robot, "j_mim")->q == doctest::Approx(1.1));

    {
        auto vis_robot = buildRobotChecked(R"(
            <robot name="slide_vis">
                <link name="base"/>
                <link name="slider">
                    <visual>
                        <origin xyz="2.5e38 0 0" rpy="0 0 0"/>
                        <geometry><box size="1 1 1"/></geometry>
                    </visual>
                </link>
                <joint name="slide" type="prismatic">
                    <parent link="base"/><child link="slider"/>
                    <axis xyz="1 0 0"/>
                    <limit lower="-1" upper="1" effort="10" velocity="1"/>
                </joint>
            </robot>
        )");
        auto ov = ops::applyPose(*vis_robot, {{"slide", 2.5e38F}}, false, false);
        CHECK_FALSE(ov.ok);
        CHECK(ov.error.code == "invalid_argument");
        CHECK(mustJoint(*vis_robot, "slide")->q == doctest::Approx(0.0));
    }
    {
        auto col_robot = buildRobotChecked(R"(
            <robot name="slide_col">
                <link name="base"/>
                <link name="slider">
                    <collision>
                        <origin xyz="2.5e38 0 0" rpy="0 0 0"/>
                        <geometry><box size="1 1 1"/></geometry>
                    </collision>
                </link>
                <joint name="slide" type="prismatic">
                    <parent link="base"/><child link="slider"/>
                    <axis xyz="1 0 0"/>
                    <limit lower="-1" upper="1" effort="10" velocity="1"/>
                </joint>
            </robot>
        )");
        auto ov = ops::applyPose(*col_robot, {{"slide", 2.5e38F}}, false, false);
        CHECK_FALSE(ov.ok);
        CHECK(ov.error.code == "invalid_argument");
        CHECK(mustJoint(*col_robot, "slide")->q == doctest::Approx(0.0));
    }
}

TEST_CASE("robot_ops_api: renameRobot handles no_robot, invalid names, no-op, and null history") {
    ops::EditContext empty_ctx;
    auto no_rob = ops::renameRobot(empty_ctx, "valid");
    CHECK_FALSE(no_rob.ok);
    CHECK(no_rob.error.code == "no_robot");

    auto robot = makeRichArmRobot();
    // Pass nullptr history to exercise the direct execution path in runCommand.
    ops::EditContext direct_ctx{robot, nullptr, Shader{}};

    auto bad_name = ops::renameRobot(direct_ctx, "");
    CHECK_FALSE(bad_name.ok);
    CHECK(bad_name.error.code == "invalid_argument");
    CHECK(bad_name.error.field == "name");

    auto noop = ops::renameRobot(direct_ctx, "arm_bot");
    CHECK(noop.ok);
    CHECK_FALSE(noop.changed);

    auto ok = ops::renameRobot(direct_ctx, "renamed_bot");
    CHECK(ok.ok);
    CHECK(ok.changed);
    CHECK(robot->getName() == "renamed_bot");
}

TEST_CASE("robot_ops_api: addJoint validates all spec fields and child geometries") {
    auto robot = makeRichArmRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    auto base_spec = []() {
        ops::AddJointSpec s;
        s.parent_link = "base";
        s.joint_name = "new_j";
        s.child_link = "new_l";
        s.type = urdf::Joint::kFixed;
        return s;
    };

    {
        auto s = base_spec();
        s.child_link = "";
        auto r = ops::addJoint(ctx, s);
        CHECK_FALSE(r.ok);
        CHECK(r.error.field == "child_link");
    }
    {
        auto s = base_spec();
        s.parent_link = "missing";
        auto r = ops::addJoint(ctx, s);
        CHECK_FALSE(r.ok);
        CHECK(r.error.code == "not_found");
        CHECK(r.error.field == "parent_link");
    }
    {
        auto s = base_spec();
        s.joint_name = "shoulder";
        auto r = ops::addJoint(ctx, s);
        CHECK_FALSE(r.ok);
        CHECK(r.error.code == "duplicate_name");
        CHECK(r.error.field == "joint_name");
    }
    {
        auto s = base_spec();
        s.child_link = "upper";
        auto r = ops::addJoint(ctx, s);
        CHECK_FALSE(r.ok);
        CHECK(r.error.code == "duplicate_name");
        CHECK(r.error.field == "child_link");
    }
    {
        auto s = base_spec();
        s.type = urdf::Joint::kRevolute;
        auto r = ops::addJoint(ctx, s);
        CHECK_FALSE(r.ok);
        CHECK(r.error.code == "invalid_argument");
        CHECK(r.error.field == "limit");
    }
    {
        auto s = base_spec();
        s.origin = urdf::Origin({kNan, 0.0F, 0.0F}, Vector3Zero());
        auto r = ops::addJoint(ctx, s);
        CHECK_FALSE(r.ok);
        CHECK(r.error.field == "origin");
    }
    {
        auto s = base_spec();
        s.axis = urdf::Axis(Vector3{kInf, 0.0F, 0.0F});
        CHECK_FALSE(ops::addJoint(ctx, s).ok);
        s.axis = urdf::Axis(Vector3{0.0F, 0.0F, 0.0F});
        auto r = ops::addJoint(ctx, s);
        CHECK_FALSE(r.ok);
        CHECK(r.error.field == "axis");
    }
    {
        auto s = base_spec();
        s.type = urdf::Joint::kPrismatic;
        s.limit = urdf::Limit(0.0F, kNan, 1.0F, 1.0F);
        CHECK_FALSE(ops::addJoint(ctx, s).ok);
        s.limit = urdf::Limit(2.0F, 1.0F, 1.0F, 1.0F);
        CHECK_FALSE(ops::addJoint(ctx, s).ok);
        s.limit = urdf::Limit(-1.0F, 1.0F, -1.0F, 1.0F);
        auto r = ops::addJoint(ctx, s);
        CHECK_FALSE(r.ok);
        CHECK(r.error.field == "limit");
    }
    {
        auto s = base_spec();
        s.dynamics = urdf::Dynamics(kNan, 0.1F);
        auto r = ops::addJoint(ctx, s);
        CHECK_FALSE(r.ok);
        CHECK(r.error.field == "dynamics");
    }
    {
        auto s = base_spec();
        s.mimic = urdf::Mimic{"", 1.0F, 0.0F};
        CHECK_FALSE(ops::addJoint(ctx, s).ok);
        s.mimic = urdf::Mimic{"shoulder", kInf, 0.0F};
        CHECK_FALSE(ops::addJoint(ctx, s).ok);
        s.mimic = urdf::Mimic{"nonexistent_joint", 1.0F, 0.0F};
        auto r = ops::addJoint(ctx, s);
        CHECK_FALSE(r.ok);
        CHECK(r.error.code == "not_found");
    }
    {
        auto s = base_spec();
        urdf::Inertial in;
        in.mass = 1.0F;
        in.origin = urdf::Origin({kNan, 0.0F, 0.0F}, Vector3Zero());
        s.child_inertial = in;
        CHECK_FALSE(ops::addJoint(ctx, s).ok);

        in = urdf::Inertial{};
        in.mass = 0.0F;
        s.child_inertial = in;
        CHECK_FALSE(ops::addJoint(ctx, s).ok);

        in.mass = 1.0F;
        in.inertia = urdf::Inertia(0.1F, 0.1F, 0.1F, kNan, 0.0F, 0.0F);
        s.child_inertial = in;
        CHECK_FALSE(ops::addJoint(ctx, s).ok);

        in.inertia = urdf::Inertia(-0.1F, 0.1F, 0.1F, 0.0F, 0.0F, 0.0F);
        s.child_inertial = in;
        auto r = ops::addJoint(ctx, s);
        CHECK_FALSE(r.ok);
        CHECK(r.error.field == "child.inertial.inertia");
    }
    {
        auto s = base_spec();
        urdf::Visual v;
        v.geometry = urdf::Geometry(urdf::Box(Vector3{0.1F, 0.1F, 0.1F}));
        v.origin = urdf::Origin({0.0F, kInf, 0.0F}, Vector3Zero());
        s.child_visuals = {v};
        CHECK_FALSE(ops::addJoint(ctx, s).ok);

        v.origin = std::nullopt;
        v.geometry = urdf::Geometry{};
        s.child_visuals = {v};
        CHECK_FALSE(ops::addJoint(ctx, s).ok);

        v.geometry = urdf::Geometry(urdf::Box(Vector3{0.0F, 1.0F, 1.0F}));
        s.child_visuals = {v};
        CHECK_FALSE(ops::addJoint(ctx, s).ok);

        v.geometry = urdf::Geometry(urdf::Cylinder(-0.1F, 1.0F));
        s.child_visuals = {v};
        CHECK_FALSE(ops::addJoint(ctx, s).ok);

        v.geometry = urdf::Geometry(urdf::Sphere(0.0F));
        s.child_visuals = {v};
        CHECK_FALSE(ops::addJoint(ctx, s).ok);

        v.geometry = urdf::Geometry(urdf::Mesh(""));
        s.child_visuals = {v};
        CHECK_FALSE(ops::addJoint(ctx, s).ok);

        v.geometry = urdf::Geometry(urdf::Mesh("cube.stl", "", Vector3{1.0F, 0.0F, 1.0F}));
        s.child_visuals = {v};
        CHECK_FALSE(ops::addJoint(ctx, s).ok);
    }
    {
        auto s = base_spec();
        urdf::Collision c;
        c.name = std::string(
            "\x01"
            "bad");
        c.geometry = urdf::Geometry(urdf::Box(Vector3{0.1F, 0.1F, 0.1F}));
        s.child_collisions = {c};
        CHECK_FALSE(ops::addJoint(ctx, s).ok);

        c.name = "col_ok";
        c.origin = urdf::Origin({0.0F, 0.0F, kNan}, Vector3Zero());
        s.child_collisions = {c};
        CHECK_FALSE(ops::addJoint(ctx, s).ok);

        c.origin = std::nullopt;
        c.geometry = urdf::Geometry(urdf::Sphere(-1.0F));
        s.child_collisions = {c};
        CHECK_FALSE(ops::addJoint(ctx, s).ok);
    }

    TempDir tmp("robot_ops_add_joint");
    const auto stl_path = tmp.path / "cube.stl";
    writeUnitCubeStl(stl_path);
    robot->setUrdfDir(tmp.path.string());

    auto full = base_spec();
    full.type = urdf::Joint::kRevolute;
    full.origin = urdf::Origin({0.1F, 0.2F, 0.3F}, {0.0F, 0.0F, 0.0F});
    full.axis = urdf::Axis(Vector3{0.0F, 0.0F, 1.0F});
    full.limit = urdf::Limit(-1.0F, 1.0F, 5.0F, 2.0F);
    full.dynamics = urdf::Dynamics(0.2F, 0.05F);
    full.calibration = urdf::Calibration{0.1F, -0.1F};
    full.safety_controller = urdf::SafetyController{1.0F, 2.0F, -0.9F, 0.9F};

    urdf::Inertial good_in;
    good_in.mass = 2.0F;
    good_in.inertia = urdf::Inertia(0.1F, 0.2F, 0.3F, 0.0F, 0.0F, 0.0F);
    full.child_inertial = good_in;

    urdf::Visual vis;
    vis.name = "mesh_vis";
    vis.geometry = urdf::Geometry(urdf::Mesh("cube.stl"));
    full.child_visuals.push_back(vis);

    urdf::Collision col;
    col.name = "box_col";
    col.origin = urdf::Origin({0.0F, 0.0F, 0.05F}, Vector3Zero());
    col.geometry = urdf::Geometry(urdf::Box(Vector3{0.2F, 0.2F, 0.2F}));
    full.child_collisions.push_back(col);

    auto added = ops::addJoint(ctx, full);
    REQUIRE(added.ok);
    CHECK(added.changed);
    auto jn = mustJoint(*robot, "new_j");
    REQUIRE(jn->joint.dynamics.has_value());
    CHECK(jn->joint.dynamics->damping == doctest::Approx(0.2));
    REQUIRE(jn->child->link.inertial.has_value());
    CHECK(jn->child->link.inertial->mass == doctest::Approx(2.0));
    REQUIRE(jn->child->link.visual.size() == 1);
    REQUIRE(jn->child->link.collision.size() == 1);
    CHECK(jn->child->link.collision[0].name == std::optional<std::string>("box_col"));
}

TEST_CASE(
    "robot_ops_api: deleteLink and deleteJoint handle root check, subtrees, and XML warnings") {
    auto robot = makeRichArmRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    auto root_del = ops::deleteLink(ctx, "base");
    CHECK_FALSE(root_del.ok);
    CHECK(root_del.error.code == "invalid_argument");
    CHECK(root_del.error.field == "link");

    auto missing_del = ops::deleteJoint(ctx, "no_such_joint");
    CHECK_FALSE(missing_del.ok);
    CHECK(missing_del.error.code == "not_found");

    auto del_res = ops::deleteLink(ctx, "upper");
    REQUIRE(del_res.ok);
    CHECK(del_res.changed);
    CHECK(del_res.value->root_joint == "shoulder");
    CHECK(del_res.value->deleted_links.size() == 3);
    CHECK(del_res.value->deleted_joints.size() == 3);
    CHECK_FALSE(del_res.warnings.empty());
    bool saw_extra_xml_warning = false;
    for (const auto& w : del_res.warnings) {
        if (w.find("opaque top-level XML extension") != std::string::npos) {
            saw_extra_xml_warning = true;
        }
    }
    CHECK(saw_extra_xml_warning);
    CHECK_FALSE(ops::findLinkStrict(*robot, "forearm").ok);

    auto undone = ops::undoSteps(ctx, 1);
    REQUIRE(undone.ok);
    CHECK(*undone.value == 1);
    CHECK(ops::findLinkStrict(*robot, "forearm").ok);
    CHECK(ops::findLinkStrict(*robot, "hand").ok);
}

TEST_CASE(
    "robot_ops_api: reparentJoint covers errors, no-op, preserve_world_transform, and overflow") {
    auto robot = makeRichArmRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    auto bad_joint = ops::reparentJoint(ctx, "missing_j", "base");
    CHECK_FALSE(bad_joint.ok);
    CHECK(bad_joint.error.field == "joint");

    auto bad_parent = ops::reparentJoint(ctx, "elbow", "missing_l");
    CHECK_FALSE(bad_parent.ok);
    CHECK(bad_parent.error.field == "parent");

    auto noop = ops::reparentJoint(ctx, "elbow", "upper");
    CHECK(noop.ok);
    CHECK_FALSE(noop.changed);

    // Use a rotated, translated parent chain so reparenting exercises both translation and
    // orientation preservation in world space.
    auto rot_robot = buildRobotChecked(R"(
        <robot name="rep_rot">
            <link name="base"/>
            <link name="upper"/>
            <link name="forearm"/>
            <joint name="shoulder" type="fixed">
                <parent link="base"/>
                <child link="upper"/>
                <origin xyz="0.3 -0.4 0.5" rpy="0.25 -0.35 0.6"/>
            </joint>
            <joint name="elbow" type="fixed">
                <parent link="upper"/>
                <child link="forearm"/>
                <origin xyz="0.2 0.1 -0.3" rpy="-0.2 0.45 0.15"/>
            </joint>
        </robot>
    )");
    CommandBuffer rot_history;
    ops::EditContext rot_ctx{rot_robot, &rot_history, Shader{}};

    auto before_tf = ops::getJointTransform(*rot_robot, "elbow");
    REQUIRE(before_tf.ok);
    auto rep = ops::reparentJoint(rot_ctx, "elbow", "base", /*preserve_world_transform=*/true);
    REQUIRE(rep.ok);
    CHECK(rep.changed);
    auto after_tf = ops::getJointTransform(*rot_robot, "elbow");
    REQUIRE(after_tf.ok);
    CHECK(after_tf.value->xyz.x == doctest::Approx(before_tf.value->xyz.x).epsilon(1e-4));
    CHECK(after_tf.value->xyz.y == doctest::Approx(before_tf.value->xyz.y).epsilon(1e-4));
    CHECK(after_tf.value->xyz.z == doctest::Approx(before_tf.value->xyz.z).epsilon(1e-4));
    CHECK(after_tf.value->rpy.x == doctest::Approx(before_tf.value->rpy.x).epsilon(1e-4));
    CHECK(after_tf.value->rpy.y == doctest::Approx(before_tf.value->rpy.y).epsilon(1e-4));
    CHECK(after_tf.value->rpy.z == doctest::Approx(before_tf.value->rpy.z).epsilon(1e-4));

    auto undone = ops::undoSteps(rot_ctx, 1);
    REQUIRE(undone.ok);
    CHECK(mustJoint(*rot_robot, "elbow")->parent.lock()->link.name == "upper");

    auto ov_robot = buildRobotChecked(R"(
        <robot name="rep_ov">
            <link name="base"/>
            <link name="far"/>
            <link name="child">
                <visual><geometry><box size="1 1 1"/></geometry></visual>
            </link>
            <joint name="j_far" type="fixed">
                <parent link="base"/><child link="far"/>
                <origin xyz="2.5e38 0 0" rpy="0 0 0"/>
            </joint>
            <joint name="j_child" type="fixed">
                <parent link="base"/><child link="child"/>
                <origin xyz="2.5e38 0 0" rpy="0 0 0"/>
            </joint>
        </robot>
    )");
    CommandBuffer ov_hist;
    ops::EditContext ov_ctx{ov_robot, &ov_hist, Shader{}};
    auto ov_res = ops::reparentJoint(ov_ctx, "j_child", "far", /*preserve_world_transform=*/false);
    CHECK_FALSE(ov_res.ok);
    CHECK(ov_res.error.code == "invalid_argument");
    CHECK(mustJoint(*ov_robot, "j_child")->parent.lock()->link.name == "base");
}

TEST_CASE("robot_ops_api: renameLink and renameJoint handle errors, warnings, and undo") {
    ops::EditContext empty_ctx;
    CHECK_FALSE(ops::renameLink(empty_ctx, "upper", "upper_2").ok);

    auto robot = makeRichArmRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    auto bad_link_name = ops::renameLink(ctx, "upper", "");
    CHECK_FALSE(bad_link_name.ok);
    CHECK(bad_link_name.error.field == "new_name");

    auto missing_link = ops::renameLink(ctx, "ghost", "new_link");
    CHECK_FALSE(missing_link.ok);
    CHECK(missing_link.error.field == "old_name");

    auto dup_link = ops::renameLink(ctx, "upper", "base");
    CHECK_FALSE(dup_link.ok);
    CHECK(dup_link.error.field == "new_name");

    auto same_link = ops::renameLink(ctx, "upper", "upper");
    CHECK(same_link.ok);
    CHECK_FALSE(same_link.changed);

    auto ok_link = ops::renameLink(ctx, "upper", "upper_arm");
    REQUIRE(ok_link.ok);
    CHECK(ok_link.changed);
    CHECK(ok_link.warnings.size() >= 2);  // <transmission> and <gazebo> both reference "upper".
    CHECK(ops::findLinkStrict(*robot, "upper_arm").ok);

    auto undone = ops::undoSteps(ctx, 1);
    REQUIRE(undone.ok);
    CHECK(ops::findLinkStrict(*robot, "upper").ok);

    auto bad_j = ops::renameJoint(ctx, "shoulder", "");
    CHECK_FALSE(bad_j.ok);
    CHECK(bad_j.error.field == "new_name");

    auto missing_j = ops::renameJoint(ctx, "ghost_j", "new_j");
    CHECK_FALSE(missing_j.ok);
    CHECK(missing_j.error.field == "old_name");
}

TEST_CASE("robot_ops_api: cloneSubtree and mirrorSubtree handle validation and command errors") {
    ops::EditContext empty_ctx;
    CHECK_FALSE(ops::cloneSubtree(empty_ctx, "upper").ok);
    CHECK_FALSE(ops::mirrorSubtree(empty_ctx, "upper", urdf::MirrorOptions{}).ok);

    auto robot = makeRichArmRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    auto missing_clone = ops::cloneSubtree(ctx, "missing");
    CHECK_FALSE(missing_clone.ok);
    CHECK(missing_clone.error.field == "link");

    auto missing_mirror = ops::mirrorSubtree(ctx, "missing", urdf::MirrorOptions{});
    CHECK_FALSE(missing_mirror.ok);
    CHECK(missing_mirror.error.field == "link");

    ops::AddJointSpec spec;
    spec.parent_link = "base";
    spec.joint_name = "j_aa";
    spec.child_link = "aa_link";
    spec.type = urdf::Joint::kFixed;
    REQUIRE(ops::addJoint(ctx, spec).ok);

    // replace_str (200B) is valid on its own, but replacing both 'a's in "aa_link" exceeds
    // kMaxPersistedNameBytes inside MirrorSubtreeCommand.
    urdf::MirrorOptions overflow_opts;
    overflow_opts.axis = urdf::MirrorAxis::kY;
    overflow_opts.find_str = "a";
    overflow_opts.replace_str = std::string(200, 'x');
    auto ov_mirror = ops::mirrorSubtree(ctx, "aa_link", overflow_opts);
    CHECK_FALSE(ov_mirror.ok);
    CHECK(ov_mirror.error.code == "invalid_argument");
    CHECK(ov_mirror.error.field == "replace");
}

TEST_CASE("robot_ops_api: updateLink covers inertial, visual, and collision CRUD and error paths") {
    auto robot = makeRichArmRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    auto missing = ops::updateLink(ctx, "ghost", ops::LinkPatch{});
    CHECK_FALSE(missing.ok);
    CHECK(missing.error.field == "link");

    auto noop = ops::updateLink(ctx, "upper", ops::LinkPatch{});
    CHECK(noop.ok);
    CHECK_FALSE(noop.changed);

    {
        ops::LinkPatch p;
        p.inertial = ops::OptionalPatch<ops::InertialPatch>::Clear();
        auto r = ops::updateLink(ctx, "upper", p);
        CHECK(r.ok);
        CHECK_FALSE(r.changed);
    }

    {
        ops::LinkPatch p;
        ops::InertialPatch ip;
        ip.mass = -2.0F;
        p.inertial = ops::OptionalPatch<ops::InertialPatch>::Set(ip);
        auto r = ops::updateLink(ctx, "upper", p);
        CHECK_FALSE(r.ok);
        CHECK(r.error.field == "inertial.mass");
    }

    {
        ops::LinkPatch p;
        ops::InertialPatch ip;
        ip.origin = urdf::Origin({0.0F, 0.0F, 0.25F}, Vector3Zero());
        ip.mass = 3.0F;
        ip.inertia = urdf::Inertia(0.1F, 0.1F, 0.05F, 0.0F, 0.0F, 0.0F);
        p.inertial = ops::OptionalPatch<ops::InertialPatch>::Set(ip);
        REQUIRE(ops::updateLink(ctx, "upper", p).ok);

        ops::LinkPatch p2;
        ops::InertialPatch ip2;
        ip2.mass = 4.5F;
        p2.inertial = ops::OptionalPatch<ops::InertialPatch>::Set(ip2);
        REQUIRE(ops::updateLink(ctx, "upper", p2).ok);
        const auto& cur_in = mustLink(*robot, "upper")->link.inertial;
        REQUIRE(cur_in.has_value());
        CHECK(cur_in->mass == doctest::Approx(4.5));
        CHECK(cur_in->origin.xyz.z == doctest::Approx(0.25));

        ops::LinkPatch p3;
        p3.inertial = ops::OptionalPatch<ops::InertialPatch>::Clear();
        REQUIRE(ops::updateLink(ctx, "upper", p3).ok);
        CHECK_FALSE(mustLink(*robot, "upper")->link.inertial.has_value());

        REQUIRE(ops::undoSteps(ctx, 1).ok);
        CHECK(mustLink(*robot, "upper")->link.inertial.has_value());
    }

    {
        ops::LinkPatch bad_name_p;
        ops::VisualPatchOp v_bad;
        v_bad.kind = ops::VisualPatchOp::Kind::kAppend;
        v_bad.name =
            ops::OptionalPatch<std::string>::Set(std::string("\x01"
                                                             "bad"));
        bad_name_p.visuals.push_back(v_bad);
        CHECK_FALSE(ops::updateLink(ctx, "upper", bad_name_p).ok);

        ops::LinkPatch bad_orig_p;
        ops::VisualPatchOp v_orig;
        v_orig.kind = ops::VisualPatchOp::Kind::kAppend;
        v_orig.origin =
            ops::OptionalPatch<urdf::Origin>::Set(urdf::Origin({kNan, 0.0F, 0.0F}, Vector3Zero()));
        bad_orig_p.visuals.push_back(v_orig);
        CHECK_FALSE(ops::updateLink(ctx, "upper", bad_orig_p).ok);

        ops::LinkPatch bad_mat_p;
        ops::VisualPatchOp v_mat;
        v_mat.kind = ops::VisualPatchOp::Kind::kAppend;
        v_mat.material_name = ops::OptionalPatch<std::string>::Set("");
        bad_mat_p.visuals.push_back(v_mat);
        CHECK_FALSE(ops::updateLink(ctx, "upper", bad_mat_p).ok);

        ops::LinkPatch bad_geom_p;
        ops::VisualPatchOp v_geom;
        v_geom.kind = ops::VisualPatchOp::Kind::kAppend;
        v_geom.geometry = urdf::Geometry(urdf::Sphere(-1.0F));
        bad_geom_p.visuals.push_back(v_geom);
        CHECK_FALSE(ops::updateLink(ctx, "upper", bad_geom_p).ok);

        ops::LinkPatch oor_rm;
        ops::VisualPatchOp rm_bad;
        rm_bad.kind = ops::VisualPatchOp::Kind::kRemove;
        rm_bad.index = 99;
        oor_rm.visuals.push_back(rm_bad);
        CHECK(ops::updateLink(ctx, "upper", oor_rm).error.code == "out_of_range");

        ops::LinkPatch oor_upd;
        ops::CollisionPatchOp upd_bad;
        upd_bad.kind = ops::CollisionPatchOp::Kind::kUpdate;
        upd_bad.index = 99;
        oor_upd.collisions.push_back(upd_bad);
        CHECK(ops::updateLink(ctx, "upper", oor_upd).error.code == "out_of_range");

        ops::LinkPatch bad_upd_name;
        ops::VisualPatchOp u_name;
        u_name.kind = ops::VisualPatchOp::Kind::kUpdate;
        u_name.index = 0;
        u_name.name = ops::OptionalPatch<std::string>::Set(std::string("\x02"));
        bad_upd_name.visuals.push_back(u_name);
        CHECK_FALSE(ops::updateLink(ctx, "upper", bad_upd_name).ok);

        ops::LinkPatch bad_upd_orig;
        ops::VisualPatchOp u_orig;
        u_orig.kind = ops::VisualPatchOp::Kind::kUpdate;
        u_orig.index = 0;
        u_orig.origin =
            ops::OptionalPatch<urdf::Origin>::Set(urdf::Origin({kInf, 0.0F, 0.0F}, Vector3Zero()));
        bad_upd_orig.visuals.push_back(u_orig);
        CHECK_FALSE(ops::updateLink(ctx, "upper", bad_upd_orig).ok);

        ops::LinkPatch bad_upd_mat;
        ops::VisualPatchOp u_mat;
        u_mat.kind = ops::VisualPatchOp::Kind::kUpdate;
        u_mat.index = 0;
        u_mat.material_name = ops::OptionalPatch<std::string>::Set("");
        bad_upd_mat.visuals.push_back(u_mat);
        CHECK_FALSE(ops::updateLink(ctx, "upper", bad_upd_mat).ok);

        ops::LinkPatch good_upd;
        ops::VisualPatchOp vu;
        vu.kind = ops::VisualPatchOp::Kind::kUpdate;
        vu.index = 0;
        vu.name = ops::OptionalPatch<std::string>::Set("upper_vis_renamed");
        vu.origin =
            ops::OptionalPatch<urdf::Origin>::Set(urdf::Origin({0.1F, 0.0F, 0.25F}, Vector3Zero()));
        vu.material_name = ops::OptionalPatch<std::string>::Set("red");
        good_upd.visuals.push_back(vu);

        ops::CollisionPatchOp cu;
        cu.kind = ops::CollisionPatchOp::Kind::kUpdate;
        cu.index = 0;
        cu.name = ops::OptionalPatch<std::string>::Clear();
        cu.origin = ops::OptionalPatch<urdf::Origin>::Clear();
        good_upd.collisions.push_back(cu);

        REQUIRE(ops::updateLink(ctx, "upper", good_upd).ok);
        auto upper = mustLink(*robot, "upper");
        CHECK(upper->link.visual[0].name == std::optional<std::string>("upper_vis_renamed"));
        CHECK(upper->link.visual[0].material_name == std::optional<std::string>("red"));
        CHECK(upper->link.visual[0].origin->xyz.x == doctest::Approx(0.1));
        CHECK_FALSE(upper->link.collision[0].name.has_value());
        CHECK_FALSE(upper->link.collision[0].origin.has_value());

        ops::LinkPatch rm_both;
        ops::VisualPatchOp vrm;
        vrm.kind = ops::VisualPatchOp::Kind::kRemove;
        vrm.index = 0;
        rm_both.visuals.push_back(vrm);
        ops::CollisionPatchOp crm;
        crm.kind = ops::CollisionPatchOp::Kind::kRemove;
        crm.index = 0;
        rm_both.collisions.push_back(crm);

        REQUIRE(ops::updateLink(ctx, "upper", rm_both).ok);
        CHECK(upper->link.visual.empty());
        CHECK(upper->link.collision.empty());

        REQUIRE(ops::undoSteps(ctx, 1).ok);
        CHECK(upper->link.visual.size() == 1);
        CHECK(upper->link.collision.size() == 1);
    }

    {
        auto upper = mustLink(*robot, "upper");
        const Matrix saved_w_t_l = upper->w_T_l;
        upper->w_T_l = MatrixTranslate(2.5e38F, 0.0F, 0.0F);

        ops::LinkPatch vis_ov;
        ops::VisualPatchOp vop;
        vop.kind = ops::VisualPatchOp::Kind::kAppend;
        vop.origin = ops::OptionalPatch<urdf::Origin>::Set(
            urdf::Origin({2.5e38F, 0.0F, 0.0F}, Vector3Zero()));
        vop.geometry = urdf::Geometry(urdf::Box(Vector3{1.0F, 1.0F, 1.0F}));
        vis_ov.visuals.push_back(vop);
        auto vr = ops::updateLink(ctx, "upper", vis_ov);
        CHECK_FALSE(vr.ok);
        CHECK(vr.error.field == "visuals");

        ops::LinkPatch col_ov;
        ops::CollisionPatchOp cop;
        cop.kind = ops::CollisionPatchOp::Kind::kAppend;
        cop.origin = ops::OptionalPatch<urdf::Origin>::Set(
            urdf::Origin({2.5e38F, 0.0F, 0.0F}, Vector3Zero()));
        cop.geometry = urdf::Geometry(urdf::Box(Vector3{1.0F, 1.0F, 1.0F}));
        col_ov.collisions.push_back(cop);
        auto cr = ops::updateLink(ctx, "upper", col_ov);
        CHECK_FALSE(cr.ok);
        CHECK(cr.error.field == "collisions");

        upper->w_T_l = saved_w_t_l;
    }
}

TEST_CASE(
    "robot_ops_api: updateJoint validates all fields and applies origin/dynamics/calibration") {
    auto robot = makeRichArmRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    auto missing = ops::updateJoint(ctx, "ghost_j", ops::JointPatch{});
    CHECK_FALSE(missing.ok);
    CHECK(missing.error.field == "joint");

    {
        ops::JointPatch p;
        p.limit = ops::OptionalPatch<urdf::Limit>::Clear();
        auto r = ops::updateJoint(ctx, "shoulder", p);
        CHECK_FALSE(r.ok);
        CHECK(r.error.field == "limit");
    }
    {
        ops::JointPatch p;
        p.origin =
            ops::OptionalPatch<urdf::Origin>::Set(urdf::Origin({kNan, 0.0F, 0.0F}, Vector3Zero()));
        auto r = ops::updateJoint(ctx, "shoulder", p);
        CHECK_FALSE(r.ok);
        CHECK(r.error.field == "origin");
    }
    {
        ops::JointPatch p;
        p.axis = ops::OptionalPatch<urdf::Axis>::Set(urdf::Axis(Vector3{0.0F, 0.0F, 0.0F}));
        auto r = ops::updateJoint(ctx, "shoulder", p);
        CHECK_FALSE(r.ok);
        CHECK(r.error.field == "axis");
    }
    {
        ops::JointPatch p;
        p.limit = ops::OptionalPatch<urdf::Limit>::Set(urdf::Limit(2.0F, 1.0F, 10.0F, 2.0F));
        auto r = ops::updateJoint(ctx, "shoulder", p);
        CHECK_FALSE(r.ok);
        CHECK(r.error.field == "limit");
    }
    {
        ops::JointPatch p;
        p.dynamics = ops::OptionalPatch<urdf::Dynamics>::Set(urdf::Dynamics(0.1F, kInf));
        auto r = ops::updateJoint(ctx, "shoulder", p);
        CHECK_FALSE(r.ok);
        CHECK(r.error.field == "dynamics");
    }
    {
        ops::JointPatch p;
        p.calibration = ops::OptionalPatch<urdf::Calibration>::Set(urdf::Calibration{kNan, 0.0F});
        auto r = ops::updateJoint(ctx, "shoulder", p);
        CHECK_FALSE(r.ok);
        CHECK(r.error.field == "calibration");
    }
    {
        ops::JointPatch p;
        p.safety_controller = ops::OptionalPatch<urdf::SafetyController>::Set(
            urdf::SafetyController{kInf, 1.0F, -1.0F, 1.0F});
        auto r = ops::updateJoint(ctx, "shoulder", p);
        CHECK_FALSE(r.ok);
        CHECK(r.error.field == "safety_controller");
    }

    {
        ops::JointPatch p;
        p.origin = ops::OptionalPatch<urdf::Origin>::Set(
            urdf::Origin({0.0F, 0.0F, 0.35F}, {0.0F, 0.0F, 0.0F}));
        p.dynamics = ops::OptionalPatch<urdf::Dynamics>::Set(urdf::Dynamics(0.4F, 0.1F));
        p.calibration = ops::OptionalPatch<urdf::Calibration>::Set(urdf::Calibration{0.2F, -0.2F});
        p.safety_controller = ops::OptionalPatch<urdf::SafetyController>::Set(
            urdf::SafetyController{2.0F, 3.0F, -1.2F, 1.2F});
        p.type = urdf::Joint::kContinuous;
        p.limit = ops::OptionalPatch<urdf::Limit>::Clear();

        auto r = ops::updateJoint(ctx, "shoulder", p);
        REQUIRE(r.ok);
        CHECK(r.changed);
        auto jn = mustJoint(*robot, "shoulder");
        CHECK(jn->joint.type == urdf::Joint::kContinuous);
        CHECK_FALSE(jn->joint.limit.has_value());
        REQUIRE(jn->joint.origin.has_value());
        CHECK(jn->joint.origin->xyz.z == doctest::Approx(0.35));
        REQUIRE(jn->joint.dynamics.has_value());
        CHECK(jn->joint.dynamics->damping == doctest::Approx(0.4));
        REQUIRE(jn->joint.calibration.has_value());
        CHECK(jn->joint.calibration->rising == doctest::Approx(0.2));
        REQUIRE(jn->joint.safety_controller.has_value());
        CHECK(jn->joint.safety_controller->k_velocity == doctest::Approx(2.0));

        REQUIRE(ops::undoSteps(ctx, 1).ok);
        CHECK(jn->joint.type == urdf::Joint::kRevolute);
        CHECK(jn->joint.limit.has_value());
        CHECK_FALSE(jn->joint.dynamics.has_value());
    }
}

TEST_CASE("robot_ops_api: computeLinkInertia validates arguments and computes weighted inertia") {
    ops::EditContext empty_ctx;
    auto no_rob = ops::computeLinkInertia(empty_ctx, "base", true, 0, 1.0F, false);
    CHECK_FALSE(no_rob.ok);
    CHECK(no_rob.error.code == "no_robot");

    auto robot = makeRichArmRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    auto bad_mass = ops::computeLinkInertia(ctx, "base", true, 0, 0.0F, false);
    CHECK_FALSE(bad_mass.ok);
    CHECK(bad_mass.error.field == "mass");

    auto empty_idx = ops::computeLinkInertia(ctx, "base", true, std::vector<size_t>{}, 1.0F, false);
    CHECK_FALSE(empty_idx.ok);
    CHECK(empty_idx.error.field == "indices");

    auto missing_link = ops::computeLinkInertia(ctx, "ghost", true, 0, 1.0F, false);
    CHECK_FALSE(missing_link.ok);
    CHECK(missing_link.error.field == "link");

    ops::LinkPatch add_vis;
    ops::VisualPatchOp vop;
    vop.kind = ops::VisualPatchOp::Kind::kAppend;
    vop.origin =
        ops::OptionalPatch<urdf::Origin>::Set(urdf::Origin({1.0F, 0.0F, 0.0F}, Vector3Zero()));
    vop.geometry = urdf::Geometry(urdf::Box(Vector3{0.2F, 0.2F, 0.2F}));
    add_vis.visuals.push_back(vop);
    REQUIRE(ops::updateLink(ctx, "base", add_vis).ok);

    auto bad_len = ops::computeLinkInertia(ctx, "base", true, {0, 1}, 2.0F, false, {1.0F});
    CHECK_FALSE(bad_len.ok);
    CHECK(bad_len.error.field == "mass_fractions");

    auto bad_entry = ops::computeLinkInertia(ctx, "base", true, {0, 1}, 2.0F, false, {1.2F, -0.2F});
    CHECK_FALSE(bad_entry.ok);
    CHECK(bad_entry.error.field == "mass_fractions[1]");

    auto bad_sum = ops::computeLinkInertia(ctx, "base", true, {0, 1}, 2.0F, false, {0.4F, 0.4F});
    CHECK_FALSE(bad_sum.ok);
    CHECK(bad_sum.error.field == "mass_fractions");

    auto weighted = ops::computeLinkInertia(ctx, "base", true, {0, 1}, 4.0F, true, {0.75F, 0.25F});
    REQUIRE(weighted.ok);
    CHECK(weighted.changed);
    CHECK(weighted.value->weighting == "mass_fractions");
    CHECK(weighted.value->inertial.center_of_mass.x == doctest::Approx(0.25));
    REQUIRE(mustLink(*robot, "base")->link.inertial.has_value());
    CHECK(mustLink(*robot, "base")->link.inertial->mass == doctest::Approx(4.0));
}

TEST_CASE("robot_ops_api: fitLinkCollision covers validation and in-place collision replacement") {
    ops::EditContext empty_ctx;
    auto no_rob =
        ops::fitLinkCollision(empty_ctx, "base", 0, urdf::FitCollisionShape::kBoundingBox, true);
    CHECK_FALSE(no_rob.ok);
    CHECK(no_rob.error.code == "no_robot");

    auto robot = makeRichArmRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    auto missing =
        ops::fitLinkCollision(ctx, "ghost", 0, urdf::FitCollisionShape::kBoundingBox, true);
    CHECK_FALSE(missing.ok);
    CHECK(missing.error.field == "link");

    auto bad_vis =
        ops::fitLinkCollision(ctx, "base", 5, urdf::FitCollisionShape::kBoundingBox, true);
    CHECK_FALSE(bad_vis.ok);
    CHECK(bad_vis.error.field == "visual_index");

    auto base = mustLink(*robot, "base");
    base->link.visual.push_back(urdf::Visual{});
    auto empty_geom = ops::fitLinkCollision(ctx, "base", base->link.visual.size() - 1,
                                            urdf::FitCollisionShape::kBoundingBox, false);
    CHECK_FALSE(empty_geom.ok);
    CHECK(empty_geom.error.code == "invalid_geometry");

    auto bad_rep = ops::fitLinkCollision(ctx, "base", 0, urdf::FitCollisionShape::kBoundingSphere,
                                         true, size_t{99});
    CHECK_FALSE(bad_rep.ok);
    CHECK(bad_rep.error.field == "replace_index");

    REQUIRE(base->link.collision.size() == 1);
    CHECK(base->link.collision[0].geometry.is<urdf::Box>());
    auto replaced = ops::fitLinkCollision(ctx, "base", 0, urdf::FitCollisionShape::kBoundingSphere,
                                          true, size_t{0});
    REQUIRE(replaced.ok);
    CHECK(replaced.changed);
    CHECK(replaced.value->applied);
    CHECK(replaced.value->collision_index == std::optional<size_t>(0));
    CHECK(base->link.collision.size() == 1);
    CHECK(base->link.collision[0].geometry.is<urdf::Sphere>());

    REQUIRE(ops::undoSteps(ctx, 1).ok);
    CHECK(base->link.collision[0].geometry.is<urdf::Box>());
}

TEST_CASE("robot_ops_api: material operations cover add, update, rename, delete, and warnings") {
    ops::EditContext empty_ctx;
    CHECK_FALSE(ops::updateMaterial(empty_ctx, "red", ops::OptionalPatch<Vector4>::Keep(),
                                    ops::OptionalPatch<std::string>::Keep())
                    .ok);
    CHECK_FALSE(ops::deleteMaterial(empty_ctx, "red").ok);

    TempDir urdf_dir("urdf_ops_mat");
    auto robot = makeRichArmRobot();
    robot->setUrdfDir(urdf_dir.path.string());
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    {
        urdf::Material bad_name;
        bad_name.name = "";
        auto r = ops::addMaterial(ctx, bad_name);
        CHECK_FALSE(r.ok);
        CHECK(r.error.field == "name");

        urdf::Material bad_rgba;
        bad_rgba.name = "bad_col";
        bad_rgba.rgba = Vector4{1.5F, 0.0F, 0.0F, 1.0F};
        auto r2 = ops::addMaterial(ctx, bad_rgba);
        CHECK_FALSE(r2.ok);
        CHECK(r2.error.field == "rgba");

        urdf::Material tex_mat;
        tex_mat.name = "textured";
        tex_mat.rgba = Vector4{1.0F, 1.0F, 1.0F, 1.0F};
        tex_mat.texture_file = "textures/albedo.png";
        auto r3 = ops::addMaterial(ctx, tex_mat);
        REQUIRE(r3.ok);
        CHECK(r3.changed);
        const auto& stored = robot->getMaterials().at("textured");
        REQUIRE(stored.resolved_texture_file.has_value());
        const std::filesystem::path expected_tex =
            (urdf_dir.path / "textures" / "albedo.png").lexically_normal();
        CHECK(std::filesystem::path(*stored.resolved_texture_file).lexically_normal() ==
              expected_tex);
    }

    {
        auto missing = ops::updateMaterial(ctx, "no_such_mat", ops::OptionalPatch<Vector4>::Keep(),
                                           ops::OptionalPatch<std::string>::Keep());
        CHECK_FALSE(missing.ok);
        CHECK(missing.error.code == "not_found");

        auto bad_c = ops::updateMaterial(
            ctx, "red", ops::OptionalPatch<Vector4>::Set(Vector4{-0.1F, 0.0F, 0.0F, 1.0F}),
            ops::OptionalPatch<std::string>::Keep());
        CHECK_FALSE(bad_c.ok);
        CHECK(bad_c.error.field == "rgba");

        auto noop = ops::updateMaterial(ctx, "red", ops::OptionalPatch<Vector4>::Keep(),
                                        ops::OptionalPatch<std::string>::Keep());
        CHECK(noop.ok);
        CHECK_FALSE(noop.changed);

        auto upd_rgba = ops::updateMaterial(
            ctx, "red", ops::OptionalPatch<Vector4>::Set(Vector4{0.1F, 0.9F, 0.2F, 1.0F}),
            ops::OptionalPatch<std::string>::Keep());
        REQUIRE(upd_rgba.ok);
        CHECK(upd_rgba.changed);
        CHECK(robot->getMaterials().at("red").rgba->y == doctest::Approx(0.9));

        // Changing both RGBA and texture exercises the CompoundCommand path.
        auto upd_both = ops::updateMaterial(
            ctx, "red", ops::OptionalPatch<Vector4>::Set(Vector4{0.2F, 0.3F, 0.4F, 1.0F}),
            ops::OptionalPatch<std::string>::Set("tex/paint.png"));
        REQUIRE(upd_both.ok);
        CHECK(upd_both.changed);
        CHECK(robot->getMaterials().at("red").texture_file ==
              std::optional<std::string>("tex/paint.png"));
        CHECK(robot->getMaterials().at("red").resolved_texture_file.has_value());

        auto clear_both = ops::updateMaterial(ctx, "red", ops::OptionalPatch<Vector4>::Clear(),
                                              ops::OptionalPatch<std::string>::Clear());
        REQUIRE(clear_both.ok);
        CHECK_FALSE(robot->getMaterials().at("red").rgba.has_value());
        CHECK_FALSE(robot->getMaterials().at("red").texture_file.has_value());

        REQUIRE(ops::undoSteps(ctx, 1).ok);
        CHECK(robot->getMaterials().at("red").rgba.has_value());
        CHECK(robot->getMaterials().at("red").texture_file.has_value());
    }

    {
        auto missing = ops::deleteMaterial(ctx, "does_not_exist");
        CHECK_FALSE(missing.ok);
        CHECK(missing.error.field == "name");

        auto unref = ops::deleteMaterial(ctx, "unused_mat");
        REQUIRE(unref.ok);
        CHECK(unref.changed);
        CHECK(unref.warnings.empty());

        auto ref_del = ops::deleteMaterial(ctx, "red");
        REQUIRE(ref_del.ok);
        CHECK(ref_del.changed);
        REQUIRE(ref_del.warnings.size() == 1);
        CHECK(ref_del.warnings[0].find("base") != std::string::npos);
        CHECK(robot->getMaterials().count("red") == 0);

        REQUIRE(ops::undoSteps(ctx, 1).ok);
        CHECK(robot->getMaterials().count("red") == 1);
    }

    {
        CHECK_FALSE(ops::renameMaterial(empty_ctx, "red", "crimson").ok);
        auto bad_new = ops::renameMaterial(ctx, "red", "");
        CHECK_FALSE(bad_new.ok);
        CHECK(bad_new.error.field == "new_name");
        CHECK_FALSE(ops::renameMaterial(ctx, "nonexistent_mat", "crimson").ok);

        auto renamed = ops::renameMaterial(ctx, "red", "crimson");
        REQUIRE(renamed.ok);
        CHECK(renamed.changed);
        CHECK(robot->getMaterials().count("crimson") == 1);
        CHECK(mustLink(*robot, "base")->link.visual[0].material_name ==
              std::optional<std::string>("crimson"));

        REQUIRE(ops::undoSteps(ctx, 1).ok);
        CHECK(robot->getMaterials().count("red") == 1);
    }
}

TEST_CASE("robot_ops_api: undoSteps and redoSteps handle null history and partial redo failure") {
    auto robot = makeRichArmRobot();
    ops::EditContext no_hist{robot, nullptr, Shader{}};
    CHECK_FALSE(ops::undoSteps(no_hist, 1).ok);
    CHECK_FALSE(ops::redoSteps(no_hist, 1).ok);

    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    REQUIRE(ops::renameRobot(ctx, "step1_bot").ok);
    int counter = 0;
    auto failing_cmd = std::make_shared<FailOnRedoCommand>(counter);
    REQUIRE(history.executeNow(failing_cmd).applied());
    CHECK(counter == 1);

    auto undone = ops::undoSteps(ctx, 2);
    REQUIRE(undone.ok);
    CHECK(*undone.value == 2);
    CHECK(robot->getName() == "arm_bot");
    CHECK(counter == 0);

    auto partial = ops::redoSteps(ctx, 2);
    REQUIRE(partial.ok);
    CHECK(partial.changed);
    CHECK(*partial.value == 1);
    CHECK(robot->getName() == "step1_bot");
    REQUIRE(partial.warnings.size() == 1);
    CHECK(partial.warnings[0].find("Stopped redo after 1 step(s)") != std::string::npos);

    auto failed = ops::redoSteps(ctx, 1);
    CHECK_FALSE(failed.ok);
    CHECK(failed.error.code == "redo_conflict");
}

TEST_CASE(
    "robot_ops_api: addCompoundToLink covers full label alphabet, alignments, and error paths") {
    ops::EditContext empty_ctx;
    ops::CompoundShapeSpec cap;
    cap.kind = ops::CompoundShapeSpec::Kind::kCapsule;
    cap.radius = 0.05F;
    cap.length = 0.2F;
    CHECK_FALSE(
        ops::addCompoundToLink(empty_ctx, "base", cap, "visual", std::nullopt, std::nullopt).ok);

    auto robot = makeRichArmRobot();
    CommandBuffer history;
    ops::EditContext ctx{robot, &history, Shader{}};

    CHECK(
        ops::addCompoundToLink(ctx, "base", cap, "mesh", std::nullopt, std::nullopt).error.field ==
        "target");
    CHECK(ops::addCompoundToLink(ctx, "base", cap, "collision", std::nullopt, std::string("red"))
              .error.field == "material");
    CHECK(ops::addCompoundToLink(ctx, "base", cap, "visual",
                                 urdf::Origin({kNan, 0.0F, 0.0F}, Vector3Zero()), std::nullopt)
              .error.field == "origin");
    CHECK(ops::addCompoundToLink(ctx, "missing", cap, "visual", std::nullopt, std::nullopt)
              .error.field == "link");

    {
        ops::CompoundShapeSpec bad_cap = cap;
        bad_cap.radius = 0.0F;
        CHECK(ops::addCompoundToLink(ctx, "base", bad_cap, "visual", std::nullopt, std::nullopt)
                  .error.field == "shape.radius");
        bad_cap.radius = 0.05F;
        bad_cap.length = -0.1F;
        CHECK(ops::addCompoundToLink(ctx, "base", bad_cap, "visual", std::nullopt, std::nullopt)
                  .error.field == "shape.length");

        ops::CompoundShapeSpec huge_cap = cap;
        huge_cap.length = 2.0e38F;
        auto ov_orig = ops::addCompoundToLink(ctx, "base", huge_cap, "visual",
                                              urdf::Origin({0.0F, 0.0F, 3.0e38F}, Vector3Zero()),
                                              std::nullopt);
        CHECK_FALSE(ov_orig.ok);
        CHECK(ov_orig.error.field == "origin");

        auto base = mustLink(*robot, "base");
        const Matrix saved = base->w_T_l;
        base->w_T_l = MatrixTranslate(0.0F, 0.0F, 3.0e38F);
        auto ov_upd =
            ops::addCompoundToLink(ctx, "base", huge_cap, "visual", std::nullopt, std::nullopt);
        CHECK_FALSE(ov_upd.ok);
        CHECK(ov_upd.error.field == "visuals");
        base->w_T_l = saved;
    }

    {
        ops::CompoundShapeSpec rbox;
        rbox.kind = ops::CompoundShapeSpec::Kind::kRoundedBox;
        rbox.size = Vector3{0.0F, 0.2F, 0.2F};
        rbox.radius = 0.02F;
        CHECK(ops::addCompoundToLink(ctx, "base", rbox, "visual", std::nullopt, std::nullopt)
                  .error.field == "shape.size");
    }

    {
        ops::CompoundShapeSpec lbl;
        lbl.kind = ops::CompoundShapeSpec::Kind::kLabel;

        lbl.text = "";
        CHECK(ops::addCompoundToLink(ctx, "base", lbl, "visual", std::nullopt, std::nullopt)
                  .error.field == "shape.text");

        lbl.text = std::string(ops::kMaxLabelChars + 1, 'A');
        CHECK(ops::addCompoundToLink(ctx, "base", lbl, "visual", std::nullopt, std::nullopt)
                  .error.field == "shape.text");

        lbl.text = "A";
        lbl.height = 0.0F;
        CHECK(ops::addCompoundToLink(ctx, "base", lbl, "visual", std::nullopt, std::nullopt)
                  .error.field == "shape.height");

        lbl.height = 0.05F;
        lbl.thickness = -0.001F;
        CHECK(ops::addCompoundToLink(ctx, "base", lbl, "visual", std::nullopt, std::nullopt)
                  .error.field == "shape.thickness");

        lbl.thickness = 0.002F;
        lbl.align = "justify";
        CHECK(ops::addCompoundToLink(ctx, "base", lbl, "visual", std::nullopt, std::nullopt)
                  .error.field == "shape.align");

        // total_w overflows FLT_MAX (2 chars, height = 3.0e38F).
        lbl.align = "center";
        lbl.text = "II";
        lbl.height = 3.0e38F;
        CHECK(ops::addCompoundToLink(ctx, "base", lbl, "visual", std::nullopt, std::nullopt)
                  .error.field == "shape.height");

        // total_w is finite (0.62 * 3.2e38F), but box_len = height + 0.14 * height overflows
        // FLT_MAX.
        lbl.text = "I";
        lbl.height = 3.2e38F;
        CHECK(ops::addCompoundToLink(ctx, "base", lbl, "visual", std::nullopt, std::nullopt)
                  .error.field == "shape.height");

        // Exceeds kMaxLabelPrimitives (512): 64 * 11 strokes for '8' = 704 > 512.
        lbl.height = 0.05F;
        lbl.text = std::string(64, '8');
        CHECK(ops::addCompoundToLink(ctx, "base", lbl, "visual", std::nullopt, std::nullopt)
                  .error.field == "shape.text");

        lbl.text = "OK";
        CHECK(ops::addCompoundToLink(ctx, "base", lbl, "collision", std::nullopt, std::nullopt)
                  .error.field == "target");
        lbl.text = "   ";
        CHECK(ops::addCompoundToLink(ctx, "base", lbl, "visual", std::nullopt, std::nullopt)
                  .error.field == "shape.text");
        lbl.text = "A@B";
        CHECK(ops::addCompoundToLink(ctx, "base", lbl, "visual", std::nullopt, std::nullopt)
                  .error.field == "shape.text");
        lbl.text = std::string("A") + std::string(1, '\x01');
        CHECK(ops::addCompoundToLink(ctx, "base", lbl, "visual", std::nullopt, std::nullopt)
                  .error.field == "shape.text");
    }

    {
        auto hand = mustLink(*robot, "hand");
        const size_t initial_vis = hand->link.visual.size();

        ops::CompoundShapeSpec letters;
        letters.kind = ops::CompoundShapeSpec::Kind::kLabel;
        letters.text = "ABCDEFGHIJKLMNOPQRSTUVWXYZ";
        letters.height = 0.04F;
        letters.thickness = 0.002F;
        letters.align = "left";
        auto res_letters = ops::addCompoundToLink(ctx, "hand", letters, "visual", std::nullopt,
                                                  std::string("red"), "az");
        REQUIRE(res_letters.ok);
        CHECK(res_letters.changed);
        CHECK(res_letters.value->primitive_count == 121);
        for (size_t idx : res_letters.value->visual_indices) {
            REQUIRE(hand->link.visual[idx].origin.has_value());
            CHECK(hand->link.visual[idx].origin->xyz.x >= -1e-5F);
        }

        ops::CompoundShapeSpec digits_punct;
        digits_punct.kind = ops::CompoundShapeSpec::Kind::kLabel;
        digits_punct.text = "0123456789 -_.:/+";
        digits_punct.height = 0.04F;
        digits_punct.thickness = 0.002F;
        digits_punct.align = "right";
        auto res_dp = ops::addCompoundToLink(ctx, "hand", digits_punct, "visual", std::nullopt,
                                             std::nullopt, "dp");
        REQUIRE(res_dp.ok);
        CHECK(res_dp.value->primitive_count == 70);
        for (size_t idx : res_dp.value->visual_indices) {
            REQUIRE(hand->link.visual[idx].origin.has_value());
            CHECK(hand->link.visual[idx].origin->xyz.x <= 1e-5F);
        }

        auto undone = ops::undoSteps(ctx, 2);
        REQUIRE(undone.ok);
        CHECK(*undone.value == 2);
        CHECK(hand->link.visual.size() == initial_vis);
    }
}
