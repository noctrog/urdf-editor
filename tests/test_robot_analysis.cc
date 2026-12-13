#include <command.h>
#include <doctest/doctest.h>
#include <raylib.h>
#include <raymath.h>
#include <robot.h>

#include <filesystem>
#include <memory>

namespace {

urdf::Link makeBoxLink(const std::string& name, Vector3 size, float mass = 1.0F,
                       std::optional<urdf::Origin> col_origin = std::nullopt) {
    urdf::Link link(name);
    urdf::Collision col;
    col.origin = col_origin;
    col.geometry.type = std::make_shared<urdf::Box>(size);
    link.collision.push_back(col);

    urdf::Inertial in;
    in.mass = mass;
    link.inertial = in;
    return link;
}

urdf::Link makeSphereLink(const std::string& name, float radius) {
    urdf::Link link(name);
    urdf::Collision col;
    col.geometry.type = std::make_shared<urdf::Sphere>(radius);
    link.collision.push_back(col);
    return link;
}

}  // namespace

TEST_CASE("computeRobotStats: counts links, joints, active DOF, mass, and world bounds") {
    auto root = std::make_shared<urdf::LinkNode>(
        makeBoxLink("base", Vector3{2.0F, 1.0F, 1.0F}, 3.0F), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);

    // Articulated revolute joint (+1 DOF).
    urdf::Joint j1("j_rev", "base", "arm", "revolute");
    j1.origin = urdf::Origin({2.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 0.0F});
    auto j1_node = std::make_shared<urdf::JointNode>(j1, root, nullptr);
    auto arm = std::make_shared<urdf::LinkNode>(makeBoxLink("arm", Vector3{2.0F, 1.0F, 1.0F}, 2.0F),
                                                j1_node);
    j1_node->child = arm;
    root->children.push_back(j1_node);

    // Mimic revolute joint (0 additional independent DOF).
    urdf::Joint j2("j_mimic", "base", "finger", "revolute");
    j2.mimic = urdf::Mimic{"j_rev", 1.0F, 0.0F};
    auto j2_node = std::make_shared<urdf::JointNode>(j2, root, nullptr);
    auto finger = std::make_shared<urdf::LinkNode>(
        makeBoxLink("finger", Vector3{0.2F, 0.2F, 0.2F}, 0.5F), j2_node);
    j2_node->child = finger;
    root->children.push_back(j2_node);

    // Fixed joint (0 DOF).
    urdf::Joint j3("j_fixed", "arm", "tip", "fixed");
    auto j3_node = std::make_shared<urdf::JointNode>(j3, arm, nullptr);
    auto tip = std::make_shared<urdf::LinkNode>(urdf::Link("tip"), j3_node);
    j3_node->child = tip;
    arm->children.push_back(j3_node);

    const uint64_t rev_before = robot->poseRevision();
    robot->forwardKinematics();
    CHECK(robot->poseRevision() == rev_before + 1);

    const urdf::RobotStats stats = urdf::computeRobotStats(*robot);
    CHECK(stats.link_count == 4);
    CHECK(stats.joint_count == 3);
    CHECK(stats.dof_count == 1);
    CHECK(stats.total_mass == doctest::Approx(5.5F));
    REQUIRE(stats.has_bounds);
    // base covers x in [-1, 1], arm centered at x=2 covers [1, 3] -> total X span 4.0.
    CHECK(stats.bounds_size.x == doctest::Approx(4.0F));
    CHECK(stats.bounds_size.y == doctest::Approx(1.0F));
    CHECK(stats.bounds_size.z == doctest::Approx(1.0F));
}

TEST_CASE(
    "detectSelfCollisions: skips adjacent links and detects non-adjacent OBB/sphere overlap") {
    auto root =
        std::make_shared<urdf::LinkNode>(makeBoxLink("base", Vector3{1.0F, 1.0F, 1.0F}), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);

    // Child 1 overlaps base (adjacent -> must be skipped).
    urdf::Joint j1("j1", "base", "left_arm", "revolute");
    j1.axis = urdf::Axis(Vector3{0.0F, 0.0F, 1.0F});
    j1.origin = urdf::Origin({0.0F, 1.0F, 0.0F}, {0.0F, 0.0F, 0.0F});
    auto j1_node = std::make_shared<urdf::JointNode>(j1, root, nullptr);
    auto left_arm = std::make_shared<urdf::LinkNode>(
        makeBoxLink("left_arm", Vector3{1.0F, 1.0F, 1.0F}), j1_node);
    j1_node->child = left_arm;
    root->children.push_back(j1_node);

    // Child 2 is initially separated from left_arm (distance 2.0 along Y, touching? No, gap 1.0).
    urdf::Joint j2("j2", "base", "right_arm", "prismatic");
    j2.axis = urdf::Axis(Vector3{0.0F, 1.0F, 0.0F});
    j2.origin = urdf::Origin({0.0F, -1.0F, 0.0F}, {0.0F, 0.0F, 0.0F});
    auto j2_node = std::make_shared<urdf::JointNode>(j2, root, nullptr);
    auto right_arm = std::make_shared<urdf::LinkNode>(
        makeBoxLink("right_arm", Vector3{1.0F, 1.0F, 1.0F}), j2_node);
    j2_node->child = right_arm;
    root->children.push_back(j2_node);

    robot->forwardKinematics();
    CHECK(urdf::detectSelfCollisions(*robot).empty());

    // Move right_arm so faces merely touch (center at y=0.0 -> touches left_arm at y=0.5).
    j2_node->q = 1.0F;
    robot->forwardKinematics();
    CHECK(urdf::detectSelfCollisions(*robot).empty());

    // Move right_arm slightly further so it penetrates left_arm -> detected!
    j2_node->q = 1.2F;
    robot->forwardKinematics();
    auto hits = urdf::detectSelfCollisions(*robot);
    REQUIRE(hits.size() == 1);
    CHECK(((hits[0].link_a == left_arm && hits[0].link_b == right_arm) ||
           (hits[0].link_a == right_arm && hits[0].link_b == left_arm)));
}

TEST_CASE("detectSelfCollisions: handles rotated OBBs and spheres accurately") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);

    // Sphere of radius 0.5 at (0, 0, 0).
    urdf::Joint j1("j1", "base", "ball", "fixed");
    auto j1_node = std::make_shared<urdf::JointNode>(j1, root, nullptr);
    auto ball = std::make_shared<urdf::LinkNode>(makeSphereLink("ball", 0.5F), j1_node);
    j1_node->child = ball;
    root->children.push_back(j1_node);

    // 45-degree rotated box of size (1, 1, 1) at (1.3, 0, 0):
    // Half-diagonal along X is sqrt(2)/2 ~= 0.707; 0.707 + 0.5 = 1.207 < 1.3 -> separated!
    // (Whereas a naive axis-aligned box would still be 1.207; moving to (1.15, 0, 0) overlaps!)
    urdf::Joint j2("j2", "base", "diamond", "prismatic");
    j2.axis = urdf::Axis(Vector3{1.0F, 0.0F, 0.0F});
    j2.origin = urdf::Origin({1.3F, 0.0F, 0.0F}, {0.0F, 0.0F, PI * 0.25F});
    auto j2_node = std::make_shared<urdf::JointNode>(j2, root, nullptr);
    auto diamond = std::make_shared<urdf::LinkNode>(
        makeBoxLink("diamond", Vector3{1.0F, 1.0F, 1.0F}), j2_node);
    j2_node->child = diamond;
    root->children.push_back(j2_node);

    robot->forwardKinematics();
    CHECK(urdf::detectSelfCollisions(*robot).empty());

    j2_node->q = -0.2F;  // Center moves to x = 1.1 -> overlaps corner of rotated box.
    robot->forwardKinematics();
    CHECK(urdf::detectSelfCollisions(*robot).size() == 1);
}

TEST_CASE("detectSelfCollisions: edge-edge SAT separates rotated OBBs cleanly") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);

    // Two thin bars rotated +45 deg and -45 deg in XY, separated slightly in Z.
    urdf::Joint j1("j1", "base", "bar_a", "fixed");
    j1.origin = urdf::Origin({0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, PI * 0.25F});
    auto j1_node = std::make_shared<urdf::JointNode>(j1, root, nullptr);
    auto bar_a =
        std::make_shared<urdf::LinkNode>(makeBoxLink("bar_a", Vector3{2.0F, 0.2F, 0.2F}), j1_node);
    j1_node->child = bar_a;
    root->children.push_back(j1_node);

    // Tilted 45 deg around X & Z so edges cross closely without face separation when near.
    urdf::Joint j2("j2", "base", "bar_b", "prismatic");
    j2.axis = urdf::Axis(Vector3{0.0F, 0.0F, 1.0F});
    j2.origin = urdf::Origin({0.0F, 0.0F, 0.35F}, {PI * 0.25F, 0.0F, -PI * 0.25F});
    auto j2_node = std::make_shared<urdf::JointNode>(j2, root, nullptr);
    auto bar_b =
        std::make_shared<urdf::LinkNode>(makeBoxLink("bar_b", Vector3{2.0F, 0.2F, 0.2F}), j2_node);
    j2_node->child = bar_b;
    root->children.push_back(j2_node);

    robot->forwardKinematics();
    CHECK(urdf::detectSelfCollisions(*robot).empty());

    j2_node->q = -0.35F;  // Drop bar_b directly through bar_a.
    robot->forwardKinematics();
    CHECK(urdf::detectSelfCollisions(*robot).size() == 1);
}

TEST_CASE("computeRobotStats: handles rotated visuals and mesh-only links") {
    urdf::Link base("base");
    urdf::Visual vis;
    vis.origin = urdf::Origin({0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, PI * 0.5F});
    vis.geometry.type = std::make_shared<urdf::Box>(Vector3{4.0F, 1.0F, 2.0F});
    base.visual.push_back(vis);

    auto root = std::make_shared<urdf::LinkNode>(base, nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);
    robot->forwardKinematics();

    const urdf::RobotStats stats = urdf::computeRobotStats(*robot);
    REQUIRE(stats.has_bounds);
    // Box (4, 1, 2) rotated 90 deg around Z spans X=1, Y=4, Z=2.
    CHECK(stats.bounds_size.x == doctest::Approx(1.0F));
    CHECK(stats.bounds_size.y == doctest::Approx(4.0F));
    CHECK(stats.bounds_size.z == doctest::Approx(2.0F));
}

TEST_CASE("detectSelfCollisions: handles cylinder and bundled mesh collisions") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);

    // Cylinder link at origin (radius 0.1, length 0.2).
    urdf::Link cyl_link("cyl");
    urdf::Collision cyl_col;
    auto cyl_geom = std::make_shared<urdf::Cylinder>();
    cyl_geom->radius = 0.1F;
    cyl_geom->length = 0.2F;
    cyl_col.geometry.type = cyl_geom;
    cyl_link.collision.push_back(cyl_col);

    urdf::Joint j1("j_cyl", "base", "cyl", "fixed");
    auto j1_node = std::make_shared<urdf::JointNode>(j1, root, nullptr);
    auto cyl_node = std::make_shared<urdf::LinkNode>(cyl_link, j1_node);
    j1_node->child = cyl_node;
    root->children.push_back(j1_node);

    // Mesh link using bundled l_finger.dae on a prismatic joint.
    const std::string dae_path =
        (std::filesystem::path(URDF_EDITOR_SOURCE_DIR) / "resources" / "meshes" / "l_finger.dae")
            .string();
    urdf::Link mesh_link("finger");
    urdf::Collision mesh_col;
    mesh_col.geometry.type =
        std::make_shared<urdf::Mesh>("l_finger.dae", dae_path, Vector3{1.0F, 1.0F, 1.0F});
    mesh_link.collision.push_back(mesh_col);

    urdf::Joint j2("j_mesh", "base", "finger", "prismatic");
    j2.axis = urdf::Axis(Vector3{1.0F, 0.0F, 0.0F});
    j2.origin = urdf::Origin({2.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 0.0F});
    auto j2_node = std::make_shared<urdf::JointNode>(j2, root, nullptr);
    auto mesh_node = std::make_shared<urdf::LinkNode>(mesh_link, j2_node);
    j2_node->child = mesh_node;
    root->children.push_back(j2_node);

    robot->forwardKinematics();
    CHECK(urdf::detectSelfCollisions(*robot).empty());

    j2_node->q = -2.0F;  // Slide mesh onto the cylinder at origin.
    robot->forwardKinematics();
    CHECK(urdf::detectSelfCollisions(*robot).size() == 1);
}

TEST_CASE("CommandBuffer::revision increments on execute, undo, redo, and reset") {
    CommandBuffer buf;
    const uint64_t r0 = buf.revision();
    int val = 0;
    buf.add(std::make_shared<UpdatePropertyCommand<int>>(val, 0, 42));
    buf.execute();
    const uint64_t r1 = buf.revision();
    CHECK(r1 > r0);

    buf.undo();
    const uint64_t r2 = buf.revision();
    CHECK(r2 > r1);

    buf.redo();
    const uint64_t r3 = buf.revision();
    CHECK(r3 > r2);

    buf.reset();
    CHECK(buf.revision() > r3);
}
