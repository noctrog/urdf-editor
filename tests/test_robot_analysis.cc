#include <command.h>
#include <doctest/doctest.h>
#include <raylib.h>
#include <raymath.h>
#include <robot.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>

namespace {

urdf::Link makeBoxLink(const std::string& name, Vector3 size, float mass = 1.0F,
                       std::optional<urdf::Origin> col_origin = std::nullopt) {
    urdf::Link link(name);
    urdf::Collision col;
    col.origin = col_origin;
    col.geometry = urdf::Geometry(urdf::Box(size));
    link.collision.push_back(col);

    urdf::Inertial in;
    in.mass = mass;
    link.inertial = in;
    return link;
}

urdf::Link makeSphereLink(const std::string& name, float radius) {
    urdf::Link link(name);
    urdf::Collision col;
    col.geometry = urdf::Geometry(urdf::Sphere(radius));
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
    vis.geometry = urdf::Geometry(urdf::Box(Vector3{4.0F, 1.0F, 2.0F}));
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
    cyl_col.geometry = urdf::Geometry(urdf::Cylinder(0.1F, 0.2F));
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
    mesh_col.geometry =
        urdf::Geometry(urdf::Mesh("l_finger.dae", dae_path, Vector3{1.0F, 1.0F, 1.0F}));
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

TEST_CASE(
    "detectSelfCollisionsDetailed: reports penetration depth, normal, contact point, and "
    "collision indices") {
    // 1. Sphere vs Sphere: r=0.5 at x=0 and x=0.8 -> depth=0.2, normal=(+1,0,0), contact=(0.4,0,0).
    {
        auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base"), nullptr);
        auto robot = std::make_shared<urdf::Robot>(root);

        urdf::Link la("link_a");
        urdf::Collision ca;
        ca.geometry = urdf::Geometry(urdf::Sphere(0.5F));
        la.collision.push_back(ca);
        auto ja = std::make_shared<urdf::JointNode>(urdf::Joint("ja", "base", "link_a", "fixed"),
                                                    root, nullptr);
        auto na = std::make_shared<urdf::LinkNode>(la, ja);
        ja->child = na;
        root->children.push_back(ja);

        urdf::Link lb("link_b");
        urdf::Collision cb;
        cb.geometry = urdf::Geometry(urdf::Sphere(0.5F));
        lb.collision.push_back(cb);
        urdf::Joint jb_def("jb", "base", "link_b", "fixed");
        jb_def.origin = urdf::Origin({0.8F, 0.0F, 0.0F}, {0.0F, 0.0F, 0.0F});
        auto jb = std::make_shared<urdf::JointNode>(jb_def, root, nullptr);
        auto nb = std::make_shared<urdf::LinkNode>(lb, jb);
        jb->child = nb;
        root->children.push_back(jb);

        robot->forwardKinematics();
        const auto rep = urdf::detectSelfCollisionsDetailed(*robot);
        REQUIRE(rep.pairs.size() == 1);
        const auto& p = rep.pairs[0];
        CHECK(p.link_a->link.name == "link_a");
        CHECK(p.link_b->link.name == "link_b");
        CHECK(p.collision_index_a == 0);
        CHECK(p.collision_index_b == 0);
        CHECK(p.penetration_depth == doctest::Approx(0.2F).epsilon(1e-3));
        CHECK(p.normal.x == doctest::Approx(1.0F).epsilon(1e-3));
        CHECK(p.normal.y == doctest::Approx(0.0F).epsilon(1e-3));
        CHECK(p.normal.z == doctest::Approx(0.0F).epsilon(1e-3));
        CHECK(p.contact_point.x == doctest::Approx(0.4F).epsilon(1e-3));
    }

    // 2. OBB vs Sphere (outside center and inside center) preserving A -> B normal orientation.
    {
        auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base"), nullptr);
        auto robot = std::make_shared<urdf::Robot>(root);

        auto ja = std::make_shared<urdf::JointNode>(urdf::Joint("ja", "base", "box_link", "fixed"),
                                                    root, nullptr);
        auto na = std::make_shared<urdf::LinkNode>(
            makeBoxLink("box_link", Vector3{2.0F, 2.0F, 2.0F}), ja);
        ja->child = na;
        root->children.push_back(ja);

        urdf::Link sph_link("sph_link");
        urdf::Collision cs;
        cs.geometry = urdf::Geometry(urdf::Sphere(0.3F));
        sph_link.collision.push_back(cs);
        urdf::Joint jb_def("jb", "base", "sph_link", "prismatic");
        jb_def.axis = urdf::Axis(Vector3{1.0F, 0.0F, 0.0F});
        jb_def.origin = urdf::Origin({1.2F, 0.0F, 0.0F}, {0.0F, 0.0F, 0.0F});
        auto jb = std::make_shared<urdf::JointNode>(jb_def, root, nullptr);
        auto nb = std::make_shared<urdf::LinkNode>(sph_link, jb);
        jb->child = nb;
        root->children.push_back(jb);

        // Outside: box ends at x=1.0, sphere center at x=1.2 with r=0.3 -> depth=0.1, normal=+X.
        robot->forwardKinematics();
        auto rep = urdf::detectSelfCollisionsDetailed(*robot);
        REQUIRE(rep.pairs.size() == 1);
        CHECK(rep.pairs[0].penetration_depth == doctest::Approx(0.1F).epsilon(1e-3));
        CHECK(rep.pairs[0].normal.x == doctest::Approx(1.0F).epsilon(1e-3));
        CHECK(rep.pairs[0].contact_point.x == doctest::Approx(0.95F).epsilon(1e-3));

        // Inside: move sphere center to x=0.7 -> nearest face x=1.0 (dist 0.3) -> depth=0.6, +X.
        jb->q = -0.5F;
        robot->forwardKinematics();
        rep = urdf::detectSelfCollisionsDetailed(*robot);
        REQUIRE(rep.pairs.size() == 1);
        CHECK(rep.pairs[0].penetration_depth == doctest::Approx(0.6F).epsilon(1e-3));
        CHECK(rep.pairs[0].normal.x == doctest::Approx(1.0F).epsilon(1e-3));
    }

    // 3. Multiple collision shapes per link: reports the deepest overlapping shape indices.
    {
        auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base"), nullptr);
        auto robot = std::make_shared<urdf::Robot>(root);

        urdf::Link la("link_a");
        urdf::Collision ca0;
        ca0.origin = urdf::Origin({0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, 0.0F});
        ca0.geometry = urdf::Geometry(urdf::Box(Vector3{1.0F, 1.0F, 1.0F}));
        urdf::Collision ca1;
        ca1.origin = urdf::Origin({0.0F, 2.0F, 0.0F}, {0.0F, 0.0F, 0.0F});
        ca1.geometry = urdf::Geometry(urdf::Box(Vector3{1.0F, 1.0F, 1.0F}));
        la.collision.push_back(ca0);
        la.collision.push_back(ca1);

        auto ja = std::make_shared<urdf::JointNode>(urdf::Joint("ja", "base", "link_a", "fixed"),
                                                    root, nullptr);
        auto na = std::make_shared<urdf::LinkNode>(la, ja);
        ja->child = na;
        root->children.push_back(ja);

        urdf::Link lb("link_b");
        urdf::Collision cb0;
        // Overlaps ca0 by 0.05 m in X (X in [0.45, 1.45] vs [-0.5, 0.5]).
        cb0.origin = urdf::Origin({0.95F, 0.0F, 0.0F}, {0.0F, 0.0F, 0.0F});
        cb0.geometry = urdf::Geometry(urdf::Box(Vector3{1.0F, 1.0F, 1.0F}));
        urdf::Collision cb1;
        // Overlaps ca1 by 0.25 m in Y (Y in [2.25, 3.25] vs [1.5, 2.5]).
        cb1.origin = urdf::Origin({0.0F, 2.75F, 0.0F}, {0.0F, 0.0F, 0.0F});
        cb1.geometry = urdf::Geometry(urdf::Box(Vector3{1.0F, 1.0F, 1.0F}));
        lb.collision.push_back(cb0);
        lb.collision.push_back(cb1);

        auto jb = std::make_shared<urdf::JointNode>(urdf::Joint("jb", "base", "link_b", "fixed"),
                                                    root, nullptr);
        auto nb = std::make_shared<urdf::LinkNode>(lb, jb);
        jb->child = nb;
        root->children.push_back(jb);

        robot->forwardKinematics();
        const auto rep = urdf::detectSelfCollisionsDetailed(*robot);
        REQUIRE(rep.pairs.size() == 1);
        const auto& p = rep.pairs[0];
        CHECK(p.collision_index_a == 1);
        CHECK(p.collision_index_b == 1);
        CHECK(p.penetration_depth == doctest::Approx(0.25F).epsilon(1e-3));
        CHECK(p.normal.x == doctest::Approx(0.0F).epsilon(1e-3));
        CHECK(p.normal.y == doctest::Approx(1.0F).epsilon(1e-3));
        CHECK(p.normal.z == doctest::Approx(0.0F).epsilon(1e-3));
        CHECK(p.contact_point.y == doctest::Approx(2.375F).epsilon(1e-3));
    }

    // 4. Rotated interior sphere far from origin: local-space classification prevents world-space
    // cancellation drift.
    {
        auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base"), nullptr);
        auto robot = std::make_shared<urdf::Robot>(root);

        urdf::Joint ja_def("ja", "base", "box_link", "fixed");
        ja_def.origin = urdf::Origin({100.0F, 100.0F, 100.0F}, {0.0F, 0.0F, PI * 0.25F});
        auto ja = std::make_shared<urdf::JointNode>(ja_def, root, nullptr);
        auto na = std::make_shared<urdf::LinkNode>(
            makeBoxLink("box_link", Vector3{2.0F, 2.0F, 2.0F}), ja);
        ja->child = na;
        root->children.push_back(ja);

        urdf::Link sph_link("sph_link");
        urdf::Collision cs;
        cs.geometry = urdf::Geometry(urdf::Sphere(0.2F));
        sph_link.collision.push_back(cs);
        urdf::Joint jb_def("jb", "base", "sph_link", "fixed");
        jb_def.origin = urdf::Origin({100.4F, 100.3F, 100.1F}, {0.0F, 0.0F, 0.0F});
        auto jb = std::make_shared<urdf::JointNode>(jb_def, root, nullptr);
        auto nb = std::make_shared<urdf::LinkNode>(sph_link, jb);
        jb->child = nb;
        root->children.push_back(jb);

        robot->forwardKinematics();
        const auto rep = urdf::detectSelfCollisionsDetailed(*robot);
        REQUIRE(rep.pairs.size() == 1);
        // Local x = (0.4 + 0.3)/sqrt(2) = 0.49497 -> face dist = 0.50503 -> depth = 0.70503.
        CHECK(rep.pairs[0].penetration_depth == doctest::Approx(0.70503F).epsilon(1e-3));
        CHECK(rep.pairs[0].normal.x == doctest::Approx(0.70711F).epsilon(1e-3));
        CHECK(rep.pairs[0].normal.y == doctest::Approx(0.70711F).epsilon(1e-3));
        CHECK(rep.pairs[0].normal.z == doctest::Approx(0.0F).epsilon(1e-3));
    }

    // 5. Tiny sphere completely inside a 2m box must not be missed by contact epsilon.
    {
        auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base"), nullptr);
        auto robot = std::make_shared<urdf::Robot>(root);

        auto ja = std::make_shared<urdf::JointNode>(urdf::Joint("ja", "base", "box_link", "fixed"),
                                                    root, nullptr);
        auto na = std::make_shared<urdf::LinkNode>(
            makeBoxLink("box_link", Vector3{2.0F, 2.0F, 2.0F}), ja);
        ja->child = na;
        root->children.push_back(ja);

        urdf::Link sph_link("tiny_sph");
        urdf::Collision cs;
        cs.geometry = urdf::Geometry(urdf::Sphere(0.00005F));
        sph_link.collision.push_back(cs);
        auto jb = std::make_shared<urdf::JointNode>(urdf::Joint("jb", "base", "tiny_sph", "fixed"),
                                                    root, nullptr);
        auto nb = std::make_shared<urdf::LinkNode>(sph_link, jb);
        jb->child = nb;
        root->children.push_back(jb);

        robot->forwardKinematics();
        const auto rep = urdf::detectSelfCollisionsDetailed(*robot);
        REQUIRE(rep.pairs.size() == 1);
        CHECK(rep.pairs[0].penetration_depth == doctest::Approx(1.00005F).epsilon(1e-3));
    }

    // 6. Nearly concentric spheres preserve exact separation direction down to sub-micron offset.
    {
        auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base"), nullptr);
        auto robot = std::make_shared<urdf::Robot>(root);

        urdf::Link la("s1");
        urdf::Collision ca;
        ca.geometry = urdf::Geometry(urdf::Sphere(0.5F));
        la.collision.push_back(ca);
        auto ja = std::make_shared<urdf::JointNode>(urdf::Joint("ja", "base", "s1", "fixed"), root,
                                                    nullptr);
        ja->child = std::make_shared<urdf::LinkNode>(la, ja);
        root->children.push_back(ja);

        urdf::Link lb("s2");
        urdf::Collision cb;
        cb.geometry = urdf::Geometry(urdf::Sphere(0.5F));
        lb.collision.push_back(cb);
        urdf::Joint jb_def("jb", "base", "s2", "fixed");
        jb_def.origin = urdf::Origin({-5e-7F, 0.0F, 0.0F}, {0.0F, 0.0F, 0.0F});
        auto jb = std::make_shared<urdf::JointNode>(jb_def, root, nullptr);
        jb->child = std::make_shared<urdf::LinkNode>(lb, jb);
        root->children.push_back(jb);

        robot->forwardKinematics();
        const auto rep = urdf::detectSelfCollisionsDetailed(*robot);
        REQUIRE(rep.pairs.size() == 1);
        CHECK(rep.pairs[0].normal.x == doctest::Approx(-1.0F).epsilon(1e-4));
    }

    // 7. Skewed crossing OBBs: face-clipped contact witness lands inside the real intersection near
    // (2, 0, 0), not between box centers.
    {
        auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base"), nullptr);
        auto robot = std::make_shared<urdf::Robot>(root);

        auto ja = std::make_shared<urdf::JointNode>(urdf::Joint("ja", "base", "bar_a", "fixed"),
                                                    root, nullptr);
        ja->child =
            std::make_shared<urdf::LinkNode>(makeBoxLink("bar_a", Vector3{6.0F, 0.2F, 0.2F}), ja);
        root->children.push_back(ja);

        urdf::Joint jb_def("jb", "base", "bar_b", "fixed");
        jb_def.origin = urdf::Origin({0.0F, -2.0F, 0.0F}, {0.0F, 0.0F, PI * 0.25F});
        auto jb = std::make_shared<urdf::JointNode>(jb_def, root, nullptr);
        jb->child =
            std::make_shared<urdf::LinkNode>(makeBoxLink("bar_b", Vector3{6.0F, 0.2F, 0.2F}), jb);
        root->children.push_back(jb);

        robot->forwardKinematics();
        const auto rep = urdf::detectSelfCollisionsDetailed(*robot);
        REQUIRE(rep.pairs.size() == 1);
        const Vector3 cp = rep.pairs[0].contact_point;
        CHECK(rep.pairs[0].penetration_depth == doctest::Approx(0.2F).epsilon(1e-3));
        CHECK(cp.x == doctest::Approx(2.0F).epsilon(0.05));
        CHECK(std::abs(cp.y) <= 0.1F + 1e-4F);
        CHECK(std::abs(cp.z) <= 0.1F + 1e-4F);
        // Verify contact point also lies inside bar_b (origin (0,-2,0), yaw pi/4, half
        // (3,0.1,0.1)).
        const float dx = cp.x;
        const float dy = cp.y + 2.0F;
        const float c = std::cos(-PI * 0.25F);
        const float s = std::sin(-PI * 0.25F);
        const float b_local_x = dx * c - dy * s;
        const float b_local_y = dx * s + dy * c;
        CHECK(std::abs(b_local_x) <= 3.0F + 1e-4F);
        CHECK(std::abs(b_local_y) <= 0.1F + 1e-4F);
    }

    // 8. Near-parallel SAT boxes: direct cross-product length avoids 5 mm depth error at small yaw.
    {
        auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base"), nullptr);
        auto robot = std::make_shared<urdf::Robot>(root);

        auto ja = std::make_shared<urdf::JointNode>(urdf::Joint("ja", "base", "b1", "fixed"), root,
                                                    nullptr);
        ja->child =
            std::make_shared<urdf::LinkNode>(makeBoxLink("b1", Vector3{2.0F, 2.0F, 1.0F}), ja);
        root->children.push_back(ja);

        urdf::Joint jb_def("jb", "base", "b2", "fixed");
        jb_def.origin = urdf::Origin({0.0F, 0.0F, 0.5F}, {0.0F, 0.0F, 0.001025F});
        auto jb = std::make_shared<urdf::JointNode>(jb_def, root, nullptr);
        jb->child =
            std::make_shared<urdf::LinkNode>(makeBoxLink("b2", Vector3{2.0F, 2.0F, 1.0F}), jb);
        root->children.push_back(jb);

        robot->forwardKinematics();
        const auto rep = urdf::detectSelfCollisionsDetailed(*robot);
        REQUIRE(rep.pairs.size() == 1);
        CHECK(rep.pairs[0].penetration_depth == doctest::Approx(0.5F).epsilon(1e-4));
        CHECK(rep.pairs[0].normal.z == doctest::Approx(1.0F).epsilon(1e-4));
    }

    // 9. Nearly-parallel slender 10m bars separated by 0.212 mm must NOT report a false collision
    // (double-precision cross-axis avoids dropping small-angle separating axes).
    {
        auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base"), nullptr);
        auto robot = std::make_shared<urdf::Robot>(root);

        auto ja = std::make_shared<urdf::JointNode>(urdf::Joint("ja", "base", "bar_a", "fixed"),
                                                    root, nullptr);
        ja->child = std::make_shared<urdf::LinkNode>(
            makeBoxLink("bar_a", Vector3{10.0F, 0.02F, 0.02F}), ja);
        root->children.push_back(ja);

        urdf::Joint jb_def("jb", "base", "bar_b", "fixed");
        jb_def.origin = urdf::Origin({0.0F, 0.02015F, 0.02015F}, {0.0F, 0.00006F, 0.00006F});
        auto jb = std::make_shared<urdf::JointNode>(jb_def, root, nullptr);
        jb->child = std::make_shared<urdf::LinkNode>(
            makeBoxLink("bar_b", Vector3{10.0F, 0.02F, 0.02F}), jb);
        root->children.push_back(jb);

        robot->forwardKinematics();
        CHECK(urdf::detectSelfCollisionsDetailed(*robot).pairs.empty());
    }

    // 10. Nearly-parallel overlapping slender 10m bars: edge-edge SAT witness must land near the
    // center crossing (0, 0.0099, 0.0099), not jump to the endpoint x = -5.
    {
        auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base"), nullptr);
        auto robot = std::make_shared<urdf::Robot>(root);

        auto ja = std::make_shared<urdf::JointNode>(urdf::Joint("ja", "base", "bar_a", "fixed"),
                                                    root, nullptr);
        ja->child = std::make_shared<urdf::LinkNode>(
            makeBoxLink("bar_a", Vector3{10.0F, 0.02F, 0.02F}), ja);
        root->children.push_back(ja);

        urdf::Joint jb_def("jb", "base", "bar_b", "fixed");
        jb_def.origin = urdf::Origin({0.0F, 0.0198F, 0.0198F}, {0.0F, 0.00008F, 0.00008F});
        auto jb = std::make_shared<urdf::JointNode>(jb_def, root, nullptr);
        jb->child = std::make_shared<urdf::LinkNode>(
            makeBoxLink("bar_b", Vector3{10.0F, 0.02F, 0.02F}), jb);
        root->children.push_back(jb);

        robot->forwardKinematics();
        const auto rep = urdf::detectSelfCollisionsDetailed(*robot);
        REQUIRE(rep.pairs.size() == 1);
        CHECK(rep.pairs[0].penetration_depth == doctest::Approx(0.0002828F).epsilon(1e-3));
        CHECK(rep.pairs[0].normal.y == doctest::Approx(0.7071F).epsilon(1e-2));
        CHECK(rep.pairs[0].normal.z == doctest::Approx(0.7071F).epsilon(1e-2));
        CHECK(rep.pairs[0].contact_point.x == doctest::Approx(0.0F).epsilon(0.05));
        CHECK(rep.pairs[0].contact_point.y == doctest::Approx(0.0099F).epsilon(0.002));
        CHECK(rep.pairs[0].contact_point.z == doctest::Approx(0.0099F).epsilon(0.002));
    }
}

TEST_CASE("computeGeometryWorldBounds: exact rotated sphere/cylinder bounds and mesh cache") {
    // 1. Rotating a 30mm-radius sphere by 45 degrees must not inflate its 60mm diameter to 84.85mm.
    {
        const urdf::Geometry sphere(urdf::Sphere(0.03F));
        const Matrix rot = MatrixRotateXYZ({0.785398F, 0.785398F, 0.785398F});
        const Matrix world = MatrixMultiply(rot, MatrixTranslate(1.0F, -2.0F, 0.5F));
        const urdf::LocalBounds b = urdf::computeGeometryWorldBounds(sphere, world);
        REQUIRE(b.valid);
        CHECK((b.max_pt.x - b.min_pt.x) == doctest::Approx(0.06F).epsilon(1e-4));
        CHECK((b.max_pt.y - b.min_pt.y) == doctest::Approx(0.06F).epsilon(1e-4));
        CHECK((b.max_pt.z - b.min_pt.z) == doctest::Approx(0.06F).epsilon(1e-4));
        CHECK(0.5F * (b.min_pt.x + b.max_pt.x) == doctest::Approx(1.0F).epsilon(1e-4));
        CHECK(0.5F * (b.min_pt.y + b.max_pt.y) == doctest::Approx(-2.0F).epsilon(1e-4));
        CHECK(0.5F * (b.min_pt.z + b.max_pt.z) == doctest::Approx(0.5F).epsilon(1e-4));
    }

    // 2. Spinning a cylinder around its local Z axis by 45 degrees preserves its 2r diameter;
    //    tilting 90 degrees about X swaps its Y and Z extents cleanly.
    {
        const urdf::Geometry cyl(urdf::Cylinder(0.05F, 0.40F));
        const urdf::LocalBounds spun =
            urdf::computeGeometryWorldBounds(cyl, MatrixRotateZ(0.785398F));
        REQUIRE(spun.valid);
        CHECK((spun.max_pt.x - spun.min_pt.x) == doctest::Approx(0.10F).epsilon(1e-4));
        CHECK((spun.max_pt.y - spun.min_pt.y) == doctest::Approx(0.10F).epsilon(1e-4));
        CHECK((spun.max_pt.z - spun.min_pt.z) == doctest::Approx(0.40F).epsilon(1e-4));

        const urdf::LocalBounds tilted =
            urdf::computeGeometryWorldBounds(cyl, MatrixRotateX(1.5707963F));
        REQUIRE(tilted.valid);
        CHECK((tilted.max_pt.x - tilted.min_pt.x) == doctest::Approx(0.10F).epsilon(1e-4));
        CHECK((tilted.max_pt.y - tilted.min_pt.y) == doctest::Approx(0.40F).epsilon(1e-4));
        CHECK((tilted.max_pt.z - tilted.min_pt.z) == doctest::Approx(0.10F).epsilon(1e-4));
    }

    // 3. Cached CPU mesh bounds use an owned temp dir, handle negative scale, recover from
    //    same-size/same-mtime corrupt loads, and invalidate on both size-only and mtime-only edits.
    {
        struct ScopedDir {
            std::filesystem::path path;
            bool owned = false;
            ScopedDir() {
                static std::atomic<uint64_t> counter{0};
                for (int attempt = 0; attempt < 32; ++attempt) {
                    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
                    const auto candidate = std::filesystem::temp_directory_path() /
                                           ("urdf_mesh_cache_" + std::to_string(stamp) + "_" +
                                            std::to_string(++counter));
                    std::error_code ec;
                    if (std::filesystem::create_directory(candidate, ec) && !ec) {
                        path = candidate;
                        owned = true;
                        break;
                    }
                }
            }
            ~ScopedDir() {
                if (owned && !path.empty()) {
                    std::error_code ec;
                    std::filesystem::remove_all(path, ec);
                }
            }
        } tmp_dir;
        REQUIRE(tmp_dir.owned);

        const std::filesystem::path tmp_obj = tmp_dir.path / "cache.obj";
        const std::string valid_v1 = "v 0 0 0\nv 1 0 0\nv 0 2 0\nv 0 0 3\nf 1 2 3\nf 1 2 4\n";
        const std::string corrupt_same_size(valid_v1.size(), 'x');
        {
            std::ofstream out(tmp_obj, std::ios::binary);
            out.write(corrupt_same_size.data(),
                      static_cast<std::streamsize>(corrupt_same_size.size()));
        }
        const auto pinned_mtime = std::filesystem::last_write_time(tmp_obj);
        const urdf::Geometry m_unit(urdf::Mesh("cache.obj", tmp_obj.string(), {1.0F, 1.0F, 1.0F}));
        CHECK_FALSE(urdf::computeGeometryLocalBounds(m_unit).valid);

        // Replace with valid OBJ of identical size and timestamp: must succeed (no negative cache).
        {
            std::ofstream out(tmp_obj, std::ios::binary);
            out.write(valid_v1.data(), static_cast<std::streamsize>(valid_v1.size()));
        }
        std::filesystem::last_write_time(tmp_obj, pinned_mtime);
        const urdf::Geometry m1(urdf::Mesh("cache.obj", tmp_obj.string(), {-1.0F, 2.0F, 1.0F}));
        const urdf::LocalBounds b1 = urdf::computeGeometryLocalBounds(m1);
        REQUIRE(b1.valid);
        CHECK(b1.min_pt.x == doctest::Approx(-1.0F));
        CHECK(b1.max_pt.x == doctest::Approx(0.0F));
        CHECK(b1.max_pt.y == doctest::Approx(4.0F));
        CHECK(b1.max_pt.z == doctest::Approx(3.0F));

        // Same-size rewrite with a shifted timestamp invalidates the cache.
        {
            std::ofstream out(tmp_obj, std::ios::binary);
            out << "v 0 0 0\nv 4 0 0\nv 0 5 0\nv 0 0 6\nf 1 2 3\nf 1 2 4\n";
        }
        const auto shifted_mtime = pinned_mtime + std::chrono::seconds(2);
        std::filesystem::last_write_time(tmp_obj, shifted_mtime);
        const urdf::LocalBounds b2 = urdf::computeGeometryLocalBounds(m_unit);
        REQUIRE(b2.valid);
        CHECK(b2.max_pt.x == doctest::Approx(4.0F));
        CHECK(b2.max_pt.y == doctest::Approx(5.0F));
        CHECK(b2.max_pt.z == doctest::Approx(6.0F));

        // Larger-size rewrite with preserved timestamp also invalidates the cache.
        {
            std::ofstream out(tmp_obj, std::ios::binary);
            out << "# larger\nv 0 0 0\nv 7 0 0\nv 0 8 0\nv 0 0 9\nf 1 2 3\nf 1 2 4\n";
        }
        std::filesystem::last_write_time(tmp_obj, shifted_mtime);
        const urdf::LocalBounds b3 = urdf::computeGeometryLocalBounds(m_unit);
        REQUIRE(b3.valid);
        CHECK(b3.max_pt.x == doctest::Approx(7.0F));
        CHECK(b3.max_pt.y == doctest::Approx(8.0F));
        CHECK(b3.max_pt.z == doctest::Approx(9.0F));
    }
}
