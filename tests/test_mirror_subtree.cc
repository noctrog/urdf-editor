#include <command.h>
#include <doctest/doctest.h>
#include <raylib.h>
#include <raymath.h>
#include <robot.h>
#include <robot_ops_api.h>

#include <algorithm>
#include <array>
#include <cmath>

namespace {

Vector3 mirrorVec(const Vector3& v, urdf::MirrorAxis axis) {
    return {axis == urdf::MirrorAxis::kX ? -v.x : v.x, axis == urdf::MirrorAxis::kY ? -v.y : v.y,
            axis == urdf::MirrorAxis::kZ ? -v.z : v.z};
}

}  // namespace

TEST_CASE("mirrorOrigin: satisfies T' = S * T * S and involution across X/Y/Z") {
    const urdf::Origin src({0.3F, 0.5F, -0.2F}, {0.35F, -0.55F, 0.9F});

    for (urdf::MirrorAxis axis :
         {urdf::MirrorAxis::kX, urdf::MirrorAxis::kY, urdf::MirrorAxis::kZ}) {
        const urdf::Origin m = urdf::mirrorOrigin(src, axis);
        const Vector3 expected_pos = mirrorVec(src.xyz, axis);
        CHECK(m.xyz.x == doctest::Approx(expected_pos.x).epsilon(1e-5));
        CHECK(m.xyz.y == doctest::Approx(expected_pos.y).epsilon(1e-5));
        CHECK(m.xyz.z == doctest::Approx(expected_pos.z).epsilon(1e-5));

        const Matrix t_src = src.toMatrix();
        const Matrix t_mir = m.toMatrix();
        // Verify det(R') == +1 (proper right-handed rotation).
        CHECK(MatrixDeterminant(t_mir) == doctest::Approx(1.0F).epsilon(1e-5));

        // Verify R' == S * R * S on an arbitrary test vector.
        const Vector3 probe{0.7F, -0.4F, 1.2F};
        const Vector3 lhs = Vector3Transform(mirrorVec(probe, axis), t_mir);
        const Vector3 rhs = mirrorVec(Vector3Transform(probe, t_src), axis);
        CHECK(lhs.x == doctest::Approx(rhs.x).epsilon(1e-4));
        CHECK(lhs.y == doctest::Approx(rhs.y).epsilon(1e-4));
        CHECK(lhs.z == doctest::Approx(rhs.z).epsilon(1e-4));

        // Mirroring twice recovers exact original Euler angles without gimbal-lock drift.
        const urdf::Origin mm = urdf::mirrorOrigin(m, axis);
        CHECK(mm.rpy.x == doctest::Approx(src.rpy.x));
        CHECK(mm.rpy.y == doctest::Approx(src.rpy.y));
        CHECK(mm.rpy.z == doctest::Approx(src.rpy.z));
    }

    // Verify exact Euler preservation at pitch = +pi/2 gimbal lock.
    const urdf::Origin gimbal({0.1F, 0.2F, 0.3F}, {0.4F, PI * 0.5F, -0.7F});
    const urdf::Origin gy = urdf::mirrorOrigin(gimbal, urdf::MirrorAxis::kY);
    CHECK(gy.rpy.x == doctest::Approx(-0.4F));
    CHECK(gy.rpy.y == doctest::Approx(PI * 0.5F));
    CHECK(gy.rpy.z == doctest::Approx(0.7F));
}

TEST_CASE("mirrorJointAxis: satisfies S * R(u, q) * S == R(u', q) for revolute joints") {
    const Vector3 axis_vec = Vector3Normalize({0.3F, 0.8F, -0.5F});
    const float q = 0.65F;
    const Vector3 probe{1.1F, -0.6F, 0.4F};

    for (urdf::MirrorAxis plane :
         {urdf::MirrorAxis::kX, urdf::MirrorAxis::kY, urdf::MirrorAxis::kZ}) {
        const Vector3 u_mir = urdf::mirrorJointAxis(axis_vec, urdf::Joint::kRevolute, plane);
        const Matrix r_src = MatrixRotate(axis_vec, q);
        const Matrix r_mir = MatrixRotate(u_mir, q);

        const Vector3 lhs = Vector3Transform(mirrorVec(probe, plane), r_mir);
        const Vector3 rhs = mirrorVec(Vector3Transform(probe, r_src), plane);
        CHECK(lhs.x == doctest::Approx(rhs.x).epsilon(1e-4));
        CHECK(lhs.y == doctest::Approx(rhs.y).epsilon(1e-4));
        CHECK(lhs.z == doctest::Approx(rhs.z).epsilon(1e-4));
    }

    // Standard Y-mirror sanity checks: pitch (+Y) stays +Y; roll (+X) and yaw (+Z) flip.
    const Vector3 pitch =
        urdf::mirrorJointAxis({0.0F, 1.0F, 0.0F}, urdf::Joint::kRevolute, urdf::MirrorAxis::kY);
    CHECK(pitch.y == doctest::Approx(1.0F));
    const Vector3 roll =
        urdf::mirrorJointAxis({1.0F, 0.0F, 0.0F}, urdf::Joint::kRevolute, urdf::MirrorAxis::kY);
    CHECK(roll.x == doctest::Approx(-1.0F));
    const Vector3 yaw =
        urdf::mirrorJointAxis({0.0F, 0.0F, 1.0F}, urdf::Joint::kRevolute, urdf::MirrorAxis::kY);
    CHECK(yaw.z == doctest::Approx(-1.0F));

    // Prismatic axis mirrors as polar vector S * u.
    const Vector3 slide =
        urdf::mirrorJointAxis({0.0F, 1.0F, 0.0F}, urdf::Joint::kPrismatic, urdf::MirrorAxis::kY);
    CHECK(slide.y == doctest::Approx(-1.0F));
}

TEST_CASE("mirrorInertia: preserves principal inertia box dimensions and flips off-diagonals") {
    const urdf::Inertia in(1.2F, 2.3F, 3.1F, 0.15F, -0.22F, 0.31F);
    const urdf::Inertia my = urdf::mirrorInertia(in, urdf::MirrorAxis::kY);
    CHECK(my.ixx == doctest::Approx(in.ixx));
    CHECK(my.iyy == doctest::Approx(in.iyy));
    CHECK(my.izz == doctest::Approx(in.izz));
    CHECK(my.ixy == doctest::Approx(-in.ixy));
    CHECK(my.ixz == doctest::Approx(in.ixz));
    CHECK(my.iyz == doctest::Approx(-in.iyz));

    const urdf::PrincipalInertiaBox b1 = urdf::computeInertiaBox(5.0F, in);
    const urdf::PrincipalInertiaBox b2 = urdf::computeInertiaBox(5.0F, my);
    REQUIRE(b1.valid);
    REQUIRE(b2.valid);
    std::array<float, 3> d1 = {b1.dimensions.x, b1.dimensions.y, b1.dimensions.z};
    std::array<float, 3> d2 = {b2.dimensions.x, b2.dimensions.y, b2.dimensions.z};
    std::sort(d1.begin(), d1.end());
    std::sort(d2.begin(), d2.end());
    for (size_t i = 0; i < 3; ++i) {
        CHECK(d1[i] == doctest::Approx(d2[i]).epsilon(1e-4));
    }
}

TEST_CASE("suggestMirrorNaming and applyMirrorName handle common ROS naming patterns safely") {
    CHECK(urdf::suggestMirrorNaming("left_hip_link", urdf::MirrorAxis::kY) ==
          std::make_pair(std::string("left"), std::string("right")));
    CHECK(urdf::suggestMirrorNaming("right_arm", urdf::MirrorAxis::kY) ==
          std::make_pair(std::string("right"), std::string("left")));
    CHECK(urdf::suggestMirrorNaming("l_wheel_link", urdf::MirrorAxis::kY) ==
          std::make_pair(std::string("l_"), std::string("r_")));
    CHECK(urdf::suggestMirrorNaming("foot_r", urdf::MirrorAxis::kY) ==
          std::make_pair(std::string("_r"), std::string("_l")));
    CHECK(urdf::suggestMirrorNaming("front_bumper", urdf::MirrorAxis::kX) ==
          std::make_pair(std::string("front"), std::string("back")));
    CHECK(urdf::suggestMirrorNaming("top_plate", urdf::MirrorAxis::kZ) ==
          std::make_pair(std::string("top"), std::string("bottom")));
    // Must not falsely match 'l_' inside 'wheel_link', 'right' in 'upright', or 'top' in 'stop'.
    CHECK(urdf::suggestMirrorNaming("wheel_link", urdf::MirrorAxis::kY) ==
          std::make_pair(std::string(""), std::string("")));
    CHECK(urdf::suggestMirrorNaming("upright_link", urdf::MirrorAxis::kY) ==
          std::make_pair(std::string(""), std::string("")));
    CHECK(urdf::suggestMirrorNaming("stop_link", urdf::MirrorAxis::kZ) ==
          std::make_pair(std::string(""), std::string("")));
    CHECK(urdf::suggestMirrorNaming("LeftArm", urdf::MirrorAxis::kY) ==
          std::make_pair(std::string("Left"), std::string("Right")));
    CHECK(urdf::suggestMirrorNaming("armLeft", urdf::MirrorAxis::kY) ==
          std::make_pair(std::string("Left"), std::string("Right")));

    // Short prefix/suffix markers respect token boundaries so 'l_wheel_link' -> 'r_wheel_link'.
    CHECK(urdf::applyMirrorName("l_wheel_link", "l_", "r_") == "r_wheel_link");
    CHECK(urdf::applyMirrorName("base_link", "_l", "_r") == "base_link");
    CHECK(urdf::applyMirrorName("wheel_l_joint", "_l", "_r") == "wheel_r_joint");
    CHECK(urdf::applyMirrorName("front_left_leg", "left", "right") == "front_right_leg");

    // Clearing the entire name falls back to deduplicating the original name (never returns "").
    const std::set<std::string> existing = {"left", "right_arm"};
    CHECK(urdf::uniqueMirrorName("left", "left", "", existing) == "left_mirrored");
    CHECK(urdf::uniqueMirrorName("left_arm", "left", "right", existing) == "right_arm_mirrored");
}

TEST_CASE("mirrorSubtree: mirrors multi-level kinematic chain, mimics, inertia, and mesh scale") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);

    // Build left leg: base_link -> left_hip_joint (revolute, omitted default axis +X) -> left_thigh
    // -> left_knee_joint (revolute, +Y pitch, mimics left_hip_joint) -> left_shin
    urdf::Link thigh("left_thigh");
    urdf::Inertial thigh_in;
    thigh_in.mass = 2.0F;
    thigh_in.origin = urdf::Origin({0.05F, 0.1F, -0.2F}, {0.1F, 0.2F, 0.3F});
    thigh_in.inertia = urdf::Inertia(0.1F, 0.2F, 0.3F, 0.01F, 0.02F, 0.03F);
    thigh.inertial = thigh_in;
    urdf::Visual thigh_vis;
    thigh_vis.name = "left_thigh_vis";
    thigh_vis.origin = urdf::Origin({0.0F, 0.05F, -0.15F}, {0.2F, 0.0F, 0.1F});
    thigh_vis.geometry = urdf::Geometry(urdf::Mesh("leg.stl", "", Vector3{1.0F, 1.0F, 1.0F}));
    thigh.visual.push_back(thigh_vis);

    urdf::Joint hip("left_hip_joint", "base_link", "left_thigh", "revolute");
    hip.origin = urdf::Origin({0.1F, 0.25F, -0.05F}, {0.2F, -0.1F, 0.3F});
    // Intentionally omit hip.axis so URDF default (1, 0, 0) must be materialized as (-1, 0, 0).
    hip.limit = urdf::Limit(-1.5F, 1.5F, 10.0F, 2.0F);

    auto hip_node = std::make_shared<urdf::JointNode>(hip, root, nullptr);
    auto thigh_node = std::make_shared<urdf::LinkNode>(thigh, hip_node);
    hip_node->child = thigh_node;
    root->children.push_back(hip_node);

    urdf::Link shin("left_shin");
    urdf::Joint knee("left_knee_joint", "left_thigh", "left_shin", "revolute");
    knee.origin = urdf::Origin({0.0F, 0.02F, -0.4F}, {0.0F, 0.25F, 0.0F});
    knee.axis = urdf::Axis({0.0F, 1.0F, 0.0F});
    knee.limit = urdf::Limit(-2.0F, 0.0F, 10.0F, 2.0F);
    knee.mimic = urdf::Mimic{"left_hip_joint", 0.5F, 0.0F};

    auto knee_node = std::make_shared<urdf::JointNode>(knee, thigh_node, nullptr);
    auto shin_node = std::make_shared<urdf::LinkNode>(shin, knee_node);
    knee_node->child = shin_node;
    thigh_node->children.push_back(knee_node);

    // Set a non-zero joint pose before mirroring.
    hip_node->q = 0.45F;

    urdf::MirrorOptions opts;
    opts.axis = urdf::MirrorAxis::kY;
    opts.find_str = "left";
    opts.replace_str = "right";
    opts.mirror_mesh_scale = true;

    urdf::JointNodePtr right_hip = urdf::mirrorSubtree(thigh_node, root, robot, opts);
    REQUIRE(right_hip != nullptr);
    root->children.push_back(right_hip);
    robot->forwardKinematics();

    // Verify names and intra-subtree mimic remapping.
    CHECK(right_hip->joint.name == "right_hip_joint");
    CHECK(right_hip->child->link.name == "right_thigh");
    REQUIRE(right_hip->child->children.size() == 1);
    auto right_knee = right_hip->child->children[0];
    CHECK(right_knee->joint.name == "right_knee_joint");
    CHECK(right_knee->child->link.name == "right_shin");
    REQUIRE(right_knee->joint.mimic.has_value());
    CHECK(right_knee->joint.mimic->joint == "right_hip_joint");

    // Omitted revolute default axis (1, 0, 0) mirrored across Y becomes (-1, 0, 0).
    REQUIRE(right_hip->joint.axis.has_value());
    CHECK(right_hip->joint.axis->xyz.x == doctest::Approx(-1.0F));
    CHECK(right_hip->joint.axis->xyz.y == doctest::Approx(0.0F));
    CHECK(right_hip->joint.axis->xyz.z == doctest::Approx(0.0F));

    // Visual name and mesh scale mirrored across Y.
    REQUIRE(right_hip->child->link.visual.size() == 1);
    REQUIRE(right_hip->child->link.visual[0].name.has_value());
    CHECK(*right_hip->child->link.visual[0].name == "right_thigh_vis");
    const auto* right_mesh = right_hip->child->link.visual[0].geometry.as<urdf::Mesh>();
    REQUIRE(right_mesh != nullptr);
    CHECK(right_mesh->scale.x == doctest::Approx(1.0F));
    CHECK(right_mesh->scale.y == doctest::Approx(-1.0F));
    CHECK(right_mesh->scale.z == doctest::Approx(1.0F));

    // Verify FK produces exact Y-mirrored world positions for every link at posed q = 0.45.
    const Vector3 left_thigh_pos = urdf::PosFromMatrix(thigh_node->w_T_l);
    const Vector3 right_thigh_pos = urdf::PosFromMatrix(right_hip->child->w_T_l);
    CHECK(right_thigh_pos.x == doctest::Approx(left_thigh_pos.x).epsilon(1e-4));
    CHECK(right_thigh_pos.y == doctest::Approx(-left_thigh_pos.y).epsilon(1e-4));
    CHECK(right_thigh_pos.z == doctest::Approx(left_thigh_pos.z).epsilon(1e-4));

    const Vector3 left_shin_pos = urdf::PosFromMatrix(shin_node->w_T_l);
    const Vector3 right_shin_pos = urdf::PosFromMatrix(right_knee->child->w_T_l);
    CHECK(right_shin_pos.x == doctest::Approx(left_shin_pos.x).epsilon(1e-4));
    CHECK(right_shin_pos.y == doctest::Approx(-left_shin_pos.y).epsilon(1e-4));
    CHECK(right_shin_pos.z == doctest::Approx(left_shin_pos.z).epsilon(1e-4));

    // Verify root link cannot be mirrored.
    CHECK(urdf::mirrorSubtree(root, root, robot, opts) == nullptr);
}

TEST_CASE("MirrorSubtreeCommand: execute, undo, redo, and mirror_mesh_scale=false") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);

    urdf::Link arm("left_arm");
    urdf::Visual vis;
    vis.geometry = urdf::Geometry(urdf::Mesh("arm.stl", "", Vector3{1.0F, 1.0F, 1.0F}));
    arm.visual.push_back(vis);

    urdf::Joint j("left_shoulder", "base_link", "left_arm", "fixed");
    j.origin = urdf::Origin({0.0F, 0.5F, 0.2F}, {0.0F, 0.0F, 0.0F});

    auto j_node = std::make_shared<urdf::JointNode>(j, root, nullptr);
    auto arm_node = std::make_shared<urdf::LinkNode>(arm, j_node);
    j_node->child = arm_node;
    root->children.push_back(j_node);

    urdf::MirrorOptions opts;
    opts.axis = urdf::MirrorAxis::kY;
    opts.find_str = "left";
    opts.replace_str = "right";
    opts.mirror_mesh_scale = false;

    CommandBuffer buf;
    Shader shader{};
    auto cmd = std::make_shared<MirrorSubtreeCommand>(arm_node, robot, shader, opts);
    buf.add(cmd);
    buf.execute();

    // Calling execute() while already attached must be a no-op (no duplicate attach).
    cmd->execute();
    REQUIRE(root->children.size() == 2);
    CHECK(root->children[1]->joint.name == "right_shoulder");
    CHECK(root->children[1]->child->link.name == "right_arm");
    const auto* mesh = root->children[1]->child->link.visual[0].geometry.as<urdf::Mesh>();
    REQUIRE(mesh != nullptr);
    CHECK(mesh->scale.y == doctest::Approx(1.0F));  // Unchanged when mirror_mesh_scale == false.

    buf.undo();
    CHECK(root->children.size() == 1);

    buf.redo();
    REQUIRE(root->children.size() == 2);
    CHECK(root->children[1]->child->link.name == "right_arm");
}

TEST_CASE("CloneSubtreeCommand: find/replace renaming, root origin override, and undo/redo") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);

    urdf::Link hip("fl_hip");
    urdf::Visual vis;
    vis.name = "fl_hip_vis";
    vis.geometry = urdf::Geometry(urdf::Box({0.1F, 0.1F, 0.1F}));
    hip.visual.push_back(vis);

    urdf::Joint hip_j("fl_hip_j", "base_link", "fl_hip", "revolute");
    hip_j.origin = urdf::Origin({0.25F, 0.12F, 0.0F}, {0.0F, 0.0F, 0.0F});
    hip_j.limit = urdf::Limit(-1.0F, 1.0F, 10.0F, 2.0F);
    auto hip_jn = std::make_shared<urdf::JointNode>(hip_j, root, nullptr);
    auto hip_ln = std::make_shared<urdf::LinkNode>(hip, hip_jn);
    hip_jn->child = hip_ln;
    root->children.push_back(hip_jn);

    urdf::Link calf("fl_calf");
    urdf::Joint knee_j("fl_knee_j", "fl_hip", "fl_calf", "revolute");
    knee_j.origin = urdf::Origin({0.0F, 0.0F, -0.2F}, {0.0F, 0.0F, 0.0F});
    knee_j.limit = urdf::Limit(-1.5F, 1.5F, 10.0F, 2.0F);
    knee_j.mimic = urdf::Mimic{"fl_hip_j", 0.5F, 0.0F};
    auto knee_jn = std::make_shared<urdf::JointNode>(knee_j, hip_ln, nullptr);
    auto calf_ln = std::make_shared<urdf::LinkNode>(calf, knee_jn);
    knee_jn->child = calf_ln;
    hip_ln->children.push_back(knee_jn);

    urdf::CloneOptions opts;
    opts.find_str = "fl_";
    opts.replace_str = "rl_";
    opts.root_origin = urdf::Origin({-0.25F, 0.12F, 0.0F}, {0.0F, 0.0F, 0.1F});

    CommandBuffer buf;
    Shader shader{};
    auto cmd = std::make_shared<CloneSubtreeCommand>(hip_ln, robot, shader, opts);
    buf.add(cmd);
    buf.execute();

    REQUIRE(root->children.size() == 2);
    const auto& cloned_hip_j = root->children[1];
    CHECK(cloned_hip_j->joint.name == "rl_hip_j");
    CHECK(cloned_hip_j->child->link.name == "rl_hip");
    REQUIRE(cloned_hip_j->child->link.visual.size() == 1);
    REQUIRE(cloned_hip_j->child->link.visual[0].name.has_value());
    CHECK(*cloned_hip_j->child->link.visual[0].name == "rl_hip_vis");
    REQUIRE(cloned_hip_j->joint.origin.has_value());
    CHECK(cloned_hip_j->joint.origin->xyz.x == doctest::Approx(-0.25F));
    CHECK(cloned_hip_j->joint.origin->rpy.z == doctest::Approx(0.1F));

    // Child joint keeps its relative origin and remaps internal mimic to rl_hip_j.
    REQUIRE(cloned_hip_j->child->children.size() == 1);
    const auto& cloned_knee_j = cloned_hip_j->child->children[0];
    CHECK(cloned_knee_j->joint.name == "rl_knee_j");
    CHECK(cloned_knee_j->child->link.name == "rl_calf");
    REQUIRE(cloned_knee_j->joint.origin.has_value());
    CHECK(cloned_knee_j->joint.origin->xyz.z == doctest::Approx(-0.2F));
    REQUIRE(cloned_knee_j->joint.mimic.has_value());
    CHECK(cloned_knee_j->joint.mimic->joint == "rl_hip_j");

    buf.undo();
    CHECK(root->children.size() == 1);
    buf.redo();
    REQUIRE(root->children.size() == 2);
    CHECK(root->children[1]->joint.name == "rl_hip_j");

    // Prospective overflow check: cloning under a [2e38, 0, 0] parent with root_origin [2e38, 0, 0]
    // must be rejected without mutating the robot or advancing history.
    {
        auto ov_root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
        auto ov_robot = std::make_shared<urdf::Robot>(ov_root);
        urdf::Joint jx("jx", "base_link", "lx", "fixed");
        jx.origin = urdf::Origin({2e38F, 0.0F, 0.0F}, {0.0F, 0.0F, 0.0F});
        auto jx_n = std::make_shared<urdf::JointNode>(jx, ov_root, nullptr);
        auto lx_n = std::make_shared<urdf::LinkNode>(urdf::Link("lx"), jx_n);
        jx_n->child = lx_n;
        ov_root->children.push_back(jx_n);

        urdf::Joint jy("jy", "lx", "ly", "fixed");
        auto jy_n = std::make_shared<urdf::JointNode>(jy, lx_n, nullptr);
        auto ly_n = std::make_shared<urdf::LinkNode>(urdf::Link("ly"), jy_n);
        jy_n->child = ly_n;
        lx_n->children.push_back(jy_n);
        ov_robot->forwardKinematics();

        CommandBuffer ov_hist;
        ops::EditContext ov_ctx{ov_robot, &ov_hist, Shader{}};
        urdf::CloneOptions bad_opts;
        bad_opts.root_origin = urdf::Origin({2e38F, 0.0F, 0.0F}, {0.0F, 0.0F, 0.0F});
        const auto res = ops::cloneSubtree(ov_ctx, "ly", bad_opts);
        CHECK_FALSE(res.ok);
        CHECK(res.error.code == "invalid_argument");
        CHECK(res.error.field == "origin");
        CHECK(lx_n->children.size() == 1);
        CHECK(ov_hist.revision() == 0);
    }

    // Redo overflow check: cloning succeeds at slide=0, undo removes it, moving slide to 2e38
    // causes redo to reject cleanly without reattaching a non-finite subtree.
    {
        auto redo_root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
        auto redo_robot = std::make_shared<urdf::Robot>(redo_root);
        urdf::Joint slide("slide", "base_link", "lx", "prismatic");
        slide.axis = urdf::Axis({1.0F, 0.0F, 0.0F});
        slide.limit = urdf::Limit(0.0F, 3e38F, 10.0F, 1.0F);
        auto slide_n = std::make_shared<urdf::JointNode>(slide, redo_root, nullptr);
        auto lx_n = std::make_shared<urdf::LinkNode>(urdf::Link("lx"), slide_n);
        slide_n->child = lx_n;
        redo_root->children.push_back(slide_n);

        urdf::Joint jy("jy", "lx", "ly", "fixed");
        auto jy_n = std::make_shared<urdf::JointNode>(jy, lx_n, nullptr);
        auto ly_n = std::make_shared<urdf::LinkNode>(urdf::Link("ly"), jy_n);
        jy_n->child = ly_n;
        lx_n->children.push_back(jy_n);
        redo_robot->forwardKinematics();

        CommandBuffer redo_hist;
        ops::EditContext redo_ctx{redo_robot, &redo_hist, Shader{}};
        urdf::CloneOptions redo_opts;
        redo_opts.root_origin = urdf::Origin({2e38F, 0.0F, 0.0F}, {0.0F, 0.0F, 0.0F});
        REQUIRE(ops::cloneSubtree(redo_ctx, "ly", redo_opts).ok);
        REQUIRE(lx_n->children.size() == 2);
        const uint64_t rev_after_clone = redo_hist.revision();

        REQUIRE(ops::undoSteps(redo_ctx, 1).ok);
        REQUIRE(lx_n->children.size() == 1);
        const uint64_t rev_after_undo = redo_hist.revision();
        CHECK(rev_after_undo > rev_after_clone);

        REQUIRE(ops::applyPose(*redo_robot, {{"slide", 2e38F}}, false, true).ok);
        const auto redo_res = ops::redoSteps(redo_ctx, 1);
        CHECK_FALSE(redo_res.ok);
        CHECK(lx_n->children.size() == 1);
        CHECK(redo_hist.revision() == rev_after_undo);
    }

    // Reactivated dangling mimic overflow check: cloning 'source' recreates 'a_copy' at q=2e38,
    // which reactivates ancestor mimic 'f' to 2e38 so ancestor + child overflows finite float.
    {
        auto m_root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
        auto m_robot = std::make_shared<urdf::Robot>(m_root);
        CommandBuffer m_hist;
        ops::EditContext m_ctx{m_robot, &m_hist, Shader{}};

        auto addPrismatic = [&](const std::string& parent, const std::string& jname,
                                const std::string& child,
                                std::optional<urdf::Mimic> mimic = std::nullopt) {
            ops::AddJointSpec s;
            s.parent_link = parent;
            s.joint_name = jname;
            s.child_link = child;
            s.type = urdf::Joint::kPrismatic;
            s.axis = urdf::Axis({1.0F, 0.0F, 0.0F});
            s.limit = urdf::Limit(0.0F, 3e38F, 10.0F, 1.0F);
            s.mimic = mimic;
            REQUIRE(ops::addJoint(m_ctx, s).ok);
        };
        addPrismatic("base_link", "a_copy", "tmp_link");
        addPrismatic("base_link", "f", "existing", urdf::Mimic{"a_copy", 1.0F, 0.0F});
        addPrismatic("existing", "a", "source");
        REQUIRE(ops::deleteJoint(m_ctx, "a_copy").ok);
        REQUIRE(ops::applyPose(*m_robot, {{"a", 2e38F}}, false, true).ok);

        const uint64_t rev_before = m_hist.revision();
        const auto clone_res = ops::cloneSubtree(m_ctx, "source");
        CHECK_FALSE(clone_res.ok);
        CHECK(clone_res.error.code == "invalid_argument");
        CHECK(m_hist.revision() == rev_before);
        CHECK_FALSE(ops::findJointStrict(*m_robot, "a_copy").ok);
    }

    // Fixed intermediate mimic joint (a -> fixed mid -> prismatic f): prospective validation
    // must follow non-articulated mimic intermediates identically to runtime FK on attach & redo.
    {
        auto f_root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);
        auto f_robot = std::make_shared<urdf::Robot>(f_root);
        CommandBuffer f_hist;
        ops::EditContext f_ctx{f_robot, &f_hist, Shader{}};

        auto addJ = [&](const std::string& parent, const std::string& jname,
                        const std::string& child, urdf::Joint::Type type,
                        std::optional<urdf::Mimic> mimic = std::nullopt) {
            ops::AddJointSpec s;
            s.parent_link = parent;
            s.joint_name = jname;
            s.child_link = child;
            s.type = type;
            if (type == urdf::Joint::kPrismatic) {
                s.axis = urdf::Axis({1.0F, 0.0F, 0.0F});
                s.limit = urdf::Limit(0.0F, 3e38F, 10.0F, 1.0F);
            }
            s.mimic = mimic;
            REQUIRE(ops::addJoint(f_ctx, s).ok);
        };
        addJ("base_link", "a", "la", urdf::Joint::kPrismatic);
        addJ("base_link", "mid", "lmid", urdf::Joint::kFixed, urdf::Mimic{"a", 1.0F, 0.0F});
        addJ("base_link", "f", "lf", urdf::Joint::kPrismatic, urdf::Mimic{"mid", 1.0F, 0.0F});
        addJ("lf", "child_j", "source", urdf::Joint::kFixed);

        urdf::CloneOptions ov_opts;
        ov_opts.root_origin = urdf::Origin({2e38F, 0.0F, 0.0F}, {0.0F, 0.0F, 0.0F});

        // Initial attach fails when a == 2e38 (so f == 2e38 via fixed mid).
        REQUIRE(ops::applyPose(*f_robot, {{"a", 2e38F}}, false, true).ok);
        CHECK_FALSE(ops::cloneSubtree(f_ctx, "source", ov_opts).ok);
        CHECK_FALSE(ops::findLinkStrict(*f_robot, "source_copy").ok);

        // Succeeds at a == 0, undo removes it, moving a -> 2e38 rejects redo cleanly.
        REQUIRE(ops::applyPose(*f_robot, {{"a", 0.0F}}, false, true).ok);
        REQUIRE(ops::cloneSubtree(f_ctx, "source", ov_opts).ok);
        REQUIRE(ops::undoSteps(f_ctx, 1).ok);
        REQUIRE(ops::applyPose(*f_robot, {{"a", 2e38F}}, false, true).ok);
        CHECK_FALSE(ops::redoSteps(f_ctx, 1).ok);
        CHECK_FALSE(ops::findLinkStrict(*f_robot, "source_copy").ok);
    }
}
