#include <doctest/doctest.h>
#include <robot.h>

#include <cmath>

static bool matrixApproxEqual(const Matrix& a, const Matrix& b, float eps = 1e-5f) {
    const float* fa = &a.m0;
    const float* fb = &b.m0;
    for (int i = 0; i < 16; i++) {
        if (std::fabs(fa[i] - fb[i]) > eps) return false;
    }
    return true;
}

TEST_CASE("Identity origin produces identity matrix") {
    urdf::Origin o({0, 0, 0}, {0, 0, 0});
    Matrix m = o.toMatrix();
    CHECK(matrixApproxEqual(m, MatrixIdentity()));
}

TEST_CASE("Pure translation") {
    urdf::Origin o({1, 2, 3}, {0, 0, 0});
    Matrix m = o.toMatrix();

    CHECK(m.m12 == doctest::Approx(1.0f));
    CHECK(m.m13 == doctest::Approx(2.0f));
    CHECK(m.m14 == doctest::Approx(3.0f));

    // Rotation part should be identity
    CHECK(m.m0 == doctest::Approx(1.0f));
    CHECK(m.m5 == doctest::Approx(1.0f));
    CHECK(m.m10 == doctest::Approx(1.0f));
}

TEST_CASE("PosFromMatrix extracts position") {
    Matrix m = MatrixIdentity();
    m.m12 = 4.0f;
    m.m13 = 5.0f;
    m.m14 = 6.0f;

    Vector3 pos = urdf::PosFromMatrix(m);
    CHECK(pos.x == doctest::Approx(4.0f));
    CHECK(pos.y == doctest::Approx(5.0f));
    CHECK(pos.z == doctest::Approx(6.0f));
}

TEST_CASE("RPY round-trip through matrix") {
    Vector3 cases[] = {
        {0.1f, 0.2f, 0.3f}, {-0.5f, 0.3f, 0.7f}, {0.0f, 0.0f, 1.0f},
        {1.0f, 0.0f, 0.0f}, {0.0f, 0.5f, 0.0f},  {-0.3f, -0.2f, -0.1f},
    };

    for (const auto& rpy : cases) {
        CAPTURE(rpy.x);
        CAPTURE(rpy.y);
        CAPTURE(rpy.z);

        urdf::Origin o({0, 0, 0}, rpy);
        Matrix m = o.toMatrix();
        Vector3 recovered = urdf::MatrixToXYZ(m);

        CHECK(recovered.x == doctest::Approx(rpy.x).epsilon(1e-4));
        CHECK(recovered.y == doctest::Approx(rpy.y).epsilon(1e-4));
        CHECK(recovered.z == doctest::Approx(rpy.z).epsilon(1e-4));
    }
}

TEST_CASE("URDF RPY uses fixed-axis roll pitch yaw") {
    urdf::Origin o({0, 0, 0}, {PI / 2.0f, 0.0f, PI / 2.0f});
    Matrix m = o.toMatrix();

    Vector3 x_axis = Vector3Transform({1.0f, 0.0f, 0.0f}, m);
    Vector3 y_axis = Vector3Transform({0.0f, 1.0f, 0.0f}, m);
    Vector3 z_axis = Vector3Transform({0.0f, 0.0f, 1.0f}, m);

    CHECK(x_axis.x == doctest::Approx(0.0f).epsilon(1e-5));
    CHECK(x_axis.y == doctest::Approx(1.0f).epsilon(1e-5));
    CHECK(x_axis.z == doctest::Approx(0.0f).epsilon(1e-5));

    CHECK(y_axis.x == doctest::Approx(0.0f).epsilon(1e-5));
    CHECK(y_axis.y == doctest::Approx(0.0f).epsilon(1e-5));
    CHECK(y_axis.z == doctest::Approx(1.0f).epsilon(1e-5));

    CHECK(z_axis.x == doctest::Approx(1.0f).epsilon(1e-5));
    CHECK(z_axis.y == doctest::Approx(0.0f).epsilon(1e-5));
    CHECK(z_axis.z == doctest::Approx(0.0f).epsilon(1e-5));
}

TEST_CASE("Forward kinematics updates root visual transform") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    root->w_T_l = MatrixTranslate(1.0f, 2.0f, 3.0f);

    urdf::Visual visual;
    visual.origin = urdf::Origin(Vector3{0.25f, 0.5f, 0.75f}, Vector3{0.0f, 0.0f, 0.0f});
    root->link.visual.push_back(visual);
    root->visual_models.push_back(Model{});

    urdf::Robot::forwardKinematics(root);

    CHECK(root->visual_models[0].transform.m12 == doctest::Approx(1.25f));
    CHECK(root->visual_models[0].transform.m13 == doctest::Approx(2.5f));
    CHECK(root->visual_models[0].transform.m14 == doctest::Approx(3.75f));
}

TEST_CASE("Forward kinematics preserves root mesh scale") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    root->w_T_l = MatrixTranslate(1.0f, 2.0f, 3.0f);

    urdf::Visual visual;
    visual.origin = urdf::Origin(Vector3{0.25f, 0.5f, 0.75f}, Vector3{0.0f, 0.0f, PI / 2.0f});
    visual.geometry.type =
        std::make_shared<urdf::Mesh>("visual.stl", "", Vector3{2.0f, 3.0f, 4.0f});
    root->link.visual.push_back(visual);
    root->visual_models.push_back(Model{});

    urdf::Collision collision;
    collision.origin = urdf::Origin(Vector3{-0.25f, -0.5f, -0.75f}, Vector3{0.0f, PI / 2.0f, 0.0f});
    collision.geometry.type =
        std::make_shared<urdf::Mesh>("collision.stl", "", Vector3{5.0f, 6.0f, 7.0f});
    root->link.collision.push_back(collision);
    root->collision_models.push_back(Model{});

    // Repeated updates must rebuild the model transforms without accumulating scale.
    urdf::Robot::forwardKinematics(root);
    urdf::Robot::forwardKinematics(root);

    const Matrix& visual_transform = root->visual_models[0].transform;
    CHECK(Vector3Length({visual_transform.m0, visual_transform.m1, visual_transform.m2}) ==
          doctest::Approx(2.0f));
    CHECK(Vector3Length({visual_transform.m4, visual_transform.m5, visual_transform.m6}) ==
          doctest::Approx(3.0f));
    CHECK(Vector3Length({visual_transform.m8, visual_transform.m9, visual_transform.m10}) ==
          doctest::Approx(4.0f));
    CHECK(visual_transform.m12 == doctest::Approx(1.25f));
    CHECK(visual_transform.m13 == doctest::Approx(2.5f));
    CHECK(visual_transform.m14 == doctest::Approx(3.75f));

    const Matrix& collision_transform = root->collision_models[0].transform;
    CHECK(Vector3Length({collision_transform.m0, collision_transform.m1, collision_transform.m2}) ==
          doctest::Approx(5.0f));
    CHECK(Vector3Length({collision_transform.m4, collision_transform.m5, collision_transform.m6}) ==
          doctest::Approx(6.0f));
    CHECK(Vector3Length({collision_transform.m8, collision_transform.m9,
                         collision_transform.m10}) == doctest::Approx(7.0f));
    CHECK(collision_transform.m12 == doctest::Approx(0.75f));
    CHECK(collision_transform.m13 == doctest::Approx(1.5f));
    CHECK(collision_transform.m14 == doctest::Approx(2.25f));
}

TEST_CASE("Forward kinematics keeps Diablo wheel assemblies on correct sides") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("base_link"), nullptr);

    auto left_motor = std::make_shared<urdf::LinkNode>(urdf::Link("left_motor"), nullptr);
    auto left_j4 = std::make_shared<urdf::JointNode>(
        urdf::Joint("left_j4", "base_link", "left_motor", "continuous"), root, left_motor);
    left_j4->joint.origin =
        urdf::Origin(Vector3{0.0f, 0.18755f, 0.0f}, Vector3{1.5708f, 0.13433f, -3.1416f});
    left_motor->parent = left_j4;
    root->children.push_back(left_j4);

    auto left_leg1 = std::make_shared<urdf::LinkNode>(urdf::Link("left_leg1"), nullptr);
    auto left_j1 = std::make_shared<urdf::JointNode>(
        urdf::Joint("left_j1", "left_motor", "left_leg1", "continuous"), left_motor, left_leg1);
    left_j1->joint.origin = urdf::Origin(Vector3{0.0f, 0.0f, 0.0f}, Vector3{0.0f, 0.0f, -2.8729f});
    left_leg1->parent = left_j1;
    left_motor->children.push_back(left_j1);

    auto left_leg2 = std::make_shared<urdf::LinkNode>(urdf::Link("left_leg2"), nullptr);
    auto left_j2 = std::make_shared<urdf::JointNode>(
        urdf::Joint("left_j2", "left_leg1", "left_leg2", "continuous"), left_leg1, left_leg2);
    left_j2->joint.origin = urdf::Origin(Vector3{0.14f, 0.0f, 0.0f}, Vector3{0.0f, 0.0f, 2.8729f});
    left_leg2->parent = left_j2;
    left_leg1->children.push_back(left_j2);

    auto left_wheel = std::make_shared<urdf::LinkNode>(urdf::Link("left_wheel"), nullptr);
    auto left_j3 = std::make_shared<urdf::JointNode>(
        urdf::Joint("left_j3", "left_leg2", "left_wheel", "continuous"), left_leg2, left_wheel);
    left_j3->joint.origin =
        urdf::Origin(Vector3{0.14f, 0.0f, 0.0537f}, Vector3{0.0f, 0.0f, 0.13433f});
    left_wheel->parent = left_j3;
    left_leg2->children.push_back(left_j3);

    auto right_motor = std::make_shared<urdf::LinkNode>(urdf::Link("right_motor"), nullptr);
    auto right_j4 = std::make_shared<urdf::JointNode>(
        urdf::Joint("right_j4", "base_link", "right_motor", "continuous"), root, right_motor);
    right_j4->joint.origin =
        urdf::Origin(Vector3{0.0f, -0.18755f, 0.0f}, Vector3{1.5708f, 0.13433f, 3.1416f});
    right_motor->parent = right_j4;
    root->children.push_back(right_j4);

    auto right_leg1 = std::make_shared<urdf::LinkNode>(urdf::Link("right_leg1"), nullptr);
    auto right_j1 = std::make_shared<urdf::JointNode>(
        urdf::Joint("right_j1", "right_motor", "right_leg1", "continuous"), right_motor,
        right_leg1);
    right_j1->joint.origin = urdf::Origin(Vector3{0.0f, 0.0f, 0.0f}, Vector3{0.0f, 0.0f, -2.8729f});
    right_leg1->parent = right_j1;
    right_motor->children.push_back(right_j1);

    auto right_leg2 = std::make_shared<urdf::LinkNode>(urdf::Link("right_leg2"), nullptr);
    auto right_j2 = std::make_shared<urdf::JointNode>(
        urdf::Joint("right_j2", "right_leg1", "right_leg2", "continuous"), right_leg1, right_leg2);
    right_j2->joint.origin = urdf::Origin(Vector3{0.14f, 0.0f, 0.0f}, Vector3{0.0f, 0.0f, 2.8729f});
    right_leg2->parent = right_j2;
    right_leg1->children.push_back(right_j2);

    auto right_wheel = std::make_shared<urdf::LinkNode>(urdf::Link("right_wheel"), nullptr);
    auto right_j3 = std::make_shared<urdf::JointNode>(
        urdf::Joint("right_j3", "right_leg2", "right_wheel", "continuous"), right_leg2,
        right_wheel);
    right_j3->joint.origin =
        urdf::Origin(Vector3{0.14f, 0.0f, -0.0537f}, Vector3{0.0f, 0.0f, -3.0073f});
    right_wheel->parent = right_j3;
    right_leg2->children.push_back(right_j3);

    urdf::Robot::forwardKinematics(root);

    CHECK(left_wheel->w_T_l.m12 == doctest::Approx(0.0f).epsilon(1e-4));
    CHECK(left_wheel->w_T_l.m13 == doctest::Approx(0.2412f).epsilon(1e-4));
    CHECK(left_wheel->w_T_l.m14 == doctest::Approx(-0.0375f).epsilon(1e-4));

    CHECK(right_wheel->w_T_l.m12 == doctest::Approx(0.0f).epsilon(1e-4));
    CHECK(right_wheel->w_T_l.m13 == doctest::Approx(-0.2412f).epsilon(1e-4));
    CHECK(right_wheel->w_T_l.m14 == doctest::Approx(-0.0375f).epsilon(1e-4));
}

TEST_CASE("MatrixToXYZ handles gimbal lock at pitch +/-90 degrees") {
    Vector3 cases[] = {
        {0.0f, PI / 2.0f, 0.0f},  {0.4f, PI / 2.0f, 0.9f},   {-0.7f, PI / 2.0f, 0.2f},
        {0.0f, -PI / 2.0f, 0.0f}, {0.5f, -PI / 2.0f, -0.3f}, {-1.1f, -PI / 2.0f, 1.3f},
    };

    for (const auto& rpy : cases) {
        urdf::Origin orig({0, 0, 0}, rpy);
        Matrix m_orig = orig.toMatrix();
        Vector3 recovered = urdf::MatrixToXYZ(m_orig);

        CHECK(std::isfinite(recovered.x));
        CHECK(std::isfinite(recovered.y));
        CHECK(std::isfinite(recovered.z));
        CHECK(recovered.x == doctest::Approx(0.0f).epsilon(1e-5));

        Matrix m_rebuilt = urdf::Origin({0, 0, 0}, recovered).toMatrix();
        CHECK(matrixApproxEqual(m_orig, m_rebuilt, 1e-4f));
    }
}

TEST_CASE("Default Axis matches URDF spec (1, 0, 0)") {
    urdf::Axis ax;
    CHECK(ax.xyz.x == doctest::Approx(1.0f));
    CHECK(ax.xyz.y == doctest::Approx(0.0f));
    CHECK(ax.xyz.z == doctest::Approx(0.0f));
}

TEST_CASE("Forward kinematics uses URDF default (1, 0, 0) axis when omitted") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);

    // Prismatic joint with omitted axis should translate along +X.
    auto prism_child = std::make_shared<urdf::LinkNode>(urdf::Link("prism_child"), nullptr);
    auto prism_joint = std::make_shared<urdf::JointNode>(
        urdf::Joint("j_prism", "root", "prism_child", "prismatic"), root, prism_child);
    prism_child->parent = prism_joint;
    prism_joint->q = 2.5f;
    root->children.push_back(prism_joint);

    // Revolute joint with omitted axis should rotate around +X (mapping +Y to +Z at +90 deg).
    auto rev_child = std::make_shared<urdf::LinkNode>(urdf::Link("rev_child"), nullptr);
    auto rev_joint = std::make_shared<urdf::JointNode>(
        urdf::Joint("j_rev", "root", "rev_child", "revolute"), root, rev_child);
    rev_child->parent = rev_joint;
    rev_joint->q = PI / 2.0f;
    root->children.push_back(rev_joint);

    urdf::Robot::forwardKinematics(root);

    CHECK(prism_child->w_T_l.m12 == doctest::Approx(2.5f));
    CHECK(prism_child->w_T_l.m13 == doctest::Approx(0.0f));
    CHECK(prism_child->w_T_l.m14 == doctest::Approx(0.0f));

    Vector3 y_mapped = Vector3Transform({0.0f, 1.0f, 0.0f}, rev_child->w_T_l);
    CHECK(y_mapped.x == doctest::Approx(0.0f).epsilon(1e-5));
    CHECK(y_mapped.y == doctest::Approx(0.0f).epsilon(1e-5));
    CHECK(y_mapped.z == doctest::Approx(1.0f).epsilon(1e-5));
}

TEST_CASE("Forward kinematics guards zero-length axis against matrix collapse") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);
    auto child = std::make_shared<urdf::LinkNode>(urdf::Link("child"), nullptr);
    urdf::Joint j("j_zero", "root", "child", "revolute");
    j.axis = urdf::Axis(Vector3{0.0f, 0.0f, 0.0f});
    auto joint_node = std::make_shared<urdf::JointNode>(j, root, child);
    child->parent = joint_node;
    joint_node->q = PI / 2.0f;
    root->children.push_back(joint_node);

    urdf::Robot::forwardKinematics(root);

    CHECK(matrixApproxEqual(child->w_T_l, MatrixIdentity()));
}

TEST_CASE("Forward kinematics drives sibling, chained, and cyclic mimic joints safely") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);

    auto left = std::make_shared<urdf::LinkNode>(urdf::Link("left"), nullptr);
    urdf::Joint j_left("j_left", "root", "left", "prismatic");
    j_left.axis = urdf::Axis(Vector3{1.0f, 0.0f, 0.0f});
    auto jn_left = std::make_shared<urdf::JointNode>(j_left, root, left);
    left->parent = jn_left;
    jn_left->q = 0.5f;
    root->children.push_back(jn_left);

    // Sibling mimic: q_right = -2.0 * q_left + 0.25 = -0.75
    auto right = std::make_shared<urdf::LinkNode>(urdf::Link("right"), nullptr);
    urdf::Joint j_right("j_right", "root", "right", "prismatic");
    j_right.axis = urdf::Axis(Vector3{0.0f, 1.0f, 0.0f});
    j_right.mimic = urdf::Mimic{"j_left", -2.0f, 0.25f};
    auto jn_right = std::make_shared<urdf::JointNode>(j_right, root, right);
    right->parent = jn_right;
    root->children.push_back(jn_right);

    // Chained mimic: q_tip = 0.5 * q_right + 1.0 = 0.625
    auto tip = std::make_shared<urdf::LinkNode>(urdf::Link("tip"), nullptr);
    urdf::Joint j_tip("j_tip", "right", "tip", "prismatic");
    j_tip.axis = urdf::Axis(Vector3{0.0f, 0.0f, 1.0f});
    j_tip.mimic = urdf::Mimic{"j_right", 0.5f, 1.0f};
    auto jn_tip = std::make_shared<urdf::JointNode>(j_tip, right, tip);
    tip->parent = jn_tip;
    right->children.push_back(jn_tip);

    urdf::Robot::forwardKinematics(root);

    CHECK(left->w_T_l.m12 == doctest::Approx(0.5f));
    CHECK(jn_right->q == doctest::Approx(-0.75f));
    CHECK(right->w_T_l.m13 == doctest::Approx(-0.75f));
    CHECK(jn_tip->q == doctest::Approx(0.625f));
    CHECK(tip->w_T_l.m13 == doctest::Approx(-0.75f));
    CHECK(tip->w_T_l.m14 == doctest::Approx(0.625f));

    // Cyclic mimic must not recurse infinitely.
    jn_left->joint.mimic = urdf::Mimic{"j_right", 1.0f, 0.0f};
    urdf::Robot::forwardKinematics(root);
    CHECK(std::isfinite(left->w_T_l.m12));
    CHECK(std::isfinite(right->w_T_l.m13));
}

TEST_CASE("Robot::getLink respects include_collisions flag") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("root"), nullptr);

    // Build two CPU-only triangle meshes: collision in front (z = 1), visual behind (z = -1).
    float col_verts[9] = {-1.0f, -1.0f, 1.0f, 1.0f, -1.0f, 1.0f, 0.0f, 1.0f, 1.0f};
    Mesh col_mesh{};
    col_mesh.vertexCount = 3;
    col_mesh.triangleCount = 1;
    col_mesh.vertices = col_verts;

    Model col_model{};
    col_model.transform = MatrixIdentity();
    col_model.meshCount = 1;
    col_model.meshes = &col_mesh;
    root->collision_models.push_back(col_model);

    float vis_verts[9] = {-1.0f, -1.0f, -1.0f, 1.0f, -1.0f, -1.0f, 0.0f, 1.0f, -1.0f};
    Mesh vis_mesh{};
    vis_mesh.vertexCount = 3;
    vis_mesh.triangleCount = 1;
    vis_mesh.vertices = vis_verts;

    Model vis_model{};
    vis_model.transform = MatrixIdentity();
    vis_model.meshCount = 1;
    vis_model.meshes = &vis_mesh;
    root->visual_models.push_back(vis_model);

    auto robot = std::make_shared<urdf::Robot>(root);

    Ray ray{{0.0f, 0.0f, 5.0f}, {0.0f, 0.0f, -1.0f}};

    // With collisions enabled, the closer collision triangle wins.
    auto hit_with_col = robot->getLink(ray, true);
    REQUIRE(hit_with_col.has_value());
    CHECK(hit_with_col->type == urdf::HitResult::kCollision);
    CHECK(hit_with_col->index == 0);

    // With collisions disabled, collision geometry is ignored and the visual behind it is hit.
    auto hit_without_col = robot->getLink(ray, false);
    REQUIRE(hit_without_col.has_value());
    CHECK(hit_without_col->type == urdf::HitResult::kVisual);
    CHECK(hit_without_col->index == 0);

    // Clear stack-backed mock models before Robot::~Robot() calls UnloadModel.
    root->collision_models.clear();
    root->visual_models.clear();
}
