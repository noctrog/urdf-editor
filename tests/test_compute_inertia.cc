#include <doctest/doctest.h>
#include <raylib.h>
#include <raymath.h>
#include <robot.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

TEST_CASE("computeInertia: box") {
    float mass = 2.0f;
    auto box = std::make_shared<urdf::Box>(Vector3{3.0f, 4.0f, 5.0f});

    urdf::Inertia inertia = urdf::computeInertia(mass, box);

    // Ixx = m/12 * (y^2 + z^2) = 2/12 * (16 + 25) = 2/12 * 41
    float k = mass / 12.0f;
    CHECK(inertia.ixx == doctest::Approx(k * (16.0f + 25.0f)));
    // Iyy = m/12 * (x^2 + z^2) = 2/12 * (9 + 25)
    CHECK(inertia.iyy == doctest::Approx(k * (9.0f + 25.0f)));
    // Izz = m/12 * (x^2 + y^2) = 2/12 * (9 + 16)
    CHECK(inertia.izz == doctest::Approx(k * (9.0f + 16.0f)));

    CHECK(inertia.ixy == doctest::Approx(0.0f));
    CHECK(inertia.ixz == doctest::Approx(0.0f));
    CHECK(inertia.iyz == doctest::Approx(0.0f));
}

TEST_CASE("computeInertia: unit cube mass 1") {
    float mass = 1.0f;
    auto box = std::make_shared<urdf::Box>(Vector3{1.0f, 1.0f, 1.0f});

    urdf::Inertia inertia = urdf::computeInertia(mass, box);

    // For a unit cube with mass 1: Ixx = Iyy = Izz = 1/12 * (1+1) = 1/6
    float expected = 1.0f / 6.0f;
    CHECK(inertia.ixx == doctest::Approx(expected));
    CHECK(inertia.iyy == doctest::Approx(expected));
    CHECK(inertia.izz == doctest::Approx(expected));
}

TEST_CASE("computeInertia: cylinder") {
    float mass = 3.0f;
    auto cyl = std::make_shared<urdf::Cylinder>();
    cyl->radius = 0.5f;
    cyl->length = 2.0f;

    urdf::Inertia inertia = urdf::computeInertia(mass, cyl);

    float r2 = 0.25f;
    float h2 = 4.0f;
    // Ixx = Iyy = m/12 * (3*r^2 + h^2)
    float ixx_expected = mass / 12.0f * (3.0f * r2 + h2);
    // Izz = m * r^2 / 2
    float izz_expected = mass * r2 / 2.0f;

    CHECK(inertia.ixx == doctest::Approx(ixx_expected));
    CHECK(inertia.iyy == doctest::Approx(ixx_expected));
    CHECK(inertia.izz == doctest::Approx(izz_expected));

    CHECK(inertia.ixy == doctest::Approx(0.0f));
    CHECK(inertia.ixz == doctest::Approx(0.0f));
    CHECK(inertia.iyz == doctest::Approx(0.0f));
}

TEST_CASE("computeInertia: sphere") {
    float mass = 5.0f;
    auto sphere = std::make_shared<urdf::Sphere>(2.0f);

    urdf::Inertia inertia = urdf::computeInertia(mass, sphere);

    // I = 2/5 * m * r^2 = 2/5 * 5 * 4 = 8
    float expected = 2.0f / 5.0f * mass * 4.0f;
    CHECK(inertia.ixx == doctest::Approx(expected));
    CHECK(inertia.iyy == doctest::Approx(expected));
    CHECK(inertia.izz == doctest::Approx(expected));

    CHECK(inertia.ixy == doctest::Approx(0.0f));
    CHECK(inertia.ixz == doctest::Approx(0.0f));
    CHECK(inertia.iyz == doctest::Approx(0.0f));
}

TEST_CASE("computeInertia: unit sphere mass 1") {
    float mass = 1.0f;
    auto sphere = std::make_shared<urdf::Sphere>(1.0f);

    urdf::Inertia inertia = urdf::computeInertia(mass, sphere);

    float expected = 0.4f;  // 2/5 * 1 * 1
    CHECK(inertia.ixx == doctest::Approx(expected));
    CHECK(inertia.iyy == doctest::Approx(expected));
    CHECK(inertia.izz == doctest::Approx(expected));
}

TEST_CASE("computeInertia: mesh returns zeros") {
    float mass = 10.0f;
    auto mesh = std::make_shared<urdf::Mesh>("robot.stl");

    urdf::Inertia inertia = urdf::computeInertia(mass, mesh);

    CHECK(inertia.ixx == doctest::Approx(0.0f));
    CHECK(inertia.iyy == doctest::Approx(0.0f));
    CHECK(inertia.izz == doctest::Approx(0.0f));
    CHECK(inertia.ixy == doctest::Approx(0.0f));
    CHECK(inertia.ixz == doctest::Approx(0.0f));
    CHECK(inertia.iyz == doctest::Approx(0.0f));
}

TEST_CASE("computeInertia: zero mass gives zero inertia") {
    auto box = std::make_shared<urdf::Box>(Vector3{1.0f, 2.0f, 3.0f});

    urdf::Inertia inertia = urdf::computeInertia(0.0f, box);

    CHECK(inertia.ixx == doctest::Approx(0.0f));
    CHECK(inertia.iyy == doctest::Approx(0.0f));
    CHECK(inertia.izz == doctest::Approx(0.0f));
}

TEST_CASE("computeInertia: box symmetry") {
    // A cube should have equal inertia on all axes
    float mass = 6.0f;
    float side = 2.0f;
    auto cube = std::make_shared<urdf::Box>(Vector3{side, side, side});

    urdf::Inertia inertia = urdf::computeInertia(mass, cube);

    CHECK(inertia.ixx == doctest::Approx(inertia.iyy));
    CHECK(inertia.iyy == doctest::Approx(inertia.izz));
}

TEST_CASE("computeInertia: cylinder Izz < Ixx for tall cylinder") {
    // For a tall thin cylinder, axial moment (Izz) should be less than transverse (Ixx)
    float mass = 1.0f;
    auto cyl = std::make_shared<urdf::Cylinder>();
    cyl->radius = 0.1f;
    cyl->length = 5.0f;

    urdf::Inertia inertia = urdf::computeInertia(mass, cyl);

    CHECK(inertia.izz < inertia.ixx);
    CHECK(inertia.ixx == doctest::Approx(inertia.iyy));
}

TEST_CASE("computeInertiaBox: recovers axis-aligned box dimensions") {
    const float mass = 2.5f;
    const Vector3 dims{0.4f, 0.8f, 1.2f};
    const urdf::Inertia inertia = urdf::computeInertia(mass, std::make_shared<urdf::Box>(dims));

    const urdf::PrincipalInertiaBox box = urdf::computeInertiaBox(mass, inertia);
    REQUIRE(box.valid);

    // Dimensions may be permuted across principal axes; compare sorted side lengths.
    std::array<float, 3> got = {box.dimensions.x, box.dimensions.y, box.dimensions.z};
    std::array<float, 3> expected = {dims.x, dims.y, dims.z};
    std::sort(got.begin(), got.end());
    std::sort(expected.begin(), expected.end());
    for (size_t i = 0; i < 3; ++i) {
        CHECK(got[i] == doctest::Approx(expected[i]).epsilon(1e-4));
    }
}

TEST_CASE("computeInertiaBox: recovers rotated box principal inertia tensor") {
    auto rotateDiagonal = [](const Matrix& rot, const float d[3], float out[3][3]) {
        const float r[3][3] = {
            {rot.m0, rot.m4, rot.m8},
            {rot.m1, rot.m5, rot.m9},
            {rot.m2, rot.m6, rot.m10},
        };
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                out[i][j] =
                    r[i][0] * d[0] * r[j][0] + r[i][1] * d[1] * r[j][1] + r[i][2] * d[2] * r[j][2];
            }
        }
    };

    const float mass = 4.0f;
    const Vector3 dims{0.3f, 0.7f, 1.5f};
    const urdf::Inertia diag = urdf::computeInertia(mass, std::make_shared<urdf::Box>(dims));

    // Rotate diagonal inertia tensor I' = R * I * R^T by a nontrivial Euler rotation.
    const Matrix rot = MatrixRotateXYZ({0.4f, -0.7f, 1.1f});
    const float d[3] = {diag.ixx, diag.iyy, diag.izz};
    float t[3][3] = {};
    rotateDiagonal(rot, d, t);
    const urdf::Inertia rotated(t[0][0], t[1][1], t[2][2], t[0][1], t[0][2], t[1][2]);

    const urdf::PrincipalInertiaBox box = urdf::computeInertiaBox(mass, rotated);
    REQUIRE(box.valid);

    std::array<float, 3> got = {box.dimensions.x, box.dimensions.y, box.dimensions.z};
    std::array<float, 3> expected = {dims.x, dims.y, dims.z};
    std::sort(got.begin(), got.end());
    std::sort(expected.begin(), expected.end());
    for (size_t i = 0; i < 3; ++i) {
        CHECK(got[i] == doctest::Approx(expected[i]).epsilon(1e-3));
    }

    // Verify box.rotation is a proper right-handed rotation matrix (det == +1) and
    // reconstructs the original rotated inertia tensor I' = R_box * I_local * R_box^T.
    CHECK(MatrixDeterminant(box.rotation) == doctest::Approx(1.0f).epsilon(1e-4));
    const urdf::Inertia local_box =
        urdf::computeInertia(mass, std::make_shared<urdf::Box>(box.dimensions));
    const float db[3] = {local_box.ixx, local_box.iyy, local_box.izz};
    float recon[3][3] = {};
    rotateDiagonal(box.rotation, db, recon);
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            CHECK(recon[i][j] == doctest::Approx(t[i][j]).epsilon(1e-3));
        }
    }
}

TEST_CASE("computeInertiaBox: scale-relative Jacobi handles small tensors accurately") {
    // Unphysical small tensor (eigenvalues 1.99e-12, 0.01e-12, 1.0e-12 violate triangle ineq).
    const urdf::Inertia bad_small(1e-12f, 1e-12f, 1e-12f, 9.9e-13f, 0.0f, 0.0f);
    CHECK_FALSE(urdf::computeInertiaBox(1e-6f, bad_small).valid);

    // Valid tiny rotated box (e.g. micro-sensor / gripper tip).
    const float mass = 1e-5f;
    const Vector3 dims{0.002f, 0.005f, 0.01f};
    const urdf::Inertia diag = urdf::computeInertia(mass, std::make_shared<urdf::Box>(dims));
    const Matrix rot = MatrixRotateXYZ({0.5f, 0.3f, -0.8f});
    const float r[3][3] = {
        {rot.m0, rot.m4, rot.m8},
        {rot.m1, rot.m5, rot.m9},
        {rot.m2, rot.m6, rot.m10},
    };
    const float d[3] = {diag.ixx, diag.iyy, diag.izz};
    float t[3][3] = {};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            t[i][j] =
                r[i][0] * d[0] * r[j][0] + r[i][1] * d[1] * r[j][1] + r[i][2] * d[2] * r[j][2];
        }
    }
    const urdf::Inertia small_rot(t[0][0], t[1][1], t[2][2], t[0][1], t[0][2], t[1][2]);
    const urdf::PrincipalInertiaBox box = urdf::computeInertiaBox(mass, small_rot);
    REQUIRE(box.valid);
    std::array<float, 3> got = {box.dimensions.x, box.dimensions.y, box.dimensions.z};
    std::array<float, 3> expected = {dims.x, dims.y, dims.z};
    std::sort(got.begin(), got.end());
    std::sort(expected.begin(), expected.end());
    for (size_t i = 0; i < 3; ++i) {
        CHECK(got[i] == doctest::Approx(expected[i]).epsilon(1e-3));
    }
}

TEST_CASE("computeInertiaBox: rejects invalid mass or unphysical inertia") {
    const urdf::Inertia valid(1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f);
    CHECK_FALSE(urdf::computeInertiaBox(0.0f, valid).valid);
    CHECK_FALSE(urdf::computeInertiaBox(-2.0f, valid).valid);

    // Violates triangle inequality: Ixx + Iyy < Izz (0.1 + 0.1 < 5.0)
    const urdf::Inertia bad_tri(0.1f, 0.1f, 5.0f, 0.0f, 0.0f, 0.0f);
    CHECK_FALSE(urdf::computeInertiaBox(1.0f, bad_tri).valid);

    // Negative eigenvalue
    const urdf::Inertia neg_eig(-1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f);
    CHECK_FALSE(urdf::computeInertiaBox(1.0f, neg_eig).valid);
}

TEST_CASE("Robot::computeCenterOfMass: aggregates link inertials in world space") {
    urdf::Link root_link("base");
    urdf::Inertial root_in;
    root_in.mass = 1.0f;
    root_in.origin = urdf::Origin({0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, 0.0f});
    root_link.inertial = root_in;

    auto root = std::make_shared<urdf::LinkNode>(root_link, nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);

    urdf::Link child_link("arm");
    urdf::Inertial child_in;
    child_in.mass = 3.0f;
    child_in.origin = urdf::Origin({0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f});
    child_link.inertial = child_in;

    urdf::Joint j("j1", "base", "arm", "prismatic");
    j.origin = urdf::Origin({2.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f});
    j.axis = urdf::Axis({1.0f, 0.0f, 0.0f});

    auto joint_node = std::make_shared<urdf::JointNode>(j, root, nullptr);
    auto child_node = std::make_shared<urdf::LinkNode>(child_link, joint_node);
    joint_node->child = child_node;
    root->children.push_back(joint_node);

    joint_node->q = 2.0f;  // child origin moves to x = 4.0
    robot->forwardKinematics();

    const urdf::Robot::CenterOfMass com = robot->computeCenterOfMass();
    CHECK(com.total_mass == doctest::Approx(4.0f));
    // Weighted average: (1*(0,0,1) + 3*(4,0,0)) / 4 = (3.0, 0.0, 0.25)
    CHECK(com.position.x == doctest::Approx(3.0f));
    CHECK(com.position.y == doctest::Approx(0.0f));
    CHECK(com.position.z == doctest::Approx(0.25f));
}

TEST_CASE("Robot::computeCenterOfMass: returns zero when no links have inertial") {
    auto root = std::make_shared<urdf::LinkNode>(urdf::Link("empty"), nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);
    robot->forwardKinematics();

    const urdf::Robot::CenterOfMass com = robot->computeCenterOfMass();
    CHECK(com.total_mass == doctest::Approx(0.0f));
    CHECK(com.position.x == doctest::Approx(0.0f));
    CHECK(com.position.y == doctest::Approx(0.0f));
    CHECK(com.position.z == doctest::Approx(0.0f));
}

TEST_CASE("Robot::computeCenterOfMass: rotates local CoM and ignores non-finite mass") {
    urdf::Link root_link("base");
    urdf::Inertial root_in;
    root_in.mass = 2.0f;
    root_in.origin = urdf::Origin({0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f});
    root_link.inertial = root_in;

    auto root = std::make_shared<urdf::LinkNode>(root_link, nullptr);
    auto robot = std::make_shared<urdf::Robot>(root);

    // Rotated child: 90 deg around Z rotates local CoM (1, 0, 0) to world (0, 1, 0).
    urdf::Link child_link("rot_child");
    urdf::Inertial child_in;
    child_in.mass = 2.0f;
    child_in.origin = urdf::Origin({1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f});
    child_link.inertial = child_in;
    urdf::Joint j1("j1", "base", "rot_child", "fixed");
    j1.origin = urdf::Origin({0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, PI * 0.5f});
    auto j1_node = std::make_shared<urdf::JointNode>(j1, root, nullptr);
    auto child_node = std::make_shared<urdf::LinkNode>(child_link, j1_node);
    j1_node->child = child_node;
    root->children.push_back(j1_node);

    // Non-finite mass link must be skipped rather than poisoning the average.
    urdf::Link inf_link("inf_child");
    urdf::Inertial inf_in;
    inf_in.mass = std::numeric_limits<float>::infinity();
    inf_link.inertial = inf_in;
    urdf::Joint j2("j2", "base", "inf_child", "fixed");
    auto j2_node = std::make_shared<urdf::JointNode>(j2, root, nullptr);
    auto inf_node = std::make_shared<urdf::LinkNode>(inf_link, j2_node);
    j2_node->child = inf_node;
    root->children.push_back(j2_node);

    robot->forwardKinematics();
    const urdf::Robot::CenterOfMass com = robot->computeCenterOfMass();
    CHECK(com.total_mass == doctest::Approx(4.0f));
    CHECK(com.position.x == doctest::Approx(0.0f).epsilon(1e-4));
    CHECK(com.position.y == doctest::Approx(0.5f).epsilon(1e-4));
    CHECK(com.position.z == doctest::Approx(0.0f).epsilon(1e-4));
}
