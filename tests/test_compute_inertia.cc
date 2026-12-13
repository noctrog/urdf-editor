#include <doctest/doctest.h>
#include <raylib.h>
#include <raymath.h>
#include <robot.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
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

namespace {

// Builds a closed, outward-wound unit cube mesh covering [min_x, max_x] x [min_y, max_y] x
// [min_z, max_z] backed by caller-owned vectors (no GL calls).
struct SyntheticBoxMesh {
    std::vector<float> verts;
    std::vector<unsigned short> indices;
    ::Mesh mesh{};

    SyntheticBoxMesh(Vector3 lo, Vector3 hi, bool flip_winding = false) {
        verts = {
            lo.x, lo.y, lo.z,  // 0
            hi.x, lo.y, lo.z,  // 1
            hi.x, hi.y, lo.z,  // 2
            lo.x, hi.y, lo.z,  // 3
            lo.x, lo.y, hi.z,  // 4
            hi.x, lo.y, hi.z,  // 5
            hi.x, hi.y, hi.z,  // 6
            lo.x, hi.y, hi.z,  // 7
        };
        indices = {
            0, 2, 1, 0, 3, 2,  // -Z
            4, 5, 6, 4, 6, 7,  // +Z
            0, 1, 5, 0, 5, 4,  // -Y
            2, 3, 7, 2, 7, 6,  // +Y
            0, 4, 7, 0, 7, 3,  // -X
            1, 2, 6, 1, 6, 5,  // +X
        };
        if (flip_winding) {
            for (size_t i = 0; i < indices.size(); i += 3) {
                std::swap(indices[i + 1], indices[i + 2]);
            }
        }
        mesh.vertexCount = 8;
        mesh.triangleCount = 12;
        mesh.vertices = verts.data();
        mesh.indices = indices.data();
    }
};

}  // namespace

TEST_CASE("computeMeshInertia: exact volume, CoM, and inertia for offset/scaled/mirrored cube") {
    // Box [1, 3] x [0, 1] x [-2, 2] -> size (2, 1, 4), center (2, 0.5, 0), volume 8.
    SyntheticBoxMesh cube({1.0F, 0.0F, -2.0F}, {3.0F, 1.0F, 2.0F});
    const float mass = 12.0F;
    const auto res = urdf::computeMeshInertia(mass, {cube.mesh});
    REQUIRE(res.valid);
    CHECK(res.volume == doctest::Approx(8.0F));
    CHECK(res.center_of_mass.x == doctest::Approx(2.0F));
    CHECK(res.center_of_mass.y == doctest::Approx(0.5F));
    CHECK(res.center_of_mass.z == doctest::Approx(0.0F));

    const urdf::Inertia expected =
        urdf::computeInertia(mass, std::make_shared<urdf::Box>(Vector3{2.0F, 1.0F, 4.0F}));
    CHECK(res.inertia.ixx == doctest::Approx(expected.ixx));
    CHECK(res.inertia.iyy == doctest::Approx(expected.iyy));
    CHECK(res.inertia.izz == doctest::Approx(expected.izz));
    CHECK(res.inertia.ixy == doctest::Approx(0.0F).epsilon(1e-5));
    CHECK(res.inertia.ixz == doctest::Approx(0.0F).epsilon(1e-5));
    CHECK(res.inertia.iyz == doctest::Approx(0.0F).epsilon(1e-5));

    // Inward-wound and negatively scaled (mirrored) meshes still yield positive volume & inertia.
    SyntheticBoxMesh flipped({0.0F, 0.0F, 0.0F}, {1.0F, 1.0F, 1.0F}, true);
    const auto res_mirrored =
        urdf::computeMeshInertia(6.0F, {flipped.mesh}, Vector3{2.0F, -3.0F, 1.0F});
    REQUIRE(res_mirrored.valid);
    CHECK(res_mirrored.volume == doctest::Approx(6.0F));
    CHECK(res_mirrored.center_of_mass.x == doctest::Approx(1.0F));
    CHECK(res_mirrored.center_of_mass.y == doctest::Approx(-1.5F));
    CHECK(res_mirrored.center_of_mass.z == doctest::Approx(0.5F));
    const urdf::Inertia exp_m =
        urdf::computeInertia(6.0F, std::make_shared<urdf::Box>(Vector3{2.0F, 3.0F, 1.0F}));
    CHECK(res_mirrored.inertia.ixx == doctest::Approx(exp_m.ixx));
    CHECK(res_mirrored.inertia.iyy == doctest::Approx(exp_m.iyy));
    CHECK(res_mirrored.inertia.izz == doctest::Approx(exp_m.izz));
}

TEST_CASE("computeGeometryInertial: transforms rotated primitive and loads bundled DAE mesh") {
    // Box (2, 1, 1) rotated 90 deg around Z -> long axis lies along Y.
    auto box = std::make_shared<urdf::Box>(Vector3{2.0F, 1.0F, 1.0F});
    const urdf::Origin ori({1.0F, 2.0F, 3.0F}, {0.0F, 0.0F, PI * 0.5F});
    const auto res = urdf::computeGeometryInertial(12.0F, box, ori);
    REQUIRE(res.valid);
    CHECK(res.center_of_mass.x == doctest::Approx(1.0F));
    CHECK(res.center_of_mass.y == doctest::Approx(2.0F));
    CHECK(res.center_of_mass.z == doctest::Approx(3.0F));
    // For (1, 2, 1) with mass=12: ixx = 2^2+1^2 = 5, iyy = 1^2+1^2 = 2, izz = 1^2+2^2 = 5.
    CHECK(res.inertia.ixx == doctest::Approx(5.0F));
    CHECK(res.inertia.iyy == doctest::Approx(2.0F));
    CHECK(res.inertia.izz == doctest::Approx(5.0F));

    // Bundled closed mesh file.
    const std::string dae_path =
        (std::filesystem::path(URDF_EDITOR_SOURCE_DIR) / "resources" / "meshes" / "l_finger.dae")
            .string();
    auto mesh = std::make_shared<urdf::Mesh>("l_finger.dae", dae_path, Vector3{1.0F, 1.0F, 1.0F});
    const auto mesh_res = urdf::computeGeometryInertial(1.0F, mesh);
    REQUIRE(mesh_res.valid);
    CHECK(mesh_res.volume > 0.0F);
    CHECK(mesh_res.inertia.ixx > 0.0F);
    CHECK(mesh_res.inertia.iyy > 0.0F);
    CHECK(mesh_res.inertia.izz > 0.0F);
}

TEST_CASE("fitCollisionFromVisual: copies and fits Box/Cylinder/Sphere around visual mesh") {
    SyntheticBoxMesh cube({1.0F, -1.0F, 0.0F}, {3.0F, 1.0F, 4.0F});
    Model fake_model{};
    fake_model.meshCount = 1;
    fake_model.meshes = &cube.mesh;

    urdf::Visual vis;
    vis.origin = urdf::Origin({0.5F, 0.0F, 0.0F}, {0.0F, 0.0F, 0.0F});
    vis.geometry.type = std::make_shared<urdf::Mesh>("part.stl", "", Vector3{1.0F, 1.0F, 1.0F});

    const auto copied =
        urdf::fitCollisionFromVisual(vis, urdf::FitCollisionShape::kCopyVisual, &fake_model);
    REQUIRE(copied.has_value());
    REQUIRE(std::dynamic_pointer_cast<urdf::Mesh>(copied->geometry.type) != nullptr);
    CHECK(copied->geometry.type.get() != vis.geometry.type.get());

    const auto box_col =
        urdf::fitCollisionFromVisual(vis, urdf::FitCollisionShape::kBoundingBox, &fake_model);
    REQUIRE(box_col.has_value());
    auto box = std::dynamic_pointer_cast<urdf::Box>(box_col->geometry.type);
    REQUIRE(box != nullptr);
    CHECK(box->size.x == doctest::Approx(2.0F));
    CHECK(box->size.y == doctest::Approx(2.0F));
    CHECK(box->size.z == doctest::Approx(4.0F));
    REQUIRE(box_col->origin.has_value());
    CHECK(box_col->origin->xyz.x == doctest::Approx(2.5F));
    CHECK(box_col->origin->xyz.y == doctest::Approx(0.0F));
    CHECK(box_col->origin->xyz.z == doctest::Approx(2.0F));

    const auto cyl_col =
        urdf::fitCollisionFromVisual(vis, urdf::FitCollisionShape::kBoundingCylinder, &fake_model);
    REQUIRE(cyl_col.has_value());
    auto cyl = std::dynamic_pointer_cast<urdf::Cylinder>(cyl_col->geometry.type);
    REQUIRE(cyl != nullptr);
    CHECK(cyl->radius == doctest::Approx(std::sqrt(2.0F)));
    CHECK(cyl->length == doctest::Approx(4.0F));

    const auto sph_col =
        urdf::fitCollisionFromVisual(vis, urdf::FitCollisionShape::kBoundingSphere, &fake_model);
    REQUIRE(sph_col.has_value());
    auto sph = std::dynamic_pointer_cast<urdf::Sphere>(sph_col->geometry.type);
    REQUIRE(sph != nullptr);
    CHECK(sph->radius == doctest::Approx(std::sqrt(6.0F)));

    // Rotated visual origin + negative mesh scale transforms fitted center accurately.
    urdf::Visual rot_vis;
    rot_vis.origin = urdf::Origin({0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, PI * 0.5F});
    rot_vis.geometry.type =
        std::make_shared<urdf::Mesh>("part.stl", "", Vector3{-1.0F, 1.0F, 1.0F});
    const auto rot_box =
        urdf::fitCollisionFromVisual(rot_vis, urdf::FitCollisionShape::kBoundingBox, &fake_model);
    REQUIRE(rot_box.has_value());
    REQUIRE(rot_box->origin.has_value());
    // Scaled local center is (-2, 0, 2); rotated +90 deg around Z -> (0, -2, 2).
    CHECK(rot_box->origin->xyz.x == doctest::Approx(0.0F).epsilon(1e-4));
    CHECK(rot_box->origin->xyz.y == doctest::Approx(-2.0F).epsilon(1e-4));
    CHECK(rot_box->origin->xyz.z == doctest::Approx(2.0F).epsilon(1e-4));
}

TEST_CASE("computeMeshInertia: handles far-from-origin meshes and rejects open/degenerate meshes") {
    // Unit cube far from origin: reference-point shifting prevents catastrophic cancellation.
    SyntheticBoxMesh far_cube({1000.0F, 1000.0F, 1000.0F}, {1001.0F, 1001.0F, 1001.0F});
    const auto res = urdf::computeMeshInertia(6.0F, {far_cube.mesh});
    REQUIRE(res.valid);
    CHECK(res.volume == doctest::Approx(1.0F));
    CHECK(res.center_of_mass.x == doctest::Approx(1000.5F));
    CHECK(res.center_of_mass.y == doctest::Approx(1000.5F));
    CHECK(res.center_of_mass.z == doctest::Approx(1000.5F));
    // Unit cube of mass 6 -> I = 6/6 = 1.0 on diagonal.
    CHECK(res.inertia.ixx == doctest::Approx(1.0F).epsilon(1e-4));
    CHECK(res.inertia.iyy == doctest::Approx(1.0F).epsilon(1e-4));
    CHECK(res.inertia.izz == doctest::Approx(1.0F).epsilon(1e-4));

    // Single planar triangle (open/zero-volume mesh) must return invalid.
    float tri_verts[9] = {0.0F, 0.0F, 0.0F, 1.0F, 0.0F, 0.0F, 0.0F, 1.0F, 0.0F};
    ::Mesh planar{};
    planar.vertexCount = 3;
    planar.triangleCount = 1;
    planar.vertices = tri_verts;
    CHECK_FALSE(urdf::computeMeshInertia(1.0F, {planar}).valid);
}
