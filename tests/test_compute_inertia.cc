#include <doctest/doctest.h>
#include <raylib.h>
#include <raymath.h>
#include <robot.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <limits>

TEST_CASE("computeInertia: box, cylinder, and sphere analytical formulas") {
    // Box (3 x 4 x 5), mass 2: Ixx = m/12*(y^2+z^2), etc.
    const float box_m = 2.0F;
    const urdf::Inertia box_i =
        urdf::computeInertia(box_m, urdf::Geometry(urdf::Box(Vector3{3.0F, 4.0F, 5.0F})));
    const float k = box_m / 12.0F;
    CHECK(box_i.ixx == doctest::Approx(k * (16.0F + 25.0F)));
    CHECK(box_i.iyy == doctest::Approx(k * (9.0F + 25.0F)));
    CHECK(box_i.izz == doctest::Approx(k * (9.0F + 16.0F)));
    CHECK(box_i.ixy == doctest::Approx(0.0F));
    CHECK(box_i.ixz == doctest::Approx(0.0F));
    CHECK(box_i.iyz == doctest::Approx(0.0F));

    // Cylinder (r=0.5, l=2.0), mass 3: Ixx=Iyy=m/12*(3r^2+h^2), Izz=m*r^2/2.
    const urdf::Inertia cyl_i =
        urdf::computeInertia(3.0F, urdf::Geometry(urdf::Cylinder(0.5F, 2.0F)));
    CHECK(cyl_i.ixx == doctest::Approx(3.0F / 12.0F * (3.0F * 0.25F + 4.0F)));
    CHECK(cyl_i.iyy == doctest::Approx(cyl_i.ixx));
    CHECK(cyl_i.izz == doctest::Approx(3.0F * 0.25F / 2.0F));
    CHECK(cyl_i.ixy == doctest::Approx(0.0F));

    // Sphere (r=2.0), mass 5: I = 2/5*m*r^2 = 8.
    const urdf::Inertia sph_i = urdf::computeInertia(5.0F, urdf::Geometry(urdf::Sphere(2.0F)));
    CHECK(sph_i.ixx == doctest::Approx(8.0F));
    CHECK(sph_i.iyy == doctest::Approx(8.0F));
    CHECK(sph_i.izz == doctest::Approx(8.0F));
    CHECK(sph_i.iyz == doctest::Approx(0.0F));
}

TEST_CASE("computeInertia: zero mass and mesh return zeros") {
    const urdf::Inertia zero_m =
        urdf::computeInertia(0.0F, urdf::Geometry(urdf::Box(Vector3{1.0F, 2.0F, 3.0F})));
    CHECK(zero_m.ixx == doctest::Approx(0.0F));
    CHECK(zero_m.iyy == doctest::Approx(0.0F));
    CHECK(zero_m.izz == doctest::Approx(0.0F));

    const urdf::Inertia mesh_i =
        urdf::computeInertia(10.0F, urdf::Geometry(urdf::Mesh("robot.stl")));
    CHECK(mesh_i.ixx == doctest::Approx(0.0F));
    CHECK(mesh_i.iyy == doctest::Approx(0.0F));
    CHECK(mesh_i.izz == doctest::Approx(0.0F));
    CHECK(mesh_i.ixy == doctest::Approx(0.0F));
    CHECK(mesh_i.ixz == doctest::Approx(0.0F));
    CHECK(mesh_i.iyz == doctest::Approx(0.0F));
}

TEST_CASE("computeInertiaBox: recovers axis-aligned box dimensions") {
    const float mass = 2.5f;
    const Vector3 dims{0.4f, 0.8f, 1.2f};
    const urdf::Inertia inertia = urdf::computeInertia(mass, urdf::Geometry(urdf::Box(dims)));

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
    const urdf::Inertia diag = urdf::computeInertia(mass, urdf::Geometry(urdf::Box(dims)));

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
        urdf::computeInertia(mass, urdf::Geometry(urdf::Box(box.dimensions)));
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
    const urdf::Inertia diag = urdf::computeInertia(mass, urdf::Geometry(urdf::Box(dims)));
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
        urdf::computeInertia(mass, urdf::Geometry(urdf::Box(Vector3{2.0F, 1.0F, 4.0F})));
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
        urdf::computeInertia(6.0F, urdf::Geometry(urdf::Box(Vector3{2.0F, 3.0F, 1.0F})));
    CHECK(res_mirrored.inertia.ixx == doctest::Approx(exp_m.ixx));
    CHECK(res_mirrored.inertia.iyy == doctest::Approx(exp_m.iyy));
    CHECK(res_mirrored.inertia.izz == doctest::Approx(exp_m.izz));
}

TEST_CASE("computeGeometryInertial: transforms rotated primitive and loads bundled DAE mesh") {
    // Box (2, 1, 1) rotated 90 deg around Z -> long axis lies along Y.
    const urdf::Geometry box(urdf::Box(Vector3{2.0F, 1.0F, 1.0F}));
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
    const urdf::Geometry mesh(urdf::Mesh("l_finger.dae", dae_path, Vector3{1.0F, 1.0F, 1.0F}));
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
    vis.geometry = urdf::Geometry(urdf::Mesh("part.stl", "", Vector3{1.0F, 1.0F, 1.0F}));

    const auto copied =
        urdf::fitCollisionFromVisual(vis, urdf::FitCollisionShape::kCopyVisual, &fake_model);
    REQUIRE(copied.has_value());
    REQUIRE(copied->geometry.as<urdf::Mesh>() != nullptr);
    CHECK(copied->geometry.as<urdf::Mesh>()->filename == "part.stl");

    const auto box_col =
        urdf::fitCollisionFromVisual(vis, urdf::FitCollisionShape::kBoundingBox, &fake_model);
    REQUIRE(box_col.has_value());
    const auto* box = box_col->geometry.as<urdf::Box>();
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
    const auto* cyl = cyl_col->geometry.as<urdf::Cylinder>();
    REQUIRE(cyl != nullptr);
    CHECK(cyl->radius == doctest::Approx(std::sqrt(2.0F)));
    CHECK(cyl->length == doctest::Approx(4.0F));

    const auto sph_col =
        urdf::fitCollisionFromVisual(vis, urdf::FitCollisionShape::kBoundingSphere, &fake_model);
    REQUIRE(sph_col.has_value());
    const auto* sph = sph_col->geometry.as<urdf::Sphere>();
    REQUIRE(sph != nullptr);
    CHECK(sph->radius == doctest::Approx(std::sqrt(6.0F)));

    // Rotated visual origin + negative mesh scale transforms fitted center accurately.
    urdf::Visual rot_vis;
    rot_vis.origin = urdf::Origin({0.0F, 0.0F, 0.0F}, {0.0F, 0.0F, PI * 0.5F});
    rot_vis.geometry = urdf::Geometry(urdf::Mesh("part.stl", "", Vector3{-1.0F, 1.0F, 1.0F}));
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

TEST_CASE("computeCombinedInertial: parallel-axis theorem, weighting, and off-diagonal sign") {
    // Two identical 0.2 x 0.4 x 0.6 boxes symmetrically offset at x = -1 and x = +1, total mass 10.
    const urdf::Geometry box_geom(urdf::Box({0.2F, 0.4F, 0.6F}));
    std::vector<urdf::InertiaPartSpec> sym_parts = {
        {&box_geom, urdf::Origin({-1.0F, 0.0F, 0.0F}, Vector3Zero()), nullptr, std::nullopt},
        {&box_geom, urdf::Origin({1.0F, 0.0F, 0.0F}, Vector3Zero()), nullptr, std::nullopt},
    };
    const auto sym = urdf::computeCombinedInertial(10.0F, sym_parts);
    REQUIRE(sym.valid);
    const float single_vol = 0.2F * 0.4F * 0.6F;
    CHECK(sym.volume == doctest::Approx(2.0F * single_vol));
    CHECK(sym.center_of_mass.x == doctest::Approx(0.0F).epsilon(1e-5));
    CHECK(sym.center_of_mass.y == doctest::Approx(0.0F).epsilon(1e-5));
    CHECK(sym.center_of_mass.z == doctest::Approx(0.0F).epsilon(1e-5));
    // Each box has mass 5 and local Ixx = 5*(0.4^2+0.6^2)/12, Iyy = 5*(0.2^2+0.6^2)/12,
    // Izz = 5*(0.2^2+0.4^2)/12. Combined at x = +-1 adds M*1^2 = 10 to Iyy and Izz only.
    const float ixx_exp = 10.0F * (0.4F * 0.4F + 0.6F * 0.6F) / 12.0F;
    const float iyy_exp = 10.0F * (0.2F * 0.2F + 0.6F * 0.6F) / 12.0F + 10.0F;
    const float izz_exp = 10.0F * (0.2F * 0.2F + 0.4F * 0.4F) / 12.0F + 10.0F;
    CHECK(sym.inertia.ixx == doctest::Approx(ixx_exp).epsilon(1e-4));
    CHECK(sym.inertia.iyy == doctest::Approx(iyy_exp).epsilon(1e-4));
    CHECK(sym.inertia.izz == doctest::Approx(izz_exp).epsilon(1e-4));
    CHECK(sym.inertia.ixy == doctest::Approx(0.0F).epsilon(1e-5));
    CHECK(sym.inertia.ixz == doctest::Approx(0.0F).epsilon(1e-5));
    CHECK(sym.inertia.iyz == doctest::Approx(0.0F).epsilon(1e-5));

    // Explicit mass fractions [0.75, 0.25] at (-1, -1, 0) and (+1, +1, 0), total mass 4:
    // m0 = 3 at (-1, -1, 0), m1 = 1 at (+1, +1, 0) -> CoM = (-0.5, -0.5, 0).
    // Offsets from CoM: d0 = (-0.5, -0.5, 0), d1 = (+1.5, +1.5, 0).
    // Parallel-axis Ixy = -(m0*d0x*d0y + m1*d1x*d1y) = -(3*0.25 + 1*2.25) = -3.0.
    const urdf::Geometry sph_geom(urdf::Sphere(0.1F));
    std::vector<urdf::InertiaPartSpec> frac_parts = {
        {&sph_geom, urdf::Origin({-1.0F, -1.0F, 0.0F}, Vector3Zero()), nullptr, 0.75F},
        {&sph_geom, urdf::Origin({1.0F, 1.0F, 0.0F}, Vector3Zero()), nullptr, 0.25F},
    };
    const auto frac = urdf::computeCombinedInertial(4.0F, frac_parts);
    REQUIRE(frac.valid);
    CHECK(frac.center_of_mass.x == doctest::Approx(-0.5F).epsilon(1e-5));
    CHECK(frac.center_of_mass.y == doctest::Approx(-0.5F).epsilon(1e-5));
    CHECK(frac.center_of_mass.z == doctest::Approx(0.0F).epsilon(1e-5));
    const float i_sph_total = 0.4F * 4.0F * 0.1F * 0.1F;
    const float shift_xy = 3.0F * 0.25F + 1.0F * 2.25F;  // = 3.0
    CHECK(frac.inertia.ixx == doctest::Approx(i_sph_total + shift_xy).epsilon(1e-4));
    CHECK(frac.inertia.iyy == doctest::Approx(i_sph_total + shift_xy).epsilon(1e-4));
    CHECK(frac.inertia.izz == doctest::Approx(i_sph_total + 2.0F * shift_xy).epsilon(1e-4));
    CHECK(frac.inertia.ixy == doctest::Approx(-3.0F).epsilon(1e-4));
    CHECK(frac.inertia.ixz == doctest::Approx(0.0F).epsilon(1e-5));
    CHECK(frac.inertia.iyz == doctest::Approx(0.0F).epsilon(1e-5));

    // Rejects empty parts, non-positive mass, and invalid mass fractions.
    CHECK_FALSE(urdf::computeCombinedInertial(1.0F, {}).valid);
    CHECK_FALSE(urdf::computeCombinedInertial(0.0F, sym_parts).valid);
    std::vector<urdf::InertiaPartSpec> mixed_frac = {
        {&sph_geom, std::nullopt, nullptr, 0.5F},
        {&sph_geom, std::nullopt, nullptr, 0.0F},
    };
    CHECK_FALSE(urdf::computeCombinedInertial(1.0F, mixed_frac).valid);

    // Overlap detection distinguishes overlapping capsule primitives from flush-touching boxes.
    const urdf::Geometry cyl_geom(urdf::Cylinder(0.05F, 0.20F));
    const urdf::Geometry cap_sph(urdf::Sphere(0.05F));
    const std::vector<urdf::InertiaPartSpec> cap_parts = {
        {&cyl_geom, urdf::Origin(), nullptr, std::nullopt},
        {&cap_sph, urdf::Origin({0.0F, 0.0F, 0.10F}, Vector3Zero()), nullptr, std::nullopt},
        {&cap_sph, urdf::Origin({0.0F, 0.0F, -0.10F}, Vector3Zero()), nullptr, std::nullopt},
    };
    const auto cap_in = urdf::computeCombinedInertial(1.0F, cap_parts);
    REQUIRE(cap_in.valid);
    CHECK(cap_in.has_overlap);

    const std::vector<urdf::InertiaPartSpec> touching_boxes = {
        {&box_geom, urdf::Origin({-0.1F, 0.0F, 0.0F}, Vector3Zero()), nullptr, std::nullopt},
        {&box_geom, urdf::Origin({0.1F, 0.0F, 0.0F}, Vector3Zero()), nullptr, std::nullopt},
    };
    const auto touch_in = urdf::computeCombinedInertial(2.0F, touching_boxes);
    REQUIRE(touch_in.valid);
    CHECK_FALSE(touch_in.has_overlap);

    // Scale-relative off-diagonal cleanup preserves physically significant micro-scale Ixy.
    const urdf::Geometry micro_sph(urdf::Sphere(0.0001F));
    const std::vector<urdf::InertiaPartSpec> micro_parts = {
        {&micro_sph, urdf::Origin({-0.001F, -0.001F, 0.0F}, Vector3Zero()), nullptr, std::nullopt},
        {&micro_sph, urdf::Origin({0.001F, 0.001F, 0.0F}, Vector3Zero()), nullptr, std::nullopt},
    };
    const auto micro_in = urdf::computeCombinedInertial(5e-7F, micro_parts);
    REQUIRE(micro_in.valid);
    CHECK(micro_in.inertia.ixy < 0.0F);
    CHECK(micro_in.inertia.ixy == doctest::Approx(-5e-13).scale(0.0).epsilon(1e-3));

    // Extreme aspect ratio whose float32 narrowing produces a singular tensor is rejected.
    const std::vector<urdf::InertiaPartSpec> singular_parts = {
        {&micro_sph, urdf::Origin({-1.0F, -1.0F, 0.0F}, Vector3Zero()), nullptr, std::nullopt},
        {&micro_sph, urdf::Origin({1.0F, 1.0F, 0.0F}, Vector3Zero()), nullptr, std::nullopt},
    };
    CHECK_FALSE(urdf::computeCombinedInertial(1.0F, singular_parts).valid);

    // Principal-moment triangle inequality rejects tensors whose diagonals look valid but whose
    // eigenvalues violate l_i + l_j >= l_k (e.g. [1, 0.9, 0.9; ...], eigenvalues 2.8, 0.1, 0.1).
    const urdf::Inertia bad_principal(1.0F, 1.0F, 1.0F, 0.9F, 0.9F, 0.9F);
    CHECK(urdf::classifyPhysicalInertia(bad_principal) ==
          urdf::InertiaValidity::kTriangleViolation);
    CHECK_FALSE(urdf::isPhysicalInertia(bad_principal));

    // Thin boxes accepted by computeCombinedInertial must also pass Robot::validate() cleanly.
    const urdf::Geometry thin_box(urdf::Box({4.8F, 1.0F, 0.0001F}));
    const std::vector<urdf::InertiaPartSpec> thin_parts = {
        {&thin_box, urdf::Origin({0.0F, -1.0F, 0.0F}, Vector3Zero()), nullptr, std::nullopt},
        {&thin_box, urdf::Origin({0.0F, 1.0F, 0.0F}, Vector3Zero()), nullptr, std::nullopt},
    };
    const auto thin_in = urdf::computeCombinedInertial(10.0F, thin_parts);
    REQUIRE(thin_in.valid);
    CHECK(urdf::classifyPhysicalInertia(thin_in.inertia) == urdf::InertiaValidity::kValid);

    // Axis-relative overlap detection catches thin-plate overlap without flagging flush contact.
    const urdf::Geometry thin_plate(urdf::Box({1.0F, 1.0F, 0.00005F}));
    const std::vector<urdf::InertiaPartSpec> overlap_plates = {
        {&thin_plate, urdf::Origin({0.0F, 0.0F, 0.0F}, Vector3Zero()), nullptr, std::nullopt},
        {&thin_plate, urdf::Origin({0.5F, 0.0F, 0.0F}, Vector3Zero()), nullptr, std::nullopt},
    };
    const auto ov_plate_in = urdf::computeCombinedInertial(1.0F, overlap_plates);
    REQUIRE(ov_plate_in.valid);
    CHECK(ov_plate_in.has_overlap);

    const std::vector<urdf::InertiaPartSpec> flush_plates = {
        {&thin_plate, urdf::Origin({0.0F, 0.0F, -0.000025F}, Vector3Zero()), nullptr, std::nullopt},
        {&thin_plate, urdf::Origin({0.0F, 0.0F, 0.000025F}, Vector3Zero()), nullptr, std::nullopt},
    };
    const auto fl_plate_in = urdf::computeCombinedInertial(1.0F, flush_plates);
    REQUIRE(fl_plate_in.valid);
    CHECK_FALSE(fl_plate_in.has_overlap);

    // Per-axis CoM cleanup does not erase small Y coordinates when X is huge.
    const std::vector<urdf::InertiaPartSpec> huge_x_parts = {
        {&sph_geom, urdf::Origin({1e9F, 0.0005F, -1.0F}, Vector3Zero()), nullptr, std::nullopt},
        {&sph_geom, urdf::Origin({1e9F, 0.0005F, 1.0F}, Vector3Zero()), nullptr, std::nullopt},
    };
    const auto huge_x_in = urdf::computeCombinedInertial(2.0F, huge_x_parts);
    REQUIRE(huge_x_in.valid);
    CHECK(huge_x_in.center_of_mass.y == doctest::Approx(0.0005).scale(0.0).epsilon(1e-3));
    CHECK(huge_x_in.center_of_mass.z == doctest::Approx(0.0F));

    // Rotated slender components preserve double-precision tensors across parallel-axis
    // combination.
    const urdf::Geometry rod_geom(urdf::Box({2.0F, 0.0001F, 0.0001F}));
    const std::vector<urdf::InertiaPartSpec> rot_rods = {
        {&rod_geom, urdf::Origin({0.0F, 0.0F, -1.0F}, {0.0F, 0.0F, PI * 0.25F}), nullptr,
         std::nullopt},
        {&rod_geom, urdf::Origin({0.0F, 0.0F, 1.0F}, {0.0F, 0.0F, PI * 0.25F}), nullptr,
         std::nullopt},
    };
    const auto rot_in = urdf::computeCombinedInertial(1.0F, rot_rods);
    REQUIRE(rot_in.valid);
    CHECK(urdf::isPhysicalInertia(rot_in.inertia));
    CHECK(rot_in.inertia.ixx == doctest::Approx(7.0F / 6.0F).epsilon(1e-4));
    CHECK(rot_in.inertia.iyy == doctest::Approx(7.0F / 6.0F).epsilon(1e-4));
    CHECK(rot_in.inertia.izz == doctest::Approx(1.0F / 3.0F).epsilon(1e-4));
    CHECK(rot_in.inertia.ixy == doctest::Approx(-1.0F / 6.0F).epsilon(1e-4));

    // Mixed-scale slender capsule (small sphere on long cylinder face) still detects overlap.
    const urdf::Geometry slender_cyl(urdf::Cylinder(0.00005F, 2.0F));
    const urdf::Geometry slender_cap(urdf::Sphere(0.00005F));
    const std::vector<urdf::InertiaPartSpec> slender_cap_parts = {
        {&slender_cyl, urdf::Origin(), nullptr, std::nullopt},
        {&slender_cap, urdf::Origin({0.0F, 0.0F, 1.0F}, Vector3Zero()), nullptr, std::nullopt},
        {&slender_cap, urdf::Origin({0.0F, 0.0F, -1.0F}, Vector3Zero()), nullptr, std::nullopt},
    };
    const auto sl_in = urdf::computeCombinedInertial(1.0F, slender_cap_parts);
    REQUIRE(sl_in.valid);
    CHECK(sl_in.has_overlap);
    CHECK(sl_in.overlap_is_approximate);

    // Exact Box/Box overlap sets overlap_is_approximate == false.
    CHECK_FALSE(ov_plate_in.overlap_is_approximate);

    // Non-unit mass fractions (e.g. [2, 3]) are rejected consistently with ops::computeLinkInertia.
    const std::vector<urdf::InertiaPartSpec> bad_sum_parts = {
        {&sph_geom, urdf::Origin({-1.0F, 0.0F, 0.0F}, Vector3Zero()), nullptr, 2.0F},
        {&sph_geom, urdf::Origin({1.0F, 0.0F, 0.0F}, Vector3Zero()), nullptr, 3.0F},
    };
    CHECK_FALSE(urdf::computeCombinedInertial(1.0F, bad_sum_parts).valid);

    // Mass-weighted CoM cleanup preserves genuine shift from a tiny distant mass.
    const urdf::Geometry unit_box(urdf::Box({1.0F, 1.0F, 1.0F}));
    const std::vector<urdf::InertiaPartSpec> distant_light = {
        {&unit_box, urdf::Origin({0.0F, 0.0F, 0.0F}, Vector3Zero()), nullptr, 1.0F},
        {&unit_box, urdf::Origin({1e9F, 0.0F, 0.0F}, Vector3Zero()), nullptr, 5e-13F},
    };
    const auto dl_in = urdf::computeCombinedInertial(1.0F, distant_light);
    REQUIRE(dl_in.valid);
    CHECK(dl_in.center_of_mass.x == doctest::Approx(0.0005).scale(0.0).epsilon(1e-2));

    // Scale-relative mesh volume cutoff accepts tiny closed meshes (< 1e-12 m^3), including far
    // coordinates where float scaling would collapse distinct vertices.
    SyntheticBoxMesh tiny_cube({0.0F, 0.0F, 0.0F}, {1.0F, 1.0F, 1.0F});
    const auto tiny_mesh_in =
        urdf::computeMeshInertia(1e-6F, {tiny_cube.mesh}, {0.00005F, 0.00005F, 0.00005F});
    REQUIRE(tiny_mesh_in.valid);
    CHECK(tiny_mesh_in.volume == doctest::Approx(1.25e-13).scale(0.0).epsilon(1e-3));

    SyntheticBoxMesh far_scaled_cube({16383999.0F, 0.0F, 0.0F}, {16384000.0F, 1.0F, 1.0F});
    const auto far_scaled_in =
        urdf::computeMeshInertia(1.0F, {far_scaled_cube.mesh}, {0.001F, 0.001F, 0.001F});
    REQUIRE(far_scaled_in.valid);
    CHECK(far_scaled_in.volume == doctest::Approx(1e-9).scale(0.0).epsilon(1e-3));

    // Mixed-scale complete containment: tiny thin box inside a 1m cube near its face is detected.
    const urdf::Geometry inner_thin(urdf::Box({1.0F, 1.0F, 0.00004F}));
    const std::vector<urdf::InertiaPartSpec> contained_parts = {
        {&unit_box, urdf::Origin({0.0F, 0.0F, 0.0F}, Vector3Zero()), nullptr, 0.5F},
        {&inner_thin, urdf::Origin({0.0F, 0.0F, 0.499979F}, Vector3Zero()), nullptr, 0.5F},
    };
    const auto cont_in = urdf::computeCombinedInertial(1.0F, contained_parts);
    REQUIRE(cont_in.valid);
    CHECK(cont_in.has_overlap);
    CHECK_FALSE(cont_in.overlap_is_approximate);
}
