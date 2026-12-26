#include <assimp/scene.h>
#include <doctest/doctest.h>
#include <import_mesh.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

namespace {

void freeCpuMeshes(std::vector<Mesh>& meshes) {
    for (Mesh& m : meshes) {
        RL_FREE(m.vertices);
        RL_FREE(m.normals);
        RL_FREE(m.texcoords);
        RL_FREE(m.indices);
        m = Mesh{};
    }
}

struct TempFile {
    std::filesystem::path path;
    explicit TempFile(const std::string& name)
        : path(std::filesystem::temp_directory_path() / name) {}
    ~TempFile() {
        std::error_code ec;
        std::filesystem::remove(path, ec);
    }
};

}  // namespace

TEST_CASE("LoadMeshesFromFile: OBJ without normals generates smooth normals") {
    TempFile tmp("urdf_editor_test_quad.obj");
    {
        std::ofstream out(tmp.path);
        out << "v 0 0 0\n"
            << "v 1 0 0\n"
            << "v 1 1 0\n"
            << "v 0 1 0\n"
            << "f 1 2 3 4\n";
    }

    auto meshes = LoadMeshesFromFile(tmp.path.string());
    REQUIRE(meshes.size() == 1);
    CHECK(meshes[0].vertexCount > 0);
    CHECK(meshes[0].triangleCount == 2);
    REQUIRE(meshes[0].normals != nullptr);

    // Every generated normal should be unit-length along +/-Z.
    for (int i = 0; i < meshes[0].vertexCount; ++i) {
        float nx = meshes[0].normals[i * 3 + 0];
        float ny = meshes[0].normals[i * 3 + 1];
        float nz = meshes[0].normals[i * 3 + 2];
        float len = std::sqrt(nx * nx + ny * ny + nz * nz);
        CHECK(len == doctest::Approx(1.0f).epsilon(1e-4));
        CHECK(std::fabs(nz) == doctest::Approx(1.0f).epsilon(1e-4));
    }

    freeCpuMeshes(meshes);
}

TEST_CASE("LoadMeshesFromFile: strips degenerate line primitives from OBJ") {
    TempFile tmp("urdf_editor_test_mixed.obj");
    {
        std::ofstream out(tmp.path);
        out << "v 0 0 0\n"
            << "v 1 0 0\n"
            << "v 0 1 0\n"
            << "l 1 2\n"
            << "f 1 2 3\n";
    }

    auto meshes = LoadMeshesFromFile(tmp.path.string());
    REQUIRE(meshes.size() == 1);
    CHECK(meshes[0].triangleCount == 1);
    for (int i = 0; i < meshes[0].triangleCount * 3; ++i) {
        CHECK(meshes[0].indices[i] < static_cast<unsigned short>(meshes[0].vertexCount));
    }

    freeCpuMeshes(meshes);
}

TEST_CASE("LoadMeshesFromFile: splits large mesh exceeding uint16 vertex limit") {
    TempFile tmp("urdf_editor_test_large.obj");
    // 23,000 disconnected triangles = 69,000 vertices (> 65,535 uint16 limit).
    constexpr int kNumTriangles = 23000;
    {
        std::ofstream out(tmp.path);
        for (int i = 0; i < kNumTriangles; ++i) {
            float x = static_cast<float>(i);
            out << "v " << x << " 0 0\n"
                << "v " << (x + 0.5f) << " 0 0\n"
                << "v " << x << " 0.5 0\n";
        }
        for (int i = 0; i < kNumTriangles; ++i) {
            int base = i * 3 + 1;
            out << "f " << base << " " << (base + 1) << " " << (base + 2) << "\n";
        }
    }

    auto meshes = LoadMeshesFromFile(tmp.path.string());
    CHECK(meshes.size() >= 2);

    int total_triangles = 0;
    for (const Mesh& m : meshes) {
        CHECK(m.vertexCount > 0);
        CHECK(m.vertexCount <= static_cast<int>(std::numeric_limits<unsigned short>::max()));
        CHECK(m.triangleCount > 0);
        CHECK(m.normals != nullptr);
        for (int i = 0; i < m.triangleCount * 3; ++i) {
            CHECK(m.indices[i] < static_cast<unsigned short>(m.vertexCount));
        }
        total_triangles += m.triangleCount;
    }
    CHECK(total_triangles == kNumTriangles);

    freeCpuMeshes(meshes);
}

TEST_CASE("LoadMeshesFromFile: nonexistent file returns empty vector") {
    auto meshes = LoadMeshesFromFile("/nonexistent/path/does_not_exist.obj");
    CHECK(meshes.empty());
}

TEST_CASE("LoadMeshFromAssimp: ignores non-triangle faces defensively") {
    aiMesh synthetic;
    synthetic.mNumVertices = 3;
    synthetic.mVertices = new aiVector3D[3]{
        aiVector3D(0, 0, 0),
        aiVector3D(1, 0, 0),
        aiVector3D(0, 1, 0),
    };
    synthetic.mNumFaces = 2;
    synthetic.mFaces = new aiFace[2];
    synthetic.mFaces[0].mNumIndices = 2;
    synthetic.mFaces[0].mIndices = new unsigned int[2]{0, 1};
    synthetic.mFaces[1].mNumIndices = 3;
    synthetic.mFaces[1].mIndices = new unsigned int[3]{0, 1, 2};

    Mesh m = LoadMeshFromAssimp(&synthetic);
    CHECK(m.vertexCount == 3);
    CHECK(m.triangleCount == 1);
    REQUIRE(m.indices != nullptr);
    CHECK(m.indices[0] == 0);
    CHECK(m.indices[1] == 1);
    CHECK(m.indices[2] == 2);

    std::vector<Mesh> cleanup{m};
    freeCpuMeshes(cleanup);
}

struct TempDir {
    std::filesystem::path path;
    bool owned = false;
    explicit TempDir(const std::string& prefix) {
        static std::atomic<uint64_t> counter{0};
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        path = std::filesystem::temp_directory_path() /
               (prefix + "_" + std::to_string(stamp) + "_" + std::to_string(++counter));
        std::error_code ec;
        owned = std::filesystem::create_directories(path, ec) && !ec;
        REQUIRE(owned);
    }
    ~TempDir() {
        if (!owned) return;
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
    }
};

struct ScopedCpuMeshes {
    std::vector<Mesh>& meshes;
    ~ScopedCpuMeshes() { freeCpuMeshes(meshes); }
};

TEST_CASE("LoadSceneFromFile: extracts per-submesh MTL diffuse colors and textures") {
    TempDir dir("urdf_editor_mtl_test");
    const std::filesystem::path obj_path = dir.path / "colored.obj";
    const std::filesystem::path mtl_path = dir.path / "colored.mtl";
    const std::filesystem::path tex_path = dir.path / "albedo.png";

    {
        std::ofstream tex(tex_path, std::ios::binary);
        tex << "PNG_PLACEHOLDER";
    }
    {
        std::ofstream mtl(mtl_path);
        mtl << "newmtl red_mat\n"
            << "Kd 0.8 0.1 0.2\n"
            << "d 0.5\n"
            << "newmtl tex_mat\n"
            << "Kd 0.0 0.0 0.0\n"
            << "map_Kd albedo.png\n";
    }
    {
        std::ofstream obj(obj_path);
        obj << "mtllib colored.mtl\n"
            << "v 0 0 0\n"
            << "v 1 0 0\n"
            << "v 0 1 0\n"
            << "vt 0 0\n"
            << "vt 1 0\n"
            << "vt 0 1\n"
            << "usemtl red_mat\n"
            << "f 1/1 2/2 3/3\n"
            << "usemtl tex_mat\n"
            << "f 1/1 2/2 3/3\n";
    }

    ImportedScene scene = LoadSceneFromFile(obj_path.string());
    ScopedCpuMeshes cleanup{scene.meshes};
    CHECK(scene.has_embedded_materials);
    REQUIRE(scene.meshes.size() == 2);
    REQUIRE(scene.mesh_material_indices.size() == 2);
    REQUIRE(scene.materials.size() >= 2);

    bool found_red = false;
    bool found_tex = false;
    for (const auto& mat : scene.materials) {
        if (mat.has_diffuse_color && std::fabs(mat.diffuse_color.x - 0.8F) < 1e-3F &&
            std::fabs(mat.diffuse_color.y - 0.1F) < 1e-3F) {
            found_red = true;
            CHECK(mat.diffuse_color.w == doctest::Approx(0.5F).epsilon(1e-3));
        }
        if (!mat.texture_path.empty()) {
            found_tex = true;
            CHECK(std::filesystem::path(mat.texture_path).filename() == "albedo.png");
            // Black diffuse with texture should be promoted to white so texture isn't blacked out.
            CHECK(mat.diffuse_color.x == doctest::Approx(1.0F));
            CHECK(mat.diffuse_color.y == doctest::Approx(1.0F));
            CHECK(mat.diffuse_color.z == doctest::Approx(1.0F));
        }
    }
    CHECK(found_red);
    CHECK(found_tex);

    // Geometry-only mode (used by collision models and CPU analysis) skips materials/textures.
    ImportedScene geom_only = LoadSceneFromFile(obj_path.string(), /*load_materials=*/false);
    ScopedCpuMeshes cleanup_geom{geom_only.meshes};
    CHECK_FALSE(geom_only.has_embedded_materials);
    CHECK(geom_only.materials.empty());
    CHECK(geom_only.meshes.size() == 2);
}

TEST_CASE("LoadSceneFromFile: untextured OBJ without MTL does not flag embedded materials") {
    TempFile tmp("urdf_editor_plain_no_mtl.obj");
    {
        std::ofstream out(tmp.path);
        out << "v 0 0 0\n"
            << "v 1 0 0\n"
            << "v 0 1 0\n"
            << "f 1 2 3\n";
    }

    ImportedScene scene = LoadSceneFromFile(tmp.path.string());
    ScopedCpuMeshes cleanup{scene.meshes};
    REQUIRE(scene.meshes.size() == 1);
    CHECK_FALSE(scene.has_embedded_materials);
}
