#include <doctest/doctest.h>
#include <import_mesh.h>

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
