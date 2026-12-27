#include <assimp/scene.h>
#include <doctest/doctest.h>
#include <import_mesh.h>
#include <scene_renderer.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <utility>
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
    TempFile(const TempFile&) = delete;
    TempFile& operator=(const TempFile&) = delete;
};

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
    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;
};

struct ScopedCpuMeshes {
    std::vector<Mesh>& meshes;
    ~ScopedCpuMeshes() { freeCpuMeshes(meshes); }
};

struct HiddenGlContext {
    bool open = false;
    std::string error;
    HiddenGlContext() {
        open = render::initHiddenGlWindow("urdf-editor-import-mesh-test", LOG_NONE, error);
    }
    ~HiddenGlContext() {
        if (open) {
            CloseWindow();
            SetTraceLogLevel(LOG_WARNING);
        }
    }
    HiddenGlContext(const HiddenGlContext&) = delete;
    HiddenGlContext& operator=(const HiddenGlContext&) = delete;
};

struct ScopedGpuMesh {
    Mesh mesh{};
    explicit ScopedGpuMesh(Mesh m) : mesh(m) {}
    ~ScopedGpuMesh() {
        if (mesh.vertices != nullptr || mesh.vaoId != 0) {
            UnloadMesh(mesh);
        }
    }
    ScopedGpuMesh(const ScopedGpuMesh&) = delete;
    ScopedGpuMesh& operator=(const ScopedGpuMesh&) = delete;
};

void writeSolidPng(const std::filesystem::path& file_path, int width, int height, Color color) {
    Image img = GenImageColor(width, height, color);
    REQUIRE(img.data != nullptr);
    const bool ok = ExportImage(img, file_path.string().c_str());
    UnloadImage(img);
    REQUIRE(ok);
}

void writeBinaryStlQuad(const std::filesystem::path& file_path) {
    // 80-byte header + uint32 triangle count (2) + 2 * 50-byte triangle records.
    std::vector<unsigned char> buf(80 + 4 + 2 * 50, 0);
    const uint32_t tri_count = 2;
    std::memcpy(buf.data() + 80, &tri_count, sizeof(tri_count));

    auto writeTri = [&](size_t tri_idx, const float n[3], const float v0[3], const float v1[3],
                        const float v2[3]) {
        unsigned char* dst = buf.data() + 84 + tri_idx * 50;
        std::memcpy(dst + 0, n, 12);
        std::memcpy(dst + 12, v0, 12);
        std::memcpy(dst + 24, v1, 12);
        std::memcpy(dst + 36, v2, 12);
        // Trailing 2-byte attribute byte count stays 0.
    };

    const float n[3] = {0.0F, 0.0F, 1.0F};
    const float p0[3] = {0.0F, 0.0F, 0.0F};
    const float p1[3] = {2.0F, 0.0F, 0.0F};
    const float p2[3] = {2.0F, 1.0F, 0.0F};
    const float p3[3] = {0.0F, 1.0F, 0.0F};
    writeTri(0, n, p0, p1, p2);
    writeTri(1, n, p0, p2, p3);

    std::ofstream out(file_path, std::ios::binary);
    out.write(reinterpret_cast<const char*>(buf.data()), static_cast<std::streamsize>(buf.size()));
    REQUIRE(out.good());
}

void writeScaledColoredCollada(const std::filesystem::path& file_path) {
    std::ofstream out(file_path);
    out << R"(<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset>
    <unit name="meter" meter="1"/>
    <up_axis>Y_UP</up_axis>
  </asset>
  <library_effects>
    <effect id="blue-effect">
      <profile_COMMON>
        <technique sid="common">
          <phong>
            <diffuse>
              <color>0.2 0.6 0.9 1.0</color>
            </diffuse>
          </phong>
        </technique>
      </profile_COMMON>
    </effect>
  </library_effects>
  <library_materials>
    <material id="blue-material" name="blue">
      <instance_effect url="#blue-effect"/>
    </material>
  </library_materials>
  <library_geometries>
    <geometry id="quad-mesh" name="quad">
      <mesh>
        <source id="quad-positions">
          <float_array id="quad-positions-array" count="12">
            0 0 0  1 0 0  1 1 0  0 1 1
          </float_array>
          <technique_common>
            <accessor source="#quad-positions-array" count="4" stride="3">
              <param name="X" type="float"/>
              <param name="Y" type="float"/>
              <param name="Z" type="float"/>
            </accessor>
          </technique_common>
        </source>
        <vertices id="quad-vertices">
          <input semantic="POSITION" source="#quad-positions"/>
        </vertices>
        <polylist material="blue-material" count="1">
          <input semantic="VERTEX" source="#quad-vertices" offset="0"/>
          <vcount>4</vcount>
          <p>0 1 2 3</p>
        </polylist>
      </mesh>
    </geometry>
  </library_geometries>
  <library_visual_scenes>
    <visual_scene id="Scene" name="Scene">
      <node id="QuadNode" name="QuadNode">
        <scale>2 3 4</scale>
        <instance_geometry url="#quad-mesh">
          <bind_material>
            <technique_common>
              <instance_material symbol="blue-material" target="#blue-material"/>
            </technique_common>
          </bind_material>
        </instance_geometry>
      </node>
    </visual_scene>
  </library_visual_scenes>
  <scene>
    <instance_visual_scene url="#Scene"/>
  </scene>
</COLLADA>
)";
    REQUIRE(out.good());
}

void writeTexturedCollada(const std::filesystem::path& file_path, const std::string& image_ref) {
    std::ofstream out(file_path);
    out << R"(<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset>
    <unit name="meter" meter="1"/>
    <up_axis>Y_UP</up_axis>
  </asset>
  <library_images>
    <image id="albedo-image" name="albedo">
      <init_from>)"
        << image_ref << R"(</init_from>
    </image>
  </library_images>
  <library_effects>
    <effect id="tex-effect">
      <profile_COMMON>
        <newparam sid="albedo-surface">
          <surface type="2D">
            <init_from>albedo-image</init_from>
          </surface>
        </newparam>
        <newparam sid="albedo-sampler">
          <sampler2D>
            <source>albedo-surface</source>
          </sampler2D>
        </newparam>
        <technique sid="common">
          <phong>
            <diffuse>
              <texture texture="albedo-sampler" texcoord="UVMap"/>
            </diffuse>
          </phong>
        </technique>
      </profile_COMMON>
    </effect>
  </library_effects>
  <library_materials>
    <material id="tex-material" name="textured">
      <instance_effect url="#tex-effect"/>
    </material>
  </library_materials>
  <library_geometries>
    <geometry id="tri-mesh" name="tri">
      <mesh>
        <source id="tri-positions">
          <float_array id="tri-positions-array" count="9">
            0 0 0  1 0 0  0 1 0
          </float_array>
          <technique_common>
            <accessor source="#tri-positions-array" count="3" stride="3">
              <param name="X" type="float"/>
              <param name="Y" type="float"/>
              <param name="Z" type="float"/>
            </accessor>
          </technique_common>
        </source>
        <source id="tri-uvs">
          <float_array id="tri-uvs-array" count="6">
            0 0  1 0  0 1
          </float_array>
          <technique_common>
            <accessor source="#tri-uvs-array" count="3" stride="2">
              <param name="S" type="float"/>
              <param name="T" type="float"/>
            </accessor>
          </technique_common>
        </source>
        <vertices id="tri-vertices">
          <input semantic="POSITION" source="#tri-positions"/>
        </vertices>
        <triangles material="tex-material" count="1">
          <input semantic="VERTEX" source="#tri-vertices" offset="0"/>
          <input semantic="TEXCOORD" source="#tri-uvs" offset="1" set="0"/>
          <p>0 0 1 1 2 2</p>
        </triangles>
      </mesh>
    </geometry>
  </library_geometries>
  <library_visual_scenes>
    <visual_scene id="Scene" name="Scene">
      <node id="TriNode" name="TriNode">
        <instance_geometry url="#tri-mesh">
          <bind_material>
            <technique_common>
              <instance_material symbol="tex-material" target="#tex-material">
                <bind_vertex_input semantic="UVMap" input_semantic="TEXCOORD" input_set="0"/>
              </instance_material>
            </technique_common>
          </bind_material>
        </instance_geometry>
      </node>
    </visual_scene>
  </library_visual_scenes>
  <scene>
    <instance_visual_scene url="#Scene"/>
  </scene>
</COLLADA>
)";
    REQUIRE(out.good());
}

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

TEST_CASE(
    "LoadMeshFromAssimp: null, zero-vertex, non-triangle-only, normals/UVs, and >uint16 warning") {
    {
        Mesh null_mesh = LoadMeshFromAssimp(nullptr);
        CHECK(null_mesh.vertexCount == 0);
        CHECK(null_mesh.triangleCount == 0);
        CHECK(null_mesh.vertices == nullptr);
    }
    {
        aiMesh empty;
        Mesh m = LoadMeshFromAssimp(&empty);
        CHECK(m.vertexCount == 0);
        CHECK(m.triangleCount == 0);
    }
    {
        aiMesh lines_only;
        lines_only.mNumVertices = 2;
        lines_only.mVertices = new aiVector3D[2]{aiVector3D(0, 0, 0), aiVector3D(1, 0, 0)};
        lines_only.mNumFaces = 1;
        lines_only.mFaces = new aiFace[1];
        lines_only.mFaces[0].mNumIndices = 2;
        lines_only.mFaces[0].mIndices = new unsigned int[2]{0, 1};
        Mesh m = LoadMeshFromAssimp(&lines_only);
        CHECK(m.vertexCount == 0);
        CHECK(m.triangleCount == 0);
        CHECK(m.vertices == nullptr);
    }
    {
        aiMesh textured;
        textured.mNumVertices = 3;
        textured.mVertices = new aiVector3D[3]{
            aiVector3D(0, 0, 0),
            aiVector3D(1, 0, 0),
            aiVector3D(0, 1, 0),
        };
        textured.mNormals = new aiVector3D[3]{
            aiVector3D(0, 0, 1),
            aiVector3D(0, 0, 1),
            aiVector3D(0, 0, 1),
        };
        textured.mTextureCoords[0] = new aiVector3D[3]{
            aiVector3D(0.0F, 0.0F, 0.0F),
            aiVector3D(1.0F, 0.0F, 0.0F),
            aiVector3D(0.0F, 1.0F, 0.0F),
        };
        textured.mNumUVComponents[0] = 2;
        textured.mNumFaces = 1;
        textured.mFaces = new aiFace[1];
        textured.mFaces[0].mNumIndices = 3;
        textured.mFaces[0].mIndices = new unsigned int[3]{0, 1, 2};

        std::vector<Mesh> cleanup{LoadMeshFromAssimp(&textured)};
        ScopedCpuMeshes guard{cleanup};
        const Mesh& m = cleanup[0];
        REQUIRE(m.vertexCount == 3);
        REQUIRE(m.triangleCount == 1);
        REQUIRE(m.normals != nullptr);
        REQUIRE(m.texcoords != nullptr);
        CHECK(m.normals[2] == doctest::Approx(1.0));
        CHECK(m.texcoords[2] == doctest::Approx(1.0));
        CHECK(m.texcoords[5] == doctest::Approx(1.0));
    }
    {
        // 65536 vertices exceeds uint16_t to cover the warning path.
        aiMesh huge;
        huge.mNumVertices = 65536;
        huge.mVertices = new aiVector3D[65536]();
        huge.mVertices[1] = aiVector3D(1, 0, 0);
        huge.mVertices[2] = aiVector3D(0, 1, 0);
        huge.mNumFaces = 1;
        huge.mFaces = new aiFace[1];
        huge.mFaces[0].mNumIndices = 3;
        huge.mFaces[0].mIndices = new unsigned int[3]{0, 1, 2};

        std::vector<Mesh> cleanup{LoadMeshFromAssimp(&huge)};
        ScopedCpuMeshes guard{cleanup};
        CHECK(cleanup[0].vertexCount == 65536);
        CHECK(cleanup[0].triangleCount == 1);
    }
}

TEST_CASE("LoadSceneFromFile: ASCII and binary STL meshes") {
    TempDir dir("urdf_import_stl");

    {
        const std::filesystem::path ascii_stl = dir.path / "tri.stl";
        {
            std::ofstream out(ascii_stl);
            out << "solid tri\n"
                << "facet normal 0 0 1\n"
                << " outer loop\n"
                << "  vertex 0 0 0\n"
                << "  vertex 1 0 0\n"
                << "  vertex 0 1 0\n"
                << " endloop\n"
                << "endfacet\n"
                << "endsolid tri\n";
        }
        ImportedScene scene = LoadSceneFromFile(ascii_stl.string(), /*load_materials=*/true);
        ScopedCpuMeshes cleanup{scene.meshes};
        REQUIRE(scene.meshes.size() == 1);
        CHECK(scene.meshes[0].triangleCount == 1);
        CHECK(scene.meshes[0].normals != nullptr);
        CHECK_FALSE(scene.has_embedded_materials);
    }

    {
        const std::filesystem::path bin_stl = dir.path / "quad_bin.stl";
        writeBinaryStlQuad(bin_stl);
        ImportedScene scene = LoadSceneFromFile(bin_stl.string(), /*load_materials=*/true);
        ScopedCpuMeshes cleanup{scene.meshes};
        REQUIRE(scene.meshes.size() == 1);
        CHECK(scene.meshes[0].triangleCount == 2);
        CHECK_FALSE(scene.has_embedded_materials);

        float max_x = -1e9F;
        for (int i = 0; i < scene.meshes[0].vertexCount; ++i) {
            max_x = std::max(max_x, scene.meshes[0].vertices[i * 3]);
        }
        CHECK(max_x == doctest::Approx(2.0));
    }
}

TEST_CASE("LoadSceneFromFile: COLLADA (.dae) with scale, quad polylist, and embedded material") {
    TempDir dir("urdf_import_dae");
    const std::filesystem::path dae_path = dir.path / "scaled_quad.dae";
    writeScaledColoredCollada(dae_path);

    ImportedScene scene = LoadSceneFromFile(dae_path.string(), /*load_materials=*/true);
    ScopedCpuMeshes cleanup{scene.meshes};
    REQUIRE(scene.meshes.size() == 1);
    CHECK(scene.meshes[0].triangleCount == 2);
    CHECK(scene.has_embedded_materials);

    float max_x = 0.0F;
    float max_y = 0.0F;
    float max_z = 0.0F;
    for (int i = 0; i < scene.meshes[0].vertexCount; ++i) {
        max_x = std::max(max_x, scene.meshes[0].vertices[i * 3 + 0]);
        max_y = std::max(max_y, scene.meshes[0].vertices[i * 3 + 1]);
        max_z = std::max(max_z, scene.meshes[0].vertices[i * 3 + 2]);
    }
    CHECK(max_x == doctest::Approx(2.0).epsilon(1e-4));
    CHECK(max_y == doctest::Approx(3.0).epsilon(1e-4));
    CHECK(max_z == doctest::Approx(4.0).epsilon(1e-4));

    bool found_blue = false;
    for (const auto& mat : scene.materials) {
        if (mat.has_diffuse_color && std::fabs(mat.diffuse_color.x - 0.2F) < 1e-3F &&
            std::fabs(mat.diffuse_color.y - 0.6F) < 1e-3F &&
            std::fabs(mat.diffuse_color.z - 0.9F) < 1e-3F) {
            found_blue = true;
        }
    }
    CHECK(found_blue);
}

TEST_CASE(
    "LoadSceneFromFile: OBJ texture path normalization (file://, backslash, basename fallback, "
    "missing) and pentagon") {
    TempDir dir("urdf_import_texpaths");
    std::error_code ec;
    REQUIRE(std::filesystem::create_directories(dir.path / "sub", ec));
    REQUIRE(std::filesystem::create_directories(dir.path / "uri_only", ec));
    const std::filesystem::path uri_path = dir.path / "uri_only" / "uri_albedo.png";
    const std::filesystem::path fallback_path = dir.path / "fallback_albedo.png";
    const std::filesystem::path nested_path = dir.path / "sub" / "nested.png";
    writeSolidPng(uri_path, 4, 4, Color{200, 50, 50, 255});
    writeSolidPng(fallback_path, 4, 4, Color{50, 50, 200, 255});
    writeSolidPng(nested_path, 4, 4, Color{50, 200, 50, 255});

    const std::filesystem::path mtl_path = dir.path / "paths.mtl";
    const std::filesystem::path obj_path = dir.path / "paths.obj";
    {
        std::ofstream mtl(mtl_path);
        mtl << "newmtl mat_file_uri\n"
            << "Kd 0.0 0.0 0.0\n"
            << "map_Kd file://" << uri_path.generic_string() << "\n"
            << "newmtl mat_backslash\n"
            << "Kd 1.0 1.0 1.0\n"
            << "map_Kd sub\\nested.png\n"
            << "newmtl mat_fallback\n"
            << "Kd 1.0 1.0 1.0\n"
            << "map_Kd /nonexistent/old_machine/dir/fallback_albedo.png\n"
            << "newmtl mat_missing\n"
            << "Kd 0.3 0.4 0.5\n"
            << "map_Kd missing_everywhere_texture.png\n";
    }
    {
        std::ofstream obj(obj_path);
        obj << "mtllib paths.mtl\n"
            << "v 0 0 0\n"
            << "v 1 0 0\n"
            << "v 1.2 0.7 0\n"
            << "v 0.5 1.2 0\n"
            << "v -0.2 0.7 0\n"
            << "vt 0 0\n"
            << "vt 1 0\n"
            << "vt 1 1\n"
            << "vt 0.5 1\n"
            << "vt 0 1\n"
            << "usemtl mat_file_uri\n"
            << "f 1/1 2/2 3/3 4/4 5/5\n"
            << "usemtl mat_backslash\n"
            << "f 1/1 2/2 3/3\n"
            << "usemtl mat_fallback\n"
            << "f 1/1 2/2 3/3\n"
            << "usemtl mat_missing\n"
            << "f 1/1 2/2 3/3\n";
    }

    ImportedScene scene = LoadSceneFromFile(obj_path.string(), /*load_materials=*/true);
    ScopedCpuMeshes cleanup{scene.meshes};
    CHECK(scene.has_embedded_materials);
    REQUIRE(scene.meshes.size() == 4);

    int total_tris = 0;
    for (const Mesh& m : scene.meshes) {
        total_tris += m.triangleCount;
    }
    // Pentagon (3 tris) + 3 triangles = 6 triangles.
    CHECK(total_tris == 6);

    bool found_uri = false;
    bool found_fallback = false;
    bool found_nested = false;
    bool found_missing_color = false;
    const std::filesystem::path expected_uri = uri_path.lexically_normal();
    const std::filesystem::path expected_fallback = fallback_path.lexically_normal();
    const std::filesystem::path expected_nested = nested_path.lexically_normal();
    for (const auto& mat : scene.materials) {
        if (!mat.texture_path.empty()) {
            const std::filesystem::path resolved =
                std::filesystem::path(mat.texture_path).lexically_normal();
            if (resolved == expected_uri) found_uri = true;
            if (resolved == expected_fallback) found_fallback = true;
            if (resolved == expected_nested) found_nested = true;
        } else if (mat.has_diffuse_color && std::fabs(mat.diffuse_color.x - 0.3F) < 1e-3F &&
                   std::fabs(mat.diffuse_color.y - 0.4F) < 1e-3F &&
                   std::fabs(mat.diffuse_color.z - 0.5F) < 1e-3F) {
            found_missing_color = true;
        }
    }
    CHECK(found_uri);
    CHECK(found_fallback);
    CHECK(found_nested);
    CHECK(found_missing_color);
}

TEST_CASE("LoadSceneFromFile: empty, corrupt, and unsupported files return empty scene") {
    TempDir dir("urdf_import_invalid");

    const std::filesystem::path empty_obj = dir.path / "empty.obj";
    const std::filesystem::path bad_dae = dir.path / "corrupt.dae";
    const std::filesystem::path bad_stl = dir.path / "corrupt.stl";
    const std::filesystem::path unsupported = dir.path / "mesh.unsupported_ext";

    {
        std::ofstream out(empty_obj);
    }
    {
        std::ofstream out(bad_dae);
        out << "<COLLADA><unclosed_tag";
    }
    {
        std::ofstream out(bad_stl, std::ios::binary);
        out << "not_a_valid_stl";
    }
    {
        std::ofstream out(unsupported);
        out << "random unsupported mesh format data";
    }

    for (const auto& p : {empty_obj, bad_dae, bad_stl, unsupported}) {
        ImportedScene scene = LoadSceneFromFile(p.string(), /*load_materials=*/true);
        ScopedCpuMeshes cleanup{scene.meshes};
        CHECK(scene.meshes.empty());
        CHECK(scene.materials.empty());
        CHECK_FALSE(scene.has_embedded_materials);
    }
}

TEST_CASE("GenMeshCenteredCylinder: slices < 3 returns empty mesh") {
    for (int bad_slices : {-1, 0, 2}) {
        Mesh m = GenMeshCenteredCylinder(0.5F, 1.0F, bad_slices);
        CHECK(m.vertexCount == 0);
        CHECK(m.triangleCount == 0);
        CHECK(m.vertices == nullptr);
    }
}

TEST_CASE(
    "GPU import: GenMeshCenteredCylinder, LoadModelFromFile, textures, and OwnedModel lifecycle") {
    HiddenGlContext gl;
    if (!gl.open) {
        const char* req_gl = std::getenv("URDF_EDITOR_REQUIRE_GL");
        if (req_gl != nullptr && req_gl[0] != '\0' && std::string(req_gl) != "0") {
            FAIL("OpenGL required (URDF_EDITOR_REQUIRE_GL=1): " << gl.error);
        }
        MESSAGE("Skipping GPU import assertions: " << gl.error);
        return;
    }

    TempDir dir("urdf_import_gpu");

    // Inner scope ensures all GPU meshes/models/textures unload before ~HiddenGlContext().
    {
        ScopedGpuMesh scoped_cyl(GenMeshCenteredCylinder(0.25F, 1.0F, 16));
        const Mesh& cyl = scoped_cyl.mesh;
        REQUIRE(cyl.vertexCount > 0);
        REQUIRE(cyl.triangleCount > 0);
        REQUIRE(cyl.vertices != nullptr);
        REQUIRE(cyl.normals != nullptr);
        REQUIRE(cyl.texcoords != nullptr);
        CHECK(cyl.vaoId != 0);

        float min_x = 1e9F;
        float max_x = -1e9F;
        float min_z = 1e9F;
        float max_z = -1e9F;
        for (int i = 0; i < cyl.vertexCount; ++i) {
            min_x = std::min(min_x, cyl.vertices[i * 3 + 0]);
            max_x = std::max(max_x, cyl.vertices[i * 3 + 0]);
            min_z = std::min(min_z, cyl.vertices[i * 3 + 2]);
            max_z = std::max(max_z, cyl.vertices[i * 3 + 2]);
        }
        CHECK(min_x == doctest::Approx(-0.25).epsilon(1e-3));
        CHECK(max_x == doctest::Approx(0.25).epsilon(1e-3));
        CHECK(min_z == doctest::Approx(-0.5).epsilon(1e-3));
        CHECK(max_z == doctest::Approx(0.5).epsilon(1e-3));

        const std::filesystem::path tex_path = dir.path / "albedo.png";
        writeSolidPng(tex_path, 4, 4, Color{20, 200, 80, 255});

        const std::filesystem::path mtl_path = dir.path / "gpu_test.mtl";
        const std::filesystem::path obj_path = dir.path / "gpu_test.obj";
        {
            std::ofstream mtl(mtl_path);
            mtl << "newmtl solid_red\n"
                << "Kd 0.9 0.1 0.1\n"
                << "newmtl textured_mat\n"
                << "Kd 0.0 0.0 0.0\n"
                << "map_Kd albedo.png\n";
        }
        {
            std::ofstream obj(obj_path);
            obj << "mtllib gpu_test.mtl\n"
                << "v 0 0 0\n"
                << "v 1 0 0\n"
                << "v 0 1 0\n"
                << "vt 0 0\n"
                << "vt 1 0\n"
                << "vt 0 1\n"
                << "usemtl solid_red\n"
                << "f 1/1 2/2 3/3\n"
                << "usemtl textured_mat\n"
                << "f 1/1 2/2 3/3\n";
        }

        OwnedModel owned = LoadModelFromFile(obj_path.string(), /*load_materials=*/true);
        CHECK(owned.hasEmbeddedMaterials());
        REQUIRE(owned->meshCount == 2);
        REQUIRE(owned->meshes != nullptr);
        REQUIRE(owned->meshMaterial != nullptr);
        REQUIRE(owned.raw().materialCount >= 2);
        REQUIRE(owned.owned_textures.size() == 1);
        CHECK(owned.owned_textures[0].id != 0);
        CHECK(owned.owned_textures[0].width == 4);
        CHECK(owned.owned_textures[0].height == 4);
        CHECK(owned.embedded_diffuse_maps.size() == static_cast<size_t>(owned->materialCount));
        for (int i = 0; i < owned->meshCount; ++i) {
            CHECK(owned->meshes[i].vaoId != 0);
            CHECK(owned->meshMaterial[i] >= 0);
            CHECK(owned->meshMaterial[i] < owned->materialCount);
        }

        OwnedModel moved(std::move(owned));
        CHECK(owned->meshCount == 0);
        CHECK(owned.owned_textures.empty());
        CHECK(moved->meshCount == 2);
        CHECK(moved.owned_textures.size() == 1);

        OwnedModel assigned;
        assigned = std::move(moved);
        CHECK(moved->meshCount == 0);
        CHECK(assigned->meshCount == 2);
        CHECK(assigned.owned_textures.size() == 1);

        assigned.reset();
        CHECK(assigned->meshCount == 0);
        CHECK(assigned.owned_textures.empty());
        CHECK_FALSE(assigned.hasEmbeddedMaterials());
        assigned.reset();

        OwnedModel geom_only = LoadModelFromFile(obj_path.string(), /*load_materials=*/false);
        CHECK_FALSE(geom_only.hasEmbeddedMaterials());
        REQUIRE(geom_only->meshCount == 2);
        REQUIRE(geom_only->meshMaterial != nullptr);
        CHECK(geom_only->materialCount == 1);
        CHECK(geom_only.owned_textures.empty());
        CHECK(geom_only->meshMaterial[0] == 0);
        CHECK(geom_only->meshMaterial[1] == 0);

        const std::filesystem::path dae_path = dir.path / "textured.dae";
        writeTexturedCollada(dae_path, "file://" + tex_path.string());
        OwnedModel dae_model = LoadModelFromFile(dae_path.string(), /*load_materials=*/true);
        CHECK(dae_model.hasEmbeddedMaterials());
        CHECK(dae_model->meshCount == 1);
        CHECK(dae_model.owned_textures.size() == 1);

        OwnedModel missing = LoadModelFromFile("/nonexistent/path/missing.obj", true);
        CHECK(missing->meshCount == 0);
        CHECK(missing->materialCount == 1);
        CHECK(missing.owned_textures.empty());
        CHECK_FALSE(missing.hasEmbeddedMaterials());
    }
}
