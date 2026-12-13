#ifndef IMPORT_MESH_H
#define IMPORT_MESH_H

#include <assimp/scene.h>
#include <raylib.h>

#include <string>
#include <vector>

// Sentinel stored in Model::materials[0].params[0] when a loaded mesh carries embedded materials.
constexpr float kEmbeddedMaterialFlag = 1.0F;

// CPU-side material attributes extracted from an imported mesh file (e.g. .dae / .obj).
struct ImportedMaterialData {
    Vector4 diffuse_color{0.5F, 0.5F, 0.5F, 1.0F};
    bool has_diffuse_color = false;
    // Resolved path to an external diffuse texture on disk, if present.
    std::string texture_path;
    // Optional embedded texture payload (compressed bytes when embedded_height == 0,
    // or RGBA8 pixel data when embedded_width > 0 && embedded_height > 0).
    std::vector<unsigned char> embedded_bytes;
    std::string embedded_ext;
    int embedded_width = 0;
    int embedded_height = 0;
};

// CPU-side meshes and per-submesh materials extracted from a model file via Assimp.
struct ImportedScene {
    std::vector<Mesh> meshes;
    std::vector<int> mesh_material_indices;
    std::vector<ImportedMaterialData> materials;
    bool has_embedded_materials = false;
};

// Generates a closed cylinder centered at the origin.
//
// Args:
//   radius: Radius of the cylinder's circular cross-section.
//   height: Extent along the Z axis.
//   slices: Number of radial segments.
Mesh GenMeshCenteredCylinder(float radius, float height, int slices);

// Converts one Assimp mesh into raylib's mesh representation.
Mesh LoadMeshFromAssimp(const aiMesh* mesh);

// Imports all meshes and, when load_materials is true, embedded material/texture metadata.
ImportedScene LoadSceneFromFile(const std::string& filename, bool load_materials = true);

// Imports every mesh (geometry only, no materials or textures) from a supported model file.
std::vector<Mesh> LoadMeshesFromFile(const std::string& filename);

// Imports a model file, optionally loading embedded materials/textures onto its submeshes.
Model LoadModelFromFile(const std::string& filename, bool load_materials = true);

// Unloads any non-default diffuse GPU textures currently bound to model (e.g. imported mesh
// textures) and then calls raylib's UnloadModel(), without unloading the shared shader.
// Call Robot::restoreModelMaterials(model) first if model may reference shared URDF textures.
void UnloadModelWithImportedTextures(Model& model);

#endif  // IMPORT_MESH_H
