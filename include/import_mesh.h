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
//   radius: Radius of the cylinder's circular cross-section in meters.
//   height: Extent along the Z axis in meters.
//   slices: Number of radial segments.
//
// Returns:
//   CPU-side raylib Mesh ready for UploadMesh() or CPU bounds analysis.
Mesh GenMeshCenteredCylinder(float radius, float height, int slices);

// Converts one Assimp mesh into raylib's CPU-side mesh representation.
//
// Args:
//   mesh: Non-null Assimp mesh to convert.
//
// Returns:
//   Raylib Mesh with heap-allocated vertex/normal/texcoord/index buffers.
Mesh LoadMeshFromAssimp(const aiMesh* mesh);

// Imports all meshes and, when load_materials is true, embedded material/texture metadata.
//
// Args:
//   filename: Path to a mesh asset supported by Assimp (e.g. .stl, .obj, .dae).
//   load_materials: Whether to extract per-material diffuse colors and texture references.
//
// Returns:
//   CPU-side meshes, material indices, and extracted material data.
ImportedScene LoadSceneFromFile(const std::string& filename, bool load_materials = true);

// Imports every mesh (geometry only, no materials or textures) from a supported model file.
//
// Args:
//   filename: Path to a mesh asset supported by Assimp.
//
// Returns:
//   Vector of CPU-side raylib meshes.
std::vector<Mesh> LoadMeshesFromFile(const std::string& filename);

// Imports a model file, optionally loading embedded materials/textures onto its submeshes.
//
// Args:
//   filename: Path to a mesh asset supported by Assimp.
//   load_materials: Whether to load embedded colors/textures and tag the model with
//     kEmbeddedMaterialFlag.
//
// Returns:
//   GPU-uploaded raylib Model. Release visuals owned by a Robot via Robot::unloadVisualModel().
Model LoadModelFromFile(const std::string& filename, bool load_materials = true);

// Releases imported diffuse GPU textures owned by model (when tagged with kEmbeddedMaterialFlag),
// unloads the raylib Model without freeing any shared shader, and zeroes model.
// For visuals owned by a Robot, prefer Robot::unloadVisualModel() so backed-up embedded materials
// are restored and borrowed URDF textures are detached first.
void UnloadModelWithImportedTextures(Model& model);

#endif  // IMPORT_MESH_H
