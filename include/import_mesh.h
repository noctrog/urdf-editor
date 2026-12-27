#ifndef IMPORT_MESH_H
#define IMPORT_MESH_H

#include <raylib.h>

#include <string>
#include <utility>
#include <vector>

struct aiMesh;

// RAII wrapper for a raylib Model that explicitly owns any Assimp-imported GPU textures and
// retains its original embedded diffuse MaterialMaps (if any) without mutating shared shaders
// or borrowed URDF material textures on destruction.
struct OwnedModel {
    // Underlying raylib Model (meshes, materials, and local transform).
    Model model{};
    // GPU textures allocated exclusively by this model's Assimp import.
    std::vector<Texture2D> owned_textures;
    // Original per-material diffuse maps when loaded with embedded mesh materials (.dae/.obj).
    std::vector<MaterialMap> embedded_diffuse_maps;

    OwnedModel() = default;
    explicit OwnedModel(Model raw_model) : model(raw_model) {}
    OwnedModel(Model raw_model, std::vector<Texture2D> textures,
               std::vector<MaterialMap> embedded_maps)
        : model(raw_model),
          owned_textures(std::move(textures)),
          embedded_diffuse_maps(std::move(embedded_maps)) {}
    ~OwnedModel() { reset(); }

    OwnedModel(const OwnedModel&) = delete;
    OwnedModel& operator=(const OwnedModel&) = delete;

    OwnedModel(OwnedModel&& other) noexcept
        : model(other.model),
          owned_textures(std::move(other.owned_textures)),
          embedded_diffuse_maps(std::move(other.embedded_diffuse_maps)) {
        other.model = Model{};
    }

    OwnedModel& operator=(OwnedModel&& other) noexcept {
        if (this != &other) {
            reset();
            model = other.model;
            owned_textures = std::move(other.owned_textures);
            embedded_diffuse_maps = std::move(other.embedded_diffuse_maps);
            other.model = Model{};
        }
        return *this;
    }

    // Returns true if this model carries original embedded mesh materials.
    bool hasEmbeddedMaterials() const { return !embedded_diffuse_maps.empty(); }

    // Releases all owned GPU textures and the underlying raylib Model, then zeroes this slot.
    void reset() noexcept;

    // Accessors for the underlying raylib Model.
    Model& raw() { return model; }
    const Model& raw() const { return model; }
    Model* operator->() { return &model; }
    const Model* operator->() const { return &model; }
};

// CPU-side material attributes extracted from an imported mesh file (e.g. .dae / .obj).
struct ImportedMaterialData {
    // Normalized RGBA diffuse color in [0, 1].
    Vector4 diffuse_color{0.5F, 0.5F, 0.5F, 1.0F};
    // True if the mesh file explicitly defined a non-default diffuse color.
    bool has_diffuse_color = false;
    // Resolved path to an external diffuse texture on disk, if present.
    std::string texture_path;
    // Optional embedded texture payload (compressed bytes when embedded_height == 0,
    // or RGBA8 pixel data when embedded_width > 0 && embedded_height > 0).
    std::vector<unsigned char> embedded_bytes;
    // File extension hint with leading dot (e.g. ".png") when embedded_bytes is compressed.
    std::string embedded_ext;
    // Pixel dimensions when embedded_bytes holds uncompressed RGBA8 data (0 when compressed).
    int embedded_width = 0;
    int embedded_height = 0;
};

// CPU-side meshes and per-submesh materials extracted from a model file via Assimp.
struct ImportedScene {
    // CPU-side raylib meshes ready for GPU upload.
    std::vector<Mesh> meshes;
    // Per-mesh index into materials (parallel to meshes).
    std::vector<int> mesh_material_indices;
    // Extracted per-material attributes in Assimp material-index order.
    std::vector<ImportedMaterialData> materials;
    // True if at least one material specifies a diffuse color or texture.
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
//   Raylib Mesh uploaded to the active OpenGL context (empty Mesh if slices < 3).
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

// Computes the unscaled local-space axis-aligned bounding box of a mesh file via Assimp without
// generating smooth normals or allocating GPU/raylib vertex buffers.
//
// Args:
//   filename: Path to a mesh asset supported by Assimp.
//   min_out: Receives the minimum finite vertex corner when the function returns true.
//   max_out: Receives the maximum finite vertex corner when the function returns true.
//
// Returns:
//   True if at least one triangle mesh with finite vertices was parsed from filename.
bool LoadMeshBoundsFromFile(const std::string& filename, Vector3& min_out, Vector3& max_out);

// Imports a model file, optionally loading embedded materials/textures onto its submeshes.
//
// Args:
//   filename: Path to a mesh asset supported by Assimp.
//   load_materials: Whether to load embedded colors/textures and record them on the OwnedModel.
//
// Returns:
//   RAII OwnedModel managing the GPU-uploaded raylib Model and any imported textures.
OwnedModel LoadModelFromFile(const std::string& filename, bool load_materials = true);

#endif  // IMPORT_MESH_H
