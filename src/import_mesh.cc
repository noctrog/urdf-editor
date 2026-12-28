#include <assimp/config.h>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include <external/par_shapes.h>
#include <import_mesh.h>
#include <raymath.h>
#include <rlgl.h>

#include <algorithm>
#include <assimp/Importer.hpp>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <limits>
#include <loguru.hpp>

::Mesh GenMeshCenteredCylinder(float radius, float height, int slices) {
    ::Mesh mesh{};

    if (slices >= 3) {
        // par_shapes creates a unit cylinder along Z; scale it to the requested
        // radius and height before converting its coordinates for this editor.
        par_shapes_mesh* cylinder = par_shapes_create_cylinder(slices, 8);
        par_shapes_scale(cylinder, radius, radius, height);

        // Center the side surface so both caps share the geometry origin.
        par_shapes_translate(cylinder, 0, 0, -height / 2.0F);

        // Add a cap at the positive local Z end of the source geometry.
        float center_top[] = {0, 0, height / 2};
        float normal_top[] = {0, 0, 1};
        par_shapes_mesh* cap_top = par_shapes_create_disk(radius, slices, center_top, normal_top);
        cap_top->tcoords = PAR_MALLOC(float, 2 * cap_top->npoints);
        for (int i = 0; i < 2 * cap_top->npoints; i++) cap_top->tcoords[i] = 0.0F;

        // Flip and translate the second cap to close the negative end.
        float center_bot[] = {0, 0, 0};
        float normal_bot[] = {0, 0, 1};
        par_shapes_mesh* cap_bottom =
            par_shapes_create_disk(radius, slices, center_bot, normal_bot);
        float x_vec[] = {1, 0, 0};
        par_shapes_rotate(cap_bottom, -PI, x_vec);
        par_shapes_translate(cap_bottom, 0, 0, -height / 2.0F);
        cap_bottom->tcoords = PAR_MALLOC(float, 2 * cap_bottom->npoints);
        for (int i = 0; i < 2 * cap_bottom->npoints; i++) cap_bottom->tcoords[i] = 0.95F;

        // Merge before allocating raylib buffers so all triangles share one mesh.
        par_shapes_merge_and_free(cylinder, cap_top);
        par_shapes_merge_and_free(cylinder, cap_bottom);

        mesh.vertices = (float*)RL_MALLOC(cylinder->ntriangles * 3 * 3 * sizeof(float));
        mesh.texcoords = (float*)RL_MALLOC(cylinder->ntriangles * 3 * 2 * sizeof(float));
        mesh.normals = (float*)RL_MALLOC(cylinder->ntriangles * 3 * 3 * sizeof(float));

        mesh.vertexCount = cylinder->ntriangles * 3;
        mesh.triangleCount = cylinder->ntriangles;

        for (int k = 0; k < mesh.vertexCount; k++) {
            mesh.vertices[k * 3] = cylinder->points[cylinder->triangles[k] * 3];
            mesh.vertices[k * 3 + 1] = cylinder->points[cylinder->triangles[k] * 3 + 1];
            mesh.vertices[k * 3 + 2] = cylinder->points[cylinder->triangles[k] * 3 + 2];

            mesh.normals[k * 3] = cylinder->normals[cylinder->triangles[k] * 3];
            mesh.normals[k * 3 + 1] = cylinder->normals[cylinder->triangles[k] * 3 + 1];
            mesh.normals[k * 3 + 2] = cylinder->normals[cylinder->triangles[k] * 3 + 2];

            mesh.texcoords[k * 2] = cylinder->tcoords[cylinder->triangles[k] * 2];
            mesh.texcoords[k * 2 + 1] = cylinder->tcoords[cylinder->triangles[k] * 2 + 1];
        }

        par_shapes_free_mesh(cylinder);

        // Upload once because generated primitive topology does not change in place.
        UploadMesh(&mesh, false);
    } else
        LOG_F(WARNING, "MESH: Failed to generate mesh: cylinder");

    return mesh;
}

Mesh LoadMeshFromAssimp(const aiMesh* mesh) {
    Mesh result{};
    if (!mesh || mesh->mNumVertices == 0) {
        return result;
    }

    unsigned int triangle_count = 0;
    for (unsigned int i = 0; i < mesh->mNumFaces; i++) {
        if (mesh->mFaces[i].mNumIndices == 3) {
            triangle_count++;
        }
    }
    if (triangle_count == 0) {
        return result;
    }

    if (mesh->mNumVertices >
        static_cast<unsigned int>(std::numeric_limits<unsigned short>::max())) {
        LOG_F(WARNING, "Mesh vertex count (%u) exceeds 16-bit index limit; indices may truncate",
              mesh->mNumVertices);
    }

    result.vertexCount = static_cast<int>(mesh->mNumVertices);
    result.vertices = (float*)RL_MALLOC(result.vertexCount * 3 * sizeof(float));
    result.triangleCount = static_cast<int>(triangle_count);
    result.indices = (unsigned short*)RL_MALLOC(result.triangleCount * 3 * sizeof(unsigned short));

    memcpy(result.vertices, mesh->mVertices, result.vertexCount * 3 * sizeof(float));

    if (mesh->HasNormals()) {
        result.normals = (float*)RL_MALLOC(result.vertexCount * 3 * sizeof(float));
        memcpy(result.normals, mesh->mNormals, result.vertexCount * 3 * sizeof(float));
    }

    if (mesh->HasTextureCoords(0)) {
        result.texcoords = (float*)RL_MALLOC(result.vertexCount * 2 * sizeof(float));
        for (unsigned int i = 0; i < mesh->mNumVertices; i++) {
            result.texcoords[i * 2] = mesh->mTextureCoords[0][i].x;
            result.texcoords[i * 2 + 1] = mesh->mTextureCoords[0][i].y;
        }
    }

    // raylib stores mesh indices as 16-bit values, unlike Assimp's 32-bit indices.
    int tri_idx = 0;
    for (unsigned int i = 0; i < mesh->mNumFaces; i++) {
        const aiFace* face = &mesh->mFaces[i];
        if (face->mNumIndices != 3) continue;
        for (int j = 0; j < 3; j++) {
            result.indices[tri_idx * 3 + j] = static_cast<unsigned short>(face->mIndices[j]);
        }
        tri_idx++;
    }

    return result;
}

namespace {

// Extracts an embedded or file-backed diffuse/base-color texture reference from mat into out.
// Returns true if a usable texture payload or existing file path was found.
bool extractDiffuseTexture(const aiScene* scene, const aiMaterial* mat,
                           const std::filesystem::path& mesh_dir, ImportedMaterialData& out) {
    aiString tex_path;
    if (mat->GetTexture(aiTextureType_DIFFUSE, 0, &tex_path) != AI_SUCCESS &&
        mat->GetTexture(aiTextureType_BASE_COLOR, 0, &tex_path) != AI_SUCCESS) {
        return false;
    }
    if (tex_path.length == 0) return false;

    if (const aiTexture* embedded = scene->GetEmbeddedTexture(tex_path.C_Str())) {
        if (embedded->mHeight == 0 && embedded->mWidth > 0 && embedded->pcData != nullptr) {
            const auto* bytes = reinterpret_cast<const unsigned char*>(embedded->pcData);
            out.embedded_bytes.assign(bytes, bytes + embedded->mWidth);
            const void* nul =
                std::memchr(embedded->achFormatHint, '\0', sizeof(embedded->achFormatHint));
            const size_t hint_len =
                nul ? static_cast<size_t>(static_cast<const char*>(nul) - embedded->achFormatHint)
                    : sizeof(embedded->achFormatHint);
            if (hint_len > 0) {
                std::string hint(embedded->achFormatHint, hint_len);
                out.embedded_ext = hint[0] == '.' ? std::move(hint) : ("." + hint);
            } else {
                out.embedded_ext = ".png";
            }
            return true;
        }
        if (embedded->mWidth > 0 && embedded->mHeight > 0 && embedded->pcData != nullptr) {
            const size_t pixel_count =
                static_cast<size_t>(embedded->mWidth) * static_cast<size_t>(embedded->mHeight);
            out.embedded_bytes.resize(pixel_count * 4);
            for (size_t p = 0; p < pixel_count; ++p) {
                const aiTexel& px = embedded->pcData[p];
                out.embedded_bytes[p * 4 + 0] = px.r;
                out.embedded_bytes[p * 4 + 1] = px.g;
                out.embedded_bytes[p * 4 + 2] = px.b;
                out.embedded_bytes[p * 4 + 3] = px.a;
            }
            out.embedded_width = static_cast<int>(embedded->mWidth);
            out.embedded_height = static_cast<int>(embedded->mHeight);
            return true;
        }
        return false;
    }

    std::string raw_path(tex_path.C_Str());
    constexpr const char* kFileScheme = "file://";
    if (raw_path.rfind(kFileScheme, 0) == 0) {
        raw_path.erase(0, std::strlen(kFileScheme));
    }
    std::replace(raw_path.begin(), raw_path.end(), '\\', '/');
    std::filesystem::path candidate(raw_path);
    std::error_code ec;
    if (!candidate.is_absolute()) {
        candidate = mesh_dir / candidate;
    }
    if (std::filesystem::is_regular_file(candidate, ec)) {
        out.texture_path = candidate.lexically_normal().string();
        return true;
    }
    // Fall back to looking up just the texture basename alongside the mesh file.
    const std::filesystem::path beside = mesh_dir / std::filesystem::path(raw_path).filename();
    ec.clear();
    if (std::filesystem::is_regular_file(beside, ec)) {
        out.texture_path = beside.lexically_normal().string();
        return true;
    }
    return false;
}

// Uploads the diffuse texture described by mat to the GPU, returning an empty Texture2D if none.
Texture2D loadImportedTexture(const ImportedMaterialData& mat) {
    if (!mat.texture_path.empty()) {
        return LoadTexture(mat.texture_path.c_str());
    }
    if (!mat.embedded_bytes.empty()) {
        if (mat.embedded_width > 0 && mat.embedded_height > 0) {
            Image img{};
            img.data = RL_MALLOC(mat.embedded_bytes.size());
            if (img.data == nullptr) return Texture2D{};
            std::memcpy(img.data, mat.embedded_bytes.data(), mat.embedded_bytes.size());
            img.width = mat.embedded_width;
            img.height = mat.embedded_height;
            img.mipmaps = 1;
            img.format = PIXELFORMAT_UNCOMPRESSED_R8G8B8A8;
            Texture2D tex = LoadTextureFromImage(img);
            UnloadImage(img);
            return tex;
        }
        Image img = LoadImageFromMemory(mat.embedded_ext.c_str(), mat.embedded_bytes.data(),
                                        static_cast<int>(mat.embedded_bytes.size()));
        if (img.data != nullptr) {
            Texture2D tex = LoadTextureFromImage(img);
            UnloadImage(img);
            return tex;
        }
    }
    return Texture2D{};
}

}  // namespace

ImportedScene LoadSceneFromFile(const std::string& filename, bool load_materials) {
    ImportedScene out;
    Assimp::Importer importer;
    // Raylib stores 16-bit mesh indices, so split large meshes to stay within uint16 bounds.
    importer.SetPropertyInteger(AI_CONFIG_PP_SLM_VERTEX_LIMIT,
                                std::numeric_limits<unsigned short>::max());
    // Strip degenerate point and line primitives so every remaining face is a triangle.
    importer.SetPropertyInteger(AI_CONFIG_PP_SBP_REMOVE,
                                aiPrimitiveType_POINT | aiPrimitiveType_LINE);

    const unsigned int flags = aiProcess_Triangulate | aiProcess_PreTransformVertices |
                               aiProcess_GenSmoothNormals | aiProcess_SortByPType |
                               aiProcess_SplitLargeMeshes | aiProcess_FlipUVs;
    const aiScene* scene = importer.ReadFile(filename, flags);

    if (!scene || scene->mFlags & AI_SCENE_FLAGS_INCOMPLETE || !scene->mRootNode) {
        LOG_F(WARNING, "Failed to load mesh file '%s': %s", filename.c_str(),
              importer.GetErrorString());
        return out;
    }

    LOG_F(1, "Loaded mesh file '%s' with %u meshes and %u materials", filename.c_str(),
          scene->mNumMeshes, scene->mNumMaterials);

    if (load_materials) {
        const std::filesystem::path mesh_dir = std::filesystem::path(filename).parent_path();
        out.materials.reserve(scene->mNumMaterials);
        for (unsigned int m = 0; m < scene->mNumMaterials; ++m) {
            const aiMaterial* ai_mat = scene->mMaterials[m];
            ImportedMaterialData mat_data;
            if (ai_mat) {
                const bool has_tex = extractDiffuseTexture(scene, ai_mat, mesh_dir, mat_data);

                aiString mat_name;
                const bool has_name = (ai_mat->Get(AI_MATKEY_NAME, mat_name) == AI_SUCCESS);
                const bool is_synthesized_default =
                    (!has_tex && has_name &&
                     std::strcmp(mat_name.C_Str(), AI_DEFAULT_MATERIAL_NAME) == 0);

                aiColor4D diffuse(0.5F, 0.5F, 0.5F, 1.0F);
                const bool got_diffuse =
                    !is_synthesized_default &&
                    (ai_mat->Get(AI_MATKEY_COLOR_DIFFUSE, diffuse) == AI_SUCCESS);

                float opacity = 1.0F;
                if (ai_mat->Get(AI_MATKEY_OPACITY, opacity) == AI_SUCCESS && opacity >= 0.0F &&
                    opacity < 1.0F) {
                    diffuse.a *= opacity;
                }

                if (got_diffuse) {
                    mat_data.diffuse_color = {
                        std::clamp(diffuse.r, 0.0F, 1.0F), std::clamp(diffuse.g, 0.0F, 1.0F),
                        std::clamp(diffuse.b, 0.0F, 1.0F), std::clamp(diffuse.a, 0.0F, 1.0F)};
                    mat_data.has_diffuse_color = true;
                }

                if (has_tex) {
                    // Collada/OBJ exports often leave diffuse black or unset when a texture drives
                    // albedo; fall back to white so the texture isn't multiplied to black.
                    const bool nearly_black = !got_diffuse || (mat_data.diffuse_color.x <= 1e-4F &&
                                                               mat_data.diffuse_color.y <= 1e-4F &&
                                                               mat_data.diffuse_color.z <= 1e-4F);
                    if (nearly_black) {
                        mat_data.diffuse_color = {1.0F, 1.0F, 1.0F,
                                                  std::clamp(diffuse.a, 0.0F, 1.0F)};
                    }
                    out.has_embedded_materials = true;
                } else if (mat_data.has_diffuse_color) {
                    out.has_embedded_materials = true;
                }
            }
            out.materials.push_back(std::move(mat_data));
        }
    }

    for (unsigned int i = 0; i < scene->mNumMeshes; i++) {
        Mesh converted = LoadMeshFromAssimp(scene->mMeshes[i]);
        if (converted.vertexCount > 0 && converted.triangleCount > 0) {
            out.meshes.push_back(converted);
            const int mat_idx =
                (!out.materials.empty() && scene->mMeshes[i]->mMaterialIndex < out.materials.size())
                    ? static_cast<int>(scene->mMeshes[i]->mMaterialIndex)
                    : 0;
            out.mesh_material_indices.push_back(mat_idx);
        }
    }

    return out;
}

std::vector<Mesh> LoadMeshesFromFile(const std::string& filename) {
    return LoadSceneFromFile(filename, /*load_materials=*/false).meshes;
}

bool LoadMeshBoundsFromFile(const std::string& filename, Vector3& min_out, Vector3& max_out) {
    Assimp::Importer importer;
    importer.SetPropertyInteger(AI_CONFIG_PP_SBP_REMOVE,
                                aiPrimitiveType_POINT | aiPrimitiveType_LINE);
    const unsigned int flags =
        aiProcess_Triangulate | aiProcess_PreTransformVertices | aiProcess_SortByPType;
    const aiScene* scene = importer.ReadFile(filename, flags);
    if (!scene || (scene->mFlags & AI_SCENE_FLAGS_INCOMPLETE) || !scene->mRootNode) {
        return false;
    }

    bool found = false;
    Vector3 mn{std::numeric_limits<float>::infinity(), std::numeric_limits<float>::infinity(),
               std::numeric_limits<float>::infinity()};
    Vector3 mx{-std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity(),
               -std::numeric_limits<float>::infinity()};
    for (unsigned int i = 0; i < scene->mNumMeshes; ++i) {
        const aiMesh* m = scene->mMeshes[i];
        if (!m || m->mNumVertices == 0 || m->mNumFaces == 0 || !m->mVertices) continue;
        bool has_tri = false;
        for (unsigned int f = 0; f < m->mNumFaces; ++f) {
            if (m->mFaces[f].mNumIndices == 3) {
                has_tri = true;
                break;
            }
        }
        if (!has_tri) continue;
        for (unsigned int v = 0; v < m->mNumVertices; ++v) {
            const aiVector3D& p = m->mVertices[v];
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            mn.x = std::min(mn.x, p.x);
            mn.y = std::min(mn.y, p.y);
            mn.z = std::min(mn.z, p.z);
            mx.x = std::max(mx.x, p.x);
            mx.y = std::max(mx.y, p.y);
            mx.z = std::max(mx.z, p.z);
            found = true;
        }
    }
    if (!found) return false;
    min_out = mn;
    max_out = mx;
    return true;
}

void OwnedModel::reset() noexcept {
    // Release only GPU textures allocated exclusively for this imported model (never borrowed
    // URDF material textures, shared visual shaders, or raylib's default white texture).
    const bool gl_ready = IsWindowReady();
    if (gl_ready) {
        const unsigned int default_tex_id = rlGetTextureIdDefault();
        for (const Texture2D& tex : owned_textures) {
            if (tex.id != 0 && tex.id != default_tex_id) {
                UnloadTexture(tex);
            }
        }
    }
    owned_textures.clear();
    embedded_diffuse_maps.clear();
    if (model.meshCount > 0 || model.materialCount > 0 || model.meshes != nullptr ||
        model.materials != nullptr || model.meshMaterial != nullptr || model.bones != nullptr ||
        model.bindPose != nullptr) {
        if (gl_ready) {
            UnloadModel(model);
        } else {
            // Free CPU buffers directly when no OpenGL context is active; raylib's UnloadMesh()
            // calls rlUnloadVertexArray() unconditionally once RLGL.ExtSupported.vao has been
            // latched by an earlier window, which segfaults Mesa/GLX after CloseWindow().
            if (model.meshes != nullptr) {
                for (int i = 0; i < model.meshCount; ++i) {
                    const Mesh& m = model.meshes[i];
                    RL_FREE(m.vboId);
                    RL_FREE(m.vertices);
                    RL_FREE(m.texcoords);
                    RL_FREE(m.normals);
                    RL_FREE(m.colors);
                    RL_FREE(m.tangents);
                    RL_FREE(m.texcoords2);
                    RL_FREE(m.indices);
                    RL_FREE(m.animVertices);
                    RL_FREE(m.animNormals);
                    RL_FREE(m.boneWeights);
                    RL_FREE(m.boneIds);
                    RL_FREE(m.boneMatrices);
                }
            }
            if (model.materials != nullptr) {
                for (int i = 0; i < model.materialCount; ++i) {
                    RL_FREE(model.materials[i].maps);
                }
            }
            RL_FREE(model.meshes);
            RL_FREE(model.materials);
            RL_FREE(model.meshMaterial);
            RL_FREE(model.bones);
            RL_FREE(model.bindPose);
        }
    }
    model = Model{};
}

OwnedModel LoadModelFromFile(const std::string& filename, bool load_materials) {
    Model model = {};
    model.transform = MatrixIdentity();
    ImportedScene scene = LoadSceneFromFile(filename, load_materials);
    model.meshCount = static_cast<int>(scene.meshes.size());

    const int mat_count =
        load_materials ? std::max(1, static_cast<int>(scene.materials.size())) : 1;
    model.materialCount = mat_count;
    model.materials = (Material*)RL_MALLOC(static_cast<size_t>(mat_count) * sizeof(Material));

    const bool has_embedded = load_materials && model.meshCount > 0 && scene.has_embedded_materials;
    std::vector<Texture2D> owned_textures;
    std::vector<MaterialMap> embedded_maps;
    if (has_embedded) {
        embedded_maps.reserve(static_cast<size_t>(mat_count));
    }

    for (int m = 0; m < mat_count; ++m) {
        model.materials[m] = LoadMaterialDefault();
        if (has_embedded && static_cast<size_t>(m) < scene.materials.size()) {
            const ImportedMaterialData& src = scene.materials[static_cast<size_t>(m)];
            model.materials[m].maps[MATERIAL_MAP_DIFFUSE].color =
                ColorFromNormalized(src.diffuse_color);
            Texture2D tex = loadImportedTexture(src);
            if (tex.id != 0) {
                model.materials[m].maps[MATERIAL_MAP_DIFFUSE].texture = tex;
                owned_textures.push_back(tex);
            }
        }
        if (has_embedded) {
            embedded_maps.push_back(model.materials[m].maps[MATERIAL_MAP_DIFFUSE]);
        }
    }

    if (model.meshCount > 0) {
        model.meshes = (Mesh*)RL_MALLOC(static_cast<size_t>(model.meshCount) * sizeof(Mesh));
        model.meshMaterial = (int*)RL_MALLOC(static_cast<size_t>(model.meshCount) * sizeof(int));
        for (size_t i = 0; i < scene.meshes.size(); i++) {
            model.meshes[i] = scene.meshes[i];
            UploadMesh(&model.meshes[i], false);
            const int mat_idx = (load_materials && i < scene.mesh_material_indices.size())
                                    ? scene.mesh_material_indices[i]
                                    : 0;
            model.meshMaterial[i] = std::clamp(mat_idx, 0, mat_count - 1);
        }
    }

    return OwnedModel(model, std::move(owned_textures), std::move(embedded_maps));
}
