#include <assimp/config.h>
#include <assimp/postprocess.h>
#include <external/par_shapes.h>
#include <import_mesh.h>
#include <raymath.h>

#include <assimp/Importer.hpp>
#include <limits>
#include <loguru.hpp>

::Mesh GenMeshCenteredCylinder(float radius, float height, int slices) {
    ::Mesh mesh = {0};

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
    Mesh result = {0};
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

std::vector<Mesh> LoadMeshesFromFile(const std::string& filename) {
    Assimp::Importer importer;
    // Raylib stores 16-bit mesh indices, so split large meshes to stay within uint16 bounds.
    importer.SetPropertyInteger(AI_CONFIG_PP_SLM_VERTEX_LIMIT,
                                std::numeric_limits<unsigned short>::max());
    // Strip degenerate point and line primitives so every remaining face is a triangle.
    importer.SetPropertyInteger(AI_CONFIG_PP_SBP_REMOVE,
                                aiPrimitiveType_POINT | aiPrimitiveType_LINE);

    const unsigned int flags = aiProcess_Triangulate | aiProcess_PreTransformVertices |
                               aiProcess_GenSmoothNormals | aiProcess_SortByPType |
                               aiProcess_SplitLargeMeshes;
    const aiScene* scene = importer.ReadFile(filename, flags);

    if (!scene || scene->mFlags & AI_SCENE_FLAGS_INCOMPLETE || !scene->mRootNode) {
        LOG_F(WARNING, "Failed to load mesh file '%s': %s", filename.c_str(),
              importer.GetErrorString());
        return {};
    }

    LOG_F(1, "Loaded mesh file '%s' with %d meshes", filename.c_str(), scene->mNumMeshes);

    std::vector<Mesh> meshes;
    for (unsigned int i = 0; i < scene->mNumMeshes; i++) {
        Mesh converted = LoadMeshFromAssimp(scene->mMeshes[i]);
        if (converted.vertexCount > 0 && converted.triangleCount > 0) {
            meshes.push_back(converted);
        }
    }

    importer.FreeScene();
    return meshes;
}

Model LoadModelFromFile(const std::string& filename) {
    Model model = {};
    model.transform = MatrixIdentity();
    std::vector<Mesh> meshes = LoadMeshesFromFile(filename);
    model.meshCount = static_cast<int>(meshes.size());
    if (model.meshCount > 0) {
        model.meshes = (Mesh*)RL_MALLOC(model.meshCount * sizeof(Mesh));
        for (size_t i = 0; i < meshes.size(); i++) {
            model.meshes[i] = meshes[i];
            UploadMesh(&model.meshes[i], false);
        }

        // Every imported submesh initially uses the one default material slot.
        model.meshMaterial = (int*)RL_MALLOC(model.meshCount * sizeof(int));
        for (int i = 0; i < model.meshCount; i++) {
            model.meshMaterial[i] = 0;
        }
    }

    model.materialCount = 1;
    model.materials = (Material*)RL_MALLOC(sizeof(Material));
    model.materials[0] = LoadMaterialDefault();

    return model;
}
