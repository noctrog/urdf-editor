#include <import_mesh.h>
#include <raylib.h>
#include <raymath.h>
#include <robot.h>

#include <algorithm>
#include <cctype>
#include <cfloat>
#include <cmath>
#include <filesystem>
#include <functional>
#include <map>
#include <set>
#include <utility>

namespace urdf {

Inertia computeInertia(float mass, const GeometryTypePtr& geometry) {
    if (auto box = std::dynamic_pointer_cast<Box>(geometry)) {
        float x2 = box->size.x * box->size.x;
        float y2 = box->size.y * box->size.y;
        float z2 = box->size.z * box->size.z;
        float k = mass / 12.0f;
        return Inertia(k * (y2 + z2), k * (x2 + z2), k * (x2 + y2), 0, 0, 0);
    }
    if (auto cyl = std::dynamic_pointer_cast<Cylinder>(geometry)) {
        float r2 = cyl->radius * cyl->radius;
        float h2 = cyl->length * cyl->length;
        float ixx = mass / 12.0f * (3.0f * r2 + h2);
        float izz = mass * r2 / 2.0f;
        return Inertia(ixx, ixx, izz, 0, 0, 0);
    }
    if (auto sph = std::dynamic_pointer_cast<Sphere>(geometry)) {
        float r2 = sph->radius * sph->radius;
        float val = 2.0f / 5.0f * mass * r2;
        return Inertia(val, val, val, 0, 0, 0);
    }
    return Inertia(0, 0, 0, 0, 0, 0);
}

namespace {

bool isPositiveFinite(float v) { return std::isfinite(v) && v > 0.0F; }

bool isFiniteVec3(Vector3 v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

// Move-only RAII view over borrowed Model::meshes or freshly loaded CPU meshes from disk.
struct ScopedMeshList {
    std::vector<::Mesh> meshes;
    bool owned = false;

    ScopedMeshList() = default;
    ScopedMeshList(const ScopedMeshList&) = delete;
    ScopedMeshList& operator=(const ScopedMeshList&) = delete;
    ScopedMeshList(ScopedMeshList&& other) noexcept
        : meshes(std::move(other.meshes)), owned(other.owned) {
        other.owned = false;
        other.meshes.clear();
    }
    ScopedMeshList& operator=(ScopedMeshList&& other) noexcept {
        if (this != &other) {
            release();
            meshes = std::move(other.meshes);
            owned = other.owned;
            other.owned = false;
            other.meshes.clear();
        }
        return *this;
    }

    ~ScopedMeshList() { release(); }

    void release() {
        if (!owned) return;
        for (::Mesh& m : meshes) {
            RL_FREE(m.vertices);
            RL_FREE(m.normals);
            RL_FREE(m.texcoords);
            RL_FREE(m.indices);
            m = ::Mesh{};
        }
        meshes.clear();
        owned = false;
    }

    static ScopedMeshList fromGeometry(const Mesh& mesh_geom, const Model* loaded_model) {
        ScopedMeshList list;
        if (loaded_model != nullptr) {
            // When the caller provides a built Model slot, trust its meshes directly and avoid
            // repeatedly re-parsing invalid/unreadable files from disk every frame.
            if (loaded_model->meshCount > 0 && loaded_model->meshes != nullptr) {
                list.meshes.assign(loaded_model->meshes,
                                   loaded_model->meshes + loaded_model->meshCount);
            }
            return list;
        }
        std::error_code ec;
        if (!mesh_geom.resolved_path.empty() &&
            std::filesystem::is_regular_file(mesh_geom.resolved_path, ec)) {
            list.meshes = LoadMeshesFromFile(mesh_geom.resolved_path);
            list.owned = true;
        }
        return list;
    }
};

// Iterates over every finite scaled vertex in a mesh list.
template <typename Fn>
void forEachScaledVertex(const std::vector<::Mesh>& meshes, Vector3 scale, Fn&& fn) {
    for (const ::Mesh& m : meshes) {
        if (!m.vertices || m.vertexCount <= 0) continue;
        for (int i = 0; i < m.vertexCount; ++i) {
            const Vector3 p = {
                m.vertices[i * 3] * scale.x,
                m.vertices[i * 3 + 1] * scale.y,
                m.vertices[i * 3 + 2] * scale.z,
            };
            if (isFiniteVec3(p)) fn(p);
        }
    }
}

// Rotates a 3x3 symmetric inertia tensor by rotation matrix R: I' = R * I * R^T.
Inertia rotateInertia(const Inertia& inertia, const Matrix& rot) {
    const double r[3][3] = {
        {rot.m0, rot.m4, rot.m8},
        {rot.m1, rot.m5, rot.m9},
        {rot.m2, rot.m6, rot.m10},
    };
    const double I[3][3] = {
        {inertia.ixx, inertia.ixy, inertia.ixz},
        {inertia.ixy, inertia.iyy, inertia.iyz},
        {inertia.ixz, inertia.iyz, inertia.izz},
    };
    double out[3][3] = {};
    for (int i = 0; i < 3; ++i) {
        for (int j = i; j < 3; ++j) {
            double sum = 0.0;
            for (int a = 0; a < 3; ++a) {
                for (int b = 0; b < 3; ++b) {
                    sum += r[i][a] * I[a][b] * r[j][b];
                }
            }
            out[i][j] = sum;
            out[j][i] = sum;
        }
    }
    const double trace = std::abs(out[0][0]) + std::abs(out[1][1]) + std::abs(out[2][2]);
    const double off_eps = 1e-12 * std::max(trace, 1.0);
    auto cleanOff = [off_eps](double v) {
        return (std::abs(v) < off_eps) ? 0.0F : static_cast<float>(v);
    };
    return Inertia(static_cast<float>(out[0][0]), static_cast<float>(out[1][1]),
                   static_cast<float>(out[2][2]), cleanOff(out[0][1]), cleanOff(out[0][2]),
                   cleanOff(out[1][2]));
}

struct LocalBounds {
    bool valid = false;
    Vector3 min_pt{};
    Vector3 max_pt{};
};

LocalBounds computeMeshesLocalBounds(const std::vector<::Mesh>& meshes, Vector3 scale) {
    LocalBounds out;
    out.min_pt = {FLT_MAX, FLT_MAX, FLT_MAX};
    out.max_pt = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
    forEachScaledVertex(meshes, scale, [&](const Vector3& p) {
        out.min_pt.x = std::min(out.min_pt.x, p.x);
        out.min_pt.y = std::min(out.min_pt.y, p.y);
        out.min_pt.z = std::min(out.min_pt.z, p.z);
        out.max_pt.x = std::max(out.max_pt.x, p.x);
        out.max_pt.y = std::max(out.max_pt.y, p.y);
        out.max_pt.z = std::max(out.max_pt.z, p.z);
        out.valid = true;
    });
    return out;
}

LocalBounds computeGeometryLocalBounds(const GeometryTypePtr& geometry, const Model* loaded_model) {
    LocalBounds out;
    if (!geometry) return out;
    if (auto box = std::dynamic_pointer_cast<Box>(geometry)) {
        if (!isPositiveFinite(box->size.x) || !isPositiveFinite(box->size.y) ||
            !isPositiveFinite(box->size.z)) {
            return out;
        }
        const Vector3 half = Vector3Scale(box->size, 0.5F);
        out.min_pt = Vector3Negate(half);
        out.max_pt = half;
        out.valid = true;
        return out;
    }
    if (auto cyl = std::dynamic_pointer_cast<Cylinder>(geometry)) {
        if (!isPositiveFinite(cyl->radius) || !isPositiveFinite(cyl->length)) return out;
        out.min_pt = {-cyl->radius, -cyl->radius, -cyl->length * 0.5F};
        out.max_pt = {cyl->radius, cyl->radius, cyl->length * 0.5F};
        out.valid = true;
        return out;
    }
    if (auto sph = std::dynamic_pointer_cast<Sphere>(geometry)) {
        if (!isPositiveFinite(sph->radius)) return out;
        out.min_pt = {-sph->radius, -sph->radius, -sph->radius};
        out.max_pt = {sph->radius, sph->radius, sph->radius};
        out.valid = true;
        return out;
    }
    if (auto mesh = std::dynamic_pointer_cast<Mesh>(geometry)) {
        if (!isFiniteVec3(mesh->scale)) return out;
        ScopedMeshList mesh_list = ScopedMeshList::fromGeometry(*mesh, loaded_model);
        return computeMeshesLocalBounds(mesh_list.meshes, mesh->scale);
    }
    return out;
}

}  // namespace

ComputedInertial computeMeshInertia(float mass, const std::vector<::Mesh>& meshes, Vector3 scale) {
    ComputedInertial result;
    if (!isPositiveFinite(mass)) return result;
    if (!isFiniteVec3(scale) || scale.x == 0.0F || scale.y == 0.0F || scale.z == 0.0F) {
        return result;
    }

    // Shift vertices by the first finite vertex to avoid catastrophic cancellation on far-from-
    // origin CAD meshes.
    double ref[3] = {0.0, 0.0, 0.0};
    bool has_ref = false;
    for (const ::Mesh& m : meshes) {
        if (!m.vertices || m.vertexCount <= 0) continue;
        for (int i = 0; i < m.vertexCount; ++i) {
            const Vector3 p = {m.vertices[i * 3] * scale.x, m.vertices[i * 3 + 1] * scale.y,
                               m.vertices[i * 3 + 2] * scale.z};
            if (isFiniteVec3(p)) {
                ref[0] = p.x;
                ref[1] = p.y;
                ref[2] = p.z;
                has_ref = true;
                break;
            }
        }
        if (has_ref) break;
    }
    if (!has_ref) return result;

    double total_vol = 0.0;
    double first[3] = {0.0, 0.0, 0.0};
    double cov[3][3] = {};

    for (const ::Mesh& m : meshes) {
        if (!m.vertices || m.vertexCount <= 0 || m.triangleCount <= 0) continue;
        for (int t = 0; t < m.triangleCount; ++t) {
            int idx[3];
            if (m.indices != nullptr) {
                idx[0] = m.indices[t * 3];
                idx[1] = m.indices[t * 3 + 1];
                idx[2] = m.indices[t * 3 + 2];
            } else {
                idx[0] = t * 3;
                idx[1] = t * 3 + 1;
                idx[2] = t * 3 + 2;
            }
            if (idx[0] >= m.vertexCount || idx[1] >= m.vertexCount || idx[2] >= m.vertexCount) {
                continue;
            }

            const double a[3] = {
                static_cast<double>(m.vertices[idx[0] * 3]) * scale.x - ref[0],
                static_cast<double>(m.vertices[idx[0] * 3 + 1]) * scale.y - ref[1],
                static_cast<double>(m.vertices[idx[0] * 3 + 2]) * scale.z - ref[2]};
            const double b[3] = {
                static_cast<double>(m.vertices[idx[1] * 3]) * scale.x - ref[0],
                static_cast<double>(m.vertices[idx[1] * 3 + 1]) * scale.y - ref[1],
                static_cast<double>(m.vertices[idx[1] * 3 + 2]) * scale.z - ref[2]};
            const double c[3] = {
                static_cast<double>(m.vertices[idx[2] * 3]) * scale.x - ref[0],
                static_cast<double>(m.vertices[idx[2] * 3 + 1]) * scale.y - ref[1],
                static_cast<double>(m.vertices[idx[2] * 3 + 2]) * scale.z - ref[2]};
            if (!std::isfinite(a[0]) || !std::isfinite(a[1]) || !std::isfinite(a[2]) ||
                !std::isfinite(b[0]) || !std::isfinite(b[1]) || !std::isfinite(b[2]) ||
                !std::isfinite(c[0]) || !std::isfinite(c[1]) || !std::isfinite(c[2])) {
                continue;
            }

            const double cross_x = b[1] * c[2] - b[2] * c[1];
            const double cross_y = b[2] * c[0] - b[0] * c[2];
            const double cross_z = b[0] * c[1] - b[1] * c[0];
            const double v_tet = (a[0] * cross_x + a[1] * cross_y + a[2] * cross_z) / 6.0;
            if (!std::isfinite(v_tet) || v_tet == 0.0) continue;

            total_vol += v_tet;
            for (int i = 0; i < 3; ++i) {
                first[i] += v_tet * 0.25 * (a[i] + b[i] + c[i]);
            }
            const double w = v_tet / 20.0;
            for (int i = 0; i < 3; ++i) {
                for (int j = i; j < 3; ++j) {
                    const double term = 2.0 * (a[i] * a[j] + b[i] * b[j] + c[i] * c[j]) +
                                        a[i] * b[j] + b[i] * a[j] + a[i] * c[j] + c[i] * a[j] +
                                        b[i] * c[j] + c[i] * b[j];
                    cov[i][j] += w * term;
                }
            }
        }
    }

    if (!std::isfinite(total_vol) || std::abs(total_vol) < 1e-12) return result;

    const double com_rel[3] = {first[0] / total_vol, first[1] / total_vol, first[2] / total_vol};
    double c_com[3][3] = {};
    for (int i = 0; i < 3; ++i) {
        for (int j = i; j < 3; ++j) {
            c_com[i][j] = (cov[i][j] / total_vol) - com_rel[i] * com_rel[j];
            c_com[j][i] = c_com[i][j];
        }
    }

    // Sylvester's criterion on covariance C guarantees a physically valid positive-definite
    // inertia tensor satisfying the triangle inequality (rejects open/self-canceling meshes).
    const double minor2 = c_com[0][0] * c_com[1][1] - c_com[0][1] * c_com[0][1];
    const double det3 = c_com[0][0] * (c_com[1][1] * c_com[2][2] - c_com[1][2] * c_com[1][2]) -
                        c_com[0][1] * (c_com[0][1] * c_com[2][2] - c_com[1][2] * c_com[0][2]) +
                        c_com[0][2] * (c_com[0][1] * c_com[1][2] - c_com[1][1] * c_com[0][2]);
    if (!(c_com[0][0] > 0.0) || !(minor2 > 0.0) || !(det3 > 0.0)) return result;

    const double m_d = static_cast<double>(mass);
    const double ixx = m_d * (c_com[1][1] + c_com[2][2]);
    const double iyy = m_d * (c_com[0][0] + c_com[2][2]);
    const double izz = m_d * (c_com[0][0] + c_com[1][1]);
    const double ixy = -m_d * c_com[0][1];
    const double ixz = -m_d * c_com[0][2];
    const double iyz = -m_d * c_com[1][2];

    if (!(ixx > 0.0) || !(iyy > 0.0) || !(izz > 0.0) || !std::isfinite(ixx) ||
        !std::isfinite(iyy) || !std::isfinite(izz) || !std::isfinite(ixy) || !std::isfinite(ixz) ||
        !std::isfinite(iyz)) {
        return result;
    }

    const double com[3] = {com_rel[0] + ref[0], com_rel[1] + ref[1], com_rel[2] + ref[2]};
    const double trace = ixx + iyy + izz;
    const double off_eps = 1e-12 * std::max(trace, 1.0);
    auto cleanCom = [](double v) { return (std::abs(v) < 1e-12) ? 0.0F : static_cast<float>(v); };
    auto cleanOff = [off_eps](double v) {
        return (std::abs(v) < off_eps) ? 0.0F : static_cast<float>(v);
    };
    result.valid = true;
    result.volume = static_cast<float>(std::abs(total_vol));
    result.center_of_mass = {cleanCom(com[0]), cleanCom(com[1]), cleanCom(com[2])};
    result.inertia = Inertia(static_cast<float>(ixx), static_cast<float>(iyy),
                             static_cast<float>(izz), cleanOff(ixy), cleanOff(ixz), cleanOff(iyz));
    return result;
}

ComputedInertial computeGeometryInertial(float mass, const GeometryTypePtr& geometry,
                                         const std::optional<Origin>& geom_origin,
                                         const Model* loaded_model) {
    ComputedInertial result;
    if (!isPositiveFinite(mass) || !geometry) return result;

    if (auto box = std::dynamic_pointer_cast<Box>(geometry)) {
        if (!isPositiveFinite(box->size.x) || !isPositiveFinite(box->size.y) ||
            !isPositiveFinite(box->size.z)) {
            return result;
        }
        result.valid = true;
        result.volume = box->size.x * box->size.y * box->size.z;
        result.inertia = computeInertia(mass, geometry);
    } else if (auto cyl = std::dynamic_pointer_cast<Cylinder>(geometry)) {
        if (!isPositiveFinite(cyl->radius) || !isPositiveFinite(cyl->length)) return result;
        result.valid = true;
        result.volume = PI * cyl->radius * cyl->radius * cyl->length;
        result.inertia = computeInertia(mass, geometry);
    } else if (auto sph = std::dynamic_pointer_cast<Sphere>(geometry)) {
        if (!isPositiveFinite(sph->radius)) return result;
        result.valid = true;
        result.volume = (4.0F / 3.0F) * PI * sph->radius * sph->radius * sph->radius;
        result.inertia = computeInertia(mass, geometry);
    } else if (auto mesh = std::dynamic_pointer_cast<Mesh>(geometry)) {
        ScopedMeshList mesh_list = ScopedMeshList::fromGeometry(*mesh, loaded_model);
        result = computeMeshInertia(mass, mesh_list.meshes, mesh->scale);
    }

    if (result.valid && geom_origin) {
        const Matrix rot = MatrixRotateZYX(geom_origin->rpy);
        result.center_of_mass = Vector3Transform(result.center_of_mass, geom_origin->toMatrix());
        result.inertia = rotateInertia(result.inertia, rot);
    }
    return result;
}

std::optional<Collision> fitCollisionFromVisual(const Visual& visual, FitCollisionShape shape,
                                                const Model* visual_model) {
    if (!visual.geometry.type) return std::nullopt;

    Collision col;
    if (shape == FitCollisionShape::kCopyVisual) {
        col.origin = visual.origin;
        col.geometry.type = cloneGeometry(visual.geometry.type);
        return col;
    }

    constexpr float kMinFittedDim = 0.001F;
    const Origin vis_origin = visual.origin.value_or(Origin{});
    const Matrix vis_mat = vis_origin.toMatrix();

    if (auto mesh = std::dynamic_pointer_cast<Mesh>(visual.geometry.type)) {
        ScopedMeshList mesh_list = ScopedMeshList::fromGeometry(*mesh, visual_model);
        const LocalBounds bounds = computeMeshesLocalBounds(mesh_list.meshes, mesh->scale);
        if (!bounds.valid) return std::nullopt;

        const Vector3 center = Vector3Scale(Vector3Add(bounds.min_pt, bounds.max_pt), 0.5F);
        const Vector3 size = {
            std::max(bounds.max_pt.x - bounds.min_pt.x, kMinFittedDim),
            std::max(bounds.max_pt.y - bounds.min_pt.y, kMinFittedDim),
            std::max(bounds.max_pt.z - bounds.min_pt.z, kMinFittedDim),
        };

        const Vector3 world_center = Vector3Transform(center, vis_mat);
        if (world_center.x != 0.0F || world_center.y != 0.0F || world_center.z != 0.0F ||
            vis_origin.rpy.x != 0.0F || vis_origin.rpy.y != 0.0F || vis_origin.rpy.z != 0.0F) {
            col.origin = Origin(world_center, vis_origin.rpy);
        }

        if (shape == FitCollisionShape::kBoundingBox) {
            col.geometry.type = std::make_shared<Box>(size);
            return col;
        }
        if (shape == FitCollisionShape::kBoundingCylinder) {
            float max_r2 = 0.0F;
            forEachScaledVertex(mesh_list.meshes, mesh->scale, [&](const Vector3& p) {
                const float dx = p.x - center.x;
                const float dy = p.y - center.y;
                max_r2 = std::max(max_r2, dx * dx + dy * dy);
            });
            auto cyl = std::make_shared<Cylinder>();
            cyl->radius = std::max(std::sqrt(max_r2), kMinFittedDim * 0.5F);
            cyl->length = size.z;
            col.geometry.type = cyl;
            return col;
        }
        if (shape == FitCollisionShape::kBoundingSphere) {
            float max_r2 = 0.0F;
            forEachScaledVertex(mesh_list.meshes, mesh->scale, [&](const Vector3& p) {
                const float dx = p.x - center.x;
                const float dy = p.y - center.y;
                const float dz = p.z - center.z;
                max_r2 = std::max(max_r2, dx * dx + dy * dy + dz * dz);
            });
            col.geometry.type =
                std::make_shared<Sphere>(std::max(std::sqrt(max_r2), kMinFittedDim * 0.5F));
            return col;
        }
        return std::nullopt;
    }

    // Primitive visual -> fitted primitive collision.
    const LocalBounds bounds = computeGeometryLocalBounds(visual.geometry.type, visual_model);
    if (!bounds.valid) return std::nullopt;
    col.origin = visual.origin;
    const Vector3 size = {
        std::max(bounds.max_pt.x - bounds.min_pt.x, kMinFittedDim),
        std::max(bounds.max_pt.y - bounds.min_pt.y, kMinFittedDim),
        std::max(bounds.max_pt.z - bounds.min_pt.z, kMinFittedDim),
    };
    if (shape == FitCollisionShape::kBoundingBox) {
        col.geometry.type = std::make_shared<Box>(size);
    } else if (shape == FitCollisionShape::kBoundingCylinder) {
        auto cyl = std::make_shared<Cylinder>();
        if (auto src_cyl = std::dynamic_pointer_cast<Cylinder>(visual.geometry.type)) {
            cyl->radius = src_cyl->radius;
            cyl->length = src_cyl->length;
        } else if (auto src_sph = std::dynamic_pointer_cast<Sphere>(visual.geometry.type)) {
            cyl->radius = src_sph->radius;
            cyl->length = src_sph->radius * 2.0F;
        } else {
            cyl->radius = std::hypot(size.x * 0.5F, size.y * 0.5F);
            cyl->length = size.z;
        }
        col.geometry.type = cyl;
    } else if (shape == FitCollisionShape::kBoundingSphere) {
        float r = 0.0F;
        if (auto src_sph = std::dynamic_pointer_cast<Sphere>(visual.geometry.type)) {
            r = src_sph->radius;
        } else if (auto src_cyl = std::dynamic_pointer_cast<Cylinder>(visual.geometry.type)) {
            r = std::hypot(src_cyl->radius, src_cyl->length * 0.5F);
        } else {
            r = 0.5F * std::sqrt(size.x * size.x + size.y * size.y + size.z * size.z);
        }
        col.geometry.type = std::make_shared<Sphere>(std::max(r, kMinFittedDim * 0.5F));
    }
    return col;
}

namespace {

struct WorldCollisionShape {
    Vector3 center{};
    Vector3 axes[3]{};
    float half[3]{};
    float bound_radius = 0.0F;
    bool is_sphere = false;
};

void expandWorldBounds(const LocalBounds& local, const Matrix& world_mat, RobotStats& stats) {
    if (!local.valid) return;
    const float xs[2] = {local.min_pt.x, local.max_pt.x};
    const float ys[2] = {local.min_pt.y, local.max_pt.y};
    const float zs[2] = {local.min_pt.z, local.max_pt.z};
    for (float x : xs) {
        for (float y : ys) {
            for (float z : zs) {
                const Vector3 p = Vector3Transform(Vector3{x, y, z}, world_mat);
                if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
                if (!stats.has_bounds) {
                    stats.bounds_min = p;
                    stats.bounds_max = p;
                    stats.has_bounds = true;
                } else {
                    stats.bounds_min.x = std::min(stats.bounds_min.x, p.x);
                    stats.bounds_min.y = std::min(stats.bounds_min.y, p.y);
                    stats.bounds_min.z = std::min(stats.bounds_min.z, p.z);
                    stats.bounds_max.x = std::max(stats.bounds_max.x, p.x);
                    stats.bounds_max.y = std::max(stats.bounds_max.y, p.y);
                    stats.bounds_max.z = std::max(stats.bounds_max.z, p.z);
                }
            }
        }
    }
}

bool testSphereVsObb(const WorldCollisionShape& sph, const WorldCollisionShape& obb, float eps) {
    const Vector3 d = Vector3Subtract(sph.center, obb.center);
    Vector3 closest = obb.center;
    for (int i = 0; i < 3; ++i) {
        const float proj = std::clamp(Vector3DotProduct(d, obb.axes[i]), -obb.half[i], obb.half[i]);
        closest = Vector3Add(closest, Vector3Scale(obb.axes[i], proj));
    }
    const float dist = Vector3Distance(sph.center, closest);
    return dist + eps < sph.bound_radius;
}

bool testObbVsObb(const WorldCollisionShape& a, const WorldCollisionShape& b, float eps) {
    float r[3][3];
    float abs_r[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            r[i][j] = Vector3DotProduct(a.axes[i], b.axes[j]);
            abs_r[i][j] = std::abs(r[i][j]);
        }
    }

    const Vector3 t_world = Vector3Subtract(b.center, a.center);
    const float t[3] = {
        Vector3DotProduct(t_world, a.axes[0]),
        Vector3DotProduct(t_world, a.axes[1]),
        Vector3DotProduct(t_world, a.axes[2]),
    };

    // Test A's 3 face axes.
    for (int i = 0; i < 3; ++i) {
        const float ra = a.half[i];
        const float rb =
            b.half[0] * abs_r[i][0] + b.half[1] * abs_r[i][1] + b.half[2] * abs_r[i][2];
        if (std::abs(t[i]) + eps >= ra + rb) return false;
    }

    // Test B's 3 face axes.
    for (int j = 0; j < 3; ++j) {
        const float ra =
            a.half[0] * abs_r[0][j] + a.half[1] * abs_r[1][j] + a.half[2] * abs_r[2][j];
        const float rb = b.half[j];
        const float proj = std::abs(t[0] * r[0][j] + t[1] * r[1][j] + t[2] * r[2][j]);
        if (proj + eps >= ra + rb) return false;
    }

    // Test the 9 edge cross-product axes A_i x B_j (skipping near-parallel edge pairs).
    for (int i = 0; i < 3; ++i) {
        const int i1 = (i + 1) % 3;
        const int i2 = (i + 2) % 3;
        for (int j = 0; j < 3; ++j) {
            const float sin2 = 1.0F - r[i][j] * r[i][j];
            if (sin2 <= 1e-6F) continue;
            const float axis_len = std::sqrt(sin2);
            const int j1 = (j + 1) % 3;
            const int j2 = (j + 2) % 3;
            const float ra = a.half[i1] * abs_r[i2][j] + a.half[i2] * abs_r[i1][j];
            const float rb = b.half[j1] * abs_r[i][j2] + b.half[j2] * abs_r[i][j1];
            const float proj = std::abs(t[i2] * r[i1][j] - t[i1] * r[i2][j]);
            if (proj + eps * axis_len >= ra + rb) return false;
        }
    }
    return true;
}

bool shapesOverlap(const WorldCollisionShape& a, const WorldCollisionShape& b) {
    constexpr float kContactEps = 1e-4F;
    const float center_dist = Vector3Distance(a.center, b.center);
    if (center_dist + kContactEps >= a.bound_radius + b.bound_radius) return false;
    if (a.is_sphere && b.is_sphere) return true;
    if (a.is_sphere) return testSphereVsObb(a, b, kContactEps);
    if (b.is_sphere) return testSphereVsObb(b, a, kContactEps);
    return testObbVsObb(a, b, kContactEps);
}

}  // namespace

RobotStats computeRobotStats(const Robot& robot) {
    RobotStats stats;
    if (!robot.getRoot()) return stats;

    robot.forEveryLink([&](const LinkNodePtr& link) {
        ++stats.link_count;
        if (link->link.inertial && link->link.inertial->mass > 0.0F &&
            std::isfinite(link->link.inertial->mass)) {
            stats.total_mass += link->link.inertial->mass;
        }
        auto accumulate = [&](const GeometryTypePtr& geom, const std::optional<Origin>& origin,
                              const Model* loaded) {
            const LocalBounds local = computeGeometryLocalBounds(geom, loaded);
            if (!local.valid) return;
            const Matrix local_mat = origin ? origin->toMatrix() : MatrixIdentity();
            const Matrix world_mat = MatrixMultiply(local_mat, link->w_T_l);
            expandWorldBounds(local, world_mat, stats);
        };
        for (size_t i = 0; i < link->link.visual.size(); ++i) {
            const Model* mod = i < link->visual_models.size() ? &link->visual_models[i] : nullptr;
            accumulate(link->link.visual[i].geometry.type, link->link.visual[i].origin, mod);
        }
        for (size_t i = 0; i < link->link.collision.size(); ++i) {
            const Model* mod =
                i < link->collision_models.size() ? &link->collision_models[i] : nullptr;
            accumulate(link->link.collision[i].geometry.type, link->link.collision[i].origin, mod);
        }
    });

    robot.forEveryJoint([&](const JointNodePtr& joint) {
        ++stats.joint_count;
        if (joint->joint.isArticulated() && !joint->joint.isMimic()) {
            ++stats.dof_count;
        }
    });

    if (stats.has_bounds) {
        stats.bounds_size = Vector3Subtract(stats.bounds_max, stats.bounds_min);
    }
    return stats;
}

std::vector<SelfCollisionPair> detectSelfCollisions(const Robot& robot) {
    std::vector<SelfCollisionPair> result;
    if (!robot.getRoot()) return result;

    std::set<std::pair<const LinkNode*, const LinkNode*>> adjacent;
    robot.forEveryJoint([&](const JointNodePtr& joint) {
        if (auto parent = joint->parent.lock(); parent && joint->child) {
            const LinkNode* a = std::min(parent.get(), joint->child.get());
            const LinkNode* b = std::max(parent.get(), joint->child.get());
            adjacent.insert({a, b});
        }
    });

    struct LinkCollisionData {
        LinkNodePtr link;
        std::vector<WorldCollisionShape> shapes;
    };
    std::vector<LinkCollisionData> collidable;

    robot.forEveryLink([&](const LinkNodePtr& link) {
        if (link->link.collision.empty()) return;
        LinkCollisionData entry;
        entry.link = link;
        for (size_t i = 0; i < link->link.collision.size(); ++i) {
            const Collision& col = link->link.collision[i];
            const Model* mod =
                i < link->collision_models.size() ? &link->collision_models[i] : nullptr;
            const LocalBounds local = computeGeometryLocalBounds(col.geometry.type, mod);
            if (!local.valid) continue;

            const Matrix col_mat = col.origin ? col.origin->toMatrix() : MatrixIdentity();
            const Matrix world_mat = MatrixMultiply(col_mat, link->w_T_l);

            WorldCollisionShape shape;
            const Vector3 c_local = Vector3Scale(Vector3Add(local.min_pt, local.max_pt), 0.5F);
            shape.center = Vector3Transform(c_local, world_mat);
            const Vector3 raw_axes[3] = {
                {world_mat.m0, world_mat.m1, world_mat.m2},
                {world_mat.m4, world_mat.m5, world_mat.m6},
                {world_mat.m8, world_mat.m9, world_mat.m10},
            };
            bool axes_ok = isFiniteVec3(shape.center);
            for (int k = 0; k < 3 && axes_ok; ++k) {
                const float len = Vector3Length(raw_axes[k]);
                if (!isPositiveFinite(len)) {
                    axes_ok = false;
                } else {
                    shape.axes[k] = Vector3Scale(raw_axes[k], 1.0F / len);
                }
            }
            const Vector3 half_v = Vector3Scale(Vector3Subtract(local.max_pt, local.min_pt), 0.5F);
            shape.half[0] = half_v.x;
            shape.half[1] = half_v.y;
            shape.half[2] = half_v.z;

            if (auto sph = std::dynamic_pointer_cast<Sphere>(col.geometry.type)) {
                shape.is_sphere = true;
                shape.bound_radius = sph->radius;
            } else {
                shape.bound_radius = Vector3Length(half_v);
            }
            if (axes_ok && isFiniteVec3(half_v) && isPositiveFinite(shape.bound_radius)) {
                entry.shapes.push_back(shape);
            }
        }
        if (!entry.shapes.empty()) {
            collidable.push_back(std::move(entry));
        }
    });

    for (size_t i = 0; i < collidable.size(); ++i) {
        for (size_t j = i + 1; j < collidable.size(); ++j) {
            const LinkNode* pa = std::min(collidable[i].link.get(), collidable[j].link.get());
            const LinkNode* pb = std::max(collidable[i].link.get(), collidable[j].link.get());
            if (adjacent.count({pa, pb}) > 0) continue;

            bool hit = false;
            for (const auto& sa : collidable[i].shapes) {
                for (const auto& sb : collidable[j].shapes) {
                    if (shapesOverlap(sa, sb)) {
                        hit = true;
                        break;
                    }
                }
                if (hit) break;
            }
            if (hit) {
                result.push_back(SelfCollisionPair{collidable[i].link, collidable[j].link});
            }
        }
    }
    return result;
}

PrincipalInertiaBox computeInertiaBox(float mass, const Inertia& inertia) {
    PrincipalInertiaBox result;
    result.rotation = MatrixIdentity();
    if (!(mass > 0.0F) || !std::isfinite(mass) || !std::isfinite(inertia.ixx) ||
        !std::isfinite(inertia.iyy) || !std::isfinite(inertia.izz) || !std::isfinite(inertia.ixy) ||
        !std::isfinite(inertia.ixz) || !std::isfinite(inertia.iyz)) {
        return result;
    }

    double a[3][3] = {
        {inertia.ixx, inertia.ixy, inertia.ixz},
        {inertia.ixy, inertia.iyy, inertia.iyz},
        {inertia.ixz, inertia.iyz, inertia.izz},
    };
    double v[3][3] = {
        {1.0, 0.0, 0.0},
        {0.0, 1.0, 0.0},
        {0.0, 0.0, 1.0},
    };

    // Symmetric 3x3 Jacobi eigendecomposition.
    constexpr int kMaxSweeps = 32;
    for (int iter = 0; iter < kMaxSweeps; ++iter) {
        int p = 0;
        int q = 1;
        double max_off = std::abs(a[0][1]);
        if (std::abs(a[0][2]) > max_off) {
            max_off = std::abs(a[0][2]);
            p = 0;
            q = 2;
        }
        if (std::abs(a[1][2]) > max_off) {
            max_off = std::abs(a[1][2]);
            p = 1;
            q = 2;
        }
        const double scale =
            std::max({std::abs(a[0][0]), std::abs(a[1][1]), std::abs(a[2][2]), max_off});
        if (scale == 0.0 || max_off <= 1e-12 * scale) break;

        const double apq = a[p][q];
        const double tau = (a[q][q] - a[p][p]) / (2.0 * apq);
        const double t = (tau >= 0.0) ? (1.0 / (tau + std::sqrt(1.0 + tau * tau)))
                                      : (-1.0 / (-tau + std::sqrt(1.0 + tau * tau)));
        const double c = 1.0 / std::sqrt(1.0 + t * t);
        const double s = t * c;

        const double app = a[p][p];
        const double aqq = a[q][q];
        a[p][p] = app - t * apq;
        a[q][q] = aqq + t * apq;
        a[p][q] = 0.0;
        a[q][p] = 0.0;

        for (int r = 0; r < 3; ++r) {
            if (r != p && r != q) {
                const double arp = a[r][p];
                const double arq = a[r][q];
                a[r][p] = c * arp - s * arq;
                a[p][r] = a[r][p];
                a[r][q] = s * arp + c * arq;
                a[q][r] = a[r][q];
            }
            const double vrp = v[r][p];
            const double vrq = v[r][q];
            v[r][p] = c * vrp - s * vrq;
            v[r][q] = s * vrp + c * vrq;
        }
    }

    // v starts as I (det = +1) and is only updated by Givens rotations, so det(v) == +1.
    const double i0 = a[0][0];
    const double i1 = a[1][1];
    const double i2 = a[2][2];
    const double inv_m = 6.0 / static_cast<double>(mass);
    const double lx2 = inv_m * (i1 + i2 - i0);
    const double ly2 = inv_m * (i0 + i2 - i1);
    const double lz2 = inv_m * (i0 + i1 - i2);
    if (!(lx2 > 0.0) || !(ly2 > 0.0) || !(lz2 > 0.0)) {
        return result;
    }

    const float lx = static_cast<float>(std::sqrt(lx2));
    const float ly = static_cast<float>(std::sqrt(ly2));
    const float lz = static_cast<float>(std::sqrt(lz2));
    if (!std::isfinite(lx) || !std::isfinite(ly) || !std::isfinite(lz)) {
        return result;
    }

    auto f = [](double x) { return static_cast<float>(x); };
    result.valid = true;
    result.dimensions = {lx, ly, lz};
    result.rotation = Matrix{
        f(v[0][0]), f(v[0][1]), f(v[0][2]), 0.0F,  //
        f(v[1][0]), f(v[1][1]), f(v[1][2]), 0.0F,  //
        f(v[2][0]), f(v[2][1]), f(v[2][2]), 0.0F,  //
        0.0F,       0.0F,       0.0F,       1.0F,
    };
    return result;
}

GeometryTypePtr cloneGeometry(const GeometryTypePtr& src) {
    if (auto box = std::dynamic_pointer_cast<Box>(src)) {
        return std::make_shared<Box>(box->size);
    }
    if (auto cyl = std::dynamic_pointer_cast<Cylinder>(src)) {
        auto c = std::make_shared<Cylinder>();
        c->radius = cyl->radius;
        c->length = cyl->length;
        return c;
    }
    if (auto sph = std::dynamic_pointer_cast<Sphere>(src)) {
        return std::make_shared<Sphere>(sph->radius);
    }
    if (auto mesh = std::dynamic_pointer_cast<Mesh>(src)) {
        return std::make_shared<Mesh>(mesh->filename.c_str(), mesh->resolved_path, mesh->scale);
    }
    if (src) {
        return src->clone();
    }
    return nullptr;
}

static std::string deduplicateName(const std::string& base, const std::set<std::string>& existing,
                                   const std::string& suffix = "_copy") {
    if (existing.count(base) == 0) return base;
    std::string candidate = base + suffix;
    if (existing.count(candidate) == 0) return candidate;
    for (int i = 2;; ++i) {
        candidate = base + suffix + std::to_string(i);
        if (existing.count(candidate) == 0) return candidate;
    }
}

namespace {

Vector3 mirrorSigns(MirrorAxis axis) {
    switch (axis) {
        case MirrorAxis::kX:
            return {-1.0F, 1.0F, 1.0F};
        case MirrorAxis::kY:
            return {1.0F, -1.0F, 1.0F};
        case MirrorAxis::kZ:
            return {1.0F, 1.0F, -1.0F};
    }
    return {1.0F, -1.0F, 1.0F};
}

float cleanZero(float v) { return (std::fabs(v) < 1e-7F) ? 0.0F : v; }

bool isShortPrefixMarker(const std::string& s) { return s.size() == 2 && s[1] == '_'; }

bool isShortSuffixMarker(const std::string& s) { return s.size() == 2 && s[0] == '_'; }

bool isAsciiAlpha(char c) { return std::isalpha(static_cast<unsigned char>(c)) != 0; }

bool isAsciiLower(char c) { return std::islower(static_cast<unsigned char>(c)) != 0; }

bool isAsciiUpper(char c) { return std::isupper(static_cast<unsigned char>(c)) != 0; }

// Checks whether haystack[pos..pos+needle.size()) sits on clean token boundaries (underscore,
// hyphen, string edge, or camelCase transition) to avoid false matches like "stop_link"/"upright".
bool isMirrorWordBoundary(const std::string& haystack, size_t pos, const std::string& needle) {
    const size_t end = pos + needle.size();
    const bool start_ok = (pos == 0) || !isAsciiAlpha(haystack[pos - 1]) ||
                          (isAsciiLower(haystack[pos - 1]) && isAsciiUpper(needle.front()));
    const bool end_ok = (end == haystack.size()) || !isAsciiAlpha(haystack[end]) ||
                        (isAsciiLower(needle.back()) && isAsciiUpper(haystack[end]));
    return start_ok && end_ok;
}

// Checks whether a token-bounded occurrence of needle exists in haystack.
bool containsMirrorToken(const std::string& haystack, const std::string& needle) {
    if (needle.empty()) return false;
    size_t pos = 0;
    while ((pos = haystack.find(needle, pos)) != std::string::npos) {
        bool ok = false;
        if (isShortPrefixMarker(needle)) {
            ok = (pos == 0 || haystack[pos - 1] == '_');
        } else if (isShortSuffixMarker(needle)) {
            const size_t end = pos + needle.size();
            ok = (end == haystack.size() || haystack[end] == '_');
        } else {
            ok = isMirrorWordBoundary(haystack, pos, needle);
        }
        if (ok) return true;
        pos += 1;
    }
    return false;
}

JointNodePtr cloneSubtreeImpl(const LinkNodePtr& source, const LinkNodePtr& attach_parent,
                              const RobotPtr& robot, const MirrorOptions* mirror_opts) {
    if (!source || !attach_parent || !robot) return nullptr;
    auto parent_joint = source->parent.lock();
    if (!parent_joint) return nullptr;

    std::set<std::string> link_names;
    std::set<std::string> joint_names;
    robot->forEveryLink([&](const LinkNodePtr& l) { link_names.insert(l->link.name); });
    robot->forEveryJoint([&](const JointNodePtr& j) { joint_names.insert(j->joint.name); });

    const Vector3 s = mirror_opts ? mirrorSigns(mirror_opts->axis) : Vector3{1.0F, 1.0F, 1.0F};
    std::map<std::string, std::string> joint_name_map;
    std::vector<JointNodePtr> created_joints;

    auto cloneOrMirrorGeom = [&](const GeometryTypePtr& src_geom) -> GeometryTypePtr {
        GeometryTypePtr cloned = cloneGeometry(src_geom);
        if (mirror_opts && mirror_opts->mirror_mesh_scale) {
            if (auto mesh = std::dynamic_pointer_cast<Mesh>(cloned)) {
                mesh->scale.x = cleanZero(mesh->scale.x * s.x);
                mesh->scale.y = cleanZero(mesh->scale.y * s.y);
                mesh->scale.z = cleanZero(mesh->scale.z * s.z);
            }
        }
        return cloned;
    };

    auto nextName = [&](const std::string& orig, std::set<std::string>& used) -> std::string {
        std::string name = mirror_opts ? uniqueMirrorName(orig, mirror_opts->find_str,
                                                          mirror_opts->replace_str, used)
                                       : deduplicateName(orig, used, "_copy");
        used.insert(name);
        return name;
    };

    std::function<JointNodePtr(const JointNodePtr&, const LinkNodePtr&)> recurse =
        [&](const JointNodePtr& src_joint, const LinkNodePtr& new_parent) -> JointNodePtr {
        const LinkNodePtr& src_link = src_joint->child;

        Link new_link;
        new_link.name = nextName(src_link->link.name, link_names);

        if (src_link->link.inertial) {
            Inertial in = *src_link->link.inertial;
            if (mirror_opts) {
                in.origin = mirrorOrigin(in.origin, mirror_opts->axis);
                in.inertia = mirrorInertia(in.inertia, mirror_opts->axis);
            }
            new_link.inertial = in;
        }

        for (const Visual& vis : src_link->link.visual) {
            Visual new_vis = vis;
            if (mirror_opts) {
                if (new_vis.name) {
                    const std::string renamed = applyMirrorName(
                        *new_vis.name, mirror_opts->find_str, mirror_opts->replace_str);
                    new_vis.name =
                        renamed.empty() ? std::nullopt : std::optional<std::string>(renamed);
                }
                if (new_vis.origin) {
                    new_vis.origin = mirrorOrigin(*new_vis.origin, mirror_opts->axis);
                }
            }
            new_vis.geometry.type = cloneOrMirrorGeom(vis.geometry.type);
            new_link.visual.push_back(std::move(new_vis));
        }

        for (const Collision& col : src_link->link.collision) {
            Collision new_col = col;
            if (mirror_opts) {
                if (new_col.name) {
                    const std::string renamed = applyMirrorName(
                        *new_col.name, mirror_opts->find_str, mirror_opts->replace_str);
                    new_col.name =
                        renamed.empty() ? std::nullopt : std::optional<std::string>(renamed);
                }
                if (new_col.origin) {
                    new_col.origin = mirrorOrigin(*new_col.origin, mirror_opts->axis);
                }
            }
            new_col.geometry.type = cloneOrMirrorGeom(col.geometry.type);
            new_link.collision.push_back(std::move(new_col));
        }

        auto new_link_node = std::make_shared<LinkNode>(std::move(new_link), nullptr);

        const std::string jname = nextName(src_joint->joint.name, joint_names);
        joint_name_map[src_joint->joint.name] = jname;

        Joint new_joint(jname.c_str(), new_parent->link.name.c_str(),
                        new_link_node->link.name.c_str(), "fixed");
        new_joint.type = src_joint->joint.type;
        if (src_joint->joint.origin) {
            new_joint.origin = mirror_opts
                                   ? mirrorOrigin(*src_joint->joint.origin, mirror_opts->axis)
                                   : *src_joint->joint.origin;
        }
        if (mirror_opts) {
            if (src_joint->joint.axis) {
                new_joint.axis = Axis(
                    mirrorJointAxis(src_joint->joint.axis->xyz, new_joint.type, mirror_opts->axis));
            } else if (new_joint.isArticulated() || new_joint.type == Joint::kPlanar) {
                // URDF default axis is (1, 0, 0); materialize it if mirroring flips its direction.
                const Vector3 mirrored_default =
                    mirrorJointAxis({1.0F, 0.0F, 0.0F}, new_joint.type, mirror_opts->axis);
                if (std::fabs(mirrored_default.x - 1.0F) > 1e-5F ||
                    std::fabs(mirrored_default.y) > 1e-5F ||
                    std::fabs(mirrored_default.z) > 1e-5F) {
                    new_joint.axis = Axis(mirrored_default);
                }
            }
        } else {
            new_joint.axis = src_joint->joint.axis;
        }
        new_joint.dynamics = src_joint->joint.dynamics;
        new_joint.limit = src_joint->joint.limit;
        new_joint.mimic = src_joint->joint.mimic;
        new_joint.calibration = src_joint->joint.calibration;
        new_joint.safety_controller = src_joint->joint.safety_controller;

        auto new_joint_node =
            std::make_shared<JointNode>(std::move(new_joint), new_parent, new_link_node);
        new_joint_node->q = src_joint->q;
        new_link_node->parent = new_joint_node;
        created_joints.push_back(new_joint_node);

        for (const auto& child_joint : src_link->children) {
            auto child_copy = recurse(child_joint, new_link_node);
            new_link_node->children.push_back(child_copy);
        }

        return new_joint_node;
    };

    JointNodePtr root_created = recurse(parent_joint, attach_parent);

    // Remap any <mimic> references that pointed to another joint inside the cloned subtree.
    for (const auto& jn : created_joints) {
        if (jn->joint.mimic) {
            auto it = joint_name_map.find(jn->joint.mimic->joint);
            if (it != joint_name_map.end()) {
                jn->joint.mimic->joint = it->second;
            }
        }
    }

    return root_created;
}

}  // namespace

Origin mirrorOrigin(const Origin& origin, MirrorAxis axis) {
    const Vector3 s = mirrorSigns(axis);
    // For ZYX Euler R = Rz(z)*Ry(y)*Rx(x) and reflection S = diag(sx, sy, sz) with det(S) = -1,
    // S * R * S == Rz(-sz*z) * Ry(-sy*y) * Rx(-sx*x) identically without gimbal-lock drift.
    return Origin({cleanZero(origin.xyz.x * s.x), cleanZero(origin.xyz.y * s.y),
                   cleanZero(origin.xyz.z * s.z)},
                  {cleanZero(-s.x * origin.rpy.x), cleanZero(-s.y * origin.rpy.y),
                   cleanZero(-s.z * origin.rpy.z)});
}

Vector3 mirrorJointAxis(const Vector3& axis_vec, Joint::Type type, MirrorAxis plane) {
    const Vector3 s = mirrorSigns(plane);
    // Rotation axes and planar normals are pseudovectors (-S*u); prismatic axes are polar (S*u).
    const bool is_axial =
        (type == Joint::kRevolute || type == Joint::kContinuous || type == Joint::kPlanar);
    const float sign = is_axial ? -1.0F : 1.0F;
    return {cleanZero(sign * s.x * axis_vec.x), cleanZero(sign * s.y * axis_vec.y),
            cleanZero(sign * s.z * axis_vec.z)};
}

Inertia mirrorInertia(const Inertia& inertia, MirrorAxis axis) {
    const Vector3 s = mirrorSigns(axis);
    return Inertia(inertia.ixx, inertia.iyy, inertia.izz, cleanZero(inertia.ixy * s.x * s.y),
                   cleanZero(inertia.ixz * s.x * s.z), cleanZero(inertia.iyz * s.y * s.z));
}

std::pair<std::string, std::string> suggestMirrorNaming(const std::string& name, MirrorAxis axis) {
    static const std::pair<const char*, const char*> kYPairs[] = {
        {"left", "right"}, {"right", "left"}, {"Left", "Right"}, {"Right", "Left"},
        {"LEFT", "RIGHT"}, {"RIGHT", "LEFT"}, {"l_", "r_"},      {"r_", "l_"},
        {"L_", "R_"},      {"R_", "L_"},      {"_l", "_r"},      {"_r", "_l"},
        {"_L", "_R"},      {"_R", "_L"},
    };
    static const std::pair<const char*, const char*> kXPairs[] = {
        {"front", "back"}, {"back", "front"}, {"Front", "Back"}, {"Back", "Front"},
        {"FRONT", "BACK"}, {"BACK", "FRONT"}, {"rear", "front"}, {"Rear", "Front"},
        {"REAR", "FRONT"}, {"f_", "b_"},      {"b_", "f_"},      {"F_", "B_"},
        {"B_", "F_"},      {"_f", "_b"},      {"_b", "_f"},      {"_F", "_B"},
        {"_B", "_F"},
    };
    static const std::pair<const char*, const char*> kZPairs[] = {
        {"top", "bottom"},  {"bottom", "top"},  {"Top", "Bottom"},  {"Bottom", "Top"},
        {"TOP", "BOTTOM"},  {"BOTTOM", "TOP"},  {"upper", "lower"}, {"lower", "upper"},
        {"Upper", "Lower"}, {"Lower", "Upper"}, {"UPPER", "LOWER"}, {"LOWER", "UPPER"},
    };

    auto matchFirst = [&](const auto& pairs) -> std::pair<std::string, std::string> {
        for (const auto& [find_tok, replace_tok] : pairs) {
            if (containsMirrorToken(name, find_tok)) {
                return {find_tok, replace_tok};
            }
        }
        return {"", ""};
    };

    switch (axis) {
        case MirrorAxis::kX:
            return matchFirst(kXPairs);
        case MirrorAxis::kY:
            return matchFirst(kYPairs);
        case MirrorAxis::kZ:
            return matchFirst(kZPairs);
    }
    return {"", ""};
}

std::string applyMirrorName(const std::string& name, const std::string& find_str,
                            const std::string& replace_str) {
    if (find_str.empty()) return name;
    const bool prefix_marker = isShortPrefixMarker(find_str);
    const bool suffix_marker = isShortSuffixMarker(find_str);

    std::string out;
    out.reserve(name.size());
    size_t pos = 0;
    while (pos < name.size()) {
        size_t found = name.find(find_str, pos);
        if (found == std::string::npos) {
            out.append(name, pos, std::string::npos);
            break;
        }
        bool valid_match = true;
        if (prefix_marker) {
            valid_match = (found == 0 || name[found - 1] == '_');
        } else if (suffix_marker) {
            const size_t end = found + find_str.size();
            valid_match = (end == name.size() || name[end] == '_');
        }
        if (valid_match) {
            out.append(name, pos, found - pos);
            out.append(replace_str);
            pos = found + find_str.size();
        } else {
            out.append(name, pos, found - pos + 1);
            pos = found + 1;
        }
    }
    return out;
}

std::string uniqueMirrorName(const std::string& orig, const std::string& find_str,
                             const std::string& replace_str,
                             const std::set<std::string>& existing) {
    std::string candidate = applyMirrorName(orig, find_str, replace_str);
    if (candidate.empty()) {
        candidate = orig;
    }
    return deduplicateName(candidate, existing, "_mirrored");
}

JointNodePtr cloneSubtree(const LinkNodePtr& source, const LinkNodePtr& attach_parent,
                          const RobotPtr& robot) {
    return cloneSubtreeImpl(source, attach_parent, robot, nullptr);
}

JointNodePtr mirrorSubtree(const LinkNodePtr& source, const LinkNodePtr& attach_parent,
                           const RobotPtr& robot, const MirrorOptions& options) {
    return cloneSubtreeImpl(source, attach_parent, robot, &options);
}

}  // namespace urdf
