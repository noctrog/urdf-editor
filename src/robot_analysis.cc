#include <fmt/format.h>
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
#include <type_traits>
#include <utility>

namespace urdf {

Inertia computeInertia(float mass, const Geometry& geometry) {
    return std::visit(
        [mass]([[maybe_unused]] const auto& shape) -> Inertia {
            using T = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<T, Box>) {
                float x2 = shape.size.x * shape.size.x;
                float y2 = shape.size.y * shape.size.y;
                float z2 = shape.size.z * shape.size.z;
                float k = mass / 12.0f;
                return Inertia(k * (y2 + z2), k * (x2 + z2), k * (x2 + y2), 0, 0, 0);
            } else if constexpr (std::is_same_v<T, Cylinder>) {
                float r2 = shape.radius * shape.radius;
                float h2 = shape.length * shape.length;
                float ixx = mass / 12.0f * (3.0f * r2 + h2);
                float izz = mass * r2 / 2.0f;
                return Inertia(ixx, ixx, izz, 0, 0, 0);
            } else if constexpr (std::is_same_v<T, Sphere>) {
                float r2 = shape.radius * shape.radius;
                float val = 2.0f / 5.0f * mass * r2;
                return Inertia(val, val, val, 0, 0, 0);
            } else {
                return Inertia(0, 0, 0, 0, 0, 0);
            }
        },
        geometry.shape);
}

namespace {

// Returns true if v is strictly positive and finite.
bool isPositiveFinite(float v) { return std::isfinite(v) && v > 0.0F; }

// Returns true if all three components of v are finite.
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

    // Frees heap-allocated raylib mesh buffers when owned by this ScopedMeshList.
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

    // Borrows meshes from loaded_model when provided, or loads CPU meshes from mesh_geom's file.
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

// Computes the axis-aligned local bounding box over all finite scaled vertices in meshes.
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

bool isFiniteComputedInertial(const ComputedInertial& c) {
    return isPositiveFinite(c.volume) && isFiniteVec3(c.center_of_mass) &&
           isPositiveFinite(c.inertia.ixx) && isPositiveFinite(c.inertia.iyy) &&
           isPositiveFinite(c.inertia.izz) && std::isfinite(c.inertia.ixy) &&
           std::isfinite(c.inertia.ixz) && std::isfinite(c.inertia.iyz);
}

}  // namespace

LocalBounds computeGeometryLocalBounds(const Geometry& geometry, const Model* loaded_model) {
    return std::visit(
        [loaded_model]([[maybe_unused]] const auto& shape) -> LocalBounds {
            using T = std::decay_t<decltype(shape)>;
            LocalBounds out;
            if constexpr (std::is_same_v<T, Box>) {
                if (!isPositiveFinite(shape.size.x) || !isPositiveFinite(shape.size.y) ||
                    !isPositiveFinite(shape.size.z)) {
                    return out;
                }
                const Vector3 half = Vector3Scale(shape.size, 0.5F);
                out.min_pt = Vector3Negate(half);
                out.max_pt = half;
                out.valid = true;
            } else if constexpr (std::is_same_v<T, Cylinder>) {
                if (!isPositiveFinite(shape.radius) || !isPositiveFinite(shape.length)) return out;
                out.min_pt = {-shape.radius, -shape.radius, -shape.length * 0.5F};
                out.max_pt = {shape.radius, shape.radius, shape.length * 0.5F};
                out.valid = true;
            } else if constexpr (std::is_same_v<T, Sphere>) {
                if (!isPositiveFinite(shape.radius)) return out;
                out.min_pt = {-shape.radius, -shape.radius, -shape.radius};
                out.max_pt = {shape.radius, shape.radius, shape.radius};
                out.valid = true;
            } else if constexpr (std::is_same_v<T, Mesh>) {
                if (!isFiniteVec3(shape.scale)) return out;
                ScopedMeshList mesh_list = ScopedMeshList::fromGeometry(shape, loaded_model);
                out = computeMeshesLocalBounds(mesh_list.meshes, shape.scale);
            }
            return out;
        },
        geometry.shape);
}

bool validateCpuMeshFile(const std::string& resolved_path) {
    std::error_code ec;
    if (resolved_path.empty() || !std::filesystem::is_regular_file(resolved_path, ec)) {
        return false;
    }
    Mesh mesh_geom(resolved_path.c_str(), resolved_path);
    ScopedMeshList mesh_list = ScopedMeshList::fromGeometry(mesh_geom, nullptr);
    for (const ::Mesh& m : mesh_list.meshes) {
        if (m.vertices != nullptr && m.vertexCount > 0) {
            return true;
        }
    }
    return false;
}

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
    result.volume = static_cast<float>(std::abs(total_vol));
    result.center_of_mass = {cleanCom(com[0]), cleanCom(com[1]), cleanCom(com[2])};
    result.inertia = Inertia(static_cast<float>(ixx), static_cast<float>(iyy),
                             static_cast<float>(izz), cleanOff(ixy), cleanOff(ixz), cleanOff(iyz));
    if (!isFiniteComputedInertial(result)) {
        return ComputedInertial{};
    }
    result.valid = true;
    return result;
}

ComputedInertial computeGeometryInertial(float mass, const Geometry& geometry,
                                         const std::optional<Origin>& geom_origin,
                                         const Model* loaded_model) {
    ComputedInertial result;
    if (!isPositiveFinite(mass) || !geometry.hasShape()) return result;

    std::visit(
        [&]([[maybe_unused]] const auto& shape) {
            using T = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<T, Box>) {
                if (!isPositiveFinite(shape.size.x) || !isPositiveFinite(shape.size.y) ||
                    !isPositiveFinite(shape.size.z)) {
                    return;
                }
                result.valid = true;
                result.volume = shape.size.x * shape.size.y * shape.size.z;
                result.inertia = computeInertia(mass, geometry);
            } else if constexpr (std::is_same_v<T, Cylinder>) {
                if (!isPositiveFinite(shape.radius) || !isPositiveFinite(shape.length)) return;
                result.valid = true;
                result.volume = PI * shape.radius * shape.radius * shape.length;
                result.inertia = computeInertia(mass, geometry);
            } else if constexpr (std::is_same_v<T, Sphere>) {
                if (!isPositiveFinite(shape.radius)) return;
                result.valid = true;
                result.volume = (4.0F / 3.0F) * PI * shape.radius * shape.radius * shape.radius;
                result.inertia = computeInertia(mass, geometry);
            } else if constexpr (std::is_same_v<T, Mesh>) {
                ScopedMeshList mesh_list = ScopedMeshList::fromGeometry(shape, loaded_model);
                result = computeMeshInertia(mass, mesh_list.meshes, shape.scale);
            }
        },
        geometry.shape);

    if (result.valid && geom_origin) {
        const Matrix rot = MatrixRotateZYX(geom_origin->rpy);
        result.center_of_mass = Vector3Transform(result.center_of_mass, geom_origin->toMatrix());
        result.inertia = rotateInertia(result.inertia, rot);
    }
    if (result.valid && !isFiniteComputedInertial(result)) {
        return ComputedInertial{};
    }
    return result;
}

std::optional<Collision> fitCollisionFromVisual(const Visual& visual, FitCollisionShape shape,
                                                const Model* visual_model) {
    if (!visual.geometry.hasShape()) return std::nullopt;

    auto isValidFittedCollision = [](const Collision& c) -> bool {
        if (c.origin) {
            if (!isFiniteVec3(c.origin->xyz) || !isFiniteVec3(c.origin->rpy)) return false;
        }
        if (const auto* b = c.geometry.as<Box>()) {
            return isPositiveFinite(b->size.x) && isPositiveFinite(b->size.y) &&
                   isPositiveFinite(b->size.z);
        }
        if (const auto* cyl = c.geometry.as<Cylinder>()) {
            return isPositiveFinite(cyl->radius) && isPositiveFinite(cyl->length);
        }
        if (const auto* sph = c.geometry.as<Sphere>()) {
            return isPositiveFinite(sph->radius);
        }
        return c.geometry.hasShape();
    };

    Collision col;
    if (shape == FitCollisionShape::kCopyVisual) {
        col.origin = visual.origin;
        col.geometry = visual.geometry;
        return isValidFittedCollision(col) ? std::optional<Collision>(std::move(col))
                                           : std::nullopt;
    }

    constexpr float kMinFittedDim = 0.001F;
    const Origin vis_origin = visual.origin.value_or(Origin{});
    if (!isFiniteVec3(vis_origin.xyz) || !isFiniteVec3(vis_origin.rpy)) return std::nullopt;
    const Matrix vis_mat = vis_origin.toMatrix();

    if (const auto* mesh = visual.geometry.as<Mesh>()) {
        ScopedMeshList mesh_list = ScopedMeshList::fromGeometry(*mesh, visual_model);
        const LocalBounds bounds = computeMeshesLocalBounds(mesh_list.meshes, mesh->scale);
        if (!bounds.valid) return std::nullopt;

        const Vector3 center = {
            static_cast<float>(0.5 * (static_cast<double>(bounds.min_pt.x) + bounds.max_pt.x)),
            static_cast<float>(0.5 * (static_cast<double>(bounds.min_pt.y) + bounds.max_pt.y)),
            static_cast<float>(0.5 * (static_cast<double>(bounds.min_pt.z) + bounds.max_pt.z)),
        };
        const Vector3 size = {
            std::max(static_cast<float>(static_cast<double>(bounds.max_pt.x) - bounds.min_pt.x),
                     kMinFittedDim),
            std::max(static_cast<float>(static_cast<double>(bounds.max_pt.y) - bounds.min_pt.y),
                     kMinFittedDim),
            std::max(static_cast<float>(static_cast<double>(bounds.max_pt.z) - bounds.min_pt.z),
                     kMinFittedDim),
        };
        if (!isFiniteVec3(center) || !isPositiveFinite(size.x) || !isPositiveFinite(size.y) ||
            !isPositiveFinite(size.z)) {
            return std::nullopt;
        }

        const Vector3 world_center = Vector3Transform(center, vis_mat);
        if (!isFiniteVec3(world_center)) return std::nullopt;
        if (world_center.x != 0.0F || world_center.y != 0.0F || world_center.z != 0.0F ||
            vis_origin.rpy.x != 0.0F || vis_origin.rpy.y != 0.0F || vis_origin.rpy.z != 0.0F) {
            col.origin = Origin(world_center, vis_origin.rpy);
        }

        if (shape == FitCollisionShape::kBoundingBox) {
            col.geometry = Geometry(Box(size));
            return isValidFittedCollision(col) ? std::optional<Collision>(std::move(col))
                                               : std::nullopt;
        }
        if (shape == FitCollisionShape::kBoundingCylinder) {
            double max_r = 0.0;
            forEachScaledVertex(mesh_list.meshes, mesh->scale, [&](const Vector3& p) {
                const double dx = static_cast<double>(p.x) - center.x;
                const double dy = static_cast<double>(p.y) - center.y;
                max_r = std::max(max_r, std::hypot(dx, dy));
            });
            col.geometry = Geometry(
                Cylinder(std::max(static_cast<float>(max_r), kMinFittedDim * 0.5F), size.z));
            return isValidFittedCollision(col) ? std::optional<Collision>(std::move(col))
                                               : std::nullopt;
        }
        if (shape == FitCollisionShape::kBoundingSphere) {
            double max_r = 0.0;
            forEachScaledVertex(mesh_list.meshes, mesh->scale, [&](const Vector3& p) {
                const double dx = static_cast<double>(p.x) - center.x;
                const double dy = static_cast<double>(p.y) - center.y;
                const double dz = static_cast<double>(p.z) - center.z;
                max_r = std::max(max_r, std::hypot(std::hypot(dx, dy), dz));
            });
            col.geometry =
                Geometry(Sphere(std::max(static_cast<float>(max_r), kMinFittedDim * 0.5F)));
            return isValidFittedCollision(col) ? std::optional<Collision>(std::move(col))
                                               : std::nullopt;
        }
        return std::nullopt;
    }

    // Primitive visual -> fitted primitive collision.
    const LocalBounds bounds = computeGeometryLocalBounds(visual.geometry, visual_model);
    if (!bounds.valid) return std::nullopt;
    col.origin = visual.origin;
    const Vector3 size = {
        std::max(static_cast<float>(static_cast<double>(bounds.max_pt.x) - bounds.min_pt.x),
                 kMinFittedDim),
        std::max(static_cast<float>(static_cast<double>(bounds.max_pt.y) - bounds.min_pt.y),
                 kMinFittedDim),
        std::max(static_cast<float>(static_cast<double>(bounds.max_pt.z) - bounds.min_pt.z),
                 kMinFittedDim),
    };
    if (!isPositiveFinite(size.x) || !isPositiveFinite(size.y) || !isPositiveFinite(size.z)) {
        return std::nullopt;
    }
    if (shape == FitCollisionShape::kBoundingBox) {
        col.geometry = Geometry(Box(size));
    } else if (shape == FitCollisionShape::kBoundingCylinder) {
        if (const auto* src_cyl = visual.geometry.as<Cylinder>()) {
            col.geometry = Geometry(Cylinder(src_cyl->radius, src_cyl->length));
        } else if (const auto* src_sph = visual.geometry.as<Sphere>()) {
            col.geometry = Geometry(Cylinder(src_sph->radius, src_sph->radius * 2.0F));
        } else {
            const double r =
                std::hypot(static_cast<double>(size.x) * 0.5, static_cast<double>(size.y) * 0.5);
            col.geometry = Geometry(Cylinder(static_cast<float>(r), size.z));
        }
    } else if (shape == FitCollisionShape::kBoundingSphere) {
        double r = 0.0;
        if (const auto* src_sph = visual.geometry.as<Sphere>()) {
            r = src_sph->radius;
        } else if (const auto* src_cyl = visual.geometry.as<Cylinder>()) {
            r = std::hypot(static_cast<double>(src_cyl->radius),
                           static_cast<double>(src_cyl->length) * 0.5);
        } else {
            r = 0.5 * std::hypot(std::hypot(static_cast<double>(size.x), size.y), size.z);
        }
        col.geometry = Geometry(Sphere(std::max(static_cast<float>(r), kMinFittedDim * 0.5F)));
    }
    return isValidFittedCollision(col) ? std::optional<Collision>(std::move(col)) : std::nullopt;
}

namespace {

// World-space oriented bounding box or sphere used for pairwise self-collision SAT checks.
struct WorldCollisionShape {
    Vector3 center{};
    Vector3 axes[3]{};
    float half[3]{};
    float bound_radius = 0.0F;
    bool is_sphere = false;
};

// Transforms the 8 corners of local by world_mat and expands stats's world bounding box.
// Returns false if any transformed corner overflows finite float range.
bool expandWorldBounds(const LocalBounds& local, const Matrix& world_mat, RobotStats& stats) {
    if (!local.valid) return false;
    const float xs[2] = {local.min_pt.x, local.max_pt.x};
    const float ys[2] = {local.min_pt.y, local.max_pt.y};
    const float zs[2] = {local.min_pt.z, local.max_pt.z};
    Vector3 g_min{};
    Vector3 g_max{};
    bool first = true;
    for (float x : xs) {
        for (float y : ys) {
            for (float z : zs) {
                const Vector3 p = Vector3Transform(Vector3{x, y, z}, world_mat);
                if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
                    return false;
                }
                if (first) {
                    g_min = p;
                    g_max = p;
                    first = false;
                } else {
                    g_min.x = std::min(g_min.x, p.x);
                    g_min.y = std::min(g_min.y, p.y);
                    g_min.z = std::min(g_min.z, p.z);
                    g_max.x = std::max(g_max.x, p.x);
                    g_max.y = std::max(g_max.y, p.y);
                    g_max.z = std::max(g_max.z, p.z);
                }
            }
        }
    }
    if (!stats.has_bounds) {
        stats.bounds_min = g_min;
        stats.bounds_max = g_max;
        stats.has_bounds = true;
    } else {
        stats.bounds_min.x = std::min(stats.bounds_min.x, g_min.x);
        stats.bounds_min.y = std::min(stats.bounds_min.y, g_min.y);
        stats.bounds_min.z = std::min(stats.bounds_min.z, g_min.z);
        stats.bounds_max.x = std::max(stats.bounds_max.x, g_max.x);
        stats.bounds_max.y = std::max(stats.bounds_max.y, g_max.y);
        stats.bounds_max.z = std::max(stats.bounds_max.z, g_max.z);
    }
    return true;
}

// Tests whether sphere sph strictly penetrates oriented box obb beyond contact tolerance eps.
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

// Performs the 15-axis Separating Axis Theorem overlap test between OBBs a and b with margin eps.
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

// Broad-phase sphere check followed by narrow-phase sphere/OBB overlap test between a and b.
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
        auto accumulate = [&](const Geometry& geom, const std::optional<Origin>& origin,
                              const Model* loaded) {
            const LocalBounds local = computeGeometryLocalBounds(geom, loaded);
            if (!local.valid) {
                ++stats.skipped_geometries;
                return;
            }
            const Matrix local_mat = origin ? origin->toMatrix() : MatrixIdentity();
            const Matrix world_mat = MatrixMultiply(local_mat, link->w_T_l);
            if (!expandWorldBounds(local, world_mat, stats)) {
                ++stats.skipped_geometries;
            }
        };
        for (size_t i = 0; i < link->link.visual.size(); ++i) {
            accumulate(link->link.visual[i].geometry, link->link.visual[i].origin,
                       link->visualModel(i));
        }
        for (size_t i = 0; i < link->link.collision.size(); ++i) {
            accumulate(link->link.collision[i].geometry, link->link.collision[i].origin,
                       link->collisionModel(i));
        }
    });

    robot.forEveryJoint([&](const JointNodePtr& joint) {
        ++stats.joint_count;
        if (joint->joint.isArticulated() && !joint->joint.isMimic()) {
            ++stats.dof_count;
        }
    });

    if (stats.has_bounds) {
        const double sx =
            static_cast<double>(stats.bounds_max.x) - static_cast<double>(stats.bounds_min.x);
        const double sy =
            static_cast<double>(stats.bounds_max.y) - static_cast<double>(stats.bounds_min.y);
        const double sz =
            static_cast<double>(stats.bounds_max.z) - static_cast<double>(stats.bounds_min.z);
        if (!std::isfinite(sx) || !std::isfinite(sy) || !std::isfinite(sz) ||
            std::abs(sx) > static_cast<double>(FLT_MAX) ||
            std::abs(sy) > static_cast<double>(FLT_MAX) ||
            std::abs(sz) > static_cast<double>(FLT_MAX)) {
            stats.has_bounds = false;
            stats.bounds_min = Vector3Zero();
            stats.bounds_max = Vector3Zero();
            stats.bounds_size = Vector3Zero();
        } else {
            stats.bounds_size = {static_cast<float>(sx), static_cast<float>(sy),
                                 static_cast<float>(sz)};
        }
    }
    return stats;
}

SelfCollisionReport detectSelfCollisionsDetailed(const Robot& robot) {
    SelfCollisionReport report;
    if (!robot.getRoot()) return report;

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
        ++report.links_with_collision;
        LinkCollisionData entry;
        entry.link = link;
        for (size_t i = 0; i < link->link.collision.size(); ++i) {
            ++report.collision_geometries;
            const Collision& col = link->link.collision[i];
            const LocalBounds local =
                computeGeometryLocalBounds(col.geometry, link->collisionModel(i));
            if (!local.valid) {
                report.skipped_geometries.push_back(fmt::format(
                    "Link '{}' collision {}: unreadable or invalid geometry", link->link.name, i));
                continue;
            }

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

            if (const auto* sph = col.geometry.as<Sphere>()) {
                shape.is_sphere = true;
                shape.bound_radius = sph->radius;
            } else {
                shape.bound_radius = Vector3Length(half_v);
            }
            if (axes_ok && isFiniteVec3(half_v) && isPositiveFinite(shape.bound_radius)) {
                entry.shapes.push_back(shape);
            } else {
                report.skipped_geometries.push_back(
                    fmt::format("Link '{}' collision {}: non-finite or degenerate transform/bounds",
                                link->link.name, i));
            }
        }
        if (!entry.shapes.empty()) {
            collidable.push_back(std::move(entry));
        }
    });

    for (size_t i = 0; i < collidable.size(); ++i) {
        for (size_t j = i + 1; j < collidable.size(); ++j) {
            ++report.candidate_pairs;
            const LinkNode* pa = std::min(collidable[i].link.get(), collidable[j].link.get());
            const LinkNode* pb = std::max(collidable[i].link.get(), collidable[j].link.get());
            if (adjacent.count({pa, pb}) > 0) {
                ++report.excluded_adjacent_pairs;
                continue;
            }
            ++report.tested_pairs;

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
                report.pairs.push_back(SelfCollisionPair{collidable[i].link, collidable[j].link});
            }
        }
    }
    return report;
}

std::vector<SelfCollisionPair> detectSelfCollisions(const Robot& robot) {
    return detectSelfCollisionsDetailed(robot).pairs;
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

}  // namespace urdf
