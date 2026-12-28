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
#include <mutex>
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
    // Raylib CPU meshes (borrowed from loaded_model when owned is false).
    std::vector<::Mesh> meshes;
    // True when this wrapper owns the heap-allocated mesh buffers and must free them.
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

// Double-precision mass properties accumulated before final float32 narrowing and physical check.
struct DoubleInertial {
    // True when volume, com, and I hold valid finite mass properties.
    bool valid = false;
    // Enclosed geometric volume in cubic meters.
    double volume = 0.0;
    // Center-of-mass coordinates (x, y, z) in meters.
    double com[3] = {0.0, 0.0, 0.0};
    // Per-axis magnitude scale used to snap numerical cancellation noise to zero.
    double com_scale[3] = {0.0, 0.0, 0.0};
    // Symmetric 3x3 inertia tensor about com (kg*m^2).
    double I[3][3] = {};
    // Cached local-frame AABB reused during multi-part overlap checks.
    LocalBounds local_bounds;
};

// Rotates a 3x3 symmetric double inertia tensor by Rz(yaw)*Ry(pitch)*Rx(roll): I' = R * I * R^T,
// and applies the rigid origin transform to com in double precision.
void applyOriginToDoubleInertial(DoubleInertial& d, const Origin& origin) {
    const double cr = std::cos(static_cast<double>(origin.rpy.x));
    const double sr = std::sin(static_cast<double>(origin.rpy.x));
    const double cp = std::cos(static_cast<double>(origin.rpy.y));
    const double sp = std::sin(static_cast<double>(origin.rpy.y));
    const double cy = std::cos(static_cast<double>(origin.rpy.z));
    const double sy = std::sin(static_cast<double>(origin.rpy.z));
    const double r[3][3] = {
        {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr},
        {sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr},
        {-sp, cp * sr, cp * cr},
    };

    const double old_com[3] = {d.com[0], d.com[1], d.com[2]};
    const double tx[3] = {origin.xyz.x, origin.xyz.y, origin.xyz.z};
    for (int i = 0; i < 3; ++i) {
        const double rot_c = r[i][0] * old_com[0] + r[i][1] * old_com[1] + r[i][2] * old_com[2];
        d.com[i] = rot_c + tx[i];
        d.com_scale[i] = std::max({d.com_scale[i], std::abs(rot_c), std::abs(tx[i])});
    }

    double out[3][3] = {};
    for (int i = 0; i < 3; ++i) {
        for (int j = i; j < 3; ++j) {
            double sum = 0.0;
            for (int a = 0; a < 3; ++a) {
                for (int b = 0; b < 3; ++b) {
                    sum += r[i][a] * d.I[a][b] * r[j][b];
                }
            }
            out[i][j] = sum;
            out[j][i] = sum;
        }
    }
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            d.I[i][j] = out[i][j];
        }
    }
}

// Narrows validated double-precision mass properties to float32 ComputedInertial, zeroing
// negligible numerical noise and verifying physical tensor validity.
ComputedInertial finalizeDoubleInertial(const DoubleInertial& d) {
    if (!d.valid || !std::isfinite(d.volume) || !(d.volume > 0.0)) return ComputedInertial{};
    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(d.com[i])) return ComputedInertial{};
        for (int j = 0; j < 3; ++j) {
            if (!std::isfinite(d.I[i][j])) return ComputedInertial{};
        }
    }
    if (!(d.I[0][0] > 0.0) || !(d.I[1][1] > 0.0) || !(d.I[2][2] > 0.0)) return ComputedInertial{};

    const double trace = d.I[0][0] + d.I[1][1] + d.I[2][2];
    const double off_eps = 1e-12 * trace;
    auto cleanComAxis = [](double v, double axis_scale) {
        return (std::abs(v) < 1e-12 * axis_scale) ? 0.0F : static_cast<float>(v);
    };
    auto cleanOff = [off_eps](double v) {
        return (std::abs(v) < off_eps) ? 0.0F : static_cast<float>(v);
    };

    ComputedInertial result;
    result.volume = static_cast<float>(d.volume);
    result.center_of_mass = {cleanComAxis(d.com[0], d.com_scale[0]),
                             cleanComAxis(d.com[1], d.com_scale[1]),
                             cleanComAxis(d.com[2], d.com_scale[2])};
    result.inertia = Inertia(static_cast<float>(d.I[0][0]), static_cast<float>(d.I[1][1]),
                             static_cast<float>(d.I[2][2]), cleanOff(d.I[0][1]),
                             cleanOff(d.I[0][2]), cleanOff(d.I[1][2]));
    if (!isPositiveFinite(result.volume) || !isFiniteVec3(result.center_of_mass) ||
        !isPhysicalInertia(result.inertia)) {
        return ComputedInertial{};
    }
    result.valid = true;
    return result;
}

// Computes exact volume, center of mass, and inertia tensor of closed meshes in double precision.
DoubleInertial computeMeshInertiaDouble(double mass, const std::vector<::Mesh>& meshes,
                                        Vector3 scale);
// Computes double-precision mass properties for any geometry and transforms them by geom_origin.
DoubleInertial computeGeometryInertialDouble(double mass, const Geometry& geometry,
                                             const std::optional<Origin>& geom_origin,
                                             const Model* loaded_model);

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

// Symmetric 3x3 Jacobi eigendecomposition of a stored Inertia tensor.
// Writes principal moments into evals[0..2] and right-handed eigenvector columns (det == +1)
// into evecs.
void jacobiInertiaEigen(const Inertia& inertia, double evals[3], double evecs[3][3]) {
    double a[3][3] = {
        {inertia.ixx, inertia.ixy, inertia.ixz},
        {inertia.ixy, inertia.iyy, inertia.iyz},
        {inertia.ixz, inertia.iyz, inertia.izz},
    };
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            evecs[i][j] = (i == j) ? 1.0 : 0.0;
        }
    }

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
            const double vrp = evecs[r][p];
            const double vrq = evecs[r][q];
            evecs[r][p] = c * vrp - s * vrq;
            evecs[r][q] = s * vrp + c * vrq;
        }
    }
    evals[0] = a[0][0];
    evals[1] = a[1][1];
    evals[2] = a[2][2];
}

// Summary of pairwise geometry overlap across InertiaPartSpec entries.
struct PartOverlapSummary {
    // True if any pair of parts overlaps beyond contact tolerance.
    bool has_overlap = false;
    // True if overlap was only detected via OBB approximations (Cylinder or Mesh).
    bool is_approximate = false;
    // Overlapping input part index pairs with per-pair approximation provenance (capped).
    std::vector<InertiaOverlapPair> pairs;
    // Total number of confirmed exact overlapping pairs detected.
    size_t total_confirmed_pairs = 0;
    // Total number of OBB-approximate suspected overlapping pairs detected.
    size_t total_approximate_pairs = 0;
};

// Tests pairs of combined-inertia parts for overlap to warn about double-counted mass.
PartOverlapSummary analyzePartOverlaps(const std::vector<InertiaPartSpec>& parts,
                                       const std::vector<DoubleInertial>& unit_parts);

}  // namespace

InertiaValidity classifyPhysicalInertia(const Inertia& inertia) {
    if (!isPositiveFinite(inertia.ixx) || !isPositiveFinite(inertia.iyy) ||
        !isPositiveFinite(inertia.izz) || !std::isfinite(inertia.ixy) ||
        !std::isfinite(inertia.ixz) || !std::isfinite(inertia.iyz)) {
        return InertiaValidity::kNotPositiveDefinite;
    }
    const double ixx = inertia.ixx;
    const double iyy = inertia.iyy;
    const double izz = inertia.izz;
    const double ixy = inertia.ixy;
    const double ixz = inertia.ixz;
    const double iyz = inertia.iyz;
    const double d2 = ixx * iyy - ixy * ixy;
    const double d3 = ixx * (iyy * izz - iyz * iyz) - ixy * (ixy * izz - iyz * ixz) +
                      ixz * (ixy * iyz - iyy * ixz);
    if (!(d2 > 0.0) || !(d3 > 0.0)) return InertiaValidity::kNotPositiveDefinite;

    double evals[3] = {};
    double evecs[3][3] = {};
    jacobiInertiaEigen(inertia, evals, evecs);
    if (!std::isfinite(evals[0]) || !std::isfinite(evals[1]) || !std::isfinite(evals[2]) ||
        !(evals[0] > 0.0) || !(evals[1] > 0.0) || !(evals[2] > 0.0)) {
        return InertiaValidity::kNotPositiveDefinite;
    }
    const double tol = 1e-6 * (evals[0] + evals[1] + evals[2]);
    if (evals[0] + evals[1] < evals[2] - tol || evals[0] + evals[2] < evals[1] - tol ||
        evals[1] + evals[2] < evals[0] - tol) {
        return InertiaValidity::kTriangleViolation;
    }
    return InertiaValidity::kValid;
}

bool isPhysicalInertia(const Inertia& inertia) {
    return classifyPhysicalInertia(inertia) == InertiaValidity::kValid;
}

namespace {

// Process-wide mutex-protected cache of unscaled CPU mesh LocalBounds keyed by
// (resolved_path, file_size, mtime) so repeated headless bounds/kinematics checks do not re-parse
// unchanged mesh files via Assimp. Only successful loads whose metadata remained stable across
// reading are cached; same-size replacements preserving mtime are not detected.
LocalBounds loadCachedMeshUnitBounds(const std::string& resolved_path) {
    struct CacheEntry {
        // File byte length captured when bounds were computed.
        uintmax_t file_size = 0;
        // Filesystem last-write timestamp ticks used to detect in-place edits.
        int64_t mtime_ticks = 0;
        // Cached unscaled local-space AABB (always valid; failed loads are never cached).
        LocalBounds bounds;
    };
    static std::mutex cache_mu;
    static std::map<std::string, CacheEntry> cache;

    auto readMetadata = [](const std::string& path, uintmax_t& out_size,
                           int64_t& out_ticks) -> bool {
        std::error_code ec;
        if (path.empty() || !std::filesystem::is_regular_file(path, ec) || ec) return false;
        out_size = std::filesystem::file_size(path, ec);
        if (ec) return false;
        const auto mtime = std::filesystem::last_write_time(path, ec);
        if (ec) return false;
        out_ticks = static_cast<int64_t>(mtime.time_since_epoch().count());
        return true;
    };

    uintmax_t fsize = 0;
    int64_t ticks = 0;
    if (!readMetadata(resolved_path, fsize, ticks)) {
        return LocalBounds{};
    }

    {
        std::lock_guard<std::mutex> lock(cache_mu);
        if (auto it = cache.find(resolved_path);
            it != cache.end() && it->second.file_size == fsize && it->second.mtime_ticks == ticks) {
            return it->second.bounds;
        }
    }

    LocalBounds computed;
    Vector3 mn{};
    Vector3 mx{};
    if (LoadMeshBoundsFromFile(resolved_path, mn, mx)) {
        computed.min_pt = mn;
        computed.max_pt = mx;
        computed.valid = true;
    }

    // Re-check file metadata after import and skip negative caching so transient I/O errors or
    // mid-read replacements cannot pin invalid/stale bounds.
    uintmax_t post_size = 0;
    int64_t post_ticks = 0;
    if (computed.valid && readMetadata(resolved_path, post_size, post_ticks) &&
        post_size == fsize && post_ticks == ticks) {
        std::lock_guard<std::mutex> lock(cache_mu);
        if (cache.size() >= 512) {
            cache.clear();
        }
        cache[resolved_path] = CacheEntry{fsize, ticks, computed};
    }
    return computed;
}

// Scales unscaled local mesh bounds in double precision, handling negative scale components.
LocalBounds scaleLocalBounds(const LocalBounds& unit, Vector3 scale) {
    LocalBounds out;
    if (!unit.valid || !isFiniteVec3(scale)) return out;
    const double x0 = static_cast<double>(unit.min_pt.x) * static_cast<double>(scale.x);
    const double x1 = static_cast<double>(unit.max_pt.x) * static_cast<double>(scale.x);
    const double y0 = static_cast<double>(unit.min_pt.y) * static_cast<double>(scale.y);
    const double y1 = static_cast<double>(unit.max_pt.y) * static_cast<double>(scale.y);
    const double z0 = static_cast<double>(unit.min_pt.z) * static_cast<double>(scale.z);
    const double z1 = static_cast<double>(unit.max_pt.z) * static_cast<double>(scale.z);
    const double vals[6] = {x0, x1, y0, y1, z0, z1};
    for (double v : vals) {
        if (!std::isfinite(v) || std::abs(v) > static_cast<double>(FLT_MAX)) return out;
    }
    out.min_pt = {static_cast<float>(std::min(x0, x1)), static_cast<float>(std::min(y0, y1)),
                  static_cast<float>(std::min(z0, z1))};
    out.max_pt = {static_cast<float>(std::max(x0, x1)), static_cast<float>(std::max(y0, y1)),
                  static_cast<float>(std::max(z0, z1))};
    out.valid = true;
    return out;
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
                if (loaded_model != nullptr) {
                    ScopedMeshList mesh_list = ScopedMeshList::fromGeometry(shape, loaded_model);
                    out = computeMeshesLocalBounds(mesh_list.meshes, shape.scale);
                } else {
                    out = scaleLocalBounds(loadCachedMeshUnitBounds(shape.resolved_path),
                                           shape.scale);
                }
            }
            return out;
        },
        geometry.shape);
}

LocalBounds computeGeometryWorldBounds(const Geometry& geometry, const Matrix& world_mat,
                                       const Model* loaded_model) {
    LocalBounds out;
    const float mv[16] = {world_mat.m0,  world_mat.m1,  world_mat.m2,  world_mat.m3,
                          world_mat.m4,  world_mat.m5,  world_mat.m6,  world_mat.m7,
                          world_mat.m8,  world_mat.m9,  world_mat.m10, world_mat.m11,
                          world_mat.m12, world_mat.m13, world_mat.m14, world_mat.m15};
    for (float f : mv) {
        if (!std::isfinite(f)) return out;
    }

    auto finishSymmetric = [&](double cx, double cy, double cz, double hx, double hy,
                               double hz) -> LocalBounds {
        LocalBounds b;
        const double mins[3] = {cx - hx, cy - hy, cz - hz};
        const double maxs[3] = {cx + hx, cy + hy, cz + hz};
        for (int i = 0; i < 3; ++i) {
            if (!std::isfinite(mins[i]) || !std::isfinite(maxs[i]) ||
                std::abs(mins[i]) > static_cast<double>(FLT_MAX) ||
                std::abs(maxs[i]) > static_cast<double>(FLT_MAX)) {
                return b;
            }
        }
        b.min_pt = {static_cast<float>(mins[0]), static_cast<float>(mins[1]),
                    static_cast<float>(mins[2])};
        b.max_pt = {static_cast<float>(maxs[0]), static_cast<float>(maxs[1]),
                    static_cast<float>(maxs[2])};
        b.valid = true;
        return b;
    };

    auto norm3 = [](float a, float b, float c) -> double {
        const double da = a;
        const double db = b;
        const double dc = c;
        return std::sqrt(da * da + db * db + dc * dc);
    };
    auto norm2 = [](float a, float b) -> double {
        const double da = a;
        const double db = b;
        return std::sqrt(da * da + db * db);
    };

    const double cx = world_mat.m12;
    const double cy = world_mat.m13;
    const double cz = world_mat.m14;

    if (const auto* sph = geometry.as<Sphere>()) {
        if (!isPositiveFinite(sph->radius)) return out;
        const double r = sph->radius;
        return finishSymmetric(cx, cy, cz, r * norm3(world_mat.m0, world_mat.m4, world_mat.m8),
                               r * norm3(world_mat.m1, world_mat.m5, world_mat.m9),
                               r * norm3(world_mat.m2, world_mat.m6, world_mat.m10));
    }

    if (const auto* cyl = geometry.as<Cylinder>()) {
        if (!isPositiveFinite(cyl->radius) || !isPositiveFinite(cyl->length)) return out;
        const double r = cyl->radius;
        const double hl = 0.5 * static_cast<double>(cyl->length);
        const double hx = hl * std::abs(static_cast<double>(world_mat.m8)) +
                          r * norm2(world_mat.m0, world_mat.m4);
        const double hy = hl * std::abs(static_cast<double>(world_mat.m9)) +
                          r * norm2(world_mat.m1, world_mat.m5);
        const double hz = hl * std::abs(static_cast<double>(world_mat.m10)) +
                          r * norm2(world_mat.m2, world_mat.m6);
        return finishSymmetric(cx, cy, cz, hx, hy, hz);
    }

    if (const auto* box = geometry.as<Box>()) {
        if (!isPositiveFinite(box->size.x) || !isPositiveFinite(box->size.y) ||
            !isPositiveFinite(box->size.z)) {
            return out;
        }
        const double bx = 0.5 * static_cast<double>(box->size.x);
        const double by = 0.5 * static_cast<double>(box->size.y);
        const double bz = 0.5 * static_cast<double>(box->size.z);
        const double hx = bx * std::abs(static_cast<double>(world_mat.m0)) +
                          by * std::abs(static_cast<double>(world_mat.m4)) +
                          bz * std::abs(static_cast<double>(world_mat.m8));
        const double hy = bx * std::abs(static_cast<double>(world_mat.m1)) +
                          by * std::abs(static_cast<double>(world_mat.m5)) +
                          bz * std::abs(static_cast<double>(world_mat.m9));
        const double hz = bx * std::abs(static_cast<double>(world_mat.m2)) +
                          by * std::abs(static_cast<double>(world_mat.m6)) +
                          bz * std::abs(static_cast<double>(world_mat.m10));
        return finishSymmetric(cx, cy, cz, hx, hy, hz);
    }

    const LocalBounds local = computeGeometryLocalBounds(geometry, loaded_model);
    if (!local.valid) return out;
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
                if (!isFiniteVec3(p)) return out;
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
    out.min_pt = g_min;
    out.max_pt = g_max;
    out.valid = true;
    return out;
}

bool validateCpuMeshFile(const std::string& resolved_path) {
    return loadCachedMeshUnitBounds(resolved_path).valid;
}

namespace {

DoubleInertial computeMeshInertiaDouble(double mass, const std::vector<::Mesh>& meshes,
                                        Vector3 scale) {
    DoubleInertial result;
    if (!std::isfinite(mass) || !(mass > 0.0)) return result;
    if (!isFiniteVec3(scale) || scale.x == 0.0F || scale.y == 0.0F || scale.z == 0.0F) {
        return result;
    }

    // Shift vertices by the first finite vertex to avoid catastrophic cancellation on far-from-
    // origin CAD meshes, while simultaneously collecting local bounds for reuse in overlap checks.
    double ref[3] = {0.0, 0.0, 0.0};
    bool has_ref = false;
    double bmin[3] = {DBL_MAX, DBL_MAX, DBL_MAX};
    double bmax[3] = {-DBL_MAX, -DBL_MAX, -DBL_MAX};
    for (const ::Mesh& m : meshes) {
        if (!m.vertices || m.vertexCount <= 0) continue;
        for (int i = 0; i < m.vertexCount; ++i) {
            const double px = static_cast<double>(m.vertices[i * 3]) * static_cast<double>(scale.x);
            const double py =
                static_cast<double>(m.vertices[i * 3 + 1]) * static_cast<double>(scale.y);
            const double pz =
                static_cast<double>(m.vertices[i * 3 + 2]) * static_cast<double>(scale.z);
            if (std::isfinite(px) && std::isfinite(py) && std::isfinite(pz)) {
                if (!has_ref) {
                    ref[0] = px;
                    ref[1] = py;
                    ref[2] = pz;
                    has_ref = true;
                }
                bmin[0] = std::min(bmin[0], px);
                bmin[1] = std::min(bmin[1], py);
                bmin[2] = std::min(bmin[2], pz);
                bmax[0] = std::max(bmax[0], px);
                bmax[1] = std::max(bmax[1], py);
                bmax[2] = std::max(bmax[2], pz);
            }
        }
    }
    if (!has_ref) return result;
    const double box_vol = (bmax[0] - bmin[0]) * (bmax[1] - bmin[1]) * (bmax[2] - bmin[2]);
    if (!std::isfinite(box_vol) || !(box_vol > 0.0)) return result;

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

    if (!std::isfinite(total_vol) || std::abs(total_vol) <= 1e-12 * box_vol) return result;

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

    const double ixx = mass * (c_com[1][1] + c_com[2][2]);
    const double iyy = mass * (c_com[0][0] + c_com[2][2]);
    const double izz = mass * (c_com[0][0] + c_com[1][1]);
    const double ixy = -mass * c_com[0][1];
    const double ixz = -mass * c_com[0][2];
    const double iyz = -mass * c_com[1][2];

    if (!(ixx > 0.0) || !(iyy > 0.0) || !(izz > 0.0) || !std::isfinite(ixx) ||
        !std::isfinite(iyy) || !std::isfinite(izz) || !std::isfinite(ixy) || !std::isfinite(ixz) ||
        !std::isfinite(iyz)) {
        return result;
    }

    result.valid = true;
    result.volume = std::abs(total_vol);
    result.local_bounds.valid = true;
    result.local_bounds.min_pt = {static_cast<float>(bmin[0]), static_cast<float>(bmin[1]),
                                  static_cast<float>(bmin[2])};
    result.local_bounds.max_pt = {static_cast<float>(bmax[0]), static_cast<float>(bmax[1]),
                                  static_cast<float>(bmax[2])};
    for (int k = 0; k < 3; ++k) {
        result.com[k] = com_rel[k] + ref[k];
        result.com_scale[k] = std::max(std::abs(ref[k]), std::abs(com_rel[k]));
    }
    result.I[0][0] = ixx;
    result.I[1][1] = iyy;
    result.I[2][2] = izz;
    result.I[0][1] = result.I[1][0] = ixy;
    result.I[0][2] = result.I[2][0] = ixz;
    result.I[1][2] = result.I[2][1] = iyz;
    return result;
}

DoubleInertial computeGeometryInertialDouble(double mass, const Geometry& geometry,
                                             const std::optional<Origin>& geom_origin,
                                             const Model* loaded_model) {
    DoubleInertial result;
    if (!std::isfinite(mass) || !(mass > 0.0) || !geometry.hasShape()) return result;

    constexpr double kPi = 3.14159265358979323846;
    std::visit(
        [&]([[maybe_unused]] const auto& shape) {
            using T = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<T, Box>) {
                if (!isPositiveFinite(shape.size.x) || !isPositiveFinite(shape.size.y) ||
                    !isPositiveFinite(shape.size.z)) {
                    return;
                }
                const double x = shape.size.x;
                const double y = shape.size.y;
                const double z = shape.size.z;
                result.valid = true;
                result.volume = x * y * z;
                result.I[0][0] = mass * (y * y + z * z) / 12.0;
                result.I[1][1] = mass * (x * x + z * z) / 12.0;
                result.I[2][2] = mass * (x * x + y * y) / 12.0;
                const Vector3 half = Vector3Scale(shape.size, 0.5F);
                result.local_bounds = {true, Vector3Negate(half), half};
            } else if constexpr (std::is_same_v<T, Cylinder>) {
                if (!isPositiveFinite(shape.radius) || !isPositiveFinite(shape.length)) return;
                const double r = shape.radius;
                const double l = shape.length;
                result.valid = true;
                result.volume = kPi * r * r * l;
                const double ixy_diag = mass * (3.0 * r * r + l * l) / 12.0;
                result.I[0][0] = ixy_diag;
                result.I[1][1] = ixy_diag;
                result.I[2][2] = 0.5 * mass * r * r;
                result.local_bounds = {true,
                                       {-shape.radius, -shape.radius, -shape.length * 0.5F},
                                       {shape.radius, shape.radius, shape.length * 0.5F}};
            } else if constexpr (std::is_same_v<T, Sphere>) {
                if (!isPositiveFinite(shape.radius)) return;
                const double r = shape.radius;
                result.valid = true;
                result.volume = (4.0 / 3.0) * kPi * r * r * r;
                const double ii = 0.4 * mass * r * r;
                result.I[0][0] = ii;
                result.I[1][1] = ii;
                result.I[2][2] = ii;
                result.local_bounds = {true,
                                       {-shape.radius, -shape.radius, -shape.radius},
                                       {shape.radius, shape.radius, shape.radius}};
            } else if constexpr (std::is_same_v<T, Mesh>) {
                ScopedMeshList mesh_list = ScopedMeshList::fromGeometry(shape, loaded_model);
                result = computeMeshInertiaDouble(mass, mesh_list.meshes, shape.scale);
            }
        },
        geometry.shape);

    if (result.valid && geom_origin) {
        if (!isFiniteVec3(geom_origin->xyz) || !isFiniteVec3(geom_origin->rpy)) {
            return DoubleInertial{};
        }
        applyOriginToDoubleInertial(result, *geom_origin);
    }
    return result;
}

}  // namespace

ComputedInertial computeMeshInertia(float mass, const std::vector<::Mesh>& meshes, Vector3 scale) {
    if (!isPositiveFinite(mass)) return ComputedInertial{};
    return finalizeDoubleInertial(
        computeMeshInertiaDouble(static_cast<double>(mass), meshes, scale));
}

ComputedInertial computeGeometryInertial(float mass, const Geometry& geometry,
                                         const std::optional<Origin>& geom_origin,
                                         const Model* loaded_model) {
    if (!isPositiveFinite(mass)) return ComputedInertial{};
    return finalizeDoubleInertial(computeGeometryInertialDouble(static_cast<double>(mass), geometry,
                                                                geom_origin, loaded_model));
}

ComputedInertial computeCombinedInertial(float total_mass,
                                         const std::vector<InertiaPartSpec>& parts) {
    if (!isPositiveFinite(total_mass) || parts.empty()) return ComputedInertial{};
    if (parts.size() == 1 && !parts[0].mass_fraction.has_value()) {
        if (!parts[0].geometry) return ComputedInertial{};
        return computeGeometryInertial(total_mass, *parts[0].geometry, parts[0].origin,
                                       parts[0].loaded_model);
    }

    const bool has_fractions = parts[0].mass_fraction.has_value();
    std::vector<DoubleInertial> unit_parts;
    unit_parts.reserve(parts.size());
    double total_vol = 0.0;
    double fraction_sum = 0.0;

    for (const InertiaPartSpec& spec : parts) {
        if (!spec.geometry || spec.mass_fraction.has_value() != has_fractions) {
            return ComputedInertial{};
        }
        if (has_fractions) {
            if (!isPositiveFinite(*spec.mass_fraction)) return ComputedInertial{};
            fraction_sum += static_cast<double>(*spec.mass_fraction);
        }
        const DoubleInertial unit =
            computeGeometryInertialDouble(1.0, *spec.geometry, spec.origin, spec.loaded_model);
        if (!unit.valid || !std::isfinite(unit.volume) || !(unit.volume > 0.0)) {
            return ComputedInertial{};
        }
        total_vol += unit.volume;
        unit_parts.push_back(unit);
    }
    if (!std::isfinite(total_vol) || !(total_vol > 0.0)) return ComputedInertial{};
    if (has_fractions && (!std::isfinite(fraction_sum) || std::abs(fraction_sum - 1.0) > 1e-3)) {
        return ComputedInertial{};
    }

    const double total_m = static_cast<double>(total_mass);
    std::vector<double> part_masses(parts.size(), 0.0);
    DoubleInertial combined;
    combined.valid = true;
    combined.volume = total_vol;
    double com_abs_moment[3] = {0.0, 0.0, 0.0};
    for (size_t i = 0; i < parts.size(); ++i) {
        const double weight =
            has_fractions
                ? (static_cast<double>(parts[i].mass_fraction.value_or(0.0F)) / fraction_sum)
                : (unit_parts[i].volume / total_vol);
        part_masses[i] = total_m * weight;
        for (int k = 0; k < 3; ++k) {
            com_abs_moment[k] += part_masses[i] * std::max(std::abs(unit_parts[i].com[k]),
                                                           unit_parts[i].com_scale[k]);
            combined.com[k] += part_masses[i] * unit_parts[i].com[k];
        }
    }
    for (int k = 0; k < 3; ++k) {
        combined.com[k] /= total_m;
        combined.com_scale[k] = com_abs_moment[k] / total_m;
    }

    for (size_t i = 0; i < parts.size(); ++i) {
        const double m = part_masses[i];
        const DoubleInertial& u = unit_parts[i];
        const double dx = u.com[0] - combined.com[0];
        const double dy = u.com[1] - combined.com[1];
        const double dz = u.com[2] - combined.com[2];
        combined.I[0][0] += m * (u.I[0][0] + dy * dy + dz * dz);
        combined.I[1][1] += m * (u.I[1][1] + dx * dx + dz * dz);
        combined.I[2][2] += m * (u.I[2][2] + dx * dx + dy * dy);
        combined.I[0][1] += m * (u.I[0][1] - dx * dy);
        combined.I[0][2] += m * (u.I[0][2] - dx * dz);
        combined.I[1][2] += m * (u.I[1][2] - dy * dz);
    }
    combined.I[1][0] = combined.I[0][1];
    combined.I[2][0] = combined.I[0][2];
    combined.I[2][1] = combined.I[1][2];

    ComputedInertial result = finalizeDoubleInertial(combined);
    if (!result.valid) return ComputedInertial{};
    const PartOverlapSummary ov = analyzePartOverlaps(parts, unit_parts);
    result.has_overlap = ov.has_overlap;
    result.overlap_is_approximate = ov.is_approximate;
    result.overlapping_pairs = ov.pairs;
    result.total_confirmed_overlap_pairs = ov.total_confirmed_pairs;
    result.total_approximate_overlap_pairs = ov.total_approximate_pairs;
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
    // Index in the owning link's collision vector.
    size_t collision_index = 0;
    // Shape center in world coordinates (meters).
    Vector3 center{};
    // Orthonormal local-frame basis vectors in world coordinates.
    Vector3 axes[3]{};
    // OBB half-extents along axes[0..2] (meters).
    float half[3]{};
    // Broad-phase bounding-sphere radius in meters (exact radius when is_sphere is true).
    float bound_radius = 0.0F;
    // True for exact URDF Sphere geometry; false for OBB-represented shapes.
    bool is_sphere = false;
};

// Narrow-phase contact diagnostics returned when two collision shapes overlap.
struct ContactInfo {
    // True when the two shapes strictly penetrate beyond contact tolerance.
    bool colliding = false;
    // Minimum penetration depth in meters.
    float depth = 0.0F;
    // Unit separation normal pointing from shape A toward shape B.
    Vector3 normal{0.0F, 0.0F, 0.0F};
    // Estimated world-space contact witness point (meters).
    Vector3 contact_point{0.0F, 0.0F, 0.0F};
};

// Clips convex polygon poly against half-space dot(p, plane_n) <= plane_d (Sutherland-Hodgman).
std::vector<Vector3> clipPolygonAgainstPlane(const std::vector<Vector3>& poly,
                                             const Vector3& plane_n, float plane_d) {
    std::vector<Vector3> out;
    if (poly.empty()) return out;
    out.reserve(poly.size() + 1);
    for (size_t i = 0; i < poly.size(); ++i) {
        const Vector3& cur = poly[i];
        const Vector3& prev = poly[(i + poly.size() - 1) % poly.size()];
        const float d_cur = Vector3DotProduct(cur, plane_n) - plane_d;
        const float d_prev = Vector3DotProduct(prev, plane_n) - plane_d;
        const bool cur_in = (d_cur <= 1e-5F);
        const bool prev_in = (d_prev <= 1e-5F);
        if (cur_in != prev_in) {
            const float denom = d_prev - d_cur;
            if (std::abs(denom) > 1e-12F) {
                const float t = std::clamp(d_prev / denom, 0.0F, 1.0F);
                out.push_back(Vector3Lerp(prev, cur, t));
            }
        }
        if (cur_in) out.push_back(cur);
    }
    return out;
}

// Computes the contact witness point for a face-axis OBB overlap by clipping the most anti-parallel
// incident face of inc against the 4 side planes of ref's reference face.
Vector3 computeFaceContactPoint(const WorldCollisionShape& ref, int ref_axis, const Vector3& ref_n,
                                const WorldCollisionShape& inc, float depth) {
    // Pick the face on inc whose outward normal is most anti-parallel to ref_n.
    int inc_axis = 0;
    float best_abs_dot = -1.0F;
    float best_dot = 0.0F;
    for (int k = 0; k < 3; ++k) {
        const float d = Vector3DotProduct(inc.axes[k], ref_n);
        if (std::abs(d) > best_abs_dot) {
            best_abs_dot = std::abs(d);
            best_dot = d;
            inc_axis = k;
        }
    }
    const float inc_sign = (best_dot > 0.0F) ? -1.0F : 1.0F;
    const int iu = (inc_axis + 1) % 3;
    const int iv = (inc_axis + 2) % 3;
    const Vector3 inc_center =
        Vector3Add(inc.center, Vector3Scale(inc.axes[inc_axis], inc_sign * inc.half[inc_axis]));
    const Vector3 u_vec = Vector3Scale(inc.axes[iu], inc.half[iu]);
    const Vector3 v_vec = Vector3Scale(inc.axes[iv], inc.half[iv]);

    std::vector<Vector3> poly = {
        Vector3Add(Vector3Add(inc_center, u_vec), v_vec),
        Vector3Add(Vector3Subtract(inc_center, u_vec), v_vec),
        Vector3Subtract(Vector3Subtract(inc_center, u_vec), v_vec),
        Vector3Subtract(Vector3Add(inc_center, u_vec), v_vec),
    };

    const int ru = (ref_axis + 1) % 3;
    const int rv = (ref_axis + 2) % 3;
    const float center_u = Vector3DotProduct(ref.center, ref.axes[ru]);
    const float center_v = Vector3DotProduct(ref.center, ref.axes[rv]);
    poly = clipPolygonAgainstPlane(poly, ref.axes[ru], center_u + ref.half[ru]);
    poly = clipPolygonAgainstPlane(poly, Vector3Negate(ref.axes[ru]), -center_u + ref.half[ru]);
    poly = clipPolygonAgainstPlane(poly, ref.axes[rv], center_v + ref.half[rv]);
    poly = clipPolygonAgainstPlane(poly, Vector3Negate(ref.axes[rv]), -center_v + ref.half[rv]);

    const float ref_face_d = Vector3DotProduct(ref.center, ref_n) + ref.half[ref_axis];
    Vector3 sum = Vector3Zero();
    int count = 0;
    for (const Vector3& pt : poly) {
        const float pen = ref_face_d - Vector3DotProduct(pt, ref_n);
        if (pen >= -1e-4F) {
            // Shift halfway from the incident face back toward the reference face along ref_n.
            sum = Vector3Add(sum, Vector3Add(pt, Vector3Scale(ref_n, 0.5F * std::max(0.0F, pen))));
            ++count;
        }
    }
    if (count > 0) {
        return Vector3Scale(sum, 1.0F / static_cast<float>(count));
    }
    // Numerical fallback if polygon clipped away at grazing angle.
    return Vector3Add(inc_center, Vector3Scale(ref_n, 0.5F * depth));
}

// Computes the midpoint of the closest pair of points between segments [p1,q1] and [p2,q2] in
// double precision so nearly parallel elongated edges do not suffer cancellation.
Vector3 closestSegmentsMidpoint(const Vector3& p1, const Vector3& q1, const Vector3& p2,
                                const Vector3& q2) {
    const double d1x = static_cast<double>(q1.x) - p1.x;
    const double d1y = static_cast<double>(q1.y) - p1.y;
    const double d1z = static_cast<double>(q1.z) - p1.z;
    const double d2x = static_cast<double>(q2.x) - p2.x;
    const double d2y = static_cast<double>(q2.y) - p2.y;
    const double d2z = static_cast<double>(q2.z) - p2.z;
    const double rx = static_cast<double>(p1.x) - p2.x;
    const double ry = static_cast<double>(p1.y) - p2.y;
    const double rz = static_cast<double>(p1.z) - p2.z;

    const double a = d1x * d1x + d1y * d1y + d1z * d1z;
    const double e = d2x * d2x + d2y * d2y + d2z * d2z;
    const double f = d2x * rx + d2y * ry + d2z * rz;
    const double c = d1x * rx + d1y * ry + d1z * rz;
    const double b = d1x * d2x + d1y * d2y + d1z * d2z;
    const double denom = a * e - b * b;

    double s = 0.0;
    double t = 0.0;
    if (a <= 1e-18 && e <= 1e-18) {
        s = 0.0;
        t = 0.0;
    } else if (a <= 1e-18) {
        s = 0.0;
        t = std::clamp(f / e, 0.0, 1.0);
    } else if (e <= 1e-18) {
        t = 0.0;
        s = std::clamp(-c / a, 0.0, 1.0);
    } else if (denom <= 1e-12 * a * e) {
        // Nearly parallel segments: pick the midpoint of segment 2's projection onto segment 1.
        const double t0 = std::clamp(-c / a, 0.0, 1.0);
        const double t1 = std::clamp((b - c) / a, 0.0, 1.0);
        s = 0.5 * (t0 + t1);
        t = std::clamp((b * s + f) / e, 0.0, 1.0);
    } else {
        s = std::clamp((b * f - c * e) / denom, 0.0, 1.0);
        t = (b * s + f) / e;
        if (t < 0.0) {
            t = 0.0;
            s = std::clamp(-c / a, 0.0, 1.0);
        } else if (t > 1.0) {
            t = 1.0;
            s = std::clamp((b - c) / a, 0.0, 1.0);
        }
    }

    const double c1x = p1.x + d1x * s;
    const double c1y = p1.y + d1y * s;
    const double c1z = p1.z + d1z * s;
    const double c2x = p2.x + d2x * t;
    const double c2y = p2.y + d2y * t;
    const double c2z = p2.z + d2z * t;
    return Vector3{static_cast<float>(0.5 * (c1x + c2x)), static_cast<float>(0.5 * (c1y + c2y)),
                   static_cast<float>(0.5 * (c1z + c2z))};
}

// Computes the contact witness point for an edge-edge SAT overlap from the closest points
// between the supporting edges of OBBs a and b along axis_a and axis_b.
Vector3 computeEdgeContactPoint(const WorldCollisionShape& a, int axis_a,
                                const WorldCollisionShape& b, int axis_b, const Vector3& normal) {
    auto supportingEdge = [](const WorldCollisionShape& box, int edge_axis, const Vector3& dir,
                             Vector3& out_p, Vector3& out_q) {
        Vector3 mid = box.center;
        for (int k = 0; k < 3; ++k) {
            if (k == edge_axis) continue;
            const float sign = (Vector3DotProduct(dir, box.axes[k]) >= 0.0F) ? 1.0F : -1.0F;
            mid = Vector3Add(mid, Vector3Scale(box.axes[k], sign * box.half[k]));
        }
        const Vector3 half_edge = Vector3Scale(box.axes[edge_axis], box.half[edge_axis]);
        out_p = Vector3Subtract(mid, half_edge);
        out_q = Vector3Add(mid, half_edge);
    };
    Vector3 p1{};
    Vector3 q1{};
    Vector3 p2{};
    Vector3 q2{};
    supportingEdge(a, axis_a, normal, p1, q1);
    supportingEdge(b, axis_b, Vector3Negate(normal), p2, q2);
    return closestSegmentsMidpoint(p1, q1, p2, q2);
}

// Expands stats's world bounding box with geometry's world AABB.
bool expandWorldBounds(const Geometry& geom, const Matrix& world_mat, const Model* loaded,
                       RobotStats& stats) {
    const LocalBounds wb = computeGeometryWorldBounds(geom, world_mat, loaded);
    if (!wb.valid) return false;
    if (!stats.has_bounds) {
        stats.bounds_min = wb.min_pt;
        stats.bounds_max = wb.max_pt;
        stats.has_bounds = true;
    } else {
        stats.bounds_min.x = std::min(stats.bounds_min.x, wb.min_pt.x);
        stats.bounds_min.y = std::min(stats.bounds_min.y, wb.min_pt.y);
        stats.bounds_min.z = std::min(stats.bounds_min.z, wb.min_pt.z);
        stats.bounds_max.x = std::max(stats.bounds_max.x, wb.max_pt.x);
        stats.bounds_max.y = std::max(stats.bounds_max.y, wb.max_pt.y);
        stats.bounds_max.z = std::max(stats.bounds_max.z, wb.max_pt.z);
    }
    return true;
}

// Tests whether sphere sph strictly penetrates oriented box obb beyond contact tolerance eps.
// Classifies containment directly in OBB-local coordinates to avoid large-coordinate cancellation.
// Returned normal points from sph toward obb (push obb along +normal to separate).
ContactInfo testSphereVsObb(const WorldCollisionShape& sph, const WorldCollisionShape& obb,
                            float eps, bool axis_relative_eps = false) {
    const Vector3 d = Vector3Subtract(sph.center, obb.center);
    float local[3];
    float clamped[3];
    bool inside = true;
    for (int i = 0; i < 3; ++i) {
        local[i] = Vector3DotProduct(d, obb.axes[i]);
        if (local[i] < -obb.half[i] || local[i] > obb.half[i]) {
            inside = false;
        }
        clamped[i] = std::clamp(local[i], -obb.half[i], obb.half[i]);
    }

    if (!inside) {
        auto obbAxesLinear = [&](float c0, float c1, float c2) {
            return Vector3Add(
                Vector3Add(Vector3Scale(obb.axes[0], c0), Vector3Scale(obb.axes[1], c1)),
                Vector3Scale(obb.axes[2], c2));
        };
        const float dl0 = clamped[0] - local[0];
        const float dl1 = clamped[1] - local[1];
        const float dl2 = clamped[2] - local[2];
        const float dist = std::sqrt(dl0 * dl0 + dl1 * dl1 + dl2 * dl2);
        const float depth = sph.bound_radius - dist;
        const float eff_eps = axis_relative_eps ? (eps * sph.bound_radius) : eps;
        if (depth <= eff_eps || !(dist > 0.0F)) return {};

        const Vector3 delta_world = obbAxesLinear(dl0, dl1, dl2);
        const Vector3 closest_world =
            Vector3Add(obb.center, obbAxesLinear(clamped[0], clamped[1], clamped[2]));

        ContactInfo info;
        info.colliding = true;
        info.depth = depth;
        info.normal = Vector3Scale(delta_world, 1.0F / dist);
        info.contact_point = Vector3Add(closest_world, Vector3Scale(info.normal, 0.5F * depth));
        return info;
    }

    // Sphere center lies inside or on the OBB surface: exit along the nearest OBB face.
    int best_axis = 0;
    float best_face_dist = FLT_MAX;
    for (int i = 0; i < 3; ++i) {
        const float face_dist = std::max(0.0F, obb.half[i] - std::abs(local[i]));
        if (face_dist < best_face_dist) {
            best_face_dist = face_dist;
            best_axis = i;
        }
    }
    const float depth = sph.bound_radius + best_face_dist;
    const float eff_eps = axis_relative_eps ? (eps * sph.bound_radius) : eps;
    if (depth <= eff_eps) return {};

    ContactInfo info;
    info.colliding = true;
    info.depth = depth;
    info.normal =
        (local[best_axis] >= 0.0F) ? Vector3Negate(obb.axes[best_axis]) : obb.axes[best_axis];
    const Vector3 p_face = Vector3Subtract(sph.center, Vector3Scale(info.normal, best_face_dist));
    const Vector3 p_sph = Vector3Add(sph.center, Vector3Scale(info.normal, sph.bound_radius));
    info.contact_point = Vector3Scale(Vector3Add(p_face, p_sph), 0.5F);
    return info;
}

// Performs the 15-axis Separating Axis Theorem overlap test between OBBs a and b with margin eps,
// returning minimum penetration depth, unit normal (a -> b), and SAT witness contact point.
ContactInfo testObbVsObb(const WorldCollisionShape& a, const WorldCollisionShape& b, float eps,
                         bool axis_relative_eps = false) {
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

    enum class SatFeature { kFaceA, kFaceB, kEdgeEdge };
    SatFeature best_feature = SatFeature::kFaceA;
    int best_i = 0;
    int best_j = 0;
    float best_depth = FLT_MAX;
    Vector3 best_axis{1.0F, 0.0F, 0.0F};

    auto axisTolF = [eps, axis_relative_eps](float ra, float rb) {
        if (!axis_relative_eps) return eps;
        return std::max(eps * std::min(ra, rb), 1e-6F * (ra + rb));
    };

    // Test A's 3 face axes.
    for (int i = 0; i < 3; ++i) {
        const float ra = a.half[i];
        const float rb =
            b.half[0] * abs_r[i][0] + b.half[1] * abs_r[i][1] + b.half[2] * abs_r[i][2];
        const float overlap = (ra + rb) - std::abs(t[i]);
        if (overlap <= axisTolF(ra, rb)) return {};
        if (overlap < best_depth) {
            best_depth = overlap;
            best_axis = a.axes[i];
            best_feature = SatFeature::kFaceA;
            best_i = i;
        }
    }

    // Test B's 3 face axes.
    for (int j = 0; j < 3; ++j) {
        const float ra =
            a.half[0] * abs_r[0][j] + a.half[1] * abs_r[1][j] + a.half[2] * abs_r[2][j];
        const float rb = b.half[j];
        const float proj = std::abs(t[0] * r[0][j] + t[1] * r[1][j] + t[2] * r[2][j]);
        const float overlap = (ra + rb) - proj;
        if (overlap <= axisTolF(ra, rb)) return {};
        if (overlap < best_depth) {
            best_depth = overlap;
            best_axis = b.axes[j];
            best_feature = SatFeature::kFaceB;
            best_j = j;
        }
    }

    // Test the 9 edge cross-product axes A_i x B_j in double precision so slender nearly-parallel
    // OBBs keep accurate separation and depth down to small angular offsets.
    constexpr double kEdgeAxisBias = 1e-5;
    const double twx = static_cast<double>(b.center.x) - a.center.x;
    const double twy = static_cast<double>(b.center.y) - a.center.y;
    const double twz = static_cast<double>(b.center.z) - a.center.z;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            const double cx = static_cast<double>(a.axes[i].y) * b.axes[j].z -
                              static_cast<double>(a.axes[i].z) * b.axes[j].y;
            const double cy = static_cast<double>(a.axes[i].z) * b.axes[j].x -
                              static_cast<double>(a.axes[i].x) * b.axes[j].z;
            const double cz = static_cast<double>(a.axes[i].x) * b.axes[j].y -
                              static_cast<double>(a.axes[i].y) * b.axes[j].x;
            const double axis_len = std::sqrt(cx * cx + cy * cy + cz * cz);
            if (axis_len <= 1e-9) continue;
            const double ax = cx / axis_len;
            const double ay = cy / axis_len;
            const double az = cz / axis_len;
            auto absDot = [&](const Vector3& v) {
                return std::abs(static_cast<double>(v.x) * ax + static_cast<double>(v.y) * ay +
                                static_cast<double>(v.z) * az);
            };
            const double ra = static_cast<double>(a.half[0]) * absDot(a.axes[0]) +
                              static_cast<double>(a.half[1]) * absDot(a.axes[1]) +
                              static_cast<double>(a.half[2]) * absDot(a.axes[2]);
            const double rb = static_cast<double>(b.half[0]) * absDot(b.axes[0]) +
                              static_cast<double>(b.half[1]) * absDot(b.axes[1]) +
                              static_cast<double>(b.half[2]) * absDot(b.axes[2]);
            const double proj = std::abs(twx * ax + twy * ay + twz * az);
            const double overlap = (ra + rb) - proj;
            const double axis_eps =
                axis_relative_eps
                    ? std::max(static_cast<double>(eps) * std::min(ra, rb), 1e-6 * (ra + rb))
                    : static_cast<double>(eps);
            if (overlap <= axis_eps) return {};
            if (overlap + kEdgeAxisBias < static_cast<double>(best_depth)) {
                best_depth = static_cast<float>(overlap);
                best_axis =
                    Vector3{static_cast<float>(ax), static_cast<float>(ay), static_cast<float>(az)};
                best_feature = SatFeature::kEdgeEdge;
                best_i = i;
                best_j = j;
            }
        }
    }

    if (Vector3DotProduct(best_axis, t_world) < 0.0F) {
        best_axis = Vector3Negate(best_axis);
    }

    ContactInfo info;
    info.colliding = true;
    info.depth = best_depth;
    info.normal = best_axis;
    if (best_feature == SatFeature::kFaceA) {
        info.contact_point = computeFaceContactPoint(a, best_i, best_axis, b, best_depth);
    } else if (best_feature == SatFeature::kFaceB) {
        info.contact_point =
            computeFaceContactPoint(b, best_j, Vector3Negate(best_axis), a, best_depth);
    } else {
        info.contact_point = computeEdgeContactPoint(a, best_i, b, best_j, best_axis);
    }
    return info;
}

// Broad-phase sphere check followed by narrow-phase sphere/OBB overlap test between a and b.
ContactInfo shapesOverlap(const WorldCollisionShape& a, const WorldCollisionShape& b,
                          float contact_eps = 1e-4F, bool axis_relative_eps = false) {
    const Vector3 diff = Vector3Subtract(b.center, a.center);
    const float center_dist = Vector3Length(diff);
    const float broad_eps = axis_relative_eps ? 0.0F : contact_eps;
    if (center_dist + broad_eps >= a.bound_radius + b.bound_radius) return {};
    if (a.is_sphere && b.is_sphere) {
        const float depth = (a.bound_radius + b.bound_radius) - center_dist;
        const float eff_eps = axis_relative_eps
                                  ? std::max(contact_eps * std::min(a.bound_radius, b.bound_radius),
                                             1e-6F * (a.bound_radius + b.bound_radius))
                                  : contact_eps;
        if (depth <= eff_eps) return {};
        ContactInfo info;
        info.colliding = true;
        info.depth = depth;
        info.normal = (center_dist > 1e-12F) ? Vector3Scale(diff, 1.0F / center_dist)
                                             : Vector3{1.0F, 0.0F, 0.0F};
        info.contact_point =
            Vector3Add(a.center, Vector3Scale(info.normal, a.bound_radius - 0.5F * info.depth));
        return info;
    }
    if (a.is_sphere) return testSphereVsObb(a, b, contact_eps, axis_relative_eps);
    if (b.is_sphere) {
        ContactInfo info = testSphereVsObb(b, a, contact_eps, axis_relative_eps);
        if (info.colliding) info.normal = Vector3Negate(info.normal);
        return info;
    }
    return testObbVsObb(a, b, contact_eps, axis_relative_eps);
}

// Converts a local-frame collision geometry and bounds into a world-space WorldCollisionShape.
// Returns false if the resulting transform or extents are non-finite or degenerate.
bool buildWorldCollisionShape(const Geometry& geom, const LocalBounds& local,
                              const std::optional<Origin>& origin, const Matrix& parent_mat,
                              size_t index, WorldCollisionShape& out) {
    const Matrix col_mat = origin ? origin->toMatrix() : MatrixIdentity();
    const Matrix world_mat = MatrixMultiply(col_mat, parent_mat);

    WorldCollisionShape shape;
    shape.collision_index = index;
    const Vector3 c_local = Vector3Scale(Vector3Add(local.min_pt, local.max_pt), 0.5F);
    shape.center = Vector3Transform(c_local, world_mat);
    const Vector3 raw_axes[3] = {
        {world_mat.m0, world_mat.m1, world_mat.m2},
        {world_mat.m4, world_mat.m5, world_mat.m6},
        {world_mat.m8, world_mat.m9, world_mat.m10},
    };
    if (!isFiniteVec3(shape.center)) return false;
    for (int k = 0; k < 3; ++k) {
        const float len = Vector3Length(raw_axes[k]);
        if (!isPositiveFinite(len)) return false;
        shape.axes[k] = Vector3Scale(raw_axes[k], 1.0F / len);
    }
    const Vector3 half_v = Vector3Scale(Vector3Subtract(local.max_pt, local.min_pt), 0.5F);
    shape.half[0] = half_v.x;
    shape.half[1] = half_v.y;
    shape.half[2] = half_v.z;

    if (const auto* sph = geom.as<Sphere>()) {
        shape.is_sphere = true;
        shape.bound_radius = sph->radius;
    } else {
        shape.bound_radius = Vector3Length(half_v);
    }
    if (!isFiniteVec3(half_v) || !isPositiveFinite(shape.bound_radius)) return false;
    out = shape;
    return true;
}

PartOverlapSummary analyzePartOverlaps(const std::vector<InertiaPartSpec>& parts,
                                       const std::vector<DoubleInertial>& unit_parts) {
    PartOverlapSummary summary;
    if (parts.size() < 2 || parts.size() != unit_parts.size()) return summary;
    // Collision proxy paired with whether it approximates a Cylinder or Mesh via an OBB.
    struct PartShape {
        WorldCollisionShape shape;
        bool is_obb_approx = false;
    };
    std::vector<PartShape> shapes;
    shapes.reserve(parts.size());
    for (size_t i = 0; i < parts.size(); ++i) {
        if (!parts[i].geometry || !unit_parts[i].local_bounds.valid) continue;
        WorldCollisionShape s;
        if (buildWorldCollisionShape(*parts[i].geometry, unit_parts[i].local_bounds,
                                     parts[i].origin, MatrixIdentity(), i, s)) {
            const bool approx = parts[i].geometry->is<Cylinder>() || parts[i].geometry->is<Mesh>();
            shapes.push_back({s, approx});
        }
    }
    constexpr size_t kMaxReportedOverlapPairs = 64;
    for (size_t i = 0; i < shapes.size(); ++i) {
        for (size_t j = i + 1; j < shapes.size(); ++j) {
            if (shapesOverlap(shapes[i].shape, shapes[j].shape, /*contact_eps=*/1e-4F,
                              /*axis_relative_eps=*/true)
                    .colliding) {
                const bool is_approx = shapes[i].is_obb_approx || shapes[j].is_obb_approx;
                if (is_approx) {
                    ++summary.total_approximate_pairs;
                } else {
                    ++summary.total_confirmed_pairs;
                }
                if (summary.pairs.size() < kMaxReportedOverlapPairs) {
                    summary.pairs.push_back(InertiaOverlapPair{shapes[i].shape.collision_index,
                                                               shapes[j].shape.collision_index,
                                                               is_approx});
                }
            }
        }
    }
    summary.has_overlap =
        (summary.total_confirmed_pairs > 0) || (summary.total_approximate_pairs > 0);
    summary.is_approximate =
        (summary.total_approximate_pairs > 0) && (summary.total_confirmed_pairs == 0);
    return summary;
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
            const Matrix local_mat = origin ? origin->toMatrix() : MatrixIdentity();
            const Matrix world_mat = MatrixMultiply(local_mat, link->w_T_l);
            if (!expandWorldBounds(geom, world_mat, loaded, stats)) {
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

    // Collidable link paired with its valid world-space collision proxies.
    struct LinkCollisionData {
        LinkNodePtr link;
        std::vector<WorldCollisionShape> shapes;
    };
    std::vector<LinkCollisionData> collidable;

    robot.forEveryLink([&](const LinkNodePtr& link) {
        ++report.total_links;
        if (link->link.collision.empty()) {
            report.links_without_collision_names.push_back(link->link.name);
            return;
        }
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
            WorldCollisionShape shape;
            if (buildWorldCollisionShape(col.geometry, local, col.origin, link->w_T_l, i, shape)) {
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
            ContactInfo deepest;
            size_t best_col_a = 0;
            size_t best_col_b = 0;
            for (const auto& sa : collidable[i].shapes) {
                for (const auto& sb : collidable[j].shapes) {
                    const ContactInfo c = shapesOverlap(sa, sb);
                    if (c.colliding && (!hit || c.depth > deepest.depth)) {
                        hit = true;
                        deepest = c;
                        best_col_a = sa.collision_index;
                        best_col_b = sb.collision_index;
                    }
                }
            }
            if (hit) {
                report.pairs.push_back(SelfCollisionPair{collidable[i].link, collidable[j].link,
                                                         best_col_a, best_col_b, deepest.depth,
                                                         deepest.normal, deepest.contact_point});
            }
        }
    }
    const size_t total_link_pairs =
        (report.total_links >= 2) ? (report.total_links * (report.total_links - 1)) / 2 : 0;
    report.eligible_pairs =
        (total_link_pairs >= adjacent.size()) ? (total_link_pairs - adjacent.size()) : 0;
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

    double evals[3] = {};
    double v[3][3] = {};
    jacobiInertiaEigen(inertia, evals, v);

    // v starts as I (det = +1) and is only updated by Givens rotations, so det(v) == +1.
    const double i0 = evals[0];
    const double i1 = evals[1];
    const double i2 = evals[2];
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
