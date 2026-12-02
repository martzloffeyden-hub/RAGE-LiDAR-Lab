#ifndef GEOMETRY_EXCHANGE_H
#define GEOMETRY_EXCHANGE_H

#include "../../lidar/lidar_lab.h"

#include <array>
#include <cstddef>
#include <memory>
#include <mutex>
#include <span>
#include <utility>
#include <vector>

enum class GeometryLayer : uint32_t { optical, collision };
inline constexpr int GE_BUSY = -10;
inline constexpr int GE_STALE = -11;

struct GeometryMesh {
    GeometryLayer layer = GeometryLayer::optical;
    bool deforming = false;
    std::vector<LvVec3> vertices;
    std::vector<LvTriangle> triangles;
};

struct GeometryMeshRevision { const GeometryMesh mesh; };

namespace geometry_detail { struct Slot; }

class GeometryCatalog {
    friend struct geometry_detail::Slot;
    const std::vector<GeometryMesh> meshes_;
    const std::vector<std::shared_ptr<const GeometryMeshRevision>> revisions_;

    size_t size() const { return revisions_.empty() ? meshes_.size() : revisions_.size(); }
    const GeometryMesh& mesh(size_t i) const {
        return revisions_.empty() ? meshes_[i] : revisions_[i]->mesh;
    }
public:
    explicit GeometryCatalog(std::vector<GeometryMesh> meshes);
    // Keep the same immutable revision object while its geometry and materials are unchanged.
    // A changed definition, including its layer or deforming flag, gets a new revision.
    GeometryCatalog(std::in_place_t, std::vector<std::shared_ptr<const GeometryMeshRevision>> revisions);
};

struct GeometryMotion {
    uint32_t mesh_id;
    std::span<const LvVec3> start, end;
};

struct GeometryFrame {
    uint64_t begin_ns, end_ns;
    std::span<const LvInstance> instances;
    std::span<const GeometryMotion> motions;
};

struct GeometryStamp {
    uint64_t sequence, topology, begin_ns, end_ns;
    std::size_t mesh_builds, vertex_updates, pose_rebuilds, pose_refits, consolidated_layers;
};

class GeometryExchange;
class GeometryScratch;

class GeometryView {
    friend class GeometryExchange;
    friend class GeometryScratch;
    std::shared_ptr<const geometry_detail::Slot> slot_;
    explicit GeometryView(std::shared_ptr<const geometry_detail::Slot> slot);
public:
    GeometryView() = default;
    GeometryView(const GeometryView& other);
    GeometryView(GeometryView&& other) noexcept = default;
    GeometryView& operator=(GeometryView other) noexcept;
    ~GeometryView();
    explicit operator bool() const { return bool(slot_); }
    GeometryStamp stamp() const;
    int trace(GeometryLayer layer, std::span<const LvRay> rays, const LvOptics& optics,
              std::span<LvResult> results) const;
    int trace_pulses(GeometryLayer layer, std::span<const LvPulse> pulses, const LvPulseOptics& optics,
                     std::span<LvResult> results) const;
};

class GeometryExchange {
public:
    enum class PoseUpdates { automatic, preserve_tree };

private:
    std::array<std::shared_ptr<geometry_detail::Slot>, 2> slots_;
    int active_ = -1;
    const PoseUpdates pose_updates_;
    std::mutex writer_;
    mutable std::mutex view_;

public:
    explicit GeometryExchange(PoseUpdates pose_updates = PoseUpdates::automatic) : pose_updates_(pose_updates) {}
    // The catalog identity stays stable for ordinary pose and vertex updates.
    // Input spans are borrowed only until publish returns. Each referenced deforming mesh needs unique endpoints.
    // Equivalent LOD variants may live in the same catalog.
    int publish(const std::shared_ptr<const GeometryCatalog>& catalog, const GeometryFrame& frame);
    // A retained view pins its entire frame, including both layer scenes.
    GeometryView read() const;
};

// Single-owner staging for consumers that commit their own results, such as a scan.
// The two most recently used catalogs can stay warm. A view pins its slot until released.
// A new revisioned catalog can attach static trees from the most recent successful stage.
class GeometryScratch {
    std::array<std::shared_ptr<geometry_detail::Slot>, 2> slots_;
    size_t latest_ = 0;
public:
    GeometryScratch() = default;
    GeometryScratch(const GeometryScratch&) = delete;
    GeometryScratch& operator=(const GeometryScratch&) = delete;
    // Accepts replayed times. Only a successful call returns a view. No sequence is published.
    int stage(const std::shared_ptr<const GeometryCatalog>& catalog, const GeometryFrame& frame,
              GeometryView& out);
};

#endif
