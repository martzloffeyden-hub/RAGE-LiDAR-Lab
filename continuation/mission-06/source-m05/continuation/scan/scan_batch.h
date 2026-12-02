#ifndef RAGE_LAB_SCAN_BATCH_H
#define RAGE_LAB_SCAN_BATCH_H

#include "../../hybrid/geometry/geometry_exchange.h"

#include <atomic>

inline constexpr int SCAN_COVERAGE = -20;
inline constexpr int SCAN_STALE = -21;
inline constexpr int SCAN_BUDGET = -22;
inline constexpr int SCAN_INVALID_RAY = -23;

struct ScanWindow {
    std::shared_ptr<const GeometryCatalog> catalog;
    GeometryFrame frame;
    LvPose sensor_start, sensor_end;
};

struct ScanRequest {
    uint64_t sequence, begin_ns, end_ns;
    std::span<const ScanWindow> windows;
};

struct ScanLimits {
    uint32_t max_windows, max_shots;
    // Counts across the full request. The vertex budget also counts one record per motion.
    uint64_t max_instance_samples, max_vertex_samples;
};

struct ScanSlice {
    uint64_t begin_ns, end_ns;
    uint32_t first_shot, shot_count;
};

struct CommittedScan {
    uint64_t sequence, begin_ns, end_ns;
    std::vector<ScanSlice> slices;
    std::vector<LvShot> shots;
    std::vector<LvResult> results;
};

struct ScanCounters {
    uint32_t completed_windows = 0;
    uint64_t planned_shots = 0, completed_shots = 0, built_meshes = 0;
};

class ScanTimeline {
    std::atomic<std::shared_ptr<const CommittedScan>> current_{nullptr};
    std::mutex writer_;
    GeometryScratch staging_;
public:
    // Builds a known catalog before acquisition. Holds the writer lock without advancing the scan.
    int prepare_catalog(const std::shared_ptr<const GeometryCatalog>& catalog);
    // All input spans and their backing values remain immutable through submit.
    // The first sequence is 1. The new interval starts at the last committed end.
    int submit(const ScanRequest& request, const LvPulseOptics& optics, ScanLimits limits,
               ScanCounters* diagnostic = nullptr);
    std::shared_ptr<const CommittedScan> latest() const noexcept;
};

#endif
