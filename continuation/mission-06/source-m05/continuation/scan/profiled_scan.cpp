#include "scan_batch.h"

#include <algorithm>

namespace {
bool take(uint64_t& remaining, uint64_t count) {
    if (count > remaining) return false;
    remaining -= count;
    return true;
}
}

std::shared_ptr<const CommittedScan> ScanTimeline::latest() const noexcept {
    return current_.load(std::memory_order_acquire);
}

int ScanTimeline::prepare_catalog(const std::shared_ptr<const GeometryCatalog>& catalog) {
    const std::lock_guard single_writer(writer_);
    GeometryView view;
    return staging_.stage(catalog,{0,1,{},{}},view);
}

int ScanTimeline::submit(const ScanRequest& request, const LvPulseOptics& optics, ScanLimits limits,
                         ScanCounters* diagnostic) {
    const std::lock_guard single_writer(writer_);
    ScanCounters report;
    const auto finish = [&](int status) {
        if (diagnostic) *diagnostic = report;
        return status;
    };
    const auto previous = latest();
    if (previous) {
        if (request.sequence <= previous->sequence || request.begin_ns < previous->end_ns)
            return finish(SCAN_STALE);
        if (request.sequence - previous->sequence != 1 || request.begin_ns != previous->end_ns)
            return finish(SCAN_COVERAGE);
    } else if (request.sequence != 1) return finish(SCAN_COVERAGE);
    if (request.windows.empty() || request.begin_ns >= request.end_ns) return finish(SCAN_COVERAGE);
    if (request.windows.size() > limits.max_windows) return finish(SCAN_BUDGET);
    uint64_t cursor = request.begin_ns;
    for (const auto& window : request.windows) {
        const auto& frame = window.frame;
        if (frame.begin_ns != cursor || frame.end_ns <= cursor || frame.end_ns > request.end_ns)
            return finish(SCAN_COVERAGE);
        if (!window.catalog || frame.instances.size() > UINT32_MAX) return finish(LV_BAD_ARGUMENT);
        if (!take(limits.max_instance_samples,frame.instances.size()) ||
            !take(limits.max_vertex_samples,frame.motions.size())) return finish(SCAN_BUDGET);
        for (const auto& motion : frame.motions) {
            if (!take(limits.max_vertex_samples,motion.start.size()) ||
                !take(limits.max_vertex_samples,motion.end.size())) return finish(SCAN_BUDGET);
        }
        const int pose = lv_sensor_rays(nullptr,0,frame.begin_ns,frame.end_ns,
                                        &window.sensor_start,&window.sensor_end,nullptr);
        if (pose != LV_OK) return finish(pose);
        cursor = frame.end_ns;
    }
    if (cursor != request.end_ns) return finish(SCAN_COVERAGE);
    int status = lv_vlp16_schedule(request.begin_ns,request.end_ns,nullptr,0,&report.planned_shots);
    if (status != LV_OK) return finish(status);
    if (report.planned_shots > limits.max_shots) return finish(SCAN_BUDGET);
    if (report.planned_shots > std::vector<LvResult>().max_size() ||
        report.planned_shots > std::vector<LvShot>().max_size() ||
        request.windows.size() > std::vector<ScanSlice>().max_size()) return finish(SCAN_BUDGET);

    try {
        auto next = std::make_shared<CommittedScan>();
        next->sequence = request.sequence;
        next->begin_ns = request.begin_ns;
        next->end_ns = request.end_ns;
        next->shots.resize(static_cast<size_t>(report.planned_shots));
        next->results.resize(next->shots.size());
        next->slices.reserve(request.windows.size());
        uint64_t count = 0;
        status = lv_vlp16_schedule(request.begin_ns,request.end_ns,next->shots.data(),
                                   static_cast<uint32_t>(next->shots.size()),&count);
        if (status != LV_OK || count != report.planned_shots)
            return finish(status == LV_OK ? SCAN_COVERAGE : status);
        std::vector<LvRay> rays;
        std::vector<LvPulse> pulses;
        uint32_t first = 0;
        for (const auto& window : request.windows) {
            const auto& frame = window.frame;
            const auto from = next->shots.begin()+first;
            const auto end = std::lower_bound(from,next->shots.end(),frame.end_ns,
                [](const LvShot& shot, uint64_t time) { return shot.time_ns < time; });
            const uint32_t size = static_cast<uint32_t>(end-from);
            const auto shots = std::span<const LvShot>(next->shots).subspan(first,size);
            const auto results = std::span<LvResult>(next->results).subspan(first,size);
            {
                GeometryView view;
                const auto stage_start = ProfileClock::now();
                status = staging_.stage(window.catalog,frame,view);
                profile.geometry += ns_since(stage_start);
                if (status != LV_OK) return finish(status);
                const auto stamp = view.stamp();
                report.built_meshes += stamp.mesh_builds;
                if (stamp.begin_ns != frame.begin_ns || stamp.end_ns != frame.end_ns)
                    return finish(SCAN_COVERAGE);
                const auto directions_start = ProfileClock::now();
                rays.resize(size);
                pulses.resize(size);
                status = lv_sensor_rays(shots.data(),size,frame.begin_ns,frame.end_ns,
                                        &window.sensor_start,&window.sensor_end,rays.data());
                if (status != LV_OK) return finish(status);
                for (uint32_t i=0; i<size; ++i) pulses[i] = {rays[i],shots[i].shot_id};
                profile.directions += ns_since(directions_start);
                const auto trace_start = ProfileClock::now();
                status = view.trace_pulses(GeometryLayer::optical,pulses,optics,results);
                profile.native += ns_since(trace_start);
                if (status != LV_OK) return finish(status);
                for (const auto& result : results) {
                    constexpr uint32_t fatal = LV_RESULT_BAD_RAY | LV_RESULT_OUTSIDE_SNAPSHOT;
                    if (result.flags & fatal) return finish(SCAN_INVALID_RAY);
                }
            }
            next->slices.push_back({frame.begin_ns,frame.end_ns,first,size});
            first += size;
            report.completed_shots += size;
            ++report.completed_windows;
        }
        if (first != next->shots.size()) return finish(SCAN_COVERAGE);
        current_.store(std::move(next),std::memory_order_release);
        return finish(LV_OK);
    } catch (const std::bad_alloc&) {
        return finish(LV_NO_MEMORY);
    }
}
