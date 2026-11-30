#include "geometry_exchange.h"

#include <atomic>
#include <utility>

namespace {
size_t layer_index(GeometryLayer layer) { return static_cast<size_t>(layer); }
constexpr size_t LayerCount = 2;
}

namespace geometry_detail {
struct Layer {
    struct Destroy { void operator()(LvScene* scene) const { lv_destroy(scene); } };
    std::unique_ptr<LvScene, Destroy> scene;
    std::vector<LvInstance> instances;
    std::vector<uint64_t> layout, pending_layout;
    bool has_snapshot = false;
};

struct Slot {
    std::shared_ptr<const GeometryCatalog> catalog;
    std::array<Layer, LayerCount> layers;
    std::vector<uint32_t> native_ids;
    std::vector<uint8_t> motion_present;
    mutable std::atomic<size_t> readers{0};
    GeometryStamp stamp{};
};
}

GeometryCatalog::GeometryCatalog(std::vector<GeometryMesh> meshes) : meshes_(std::move(meshes)) {}

GeometryView::GeometryView(std::shared_ptr<const geometry_detail::Slot> slot) : slot_(std::move(slot)) {
    if (slot_) slot_->readers.fetch_add(1, std::memory_order_relaxed);
}

GeometryView::GeometryView(const GeometryView& other) : GeometryView(other.slot_) {}

GeometryView& GeometryView::operator=(GeometryView other) noexcept {
    slot_.swap(other.slot_);
    return *this;
}

GeometryView::~GeometryView() {
    if (slot_) slot_->readers.fetch_sub(1, std::memory_order_acq_rel);
}

GeometryStamp GeometryView::stamp() const { return slot_ ? slot_->stamp : GeometryStamp{}; }

int GeometryView::trace(GeometryLayer layer, std::span<const LvRay> rays, const LvOptics& optics,
                        std::span<LvResult> results) const {
    const auto which = layer_index(layer);
    if (!slot_ || which >= LayerCount || rays.size() != results.size() || rays.size() > UINT32_MAX)
        return LV_BAD_ARGUMENT;
    return lv_trace(slot_->layers[which].scene.get(), rays.data(), static_cast<uint32_t>(rays.size()),
                    &optics, results.data());
}

int GeometryView::trace_pulses(GeometryLayer layer, std::span<const LvPulse> pulses, const LvPulseOptics& optics,
                               std::span<LvResult> results) const {
    const auto which = layer_index(layer);
    if (!slot_ || which >= LayerCount || pulses.size() != results.size() || pulses.size() > UINT32_MAX)
        return LV_BAD_ARGUMENT;
    return lv_trace_pulses(slot_->layers[which].scene.get(), pulses.data(), static_cast<uint32_t>(pulses.size()),
                           &optics, results.data());
}

GeometryView GeometryExchange::read() const {
    const std::lock_guard lock(view_);
    return active_ < 0 ? GeometryView{} : GeometryView{slots_[active_]};
}

int GeometryExchange::publish(const std::shared_ptr<const GeometryCatalog>& catalog, const GeometryFrame& frame) {
    if (!catalog || frame.begin_ns >= frame.end_ns || catalog->meshes_.size() > UINT32_MAX ||
        frame.instances.size() > UINT32_MAX) return LV_BAD_ARGUMENT;

    const std::lock_guard single_writer(writer_);
    int candidate = 0;
    GeometryStamp next{1, 1, frame.begin_ns, frame.end_ns, 0, 0, 0, 0, 0};
    {
        const std::lock_guard lock(view_);
        if (active_ >= 0) {
            const auto& current = *slots_[active_];
            if (frame.begin_ns < current.stamp.end_ns) return GE_STALE;
            if (current.stamp.sequence == UINT64_MAX) return LV_CAPACITY;
            next.sequence = current.stamp.sequence + 1;
            next.topology = current.stamp.topology + (current.catalog != catalog);
            candidate = 1 - active_;
        }
        // Retiring the last reader synchronizes its scene accesses with slot reuse.
        if (slots_[candidate] && slots_[candidate]->readers.load(std::memory_order_acquire) != 0) return GE_BUSY;
    }

    try {
        auto& slot_pointer = slots_[candidate];
        if (!slot_pointer) slot_pointer = std::make_shared<geometry_detail::Slot>();
        auto& slot = *slot_pointer;
        const auto& meshes = catalog->meshes_;
        slot.motion_present.assign(meshes.size(), 0);
        for (const auto& motion : frame.motions) {
            if (motion.mesh_id >= meshes.size() || !meshes[motion.mesh_id].deforming ||
                slot.motion_present[motion.mesh_id] ||
                motion.start.size() != meshes[motion.mesh_id].vertices.size() ||
                motion.end.size() != motion.start.size()) return LV_BAD_ARGUMENT;
            slot.motion_present[motion.mesh_id] = 1;
        }
        for (const auto& instance : frame.instances)
            if (instance.mesh_id >= meshes.size() || (meshes[instance.mesh_id].deforming &&
                !slot.motion_present[instance.mesh_id])) return LV_BAD_ARGUMENT;

        if (slot.catalog != catalog) {
            std::array<geometry_detail::Layer, LayerCount> new_layers;
            for (auto& layer : new_layers) {
                layer.scene.reset(lv_create());
                if (!layer.scene) return LV_NO_MEMORY;
            }
            std::vector<uint32_t> native_ids(meshes.size());
            for (size_t i = 0; i < meshes.size(); ++i) {
                const auto& mesh = meshes[i];
                const auto which = layer_index(mesh.layer);
                if (which >= LayerCount || mesh.vertices.size() > UINT32_MAX || mesh.triangles.size() > UINT32_MAX)
                    return LV_BAD_ARGUMENT;
                const auto code = lv_add_mesh(new_layers[which].scene.get(), mesh.vertices.data(),
                    static_cast<uint32_t>(mesh.vertices.size()), mesh.triangles.data(),
                    static_cast<uint32_t>(mesh.triangles.size()), &native_ids[i]);
                if (code != LV_OK) return code;
            }
            slot.catalog = catalog;
            slot.layers = std::move(new_layers);
            slot.native_ids = std::move(native_ids);
            next.mesh_builds = meshes.size();
        }

        for (auto& layer : slot.layers) {
            layer.instances.clear();
            layer.pending_layout.clear();
        }
        for (auto instance : frame.instances) {
            auto& layer = slot.layers[layer_index(meshes[instance.mesh_id].layer)];
            instance.mesh_id = slot.native_ids[instance.mesh_id];
            layer.instances.push_back(instance);
            layer.pending_layout.push_back((uint64_t{instance.instance_id} << 32) | instance.mesh_id);
        }

        std::array<size_t, LayerCount> layer_updates{};
        for (const auto& motion : frame.motions)
            ++layer_updates[layer_index(meshes[motion.mesh_id].layer)];
        if (pose_updates_ == PoseUpdates::automatic) {
            for (size_t which = 0; which < LayerCount; ++which) {
                auto& layer = slot.layers[which];
                // shortcut: cross-over based on the synthetic workload, replace with a bulk native refit when available.
                const bool dense = layer_updates[which] >= 16 && layer.layout.size() >= 256;
                if (!layer.has_snapshot || layer.layout.empty() || !layer_updates[which] ||
                    (!dense && layer.pending_layout == layer.layout)) continue;
                const auto code = lv_set_snapshot(layer.scene.get(), frame.begin_ns, frame.end_ns, nullptr, 0);
                if (code != LV_OK) return code;
                layer.has_snapshot = true;
                layer.layout.clear();
                ++next.consolidated_layers;
            }
        }

        for (const auto& motion : frame.motions) {
            auto& layer = slot.layers[layer_index(meshes[motion.mesh_id].layer)];
            const auto code = lv_update_mesh_vertices(layer.scene.get(), slot.native_ids[motion.mesh_id],
                motion.start.data(), motion.end.data(), static_cast<uint32_t>(motion.start.size()),
                frame.begin_ns, frame.end_ns);
            if (code != LV_OK) return code;
            ++next.vertex_updates;
        }

        for (auto& layer : slot.layers) {
            const auto count = static_cast<uint32_t>(layer.instances.size());
            const bool refit = layer.has_snapshot && layer.pending_layout == layer.layout;
            const auto writer = refit ? lv_refit_snapshot : lv_set_snapshot;
            const auto code = writer(layer.scene.get(), frame.begin_ns, frame.end_ns, layer.instances.data(), count);
            if (code != LV_OK) return code;
            layer.has_snapshot = true;
            layer.layout.swap(layer.pending_layout);
            if (refit) ++next.pose_refits;
            else ++next.pose_rebuilds;
        }

        slot.stamp = next;
        const std::lock_guard lock(view_);
        active_ = candidate;
        return LV_OK;
    } catch (const std::bad_alloc&) {
        return LV_NO_MEMORY;
    }
}
