// A local certificate remains usable inside an instance when its world
// placement cannot be represented in the bounded lattice.
struct PlanePlacement {
    WorldPlane::Lattice offset{};
    std::array<int, 3> sign{1, 1, 1};
    bool world{};

    explicit PlanePlacement(LvPose pose) {
        const auto q = pose.rotation;
        if (q.x == 0 && q.y == 0 && q.z == 0) {
            world = true;
        } else if (q.w == 0) {
            const std::array axes{q.x, q.y, q.z};
            if (std::abs(q.x) + std::abs(q.y) + std::abs(q.z) == 1 &&
                std::count(axes.begin(), axes.end(), 0.0) == 2) {
                for (size_t i = 0; i < axes.size(); ++i) sign[i] = axes[i] == 0 ? -1 : 1;
                world = true;
            }
        }
        world = world && WorldPlane::lattice(pose.position, offset);
    }

    WorldPlane at(WorldPlane plane) const {
        if (!world) return plane;
        for (size_t i = 0; i < sign.size(); ++i) plane.n[i] *= sign[i];
        plane.h += plane.evaluate(offset);
        for (int64_t n : plane.n) {
            if (n == 0) continue;
            if (n < 0) {
                for (auto& coefficient : plane.n) coefficient = -coefficient;
                plane.h = -plane.h;
            }
            break;
        }
        return plane;
    }
};

struct Binding {
    uint32_t instance, surface, group;
    auto key() const { return std::pair{instance, surface}; }
};

uint32_t group_of(const std::vector<Binding>& bindings, uint32_t instance, uint32_t surface) {
    const auto key = std::pair{instance, surface};
    const auto match = std::lower_bound(bindings.begin(), bindings.end(), key,
                                       [](const Binding& a, const auto& b) { return a.key() < b; });
    return match != bindings.end() && match->key() == key ? match->group : 0;
}

bool same_interface(const Contact& a, const Contact& b) {
    if (a.group != b.group) return false;
    if (!a.group && a.feature[0] != UINT32_MAX &&
        a.echo.instance_id == b.echo.instance_id && a.feature == b.feature) return true;
    if (a.world_support != b.world_support) return false;
    if (!a.world_support && a.echo.instance_id != b.echo.instance_id) return false;
    return a.support.n != WorldPlane::Lattice{} && a.support.n == b.support.n && a.support.h == b.support.h;
}
