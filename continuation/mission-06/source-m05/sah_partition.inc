// Included in the experimental copy of the native LiDAR kernel.
struct SahBin {
    Bounds bounds;
    uint32_t count = 0;

    void add(Bounds box, uint32_t size) {
        if (size == 0) return;
        bounds.add(box);
        count += size;
    }

    double weighted_area() const {
        if (count == 0) return 0;
        const Vec d = bounds.high - bounds.low;
        return (d.x*d.y + d.x*d.z + d.y*d.z) * count;
    }
};

uint32_t sah_partition(const std::vector<Bounds>& bounds, const std::vector<Vec>& centers,
                       std::vector<uint32_t>& order, Bounds centroid_box,
                       uint32_t first, uint32_t last, uint32_t& axis) {
    constexpr uint32_t bin_count = 8;
    const uint32_t min_side = (last-first)/4;
    auto coordinate = [](Vec v, uint32_t k) { return k==0 ? v.x : k==1 ? v.y : v.z; };
    auto index = [&](uint32_t primitive, uint32_t k, double low, double span) {
        const double fraction = (coordinate(centers[primitive],k)-low)/span;
        return std::min(bin_count-1,static_cast<uint32_t>(fraction*bin_count));
    };
    double best = Infinity, best_low = 0, best_span = 0;
    uint32_t boundary = 0;
    for (uint32_t k=0; k<3; ++k) {
        const double low = coordinate(centroid_box.low,k);
        const double span = coordinate(centroid_box.high,k)-low;
        if (!(span>0) || !std::isfinite(span)) continue;
        std::array<SahBin,bin_count> bins;
        for (uint32_t i=first; i<last; ++i) {
            const auto primitive = order[i];
            bins[index(primitive,k,low,span)].add(bounds[primitive],1);
        }
        std::array<SahBin,bin_count> suffix = bins;
        for (uint32_t b=bin_count-1; b>0; --b) suffix[b-1].add(suffix[b].bounds,suffix[b].count);
        SahBin prefix;
        for (uint32_t b=1; b<bin_count; ++b) {
            prefix.add(bins[b-1].bounds,bins[b-1].count);
            if (prefix.count<min_side || suffix[b].count<min_side) continue;
            const double cost = prefix.weighted_area() + suffix[b].weighted_area();
            if (!(cost>0 && cost<best)) continue;
            best=cost; boundary=b; axis=k; best_low=low; best_span=span;
        }
    }
    if (boundary==0) return first;
    const auto middle = std::partition(order.begin()+first,order.begin()+last,[&](uint32_t primitive) {
        return index(primitive,axis,best_low,best_span)<boundary;
    });
    return static_cast<uint32_t>(middle-order.begin());
}
