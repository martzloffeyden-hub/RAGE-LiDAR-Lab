// Counter-expertise proposal (Claude, 2026-12-01): order-independent contact fusion.
// 1. Raw contacts are collected WITHOUT merging, kept sorted under the strict total order `closer`
//    and bounded by RawCapacity. The kept set is the RawCapacity smallest contacts of the
//    traversal, which does not depend on the visit order.
// 2. Opaque truncation (far = nearest opaque + SameSurfaceDistance) is a minimum, hence canonical.
// 3. Fusion is applied once, after traversal, by a front-to-back sweep: the nearest contact of each
//    (instance, surface[, transmission in pulse mode]) opens a cluster; later contacts within
//    SameSurfaceDistance of that ANCHOR are absorbed (cluster width <= 1 um, no chaining).
//    In pulse mode the representative is the most diffuse member (ties: nearest), as in the original.
// Strict total order on contact CONTENT: exact ties left after (distance, instance, surface) are
// broken by material and normal, never by the input-dependent primitive index unless every
// output-relevant field is equal (then the choice cannot change the result).
bool canonical_less(const Contact& a, const Contact& b) {
    if (a.echo.distance_m != b.echo.distance_m) return a.echo.distance_m < b.echo.distance_m;
    if (a.echo.instance_id != b.echo.instance_id) return a.echo.instance_id < b.echo.instance_id;
    if (a.echo.surface_id != b.echo.surface_id) return a.echo.surface_id < b.echo.surface_id;
    if (a.transmission != b.transmission) return a.transmission < b.transmission;
    if (a.diffuse != b.diffuse) return a.diffuse > b.diffuse;
    const auto& n = a.echo.normal;
    const auto& m = b.echo.normal;
    if (n.x != m.x) return n.x < m.x;
    if (n.y != m.y) return n.y < m.y;
    if (n.z != m.z) return n.z < m.z;
    return a.primitive < b.primitive;
}

[[maybe_unused]] static const auto keep_closer_referenced = &closer;

struct Contacts {
    static constexpr uint32_t RawCapacity = 2 * LV_MAX_CONTACTS;
    std::array<Contact, RawCapacity> raw;
    std::array<Contact, LV_MAX_CONTACTS> items;
    double far, nearest_omitted{Infinity};
    uint32_t raw_count{}, count{};

    explicit Contacts(double max_range) : far(max_range) {}

    void insert(Contact hit, bool /*pulse*/) {
        if (hit.transmission == 0) {
            far = std::min(far, hit.echo.distance_m + SameSurfaceDistance);
            while (raw_count != 0 && raw[raw_count - 1].echo.distance_m > far) --raw_count;
        }
        if (hit.echo.distance_m > far) return;
        if (raw_count == RawCapacity) {
            if (!canonical_less(hit, raw[raw_count - 1])) {
                nearest_omitted = std::min(nearest_omitted, hit.echo.distance_m);
                return;
            }
            nearest_omitted = std::min(nearest_omitted, raw[raw_count - 1].echo.distance_m);
            --raw_count;
        }
        uint32_t i = raw_count++;
        while (i > 0 && canonical_less(hit, raw[i - 1])) {
            raw[i] = raw[i - 1];
            --i;
        }
        raw[i] = hit;
    }

    void finalize(bool pulse) {
        std::array<double, LV_MAX_CONTACTS> anchor{};
        count = 0;
        for (uint32_t r = 0; r < raw_count; ++r) {
            const Contact& hit = raw[r];
            bool absorbed = false;
            for (uint32_t i = 0; i < count; ++i) {
                const auto& e = items[i].echo;
                if (e.instance_id == hit.echo.instance_id && e.surface_id == hit.echo.surface_id &&
                    hit.echo.distance_m - anchor[i] <= SameSurfaceDistance &&
                    (!pulse || hit.transmission == items[i].transmission)) {
                    if (pulse && hit.diffuse > items[i].diffuse) items[i] = hit;
                    absorbed = true;
                    break;
                }
            }
            if (absorbed) continue;
            if (count == LV_MAX_CONTACTS) {
                nearest_omitted = std::min(nearest_omitted, hit.echo.distance_m);
                break;
            }
            anchor[count] = hit.echo.distance_m;
            items[count++] = hit;
        }
        std::sort(items.begin(), items.begin() + count, canonical_less);
    }
};
