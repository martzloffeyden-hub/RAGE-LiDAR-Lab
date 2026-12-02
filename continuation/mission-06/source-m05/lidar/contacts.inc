// Adapts Claude's collect-then-sweep fusion. Propagation uses separate interfaces,
// so suppressing a reported echo leaves its two-way attenuation in the optical path.
bool closer(const Contact& a, const Contact& b) {
    const auto& x = a.echo;
    const auto& y = b.echo;
    if (x.distance_m != y.distance_m) return x.distance_m < y.distance_m;
    if (a.transmission != b.transmission) return a.transmission < b.transmission;
    if (a.diffuse != b.diffuse) return a.diffuse > b.diffuse;
    if (x.instance_id != y.instance_id) return x.instance_id < y.instance_id;
    if (x.surface_id != y.surface_id) return x.surface_id < y.surface_id;
    return std::tie(x.normal.x, x.normal.y, x.normal.z) < std::tie(y.normal.x, y.normal.y, y.normal.z);
}

struct Contacts {
    // Keep the first omitted physical interface as a witness to truncation.
    std::array<Contact, LV_MAX_CONTACTS + 1> raw;
    double far;
    uint32_t raw_count{};

    struct Return {
        const Contact* hit;
        double incoming, anchor;
    };
    std::array<Return, LV_MAX_CONTACTS> items;
    uint32_t count{};
    bool limited{};

    explicit Contacts(double max_range) : far(max_range) {}

    void insert(Contact hit) {
        const double range = hit.echo.distance_m;
        if (range > far) return;
        if (hit.transmission == 0) {
            far = std::min(far, range + SameSurfaceDistance);
            while (raw_count > 0 && raw[raw_count - 1].echo.distance_m > far) --raw_count;
        }
        auto slot = std::lower_bound(raw.begin(), raw.begin() + raw_count, range,
                                    [](const Contact& contact, double r) { return contact.echo.distance_m < r; });
        if (slot != raw.begin() + raw_count && slot->echo.distance_m == range) {
            if (closer(hit, *slot)) *slot = hit;
            return;
        }
        if (slot == raw.end()) return;
        if (raw_count < raw.size()) ++raw_count;
        std::move_backward(slot, raw.begin() + raw_count - 1, raw.begin() + raw_count);
        *slot = hit;
    }

    void finalize(bool pulse) {
        double incoming = 1.0;
        for (uint32_t i = 0; i < raw_count && incoming > 0; ++i) {
            if (i == LV_MAX_CONTACTS) {
                limited = true;
                break;
            }
            const Contact& hit = raw[i];
            const auto& echo = hit.echo;
            uint32_t cluster = 0;
            for (; cluster < count; ++cluster) {
                const Return& old = items[cluster];
                if (echo.distance_m - old.anchor <= SameSurfaceDistance &&
                    (pulse || (echo.instance_id == old.hit->echo.instance_id &&
                               echo.surface_id == old.hit->echo.surface_id))) break;
            }
            if (cluster == count) {
                items[count++] = {&hit, incoming, echo.distance_m};
            } else if (pulse) {
                Return& old = items[cluster];
                if (hit.transmission < old.hit->transmission ||
                    (hit.transmission == old.hit->transmission && hit.diffuse > old.hit->diffuse))
                    old = {&hit, incoming, old.anchor};
            }
            incoming *= hit.transmission;
        }
    }
};
