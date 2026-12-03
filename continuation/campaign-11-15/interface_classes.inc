// Plane and indexed-feature certificates can meet at a fold. Resolve both
// relations together before selecting any representative or truncating returns.
struct InterfaceCandidates {
    struct Node {
        Contact hit;
        size_t parent, winner;
    };
    std::vector<Node> nodes;
    std::vector<size_t> ordered;

    size_t root(size_t i) {
        while (nodes[i].parent != i) {
            nodes[i].parent = nodes[nodes[i].parent].parent;
            i = nodes[i].parent;
        }
        return i;
    }

    void join(size_t first, size_t second) {
        size_t a = root(first), b = root(second);
        if (a == b) return;
        if (b < a) std::swap(a, b);
        nodes[b].parent = a;
        const Contact& x = nodes[nodes[a].winner].hit;
        const Contact& y = nodes[nodes[b].winner].hit;
        if (y.transmission != x.transmission ? y.transmission < x.transmission :
            y.diffuse != x.diffuse ? y.diffuse > x.diffuse : closer(y, x))
            nodes[a].winner = nodes[b].winner;
    }

    template<class Include, class Key>
    void associate(Include include, Key key) {
        ordered.clear();
        for (size_t i = 0; i < nodes.size(); ++i)
            if (include(nodes[i].hit)) ordered.push_back(i);
        const auto key_at = [&](size_t i) { return key(nodes[i].hit); };
        std::sort(ordered.begin(), ordered.end(), [&](size_t a, size_t b) {
            return key_at(a) < key_at(b);
        });
        for (size_t i = 1; i < ordered.size(); ++i)
            if (key_at(ordered[i-1]) == key_at(ordered[i])) join(ordered[i-1], ordered[i]);
    }

    template<class Keep> void resolve(Keep keep) {
        // The common-pose key is exact in represented binary64. No angular or
        // positional tolerance can turn a nearby distinct interface into an alias.
        if (nodes.size() > 1) {
            associate([](const Contact& h) { return h.support.n != WorldPlane::Lattice{}; },
                      [](const Contact& h) {
                return std::tie(h.group, h.world_support, h.frame, h.support.n, h.support.h);
            });
            associate([](const Contact& h) { return !h.group && h.feature[0] != UINT32_MAX; },
                      [](const Contact& h) { return std::tie(h.echo.instance_id, h.feature); });
            associate([](const Contact& h) { return h.support.n == WorldPlane::Lattice{}; },
                      [](const Contact& h) { return std::tie(h.group, h.frame, h.mesh, h.face); });
        }
        for (size_t i = 0; i < nodes.size(); ++i)
            if (nodes[i].parent == i) keep(nodes[nodes[i].winner].hit);
    }

    void insert(Contact hit) {
        const size_t i = nodes.size();
        nodes.push_back({hit, i, i});
    }
};
