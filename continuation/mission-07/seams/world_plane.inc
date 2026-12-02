// Exact plane coefficients for bounded lattice triangles and translation-only poses.
struct WorldPlane {
    using Lattice = std::array<int64_t, 3>;
    using Wide = __int128;
    Lattice n{};
    Wide h{};

    static constexpr double Grid = 0x1p24;
    static constexpr double Bound = 0x1p46;
    static constexpr int64_t EdgeBound = int64_t{1} << 31;

    static bool lattice(Vec p, Lattice& result) {
        std::array<double, 3> coords{p.x * Grid, p.y * Grid, p.z * Grid};
        for (size_t i = 0; i < coords.size(); ++i) {
            double x = coords[i];
            if (!(std::abs(x) < Bound) || x != std::trunc(x)) return false;
            result[i] = static_cast<int64_t>(x);
        }
        return true;
    }

    Wide evaluate(Lattice p) const {
        return static_cast<Wide>(n[0])*p[0] + static_cast<Wide>(n[1])*p[1] +
               static_cast<Wide>(n[2])*p[2];
    }

    long double evaluate(Vec p) const {
        return n[0]*static_cast<long double>(p.x) + n[1]*static_cast<long double>(p.y) +
               n[2]*static_cast<long double>(p.z);
    }

    static WorldPlane from(Vec a, Vec b, Vec c) {
        Lattice p{}, u{}, v{};
        if (!lattice(a, p) || !lattice(b, u) || !lattice(c, v)) return {};
        for (size_t i = 0; i < p.size(); ++i) {
            u[i] -= p[i];
            v[i] -= p[i];
            if (std::abs(u[i]) >= EdgeBound || std::abs(v[i]) >= EdgeBound ||
                std::abs(u[i] - v[i]) >= EdgeBound) return {};
        }
        WorldPlane plane{{u[1]*v[2] - u[2]*v[1], u[2]*v[0] - u[0]*v[2], u[0]*v[1] - u[1]*v[0]}, 0};
        auto& n = plane.n;
        int64_t divisor = std::gcd(std::gcd(n[0], n[1]), n[2]);
        if (divisor == 0) return {};
        const auto first = std::find_if(n.begin(), n.end(), [](int64_t x) { return x != 0; });
        if (*first < 0) divisor = -divisor;
        for (auto& coefficient : n) coefficient /= divisor;
        plane.h = plane.evaluate(p);
        return plane;
    }

    double range(const Ray& world, Lattice shift) const {
        if (n == Lattice{}) return Infinity;
        const long double slope = evaluate(world.direction);
        if (slope == 0) return Infinity;
        const long double offset = static_cast<long double>(h + evaluate(shift)) / Grid;
        return static_cast<double>((offset - evaluate(world.origin)) / slope);
    }
};
