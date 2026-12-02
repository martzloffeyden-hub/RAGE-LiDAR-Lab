// Exact coefficients for planes through bounded lattice vertices in mesh coordinates.
struct GridPlane {
    std::array<int64_t, 3> n{};
    long double offset{};

    static constexpr double Grid = 1024;
    static constexpr double Bound = 0x1p30;

    static bool lattice(Vec p, std::array<int64_t, 3>& result) {
        std::array<double, 3> coords{p.x * Grid, p.y * Grid, p.z * Grid};
        for (size_t i = 0; i < coords.size(); ++i) {
            double x = coords[i];
            if (!(std::abs(x) < Bound) || x != std::trunc(x)) return false;
            result[i] = static_cast<int64_t>(x);
        }
        return true;
    }

    static GridPlane from(Vec a, Vec b, Vec c) {
        std::array<int64_t, 3> p{}, u{}, v{};
        if (!lattice(a, p) || !lattice(b, u) || !lattice(c, v)) return {};
        for (size_t i = 0; i < p.size(); ++i) {
            u[i] -= p[i];
            v[i] -= p[i];
        }
        std::array<int64_t, 3> n{u[1]*v[2] - u[2]*v[1], u[2]*v[0] - u[0]*v[2], u[0]*v[1] - u[1]*v[0]};
        int64_t divisor = std::gcd(std::gcd(n[0], n[1]), n[2]);
        if (divisor == 0) return {};
        if ((n[0] != 0 ? n[0] : n[1] != 0 ? n[1] : n[2]) < 0) divisor = -divisor;
        __int128 h = 0;
        for (size_t i = 0; i < n.size(); ++i) {
            n[i] /= divisor;
            h += static_cast<__int128>(n[i]) * p[i];
        }
        return {n, static_cast<long double>(h) / Grid};
    }

    double range(const Ray& ray) const {
        if (n == std::array<int64_t, 3>{}) return Infinity;
        const auto evaluate = [&](Vec p) {
            return n[0]*static_cast<long double>(p.x) + n[1]*static_cast<long double>(p.y) +
                   n[2]*static_cast<long double>(p.z);
        };
        const long double slope = evaluate(ray.direction);
        return slope == 0 ? Infinity : static_cast<double>((offset - evaluate(ray.origin)) / slope);
    }
};
