// Ray-space edge tests after Woop, Benthin and Wald (JCGT 2013).
struct RayProjection {
    const Ray& ray;
    int x, y, z;
    double sx, sy, sz;

    static double component(Vec v, int axis) { return axis == 0 ? v.x : axis == 1 ? v.y : v.z; }

    explicit RayProjection(const Ray& r) : ray(r) {
        Vec d = ray.direction;
        z = std::abs(d.x) >= std::abs(d.y) && std::abs(d.x) >= std::abs(d.z) ? 0 :
            std::abs(d.y) >= std::abs(d.z) ? 1 : 2;
        x = (z + 1) % 3;
        y = (x + 1) % 3;
        sz = 1.0 / component(d, z);
        sx = component(d, x) * sz;
        sy = component(d, y) * sz;
    }

    Vec project(Vec point) const {
        Vec delta = point - ray.origin;
        const double depth = component(delta, z);
        return {component(delta, x) - sx * depth, component(delta, y) - sy * depth, depth * sz};
    }

    double edge(Vec a, Vec b, Vec pa, Vec pb) const {
        const double left = a.x * b.y, right = a.y * b.x;
        const double value = left - right;
        if (std::abs(value) > 8 * std::numeric_limits<double>::epsilon() *
                              (std::abs(left) + std::abs(right))) return value;
        // The fallback decision and value depend only on this edge, including its rounding.
        const long double dz = component(ray.direction, z);
        const long double u = component(ray.direction, x) / dz;
        const long double v = component(ray.direction, y) / dz;
        auto relative = [&](Vec p, int axis) {
            return static_cast<long double>(component(p, axis)) - component(ray.origin, axis);
        };
        const long double az = relative(pa, z), bz = relative(pb, z);
        const long double ax = relative(pa, x) - u * az, ay = relative(pa, y) - v * az;
        const long double bx = relative(pb, x) - u * bz, by = relative(pb, y) - v * bz;
        return static_cast<double>(ax * by - ay * bx);
    }
};

double shared_edge_range(Vec a, Vec b) {
    const bool x_axis = std::abs(b.x - a.x) >= std::abs(b.y - a.y);
    auto parameter = [x_axis](Vec v) { return x_axis ? v.x : v.y; };
    if (parameter(b) < parameter(a)) std::swap(a, b);
    const double extent = parameter(b) - parameter(a);
    if (extent == 0) return Infinity;
    return std::lerp(a.z, b.z, std::clamp(-parameter(a) / extent, 0.0, 1.0));
}

struct Triangle {
    Vec a, b, c, normal;
    double area;

    double intersect(const RayProjection& ray, double far) const {
        if (area == 0) return Infinity;
        const Vec a_ray = ray.project(a), b_ray = ray.project(b), c_ray = ray.project(c);
        const double u = ray.edge(b_ray, c_ray, b, c);
        const double v = ray.edge(c_ray, a_ray, c, a);
        if ((u < 0 && v > 0) || (u > 0 && v < 0)) return Infinity;
        const double w = ray.edge(a_ray, b_ray, a, b);
        if ((w < 0 && (u > 0 || v > 0)) || (w > 0 && (u < 0 || v < 0))) return Infinity;
        const double det = (u + v) + w;
        if (det == 0 || !std::isfinite(det)) return Infinity;
        double distance;
        if (v == 0 && w == 0) distance = a_ray.z;
        else if (w == 0 && u == 0) distance = b_ray.z;
        else if (u == 0 && v == 0) distance = c_ray.z;
        else if (u == 0) distance = shared_edge_range(b_ray, c_ray);
        else if (v == 0) distance = shared_edge_range(c_ray, a_ray);
        else if (w == 0) distance = shared_edge_range(a_ray, b_ray);
        else if (a_ray.z == b_ray.z && b_ray.z == c_ray.z) distance = a_ray.z;
        else distance = (u / det) * a_ray.z + (v / det) * b_ray.z + (w / det) * c_ray.z;
        return distance >= RayStart && distance <= far ? distance : Infinity;
    }
};

Triangle make_triangle(Vec a, Vec b, Vec c) {
    // Use the same coordinates and summation order for every permutation of a facet.
    bool flipped = false;
    auto order = [&](Vec& p, Vec& q) {
        if (std::tie(q.x, q.y, q.z) < std::tie(p.x, p.y, p.z)) {
            std::swap(p, q);
            flipped = !flipped;
        }
    };
    order(a, b);
    order(b, c);
    order(a, b);
    Vec n = cross(b - a, c - a);
    const double squared = dot(n, n);
    const double area = squared > 0 && std::isfinite(squared) ? std::sqrt(squared) : length(n);
    if (flipped) n = n * -1;
    return {a, b, c, area > 0 ? Vec{n.x / area, n.y / area, n.z / area} : Vec{}, area};
}
