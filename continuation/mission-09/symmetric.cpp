#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <vector>

namespace {
using Vec = std::array<double, 3>;
using Point = std::array<double, 2>;
constexpr double CosLimit = 0.9993908270190958;  // cos(2 degrees)
constexpr double GapLimit = 0.05;
constexpr double WidthInUlps = 16;
enum Stage { Degenerate, Angle, NoArea, Sliver, Gap, Overlap, Stages };

Vec sub(Vec a, Vec b) { return {a[0]-b[0], a[1]-b[1], a[2]-b[2]}; }
Vec add(Vec a, Vec b) { return {a[0]+b[0], a[1]+b[1], a[2]+b[2]}; }
Vec scale(Vec a, double s) { return {s*a[0], s*a[1], s*a[2]}; }
double dot(Vec a, Vec b) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }
Vec cross(Vec a, Vec b) {
    return {a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]};
}
Vec unit(Vec a) {
    const double length = std::sqrt(dot(a, a));
    return length == 0 ? Vec{} : scale(a, 1.0 / length);
}
double side(Point a, Point b, Point p) {
    return (b[0]-a[0])*(p[1]-a[1]) - (b[1]-a[1])*(p[0]-a[0]);
}

struct Bounds {
    Vec lo, hi;

    void include(const Bounds& other) {
        for (int k = 0; k < 3; ++k) {
            lo[k] = std::min(lo[k], other.lo[k]);
            hi[k] = std::max(hi[k], other.hi[k]);
        }
    }

    bool near(const Bounds& other, double gap) const {
        for (int k = 0; k < 3; ++k)
            if (lo[k] > other.hi[k]+gap || other.lo[k] > hi[k]+gap) return false;
        return true;
    }
};

struct Triangle {
    std::array<Vec, 3> points;
    Vec normal;
    Bounds box;
    float coordinate_scale = 0;

    explicit Triangle(const double* p)
        : points{{{p[0],p[1],p[2]}, {p[3],p[4],p[5]}, {p[6],p[7],p[8]}}},
          normal(unit(cross(sub(points[1], points[0]), sub(points[2], points[0])))),
          box{points[0], points[0]} {
        for (Vec v : points) {
            box.include({v, v});
            for (double x : v) coordinate_scale = std::max(coordinate_scale, float(std::abs(x)));
        }
    }
};

struct Polygon {
    std::array<Point, 16> points{};
    size_t count = 0;

    void add(Point point) {
        if (count && points[count-1] == point) return;
        if (count == points.size()) throw std::logic_error("unexpected clip polygon size");
        points[count++] = point;
    }
};

Polygon intersection(std::array<Point, 3> a, std::array<Point, 3> b) {
    if (side(a[0], a[1], a[2]) < 0) std::swap(a[1], a[2]);
    Polygon polygon;
    for (Point point : b) polygon.add(point);
    for (size_t edge = 0; edge < 3 && polygon.count >= 3; ++edge) {
        const Point start = a[edge], end = a[(edge+1)%3];
        Polygon next;
        for (size_t i = 0; i < polygon.count; ++i) {
            const Point p = polygon.points[i], q = polygon.points[(i+1)%polygon.count];
            const double sp = side(start, end, p), sq = side(start, end, q);
            if (sp >= 0) next.add(p);
            if ((sp < 0 && sq > 0) || (sp > 0 && sq < 0)) {
                const double t = sp/(sp-sq);
                next.add({p[0] + t*(q[0]-p[0]), p[1] + t*(q[1]-p[1])});
            }
        }
        if (next.count > 1 && next.points[0] == next.points[next.count-1]) --next.count;
        polygon = next;
    }
    return polygon;
}

struct Result {
    Stage stage = Degenerate;
    // area, width, minimum/maximum gap, binary32 spacing, cosine, direction, crossing
    std::array<double, 10> values{};
    bool operator==(const Result&) const = default;
};

Result evaluate(const Triangle& first, const Triangle& second) {
    // The bisector is geometric. Canonical clip order makes the rounding reproducible.
    const bool reverse = second.points < first.points;
    const Triangle& a = reverse ? second : first;
    const Triangle& b = reverse ? first : second;
    Result r;
    auto& [area, width, gmin, gmax, ulp, cosine, nx, ny, nz, crossing] = r.values;
    if (a.normal == Vec{} || b.normal == Vec{}) return r;
    cosine = dot(a.normal, b.normal);
    r.stage = Angle;
    if (std::abs(cosine) < CosLimit) return r;
    Vec normal = unit(add(a.normal, scale(b.normal, cosine < 0 ? -1 : 1)));
    int smallest = 0, largest = 0;
    for (int k = 1; k < 3; ++k) {
        if (std::abs(normal[k]) < std::abs(normal[smallest])) smallest = k;
        if (std::abs(normal[k]) > std::abs(normal[largest])) largest = k;
    }
    if (normal[largest] < 0) normal = scale(normal, -1);
    nx = normal[0]; ny = normal[1]; nz = normal[2];
    Vec axis{};
    axis[smallest] = 1;
    const Vec u = unit(cross(axis, normal)), v = cross(normal, u);
    const Vec origin = a.points[0];
    const auto project = [&](const Triangle& triangle) {
        std::array<Point, 3> result;
        for (size_t i = 0; i < 3; ++i) {
            const Vec p = sub(triangle.points[i], origin);
            result[i] = {dot(u, p), dot(v, p)};
        }
        return result;
    };
    const Polygon poly = intersection(project(a), project(b));
    r.stage = NoArea;
    if (poly.count < 3) return r;
    for (size_t i = 1; i+1 < poly.count; ++i)
        area += side(poly.points[0], poly.points[i], poly.points[i+1]);
    area = std::abs(area)/2;
    if (area == 0) return r;
    width = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < poly.count; ++i) {
        const Point p = poly.points[i], q = poly.points[(i+1)%poly.count];
        const double length = std::hypot(q[0]-p[0], q[1]-p[1]);
        if (length == 0) continue;
        double farthest = 0;
        for (size_t j = 0; j < poly.count; ++j)
            farthest = std::max(farthest, std::abs(side(p, q, poly.points[j])));
        width = std::min(width, farthest/length);
    }
    const float largest_coordinate = std::max(a.coordinate_scale, b.coordinate_scale);
    ulp = double(std::nextafter(largest_coordinate, std::numeric_limits<float>::infinity()))
          - largest_coordinate;
    r.stage = Sliver;
    if (width <= WidthInUlps*ulp) return r;
    double lo = std::numeric_limits<double>::infinity(), hi = -lo;
    const double plane_offset = dot(b.normal, sub(b.points[0], origin));
    const double denom_a = dot(a.normal, normal), denom_b = dot(b.normal, normal);
    for (size_t i = 0; i < poly.count; ++i) {
        const auto [x, y] = poly.points[i];
        const Vec p = add(scale(u, x), scale(v, y));
        const double separation = (plane_offset-dot(b.normal, p))/denom_b + dot(a.normal, p)/denom_a;
        lo = std::min(lo, separation);
        hi = std::max(hi, separation);
    }
    gmax = std::max(std::abs(lo), std::abs(hi));
    gmin = lo <= 0 && hi >= 0 ? 0 : std::min(std::abs(lo), std::abs(hi));
    crossing = lo < 0 && hi > 0;
    r.stage = gmax > GapLimit ? Gap : Overlap;
    return r;
}

struct Node {
    Bounds box;
    uint32_t begin, end, left = 0, right = 0;
};

struct Audit {
    std::vector<Triangle> triangles;
    std::vector<uint32_t> order;
    std::vector<Node> nodes;
    std::ofstream output;
    const int32_t* ordinals;
    double box_gap;
    uint64_t* counts;

    Audit(const double* xyz, uint32_t size, const int32_t* ids, double gap, const wchar_t* path,
          uint64_t* stats) : order(size), output(std::filesystem::path(path)), ordinals(ids),
                            box_gap(gap), counts(stats) {
        if (!output) throw std::runtime_error("cannot open audit output");
        for (uint32_t i = 0; i < size; ++i) triangles.emplace_back(xyz+9ull*i);
        std::iota(order.begin(), order.end(), 0);
    }

    uint32_t build(uint32_t begin, uint32_t end) {
        Bounds box = triangles[order[begin]].box;
        for (uint32_t i = begin+1; i < end; ++i) box.include(triangles[order[i]].box);
        const auto id = static_cast<uint32_t>(nodes.size());
        nodes.push_back({box, begin, end});
        if (end-begin <= 8) return id;
        const Vec spans = sub(box.hi, box.lo);
        const size_t k = std::max_element(spans.begin(), spans.end())-spans.begin();
        const uint32_t middle = begin+(end-begin)/2;
        std::nth_element(order.begin()+begin, order.begin()+middle, order.begin()+end,
                         [&](uint32_t i, uint32_t j) {
            const auto& a = triangles[i].box;
            const auto& b = triangles[j].box;
            return a.lo[k]+a.hi[k] < b.lo[k]+b.hi[k];
        });
        const uint32_t left = build(begin, middle), right = build(middle, end);
        nodes[id].left = left;
        nodes[id].right = right;
        return id;
    }

    void pair(uint32_t i, uint32_t j) {
        const Triangle& a = triangles[i];
        const Triangle& b = triangles[j];
        if (!a.box.near(b.box, box_gap)) return;
        const Result r = evaluate(a, b);
        ++counts[r.stage];
        // The purely symmetric angle/degeneracy filters do not require a clip.
        if (r.stage > Angle && !(r == evaluate(b, a))) ++counts[Stages];
        if (r.stage != Overlap) return;
        output << std::min(ordinals[i], ordinals[j]) << ',' << std::max(ordinals[i], ordinals[j]);
        for (size_t k : {0, 1, 2, 3, 4, 5, 9}) output << ',' << r.values[k];
        output << '\n';
    }

    void visit(uint32_t ia, uint32_t ib) {
        const Node& a = nodes[ia];
        const Node& b = nodes[ib];
        if (!a.box.near(b.box, box_gap)) return;
        if (ia == ib && a.left) {
            visit(a.left, a.left);
            visit(a.right, a.right);
            visit(a.left, a.right);
        } else if (!a.left && !b.left) {
            for (uint32_t i = a.begin; i < a.end; ++i)
                for (uint32_t j = ia == ib ? i+1 : b.begin; j < b.end; ++j)
                    pair(order[i], order[j]);
        } else if (!a.left || (b.left && b.end-b.begin > a.end-a.begin)) {
            visit(ia, b.left);
            visit(ia, b.right);
        } else {
            visit(a.left, ib);
            visit(a.right, ib);
        }
    }
};
}  // namespace

extern "C" __declspec(dllexport) int scan(const double* xyz, uint32_t count, const int32_t* ids,
                                         double gap, const wchar_t* path, uint64_t* counts) try {
    Audit audit(xyz, count, ids, gap, path, counts);
    audit.output << "a,b,area,width,min_gap,max_gap,ulp,cosine,crossing\n" << std::setprecision(17);
    if (count > 1) audit.visit(audit.build(0, count), 0);
    audit.output.close();
    return audit.output ? 0 : 1;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 2;
}

extern "C" __declspec(dllexport) int classify(const double* packed_pairs, uint32_t count,
                                             int32_t* stages, double* measurements) try {
    for (uint32_t n = 0; n < count; ++n) {
        const double* pair = packed_pairs+18ull*n;
        const Result r = evaluate(Triangle(pair), Triangle(pair+9));
        stages[n] = r.stage;
        std::copy(r.values.begin(), r.values.end(), measurements+10ull*n);
    }
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 2;
}
