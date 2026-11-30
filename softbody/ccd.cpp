#include "ccd.h"

#include <algorithm>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace ccd {
namespace {
constexpr double geometry_tolerance = 1e-8;
constexpr double front_tolerance = 1e-6;
constexpr double time_tolerance = 1e-8;
constexpr double root_tolerance = 64 * std::numeric_limits<double>::epsilon();

double axis(SbVec3 p, uint32_t i) {
    const double xyz[] = {p.x, p.y, p.z};
    return xyz[i];
}

Box merge(Box a, Box b) {
    return {{std::min(a.lo.x,b.lo.x), std::min(a.lo.y,b.lo.y), std::min(a.lo.z,b.lo.z)},
            {std::max(a.hi.x,b.hi.x), std::max(a.hi.y,b.hi.y), std::max(a.hi.z,b.hi.z)}};
}

Box segment_box(SbVec3 a, SbVec3 b) { return merge({a, a}, {b, b}); }
Box triangle_box(const Triangle& t) { return merge(segment_box(t[0], t[1]), {t[2], t[2]}); }

bool overlaps(Box a, Box b) {
    for (uint32_t i = 0; i < 3; ++i) {
        if (axis(a.hi, i) < axis(b.lo, i) - geometry_tolerance ||
            axis(b.hi, i) < axis(a.lo, i) - geometry_tolerance) return false;
    }
    return true;
}

bool inside(const StaticTriangle& world, SbVec3 p) {
    const auto& v = world.vertices;
    for (uint32_t i = 0; i < 3; ++i) {
        const auto edge = v[(i + 1) % 3] - v[i];
        if (dot(cross(edge, p - v[i]), world.plane.normal) < -geometry_tolerance * length(edge)) return false;
    }
    return true;
}

double distance(const Plane& p, SbVec3 v) { return dot(v - p.point, p.normal); }

using Coefficients = std::array<double, 4>;
struct Roots {
    std::array<double, 3> time{};
    uint32_t count = 0;
    void add(double t) {
        if (count < time.size() && (!count || t - time[count - 1] > root_tolerance)) time[count++] = t;
    }
};

double polynomial(const Coefficients& p, int degree, double t) {
    double result = p[degree];
    for (int i = degree - 1; i >= 0; --i) result = result * t + p[i];
    return result;
}

Roots roots_in_step(Coefficients p, int degree) {
    Roots roots;
    double scale = 0;
    for (int i = 0; i <= degree; ++i) scale = std::max(scale, std::abs(p[i]));
    if (!std::isfinite(scale)) return roots;
    if (scale == 0) {
        // Endpoints cover existing support. Entry to a coplanar finite segment occurs at a vertex.
        roots.add(0);
        roots.add(1);
        return roots;
    }
    for (auto& c : p) c /= scale;
    while (degree > 0 && std::abs(p[degree]) <= root_tolerance) --degree;
    if (!degree) return roots;
    if (degree == 1) {
        const double t = -p[0] / p[1];
        if (t >= -root_tolerance && t <= 1 + root_tolerance) roots.add(std::clamp(t, 0.0, 1.0));
        return roots;
    }

    // The derivative partitions [0, 1] into monotone intervals, including repeated roots at their ends.
    const auto critical = roots_in_step({p[1], 2*p[2], 3*p[3], 0}, degree - 1);
    double left = 0;
    double f_left = p[0];
    if (std::abs(f_left) <= root_tolerance) roots.add(left);
    for (uint32_t i = 0; i <= critical.count; ++i) {
        const double right = i == critical.count ? 1 : critical.time[i];
        if (right <= left) continue;
        const double f_right = polynomial(p, degree, right);
        if (std::abs(f_left) > root_tolerance && std::abs(f_right) > root_tolerance &&
            std::signbit(f_left) != std::signbit(f_right)) {
            double a = left, b = right;
            for (int j = 0; j < 48; ++j) {
                const double mid = (a+b)*0.5;
                const double f_mid = polynomial(p, degree, mid);
                if (std::signbit(f_mid) == std::signbit(f_left)) a = mid;
                else b = mid;
            }
            roots.add((a+b)*0.5);
        }
        if (std::abs(f_right) <= root_tolerance) roots.add(right);
        left = right;
        f_left = f_right;
    }
    return roots;
}

bool in_unit(double t) { return t >= -geometry_tolerance && t <= 1 + geometry_tolerance; }

bool barycentric(const Triangle& face, SbVec3 p, Weights& w) {
    const auto a = face[1]-face[0], b = face[2]-face[0], relative = p-face[0];
    const auto n = cross(a,b);
    const double n2 = dot(n,n);
    if (n2 <= root_tolerance*root_tolerance*dot(a,a)*dot(b,b) || n2 == 0) return false;
    const double v = dot(cross(relative,b),n)/n2;
    const double z = dot(cross(a,relative),n)/n2;
    if (!in_unit(v) || !in_unit(z) || !in_unit(1-v-z)) return false;
    if (std::abs(dot(n,relative)) > geometry_tolerance*std::sqrt(n2)) return false;
    w = {std::max(0.0,1-v-z), std::max(0.0,v), std::max(0.0,z)};
    const double sum = w[0]+w[1]+w[2];
    for (auto& weight : w) weight /= sum;
    return true;
}

bool edge_weights(SbVec3 a, SbVec3 b, SbVec3 c, SbVec3 d, double& weight) {
    const auto ab = b-a, cd = d-c, n = cross(ab,cd), relative = c-a;
    const double n2 = dot(n,n);
    if (n2 <= root_tolerance*root_tolerance*dot(ab,ab)*dot(cd,cd) || n2 == 0) return false;
    const double s = dot(cross(relative,cd),n)/n2, t = dot(cross(relative,ab),n)/n2;
    if (!in_unit(s) || !in_unit(t)) return false;
    const auto delta = a+ab*s-(c+cd*t);
    if (dot(delta,delta) > geometry_tolerance*geometry_tolerance) return false;
    weight = std::clamp(s,0.0,1.0);
    return true;
}

double weighted(const Weights& values, const Weights& weights) {
    return values[0]*weights[0]+values[1]*weights[1]+values[2]*weights[2];
}

void face_features(const Triangle& from, const Triangle& to, const Box& swept, const StaticTriangle& world,
                   uint32_t index, const std::array<bool, 3>& point_support, std::vector<Hit>& hits) {
    Weights before{}, after{}, closing{};
    Triangle motion{};
    bool redundant = true;
    for (uint32_t i = 0; i < 3; ++i) {
        before[i] = distance(world.plane,from[i]);
        after[i] = distance(world.plane,to[i]);
        closing[i] = before[i]-after[i];
        motion[i] = to[i]-from[i];
        redundant = redundant && (after[i] > geometry_tolerance || point_support[i]);
    }
    // A linear face is in front of the plane once every vertex is in front or constrained there.
    if (redundant || *std::max_element(before.begin(),before.end()) < -front_tolerance ||
        *std::min_element(after.begin(),after.end()) > geometry_tolerance ||
        *std::max_element(closing.begin(),closing.end()) <= geometry_tolerance) return;

    const auto accept = [&](double t, Weights w, Feature feature) {
        if (weighted(before,w) >= -front_tolerance && weighted(closing,w) > geometry_tolerance &&
            weighted(after,w) <= geometry_tolerance) hits.push_back({t,index,w,feature});
    };

    const auto a = from[1]-from[0], b = from[2]-from[0];
    const auto av = motion[1]-motion[0], bv = motion[2]-motion[0], rv = motion[0]*-1;
    const auto n0 = cross(a,b), n1 = cross(a,bv)+cross(av,b), n2 = cross(av,bv);
    for (auto p : world.vertices) {
        if (!overlaps(swept,{p,p})) continue;
        const auto r = p-from[0];
        const auto roots = roots_in_step({dot(r,n0), dot(r,n1)+dot(rv,n0),
                                          dot(r,n2)+dot(rv,n1), dot(rv,n2)},3);
        for (uint32_t j = 0; j < roots.count; ++j) {
            const double t = roots.time[j];
            const Triangle current{from[0]+motion[0]*t, from[1]+motion[1]*t, from[2]+motion[2]*t};
            Weights w{};
            if (barycentric(current,p,w)) accept(t,w,Feature::StaticVertex);
        }
    }

    for (uint32_t i = 0; i < 3; ++i) {
        const uint32_t next = (i+1)%3;
        const auto bounds = merge(segment_box(from[i],from[next]),segment_box(to[i],to[next]));
        const auto ab = from[next]-from[i], abv = motion[next]-motion[i];
        for (uint32_t j = 0; j < 3; ++j) {
            const auto c = world.vertices[j], d = world.vertices[(j+1)%3];
            if (!overlaps(bounds,segment_box(c,d))) continue;
            const auto cd = d-c, r = c-from[i];
            const auto edge_n0 = cross(ab,cd), edge_n1 = cross(abv,cd), offset_v = motion[i]*-1;
            const auto roots = roots_in_step({dot(r,edge_n0), dot(r,edge_n1)+dot(offset_v,edge_n0),
                                              dot(offset_v,edge_n1),0},2);
            for (uint32_t k = 0; k < roots.count; ++k) {
                const double time = roots.time[k];
                double along = 0;
                if (!edge_weights(from[i]+motion[i]*time,from[next]+motion[next]*time,c,d,along)) continue;
                Weights w{};
                w[i] = 1-along;
                w[next] = along;
                accept(time,w,Feature::Edges);
            }
        }
    }
}
}

bool same_plane(const Plane& a, const Plane& b) {
    const auto normal_delta = a.normal - b.normal;
    return dot(normal_delta,normal_delta) <= 1e-16 && std::abs(distance(a,b.point)) <= geometry_tolerance;
}

World::World(const std::vector<SbWorldTriangle>& input) {
    triangles.reserve(input.size());
    for (const auto& t : input) {
        const Triangle v{t.v[0],t.v[1],t.v[2]};
        const auto n = cross(v[1]-v[0],v[2]-v[0]);
        const double scale = length(n);
        if (!finite(v[0]) || !finite(v[1]) || !finite(v[2]) || !std::isfinite(scale) || scale <= 1e-9) {
            throw std::invalid_argument("invalid world triangle");
        }
        triangles.push_back({v,{v[0],n*(1/scale)},triangle_box(v)});
    }
    order.resize(triangles.size());
    std::iota(order.begin(),order.end(),uint32_t{0});
    if (!empty()) build(0,static_cast<uint32_t>(order.size()));
}

uint32_t World::build(uint32_t begin, uint32_t end) {
    const uint32_t index = static_cast<uint32_t>(tree.size());
    Box box = triangles[order[begin]].bounds;
    for (uint32_t i = begin+1; i < end; ++i) box = merge(box,triangles[order[i]].bounds);
    tree.push_back({box,begin,end,0});
    if (end-begin <= 4) return index;
    const auto size = box.hi-box.lo;
    uint32_t split_axis = 0;
    for (uint32_t i = 1; i < 3; ++i) if (axis(size,i) > axis(size,split_axis)) split_axis = i;
    const uint32_t middle = begin+(end-begin)/2;
    std::nth_element(order.begin()+begin,order.begin()+middle,order.begin()+end,[&](uint32_t a, uint32_t b) {
        const auto& aa = triangles[a].bounds;
        const auto& bb = triangles[b].bounds;
        const double ca = axis(aa.lo,split_axis)*0.5+axis(aa.hi,split_axis)*0.5;
        const double cb = axis(bb.lo,split_axis)*0.5+axis(bb.hi,split_axis)*0.5;
        return ca < cb || (ca == cb && a < b);
    });
    build(begin,middle);
    const uint32_t right = build(middle,end);
    tree[index].right = right;
    return index;
}

template<class Visitor>
void World::visit(uint32_t n, const Box& bounds, SbCcdStats& stats, const Visitor& visitor) const {
    ++stats.bvh_nodes_visited;
    const auto& node = tree[n];
    if (!overlaps(node.bounds,bounds)) return;
    if (node.right) {
        visit(n+1,bounds,stats,visitor);
        visit(node.right,bounds,stats,visitor);
        return;
    }
    for (uint32_t j = node.begin; j < node.end; ++j) {
        if (overlaps(triangles[order[j]].bounds,bounds)) visitor(order[j]);
    }
}

bool World::overlaps_body(const std::vector<SbVec3>& from, const std::vector<SbVec3>& to, SbCcdStats& stats) const {
    if (empty() || from.empty()) return false;
    Box swept = segment_box(from[0],to[0]);
    for (size_t i = 1; i < from.size(); ++i) swept = merge(swept,segment_box(from[i],to[i]));
    ++stats.bvh_nodes_visited;
    return overlaps(swept,tree[0].bounds);
}

Hit World::point(SbVec3 from, SbVec3 to, SbCcdStats& stats) const {
    Hit first;
    if (empty() || dot(to-from,to-from) <= geometry_tolerance*geometry_tolerance) return first;
    visit(0,segment_box(from,to),stats,[&](uint32_t i) {
        ++stats.point_triangle_tests;
        const auto& world = triangles[i];
        const double before = distance(world.plane,from), after = distance(world.plane,to);
        if (before < -front_tolerance || after > geometry_tolerance || before-after <= geometry_tolerance) return;
        const double time = std::clamp(before/(before-after),0.0,1.0);
        if (time > first.time || (time == first.time && i >= first.triangle) ||
            !inside(world,from+(to-from)*time)) return;
        first = {time,i,{},Feature::Point};
    });
    return first;
}

void World::face(const Triangle& from, const Triangle& to, const std::array<Hit, 3>& point_hits,
                 std::vector<Hit>& hits, SbCcdStats& stats) const {
    hits.clear();
    if (empty()) return;
    if (std::all_of(point_hits.begin(),point_hits.end(),[&](const Hit& hit) {
        return hit && same_plane(plane(point_hits[0].triangle),plane(hit.triangle));
    })) return;

    const Box swept = merge(triangle_box(from),triangle_box(to));
    visit(0,swept,stats,[&](uint32_t i) {
        ++stats.face_triangle_tests;
        std::array<bool, 3> point_support{};
        for (uint32_t j = 0; j < 3; ++j) {
            point_support[j] = point_hits[j] && same_plane(plane(i),plane(point_hits[j].triangle));
        }
        face_features(from,to,swept,triangles[i],i,point_support,hits);
    });
    if (hits.empty()) return;
    const auto order_hits = [&](const Hit& a, const Hit& b) {
        if (a.time != b.time) return a.time < b.time;
        if (a.weights != b.weights) return a.weights < b.weights;
        const auto& p = plane(a.triangle);
        const auto& q = plane(b.triangle);
        for (uint32_t i = 0; i < 3; ++i) {
            if (axis(p.normal,i) != axis(q.normal,i)) return axis(p.normal,i) < axis(q.normal,i);
        }
        const double p_offset = dot(p.normal,p.point), q_offset = dot(q.normal,q.point);
        if (p_offset != q_offset) return p_offset < q_offset;
        if (a.feature != b.feature) return a.feature < b.feature;
        return a.triangle < b.triangle;
    };
    const double time = std::min_element(hits.begin(),hits.end(),order_hits)->time;
    hits.erase(std::remove_if(hits.begin(),hits.end(),[time](const Hit& hit) {
        return hit.time > time+time_tolerance;
    }),hits.end());
    std::sort(hits.begin(),hits.end(),order_hits);
}
}
