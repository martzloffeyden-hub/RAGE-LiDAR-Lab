#include "mobile_contact.h"
#include "../../softbody/math3.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <tuple>
#include <vector>

namespace {
constexpr double meters_tolerance = 1e-8;
constexpr double weights_tolerance = 1e-8;
constexpr double root_tolerance = 64 * std::numeric_limits<double>::epsilon();
constexpr double simultaneous_fraction = 1e-10;
constexpr double world_limit = 1e9;
constexpr double inf = std::numeric_limits<double>::infinity();
using Weights = std::array<double, 3>;
using Polynomial = std::array<double, 4>;
enum class Mode { First, Manifold, Events };

struct Motion {
    SbVec3 start, delta;
    SbVec3 at(double time) const { return start + delta * time; }
};
Motion operator-(Motion a, Motion b) { return {a.start-b.start, a.delta-b.delta}; }
using Face = std::array<Motion, 3>;

double component(SbVec3 value, size_t axis) {
    return std::array<double,3>{value.x,value.y,value.z}[axis];
}

double extent(Motion motion) {
    const auto norm1 = [](SbVec3 p) { return std::abs(p.x)+std::abs(p.y)+std::abs(p.z); };
    return norm1(motion.start)+norm1(motion.delta);
}

struct Box {
    SbVec3 lo{inf,inf,inf}, hi{-inf,-inf,-inf};
    void add(SbVec3 point) {
        lo = {std::min(lo.x,point.x),std::min(lo.y,point.y),std::min(lo.z,point.z)};
        hi = {std::max(hi.x,point.x),std::max(hi.y,point.y),std::max(hi.z,point.z)};
    }
    void add(const Box& box) { add(box.lo); add(box.hi); }
    size_t widest_axis() const {
        const SbVec3 size = hi-lo;
        if (size.x >= size.y && size.x >= size.z) return 0;
        return size.y >= size.z ? 1 : 2;
    }
};

bool overlaps(const Box& a, const Box& b) {
    for (size_t i = 0; i < 3; ++i) {
        if (component(a.lo,i) > component(b.hi,i)+meters_tolerance ||
            component(b.lo,i) > component(a.hi,i)+meters_tolerance) return false;
    }
    return true;
}

Box swept(Motion point) {
    Box result;
    result.add(point.start);
    result.add(point.at(1));
    return result;
}

bool shares_time(const Box& a0, const Box& a1, const Box& b0, const Box& b1) {
    double lower = 0, upper = 1;
    const auto constrain = [&](double before, double after) {
        before += meters_tolerance;
        after += meters_tolerance;
        if (before < 0 && after < 0) return false;
        if (before < 0) lower = std::max(lower,before/(before-after));
        if (after < 0) upper = std::min(upper,before/(before-after));
        return lower <= upper+root_tolerance;
    };
    // Interpolated endpoint maxima and minima enclose all linear vertex trajectories.
    for (size_t i = 0; i < 3; ++i) {
        if (!constrain(component(a0.hi,i)-component(b0.lo,i),component(a1.hi,i)-component(b1.lo,i)) ||
            !constrain(component(b0.hi,i)-component(a0.lo,i),component(b1.hi,i)-component(a1.lo,i)))
            return false;
    }
    return true;
}

bool bounded(SbVec3 p) {
    return finite(p) && std::max({std::abs(p.x),std::abs(p.y),std::abs(p.z)}) <= world_limit;
}

struct RootSet {
    std::array<double,3> times{};
    size_t count = 0;
    bool all = false;
    void add(double value) {
        if (count < times.size() && (!count || value-times[count-1] > root_tolerance))
            times[count++] = value;
    }
};

double eval(const Polynomial& c, int degree, double t) {
    double value = c[degree];
    while (degree) value = value*t + c[--degree];
    return value;
}

RootSet roots_in_unit(Polynomial c, double roundoff_scale) {
    const double scale = std::max({std::abs(c[0]),std::abs(c[1]),std::abs(c[2]),std::abs(c[3])});
    RootSet result;
    if (scale <= root_tolerance*roundoff_scale) {
        result.all = true;
        return result;
    }
    for (auto& term : c) term /= scale;
    int degree = 3;
    while (degree && std::abs(c[degree]) <= root_tolerance) --degree;
    if (!degree) return result;
    if (degree == 1) {
        const double t = -c[0]/c[1];
        if (t >= -root_tolerance && t <= 1+root_tolerance) result.add(std::clamp(t,0.0,1.0));
        return result;
    }

    // Monotone intervals also expose grazing roots at stationary points.
    const auto split = roots_in_unit({c[1],2*c[2],3*c[3],0}, 0);
    double low = 0, f_low = c[0];
    if (std::abs(f_low) <= root_tolerance) result.add(0);
    for (size_t i = 0; i <= split.count; ++i) {
        const double high = i == split.count ? 1 : split.times[i];
        if (high <= low) continue;
        const double f_high = eval(c,degree,high);
        if (std::abs(f_low) > root_tolerance && std::abs(f_high) > root_tolerance &&
            std::signbit(f_low) != std::signbit(f_high)) {
            double a = low, b = high;
            for (int k = 0; k < 50; ++k) {
                const double m = a+(b-a)*.5;
                if (std::signbit(eval(c,degree,m)) == std::signbit(f_low)) a = m;
                else b = m;
            }
            result.add(a+(b-a)*.5);
        }
        if (std::abs(f_high) <= root_tolerance) result.add(high);
        low = high;
        f_low = f_high;
    }
    return result;
}

using VectorQuadratic = std::array<SbVec3,3>;

VectorQuadratic cross_polynomial(Motion a, Motion b) {
    return {cross(a.start,b.start), cross(a.start,b.delta)+cross(a.delta,b.start), cross(a.delta,b.delta)};
}

RootSet coplanarity(Motion relative, Motion a, Motion b) {
    const auto n = cross_polynomial(a,b);
    return roots_in_unit({dot(relative.start,n[0]), dot(relative.start,n[1])+dot(relative.delta,n[0]),
                          dot(relative.start,n[2])+dot(relative.delta,n[1]), dot(relative.delta,n[2])},
                          extent(relative)*extent(a)*extent(b));
}

RootSet vector_zero(const VectorQuadratic& q, double magnitude) {
    Polynomial largest{};
    double scale = -1;
    for (size_t i = 0; i < 3; ++i) {
        const Polynomial c{component(q[0],i),component(q[1],i),component(q[2],i),0};
        const double s = std::max({std::abs(c[0]),std::abs(c[1]),std::abs(c[2])});
        if (s > scale) { largest = c; scale = s; }
    }
    return roots_in_unit(largest,magnitude);
}

bool in_unit(double t) { return t >= -weights_tolerance && t <= 1+weights_tolerance; }

bool usable_normal(SbVec3 n, SbVec3 a, SbVec3 b) {
    return length(n) > root_tolerance*length(a)*length(b);
}

bool barycentric(const Face& face, SbVec3 p, double t, Weights& weights, SbVec3& normal) {
    const SbVec3 base = face[0].at(t), a = face[1].at(t)-base, b = face[2].at(t)-base;
    const SbVec3 r = p-base;
    normal = cross(a,b);
    if (!usable_normal(normal,a,b) || std::abs(dot(normal,r)) > meters_tolerance*length(normal))
        return false;
    const double n2 = dot(normal,normal);
    const double v = dot(cross(r,b),normal)/n2, w = dot(cross(a,r),normal)/n2;
    if (!in_unit(v) || !in_unit(w) || !in_unit(1-v-w)) return false;
    weights = {std::max(0.0,1-v-w), std::max(0.0,v), std::max(0.0,w)};
    const double sum = weights[0]+weights[1]+weights[2];
    for (auto& weight : weights) weight /= sum;
    return true;
}

Weights at_vertex(size_t vertex) {
    Weights w{};
    w[vertex] = 1;
    return w;
}

Weights at_edge(size_t start, double amount) {
    Weights w{};
    w[start] = 1-amount;
    w[(start+1)%3] = amount;
    return w;
}

Motion interpolated(const Face& face, const Weights& w) {
    Motion out{};
    for (size_t i = 0; i < 3; ++i) {
        out.start += face[i].start*w[i];
        out.delta += face[i].delta*w[i];
    }
    return out;
}

struct NarrowPhase {
    Face a{}, b{};
    SbVec3 origin{};
    McContact best{};
    std::vector<McContact>* manifold;
    bool all_times;

    NarrowPhase(const McBodySweep& sa, uint32_t ia, const McBodySweep& sb, uint32_t ib,
                std::vector<McContact>* witnesses, Mode mode)
        : manifold(witnesses), all_times(mode == Mode::Events) {
        origin = sa.begin_vertices[sa.faces[ia].v[0]];
        for (size_t i = 0; i < 3; ++i) {
            const uint32_t va = sa.faces[ia].v[i], vb = sb.faces[ib].v[i];
            a[i] = {sa.begin_vertices[va]-origin,sa.end_vertices[va]-sa.begin_vertices[va]};
            b[i] = {sb.begin_vertices[vb]-origin,sb.end_vertices[vb]-sb.begin_vertices[vb]};
        }
        best.body_a = sa.body_id;
        best.body_b = sb.body_id;
        best.face_a = ia;
        best.face_b = ib;
        best.fraction = inf;
    }

    bool considers(double t) const {
        return all_times || (manifold ? t <= best.fraction+simultaneous_fraction : t < best.fraction);
    }

    void admit(double t, const Weights& wa, const Weights& wb, SbVec3 normal, uint32_t feature, uint32_t flags) {
        if (!considers(t)) return;
        const Motion pa = interpolated(a,wa), pb = interpolated(b,wb);
        const SbVec3 xa = pa.at(t), xb = pb.at(t);
        if (length(xa-xb) > meters_tolerance || length(normal) == 0) return;
        normal = unit(normal);
        const double speed = dot(pa.delta-pb.delta,normal);
        if (speed > 0) normal = normal*-1;
        if (std::abs(speed) <= meters_tolerance) flags |= MC_GRAZING;
        if (t <= root_tolerance) flags |= MC_INITIAL;
        McContact hit = best;
        hit.fraction = t;
        hit.position = origin+(xa+xb)*.5;
        hit.normal = normal;
        hit.feature = feature;
        hit.flags = flags;
        std::copy(wa.begin(),wa.end(),hit.weights_a);
        std::copy(wb.begin(),wb.end(),hit.weights_b);
        if (t < best.fraction) best = hit;
        if (!manifold) return;
        if (!all_times) {
            const auto later = [&](const McContact& h) { return h.fraction > best.fraction+simultaneous_fraction; };
            manifold->erase(std::remove_if(manifold->begin(),manifold->end(),later),manifold->end());
        }
        for (const auto& h : *manifold) {
            if (std::abs(h.fraction-t) <= simultaneous_fraction &&
                length(h.position-hit.position) <= meters_tolerance && dot(h.normal,normal) >= 1-root_tolerance)
                return;
        }
        manifold->push_back(hit);
    }

    void vertex_face(bool vertex_in_a, size_t vertex) {
        const Motion v = (vertex_in_a ? a : b)[vertex];
        const Face& face = vertex_in_a ? b : a;
        const auto roots = coplanarity(v-face[0],face[1]-face[0],face[2]-face[0]);
        const auto accept = [&](double t, uint32_t flags, size_t edge) {
            if (!considers(t)) return;
            Weights weights{};
            SbVec3 normal{};
            if (!barycentric(face,v.at(t),t,weights,normal)) return;
            if (edge < 3) {
                const SbVec3 tangent = face[(edge+1)%3].at(t)-face[edge].at(t);
                normal = cross(tangent,normal);
            }
            const Weights direct = at_vertex(vertex);
            admit(t,vertex_in_a ? direct : weights,vertex_in_a ? weights : direct,
                  normal,MC_VERTEX_FACE,flags);
        };
        if (!roots.all) {
            for (size_t i = 0; i < roots.count; ++i) accept(roots.times[i],0,3);
            return;
        }

        accept(0,MC_COPLANAR,3);
        for (size_t i = 0; i < 3; ++i) {
            const size_t next = (i+1)%3;
            const Motion edge = face[next]-face[i], relative = v-face[i];
            const auto along = vector_zero(cross_polynomial(edge,relative),extent(edge)*extent(relative));
            for (size_t j = 0; j < along.count; ++j) accept(along.times[j],MC_COPLANAR,i);
            if (!along.all) continue;
            for (size_t end : {i,next}) {
                const Motion to_end = v-face[end];
                const auto meet = vector_zero({to_end.start,to_end.delta,{}},0);
                for (size_t j = 0; j < meet.count; ++j) accept(meet.times[j],MC_COPLANAR,i);
            }
        }
        accept(1,MC_COPLANAR,3);
    }

    void edge_edge(size_t ai, size_t bi) {
        const Motion ax = a[(ai+1)%3]-a[ai], bx = b[(bi+1)%3]-b[bi], r = b[bi]-a[ai];
        const auto roots = coplanarity(r,ax,bx);
        const auto accept = [&](double t, uint32_t flags) {
            if (!considers(t)) return;
            const SbVec3 x = ax.at(t), y = bx.at(t), r_at = r.at(t), normal = cross(x,y);
            if (!usable_normal(normal,x,y)) return;
            const double n2 = dot(normal,normal);
            const double s = dot(cross(r_at,y),normal)/n2, u = dot(cross(r_at,x),normal)/n2;
            if (!in_unit(s) || !in_unit(u)) return;
            admit(t,at_edge(ai,std::clamp(s,0.0,1.0)),at_edge(bi,std::clamp(u,0.0,1.0)),
                  normal,MC_EDGE_EDGE,flags);
        };
        for (size_t i = 0; i < roots.count; ++i) accept(roots.times[i],0);
        // In a coplanar sweep, entry between finite edges yields a vertex-on-edge witness.
        if (roots.all) accept(0,MC_COPLANAR);
    }

    void initial_edge_face(bool edge_in_a, size_t edge) {
        const Face& from = edge_in_a ? a : b;
        const Face& to = edge_in_a ? b : a;
        const SbVec3 p = from[edge].start, q = from[(edge+1)%3].start;
        const SbVec3 x = to[1].start-to[0].start, y = to[2].start-to[0].start;
        SbVec3 n = cross(x,y);
        if (!usable_normal(n,x,y)) return;
        const double dp = dot(n,p-to[0].start), dq = dot(n,q-to[0].start);
        if (std::abs(dp-dq) <= meters_tolerance*length(n)) return;
        const double slide = dp/(dp-dq);
        if (!in_unit(slide)) return;
        const double along = std::clamp(slide,0.0,1.0);
        const Weights on_edge = at_edge(edge,along);
        Weights on_face{};
        if (!barycentric(to,p+(q-p)*along,0,on_face,n)) return;
        admit(0,edge_in_a ? on_edge : on_face,edge_in_a ? on_face : on_edge,
              n,MC_INITIAL_EDGE_FACE,0);
    }

    void run() {
        Box a0, b0;
        for (size_t i = 0; i < 3; ++i) { a0.add(a[i].start); b0.add(b[i].start); }
        if (overlaps(a0,b0)) {
            for (size_t i = 0; i < 3 && (manifold || best.fraction != 0); ++i) {
                initial_edge_face(true,i);
                initial_edge_face(false,i);
            }
        }
        if (!manifold && best.fraction == 0) return;
        std::array<Box,3> va, vb, ea, eb;
        Box sa, sb;
        for (size_t i = 0; i < 3; ++i) {
            va[i] = swept(a[i]);
            vb[i] = swept(b[i]);
            sa.add(va[i]);
            sb.add(vb[i]);
        }
        for (size_t i = 0; i < 3; ++i) {
            ea[i] = va[i]; ea[i].add(va[(i+1)%3]);
            eb[i] = vb[i]; eb[i].add(vb[(i+1)%3]);
        }
        for (size_t i = 0; i < 3 && (manifold || best.fraction != 0); ++i) {
            if (overlaps(va[i],sb)) vertex_face(true,i);
            if (overlaps(vb[i],sa)) vertex_face(false,i);
            for (size_t j = 0; j < 3; ++j) {
                if (overlaps(ea[i],eb[j])) edge_edge(i,j);
            }
        }
    }
};

struct Node {
    Box bounds;
    size_t begin, end, left = 0, right = 0;
    bool leaf() const { return !left; }
};

struct Body {
    const McBodySweep* input;
    Box bounds, first, last;
    std::vector<Box> face_boxes;
    std::vector<uint32_t> order;
    std::vector<Node> tree;

    explicit Body(const McBodySweep& sweep) : input(&sweep) {}

    bool prepare() {
        if (!input->begin_vertices || !input->end_vertices || !input->faces ||
            input->vertex_count < 3 || !input->face_count) return false;
        for (uint32_t i = 0; i < input->vertex_count; ++i) {
            const SbVec3 a = input->begin_vertices[i], b = input->end_vertices[i];
            if (!bounded(a) || !bounded(b)) return false;
            first.add(a);
            last.add(b);
        }
        for (uint32_t i = 0; i < input->face_count; ++i) {
            const auto& v = input->faces[i].v;
            if (std::max({v[0],v[1],v[2]}) >= input->vertex_count ||
                v[0] == v[1] || v[1] == v[2] || v[0] == v[2]) return false;
        }
        bounds.add(first);
        bounds.add(last);
        return true;
    }

    size_t build(size_t begin, size_t end) {
        Node node{{},begin,end};
        for (size_t i = begin; i < end; ++i) node.bounds.add(face_boxes[order[i]]);
        const size_t index = tree.size();
        tree.push_back(node);
        if (end-begin <= 4) return index;
        const size_t mid = begin+(end-begin)/2, axis = node.bounds.widest_axis();
        const auto center = [&](uint32_t f) {
            return component(face_boxes[f].lo,axis)+component(face_boxes[f].hi,axis);
        };
        std::nth_element(order.begin()+begin,order.begin()+mid,order.begin()+end,
                         [&](uint32_t a, uint32_t b) {
                             const double x = center(a), y = center(b);
                             return x == y ? a < b : x < y;
                         });
        node.left = build(begin,mid);
        node.right = build(mid,end);
        tree[index] = node;
        return index;
    }

    void ensure_tree() {
        if (!tree.empty()) return;
        face_boxes.resize(input->face_count);
        order.resize(input->face_count);
        std::iota(order.begin(),order.end(),uint32_t{0});
        for (uint32_t i = 0; i < input->face_count; ++i) {
            for (uint32_t v : input->faces[i].v) {
                face_boxes[i].add(input->begin_vertices[v]);
                face_boxes[i].add(input->end_vertices[v]);
            }
        }
        build(0,input->face_count);
    }
};

struct BudgetExhausted {};

void charge(uint64_t& available, uint64_t cost = 1) {
    if (cost>available) throw BudgetExhausted{};
    available-=cost;
}

void visit(const Body& a, size_t ai, const Body& b, size_t bi, std::vector<McContact>& hits, McStats& stats,
           std::vector<McContact>* manifold, uint32_t capacity, Mode mode, McBudget* budget) {
    const Node& x = a.tree[ai];
    const Node& y = b.tree[bi];
    if (budget) charge(budget->bvh_pairs);
    ++stats.bvh_pairs;
    if (!overlaps(x.bounds,y.bounds)) return;
    if (x.leaf() && y.leaf()) {
        const auto record = [&](const McContact& hit) {
            ++stats.required;
            if (hits.size() < capacity) hits.push_back(hit);
            else if (budget) throw BudgetExhausted{};
        };
        for (size_t i = x.begin; i < x.end; ++i) {
            for (size_t j = y.begin; j < y.end; ++j) {
                const uint32_t fa = a.order[i], fb = b.order[j];
                if (!overlaps(a.face_boxes[fa],b.face_boxes[fb])) continue;
                if (budget) charge(budget->face_pairs);
                ++stats.face_pairs;
                if (manifold) manifold->clear();
                NarrowPhase pair(*a.input,fa,*b.input,fb,manifold,mode);
                pair.run();
                if (manifold) {
                    for (const auto& hit : *manifold) record(hit);
                } else if (pair.best.fraction <= 1) {
                    record(pair.best);
                }
            }
        }
        return;
    }
    if (y.leaf() || (!x.leaf() && x.end-x.begin >= y.end-y.begin)) {
        visit(a,x.left,b,bi,hits,stats,manifold,capacity,mode,budget);
        visit(a,x.right,b,bi,hits,stats,manifold,capacity,mode,budget);
    } else {
        visit(a,ai,b,y.left,hits,stats,manifold,capacity,mode,budget);
        visit(a,ai,b,y.right,hits,stats,manifold,capacity,mode,budget);
    }
}
int detect(const McBodySweep* inputs, uint32_t count, McContact* out, uint32_t capacity, McStats* stats,
           Mode mode, McBudget* budget = nullptr) {
    if (!stats) return MC_BAD_ARGUMENT;
    *stats = {};
    if ((!inputs && count) || (!out && capacity)) return MC_BAD_ARGUMENT;
    if (!count) return MC_OK;
    McStats observed{};
    try {
        if (budget && (count>budget->vertices || count>budget->faces)) return MC_BUDGET;
        Box world;
        std::vector<Body> bodies;
        std::vector<uint64_t> ids;
        bodies.reserve(count);
        ids.reserve(count);
        for (uint32_t i = 0; i < count; ++i) {
            if (budget) {
                charge(budget->vertices,inputs[i].vertex_count);
                charge(budget->faces,inputs[i].face_count);
            }
            auto& body = bodies.emplace_back(inputs[i]);
            if (!body.prepare()) return MC_BAD_ARGUMENT;
            world.add(body.bounds);
            ids.push_back(inputs[i].body_id);
        }
        std::sort(ids.begin(),ids.end());
        if (std::adjacent_find(ids.begin(),ids.end()) != ids.end()) return MC_BAD_ARGUMENT;
        const size_t axis = world.widest_axis();
        const auto lower = [&](const Body& b) { return component(b.bounds.lo,axis); };
        std::sort(bodies.begin(),bodies.end(),[&](const Body& a, const Body& b) {
            return lower(a) == lower(b) ? a.input->body_id < b.input->body_id : lower(a) < lower(b);
        });

        std::vector<McContact> hits, scratch;
        auto* manifold = mode == Mode::First ? nullptr : &scratch;
        for (size_t i = 0; i < bodies.size(); ++i) {
            Body& a = bodies[i];
            const double hi = component(a.bounds.hi,axis)+meters_tolerance;
            for (size_t j = i+1; j < bodies.size() && lower(bodies[j]) <= hi; ++j) {
                if (budget) charge(budget->axis_pairs);
                Body& b = bodies[j];
                if (!overlaps(a.bounds,b.bounds)) continue;
                ++observed.body_pairs;
                if (!shares_time(a.first,a.last,b.first,b.last)) continue;
                a.ensure_tree();
                b.ensure_tree();
                if (a.input->body_id < b.input->body_id) visit(a,0,b,0,hits,observed,manifold,capacity,mode,budget);
                else visit(b,0,a,0,hits,observed,manifold,capacity,mode,budget);
            }
        }
        *stats = observed;
        if (observed.required > capacity) return MC_OVERFLOW;
        std::sort(hits.begin(),hits.end(),[](const McContact& a, const McContact& b) {
            return std::tie(a.fraction,a.body_a,a.body_b,a.face_a,a.face_b,
                            a.position.x,a.position.y,a.position.z,a.normal.x,a.normal.y,a.normal.z) <
                   std::tie(b.fraction,b.body_a,b.body_b,b.face_a,b.face_b,
                            b.position.x,b.position.y,b.position.z,b.normal.x,b.normal.y,b.normal.z);
        });
        if (!hits.empty()) std::copy(hits.begin(),hits.end(),out);
        return MC_OK;
    } catch (const BudgetExhausted&) {
        *stats = observed;
        return MC_BUDGET;
    } catch (...) {
        *stats = {};
        return MC_INTERNAL_ERROR;
    }
}
}

uint32_t mc_abi_version(void) { return 1; }

int mc_detect(const McBodySweep* inputs, uint32_t count, McContact* out, uint32_t capacity, McStats* stats) {
    return detect(inputs,count,out,capacity,stats,Mode::First);
}

int mc_detect_manifold(const McBodySweep* inputs, uint32_t count, McContact* out, uint32_t capacity, McStats* stats) {
    return detect(inputs,count,out,capacity,stats,Mode::Manifold);
}

int mc_detect_events(const McBodySweep* inputs, uint32_t count, McContact* out, uint32_t capacity, McStats* stats) {
    return detect(inputs,count,out,capacity,stats,Mode::Events);
}

int mc_detect_events_limited(const McBodySweep* inputs, uint32_t count, McContact* out,
                             uint32_t capacity, McStats* stats, McBudget* budget) {
    if (!budget) return MC_BAD_ARGUMENT;
    return detect(inputs,count,out,capacity,stats,Mode::Events,budget);
}
