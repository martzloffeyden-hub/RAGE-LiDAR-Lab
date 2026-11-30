#include "mobile_contact.h"
#include "../../softbody/math3.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <tuple>
#include <vector>

namespace {
using Triangle = std::array<SbVec3,3>;
constexpr double miss = std::numeric_limits<double>::infinity();
constexpr SbFace single_face{{0,1,2}};

struct Sweep {
    uint64_t id;
    Triangle begin, end;
    McBodySweep view() const { return {id,begin.data(),end.data(),&single_face,3,1}; }
};

void check(bool ok, const char* message) { if (!ok) throw std::runtime_error(message); }

void close(double value, double expected, double tolerance, const char* message) {
    if (!(std::abs(value-expected) <= tolerance)) {
        std::cerr << std::setprecision(16) << message << " got " << value << " expected " << expected << '\n';
        throw std::runtime_error(message);
    }
}

Triangle translated(Triangle face, SbVec3 displacement) {
    for (auto& p : face) p += displacement;
    return face;
}

const Sweep& owner(const Sweep& a, const Sweep& b, uint64_t id) {
    check(a.id == id || b.id == id, "unknown body ID");
    return a.id == id ? a : b;
}

struct PairResult { McContact contact{}; McStats stats{}; };

PairResult detect(const Sweep& a, const Sweep& b) {
    const McBodySweep views[]{a.view(),b.view()};
    PairResult result;
    check(mc_detect(views,2,&result.contact,1,&result.stats) == MC_OK, "single-face result");
    if (!result.stats.required) result.contact.fraction = miss;
    return result;
}

SbVec3 interpolate(const Sweep& body, const double weights[3], double time) {
    SbVec3 result{};
    double sum = 0;
    for (int i = 0; i < 3; ++i) {
        check(weights[i] >= 0 && weights[i] <= 1, "invalid barycentric weight");
        const SbVec3 point = body.begin[i]+(body.end[i]-body.begin[i])*time;
        result += point*weights[i];
        sum += weights[i];
    }
    close(sum,1,1e-12,"weight sum");
    return result;
}

void check_witness(const McContact& hit, const Sweep& a, const Sweep& b, double tolerance = 2e-8) {
    check(hit.body_a < hit.body_b && hit.face_a == 0 && hit.face_b == 0, "witness IDs");
    check(hit.fraction >= 0 && hit.fraction <= 1, "witness fraction");
    const auto point_a = interpolate(owner(a,b,hit.body_a),hit.weights_a,hit.fraction);
    const auto point_b = interpolate(owner(a,b,hit.body_b),hit.weights_b,hit.fraction);
    close(length(point_a-point_b),0,tolerance,"witness closure");
    close(length(hit.position-point_a),0,tolerance,"witness position");
    close(length(hit.normal),1,1e-12,"normal length");
    const SbVec3 da = interpolate(owner(a,b,hit.body_a),hit.weights_a,1)-
                      interpolate(owner(a,b,hit.body_a),hit.weights_a,0);
    const SbVec3 db = interpolate(owner(a,b,hit.body_b),hit.weights_b,1)-
                      interpolate(owner(a,b,hit.body_b),hit.weights_b,0);
    check(dot(da-db,hit.normal) <= tolerance, "closing normal");
}

constexpr Triangle tile{{{0,-1,-1},{0,1,-1},{0,0,1}}};

Sweep panel(uint64_t id, double start, double end, SbVec3 offset = {}) {
    return {id,translated(tile,offset+SbVec3{start,0,0}),translated(tile,offset+SbVec3{end,0,0})};
}

std::pair<Sweep,Sweep> edge_scene() {
    const Triangle a{{{-1,0,-1},{1,0,-1},{0,-1,-2}}};
    const Triangle b{{{0,-1,0},{0,1,0},{1,0,1}}};
    return {{10,a,translated(a,{0,0,2})},{20,b,translated(b,{0,0,.5})}};
}

void feature_checks(std::ostream& evidence) {
    const Sweep head = panel(20,-2,2), wall = panel(10,2,0);
    const auto translating = detect(head,wall).contact;
    check_witness(translating,head,wall);
    close(translating.fraction,2.0/3,1e-12,"opposing plate TOI");
    evidence << "opposing_plates," << translating.fraction << ',' << translating.feature << ',' << translating.flags << '\n';
    const McBodySweep co_linear[]{head.view(),wall.view()};
    std::array<McContact,6> face_supports{};
    McStats stats{};
    check(mc_detect_manifold(co_linear,2,face_supports.data(),6,&stats) == MC_OK && stats.required == 3,
          "coincident face supports");
    for (size_t i = 0; i < 3; ++i) {
        check_witness(face_supports[i],head,wall);
        close(face_supports[i].fraction,2.0/3,1e-12,"face support TOI");
        for (size_t j = 0; j < i; ++j)
            check(length(face_supports[i].position-face_supports[j].position) > 1,"repeated support");
    }
    evidence << "coincident_faces_manifold," << face_supports[0].fraction << ',' << face_supports[0].feature
             << ',' << face_supports[0].flags << '\n';

    const Sweep bending{8,{{{0,0,0},{1,0,0},{0,1,0}}},{{{0,0,0},{1,1,0},{0,1,1}}}};
    constexpr double t = .371;
    const SbVec3 p{.18,.42,-(.1*t*t*t+.26*t*t+.18*t)};
    const Triangle shape{{p,p+SbVec3{.01,.02,-.25},p+SbVec3{.05,.03,-.2}}};
    const Sweep rising{7,shape,translated(shape,{.1,-.08,.6})};
    const auto cubic = detect(rising,bending).contact;
    check_witness(cubic,rising,bending);
    close(cubic.fraction,t,1e-12,"genuine cubic TOI");
    check(cubic.feature == MC_VERTEX_FACE,"expected vertex-face");
    evidence << "deforming_cubic," << cubic.fraction << ',' << cubic.feature << ',' << cubic.flags << '\n';

    const SbVec3 p3{.3,.1,-.012};
    const Triangle triple{{p3,p3+SbVec3{.01,.02,-.25},p3+SbVec3{.05,.03,-.2}}};
    const Sweep first_root{7,triple,translated(triple,{.15,.525,.199})};
    const auto three_roots = detect(first_root,bending).contact;
    check_witness(three_roots,first_root,bending);
    close(three_roots.fraction,.2,1e-12,"first of three roots");
    evidence << "three_cubic_roots," << three_roots.fraction << ',' << three_roots.feature
             << ',' << three_roots.flags << '\n';

    const auto [edge_a,edge_b] = edge_scene();
    const auto edge = detect(edge_a,edge_b).contact;
    check_witness(edge,edge_a,edge_b);
    close(edge.fraction,2.0/3,1e-12,"edge-edge TOI");
    check(edge.feature == MC_EDGE_EDGE,"expected edge-edge");
    close(edge.weights_a[0],.5,1e-12,"edge A first weight");
    close(edge.weights_b[0],.5,1e-12,"edge B first weight");
    evidence << "moving_edges," << edge.fraction << ',' << edge.feature << ',' << edge.flags << '\n';

    const Triangle sliding{{{-2,-.2,0},{-1,0,0},{-2,.2,0}}};
    const Triangle waiting{{{0,-1,0},{0,1,0},{1,0,0}}};
    const Sweep slider{1,sliding,translated(sliding,{4,0,0})}, stationary{2,waiting,waiting};
    const auto coplanar = detect(slider,stationary).contact;
    check_witness(coplanar,slider,stationary);
    close(coplanar.fraction,.25,1e-12,"coplanar entry TOI");
    check(coplanar.flags == MC_COPLANAR,"expected coplanar crossing");
    close(coplanar.normal.x,-1,1e-12,"coplanar inward normal");
    evidence << "coplanar_entry," << coplanar.fraction << ',' << coplanar.feature << ',' << coplanar.flags << '\n';

    const Triangle tangent{{{.25,.25,.0625},{.30,.17,.1925},{.32,.26,.2225}}};
    const Sweep point{7,tangent,tangent};
    const auto grazing = detect(point,bending).contact;
    check_witness(grazing,point,bending);
    close(grazing.fraction,.5,1e-12,"repeated root");
    check(grazing.flags == MC_GRAZING,"expected grazing contact");
    evidence << "double_root," << grazing.fraction << ',' << grazing.feature << ',' << grazing.flags << '\n';

    const Triangle flat{{{-1,-1,0},{1,-1,0},{0,1,0}}};
    const Triangle piercing{{{.05,-.30,-1},{.05,.40,1},{.05,.7,-1}}};
    const Sweep flat_body{1,flat,flat}, initial_body{2,piercing,piercing};
    const auto crossing = detect(flat_body,initial_body).contact;
    check_witness(crossing,flat_body,initial_body);
    check((crossing.flags & MC_INITIAL) && crossing.feature == MC_INITIAL_EDGE_FACE,"initial crossing");
    close(crossing.fraction,0,0,"initial crossing TOI");
    evidence << "initial_edge_face," << crossing.fraction << ',' << crossing.feature << ',' << crossing.flags << '\n';

    const auto separated = detect(panel(1,-1,1),panel(2,0,2));
    check(separated.stats.body_pairs == 1 && separated.stats.face_pairs == 0 && !separated.stats.required,
          "overlapping swept boxes with separated time trajectories");
    evidence << "overlap_boxes_separated_in_time,miss,0,0\n";

    const SbVec3 datum{1e6,-3e5,2e5};
    const Sweep far_a{edge_a.id,translated(edge_a.begin,datum),translated(edge_a.end,datum)};
    const Sweep far_b{edge_b.id,translated(edge_b.begin,datum),translated(edge_b.end,datum)};
    const auto shifted = detect(far_a,far_b).contact;
    check_witness(shifted,far_a,far_b);
    close(shifted.fraction,edge.fraction,1e-11,"far-world invariance");
    close(length(shifted.position-datum-edge.position),0,1e-9,"far-world contact");
    evidence << "translation_one_million_meters," << shifted.fraction << ',' << shifted.feature << ',' << shifted.flags << '\n';
}

double continuous_sat(const Sweep& a, const Sweep& b) {
    // With fixed orientations every projected separation is affine in time.
    Triangle edges_a{}, edges_b{};
    for (size_t i = 0; i < 3; ++i) {
        edges_a[i] = a.begin[(i+1)%3]-a.begin[i];
        edges_b[i] = b.begin[(i+1)%3]-b.begin[i];
    }
    const SbVec3 na = cross(edges_a[0],edges_a[1]), nb = cross(edges_b[0],edges_b[1]);
    const SbVec3 velocity = (a.end[0]-a.begin[0])-(b.end[0]-b.begin[0]);
    double earliest = 0, latest = 1;
    const auto restrict_axis = [&](SbVec3 axis) {
        if (length(axis) <= 1e-12) return true;
        axis = unit(axis);
        double min_a = miss, max_a = -miss, min_b = miss, max_b = -miss;
        for (size_t i = 0; i < 3; ++i) {
            const double pa = dot(axis,a.begin[i]), pb = dot(axis,b.begin[i]);
            min_a = std::min(min_a,pa); max_a = std::max(max_a,pa);
            min_b = std::min(min_b,pb); max_b = std::max(max_b,pb);
        }
        const double speed = dot(axis,velocity);
        if (std::abs(speed) < 1e-13) return max_a >= min_b-1e-12 && min_a <= max_b+1e-12;
        const double entry_a = (min_b-max_a)/speed, entry_b = (max_b-min_a)/speed;
        earliest = std::max(earliest,std::min(entry_a,entry_b));
        latest = std::min(latest,std::max(entry_a,entry_b));
        return earliest <= latest;
    };
    if (!restrict_axis(na) || !restrict_axis(nb)) return miss;
    for (size_t i = 0; i < 3; ++i) {
        if (!restrict_axis(cross(edges_a[i],na)) || !restrict_axis(cross(edges_b[i],nb))) return miss;
        for (size_t j = 0; j < 3; ++j) {
            if (!restrict_axis(cross(edges_a[i],edges_b[j]))) return miss;
        }
    }
    return earliest;
}

struct Rng {
    uint32_t state = 0x729ac451u;
    double scalar() {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return 2*(double(state)*(1.0/4294967296.0))-1;
    }
    SbVec3 vector() { return {scalar(),scalar(),scalar()}; }
};

void sat_checks(std::ostream& evidence) {
    Rng rng;
    size_t hits = 0, initial_hits = 0;
    double largest_error = 0;
    for (size_t i = 0; i < 1600; ++i) {
        const SbVec3 o = rng.vector()*1.3, p = rng.vector()*1.3;
        Triangle triangle_a{}, triangle_b{};
        for (size_t j = 0; j < 3; ++j) {
            triangle_a[j] = o+rng.vector();
            triangle_b[j] = p+rng.vector();
        }
        if (i%5 == 0) {
            for (auto& q : triangle_a) q.z = 0;
            for (auto& q : triangle_b) q.z = 0;
        }
        SbVec3 step_a = rng.vector()*1.9, step_b = rng.vector()*1.9;
        if (i%5 == 0) step_a.z = step_b.z = 0;
        const Sweep a{2,triangle_a,translated(triangle_a,step_a)}, b{1,triangle_b,translated(triangle_b,step_b)};
        const auto actual = detect(a,b).contact;
        const double expected = continuous_sat(a,b);
        if (std::isfinite(expected) != std::isfinite(actual.fraction) ||
            (std::isfinite(expected) && std::abs(expected-actual.fraction) > 4e-9)) {
            std::cerr << "continuous SAT example index " << i << " actual " << actual.fraction
                      << " expected " << expected << '\n';
            throw std::runtime_error("continuous SAT disagreement");
        }
        if (!std::isfinite(expected)) continue;
        ++hits;
        if (expected == 0) ++initial_hits;
        largest_error = std::max(largest_error,std::abs(expected-actual.fraction));
        check_witness(actual,a,b);
    }
    check(hits > 100 && hits < 1500 && initial_hits > 20,"fixture contact coverage");
    evidence << "independent_continuous_sat,1600," << hits << ',' << 1600-hits << ',' << initial_hits
             << ',' << largest_error << '\n';
}

void batch_checks() {
    const auto a = panel(10,-1,3), b = panel(20,0,0), c = panel(30,2,2);
    const auto d = panel(4,-1,3,{0,10,0}), e = panel(5,0,0,{0,10,0});
    std::array<McBodySweep,5> inputs{a.view(),b.view(),c.view(),d.view(),e.view()};
    std::array<McContact,4> out{}, reverse{};
    McStats count{};
    check(mc_detect(inputs.data(),5,nullptr,0,&count) == MC_OVERFLOW && count.required == 3,
          "two-pass capacity");
    out[0].fraction = -.2;
    check(mc_detect(inputs.data(),5,out.data(),2,&count) == MC_OVERFLOW && count.required == 3 &&
          out[0].fraction == -.2,"capacity failure wrote output");
    check(mc_detect(inputs.data(),5,out.data(),4,&count) == MC_OK && count.required == 3,"multi-body sorted output");
    check(out[0].body_a == 4 && out[1].body_a == 10 && out[2].body_b == 30,"contact ordering");
    close(out[0].fraction,.25,1e-12,"first simultaneous event");
    close(out[1].fraction,.25,1e-12,"second simultaneous event");
    close(out[2].fraction,.75,1e-12,"late event");
    std::reverse(inputs.begin(),inputs.end());
    check(mc_detect(inputs.data(),5,reverse.data(),4,&count) == MC_OK && count.required == 3,"reverse input");
    for (size_t i = 0; i < count.required; ++i) {
        const auto& x = out[i];
        const auto& y = reverse[i];
        check(std::tie(x.body_a,x.body_b,x.face_a,x.face_b,x.fraction,x.feature,x.flags) ==
              std::tie(y.body_a,y.body_b,y.face_a,y.face_b,y.fraction,y.feature,y.flags),"input permutation");
        for (size_t k = 0; k < 3; ++k) {
            check(x.weights_a[k] == y.weights_a[k] && x.weights_b[k] == y.weights_b[k],"permutation weights");
        }
        check(length(x.position-y.position) == 0 && length(x.normal-y.normal) == 0,"permutation witness");
    }
    inputs[1].body_id = inputs[0].body_id;
    check(mc_detect(inputs.data(),5,out.data(),4,&count) == MC_BAD_ARGUMENT && !count.required,"duplicate body");
    inputs[1].body_id = 99;
    const SbFace wrong{{0,1,3}};
    inputs[0].faces = &wrong;
    check(mc_detect(inputs.data(),5,out.data(),4,&count) == MC_BAD_ARGUMENT && !count.required,"bad topology");
    inputs[0].faces = &single_face;
    Triangle invalid = e.begin;
    invalid[0].x = std::numeric_limits<double>::quiet_NaN();
    inputs[0].begin_vertices = invalid.data();
    check(mc_detect(inputs.data(),5,out.data(),4,&count) == MC_BAD_ARGUMENT && !count.required,"nonfinite vertex");
    invalid[0].x = 1e10;
    check(mc_detect(inputs.data(),5,out.data(),4,&count) == MC_BAD_ARGUMENT && !count.required,"out-of-domain vertex");
    check(mc_detect(nullptr,0,nullptr,0,&count) == MC_OK && !count.required,"empty batch");
}

void persistent_support_check(std::ostream& evidence) {
    const Sweep flex{11,{{{0,-.3,-.3},{-.5,.3,-.3},{-.75,-.15,.3}}},
                        {{{0,-.3,-.3},{.5,.3,-.3},{.25,-.15,.3}}}};
    const auto pane = panel(12,0,0);
    const McBodySweep pair[]{flex.view(),pane.view()};
    McStats stats{};
    std::array<McContact,16> hits{};
    check(mc_detect_manifold(pair,2,hits.data(),16,&stats) == MC_OK && stats.required == 1 &&
          hits[0].fraction == 0 && (hits[0].flags & MC_INITIAL),"initial contact first band");
    check(mc_detect_events(pair,2,hits.data(),16,&stats) == MC_OK && stats.required >= 3,
          "support masked later arrival");
    bool middle = false, late = false;
    for (size_t i = 0; i < stats.required; ++i) {
        const auto& hit = hits[i];
        check_witness(hit,flex,pane);
        if (i) check(hits[i-1].fraction <= hit.fraction,"multiroot event order");
        if (std::abs(hit.fraction-.5) <= 1e-12 && hit.weights_a[1] == 1) middle = true;
        if (std::abs(hit.fraction-.75) <= 1e-12 && hit.weights_a[2] == 1) late = true;
    }
    check(middle && late,"later vertex arrivals were lost");
    evidence << "resting_support_then_two_vertices,0,0.5,0.75," << stats.required << '\n';
}

using Core = std::unique_ptr<SbCore,void(*)(SbCore*)>;

Core free_nodes(const Sweep& sweep, double fraction, double step, const std::array<double,3>& masses) {
    SbNode nodes[3]{};
    for (size_t i = 0; i < 3; ++i) {
        const SbVec3 dx = sweep.end[i]-sweep.begin[i];
        nodes[i] = {sweep.begin[i]+dx*fraction,dx*(1/step),masses[i]};
    }
    SbModel model{};
    model.nodes = nodes;
    model.node_count = 3;
    SbCore* raw = nullptr;
    check(sb_create(&model,&raw) == SB_OK,"create native response model");
    return Core(raw,sb_destroy);
}

struct BodyMetrics { SbVec3 momentum{}, angular{}, surface_velocity{}; double kinetic = 0; };

BodyMetrics read_native(const Core& core, const double weights[3]) {
    SbNode nodes[3]{};
    check(sb_copy_nodes(core.get(),nodes,3) == SB_OK,"read Native Core");
    BodyMetrics m;
    for (size_t i = 0; i < 3; ++i) {
        m.momentum += nodes[i].velocity*nodes[i].mass;
        m.angular += cross(nodes[i].position,nodes[i].velocity)*nodes[i].mass;
        m.surface_velocity += nodes[i].velocity*weights[i];
        m.kinetic += .5*nodes[i].mass*dot(nodes[i].velocity,nodes[i].velocity);
    }
    return m;
}

void impulse_check(std::ostream& evidence) {
    constexpr double step = 1.0/120, restitution = .4;
    const auto [a,b] = edge_scene();
    const auto hit = detect(a,b).contact;
    const std::array<double,3> ma{2,4,6}, mb{3,5,8};
    const auto ca = free_nodes(a,hit.fraction,step,ma), cb = free_nodes(b,hit.fraction,step,mb);
    const BodyMetrics a0 = read_native(ca,hit.weights_a), b0 = read_native(cb,hit.weights_b);
    const double incoming = dot(a0.surface_velocity-b0.surface_velocity,hit.normal);
    check(incoming < 0,"response receives closing contact");
    double inverse_mass = 0;
    for (size_t i = 0; i < 3; ++i) {
        inverse_mass += hit.weights_a[i]*hit.weights_a[i]/ma[i] +
                        hit.weights_b[i]*hit.weights_b[i]/mb[i];
    }
    const SbVec3 impulse = hit.normal*(-(1+restitution)*incoming/inverse_mass);
    for (uint32_t i = 0; i < 3; ++i) {
        check(sb_add_impulse(ca.get(),i,impulse*hit.weights_a[i]) == SB_OK,"native body A impulse");
        check(sb_add_impulse(cb.get(),i,impulse*-hit.weights_b[i]) == SB_OK,"native body B impulse");
    }
    const BodyMetrics a1 = read_native(ca,hit.weights_a), b1 = read_native(cb,hit.weights_b);
    const double outgoing = dot(a1.surface_velocity-b1.surface_velocity,hit.normal);
    const double linear_residual = length((a1.momentum+b1.momentum)-(a0.momentum+b0.momentum));
    const double angular_residual = length((a1.angular+b1.angular)-(a0.angular+b0.angular));
    const double loss = a0.kinetic+b0.kinetic-a1.kinetic-b1.kinetic;
    close(outgoing,-incoming*restitution,1e-10,"relative restitution");
    close(linear_residual,0,1e-9,"linear conservation");
    close(angular_residual,0,1e-9,"angular conservation");
    close(loss,.5*(1-restitution*restitution)*incoming*incoming/inverse_mass,1e-8,"energy loss");
    evidence << "softbody_free_node_response," << incoming << ',' << outgoing << ',' << linear_residual
             << ',' << angular_residual << ',' << loss << '\n';
}

struct Panel {
    uint64_t id;
    std::vector<SbVec3> from,to;
};

enum class Scene { Spaced, Parallel, Converging };

void scale(std::ostream& evidence, size_t body_count, Scene scene, const char* policy,
           decltype(&mc_detect) detect) {
    constexpr uint32_t nx = 5, ny = 6;
    std::vector<SbFace> faces;
    for (uint32_t i = 0; i < nx; ++i) {
        for (uint32_t j = 0; j < ny; ++j) {
            const uint32_t a = i*(ny+1)+j, b = a+ny+1;
            faces.push_back({{a,a+1,b}});
            faces.push_back({{a+1,b+1,b}});
        }
    }
    std::vector<Panel> panels(body_count);
    std::vector<McBodySweep> views;
    for (size_t i = 0; i < body_count; ++i) {
        Panel& p = panels[i];
        p.id = i+1;
        double start, move;
        switch (scene) {
        case Scene::Parallel: start = .02*i; move = 1; break;
        case Scene::Converging: start = .02*i; move = -2*start; break;
        default: start = 4.0*(i/2)+.6*(i%2); move = i%2 ? -.1 : .9; break;
        }
        for (uint32_t u = 0; u <= nx; ++u) {
            for (uint32_t v = 0; v <= ny; ++v) {
                p.from.push_back({start,.25*u+(i%2)*.09,.25*v+(i%2)*.08});
                p.to.push_back({start+move+(scene == Scene::Spaced ? .01*u : 0),p.from.back().y,p.from.back().z});
            }
        }
        views.push_back({p.id,p.from.data(),p.to.data(),faces.data(),
                         static_cast<uint32_t>(p.from.size()),static_cast<uint32_t>(faces.size())});
    }
    McStats query{};
    const uint32_t count = static_cast<uint32_t>(views.size());
    const int code = detect(views.data(),count,nullptr,0,&query);
    check(code == (scene == Scene::Parallel ? MC_OK : MC_OVERFLOW),"scale query");
    const auto potential = scene == Scene::Spaced ? body_count/2 : body_count*(body_count-1)/2;
    check(query.body_pairs == potential,"broad phase count");
    if (scene == Scene::Parallel) check(!query.bvh_pairs && !query.face_pairs,"parallel case was not pruned");
    std::vector<McContact> out(static_cast<size_t>(query.required));
    std::vector<double> elapsed;
    for (size_t i = 0; i < 42; ++i) {
        McStats stats{};
        const auto start = std::chrono::steady_clock::now();
        const int status = detect(views.data(),count,out.data(),static_cast<uint32_t>(out.size()),&stats);
        const auto end = std::chrono::steady_clock::now();
        check(status == MC_OK && stats.required == query.required && stats.face_pairs == query.face_pairs,"scale repeatability");
        if (i >= 2) elapsed.push_back(std::chrono::duration<double,std::milli>(end-start).count());
    }
    std::sort(elapsed.begin(),elapsed.end());
    const char* name = scene == Scene::Spaced ? "spaced_pairs" :
                       scene == Scene::Parallel ? "overlapping_sweeps" : "converging";
    evidence << name << ',' << policy << ',' << body_count << ',' << faces.size()
             << ',' << query.body_pairs << ',' << query.bvh_pairs << ',' << query.face_pairs << ',' << query.required
             << ',' << elapsed[elapsed.size()/2] << ',' << elapsed[elapsed.size()*95/100-1] << ',' << elapsed.back() << '\n';
}
}

int main(int argc, char** argv) {
    try {
        check(argc == 3,"usage MobileContactBench.exe cases.csv capacity.csv");
        check(mc_abi_version() == 1 && sb_abi_version() == 1,"ABI version");
        static_assert(sizeof(McBodySweep) == 40 && sizeof(McContact) == 136 && sizeof(McStats) == 32);
        std::ofstream tests(argv[1]), capacity(argv[2]);
        check(tests.good() && capacity.good(),"open benchmark evidence");
        tests << std::setprecision(16) << "case,fraction,feature,flags\n";
        feature_checks(tests);
        batch_checks();
        tests << "ordered_world_events,pass,0,0\n\n"
              << "case,queries,hits,misses,initial_hits,max_toi_error\n";
        sat_checks(tests);
        tests << "\ncase,first_fraction,second_fraction,third_fraction,witnesses\n";
        persistent_support_check(tests);
        tests << "\ncase,incoming_mps,outgoing_mps,linear_error_ns,angular_error_nms,energy_loss_j\n";
        impulse_check(tests);
        capacity << std::fixed << std::setprecision(6)
                 << "scene,policy,bodies,faces_per_body,body_pairs,bvh_pairs,face_pairs,contacts,p50_ms,p95_ms,max_ms\n";
        for (size_t bodies : {2u,8u,16u,32u,64u}) scale(capacity,bodies,Scene::Spaced,"single",mc_detect);
        for (size_t bodies : {2u,8u,16u,32u}) scale(capacity,bodies,Scene::Parallel,"single",mc_detect);
        for (size_t bodies : {2u,8u,16u}) scale(capacity,bodies,Scene::Converging,"single",mc_detect);
        for (size_t bodies : {2u,8u,16u}) scale(capacity,bodies,Scene::Converging,"manifold",mc_detect_manifold);
        for (size_t bodies : {8u,32u}) scale(capacity,bodies,Scene::Spaced,"events",mc_detect_events);
        scale(capacity,16,Scene::Converging,"events",mc_detect_events);
        tests.flush(); capacity.flush();
        check(tests.good() && capacity.good(),"write benchmark evidence");
        std::cout << "PASS mobile CCD feature, continuous SAT, ordering, response and capacity checks\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
