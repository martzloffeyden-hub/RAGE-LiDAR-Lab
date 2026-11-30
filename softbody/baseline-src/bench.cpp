#include "math3.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <vector>

namespace {
using Clock = std::chrono::steady_clock;
using Core = std::unique_ptr<SbCore, decltype(&sb_destroy)>;

void check(bool predicate, const char* reason) {
    if (!predicate) throw std::runtime_error(reason);
}

void ok(int status) { check(status == SB_OK, "soft body C ABI call failed"); }

template<class T> uint32_t count(const std::vector<T>& v) { return static_cast<uint32_t>(v.size()); }

struct Mesh {
    std::vector<SbBinding> bindings;
    std::vector<SbFace> faces;
    SbSurface view() const { return {bindings.data(), count(bindings), faces.data(), count(faces)}; }
};

struct Fixture {
    std::vector<SbNode> nodes;
    std::vector<SbBeam> beams;
    std::vector<SbTet> tets;
    Mesh visual, collision;
    std::vector<SbWorldTriangle> world;
    SbModel view() const {
        return {nodes.data(), count(nodes), beams.data(), count(beams), tets.data(), count(tets),
                visual.view(), collision.view(), world.data(), count(world)};
    }
    Core create() const {
        const auto input = view();
        SbCore* result = nullptr;
        ok(sb_create(&input, &result));
        return Core(result, sb_destroy);
    }
};

SbBinding at_node(uint32_t n) { return {{n, 0, 0, 0}, {1, 0, 0, 0}}; }

void boundary(Fixture& fixture) {
    struct BoundaryFace { SbFace face; uint32_t count; };
    std::map<std::array<uint32_t,3>, BoundaryFace> faces;
    for (auto tet : fixture.tets) {
        for (uint32_t excluded=0; excluded<4; ++excluded) {
            SbFace face{};
            uint32_t i=0;
            for (uint32_t j=0; j<4; ++j) if (j!=excluded) face.v[i++]=tet.v[j];
            std::array<uint32_t,3> key{face.v[0],face.v[1],face.v[2]};
            std::sort(key.begin(),key.end());
            const auto a=fixture.nodes[face.v[0]].position, b=fixture.nodes[face.v[1]].position;
            const auto c=fixture.nodes[face.v[2]].position, opposite=fixture.nodes[tet.v[excluded]].position;
            if (dot(cross(b-a,c-a),opposite-a)>0) std::swap(face.v[1],face.v[2]);
            auto [it, inserted] = faces.emplace(key,BoundaryFace{face,0});
            (void)inserted;
            check(++it->second.count <= 2, "non-manifold fixture");
        }
    }
    for (uint32_t n=0; n<count(fixture.nodes); ++n) fixture.collision.bindings.push_back(at_node(n));
    for (const auto& pair : faces) {
        if (pair.second.count == 1) fixture.collision.faces.push_back(pair.second.face);
    }
}

Mesh skin(const Mesh& boundary_mesh) {
    Mesh mesh;
    constexpr uint32_t divisions=4;
    for (const auto& face : boundary_mesh.faces) {
        uint32_t corner[divisions+1][divisions+1]{};
        for (uint32_t i=0; i<=divisions; ++i) for (uint32_t j=0; j<=divisions-i; ++j) {
            const double v=double(i)/divisions, w=double(j)/divisions;
            corner[i][j]=count(mesh.bindings);
            mesh.bindings.push_back({{face.v[0],face.v[1],face.v[2],0},{1-v-w,v,w,0}});
        }
        for (uint32_t i=0; i<divisions; ++i) for (uint32_t j=0; j<divisions-i; ++j) {
            mesh.faces.push_back({{corner[i][j],corner[i+1][j],corner[i][j+1]}});
            if (i+j+1<divisions) mesh.faces.push_back({{corner[i+1][j],corner[i+1][j+1],corner[i][j+1]}});
        }
    }
    return mesh;
}

void wall(Fixture& fixture, double x, double span=5) {
    fixture.world={{{{x,-span,-span},{x,-span,span},{x,span,span}}},
                   {{{x,-span,-span},{x,span,span},{x,span,-span}}}};
}

void floor(Fixture& fixture) {
    fixture.world={{{{-20,-20,0},{20,-20,0},{20,20,0}}},
                   {{{-20,-20,0},{20,20,0},{-20,20,0}}}};
}

Fixture chassis(double speed) {
    Fixture f;
    for (int x=0;x<4;++x) for (int y=0;y<2;++y) for (int z=0;z<2;++z) {
        f.nodes.push_back({{x*0.5,-0.7+1.4*y,-0.25+0.5*z},{speed,0,0},x==3?15.0:40.0});
    }
    for (uint32_t x=0;x<3;++x) {
        uint32_t step[]{1,2,4};
        do { f.tets.push_back({{x*4,x*4+step[0],x*4+step[0]+step[1],x*4+7}}); }
        while (std::next_permutation(step,step+3));
    }
    std::set<std::pair<uint32_t,uint32_t>> edges;
    for (auto tet : f.tets) for (uint32_t i=0;i<4;++i) for (uint32_t j=i+1;j<4;++j) {
        edges.emplace(std::min(tet.v[i],tet.v[j]),std::max(tet.v[i],tet.v[j]));
    }
    for (auto edge : edges) {
        const bool crush=edge.first/4==2 && edge.second/4==3;
        f.beams.push_back({edge.first,edge.second,crush?260000.0:1500000.0,crush?450.0:700.0,
                          crush?12000.0:0,0,0.30});
    }
    boundary(f);
    f.visual=skin(f.collision);
    wall(f,1.65);
    return f;
}

SbVec3 station(const std::vector<SbNode>& nodes, uint32_t start) {
    SbVec3 sum{};
    for (uint32_t i=start;i<start+4;++i) sum+=nodes[i].position;
    return sum*0.25;
}

struct Pose {
    SbVec3 origin, front, right, up;
    SbVec3 direction(SbVec3 p) const { return front*p.x+right*p.y+up*p.z; }
    SbVec3 map(SbVec3 p) const { return origin+direction(p); }
};

Pose pose(const std::vector<SbNode>& nodes) {
    const auto a=nodes[0].position,b=nodes[1].position,c=nodes[2].position,d=nodes[3].position;
    const auto right=unit(c+d-a-b), front=unit(cross(right,b+d-a-c));
    return {station(nodes,0), front, right, cross(front,right)};
}

struct RayMetrics { uint32_t matched=0, visual_matched=0; double median=0, maximum=0, visual_error=0; };

RayMetrics profile(const SbCore* core, Pose reference) {
    RayMetrics m;
    std::vector<double> gaps;
    for (uint32_t y=0;y<9;++y) for (uint32_t z=0;z<5;++z) {
        const SbVec3 p{2.5,-0.52+0.13*y,-0.16+0.08*z}, d{-1,0,0};
        SbRayHit raw{}, proxy{}, visible{};
        const int code=sb_raycast(core,SB_COLLISION,reference.map(p),reference.direction(d),4,&raw);
        const int rest=sb_raycast(core,SB_REST_COLLISION,p,d,4,&proxy);
        const int rendered=sb_raycast(core,SB_VISUAL,reference.map(p),reference.direction(d),4,&visible);
        check(code>=0 && rest>=0 && rendered>=0,"profile ray invocation");
        if (code==SB_OK && rest==SB_OK) gaps.push_back(std::abs(raw.distance_m-proxy.distance_m));
        if (code==SB_OK && rendered==SB_OK) {
            ++m.visual_matched;
            m.visual_error=std::max(m.visual_error,std::abs(raw.distance_m-visible.distance_m));
        }
    }
    m.matched=count(gaps);
    if (!gaps.empty()) {
        std::sort(gaps.begin(),gaps.end());
        m.median=(gaps[(gaps.size()-1)/2]+gaps[gaps.size()/2])*0.5;
        m.maximum=gaps.back();
    }
    return m;
}

struct Snapshot {
    std::vector<SbNode> nodes;
    std::vector<SbVec3> visual, collision;
    double time=0;
    Pose reference{};
};

Snapshot snapshot(const SbCore* core,const Fixture& fixture,double time) {
    Snapshot s;
    s.time=time;
    s.nodes.resize(fixture.nodes.size());
    s.visual.resize(fixture.visual.bindings.size());
    s.collision.resize(fixture.collision.bindings.size());
    ok(sb_copy_nodes(core,s.nodes.data(),count(s.nodes)));
    ok(sb_copy_vertices(core,SB_VISUAL,s.visual.data(),count(s.visual)));
    ok(sb_copy_vertices(core,SB_COLLISION,s.collision.data(),count(s.collision)));
    s.reference=pose(s.nodes);
    return s;
}

void json_vec(std::ostream& out,SbVec3 a) { out<<'['<<a.x<<','<<a.y<<','<<a.z<<']'; }

void obj(const std::filesystem::path& path,const Fixture& fixture,const Snapshot& sample) {
    std::ofstream out(path);
    check(bool(out),"cannot write OBJ");
    out<<std::setprecision(17)<<"# meters, world-space, x forward at rest, z up\n";
    uint32_t offset=1;
    const Mesh* meshes[]{&fixture.visual,&fixture.collision};
    const std::vector<SbVec3>* vertices[]{&sample.visual,&sample.collision};
    const char* labels[]{"visible","collision"};
    for (uint32_t m=0;m<2;++m) {
        out<<"o "<<labels[m]<<'\n';
        for (auto p:*vertices[m]) out<<"v "<<p.x<<' '<<p.y<<' '<<p.z<<'\n';
        for (auto f:meshes[m]->faces) out<<"f "<<f.v[0]+offset<<' '<<f.v[1]+offset<<' '<<f.v[2]+offset<<'\n';
        offset+=count(*vertices[m]);
    }
    out.close(); check(bool(out),"OBJ write failed");
}

void json_mesh(std::ostream& out,const Mesh& mesh) {
    out<<"{\"bindings\":[";
    for (uint32_t n=0;n<count(mesh.bindings);++n) {
        if (n) out<<',';
        const auto& b=mesh.bindings[n];
        out<<"{\"node\":["<<b.node[0]<<','<<b.node[1]<<','<<b.node[2]<<','<<b.node[3]<<"],\"weight\":["
           <<b.weight[0]<<','<<b.weight[1]<<','<<b.weight[2]<<','<<b.weight[3]<<"]}";
    }
    out<<"],\"faces\":[";
    for (uint32_t n=0;n<count(mesh.faces);++n) {
        if (n) out<<',';
        const auto& f=mesh.faces[n]; out<<'['<<f.v[0]<<','<<f.v[1]<<','<<f.v[2]<<']';
    }
    out<<"]}";
}

void json_snapshot(std::ostream& out,const Snapshot& sample) {
    out<<"{\"time_s\":"<<sample.time<<",\"origin\":";json_vec(out,sample.reference.origin);
    out<<",\"front\":";json_vec(out,sample.reference.front);
    out<<",\"right\":";json_vec(out,sample.reference.right);
    out<<",\"up\":";json_vec(out,sample.reference.up);
    out<<",\"nodes\":[";
    for (uint32_t i=0;i<count(sample.nodes);++i) {
        if (i) out<<',';
        json_vec(out,sample.nodes[i].position);
    }
    out<<"]}";
}

struct Impact {
    double speed, hz, volume;
    double minimum=1, max_crush=0, final_crush=0, first_s=0, max_depth=0, peak_energy=0, px_error=0;
    double wall_seconds=0, p95_step_us=0, max_step_us=0;
    uint32_t changed=0, contacts=0;
    SbVec3 impulse{};
    RayMetrics rays{};
    Snapshot at_peak;
};

Impact run_impact(double speed,int hz,double min_volume,const std::filesystem::path& output_dir,bool capture) {
    const auto f=chassis(speed);
    const auto core=f.create();
    const double h=1.0/hz, initial_energy=0.5*540*speed*speed;
    const SbStepConfig step{h,{0,0,0},0,min_volume,8};
    Impact m{};
    m.speed=speed; m.hz=hz; m.volume=min_volume; m.peak_energy=initial_energy;
    std::vector<SbNode> nodes(f.nodes.size());
    std::vector<double> elapsed;
    for (int k=0;k<hz;++k) {
        SbStepStats stats{};
        const auto start=Clock::now();
        ok(sb_step(core.get(),&step,&stats));
        elapsed.push_back(std::chrono::duration<double,std::micro>(Clock::now()-start).count());
        ok(sb_copy_nodes(core.get(),nodes.data(),count(nodes)));
        m.minimum=std::min(m.minimum,stats.min_signed_tet_ratio);
        m.max_depth=std::max(m.max_depth,stats.max_contact_depth_m);
        for (const auto& node : nodes) m.max_depth=std::max(m.max_depth,node.position.x-1.65);
        m.peak_energy=std::max(m.peak_energy,stats.kinetic_j+stats.elastic_j);
        m.impulse+=stats.world_impulse;
        m.px_error=std::max(m.px_error,length(stats.momentum-SbVec3{540*speed,0,0}-m.impulse));
        if (stats.contacts && !m.first_s) m.first_s=(k+1)*h;
        m.contacts+=stats.contacts;
        m.changed=stats.changed_rest;
        m.final_crush=1.5-length(station(nodes,12)-station(nodes,0));
        if (m.final_crush>m.max_crush) {
            m.max_crush=m.final_crush;
            m.rays=profile(core.get(),pose(nodes));
            if (capture) m.at_peak=snapshot(core.get(),f,(k+1)*h);
        }
    }
    std::sort(elapsed.begin(),elapsed.end());
    for (double sample:elapsed) m.wall_seconds+=sample/1e6;
    m.p95_step_us=elapsed[static_cast<size_t>(std::ceil(0.95*elapsed.size()))-1];
    m.max_step_us=elapsed.back();
    check(m.contacts>0 && m.first_s>0 && m.px_error<1e-5 && m.max_depth<1e-6,"wall balance/penetration");
    check(std::abs(m.first_s-(1.65-1.5)/speed)<=h+1e-9,"wall contact time");
    check(m.peak_energy<=initial_energy*(1+1e-7),"passive impact energy growth");
    check(m.rays.visual_error<1e-8,"skin and collision disagree on shared topology in fixture");
    if (capture) {
        const auto rest_core=f.create();
        const auto rest=snapshot(rest_core.get(),f,0);
        obj(output_dir/"chassis-repos.obj",f,rest);
        obj(output_dir/"chassis-contact.obj",f,m.at_peak);
        std::ofstream mapping(output_dir/"chassis-correspondance.json");
        check(bool(mapping),"cannot write mapping");
        mapping<<std::setprecision(17)<<"{\"unit\":\"m\",\"indices\":0,\n\"rest\":";
        json_snapshot(mapping,rest);mapping<<",\n\"contact\":";json_snapshot(mapping,m.at_peak);
        mapping<<",\n\"visible\":";json_mesh(mapping,f.visual);
        mapping<<",\n\"collision\":";json_mesh(mapping,f.collision);mapping<<"\n}\n";
        mapping.close();check(bool(mapping),"mapping write failed");
    }
    return m;
}

void impact_json(std::ostream& out,const Impact& m) {
    out<<"{\"speed_m_s\":"<<m.speed<<",\"hz\":"<<m.hz<<",\"volume_target\":"<<m.volume
       <<",\"first_contact_s\":"<<m.first_s<<",\"max_shortening_m\":"<<m.max_crush
       <<",\"final_shortening_m\":"<<m.final_crush<<",\"min_signed_tet_ratio\":"<<m.minimum
       <<",\"max_collision_penetration_m\":"<<m.max_depth<<",\"contacts\":"<<m.contacts
       <<",\"changed_rest_links\":"<<m.changed<<",\"peak_energy_j\":"<<m.peak_energy
       <<",\"max_momentum_error_n_s\":"<<m.px_error<<",\"impulse_n_s\":";json_vec(out,m.impulse);
    out<<",\"paired_rays\":"<<m.rays.matched<<",\"visual_paired_rays\":"<<m.rays.visual_matched
       <<",\"dynamic_vs_visible_max_m\":"<<m.rays.visual_error<<",\"proxy_median_gap_m\":";
    if (m.rays.matched) out<<m.rays.median; else out<<"null";
    out<<",\"proxy_max_gap_m\":";
    if (m.rays.matched) out<<m.rays.maximum; else out<<"null";
    out<<",\"solver_wall_s_for_1s\":"<<m.wall_seconds<<",\"p95_step_us\":"<<m.p95_step_us
       <<",\"max_step_us\":"<<m.max_step_us<<'}';
}

void abi_controls() {
    check(sb_abi_version()==1,"ABI version mismatch");
    Fixture f;
    f.nodes={{{0,0,0},{0,0,0},2}};
    const auto core=f.create();
    f.nodes[0].position.x=20;
    SbNode current{};
    ok(sb_copy_nodes(core.get(),&current,1));
    check(current.position.x==0,"model input is not owned by the DLL");
    const SbStepConfig bad{-1,{0,0,0},0,0,4};
    check(sb_step(core.get(),&bad,nullptr)==SB_BAD_ARGUMENT,"negative step accepted");
    check(sb_copy_nodes(core.get(),&current,0)==SB_BAD_ARGUMENT,"wrong output length accepted");
    check(sb_add_impulse(core.get(),0,{std::numeric_limits<double>::infinity(),0,0})==SB_BAD_ARGUMENT,"infinite impulse accepted");
    ok(sb_copy_nodes(core.get(),&current,1));
    check(length(current.position)==0 && length(current.velocity)==0,"invalid operation changed state");
    f.collision.bindings={{{0,0,0,0},{0.5,0,0,0}}};
    const auto input=f.view();
    SbCore* result=nullptr;
    check(sb_create(&input,&result)==SB_BAD_ARGUMENT && !result,"nonunit binding accepted");
}

void oscillator(std::ostream& out) {
    out<<'[';
    for (int hz : {120,240,480}) {
        Fixture f;
        f.nodes={{{0,0,0},{0,0,0},0},{{1,0,0},{1,0,0},4}};
        f.beams={{0,1,10000,0,0,0,0}};
        const auto core=f.create();
        const double h=1.0/hz;
        const SbStepConfig step{h,{0,0,0},0,0,1};
        SbStepStats stats{};
        for (int k=0;k<hz/10;++k) ok(sb_step(core.get(),&step,&stats));
        const double fraction=(stats.kinetic_j+stats.elastic_j)/2;
        const double theoretical=std::pow(1+2500*h*h,-hz/10);
        check(std::abs(fraction-theoretical)<1e-9,"single spring discrete energy");
        if (hz!=120) out<<',';
        out<<"{\"hz\":"<<hz<<",\"remaining_energy_fraction\":"<<fraction
           <<",\"implicit_reference_fraction\":"<<theoretical<<'}';
    }
    out<<']';
}

void suspension(std::ostream& out) {
    out<<'[';
    for (int hz : {240,480}) {
        Fixture f;
        f.nodes={{{0,0,0},{0,0,0},30},{{0,0,0.5},{0,0,0},250}};
        f.beams={{0,1,25000,1100,0,0,0}};
        f.collision.bindings={at_node(0)};
        floor(f);
        const auto core=f.create();
        const double h=1.0/hz;
        const SbStepConfig step{h,{0,0,-9.81},0,0,8};
        SbStepStats stats{};
        for (int k=0;k<hz*6;++k) ok(sb_step(core.get(),&step,&stats));
        SbNode settled[2]{};
        ok(sb_copy_nodes(core.get(),settled,2));
        const double sag=0.5-(settled[1].position.z-settled[0].position.z);
        const double theoretical=250*9.81/25000;
        const double support=stats.world_impulse.z/h;
        std::cout<<hz<<" Hz suspension sag "<<sag<<" m, force "<<support<<" N\n";
        check(std::abs(sag-theoretical)<5e-5,"suspension sag");
        check(std::abs(support-280*9.81)<0.1,"ground reaction");
        ok(sb_add_impulse(core.get(),1,{0,0,-250}));
        double peak_sag=sag;
        for (int k=0;k<hz*6;++k) {
            ok(sb_step(core.get(),&step,&stats));
            ok(sb_copy_nodes(core.get(),settled,2));
            peak_sag=std::max(peak_sag,0.5-(settled[1].position.z-settled[0].position.z));
        }
        check(peak_sag>sag+0.02 && std::abs(settled[1].position.z-(0.5-theoretical))<0.001,"pulse and resettling");
        if (hz!=240) out<<',';
        out<<"{\"hz\":"<<hz<<",\"equilibrium_sag_m\":"<<sag<<",\"reference_sag_m\":"<<theoretical
           <<",\"support_force_n\":"<<support<<",\"peak_sag_after_pulse_m\":"<<peak_sag<<'}';
    }
    out<<']';
}

void friction(std::ostream& out) {
    Fixture f;
    f.nodes={{{0,0,0},{4,0,0},100}};
    f.collision.bindings={at_node(0)};
    floor(f);
    const auto core=f.create();
    const SbStepConfig step{1.0/240,{0,0,-9.81},0.5,0,4};
    SbStepStats stats{};
    SbVec3 contact{};
    for (int k=0;k<120;++k) {
        ok(sb_step(core.get(),&step,&stats));
        contact+=stats.world_impulse;
    }
    SbNode node{};
    ok(sb_copy_nodes(core.get(),&node,1));
    const double reference=4-0.5*9.81*0.5;
    check(std::abs(node.velocity.x-reference)<1e-7 && std::abs(node.position.z)<1e-10,"Coulomb sled");
    check(length(stats.momentum-SbVec3{400,0,-100*9.81*0.5}-contact)<1e-7,"sled impulse balance");
    out<<"{\"velocity_m_s\":"<<node.velocity.x<<",\"reference_m_s\":"<<reference<<",\"impulse_n_s\":";
    json_vec(out,contact);out<<'}';
}

void finite_plate(std::ostream& out) {
    Fixture f;
    f.nodes={{{0.5,-0.5,-0.4},{20,0,0},5},{{0.5,0.5,-0.4},{20,0,0},5},
             {{0.5,0,0.8},{20,0,0},5},{{0.3,0,0},{20,0,0},5}};
    f.tets={{{0,1,2,3}}};
    for (uint32_t i=0;i<4;++i) for (uint32_t j=i+1;j<4;++j) f.beams.push_back({i,j,100000,0,0,0,0});
    boundary(f);
    wall(f,0.55,0.08);
    const auto sampled=f.create();
    auto off_center=f;
    for (auto& triangle : off_center.world) for (auto& vertex : triangle.v) vertex.y+=0.22;
    const auto between_samples=off_center.create();
    f.collision.faces.clear();
    const auto vertices_only=f.create();
    const SbStepConfig step{1.0/240,{0,0,0},0,0,8};
    SbStepStats vertices_stats{}, face_stats{}, between_stats{};
    ok(sb_step(vertices_only.get(),&step,&vertices_stats));
    ok(sb_step(sampled.get(),&step,&face_stats));
    ok(sb_step(between_samples.get(),&step,&between_stats));
    SbNode without[4]{}, with[4]{};
    ok(sb_copy_nodes(vertices_only.get(),without,4));
    ok(sb_copy_nodes(sampled.get(),with,4));
    const double before=(without[0].position.x+without[1].position.x+without[2].position.x)/3;
    const double after=(with[0].position.x+with[1].position.x+with[2].position.x)/3;
    check(vertices_stats.contacts==0 && before>0.58 && face_stats.contacts>0 && std::abs(after-0.55)<1e-8,
          "swept triangle centroid contact control");
    check(length(face_stats.momentum-SbVec3{400,0,0}-face_stats.world_impulse)<1e-7,"weighted contact impulse balance");
    check(between_stats.contacts==0,"unexpected off-center plate sample");
    out<<"{\"face_center_vertices_only_m\":"<<before<<",\"face_center_with_sampler_m\":"<<after
       <<",\"contacts_vertices_only\":"<<vertices_stats.contacts<<",\"contacts_centered\":"<<face_stats.contacts
       <<",\"contacts_between_samples\":"<<between_stats.contacts<<'}';
}

void detachable(std::ostream& out) {
    out<<'[';
    for (double speed : {1.0,16.0}) {
        Fixture f;
        f.nodes={{{0,-0.12,-0.1},{0,0,0},0},{{0,0.12,-0.1},{0,0,0},0},
                 {{0.4,-0.12,-0.1},{speed,0,0},2},{{0.4,0.12,-0.1},{speed,0,0},2},
                 {{0.4,0,0.12},{speed,0,0},2},{{0.62,0,0},{speed,0,0},2}};
        f.tets={{{2,3,4,5}}};
        f.beams={{0,2,10000,100,0,550,0},{1,3,10000,100,0,550,0}};
        for (uint32_t i=2;i<6;++i) for (uint32_t j=i+1;j<6;++j) f.beams.push_back({i,j,350000,100,0,0,0});
        boundary(f);
        wall(f,1.40);
        const auto core=f.create();
        const SbStepConfig step{1.0/240,{0,0,0},0,0.25,8};
        uint32_t breaks=0, first_break=0, next_contacts=0;
        double min_ratio=1;
        for (uint32_t k=0;k<60;++k) {
            SbStepStats stats{};
            ok(sb_step(core.get(),&step,&stats));
            breaks+=stats.new_breaks;
            if (breaks && !first_break) first_break=k+1;
            if (breaks==2) next_contacts+=stats.contacts;
            min_ratio=std::min(min_ratio,stats.min_signed_tet_ratio);
        }
        std::vector<SbBeamState> links(f.beams.size());
        ok(sb_copy_beams(core.get(),links.data(),count(links)));
        check(std::all_of(links.begin()+2,links.end(),[](SbBeamState link){return link.active==1;}),"part links broken");
        check(speed==1 ? breaks==0 : (breaks==2 && next_contacts>0 && min_ratio>0),"detachable part experiment");
        if (speed!=1) out<<',';
        out<<"{\"speed_m_s\":"<<speed<<",\"broken_mounts\":"<<breaks<<",\"first_break_substep\":"<<first_break
           <<",\"contacts_after_detach\":"<<next_contacts<<",\"min_signed_tet_ratio\":"<<min_ratio<<'}';
    }
    out<<']';
}

void capacity(std::ostream& out) {
    const auto f=chassis(5);
    const SbStepConfig step{1.0/240,{0,0,0},0,0.25,8};
    out<<'[';
    for (uint32_t instances : {1,4,16}) {
        std::vector<double> frame_ms;
        for (uint32_t run=0;run<5;++run) {
            std::vector<Core> cores;
            for (uint32_t k=0;k<instances;++k) cores.push_back(f.create());
            for (uint32_t frame=0;frame<30;++frame) {
                const auto before=Clock::now();
                for (const auto& core : cores) for (uint32_t tick=0;tick<4;++tick) ok(sb_step(core.get(),&step,nullptr));
                frame_ms.push_back(std::chrono::duration<double,std::milli>(Clock::now()-before).count());
            }
        }
        std::sort(frame_ms.begin(),frame_ms.end());
        if (instances!=1) out<<',';
        out<<"{\"instances\":"<<instances<<",\"samples\":"<<frame_ms.size()
           <<",\"p50_ms\":"<<frame_ms[frame_ms.size()/2]
           <<",\"p95_ms\":"<<frame_ms[static_cast<size_t>(std::ceil(0.95*frame_ms.size()))-1]
           <<",\"p99_ms\":"<<frame_ms[static_cast<size_t>(std::ceil(0.99*frame_ms.size()))-1]<<'}';
    }
    out<<']';
}

void ray_capacity(std::ostream& out) {
    const auto f=chassis(5);
    const auto core=f.create();
    const SbStepConfig step{1.0/240,{0,0,0},0,0,8};
    for (uint32_t k=0;k<19;++k) ok(sb_step(core.get(),&step,nullptr));
    const auto frame=snapshot(core.get(),f,19.0/240).reference;
    out<<'[';
    for (uint32_t surface : {SB_COLLISION,SB_VISUAL}) {
        std::vector<double> times;
        uint32_t hits=0;
        for (uint32_t run=0;run<5;++run) {
            const auto start=Clock::now();
            for (uint32_t k=0;k<100;++k) for (uint32_t y=0;y<9;++y) for (uint32_t z=0;z<5;++z) {
                SbRayHit hit{};
                const int result=sb_raycast(core.get(),surface,frame.map({2.5,-0.52+0.13*y,-0.16+0.08*z}),
                                            frame.direction({-1,0,0}),4,&hit);
                hits+=result==SB_OK;
            }
            times.push_back(std::chrono::duration<double,std::milli>(Clock::now()-start).count());
        }
        std::sort(times.begin(),times.end());
        check(hits==22500,"ray throughput fixture lost a hit");
        if (surface==SB_VISUAL) out<<',';
        out<<"{\"surface\":\""<<(surface==SB_COLLISION?"collision":"visual")<<"\",\"triangles\":"
           <<(surface==SB_COLLISION?count(f.collision.faces):count(f.visual.faces))
           <<",\"rays_per_run\":4500,\"runs\":5,\"hits\":"<<hits<<",\"median_ms\":"<<times[2]<<'}';
    }
    out<<']';
}
}

int main(int argc,char** argv) {
    try {
        const auto output=std::filesystem::path(argc>1 ? argv[1] : "resultats");
        std::filesystem::create_directories(output);
        std::ofstream json(output/"banc-natif.json");
        check(bool(json),"cannot create benchmark report");
        json<<std::setprecision(17)<<"{\n\"abi\":"<<sb_abi_version();
        abi_controls();
        json<<",\n\"oscillator\":"; oscillator(json);
        json<<",\n\"suspension\":"; suspension(json);
        json<<",\n\"friction\":"; friction(json);
        json<<",\n\"finite_plate\":"; finite_plate(json);
        json<<",\n\"detachable\":"; detachable(json);
        std::cout<<"PASS: ABI, oscillator, suspension, Coulomb friction, finite plate and detachable part\n";
        const auto gentle=run_impact(1,240,0,output,false);
        const auto medium=run_impact(5,240,0,output,true);
        const auto refined=run_impact(5,480,0,output,false);
        const auto fine=run_impact(5,960,0,output,false);
        const auto severe=run_impact(8,240,0,output,false);
        const auto guarded=run_impact(8,240,0.25,output,false);
        const auto guarded_refined=run_impact(8,480,0.25,output,false);
        json<<",\n\"impacts\":[";
        const Impact* impacts[]{&gentle,&medium,&refined,&fine,&severe,&guarded,&guarded_refined};
        for (uint32_t i=0;i<7;++i) {
            if (i) json<<',';
            json<<'\n'; impact_json(json,*impacts[i]);
            std::cout<<impacts[i]->speed<<" m/s "<<impacts[i]->hz<<" Hz, volume "<<impacts[i]->volume
                     <<", signed min "<<impacts[i]->minimum<<", ray pairs "<<impacts[i]->rays.matched<<'\n';
        }
        json<<']';
        check(gentle.changed==0 && medium.changed>0 && refined.changed>0 && fine.changed>0,
              "plastic impact not discriminated");
        check(medium.rays.matched==45 && medium.rays.median>0.02,"dynamic collider/proxy not discriminated");
        check(guarded.minimum>0 && guarded_refined.minimum>0 && guarded.minimum>severe.minimum,"minimum signed volume control");
        json<<",\n\"capacity\":"; capacity(json);
        json<<",\n\"ray_capacity\":"; ray_capacity(json);
        json<<",\n\"assertions_pass\":true\n}\n";
        json.close();check(bool(json),"benchmark report write failed");
        std::cout<<"PASS: seven wall impacts, dynamic raycasting and export, solver and ray capacity\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr<<"FAIL: "<<error.what()<<'\n';
        return 1;
    }
}
