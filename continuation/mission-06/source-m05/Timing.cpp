#include "scan_batch.h"
#include "lab_counts.h"
#include <algorithm>

#include <array>
#include <bit>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <thread>

namespace {
using Clock = std::chrono::steady_clock;
constexpr auto Optical = GeometryLayer::optical, Collision = GeometryLayer::collision;
constexpr uint32_t windows = 32, warmups = 2, measured = 10;
constexpr uint64_t duration = 20000000;
constexpr LvPose identity{{0,0,0},{0,0,0,1}};
constexpr LvPulseOptics optics{{.01,100,0},.001,.01,.004,1,.001,0x153b8a,LV_PULSE_ALL,0};
constexpr ScanLimits limits{64,6000,32000,4096};

void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

#ifdef SHARE_REVISIONS
using Definition = GeometryMeshRevision;
const GeometryMesh& geometry(const Definition& definition) { return definition.mesh; }
#else
using Definition = GeometryMesh;
const GeometryMesh& geometry(const Definition& definition) { return definition; }
#endif
using Revision = std::shared_ptr<const Definition>;

Revision revision(GeometryMesh mesh) {
    return std::make_shared<const Definition>(std::move(mesh));
}

auto catalog(std::vector<Revision> revisions) {
#ifdef SHARE_REVISIONS
    return std::make_shared<const GeometryCatalog>(std::in_place, std::move(revisions));
#else
    std::vector<GeometryMesh> meshes;
    for (const auto& entry : revisions) meshes.push_back(*entry);
    return std::make_shared<const GeometryCatalog>(std::move(meshes));
#endif
}

GeometryMesh relief(uint32_t side, uint32_t surface, uint32_t version, GeometryLayer layer,
                    bool deforming = false) {
    GeometryMesh mesh{layer,deforming,{},{}};
    for (uint32_t row=0; row<=side; ++row)
        for (uint32_t col=0; col<=side; ++col) {
            double x=12.0*col/side-6, z=10.0*row/side-5;
            double y=.85*std::sin(.74*x+.013*version)+.7*std::cos(.9*z-.007*version)+.035*x*z;
            mesh.vertices.push_back({x,y,z});
        }
    for (uint32_t row=0; row<side; ++row)
        for (uint32_t col=0; col<side; ++col) {
            uint32_t a=row*(side+1)+col, b=a+1, c=a+side+1, d=c+1;
            if ((row+col+version)%2) {
                std::swap(a,b);
                std::swap(c,d);
            }
            const float m=surface==100 ? .5f : .65f, t=surface==100 ? .45f : 0;
            mesh.triangles.push_back({a,b,c,surface,m,t});
            mesh.triangles.push_back({b,d,c,surface,m,t});
        }
    return mesh;
}

void save_scan(std::ostream& out, const CommittedScan& scan) {
    uint64_t hash=14695981039346656037ull;
    uint64_t hits=0, flags=0, changed_hits=0;
    auto mix=[&](uint64_t w) { hash=(hash^w)*1099511628211ull; };
    auto real=[&](double v) { mix(std::bit_cast<uint64_t>(v)); };
    mix(scan.sequence); mix(scan.begin_ns); mix(scan.end_ns);
    mix(scan.slices.size()); mix(scan.shots.size());
    for (const auto& slice : scan.slices) {
        mix(slice.begin_ns); mix(slice.end_ns); mix(slice.first_shot); mix(slice.shot_count);
    }
    for (size_t i=0; i<scan.shots.size(); ++i) {
        const auto& shot=scan.shots[i];
        mix(shot.shot_id); mix(shot.time_ns); mix(shot.laser); mix(shot.ring);
        real(shot.local_direction.x); real(shot.local_direction.y); real(shot.local_direction.z);
        const auto& result=scan.results[i];
        mix(result.echo_count); mix(result.flags);
        hits+=result.echo_count;
        flags+=result.flags!=0;
        for (uint32_t j=0; j<result.echo_count; ++j) {
            const auto& e=result.echoes[j];
            changed_hits+=e.surface_id>=1000;
            mix(e.instance_id); mix(e.surface_id); real(e.distance_m); real(e.signal);
            real(e.normal.x); real(e.normal.y); real(e.normal.z);
        }
    }
    out << scan.shots.size() << ',' << hits << ',' << changed_hits << ',' << flags << ',' << std::hex
        << hash << std::dec;
}

enum class Pattern { fixed, local, full };

uint64_t expected_builds(Pattern pattern, uint32_t run) {
    if (pattern==Pattern::fixed) return run==0 ? 5 : 0;
#ifdef SHARE_REVISIONS
    if (pattern==Pattern::local) return 2*windows+(run==0 ? 3 : 0);
#endif
    return 5*windows;
}

void measure(std::ostream& out, uint32_t count, Pattern pattern, const char* label) {
    const auto front=revision(relief(96,100,0,Optical)), back=revision(relief(72,200,0,Optical));
    const auto proxy=revision(relief(18,300,0,Collision)), mobile=revision(relief(4,400,0,Optical,true));
    const auto fixed=catalog({front,back,proxy,mobile,revision(relief(12,1000,0,Optical))});
    std::vector<LvInstance> instances;
    for (uint32_t i=0; i<count; ++i) {
        const uint32_t mesh=i%2;
        const double x=11.0*(static_cast<int>(i/2%16)-8)+1.2*mesh;
        const double y=22.+7.*(i/32)+2.*mesh;
        const LvPose pose{{x,y,.15*(i%5)},{0,0,0,1}};
        instances.push_back({i+1,mesh,pose,pose});
    }
    for (uint32_t i=0; i<12; ++i) {
        double x=11.0*(static_cast<int>(i%6)-3), y=15.+6.*(i/6);
        LvPose pose{{x,y,0},{0,0,0,1}};
        LvPose moved{{x+.2,y+.04,0},{0,0,.016,.999871991806951}};
        instances.push_back({count+i+1,4,pose,moved});
    }
    LvPose near{{0,9,0},{0,0,0,1}};
    instances.push_back({count+13,3,near,near});
    instances.push_back({count+14,2,near,near});

    auto start=geometry(*mobile).vertices;
    auto end=start;
    for (auto& vertex : end) vertex.y+=.08+.02*vertex.x;
    const std::array motions{GeometryMotion{3,start,end}};
    ScanTimeline timeline;
    for (uint32_t run=0; run<warmups+measured; ++run) {
        const uint64_t begin=run*duration;
        const auto input_start=Clock::now();
        std::array<ScanWindow,windows> frames;
        for (uint32_t i=0; i<windows; ++i) {
            auto chosen=fixed;
            if (pattern!=Pattern::fixed) {
                uint32_t v=1+run*windows+i;
                auto changed=revision(relief(12+v%4,1000+v,v,Optical));
                chosen=pattern==Pattern::local ? catalog({front,back,proxy,mobile,changed})
                    : catalog({revision(relief(96,100,v,Optical)),revision(relief(72,200,v,Optical)),
                               revision(relief(18,300,v,Collision)),mobile,changed});
            }
            frames[i]={std::move(chosen),{begin+i*duration/windows,begin+(i+1)*duration/windows,
                                         instances,motions},identity,identity};
        }
        const auto input_end=Clock::now();
        auto* work_counts=lv_bvh_lab_counters();
        if (work_counts) std::fill_n(work_counts,work_field_count,0);
        ScanCounters counters;
        profile = {};
        const int status=timeline.submit({run+1,begin,begin+duration,frames},optics,limits,&counters);
        const auto end_scan=Clock::now();
        check(status==LV_OK && counters.completed_windows==windows &&
              counters.built_meshes==expected_builds(pattern,run),"revision benchmark status or mesh counts");
        const auto scan=timeline.latest();
        check(scan && scan->sequence==run+1 && counters.completed_shots==scan->shots.size(),"scan identity");
        out << label << ',' << count+14 << ',' << run << ',' << (run<warmups) << ',' << run%5 << ','
            << std::chrono::duration<double,std::milli>(input_end-input_start).count() << ','
            << std::chrono::duration<double,std::milli>(end_scan-input_end).count() << ','
            << counters.built_meshes << ',';
        save_scan(out,*scan);
        for (size_t i=0; i<work_field_count; ++i) out << ',' << (work_counts ? work_counts[i] : 0);
        out << ',' << profile.mesh_build << ',' << profile.geometry << ',' << profile.native << '\n';
    }
}

#ifdef SHARE_REVISIONS
GeometryMesh plate(double y, uint32_t surface, GeometryLayer layer = Optical) {
    return {layer,false,{{-2,y,-2},{2,y,-2},{0,y,2}},{{0,1,2,surface,.8f,0}}};
}

constexpr LvOptics gates{.01,100,0};
constexpr LvRay center{1,{0,0,0},{0,1,0}};

bool native_hit(const LvScene* scene, double distance, uint32_t id) {
    LvResult result{};
    return lv_trace(scene,&center,1,&gates,&result)==LV_OK && result.flags==0 && result.echo_count==1
           && result.echoes[0].distance_m==distance && result.echoes[0].instance_id==id;
}

void native_control(std::ostream& out) {
    const auto mesh=plate(2,10);
    const auto mutable_mesh=plate(3,20);
    std::unique_ptr<LvScene,decltype(&lv_destroy)> a(lv_create(),lv_destroy), b(lv_create(),lv_destroy);
    check(a && b,"native scenes");
    const auto add=[&](auto registration, LvScene* scene, const GeometryMesh& shape, uint32_t& id) {
        return registration(scene,shape.vertices.data(),3,shape.triangles.data(),1,&id);
    };
    uint32_t immutable=99, dynamic=99, attached=99, rejected=99;
    check(add(lv_add_static_mesh,a.get(),mesh,immutable)==LV_OK && immutable==0,"build static");
    check(add(lv_add_mesh,a.get(),mutable_mesh,dynamic)==LV_OK && dynamic==1 &&
          add(lv_add_mesh,b.get(),mutable_mesh,dynamic)==LV_OK && dynamic==0,"build legacy mutable");
    check(lv_attach_static_mesh(b.get(),a.get(),1,&rejected)==LV_BAD_ARGUMENT && rejected==99 &&
          lv_attach_static_mesh(b.get(),a.get(),2,&rejected)==LV_BAD_ARGUMENT && rejected==99,
          "mutable or unknown attach");
    check(lv_attach_static_mesh(b.get(),a.get(),immutable,&attached)==LV_OK && attached==1,"attach static");
    const LvInstance source{7,immutable,identity,identity};
    const LvPose shift{{0,4,0},{0,0,0,1}};
    const LvInstance destination{8,attached,shift,shift};
    check(lv_set_snapshot(a.get(),0,2,&source,1)==LV_OK &&
          lv_set_snapshot(b.get(),0,2,&destination,1)==LV_OK,"independent transforms");
    check(lv_update_mesh_vertices(b.get(),attached,mesh.vertices.data(),mutable_mesh.vertices.data(),
                                  3,0,2)==LV_BAD_ARGUMENT,"attached tree must reject mutation");
    const auto trace_source=[&a] {
        for (int i=0; i<1024; ++i) check(native_hit(a.get(),2,7),"stable concurrent source read");
    };
    {
        std::jthread reader(trace_source);
        check(native_hit(b.get(),6,8),"other scene");
        check(lv_set_snapshot(b.get(),0,2,&destination,1)==LV_OK,"independent snapshot mutation");
    }
    a.reset();
    check(native_hit(b.get(),6,8),"attachment keeps mesh alive");
    check(lv_update_mesh_vertices(b.get(),0,mesh.vertices.data(),mesh.vertices.data(),3,0,2)==LV_OK,
          "legacy mesh still accepts deformation");
    out << "static_and_legacy_lifetime,pass\n";
}

void staging_control(std::ostream& out) {
    const auto base=revision(plate(3,10)), proxy=revision(plate(5,20,Collision));
    const auto old_piece=revision(plate(2,30)), new_piece=revision(plate(1,30));
    const auto a=catalog({base,proxy,old_piece}), b=catalog({proxy,new_piece,base,base});
    auto moving_proxy=plate(7,40,Collision);
    moving_proxy.deforming=true;
    const auto end_proxy=plate(9,40,Collision).vertices;
    const auto start_proxy=moving_proxy.vertices;
    const auto c=catalog({base,revision(std::move(moving_proxy))});
    const LvPose far{{8,0,0},{0,0,0,1}}, bad{{0,0,0},{0,0,0,0}};
    const std::array ia{LvInstance{1,0,identity,identity},LvInstance{2,1,identity,identity},
                        LvInstance{3,2,identity,identity}};
    const std::array ib{LvInstance{1,2,identity,identity},LvInstance{2,0,identity,identity},
                        LvInstance{3,1,identity,identity},LvInstance{4,3,far,far}};
    std::array ic{LvInstance{1,0,identity,identity},LvInstance{5,1,identity,bad}};
    const std::array motions{GeometryMotion{1,start_proxy,end_proxy}};
    GeometryScratch scratch;
    GeometryView first, second, next;
    check(scratch.stage(a,{0,2,ia,{}},first)==LV_OK && first.stamp().mesh_builds==3,"first catalog");
    check(scratch.stage(b,{0,2,ib,{}},second)==LV_OK && second.stamp().mesh_builds==1,
          "remapping and reuse in both layers");
    const auto trace=[](const GeometryView& view, GeometryLayer layer, double distance,
                        uint32_t id, uint32_t material) {
        LvResult hit{};
        check(view.trace(layer,{&center,1},gates,{&hit,1})==LV_OK && hit.flags==0 && hit.echo_count==1 &&
              hit.echoes[0].distance_m==distance && hit.echoes[0].instance_id==id &&
              hit.echoes[0].surface_id==material,"layer range or provenance");
    };
    trace(first,Optical,2,3,30);
    trace(second,Optical,1,3,30);
    trace(second,Collision,5,2,20);
    check(scratch.stage(c,{0,2,ic,motions},next)==GE_BUSY && !next,"pinned older view");
    first={};
    check(scratch.stage(c,{0,2,ic,motions},next)==LV_BAD_ARGUMENT && !next,"failed late stage");
    trace(second,Collision,5,2,20);
    check(scratch.stage(a,{0,2,ia,{}},first)==LV_OK && first.stamp().mesh_builds==0,
          "failed stage evicted the older catalog");
    first={};
    second={};
    ic[1].end=identity;
    check(scratch.stage(c,{0,2,ic,motions},next)==LV_OK && next.stamp().mesh_builds==1 &&
          next.stamp().vertex_updates==1,"retry uses valid cache and builds revised deformable mesh");
    trace(next,Collision,8,5,40);
    out << "layers_remap_views_failure_retry,pass\n";
}
#endif
}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    try {
        std::ofstream out(argv[1]);
        out.exceptions(std::ios::badbit | std::ios::failbit);
        out << "case,instances,run,warmup,phase,input_ms,submit_ms,builds,shots,echoes,revision_echoes,flagged,signature,trace_rays,instance_nodes,instance_bounds,mesh_entries,mesh_nodes,planar_pretests,triangle_tests,triangle_hits,mesh_build_ns,geometry_ns,trace_ns\n"
            << std::setprecision(10);
        native_control(std::clog);
        staging_control(std::clog);
        measure(out, 512, Pattern::fixed, "fixed-512");
        measure(out, 512, Pattern::local, "local-512");
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
