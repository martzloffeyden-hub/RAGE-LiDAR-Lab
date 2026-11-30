#include "scan_batch.h"
#include "../../hybrid/world/mobile_world.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <latch>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>

namespace {
constexpr uint64_t ms = 1000000;
constexpr LvPose identity{{0,0,0},{0,0,0,1}};
constexpr ScanLimits generous{64,50000,30000,300000};

void check(bool condition, const char* error) {
    if (!condition) throw std::runtime_error(error);
}

constexpr LvPulseOptics optics(double angle = 0, double noise = 0) {
    return {{.01,100,0},angle,.01,0,1,noise,0x153b8a,LV_PULSE_FIRST,0};
}

GeometryMesh square(unsigned edge = 1) {
    GeometryMesh mesh;
    for (unsigned row=0; row<=edge; ++row) {
        for (unsigned col=0; col<=edge; ++col)
            mesh.vertices.push_back({32.0*col/edge-16,0,32.0*row/edge-16});
    }
    for (unsigned row=0; row<edge; ++row) {
        for (unsigned col=0; col<edge; ++col) {
            const uint32_t a = row*(edge+1)+col, b = a+1, c = a+edge+1, d = c+1;
            mesh.triangles.push_back({a,b,c,9,.65f,0});
            mesh.triangles.push_back({b,d,c,9,.65f,0});
        }
    }
    return mesh;
}

LvInstance instance(uint32_t id, uint32_t mesh, LvVec3 position) {
    auto pose = identity;
    pose.position = position;
    return {id,mesh,pose,pose};
}

void same_scan(const CommittedScan& a, const CommittedScan& b, double tolerance=0) {
    check(a.begin_ns==b.begin_ns && a.end_ns==b.end_ns && a.shots.size()==b.shots.size(),
          "different scan interval");
    for (size_t i=0; i<a.shots.size(); ++i) {
        check(a.shots[i].shot_id==b.shots[i].shot_id && a.shots[i].time_ns==b.shots[i].time_ns,
              "different firing identity");
        const auto& u = a.results[i];
        const auto& v = b.results[i];
        check(u.flags==v.flags && u.echo_count==v.echo_count,"different result status");
        for (uint32_t j=0; j<u.echo_count; ++j) {
            check(u.echoes[j].instance_id==v.echoes[j].instance_id &&
                  u.echoes[j].surface_id==v.echoes[j].surface_id &&
                  std::abs(u.echoes[j].distance_m-v.echoes[j].distance_m)<=tolerance &&
                  std::abs(u.echoes[j].signal-v.echoes[j].signal)<=tolerance,
                  "different return");
        }
    }
}

void schedule_control(const CommittedScan& scan) {
    uint64_t total=0;
    std::vector<LvShot> expected(scan.shots.size());
    check(lv_vlp16_schedule(scan.begin_ns,scan.end_ns,expected.data(),static_cast<uint32_t>(expected.size()),&total)==LV_OK &&
          total==scan.shots.size(),"unsegmented VLP-16 schedule");
    uint32_t offset=0;
    uint64_t begin=scan.begin_ns;
    for (const auto& slice:scan.slices) {
        check(slice.first_shot==offset && slice.begin_ns==begin,"noncontiguous published slices");
        for (uint32_t i=0; i<slice.shot_count; ++i) {
            const auto& shot = scan.shots[offset+i];
            check(shot.time_ns>=slice.begin_ns && shot.time_ns<slice.end_ns &&
                  shot.time_ns==expected[offset+i].time_ns && shot.shot_id==expected[offset+i].shot_id,
                  "lost, duplicated or misowned shot");
        }
        offset+=slice.shot_count;
        begin=slice.end_ns;
    }
    check(offset==total && begin==scan.end_ns,"missing trailing slice");
}

void transactions(std::ostream& evidence) {
    const auto catalog = std::make_shared<const GeometryCatalog>(std::vector{square()});
    const LvInstance near = instance(10,0,{0,4,0});
    LvInstance far = instance(20,0,{0,6,0});
    const auto a = std::span(&near,1), b = std::span(static_cast<const LvInstance*>(&far),1);
    std::array<ScanWindow,4> windows{{
        {catalog,{0,2304,a,{}},identity,identity},
        {catalog,{2304,2305,b,{}},identity,identity},
        {catalog,{2305,3000,a,{}},identity,identity},
        {catalog,{3000,80000,b,{}},identity,identity}
    }};
    ScanTimeline timeline;
    ScanCounters diagnostics;
    const auto laser = optics(.001,.001);
    check(timeline.submit({1,0,80001,windows},laser,generous)==SCAN_COVERAGE && !timeline.latest(),
          "a missing tail was admitted");
    auto gap = windows;
    gap[2].frame.begin_ns++;
    check(timeline.submit({1,0,80000,gap},laser,generous)==SCAN_COVERAGE,"gap");
    gap[2] = gap[1];
    check(timeline.submit({1,0,80000,gap},laser,generous)==SCAN_COVERAGE,"duplicate window");
    check(timeline.submit({2,0,80000,windows},laser,generous)==SCAN_COVERAGE,"skipped sequence");
    check(timeline.submit({1,0,80000,windows},laser,{4,1,30,0},&diagnostics)==SCAN_BUDGET &&
          diagnostics.planned_shots>1 && !timeline.latest(),"shot cap attempted execution");
    check(timeline.submit({1,0,80000,windows},laser,{3,200,30,0})==SCAN_BUDGET,"window cap");
    check(timeline.submit({1,0,80000,windows},laser,{4,200,3,0})==SCAN_BUDGET,"instance cap");
    check(timeline.submit({1,0,80000,windows},laser,generous,&diagnostics)==LV_OK,"first scan");
    const auto prior = timeline.latest();
    schedule_control(*prior);
    check(prior->slices[2].shot_count==0 && prior->slices[1].shot_count==1 &&
          prior->results[0].echo_count==1 && prior->results[0].echoes[0].instance_id==10 &&
          prior->results[1].echo_count==1 && prior->results[1].echoes[0].instance_id==20,
          "boundary shot did not use the next slice");
    check(timeline.submit({1,0,80000,windows},laser,generous)==SCAN_STALE && timeline.latest()==prior,
          "replayed committed batch");
    for (auto& window : windows) {
        window.frame.begin_ns+=80000;
        window.frame.end_ns+=80000;
    }
    check(timeline.submit({3,80000,160000,windows},laser,generous)==SCAN_COVERAGE,"sequence hole");
    check(timeline.submit({2,80001,160000,windows},laser,generous)==SCAN_COVERAGE,"cross-batch time hole");
    const LvInstance invalid = instance(100,1,{0,6,0});
    windows[3].frame.instances=std::span(&invalid,1);
    check(timeline.submit({2,80000,160000,windows},laser,generous,&diagnostics)==LV_BAD_ARGUMENT &&
          diagnostics.completed_windows==3 && diagnostics.completed_shots>0 && timeline.latest()==prior,
          "late failure exposed partial scan");
    evidence << "windows_before_injected_failure," << diagnostics.completed_windows << '\n'
             << "shots_before_injected_failure," << diagnostics.completed_shots << '\n';
    windows[3].frame.instances=b;
    const ScanRequest next{2,80000,160000,windows};
    check(timeline.submit(next,laser,generous,&diagnostics)==LV_OK &&
          timeline.latest()->sequence==2 && diagnostics.built_meshes==2,"exact retry");
    ScanTimeline fresh;
    check(fresh.submit({1,80000,160000,windows},laser,generous)==LV_OK,"independent retry oracle");
    same_scan(*timeline.latest(),*fresh.latest());
    check(prior->sequence==1 && prior->results[1].echoes[0].instance_id==20,"old result was reused");
    evidence << "exact_boundary_shot_id," << prior->shots[1].shot_id << '\n'
             << "exact_boundary_time_ns," << prior->shots[1].time_ns << '\n'
             << "late_failure_retry_built_meshes," << diagnostics.built_meshes << '\n';

    // Preserve identical samples and noise when a purely rigid interval is partitioned.
    auto linear_end=instance(30,0,{0,4,0});
    linear_end.end.position.y=6;
    const LvPose one = linear_end.start, two = linear_end.end;
    const LvPose mid{{0,5,0},{0,0,0,1}};
    const LvInstance left{30,0,one,mid}, right{30,0,mid,two};
    constexpr uint64_t edge = 20*ms;
    const std::array<ScanWindow,1> whole{{{catalog,{0,edge,std::span(&linear_end,1),{}},identity,identity}}};
    const std::array<ScanWindow,2> split{{
        {catalog,{0,edge/2,std::span(&left,1),{}},identity,identity},
        {catalog,{edge/2,edge,std::span(&right,1),{}},identity,identity}
    }};
    ScanTimeline unsplit,pieces;
    check(unsplit.submit({1,0,edge,whole},laser,generous)==LV_OK &&
          pieces.submit({1,0,edge,split},laser,generous)==LV_OK,"partition comparison");
    same_scan(*pieces.latest(),*unsplit.latest(),1e-10);
    evidence << "finite_beam_partition_shots," << pieces.latest()->shots.size() << '\n';

    const auto end=std::numeric_limits<uint64_t>::max();
    const std::array<ScanWindow,2> tail{{
        {catalog,{end-80000,end-2304,a,{}},identity,identity},
        {catalog,{end-2304,end,b,{}},identity,identity}
    }};
    ScanTimeline high;
    check(high.submit({1,end-80000,end,tail},optics(),generous)==LV_OK,"high scanner clock");
    schedule_control(*high.latest());

    const std::array<ScanWindow,1> dark{{{catalog,{2305,2306,a,{}},identity,identity}}};
    ScanTimeline empty;
    auto invalid_optics=optics();
    invalid_optics.reserved=1;
    check(empty.submit({1,2305,2306,dark},invalid_optics,generous)==LV_BAD_ARGUMENT && !empty.latest(),
          "invalid optics admitted in empty scan");
    check(empty.submit({1,2305,2306,dark},optics(),generous)==LV_OK && empty.latest()->shots.empty() &&
          empty.latest()->slices.size()==1,"empty interval lost its coverage stamp");
    schedule_control(*empty.latest());
}

void concurrent_publication(std::ostream& evidence) {
    ScanTimeline timeline;
    const auto catalog=std::make_shared<const GeometryCatalog>(std::vector{square()});
    constexpr uint64_t duration=80000;
    constexpr uint32_t scans=96, threads=4;
    std::atomic_bool failed{false};
    std::atomic_uint32_t reads{0};
    const auto writer=[&](uint32_t index) {
        const uint64_t from=index*duration, to=from+duration;
        const LvInstance wall=instance(index+1,0,{0,4,0});
        const std::array<ScanWindow,2> windows{{
            {catalog,{from,from+2304,std::span(&wall,1),{}},identity,identity},
            {catalog,{from+2304,to,std::span(&wall,1),{}},identity,identity}
        }};
        return timeline.submit({index+1,from,to,windows},optics(),generous);
    };
    check(writer(0)==LV_OK,"initial concurrent result");
    std::array<std::jthread,threads> workers;
    std::latch pinned(threads);
    for (auto& worker : workers) {
        worker=std::jthread([&](std::stop_token stop) {
            const auto old=timeline.latest();
            pinned.count_down();
            uint64_t last=0;
            while (!stop.stop_requested()) {
                const auto scan=timeline.latest();
                if (!scan || scan->sequence<last || scan->shots.size()!=scan->results.size() || scan->slices.size()!=2 ||
                    scan->begin_ns!=(scan->sequence-1)*duration || scan->end_ns!=scan->sequence*duration ||
                    old->sequence!=1 || scan->shots.empty()) { failed.store(true); return; }
                for (const auto& result : scan->results) {
                    if (result.echo_count!=1 || result.echoes[0].instance_id!=scan->sequence) {
                        failed.store(true); return;
                    }
                }
                last=scan->sequence;
                ++reads;
                std::this_thread::yield();
            }
        });
    }
    pinned.wait();
    while (reads<threads && !failed) std::this_thread::yield();
    for (uint32_t i=1; i<scans; ++i) check(writer(i)==LV_OK,"concurrent writer");
    for (auto& worker : workers) worker.request_stop();
    for (auto& worker : workers) worker.join();
    check(!failed && reads>=threads && timeline.latest()->sequence==scans,"read observed torn publication");
    evidence << "published_concurrent_batches," << scans << '\n' << "reader_threads," << threads << '\n';
}

void impact_scan(std::ostream& evidence) {
    constexpr uint32_t pairs=10, bodies=2*pairs;
    constexpr uint64_t duration=20*ms;
    const MwConfig cfg{{},0,0,.5,5e-6,1e-6,10000,8,48,96,32,8192,
                       {100000,100000,200000,100000,100000}};
    MwWorld* raw=nullptr;
    check(mw_create(&cfg,0,&raw)==MW_OK,"create mobile world");
    const std::unique_ptr<MwWorld,decltype(&mw_destroy)> world(raw,&mw_destroy);
    std::vector<GeometryMesh> initial;
    std::array<LvInstance,bodies> instances;
    for (uint32_t i=0; i<bodies; ++i) {
        const uint32_t group=i/2;
        const double center=4.0*group, y=i%2 ? 12.0*(4+group)*.001 : 0;
        const double vy=i%2 ? -4 : 8, mass=i%2 ? 2 : 1;
        const SbNode nodes[]={{{center-1,y,-1},{0,vy,0},mass},{{center+1,y,-1},{0,vy,0},mass},
                              {{center,y,1},{0,vy,0},mass}};
        SbBinding bindings[3]{};
        for (uint32_t j=0;j<3;++j) { bindings[j].node[0]=j; bindings[j].weight[0]=1; }
        const SbFace face{{0,1,2}};
        SbModel model{};
        model.nodes=nodes;
        model.node_count=3;
        model.collision=model.visual={bindings,3,&face,1};
        check(mw_add_body(world.get(),i,&model)==MW_OK,"add mobile plate");
        initial.push_back({GeometryLayer::optical,true,
                          {{center-1,y,-1},{center+1,y,-1},{center,y,1}},{{0,1,2,i,.8f,0}}});
        instances[i]=instance(i,i,{});
    }
    MwStats physics{};
    const int step=mw_step(world.get(),0,duration,&physics);
    if (step!=MW_OK) {
        std::cerr << "impact step " << step << " events " << physics.events << " pieces " << physics.pieces << '\n';
        throw std::runtime_error("staggered mobile world");
    }
    check(physics.events==pairs && physics.pieces==pairs+1,"distinct impact boundaries changed");
    const auto catalog=std::make_shared<const GeometryCatalog>(std::move(initial));
    using Plate=std::array<LvVec3,3>;
    std::vector<std::array<Plate,bodies>> positions(physics.pieces+1);
    std::vector<uint64_t> times(physics.pieces+1);
    for (uint32_t frame=0;frame<=physics.pieces;++frame) {
        check(mw_frame_time(world.get(),frame,&times[frame])==MW_OK,"event time");
        for (uint32_t id=0;id<bodies;++id) {
            SbVec3 points[3]{};
            check(mw_copy_frame(world.get(),frame,id,SB_VISUAL,points,3)==MW_OK,"event geometry");
            for (uint32_t j=0;j<3;++j)
                positions[frame][id][j]={points[j].x,points[j].y,points[j].z};
        }
    }
    const LvPose sensor{{0,-2,0},{0,0,0,1}};
    std::vector<std::array<GeometryMotion,bodies>> motions(physics.pieces);
    std::vector<ScanWindow> windows;
    for (uint32_t i=0;i<physics.pieces;++i) {
        for (uint32_t id=0;id<bodies;++id) motions[i][id]={id,positions[i][id],positions[i+1][id]};
        windows.push_back({catalog,{times[i],times[i+1],instances,motions[i]},sensor,sensor});
    }
    ScanTimeline timeline;
    check(timeline.submit({1,0,duration,windows},optics(),generous)==LV_OK,"scan moving world");
    const auto scan=timeline.latest();
    schedule_control(*scan);
    uint64_t returns=0;
    double maximum_error=0;
    for (size_t i=0;i<scan->shots.size();++i) {
        const auto& shot=scan->shots[i];
        const double t=shot.time_ns*1e-9;
        const auto direction=shot.local_direction;
        double range=101;
        if (direction.y>0) {
            for (uint32_t id=0;id<bodies;++id) {
                const uint32_t group=id/2;
                const double impact=(4+group)*.001;
                const double y=t<=impact ? (id%2 ? 12*impact-4*t : 8*t) :
                    8*impact + (id%2 ? 2 : -4)*(t-impact);
                const double r=(y+2)/direction.y;
                const double z=r*direction.z;
                if (z>=-1 && z<=1 && std::abs(r*direction.x-4*group)<=(1-z)*.5)
                    range=std::min(range,r);
            }
        }
        const auto& result=scan->results[i];
        check(result.flags==0 && result.echo_count==(range<=100 ? 1u : 0u),"analytical impact hit status");
        if (result.echo_count) {
            maximum_error=std::max(maximum_error,std::abs(result.echoes[0].distance_m-range));
            ++returns;
        }
    }
    check(returns>100 && maximum_error<1e-6,"analytical impact distances");
    evidence << "distinct_mobile_impacts," << physics.events << '\n' << "impact_scan_windows," << physics.pieces << '\n'
             << "impact_scan_shots," << scan->shots.size() << '\n' << "impact_scan_returns," << returns << '\n'
             << "impact_scan_max_distance_error_m," << maximum_error << '\n';
}

void capacity(std::ostream& out) {
    constexpr uint32_t samples=24, warmup=4, static_count=48, edge=96, dynamic_count=8;
    constexpr uint64_t duration=20*ms;
    std::vector<GeometryMesh> meshes{square(edge)};
    for (uint32_t id=0;id<dynamic_count;++id)
        meshes.push_back({GeometryLayer::optical,true,{{-2,0,-2},{2,0,-2},{0,0,2}},{{0,1,2,id+10,.6f,0}}});
    const auto catalog=std::make_shared<const GeometryCatalog>(std::move(meshes));
    std::vector<LvInstance> instances;
    for (uint32_t i=0;i<static_count;++i) instances.push_back(instance(i,0,{350.0*i,24,0}));
    for (uint32_t i=0;i<dynamic_count;++i) instances.push_back(instance(static_count+i,i+1,{4.0*i,8,0}));
    using Plate=std::array<LvVec3,3>;
    out << "pieces,samples,shots_per_mode,unique_triangles,total_instances,p95_warm_ms,p95_cold_ms,"
           "warm_mesh_builds,cold_mesh_builds\n";
    using Clock=std::chrono::steady_clock;
    for (uint32_t pieces : {4u,12u,32u}) {
        ScanTimeline reuse;
        std::vector<std::array<Plate,dynamic_count>> frames(pieces+1);
        std::vector<std::array<GeometryMotion,dynamic_count>> motions(pieces);
        std::vector<ScanWindow> windows(pieces);
        for (uint32_t i=0;i<=pieces;++i) {
            for (uint32_t j=0;j<dynamic_count;++j) {
                const double y=.1*i/pieces+.02*j;
                frames[i][j]={LvVec3{-2,y,-2},LvVec3{2,y,-2},LvVec3{0,y,2}};
            }
        }
        for (uint32_t i=0;i<pieces;++i)
            for (uint32_t j=0;j<dynamic_count;++j) motions[i][j]={j+1,frames[i][j],frames[i+1][j]};
        std::array<std::vector<double>,2> timings;
        uint64_t shots=0, hits=0;
        std::array<uint64_t,2> built{};
        for (uint32_t run=0;run<samples+warmup;++run) {
            const uint64_t a=run*duration;
            for (uint32_t i=0;i<pieces;++i)
                windows[i]={catalog,{a+duration*i/pieces,a+duration*(i+1)/pieces,instances,motions[i]},identity,identity};
            ScanTimeline cold;
            std::array<ScanCounters,2> stats;
            for (uint32_t j=0;j<2;++j) {
                const uint32_t mode=(j+run)%2;
                auto& timeline=mode==0 ? reuse : cold;
                const auto start=Clock::now();
                check(timeline.submit({mode==0 ? run+1 : 1,a,a+duration,windows},optics(.001,.001),
                      generous,&stats[mode])==LV_OK,"capacity scan");
                const auto elapsed=std::chrono::duration<double,std::milli>(Clock::now()-start).count();
                if (run>=warmup) {
                    timings[mode].push_back(elapsed);
                    built[mode]+=stats[mode].built_meshes;
                }
            }
            const auto stable=reuse.latest();
            same_scan(*stable,*cold.latest());
            if (run>=warmup) {
                shots+=stable->shots.size();
                for (const auto& result : stable->results) if (result.echo_count) ++hits;
            }
        }
        check(hits>0 && built[0]==0 && built[1]==2*(dynamic_count+1)*samples,"unexpected geometry reuse");
        for (auto& values : timings) std::sort(values.begin(),values.end());
        const size_t p95=static_cast<size_t>(std::ceil(.95*samples))-1;
        out << pieces << ',' << samples << ',' << shots << ',' << 2*edge*edge+dynamic_count << ','
            << instances.size() << ',' << timings[0][p95] << ',' << timings[1][p95] << ',' << built[0] << ','
            << built[1] << '\n';
    }
}
}

int main(int argc,char** argv) {
    if (argc!=3) return 2;
    try {
        std::ofstream evidence(argv[1]),timing(argv[2]);
        evidence.exceptions(std::ios::badbit|std::ios::failbit);
        timing.exceptions(std::ios::badbit|std::ios::failbit);
        evidence << "metric,value\n" << std::setprecision(16);
        timing << std::setprecision(8);
        transactions(evidence);
        concurrent_publication(evidence);
        impact_scan(evidence);
        capacity(timing);
        std::cout << "Atomic scan, half-open timing, mobile impacts and capacity passed\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
