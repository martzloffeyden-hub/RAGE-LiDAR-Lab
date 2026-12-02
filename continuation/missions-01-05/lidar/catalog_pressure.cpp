#include "scan_batch.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <tuple>

namespace {
constexpr uint32_t windows = 32, repetitions = 36;
constexpr uint64_t duration = 20000000;
constexpr LvPose sensor{{0,0,0},{0,0,0,1}};
constexpr LvPulseOptics optics{{.01,100,0},.001,.01,0,1,.001,0x153b8a,LV_PULSE_FIRST,0};
constexpr ScanLimits limits{64,6000,32000,0};

void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

GeometryMesh wall(uint32_t side, uint32_t surface) {
    GeometryMesh mesh;
    for (uint32_t row=0; row<=side; ++row)
        for (uint32_t col=0; col<=side; ++col)
            mesh.vertices.push_back({10.0*col/side-5,0,10.0*row/side-5});
    for (uint32_t row=0; row<side; ++row) {
        for (uint32_t col=0; col<side; ++col) {
            const uint32_t a=row*(side+1)+col, b=a+1, c=a+side+1;
            mesh.triangles.push_back({a,b,c,surface,.6f,0});
            mesh.triangles.push_back({b,c+1,c,surface,.6f,0});
        }
    }
    return mesh;
}

auto fields(const LvEcho& e) {
    return std::tie(e.instance_id,e.surface_id,e.distance_m,e.signal,e.normal.x,e.normal.y,e.normal.z);
}

uint32_t compare(const CommittedScan& a, const CommittedScan& b) {
    check(a.shots.size()==b.shots.size() && a.slices.size()==b.slices.size(),"scan sizes");
    for (size_t i=0;i<a.slices.size();++i) {
        const auto& x=a.slices[i];
        const auto& y=b.slices[i];
        check(std::tie(x.begin_ns,x.end_ns,x.first_shot,x.shot_count)==
              std::tie(y.begin_ns,y.end_ns,y.first_shot,y.shot_count),"scan windows");
    }
    uint32_t hits=0;
    for (size_t i=0;i<a.shots.size();++i) {
        check(a.shots[i].shot_id==b.shots[i].shot_id && a.shots[i].time_ns==b.shots[i].time_ns,"shot identity");
        const auto& x=a.results[i];
        const auto& y=b.results[i];
        check(x.echo_count==y.echo_count && x.flags==y.flags,"echo flags");
        hits+=x.echo_count;
        for (uint32_t j=0;j<x.echo_count;++j) check(fields(x.echoes[j])==fields(y.echoes[j]),"echo values");
    }
    return hits;
}

void repeat_first_scan(std::ostream& out, const std::shared_ptr<const GeometryCatalog>& catalog,
                       const std::array<std::vector<LvInstance>,3>& instances) {
    using Clock = std::chrono::steady_clock;
    std::array<ScanWindow,windows> frames;
    for (uint32_t i=0;i<windows;++i)
        frames[i]={catalog,{i*duration/windows,(i+1)*duration/windows,instances[i%3],{}},sensor,sensor};
    for (uint32_t sample=0;sample<32;++sample) {
        ScanTimeline timelines[2];
        std::array<double,2> elapsed{};
        std::array<ScanCounters,2> counters;
        const auto start=Clock::now();
        check(timelines[1].prepare_catalog(catalog)==LV_OK && !timelines[1].latest(),"isolated preparation");
        const double prep=std::chrono::duration<double,std::milli>(Clock::now()-start).count();
        for (uint32_t k=0;k<2;++k) {
            const uint32_t mode=(k+sample)%2;
            const auto time=Clock::now();
            const auto status=timelines[mode].submit({1,0,duration,frames},optics,limits,&counters[mode]);
            elapsed[mode]=std::chrono::duration<double,std::milli>(Clock::now()-time).count();
            check(status==LV_OK,"first scan");
        }
        check(counters[0].built_meshes==3 && counters[1].built_meshes==0,"first scan build counts");
        check(compare(*timelines[0].latest(),*timelines[1].latest())>0,"first scan reference");
        out << sample << ',' << prep << ',' << elapsed[0] << ',' << elapsed[1] << '\n';
    }
}

void measure(std::ostream& out, std::ostream& starts, uint32_t density, uint32_t hold) {
    std::vector<GeometryMesh> levels{wall(64,100),wall(96,101),wall(112,102)};
    std::array<std::shared_ptr<const GeometryCatalog>,3> catalog;
    for (uint32_t i=0;i<catalog.size();++i)
        catalog[i]=std::make_shared<const GeometryCatalog>(std::vector{levels[i]});
    const auto combined=std::make_shared<const GeometryCatalog>(std::move(levels));
    std::array<std::vector<LvInstance>,3> instances;
    for (uint32_t level=0;level<instances.size();++level) {
        auto& bodies=instances[level];
        for (uint32_t i=0;i<density;++i) {
            const LvPose pose{{11.0*(static_cast<int>(i%16)-8),24.+9.*(i/16),0},{0,0,0,1}};
            bodies.push_back({i+1,level,pose,pose});
        }
    }
    ScanTimeline timeline[3];
    auto invalid=wall(1,103);
    invalid.triangles.front().i0=UINT32_MAX;
    const auto rejected=std::make_shared<const GeometryCatalog>(std::vector{invalid});
    const auto start_prepare=std::chrono::steady_clock::now();
    check(timeline[2].prepare_catalog(combined)==LV_OK,"early catalog preparation");
    const double prepare_ms=std::chrono::duration<double,std::milli>(
        std::chrono::steady_clock::now()-start_prepare).count();
    check(!timeline[2].latest(),"preparation advanced the scan");
    check(timeline[2].prepare_catalog(rejected)==LV_BAD_ARGUMENT && !timeline[2].latest(),"invalid cold entry");
    constexpr std::array names{"separate","combined","prepared"};
    uint32_t total_hits=0;
    for (uint32_t run=0;run<repetitions;++run) {
        const uint64_t begin=run*duration;
        std::array<double,3> ms;
        std::array<ScanCounters,3> counters;
        std::array<uint32_t,3> order{0,1,2};
        std::rotate(order.begin(),order.begin()+run%3,order.end());
        if ((run/3)%2) std::reverse(order.begin(),order.end());
        for (uint32_t mode : order) {
            std::array<ScanWindow,windows> frames;
            for (uint32_t i=0;i<windows;++i) {
                const uint32_t level=((run*windows+i)/hold)%3;
                frames[i]={mode==0 ? catalog[level] : combined,
                           {begin+i*duration/windows,begin+(i+1)*duration/windows,
                            instances[mode==0 ? 0 : level],{}},sensor,sensor};
            }
            const auto start=std::chrono::steady_clock::now();
            const int status=timeline[mode].submit({run+1,begin,begin+duration,frames},optics,limits,&counters[mode]);
            ms[mode]=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
            check(status==LV_OK,"scan submit");
        }
        check(counters[0].built_meshes==windows/hold && counters[1].built_meshes==(run==0 ? 3 : 0) &&
              counters[2].built_meshes==0,"cache pressure");
        const auto a=timeline[0].latest(), b=timeline[1].latest();
        const auto hits=compare(*a,*b);
        const auto prepared=timeline[2].latest();
        check(compare(*a,*prepared)==hits && prepared->sequence==run+1,"prepared scan");
        if (run==0)
            check(timeline[2].prepare_catalog(rejected)==LV_BAD_ARGUMENT &&
                  timeline[2].latest()==prepared,"preparation failure replaced the published scan");
        total_hits+=hits;
        for (uint32_t mode=0;mode<names.size();++mode)
            out << density << ',' << hold << ',' << run << ',' << names[mode] << ','
                << (run==0 && mode==2 ? prepare_ms : 0) << ',' << ms[mode] << ',' << counters[mode].built_meshes
                << ',' << a->shots.size() << ',' << hits << '\n';
    }
    check(total_hits>0,"empty fixture");
    if (density==512 && hold==1) repeat_first_scan(starts,combined,instances);
}
}

int main(int argc, char** argv) {
    if (argc!=3) return 2;
    try {
        std::ofstream out(argv[1]), starts(argv[2]);
        out.exceptions(std::ios::badbit|std::ios::failbit);
        starts.exceptions(std::ios::badbit|std::ios::failbit);
        out << "instances,windows_per_level,run,mode,prepare_ms,total_ms,mesh_builds,shots,echoes\n" << std::setprecision(10);
        starts << "run,prepare_ms,first_combined_ms,first_prepared_ms\n" << std::setprecision(10);
        for (uint32_t density : {128u,512u})
            for (uint32_t hold : {1u,8u}) measure(out,starts,density,hold);
        std::cout << "Exact echo and slice agreement under three-catalog pressure\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
