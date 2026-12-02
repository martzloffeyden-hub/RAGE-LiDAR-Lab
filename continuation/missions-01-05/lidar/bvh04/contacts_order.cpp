#include "lidar_lab.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <numeric>
#include <random>
#include <stdexcept>

namespace {
constexpr LvPose fixed{{0,0,0},{0,0,0,1}};
constexpr LvOptics gates{.01,10,0};
constexpr LvRay ray{1,{0,0,0},{0,1,0}};
constexpr LvPulse pulse{ray,17};
constexpr LvPulseOptics receiver{gates,0,0,0,1,0,0,LV_PULSE_ALL,0};

void check(bool pass, const char* message) {
    if (!pass) throw std::runtime_error(message);
}

void emit(std::ostream& out, const char* test, const std::array<uint32_t,3>& order,
          const std::array<double,3>& depths, const char* api, const LvResult& result,
          const std::array<uint32_t,3>& expected, uint32_t count) {
    check(result.flags==0 && result.echo_count==count,"echo count or flags");
    out << test << ',' << order[0] << order[1] << order[2] << ',' << api << ','
        << result.echo_count << ',' << result.flags;
    for (uint32_t j=0; j<3; ++j) {
        if (j>=count) {
            out << ",,";
            continue;
        }
        const auto& echo=result.echoes[j];
        const double depth=depths[expected[j]];
        const double signal=std::pow(.25,j)*static_cast<double>(.4f)/(depth*depth);
        check(echo.instance_id==42 && echo.surface_id==7 &&
              std::abs(echo.distance_m-depth)<1e-14 && std::abs(echo.signal-signal)<1e-14,
              "analytic echo fields");
        out << ',' << echo.distance_m << ',' << echo.signal;
    }
    out << '\n';
}

void permutations(std::ostream& out, const char* name, double separation, uint32_t fixture) {
    const std::array depths{2.,2.+separation,2.+2*separation};
    std::array<LvVec3,9> vertices;
    for (uint32_t i=0; i<depths.size(); ++i) {
        const double y=depths[i];
        vertices[3*i]={-1,y,-1};
        vertices[3*i+1]={1,y,-1};
        vertices[3*i+2]={0,y,1};
    }
    std::array<uint32_t,3> order{0,1,2};
    uint32_t one=0, two=0, three=0;
    do {
        std::array<LvTriangle,3> triangles;
        for (uint32_t j=0; j<triangles.size(); ++j) {
            uint32_t i=3*order[j];
            triangles[j]={i,i+1,i+2,7,.4f,.5f};
        }
        std::unique_ptr<LvScene,decltype(&lv_destroy)> scene(lv_create(),lv_destroy);
        uint32_t id=UINT32_MAX;
        check(scene && lv_add_mesh(scene.get(),vertices.data(),vertices.size(),triangles.data(),triangles.size(),&id)==LV_OK,
              "triangle registration");
        const LvInstance instance{42,id,fixed,fixed};
        check(lv_set_snapshot(scene.get(),0,2,&instance,1)==LV_OK,"snapshot");
        LvResult simple{}, finite_model{};
        check(lv_trace(scene.get(),&ray,1,&gates,&simple)==LV_OK &&
              lv_trace_pulses(scene.get(),&pulse,1,&receiver,&finite_model)==LV_OK,"trace APIs");
        // The middle contact is within one micrometre of both extrema.
        // If both larger depths precede the smallest, the middle erases the far contact.
        const bool erased = order[2]==0;
        const uint32_t count=fixture==2 ? 3 : fixture==1 && !erased ? 2 : 1;
        const auto expected=count==2 ? std::array<uint32_t,3>{0,2,0} : std::array<uint32_t,3>{0,1,2};
        emit(out,name,order,depths,"ray",simple,expected,count);
        emit(out,name,order,depths,"pulse",finite_model,expected,count);
        one+=count==1; two+=count==2; three+=count==3;
    } while (std::next_permutation(order.begin(),order.end()));
    check((fixture==0 && one==6) || (fixture==1 && one==2 && two==4) || (fixture==2 && three==6),
          "permutation histogram");
}

void tree_cases(std::ostream& out) {
    out << "seed,input_order,echo_count,distance_1_m,signal_1,distance_2_m,signal_2\n";
    for (uint32_t seed=0; seed<256; ++seed) {
        std::mt19937 rng(seed);
        std::array<LvVec3,27> vertices;
        std::array<uint32_t,9> order;
        std::iota(order.begin(),order.end(),0);
        for (size_t i=order.size()-1; i>0; --i) std::swap(order[i],order[rng()%(i+1)]);
        for (uint32_t i=0; i<order.size(); ++i) {
            double x=0, y=2.+i*.75e-6, z=0;
            if (i>=3) {
                x=3.+rng()%15;
                if (rng()%2) x=-x;
                y=1.5+.1*(rng()%19);
                z=.2*(static_cast<int>(rng()%13)-6);
            }
            vertices[3*i]={x-1,y,z-1};
            vertices[3*i+1]={x+1,y,z-1};
            vertices[3*i+2]={x,y,z+1};
        }
        std::array<LvTriangle,9> triangles;
        for (uint32_t j=0; j<triangles.size(); ++j) {
            const uint32_t i=3*order[j];
            triangles[j]={i,i+1,i+2,7,.4f,.5f};
        }
        std::unique_ptr<LvScene,decltype(&lv_destroy)> scene(lv_create(),lv_destroy);
        uint32_t id=UINT32_MAX;
        check(scene && lv_add_mesh(scene.get(),vertices.data(),vertices.size(),triangles.data(),triangles.size(),&id)==LV_OK,
              "nine-triangle registration");
        const LvInstance instance{42,id,fixed,fixed};
        LvResult a{}, b{};
        check(lv_set_snapshot(scene.get(),0,2,&instance,1)==LV_OK &&
              lv_trace(scene.get(),&ray,1,&gates,&a)==LV_OK &&
              lv_trace_pulses(scene.get(),&pulse,1,&receiver,&b)==LV_OK,"nine-triangle trace");
        check(a.flags==0 && b.flags==0 && a.echo_count==b.echo_count && a.echo_count>=1 && a.echo_count<=2,
              "near-coincident echoes");
        out << seed << ',';
        for (const auto i : order) out << i;
        out << ',' << a.echo_count;
        for (uint32_t j=0; j<a.echo_count; ++j) {
            const auto& echo=a.echoes[j];
            const double expected_depth=2.+j*1.5e-6;
            const double expected_signal=std::pow(.25,j)*static_cast<double>(.4f)/(expected_depth*expected_depth);
            check(std::abs(echo.distance_m-expected_depth)<1e-14 &&
                  std::abs(echo.signal-expected_signal)<1e-14 &&
                  echo.distance_m==b.echoes[j].distance_m && std::abs(echo.signal-b.echoes[j].signal)<1e-14,
                  "nearly coincident analytic echo");
            out << ',' << echo.distance_m << ',' << echo.signal;
        }
        if (a.echo_count==1) out << ",,";
        out << '\n';
    }
}
}  // namespace

int main(int argc, char** argv) {
    if (argc!=2 && argc!=3) return 2;
    try {
        std::ofstream out(argv[1]);
        out.exceptions(std::ios::badbit | std::ios::failbit);
        out << std::setprecision(17)
            << "fixture,order,api,echo_count,flags,distance_1_m,signal_1,distance_2_m,signal_2,distance_3_m,signal_3\n";
        permutations(out,"collapsed",.25e-6,0);
        permutations(out,"chain",.75e-6,1);
        permutations(out,"separated",1.25e-6,2);
        if (argc==3) {
            std::ofstream trees(argv[2]);
            trees.exceptions(std::ios::badbit | std::ios::failbit);
            trees << std::setprecision(17);
            tree_cases(trees);
        }
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
