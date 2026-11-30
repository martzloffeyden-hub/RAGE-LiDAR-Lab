#include "geometry_exchange.h"
#include "../../softbody/softbody.h"

#include <algorithm>
#include <atomic>
#include <bit>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <latch>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <thread>

namespace {
using Clock = std::chrono::steady_clock;
constexpr auto Optical = GeometryLayer::optical;
constexpr auto Collision = GeometryLayer::collision;
constexpr LvOptics Gates{.01, 200, 0.000001};

void require(bool condition, const char* reason) {
    if (!condition) throw std::runtime_error(reason);
}
void ok(int code, const char* reason) { require(code == 0, reason); }
bool near(double a, double b) { return std::abs(a - b) <= 1e-10; }
LvPose pose(double x = 0, double y = 0, double z = 0) { return {{x, y, z}, {0, 0, 0, 1}}; }

GeometryMesh plate(GeometryLayer layer, double x, uint32_t material, bool deforming = true) {
    return {layer, deforming, {{x,-2,-2}, {x,0,2}, {x,2,-2}}, {{0,1,2,material,.8f,0}}};
}

LvResult trace_x(const GeometryView& view, GeometryLayer layer, uint64_t time, double y = 0) {
    const LvRay ray{time, {0,y,0}, {1,0,0}};
    LvResult result{};
    ok(view.trace(layer, {&ray, 1}, Gates, {&result, 1}), "trace failed");
    return result;
}

bool matched(const GeometryView& view, GeometryLayer layer, uint64_t time, double distance,
             uint32_t instance, uint32_t material, double y = 0) {
    const auto result = trace_x(view, layer, time, y);
    return result.flags == 0 && result.echo_count == 1 && near(result.echoes[0].distance_m, distance) &&
           result.echoes[0].instance_id == instance && result.echoes[0].surface_id == material;
}

void check_atomic_frames() {
    GeometryExchange exchange;
    const auto empty = exchange.read();
    require(!empty && empty.stamp().sequence == 0, "initial scene should be absent");
    auto visual = plate(Optical, 4, 10);
    auto secondary = plate(Optical, 6, 11);
    auto proxy = plate(Collision, 3.5, 20);
    auto lod = plate(Collision, 3.25, 21, false);
    const auto catalog = std::make_shared<const GeometryCatalog>(
        std::vector<GeometryMesh>{visual, secondary, proxy, lod});
    auto visual_end = plate(Optical, 5, 10).vertices;
    auto second_end = plate(Optical, 7, 11).vertices;
    auto proxy_end = plate(Collision, 4, 20).vertices;
    std::array motions{
        GeometryMotion{0, visual.vertices, visual_end},
        GeometryMotion{1, secondary.vertices, second_end},
        GeometryMotion{2, proxy.vertices, proxy_end}
    };
    std::array instances{
        LvInstance{17, 0, pose(), pose(.4)},
        LvInstance{29, 1, pose(0, 5), pose(0, 5)},
        LvInstance{17, 2, pose(), pose(.4)}
    };
    require(exchange.publish(catalog, {100, 200, instances, {motions.data(), 2}}) == LV_BAD_ARGUMENT,
            "a referenced proxy lacks its motion");
    require(!exchange.read(), "incomplete input was made active");
    ok(exchange.publish(catalog, {100, 200, instances, motions}), "initial publication");
    auto first = exchange.read();
    require(first.stamp().sequence == 1 && first.stamp().topology == 1 &&
            first.stamp().mesh_builds == 4 && first.stamp().pose_rebuilds == 2,
            "initial stamp or work counts");
    require(matched(first, Optical, 150, 4.7, 17, 10) && matched(first, Optical, 150, 6.5, 29, 11, 5) &&
            matched(first, Collision, 150, 3.95, 17, 20), "separate optical and collision frames");
    visual.vertices[0].x = 8;
    require(matched(first, Optical, 100, 4, 17, 10), "borrowed endpoint escaped publish");
    visual.vertices[0].x = 4;
    require((trace_x(first, Optical, 99).flags & LV_RESULT_OUTSIDE_SNAPSHOT) != 0, "pre-window ray admitted");

    auto second_proxy = proxy_end;
    for (auto& p : second_proxy) p.x += 1;
    motions[0].start = visual_end;
    motions[1].start = second_end;
    motions[2] = {2, proxy_end, second_proxy};
    second_proxy[0].x = std::numeric_limits<double>::quiet_NaN();
    require(exchange.publish(catalog, {200, 300, instances, motions}) == LV_BAD_ARGUMENT,
            "invalid endpoint after two successful mesh updates");
    second_proxy[0].x = 5;
    auto bad_pose = instances;
    bad_pose[2].start.rotation = {};
    require(exchange.publish(catalog, {200, 300, bad_pose, motions}) == LV_BAD_ARGUMENT,
            "invalid collision pose after optical staging");
    require(exchange.read().stamp().sequence == 1 &&
            matched(exchange.read(), Collision, 150, 3.95, 17, 20), "failed frame became visible");
    ok(exchange.publish(catalog, {200, 300, instances, motions}), "retry failed frame at same time");
    auto second = exchange.read();
    require(second.stamp().sequence == 2 && second.stamp().topology == 1 &&
            matched(second, Collision, 250, 4.7, 17, 20) && matched(first, Collision, 150, 3.95, 17, 20),
            "first retained view changed across successful publish");
    require(exchange.publish(catalog, {299, 300, instances, motions}) == GE_STALE, "overlapping window accepted");
    auto retained_copy = first;
    first = {};
    require(exchange.publish(catalog, {300, 400, instances, motions}) == GE_BUSY, "copied view was overwritten");
    retained_copy = {};

    instances[2].mesh_id = 3;
    ok(exchange.publish(catalog, {300, 400, instances, {motions.data(), 2}}), "pre-registered LOD");
    auto third = exchange.read();
    require(third.stamp().mesh_builds == 0 && third.stamp().pose_rebuilds == 1 &&
            third.stamp().pose_refits == 1 && third.stamp().topology == 1 &&
            matched(third, Collision, 350, 3.45, 17, 21), "LOD swap rebuilt BLAS or wrong result");
    second = {};

    auto broken = lod;
    broken.triangles[0].i0 = 30;
    auto bad_catalog = std::make_shared<const GeometryCatalog>(std::vector{broken});
    require(exchange.publish(bad_catalog, {400, 500, {}, {}}) == LV_BAD_ARGUMENT &&
            exchange.read().stamp().sequence == 3, "bad topology changed active scene");
    auto replacement = std::make_shared<const GeometryCatalog>(
        std::vector{plate(Optical, 9, 31, false), plate(Collision, 7, 32, false)});
    const std::array new_instances{LvInstance{51, 0, pose(), pose()}, LvInstance{51, 1, pose(), pose()}};
    ok(exchange.publish(replacement, {410, 500, new_instances, {}}), "topology replacement");
    auto fourth = exchange.read();
    require(fourth.stamp().topology == 2 && fourth.stamp().mesh_builds == 2 &&
            matched(fourth, Optical, 420, 9, 51, 31) && matched(third, Collision, 350, 3.45, 17, 21),
            "topology change leaked to pinned readers");
    require((trace_x(fourth, Optical, 405).flags & LV_RESULT_OUTSIDE_SNAPSHOT) != 0, "gap silently filled");
    third = {};

    const auto limit = std::numeric_limits<uint64_t>::max();
    ok(exchange.publish(replacement, {limit - 100, limit, new_instances, {}}), "large epoch window");
    const auto last = exchange.read();
    LvPulse pulse{{limit - 25, {0,0,0}, {1,0,0}}, 23};
    LvPulseOptics optics{Gates, .001, .05, 0, 1, 0, 417, LV_PULSE_FIRST, 0};
    LvResult result{};
    ok(last.trace_pulses(Optical, {&pulse,1}, optics, {&result,1}), "pulse publish");
    require(result.flags == 0 && result.echo_count == 1 && std::abs(result.echoes[0].distance_m - 9) < .00001,
            "finite pulse at large epoch");
    std::cout << "PASS two layers, independent meshes, immutable views, topology and LOD, partial failures, clocks\n";
}

void check_concurrent_readers() {
    GeometryExchange exchange;
    auto catalog = std::make_shared<const GeometryCatalog>(
        std::vector{plate(Optical, 5, 51, false), plate(Collision, 4.85, 52, false)});
    std::array instances{LvInstance{1,0,pose(),pose()}, LvInstance{1,1,pose(),pose()}};
    ok(exchange.publish(catalog, {1, 10, instances, {}}), "reader first publication");
    std::latch ready(4), finished(1);
    std::atomic<bool> passed = true;
    std::vector<std::jthread> readers;
    try {
        for (int i = 0; i < 4; ++i) {
            readers.emplace_back([&] {
                const auto view = exchange.read();
                ready.count_down();
                try {
                    for (int batch = 0; batch < 100; ++batch)
                        if (!matched(view, Optical, 5, 5, 1, 51)) passed = false;
                    finished.wait();
                    if (!matched(view, Collision, 5, 4.85, 1, 52) || view.stamp().sequence != 1) passed = false;
                } catch (...) { passed = false; }
            });
        }
    } catch (...) {
        finished.count_down();
        throw;
    }
    ready.wait();
    instances[0].start = instances[0].end = pose(.3);
    const int published = exchange.publish(catalog, {10, 20, instances, {}});
    const int busy = exchange.publish(catalog, {20, 30, instances, {}});
    finished.count_down();
    readers.clear();
    ok(published, "writer blocked by current readers");
    require(busy == GE_BUSY && passed && matched(exchange.read(), Optical, 15, 5.3, 1, 51),
            "trace and staging overlap");
    ok(exchange.publish(catalog, {20, 30, instances, {}}), "busy frame retry");
    require(exchange.read().stamp().pose_refits == 2, "warm publication rebuilt pose BVH");
    std::cout << "PASS four retained readers and deterministic backpressure\n";
}

void check_dense_recovery() {
    GeometryExchange exchange;
    std::vector<GeometryMesh> meshes;
    std::array<std::array<LvVec3,3>,16> start{}, end{};
    std::array<GeometryMotion,16> motions{};
    for (uint32_t i = 0; i < start.size(); ++i) {
        meshes.push_back(plate(Optical, 5, 25));
        std::copy(meshes.back().vertices.begin(), meshes.back().vertices.end(), start[i].begin());
        end[i] = start[i];
        for (auto& vertex : end[i]) vertex.x += .5;
        motions[i] = {i, start[i], end[i]};
    }
    meshes.push_back(plate(Collision, 4, 26, false));
    const auto catalog = std::make_shared<const GeometryCatalog>(std::move(meshes));
    std::vector<LvInstance> instances;
    for (uint32_t i = 0; i < 256; ++i)
        instances.push_back({i + 1, i % 16, pose(0,6*i), pose(0,6*i)});
    instances.push_back({1, 16, pose(), pose()});
    ok(exchange.publish(catalog, {10,20,instances,motions}), "first dense frame");
    ok(exchange.publish(catalog, {20,30,instances,motions}), "second dense frame");
    const auto view = exchange.read();
    instances.back().end.rotation = {};
    require(exchange.publish(catalog, {30,40,instances,motions}) == LV_BAD_ARGUMENT &&
            exchange.read().stamp().sequence == 2 && matched(view, Optical, 25, 5.25, 1, 25),
            "dense replacement corrupted current view");
    instances.back().end = pose();
    ok(exchange.publish(catalog, {30,40,instances,motions}), "dense retry");
    const auto dense = exchange.read();
    require(dense.stamp().sequence == 3 && dense.stamp().consolidated_layers == 1 &&
            dense.stamp().pose_rebuilds == 1 && dense.stamp().pose_refits == 1 &&
            matched(dense, Optical, 35, 5.25, 1, 25) && matched(dense, Collision, 35, 4, 1, 26),
            "consolidated geometry differs");
    std::cout << "PASS dense layer consolidation after failed collision staging\n";
}

void check_slot_recycling() {
    using namespace std::chrono_literals;
    const auto catalog = std::make_shared<const GeometryCatalog>(
        std::vector{plate(Optical, 5, 20, false), plate(Collision, 4, 21, false)});
    GeometryExchange exchange;
    const auto publish = [&](uint64_t window) {
        const auto at = pose(double(window) / 100);
        const std::array instances{LvInstance{1,0,at,at}, LvInstance{1,1,at,at}};
        return exchange.publish(catalog, {window * 10, (window + 1) * 10, instances, {}});
    };
    ok(publish(0), "recycling initial frame");
    std::atomic<bool> passed = true;
    std::atomic<uint64_t> reads = 0;
    std::latch ready(4);
    std::vector<std::jthread> readers;
    for (int i = 0; i < 4; ++i) {
        readers.emplace_back([&](std::stop_token stop) {
            ready.count_down();
            while (!stop.stop_requested()) {
                try {
                    const auto view = exchange.read();
                    const auto stamp = view.stamp();
                    if (!matched(view, Optical, stamp.begin_ns + 5, 5 + double(stamp.sequence - 1) / 100, 1, 20) ||
                        !matched(view, Collision, stamp.begin_ns + 5, 4 + double(stamp.sequence - 1) / 100, 1, 21))
                        passed = false;
                    ++reads;
                } catch (...) { passed = false; }
                std::this_thread::yield();
            }
        });
    }
    ready.wait();
    constexpr uint64_t Windows = 512;
    const auto deadline = Clock::now() + 8s;
    for (uint64_t window = 1; window < Windows; ++window) {
        int code;
        while ((code = publish(window)) == GE_BUSY && Clock::now() < deadline)
            std::this_thread::yield();
        ok(code, "bounded reader and writer recycling");
    }
    readers.clear();
    require(passed && reads > 0 && exchange.read().stamp().sequence == Windows, "torn frame during recycling");
    std::cout << "PASS 512 generations reused across four tracing threads\n";
}

std::array<LvVec3,3> surface(const SbCore* core, uint32_t which) {
    std::array<SbVec3,3> input{};
    ok(sb_copy_vertices(core, which, input.data(), static_cast<uint32_t>(input.size())), "SoftBody vertex copy");
    std::array<LvVec3,3> vertices{};
    for (size_t i = 0; i < vertices.size(); ++i) vertices[i] = {input[i].x, input[i].y, input[i].z};
    return vertices;
}

void check_softbody_endpoints() {
    const SbNode nodes[]{
        {{4,-2,-2}, {1,0,0}, 1}, {{4,0,2}, {2,0,0}, 1}, {{4,2,-2}, {3,0,0}, 1},
        {{3.75,-2,-2}, {4,0,0}, 1}
    };
    const SbBinding visual[]{{{0},{1}}, {{1},{1}}, {{2},{1}}};
    const SbBinding collision[]{{{3},{1}}, {{1},{1}}, {{2},{1}}};
    const SbFace face{{0,1,2}};
    SbModel model{};
    model.nodes = nodes;
    model.node_count = static_cast<uint32_t>(std::size(nodes));
    model.visual = {visual, 3, &face, 1};
    model.collision = {collision, 3, &face, 1};
    SbCore* raw = nullptr;
    ok(sb_create(&model, &raw), "SoftBody create");
    const std::unique_ptr<SbCore,decltype(&sb_destroy)> core(raw, sb_destroy);
    const auto visual_start = surface(core.get(), SB_VISUAL);
    const auto collision_start = surface(core.get(), SB_COLLISION);
    const SbStepConfig step{.01, {}, 0, .5, 4};
    SbStepStats stats{};
    ok(sb_step(core.get(), &step, &stats), "SoftBody step");
    const auto visual_end = surface(core.get(), SB_VISUAL);
    const auto collision_end = surface(core.get(), SB_COLLISION);
    auto visual_mesh = plate(Optical, 4, 61);
    visual_mesh.vertices.assign(visual_start.begin(), visual_start.end());
    auto collision_mesh = plate(Collision, 4, 62);
    collision_mesh.vertices.assign(collision_start.begin(), collision_start.end());
    auto catalog = std::make_shared<const GeometryCatalog>(std::vector{visual_mesh, collision_mesh});
    const std::array instances{LvInstance{4,0,pose(),pose()}, LvInstance{4,1,pose(),pose()}};
    const std::array motions{GeometryMotion{0,visual_start,visual_end}, GeometryMotion{1,collision_start,collision_end}};
    GeometryView view;
    {
        GeometryExchange exchange;
        ok(exchange.publish(catalog, {0, 10000000, instances, motions}), "publish SoftBody endpoints");
        view = exchange.read();
    }
    const SbVec3 origin{}, dir{1,0,0};
    SbRayHit hit_visual{}, hit_collision{};
    ok(sb_raycast(core.get(), SB_VISUAL, origin, dir, 200, &hit_visual), "SoftBody visual ray");
    ok(sb_raycast(core.get(), SB_COLLISION, origin, dir, 200, &hit_collision), "SoftBody collision ray");
    require(matched(view, Optical, 10000000, hit_visual.distance_m, 4, 61) &&
            matched(view, Collision, 10000000, hit_collision.distance_m, 4, 62) &&
            matched(view, Optical, 5000000, (4 + hit_visual.distance_m) / 2, 4, 61) &&
            matched(view, Collision, 5000000, (3.9375 + hit_collision.distance_m) / 2, 4, 62),
            "ray differs between native solver and geometry layers");
    std::cout << std::setprecision(10) << "PASS SoftBody x64 endpoints optical=" << hit_visual.distance_m
              << " m collision=" << hit_collision.distance_m << " m, retained view outlived owner\n";
}

GeometryMesh grid(GeometryLayer layer, uint32_t side, double scale, bool deforming) {
    GeometryMesh mesh{layer, deforming, {}, {}};
    for (uint32_t y = 0; y <= side; ++y)
        for (uint32_t x = 0; x <= side; ++x)
            mesh.vertices.push_back({scale * (double(x) / side - .5), scale * (double(y) / side - .5), 0});
    for (uint32_t y = 0; y < side; ++y) {
        for (uint32_t x = 0; x < side; ++x) {
            const uint32_t i = y * (side + 1) + x;
            mesh.triangles.push_back({i,i+1,i+side+1,12,.7f,0});
            mesh.triangles.push_back({i+1,i+side+2,i+side+1,12,.7f,0});
        }
    }
    return mesh;
}

double milliseconds(Clock::time_point a, Clock::time_point b) {
    return std::chrono::duration<double,std::milli>(b - a).count();
}

constexpr uint64_t DigestStart = 14695981039346656037u;
constexpr uint64_t DigestPrime = 1099511628211u;
struct Times {
    std::vector<double> publish, trace, total, lod;
    std::array<double,2> cold{};
    size_t hits{};
    uint64_t digest = DigestStart;
};

void hash_results(uint64_t& digest, std::span<const LvResult> results) {
    const auto add = [&](uint64_t value) { digest = (digest ^ value) * DigestPrime; };
    for (const auto& r : results) {
        add(r.flags);
        add(r.echo_count);
        for (uint32_t i = 0; i < r.echo_count; ++i) {
            const auto& echo = r.echoes[i];
            add(echo.instance_id);
            add(echo.surface_id);
            add(std::bit_cast<uint64_t>(echo.distance_m));
            add(std::bit_cast<uint64_t>(echo.signal));
            add(std::bit_cast<uint64_t>(echo.normal.x));
            add(std::bit_cast<uint64_t>(echo.normal.y));
            add(std::bit_cast<uint64_t>(echo.normal.z));
        }
    }
}

Times bench_case(uint32_t rigid, uint32_t dynamic, GeometryExchange::PoseUpdates policy, std::ostream& csv) {
    constexpr uint32_t Samples = 120, Warmup = 10, CollisionRays = 128;
    constexpr uint64_t Step = 16666667;
    GeometryExchange exchange(policy);
    const bool automatic = policy == GeometryExchange::PoseUpdates::automatic;
    std::vector<GeometryMesh> meshes{grid(Optical, 240, 240, false), grid(Collision, 60, 240, false),
                                     grid(Optical, 10, 3, false), grid(Collision, 4, 3, false),
                                     grid(Optical, 5, 3, false)};
    for (uint32_t i = 0; i < dynamic; ++i) {
        meshes.push_back(grid(Optical, 23, 3, true));
        meshes.push_back(grid(Collision, 8, 3, true));
    }
    std::vector<std::vector<LvVec3>> start, end;
    for (size_t i = 5; i < meshes.size(); ++i) {
        start.push_back(meshes[i].vertices);
        end.push_back(meshes[i].vertices);
    }
    std::vector<GeometryMotion> motions;
    for (size_t i = 0; i < start.size(); ++i) motions.push_back({static_cast<uint32_t>(i+5),start[i],end[i]});
    const auto catalog = std::make_shared<const GeometryCatalog>(std::move(meshes));
    std::vector<LvInstance> instances{LvInstance{0,0,pose(),pose()}, LvInstance{0,1,pose(),pose()}};
    for (uint32_t i = 0; i < rigid + dynamic; ++i) {
        const double x = double(i % 40) * 4 - 78, y = double(i / 40) * 4 - 55;
        const uint32_t optical_mesh = i < rigid ? 2 : 5 + (i - rigid) * 2;
        const auto place = pose(x, y, 1.5);
        instances.push_back({i+1,optical_mesh,place,place});
        instances.push_back({i+1,optical_mesh+1,place,place});
    }
    Times measured;
    std::vector<LvShot> shots;
    std::vector<LvRay> rays;
    std::vector<LvResult> outputs;
    std::array<LvRay,CollisionRays> checks{};
    std::array<LvResult,CollisionRays> contact_outputs{};
    for (uint32_t f = 0; f < Samples + Warmup; ++f) {
        const auto started = Clock::now();
        const uint64_t begin = f * Step, finish = begin + Step;
        const bool change_lod = f == Warmup + 59;
        if (change_lod) instances[2].mesh_id = 4;
        for (size_t index = 0; index < end.size(); ++index) {
            for (size_t i = 0; i < end[index].size(); ++i) {
                start[index][i].z = end[index][i].z;
                end[index][i].z = .11 * std::sin(.06 * f + .4 * index + .11 * i);
            }
        }
        for (size_t i = 2; i < instances.size(); ++i)
            instances[i].end.position.z = 1.5 + .01 * std::sin(.02 * f + i / 2);
        ok(exchange.publish(catalog, {begin, finish, instances, motions}), "benchmark publish");
        const auto view = exchange.read();
        const auto stamp = view.stamp();
        const auto committed = Clock::now();
        if (f < 2) {
            require(stamp.mesh_builds == 5 + 2 * dynamic && stamp.pose_rebuilds == 2, "expected cold slot build");
            measured.cold[f] = milliseconds(started, committed);
        }
        uint64_t count{};
        ok(lv_vlp16_schedule(begin, finish, nullptr, 0, &count), "schedule count");
        shots.resize(count); rays.resize(count); outputs.resize(count);
        ok(lv_vlp16_schedule(begin, finish, shots.data(), static_cast<uint32_t>(count), &count), "schedule");
        const auto scanner_first = pose(0,-10,2.5), scanner_last = pose(.04,-9.96,2.5);
        ok(lv_sensor_rays(shots.data(), static_cast<uint32_t>(count), begin, finish,
                          &scanner_first, &scanner_last, rays.data()), "generate sensor rays");
        for (size_t i = 0; i < checks.size(); ++i)
            checks[i] = {begin + Step / 2, {double(i % 16) * 10 - 75, double(i / 16) * 10 - 35, 5}, {0,0,-1}};
        std::atomic<bool> tracing_passed = true;
        auto optical_trace = [&](size_t lane) {
            const auto first = rays.size() * lane / 4;
            const auto size = rays.size() * (lane + 1) / 4 - first;
            if (view.trace(Optical, {rays.data()+first,size}, Gates, {outputs.data()+first,size}) != 0)
                tracing_passed = false;
        };
        {
            std::jthread a(optical_trace, 0), b(optical_trace, 1), c(optical_trace, 2);
            optical_trace(3);
            ok(view.trace(Collision, checks, Gates, contact_outputs), "benchmark collision rays");
        }
        require(tracing_passed, "benchmark optical rays");
        const auto traced = Clock::now();
        const auto hits = std::count_if(outputs.begin(), outputs.end(), [](auto& r) { return r.echo_count > 0; });
        for (const auto& result : contact_outputs)
            require(result.flags == 0 && result.echo_count == 1, "benchmark collision coverage");
        if (f < Warmup) continue;
        require(stamp.mesh_builds == 0 && stamp.vertex_updates == 2 * dynamic && stamp.topology == 1,
                "steady frames should reuse catalog");
        const bool lod_window = f >= Warmup + 59 && f <= Warmup + 60;
        const size_t rebuilds = automatic && dynamic >= 16 ? 2 : lod_window ? 1 : 0;
        const size_t consolidated = automatic && dynamic >= 16 ? 2 : automatic && dynamic && lod_window ? 1 : 0;
        require(stamp.pose_rebuilds == rebuilds && stamp.consolidated_layers == consolidated,
                "unexpected pose tree strategy");
        const double publish_ms = milliseconds(started, committed), trace_ms = milliseconds(committed, traced);
        const double all_ms = milliseconds(started, traced);
        measured.publish.push_back(publish_ms); measured.trace.push_back(trace_ms);
        measured.total.push_back(all_ms); measured.hits += static_cast<size_t>(hits);
        if (lod_window) measured.lod.push_back(publish_ms);
        uint64_t frame_digest = DigestStart;
        hash_results(frame_digest, outputs);
        hash_results(frame_digest, contact_outputs);
        measured.digest = (measured.digest ^ frame_digest) * DigestPrime;
        csv << (automatic ? "automatic" : "preserve_tree") << ',' << rigid << ',' << dynamic << ','
            << f - Warmup << ',' << count << ',' << hits << ','
            << stamp.mesh_builds << ',' << stamp.vertex_updates << ',' << stamp.pose_rebuilds << ','
            << stamp.pose_refits << ',' << stamp.consolidated_layers << ',' << publish_ms << ',' << trace_ms << ','
            << all_ms << ',' << std::hex << frame_digest << std::dec << '\n';
        for (auto& instance : instances) instance.start = instance.end;
    }
    require(measured.hits > 200, "synthetic workload missed the scene");
    return measured;
}

double percentile(std::vector<double> values, double p) {
    std::sort(values.begin(), values.end());
    return values[static_cast<size_t>(std::ceil(p * values.size()))-1];
}

void report(uint32_t rigid, uint32_t dynamic, GeometryExchange::PoseUpdates policy, const Times& result) {
    const bool automatic = policy == GeometryExchange::PoseUpdates::automatic;
    std::cout << "BENCH " << (automatic ? "automatic" : "preserve_tree") << ' '
              << rigid << " rigid, " << dynamic << " deforming, 120 windows, "
              << result.hits << " optical hits, p95 publish/trace/total "
              << percentile(result.publish,.95) << '/' << percentile(result.trace,.95) << '/'
              << percentile(result.total,.95) << " ms; LOD publish "
              << result.lod[0] << '/' << result.lod[1] << " ms; first slot builds "
              << result.cold[0] << '/' << result.cold[1] << " ms; results " << std::hex << result.digest << std::dec << '\n';
}
}

int main(int argc, char** argv) {
    try {
        check_atomic_frames();
        check_concurrent_readers();
        check_dense_recovery();
        check_slot_recycling();
        check_softbody_endpoints();
        if (argc == 2 && std::string_view(argv[1]) == "--bench") {
            std::ofstream csv("geometry-bench.csv");
            require(bool(csv), "open bench report");
            csv << "policy,rigid_bodies,deforming_bodies,window,shots,optical_hits,mesh_builds,vertex_updates,"
                   "pose_rebuilds,pose_refits,consolidated_layers,publish_ms,trace_and_schedule_ms,total_ms,ray_digest\n";
            csv << std::fixed << std::setprecision(6);
            using Policy = GeometryExchange::PoseUpdates;
            for (const auto [rigid,dynamic] : std::array<std::array<uint32_t,2>,3>{{{333,0},{333,8},{1024,48}}}) {
                const auto result = bench_case(rigid, dynamic, Policy::automatic, csv);
                report(rigid, dynamic, Policy::automatic, result);
                if (dynamic == 48) {
                    const auto control = bench_case(rigid, dynamic, Policy::preserve_tree, csv);
                    report(rigid, dynamic, Policy::preserve_tree, control);
                    require(result.digest == control.digest, "pose strategies disagree on ray outputs");
                }
            }
            csv.flush();
            require(bool(csv), "write bench report");
        } else {
            require(argc == 1, "usage: geometry_checks [--bench]");
        }
    } catch (const std::exception& exception) {
        std::cerr << exception.what() << '\n';
        return 1;
    }
    return 0;
}
