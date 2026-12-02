#include "lidar_lab.h"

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
#include <numbers>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <vector>

namespace {

using Scene = std::unique_ptr<LvScene, decltype(&lv_destroy)>;
using Clock = std::chrono::steady_clock;
constexpr LvPose Identity{{}, {0, 0, 0, 1}};
constexpr LvOptics Gates{0.4, 100.0, 0.0};
constexpr LvPulseOptics Receiver{Gates, 0.0, 0.02, 0.0, 1.0, 0.0, 0, LV_PULSE_ALL, 0};

static_assert(sizeof(LvResult) == 200 && sizeof(LvPulse) == 64 && sizeof(LvPulseOptics) == 80);

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

bool close(double a, double b, double tol = 1e-10) { return std::abs(a - b) <= tol; }

LvPose pose(double x, double y, double z, double yaw = 0) {
    return {{x, y, z}, {0, 0, std::sin(yaw / 2), std::cos(yaw / 2)}};
}

struct Geometry {
    std::vector<LvVec3> vertices;
    std::vector<LvTriangle> triangles;

    void quad(LvVec3 a, LvVec3 b, LvVec3 c, LvVec3 d, uint32_t surface, float rho, float tau = 0) {
        uint32_t i = static_cast<uint32_t>(vertices.size());
        vertices.insert(vertices.end(), {a, b, c, d});
        triangles.push_back({i, i + 1, i + 2, surface, rho, tau});
        triangles.push_back({i, i + 2, i + 3, surface, rho, tau});
    }

    void panel(double y, double left, double right, uint32_t surface, float rho, float tau = 0) {
        quad({left, y, -2}, {right, y, -2}, {right, y, 2}, {left, y, 2}, surface, rho, tau);
    }

    void box(std::array<double, 3> lo, std::array<double, 3> hi, int cells, uint32_t surface) {
        for (int axis = 0; axis < 3; ++axis) {
            int u = (axis + 1) % 3, v = (axis + 2) % 3;
            for (double plane : {lo[axis], hi[axis]}) {
                auto at = [&](int i, int j) {
                    std::array<double, 3> p;
                    p[axis] = plane;
                    p[u] = std::lerp(lo[u], hi[u], double(i) / cells);
                    p[v] = std::lerp(lo[v], hi[v], double(j) / cells);
                    return LvVec3{p[0], p[1], p[2]};
                };
                for (int i = 0; i < cells; ++i)
                    for (int j = 0; j < cells; ++j)
                        quad(at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1), surface, 0.45f);
            }
        }
    }

    uint32_t add(LvScene* scene) const {
        uint32_t id;
        check(lv_add_mesh(scene, vertices.data(), static_cast<uint32_t>(vertices.size()), triangles.data(),
                          static_cast<uint32_t>(triangles.size()), &id) == LV_OK, "add mesh");
        return id;
    }
};

void snapshot(LvScene* scene, const std::vector<LvInstance>& data, uint64_t begin = 0, uint64_t end = 100) {
    check(lv_set_snapshot(scene, begin, end, data.data(), static_cast<uint32_t>(data.size())) == LV_OK, "build snapshot");
}

int32_t update(LvScene* scene, uint32_t id, const std::vector<LvVec3>& first, const std::vector<LvVec3>& last,
               uint64_t begin, uint64_t end) {
    check(first.size() == last.size(), "fixture frame counts");
    return lv_update_mesh_vertices(scene, id, first.data(), last.data(), static_cast<uint32_t>(first.size()), begin, end);
}

LvResult ray(LvScene* scene, uint64_t time = 0, double x = 0, double z = 0) {
    const LvRay input{time, {x, 0, z}, {0, 1, 0}};
    LvResult out;
    check(lv_trace(scene, &input, 1, &Gates, &out) == LV_OK, "legacy ray");
    return out;
}

LvResult pulse(LvScene* scene, LvPulseOptics options = Receiver, uint64_t id = 99, double x = 0) {
    const LvPulse input{{0, {x, 0, 0}, {0, 1, 0}}, id};
    LvResult out;
    check(lv_trace_pulses(scene, &input, 1, &options, &out) == LV_OK, "pulse");
    return out;
}

void only(const LvResult& result, uint32_t id, double range, const char* message) {
    check(result.flags == 0 && result.echo_count == 1 && result.echoes[0].instance_id == id &&
          close(result.echoes[0].distance_m, range), message);
}

bool same(const LvResult& a, const LvResult& b, double tol = 0) {
    if (a.flags != b.flags || a.echo_count != b.echo_count) return false;
    for (uint32_t i = 0; i < a.echo_count; ++i) {
        const auto& x = a.echoes[i];
        const auto& y = b.echoes[i];
        if (x.instance_id != y.instance_id || x.surface_id != y.surface_id ||
            !close(x.distance_m, y.distance_m, tol) || !close(x.signal, y.signal, tol) ||
            !close(x.normal.x, y.normal.x, tol) || !close(x.normal.y, y.normal.y, tol) ||
            !close(x.normal.z, y.normal.z, tol)) return false;
    }
    return true;
}

void test_registration_radius() {
    const double huge = std::numeric_limits<double>::max();
    const std::array<LvVec3, 4> points{{{-2, 3, -2}, {2, 3, -2}, {0, 3, 2}, {huge, huge, huge}}};
    std::array<LvTriangle, 4> faces;
    faces.fill({0, 1, 2, 9, 0.5f, 0});
    for (uint32_t count : {1u, 4u}) {
        Scene scene{lv_create(), lv_destroy};
        uint32_t mesh = UINT32_MAX;
        check(lv_add_mesh(scene.get(), points.data(), static_cast<uint32_t>(points.size()),
                          faces.data(), count, &mesh) == LV_OK && mesh == 0,
              "radius included an unreferenced vertex");
        snapshot(scene.get(), {{1, mesh, Identity, pose(0, 0, 0, .1)}});
        only(ray(scene.get(), 50), 1, 3/std::cos(.05), "registered mesh missed during rotation");
    }
    std::cout << "PASS sparse and indexed registration ignore unreferenced radius extremes\n";
}

void test_slab_directions() {
    const double subnormal = std::numeric_limits<double>::denorm_min();
    const double normal = std::numeric_limits<double>::min();
    for (int orientation : {0, 1, 2}) {
        const auto permute = [orientation](LvVec3 v) {
            if (orientation == 1) return LvVec3{v.y,v.z,v.x};
            if (orientation == 2) return LvVec3{v.z,v.x,v.y};
            return v;
        };
        Scene scene{lv_create(), lv_destroy};
        Geometry mesh;
        mesh.panel(4, -2, 2, 8, 0.5f);
        for (auto& vertex : mesh.vertices) vertex = permute(vertex);
        uint32_t id = mesh.add(scene.get());
        const LvPose shifted{permute({7,0,0}),Identity.rotation};
        snapshot(scene.get(), {{3, id, shifted, shifted}});
        for (double x : {-normal, -subnormal, -0.0, 0.0, subnormal, normal}) {
            LvRay shot{50, permute({9,0,0}), permute({x,1,normal})};
            LvPulse pulse_input{shot, 11};
            LvResult a, b;
            check(lv_trace(scene.get(), &shot, 1, &Gates, &a) == LV_OK &&
                  lv_trace_pulses(scene.get(), &pulse_input, 1, &Receiver, &b) == LV_OK, "slab trace");
            if (x > 0) {
                check(a.echo_count == 0 && b.echo_count == 0 && a.flags == 0 && b.flags == 0,
                      "outward grazing ray must leave the slab");
            } else {
                only(a, 3, 4, "signed zero or inward slab contact");
                only(b, 3, 4, "signed zero or inward pulse contact");
            }
        }
    }
    std::cout << "PASS slabs: three planar axes, signed zeros and extreme components at a translated edge\n";
}

void test_refits() {
    Scene scene{lv_create(), lv_destroy};
    check(bool(scene), "scene allocation");
    Geometry moving, wall;
    moving.panel(5, 8.75, 9.25, 71, 0.8f);
    for (int i = 0; i < 12; ++i) moving.panel(50, 20 + i, 20.5 + i, 73, 0.2f);
    wall.panel(30, -24, 24, 72, 0.5f);
    uint32_t mesh = moving.add(scene.get()), back = wall.add(scene.get());
    std::vector<LvInstance> items{{1, mesh, Identity, Identity}, {2, back, Identity, Identity},
                                  {3, mesh, pose(12, 0, 0), pose(12, 0, 0)}};
    for (uint32_t i = 10; i < 22; ++i) items.push_back({i, back, pose(200, i, 0), pose(200, i, 0)});
    constexpr uint64_t Epoch = UINT64_MAX - 1000;
    check(lv_refit_snapshot(scene.get(), Epoch, Epoch + 100, nullptr, 0) == LV_BAD_ARGUMENT, "initial refit");
    snapshot(scene.get(), items, Epoch, Epoch + 100);
    only(ray(scene.get(), Epoch + 50), 2, 30, "rest mesh has no foreground");

    auto first = moving.vertices, last = moving.vertices;
    for (unsigned i = 0; i < 4; ++i) {
        first[i].x -= 11;
        first[i].y = 4;
        last[i].x -= 7;
        last[i].y = 8;
    }
    check(update(scene.get(), mesh, first, last, Epoch + 20, Epoch + 80) == LV_OK, "mesh refit");
    only(ray(scene.get(), Epoch + 20), 2, 30, "first endpoint misses");
    only(ray(scene.get(), Epoch + 50), 1, 6, "local swept mesh enters first instance");
    only(ray(scene.get(), Epoch + 50, 12), 3, 6, "shared mesh enters second instance");
    only(ray(scene.get(), Epoch + 80), 2, 30, "last endpoint misses");
    only(ray(scene.get(), Epoch, -2), 1, 4, "earlier ray uses first endpoint geometry");
    only(ray(scene.get(), Epoch + 100, 2), 1, 8, "later ray uses last endpoint geometry");
    check(ray(scene.get(), Epoch + 101).flags == LV_RESULT_OUTSIDE_SNAPSHOT, "snapshot still gates rays");
    first[0] = {0, 0, 0};
    last.back().x = std::numeric_limits<double>::quiet_NaN();
    check(update(scene.get(), mesh, first, last, Epoch, Epoch + 100) == LV_BAD_ARGUMENT, "reject NaN at end");
    last.back().x = 1e76;
    check(update(scene.get(), mesh, first, last, Epoch, Epoch + 100) == LV_BAD_ARGUMENT, "reject coordinate overflow");
    check(lv_update_mesh_vertices(scene.get(), mesh, first.data(), nullptr, 4, 1, 2) == LV_BAD_ARGUMENT,
          "reject null frame");
    check(lv_update_mesh_vertices(scene.get(), mesh, first.data(), first.data(), 4, 1, 2) == LV_BAD_ARGUMENT,
          "reject vertex count mismatch");
    check(update(scene.get(), UINT32_MAX, first, first, 1, 2) == LV_BAD_ARGUMENT, "reject invalid mesh ID");
    check(update(scene.get(), mesh, first, first, 2, 2) == LV_BAD_ARGUMENT, "reject zero time span");
    only(ray(scene.get(), Epoch + 50), 1, 6, "copy ownership and atomic failure");

    auto changed = items;
    changed[0].start = changed[0].end = pose(5, 3, 0);
    changed.back().instance_id = 333;
    check(lv_refit_snapshot(scene.get(), Epoch + 40, Epoch + 140, changed.data(),
                            static_cast<uint32_t>(changed.size())) == LV_BAD_ARGUMENT, "reject topology change");
    only(ray(scene.get(), Epoch + 50), 1, 6, "failed pose update preserves snapshot");
    changed.back().instance_id = items.back().instance_id;
    changed.back().end.rotation = {0, 0, 0, 0};
    check(lv_refit_snapshot(scene.get(), Epoch + 40, Epoch + 140, changed.data(),
                            static_cast<uint32_t>(changed.size())) == LV_BAD_ARGUMENT, "reject invalid quaternion");
    changed.back().end = items.back().end;
    check(lv_refit_snapshot(scene.get(), Epoch + 40, Epoch + 140, changed.data(),
                            static_cast<uint32_t>(changed.size())) == LV_OK, "pose refit");
    only(ray(scene.get(), Epoch + 50, 5), 1, 9, "pose refit moves instance");
    only(ray(scene.get(), Epoch + 50), 2, 30, "pose refit removes old hit");
    check(ray(scene.get(), Epoch + 39).flags == LV_RESULT_OUTSIDE_SNAPSHOT, "pose refit updates window");
    std::cout << "PASS refits: swept bounds, independent clocks, shared instances, copy and failure atomicity\n";
}

void test_deformed_geometry() {
    Scene scene{lv_create(), lv_destroy};
    check(bool(scene), "scene allocation");
    Geometry triangle{{{-1, 5, -1}, {1, 5, -1}, {0, 5, 1}}, {{0, 1, 2, 8, 0.6f, 0}}};
    uint32_t mesh = triangle.add(scene.get());
    auto deformed = triangle.vertices;
    deformed[2].y = 9;
    check(update(scene.get(), mesh, triangle.vertices, deformed, 0, 100) == LV_OK,
          "deformation accepted before snapshot creation");
    snapshot(scene.get(), {{1, mesh, Identity, Identity}});
    const auto middle = ray(scene.get(), 50);
    only(middle, 1, 6, "individual vertex moves intersection");
    check(close(middle.echoes[0].normal.y, -std::sqrt(0.5)) && close(middle.echoes[0].normal.z, std::sqrt(0.5)),
          "normal uses current deformed geometry");
    auto collapsed = triangle.vertices;
    collapsed[2] = collapsed[1];
    check(update(scene.get(), mesh, collapsed, triangle.vertices, 0, 100) == LV_OK, "collapsed triangle accepted");
    check(ray(scene.get(), 0, 0, -0.25).echo_count == 0, "degenerate endpoint is invisible");
    only(ray(scene.get(), 90, 0, -0.25), 1, 5, "degenerate endpoint can recover");

    Geometry plate;
    plate.quad({2, -0.2, -1}, {2, 0.2, -1}, {2, 0.2, 1}, {2, -0.2, 1}, 9, 0.6f);
    uint32_t rotating = plate.add(scene.get());
    snapshot(scene.get(), {{3, rotating, pose(0, 5, 0), pose(0, 5, 0, std::numbers::pi)}});
    auto a = plate.vertices, b = plate.vertices;
    for (auto& v : a) v.x = 4;
    for (auto& v : b) v.x = 8;
    check(update(scene.get(), rotating, a, b, 0, 100) == LV_OK, "deformation and rotation");
    check(ray(scene.get(), 0).echo_count == 0 && ray(scene.get(), 100).echo_count == 0,
          "rotating endpoints miss");
    only(ray(scene.get(), 50), 3, 11, "rotating and deformed midpoint uses conservative sphere");
    std::cout << "PASS geometry: analytic bent normal, degenerate recovery, combined deformation and rotation\n";
}

void test_against_rebuild() {
    Scene live{lv_create(), lv_destroy};
    check(bool(live), "scene allocation");
    Geometry grid;
    for (int z = -5; z < 5; ++z)
        for (int x = -8; x < 8; ++x)
            grid.quad({double(x), 10, double(z)}, {x + 1., 10, double(z)}, {x + 1., 10, z + 1.},
                      {double(x), 10, z + 1.}, 314, 0.6f);
    auto first = grid.vertices, last = grid.vertices;
    for (size_t i = 0; i < first.size(); ++i) {
        first[i].y += std::sin(first[i].x + first[i].z * 0.9);
        last[i].y += std::cos(last[i].x * 0.8 + last[i].z) * 2.0;
        last[i].x += std::sin(last[i].z) * 2.0;
        last[i].z += 0.5;
    }
    uint32_t a = grid.add(live.get());
    snapshot(live.get(), {{3, a, Identity, pose(0.5, 0.5, 0, 0.4)}});
    check(update(live.get(), a, first, last, 10, 90) == LV_OK, "deform grid");
    unsigned checks = 0;
    for (uint64_t time : {0, 5, 10, 21, 50, 73, 90, 96, 100}) {
        Scene rebuilt{lv_create(), lv_destroy};
        check(bool(rebuilt), "scene allocation");
        double step = static_cast<double>(std::clamp(time, uint64_t{10}, uint64_t{90}) - 10) / 80.0;
        for (size_t i = 0; i < first.size(); ++i)
            grid.vertices[i] = {std::lerp(first[i].x, last[i].x, step), std::lerp(first[i].y, last[i].y, step),
                                std::lerp(first[i].z, last[i].z, step)};
        uint32_t fresh = grid.add(rebuilt.get());
        double pt = static_cast<double>(time) / 100.0;
        auto transformed = pose(pt * 0.5, pt * 0.5, 0, pt * 0.4);
        snapshot(rebuilt.get(), {{3, fresh, transformed, transformed}});
        for (int z = -12; z < 13; ++z)
            for (int x = -20; x < 21; ++x) {
                check(same(ray(live.get(), time, x / 2.0 + 0.14, z / 2.0 + 0.07),
                           ray(rebuilt.get(), time, x / 2.0 + 0.14, z / 2.0 + 0.07), 1e-9),
                      "swept refit differs from rebuilt at shot time");
                ++checks;
            }
    }
    std::cout << "PASS refit oracle: " << checks << " rays against independently rebuilt shot-time scenes\n";
}

void test_receiver() {
    Scene scene{lv_create(), lv_destroy};
    check(bool(scene), "scene allocation");
    Geometry layers;
    layers.panel(5, -3, 3, 11, 0.1f, 0.5f);
    layers.panel(5.06, -3, 3, 12, 0.3f, 0.5f);
    layers.panel(20, -3, 3, 13, 0.9f);
    auto id = layers.add(scene.get());
    snapshot(scene.get(), {{1, id, Identity, Identity}});
    LvPulseOptics options = Receiver;
    options.extinction_per_m = 0.03;
    options.power_scale = 3.0;
    options.range_resolution_m = 0.05;
    double a = 3 * double(0.1f) * std::exp(-0.06 * 5) / 25;
    double b = 3 * 0.25 * double(0.3f) * std::exp(-0.06 * 5.06) / (5.06 * 5.06);
    double c = 3 * 0.0625 * double(0.9f) * std::exp(-0.06 * 20) / 400;
    const auto separate = pulse(scene.get(), options);
    check(separate.flags == 0 && separate.echo_count == 3 && close(separate.echoes[0].signal, a) &&
          close(separate.echoes[1].signal, b) && close(separate.echoes[2].signal, c),
          "inverse square, extinction and two-way transmission oracle");
    options.range_resolution_m = 0.10;
    auto merged = pulse(scene.get(), options);
    check(merged.echo_count == 2 && merged.echoes[0].surface_id == 11 && close(merged.echoes[0].signal, a + b) &&
          close(merged.echoes[0].distance_m, (a * 5 + b * 5.06) / (a + b)), "receiver merges unresolved ranges");
    options.gates.min_signal = a + b / 2;
    check(pulse(scene.get(), options).echo_count == 1, "receiver applies threshold after resolution");
    options.gates.min_signal = 0;
    options.return_mode = LV_PULSE_FIRST;
    check(pulse(scene.get(), options).echo_count == 1, "first mode");
    options.return_mode = LV_PULSE_STRONGEST;
    check(pulse(scene.get(), options).echoes[0].surface_id == 11, "strongest mode");
    options.return_mode = LV_PULSE_STRONGEST_AND_LAST;
    const auto dual = pulse(scene.get(), options);
    check(dual.echo_count == 2 && dual.echoes[1].surface_id == 13 && dual.flags == 0, "strongest and last");
    options.return_mode = LV_PULSE_LAST;
    only(pulse(scene.get(), options), 1, 20, "last mode");

    Geometry fan;
    fan.panel(5, -2, 2, 21, 0.95f, 1);
    fan.panel(20, -2, 2, 23, 0.5f);
    id = fan.add(scene.get());
    snapshot(scene.get(), {{1, id, Identity, Identity}});
    options.return_mode = LV_PULSE_STRONGEST_AND_LAST;
    const auto lossless = pulse(scene.get(), options);
    only(lossless, 1, 20, "lossless sheet emits zero and does not occlude");
    check(lossless.echoes[0].surface_id == 23 && ray(scene.get()).echo_count == 2, "legacy optics unchanged");
    fan.panel(5, -2, 2, 21, 0.6f);
    id = fan.add(scene.get());
    snapshot(scene.get(), {{1, id, Identity, Identity}});
    const auto coincident = pulse(scene.get(), options);
    only(coincident, 1, 5, "coincident opaque contact wins with shared surface ID");
    check(close(coincident.echoes[0].signal, 3 * double(0.6f) * std::exp(-0.3) / 25), "opaque contribution at seam");

    Geometry ranked;
    ranked.panel(4, -2, 2, 91, 0.005f, 0.95f);
    ranked.panel(5, -2, 2, 92, 0.03f, 0.95f);
    ranked.panel(6, -2, 2, 93, 0.95f);
    id = ranked.add(scene.get());
    snapshot(scene.get(), {{1, id, Identity, Identity}});
    options.range_resolution_m = 1.0;
    auto ranking = pulse(scene.get(), options);
    check(ranking.echo_count == 2 && ranking.echoes[0].surface_id == 92 && ranking.echoes[1].surface_id == 93,
          "dual returns second strongest when the strongest is also last, and resolves a one metre separation");
    std::cout << "PASS receiver: temporal separation, calibrated gain, attenuation, gates, modes, optical budget, overlap\n";
}

void test_footprint_and_identity() {
    Scene scene{lv_create(), lv_destroy};
    check(bool(scene), "scene allocation");
    Geometry edge;
    edge.panel(5, -3, 0, 31, 0.7f);
    edge.panel(20, -3, 3, 32, 0.5f);
    auto id = edge.add(scene.get());
    snapshot(scene.get(), {{1, id, Identity, Identity}});
    check(pulse(scene.get()).echo_count == 1, "pinhole at opaque edge");
    LvPulseOptics options = Receiver;
    options.beam_half_angle_rad = 0.004;
    auto mixed = pulse(scene.get(), options);
    double radius = std::tan(options.beam_half_angle_rad) * std::sqrt(5.0 / 8.0);
    double angular = std::pow(1 + radius * radius, -1.5);
    check(mixed.flags == 0 && mixed.echo_count == 2 && mixed.echoes[0].surface_id == 31 && mixed.echoes[1].surface_id == 32,
          "half-covered beam splits between opaque foreground and background");
    check(close(mixed.echoes[0].signal, (0.2 + 0.4 * angular) * double(0.7f) / 25) &&
          close(mixed.echoes[1].signal, 0.4 * angular * 0.5 / 400), "half-covered beam power oracle");
    check(pulse(scene.get(), options, 99, -1).echo_count == 1 &&
          pulse(scene.get(), options, 99, 1).echo_count == 1, "fully lit or fully blocked footprint");

    options.range_noise_sigma_m = 0.01;
    options.seed = 2026;
    std::array<LvPulse, 64> inputs;
    std::array<LvResult, 64> full, slices, reversed, reseeded;
    for (size_t j = 0; j < inputs.size(); ++j) inputs[j] = {{0, {}, {0, 1, 0}}, 100 + j};
    check(lv_trace_pulses(scene.get(), inputs.data(), 64, &options, full.data()) == LV_OK, "full batch");
    int32_t first_ok = LV_BAD_ARGUMENT, last_ok = LV_BAD_ARGUMENT;
    std::jthread left([&] { first_ok = lv_trace_pulses(scene.get(), inputs.data(), 13, &options, slices.data()); });
    std::jthread right([&] { last_ok = lv_trace_pulses(scene.get(), inputs.data() + 13, 51, &options, slices.data() + 13); });
    left.join();
    right.join();
    check(first_ok == LV_OK && last_ok == LV_OK, "parallel disjoint output slices");
    std::reverse(inputs.begin(), inputs.end());
    check(lv_trace_pulses(scene.get(), inputs.data(), 64, &options, reversed.data()) == LV_OK, "reverse batch");
    std::reverse(reversed.begin(), reversed.end());
    ++options.seed;
    std::reverse(inputs.begin(), inputs.end());
    check(lv_trace_pulses(scene.get(), inputs.data(), 64, &options, reseeded.data()) == LV_OK, "new seed batch");
    for (size_t j = 0; j < inputs.size(); ++j) {
        check(same(full[j], slices[j]) && same(full[j], reversed[j]), "shot identity depends on partition or order");
        check(full[j].echo_count == 2 && full[j].echoes[0].distance_m != reseeded[j].echoes[0].distance_m,
              "range noise changes with seed");
    }
    check(full[0].echoes[0].distance_m != full[1].echoes[0].distance_m, "range noise changes with shot identity");
    LvResult sentinel{5678, 3, {}};
    options.reserved = 1;
    check(lv_trace_pulses(scene.get(), inputs.data(), 1, &options, &sentinel) == LV_BAD_ARGUMENT &&
          sentinel.flags == 5678 && sentinel.echo_count == 3, "invalid options do not write results");
    options.reserved = 0;
    options.beam_half_angle_rad = std::numeric_limits<double>::quiet_NaN();
    check(lv_trace_pulses(scene.get(), inputs.data(), 1, &options, &sentinel) == LV_BAD_ARGUMENT, "reject invalid angle");
    options.beam_half_angle_rad = 0;
    const std::array<LvPulse, 2> malformed{{{{101, {}, {0, 1, 0}}, 111}, {{0, {}, {}}, 112}}};
    std::array<LvResult, 2> bad;
    check(lv_trace_pulses(scene.get(), malformed.data(), 2, &options, bad.data()) == LV_OK &&
          bad[0].flags == LV_RESULT_OUTSIDE_SNAPSHOT && bad[1].flags == LV_RESULT_BAD_RAY, "per-shot flags");

    Geometry stacked;
    for (uint32_t i = 1; i <= 18; ++i) stacked.panel(i, -2, 2, i, 0.1f, 0.9f);
    id = stacked.add(scene.get());
    snapshot(scene.get(), {{1, id, Identity, Identity}});
    auto many = pulse(scene.get());
    check(many.echo_count == LV_MAX_ECHOES && many.flags == (LV_RESULT_ECHO_LIMIT | LV_RESULT_CONTACT_LIMIT),
          "return and contact capacity flags");
    options = Receiver;
    options.return_mode = LV_PULSE_FIRST;
    check(pulse(scene.get(), options).flags == LV_RESULT_CONTACT_LIMIT,
          "intentional selection does not report echo overflow");
    std::cout << "PASS footprint: opaque edge and power partition, seeded replay, parallel batches, capacity flags\n";
}

double ms(Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

struct TraceSample {
    double time_ms;
    uint32_t detected;
};

template<class Input, class Options, class Trace>
TraceSample time_trace(const LvScene* scene, const std::vector<Input>& in, uint32_t count,
                       const Options& options, std::vector<LvResult>& out, Trace trace) {
    constexpr uint32_t Lanes = 4;
    std::array<int32_t, Lanes> status;
    std::array<std::jthread, Lanes - 1> workers;
    auto lane = [&](uint32_t i) {
        uint32_t first = i * count / Lanes, last = (i + 1) * count / Lanes;
        status[i] = trace(scene, in.data() + first, last - first, &options, out.data() + first);
    };
    auto start = Clock::now();
    for (uint32_t i = 0; i < Lanes - 1; ++i) workers[i] = std::jthread(lane, i);
    lane(Lanes - 1);
    for (auto& worker : workers) worker.join();
    double time = ms(start);
    check(std::all_of(status.begin(), status.end(), [](int32_t code) { return code == LV_OK; }), "parallel trace status");
    uint32_t detected = 0;
    for (uint32_t i = 0; i < count; ++i) {
        check((out[i].flags & (LV_RESULT_BAD_RAY | LV_RESULT_OUTSIDE_SNAPSHOT)) == 0, "benchmark shot valid");
        detected += out[i].echo_count != 0;
    }
    return {time, detected};
}

void benchmark() {
    constexpr int Frames = 120, Warmup = 12;
    constexpr uint64_t Epoch = 3600ull * 1000000000ull, Duration = 1000000000 / 60;
    Scene scene{lv_create(), lv_destroy};
    check(bool(scene), "scene allocation");
    Geometry ground, car;
    for (int y = -64; y < 64; ++y)
        for (int x = -64; x < 64; ++x)
            ground.quad({x * 1.5, y * 1.5, -2.1}, {(x + 1) * 1.5, y * 1.5, -2.1},
                        {(x + 1) * 1.5, (y + 1) * 1.5, -2.1}, {x * 1.5, (y + 1) * 1.5, -2.1}, 81, 0.12f);
    car.box({-0.96, -2.1, -2.0}, {0.96, 2.1, -0.45}, 10, 82);
    uint32_t road = ground.add(scene.get()), shared = car.add(scene.get());
    std::vector<LvInstance> items{{0, road, Identity, Identity}};
    for (int y = -9; y < 9; ++y)
        for (int x = -9; x < 9; ++x) {
            auto parked = pose(x * 7.0 + (x < 0 ? -3.0 : 3.0), y * 5.5 + 4.0, 0, (x + y) * 0.12);
            items.push_back({static_cast<uint32_t>(items.size()), shared, parked, parked});
        }
    constexpr uint32_t Moving = 8;
    uint32_t first_dynamic = static_cast<uint32_t>(items.size());
    for (uint32_t i = 0; i < Moving; ++i) {
        uint32_t id = car.add(scene.get());
        items.push_back({first_dynamic + i, id, Identity, Identity});
    }
    auto object = [](uint32_t i, int frame) {
        return pose(2.6 * std::sin(0.046 * frame + i), 2.6 * i + 1.9 * std::sin(0.029 * frame + i), 0,
                    0.15 * std::cos(0.056 * frame + i));
    };
    auto scanner = [](int tick) { return pose(0.38 * std::sin(tick * 0.055), -14 + 0.15 * tick, 0, 0.024 * std::sin(tick * 0.07)); };
    for (uint32_t i = 0; i < Moving; ++i) {
        items[first_dynamic + i].start = object(i, 0);
        items[first_dynamic + i].end = object(i, 1);
    }
    snapshot(scene.get(), items, Epoch, Epoch + Duration);
    std::array<std::vector<LvVec3>, Moving> first, last;
    for (uint32_t i = 0; i < Moving; ++i) {
        first[i].resize(car.vertices.size());
        last[i].resize(car.vertices.size());
    }
    auto deform = [&](std::vector<LvVec3>& output, uint32_t i, int frame) {
        double crush = std::sin(0.070 * frame + i) * 0.18, twist = std::cos(0.05 * frame + i) * 0.10;
        for (size_t j = 0; j < output.size(); ++j) {
            LvVec3 p = car.vertices[j];
            output[j] = {p.x + twist * p.z, p.y + crush * p.x * p.y, p.z + twist * p.y * p.x};
        }
    };
    constexpr uint32_t MaxShots = 5000;
    std::vector<LvShot> shots(MaxShots);
    std::vector<LvRay> rays(MaxShots);
    std::vector<LvPulse> pulses(MaxShots);
    std::vector<LvResult> output(MaxShots);
    LvPulseOptics options = Receiver;
    options.range_resolution_m = 0.05;
    options.extinction_per_m = 0.001;
    options.range_noise_sigma_m = 0.005;
    LvPulseOptics beam = options;
    beam.beam_half_angle_rad = 0.0015;

    std::ofstream csv("maturation.csv");
    check(bool(csv), "open benchmark CSV");
    csv << "frame,shots,input_vertices_ms,mesh_refit_ms,pose_refit_ms,sensor_ms,legacy_ms,pinhole_ms,beam_ms,"
           "legacy_total_ms,pinhole_total_ms,beam_total_ms,legacy_detected,pinhole_detected,beam_detected\n";
    csv << std::fixed << std::setprecision(6);
    constexpr std::array<std::string_view, 10> Metrics{
        "input_vertices", "mesh_refit", "pose_refit", "sensor", "legacy", "pinhole", "beam",
        "legacy_total", "pinhole_total", "beam_total"};
    std::array<std::vector<double>, Metrics.size()> samples;
    uint64_t shot_total = 0;
    for (int frame = 0; frame < Warmup + Frames; ++frame) {
        uint64_t begin = Epoch + frame * 1000000000ull / 60, end = Epoch + (frame + 1) * 1000000000ull / 60;
        auto clock = Clock::now();
        for (uint32_t i = 0; i < Moving; ++i) {
            deform(first[i], i, frame);
            deform(last[i], i, frame + 1);
        }
        double input_time = ms(clock);
        clock = Clock::now();
        for (uint32_t i = 0; i < Moving; ++i)
            check(update(scene.get(), items[first_dynamic + i].mesh_id, first[i], last[i], begin, end) == LV_OK,
                  "benchmark deformation");
        double mesh_time = ms(clock);
        clock = Clock::now();
        for (uint32_t i = 0; i < Moving; ++i) {
            items[first_dynamic + i].start = object(i, frame);
            items[first_dynamic + i].end = object(i, frame + 1);
        }
        check(lv_refit_snapshot(scene.get(), begin, end, items.data(), static_cast<uint32_t>(items.size())) == LV_OK,
              "benchmark pose refit");
        double pose_time = ms(clock);
        clock = Clock::now();
        uint64_t n;
        check(lv_vlp16_schedule(begin, end, shots.data(), MaxShots, &n) == LV_OK && n > 4700 && n < 4900,
              "benchmark schedule");
        uint32_t count = static_cast<uint32_t>(n);
        auto start = scanner(frame), finish = scanner(frame + 1);
        check(lv_sensor_rays(shots.data(), count, begin, end, &start, &finish, rays.data()) == LV_OK, "scanner rays");
        for (uint32_t i = 0; i < count; ++i) pulses[i] = {rays[i], shots[i].shot_id};
        double sensor_time = ms(clock);
        std::array<TraceSample, 3> trace;
        for (int j = 0; j < 3; ++j) {
            int mode = (j + frame) % 3;
            if (mode == 0) trace[0] = time_trace(scene.get(), rays, count, Gates, output, lv_trace);
            else trace[mode] = time_trace(scene.get(), pulses, count, mode == 1 ? options : beam, output, lv_trace_pulses);
        }
        if (frame < Warmup) continue;
        shot_total += count;
        double common = input_time + mesh_time + pose_time + sensor_time;
        std::array values{input_time, mesh_time, pose_time, sensor_time, trace[0].time_ms, trace[1].time_ms, trace[2].time_ms,
                          common + trace[0].time_ms, common + trace[1].time_ms, common + trace[2].time_ms};
        csv << frame - Warmup << ',' << count;
        for (size_t j = 0; j < values.size(); ++j) {
            csv << ',' << values[j];
            samples[j].push_back(values[j]);
        }
        for (auto run : trace) csv << ',' << run.detected;
        csv << '\n';
    }
    auto triangles = ground.triangles.size() + (items.size() - 1) * car.triangles.size();
    std::cout << "BENCH: " << Frames << " frames, " << Warmup << " warm-up, four trace lanes, "
              << shot_total << " scheduled shots per mode, " << items.size() << " instances, "
              << triangles << " instanced triangles, " << Moving << " independently deforming meshes with "
              << Moving * car.triangles.size() << " triangles total\n";
    std::cout << std::fixed << std::setprecision(3);
    for (size_t j = 0; j < samples.size(); ++j) {
        auto& data = samples[j];
        std::sort(data.begin(), data.end());
        std::cout << Metrics[j] << " p50/p95/p99 ms " << data[data.size() / 2] << ' '
                  << data[(95 * data.size() + 99) / 100 - 1] << ' ' << data[(99 * data.size() + 99) / 100 - 1] << '\n';
    }
    check(bool(csv), "write benchmark CSV");
}

}  // namespace

int main(int argc, char** argv) {
    try {
        test_registration_radius();
        test_slab_directions();
        test_refits();
        test_deformed_geometry();
        test_against_rebuild();
        test_receiver();
        test_footprint_and_identity();
        if (argc == 2 && std::string_view(argv[1]) == "--bench") benchmark();
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FAIL " << e.what() << '\n';
        return 1;
    }
}
