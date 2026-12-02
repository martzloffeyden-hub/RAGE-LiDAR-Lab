#include "lidar_lab.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <numeric>
#include <random>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace {

constexpr LvPose identity{{}, {0, 0, 0, 1}};
constexpr LvOptics gates{0.01, 2e6, 0};
constexpr LvRay forward{1, {}, {1, 0, 0}};
using Scene = std::unique_ptr<LvScene, decltype(&lv_destroy)>;

void check(bool pass, const char* message) {
    if (!pass) throw std::runtime_error(message);
}

bool close(double a, double b, double tolerance = 2e-12) {
    return std::abs(a - b) <= tolerance * std::max({std::abs(a), std::abs(b), 1e-100});
}

bool same(const LvResult& a, const LvResult& b) {
    if (a.flags != b.flags || a.echo_count != b.echo_count) return false;
    for (uint32_t i = 0; i < a.echo_count; ++i) {
        const auto& x = a.echoes[i];
        const auto& y = b.echoes[i];
        if (x.distance_m != y.distance_m || x.signal != y.signal || x.instance_id != y.instance_id ||
            x.surface_id != y.surface_id || x.normal.x != y.normal.x || x.normal.y != y.normal.y ||
            x.normal.z != y.normal.z) return false;
    }
    return true;
}

struct Geometry {
    std::vector<LvVec3> vertices;
    std::vector<LvTriangle> facets;

    void sheet(double distance, uint32_t surface, float reflectance, float transmission,
               double side = 0, bool reverse = false) {
        const auto v = static_cast<uint32_t>(vertices.size());
        vertices.insert(vertices.end(), {{distance, side - 3, -3}, {distance, side + 3, -3}, {distance, side, 3}});
        facets.push_back({v, v + (reverse ? 2 : 1), v + (reverse ? 1 : 2), surface, reflectance, transmission});
    }

    Scene build(const std::vector<LvTriangle>& order = {}) const {
        Scene scene(lv_create(), lv_destroy);
        const auto& triangles = order.empty() ? facets : order;
        uint32_t mesh = 99;
        check(scene && lv_add_mesh(scene.get(), vertices.data(), static_cast<uint32_t>(vertices.size()),
                                  triangles.data(), static_cast<uint32_t>(triangles.size()), &mesh) == LV_OK,
              "geometry registration");
        const LvInstance obj{9, mesh, identity, identity};
        check(lv_set_snapshot(scene.get(), 0, 2, &obj, 1) == LV_OK, "publish geometry");
        return scene;
    }
};

LvResult trace(const Scene& scene, int mode, const LvRay& ray = forward, LvOptics aperture = gates) {
    LvResult result{};
    if (mode == 0) {
        check(lv_trace(scene.get(), &ray, 1, &aperture, &result) == LV_OK, "ray execution");
    } else {
        const LvPulse shot{ray, 20261201};
        const LvPulseOptics receiver{aperture, mode == 2 ? 0.00005 : 0.0, 1e-7, 0, 1, 0, 123, LV_PULSE_ALL, 0};
        check(lv_trace_pulses(scene.get(), &shot, 1, &receiver, &result) == LV_OK, "pulse execution");
    }
    return result;
}

void row(std::ostream& out, const char* study, int scene, int order, int mode, const LvResult& r) {
    out << study << ',' << scene << ',' << order << ',' << mode << ',' << r.flags << ',' << r.echo_count;
    for (uint32_t i = 0; i < LV_MAX_ECHOES; ++i) {
        const auto& e = r.echoes[i];
        out << ',' << e.distance_m << ',' << e.signal << ',' << e.instance_id << ',' << e.surface_id
            << ',' << e.normal.x << ',' << e.normal.y << ',' << e.normal.z;
    }
    out << '\n';
}

void interfaces(std::ostream& out, bool corrected) {
    // The oracle counts crossings of the actual sheets, before suppressing unresolved echoes.
    constexpr float reflectance = .4f, transmission = .5f;
    std::array<double, 4> gaps{0.25e-6, 0.75e-6, 1.25e-6, 1.75e-6};
    int differing = 0;
    for (int g = 0; g < static_cast<int>(gaps.size()); ++g) {
        Geometry geometry;
        double d[3]{2, 2 + gaps[g], 2 + 2 * gaps[g]};
        for (auto range : d) geometry.sheet(range, 7, reflectance, transmission);
        std::array<size_t, 3> order{0, 1, 2};
        std::array<LvResult, 3> reference{};
        int permutation = 0;
        do {
            std::vector<LvTriangle> facets;
            for (auto i : order) facets.push_back(geometry.facets[i]);
            const auto scene = geometry.build(facets);
            for (int mode = 0; mode < 3; ++mode) {
                const auto hit = trace(scene, mode);
                row(out, "sheets", g, permutation, mode, hit);
                if (permutation == 0) reference[mode] = hit;
                else if (!same(hit, reference[mode])) ++differing;
                if (!corrected) continue;
                const std::vector<int> representatives = g == 0 ? std::vector<int>{0} :
                    g == 1 ? std::vector<int>{0, 2} : std::vector<int>{0, 1, 2};
                check(hit.flags == 0 && hit.echo_count == representatives.size(), "number of unresolved sheet echoes");
                const double arm = std::tan(0.00005) * std::sqrt(5.0 / 8.0);
                const double cos_angle = 1.0 / std::sqrt(1.0 + arm * arm);
                const double amplitude = mode == 2 ? (1 + 4 * std::pow(cos_angle, 3)) / 5 : 1;
                for (uint32_t i = 0; i < hit.echo_count; ++i) {
                    const int layer = representatives[i];
                    check(close(hit.echoes[i].signal, amplitude * std::pow(0.25, layer) * reflectance /
                          (d[layer] * d[layer])), "two-way power across all layers");
                    check(std::abs(hit.echoes[i].distance_m - d[layer]) < 4e-9, "sheet range");
                }
            }
            ++permutation;
        } while (std::next_permutation(order.begin(), order.end()));
    }
    if (corrected) check(differing == 0, "sheet permutation invariance");

    Geometry priority;
    priority.sheet(2, 7, .4f, .5f);
    priority.sheet(2, 7, .6f, 0);
    priority.sheet(2, 7, .8f, 0, 0, true);
    priority.sheet(4, 8, .8f, 0);
    std::array<size_t, 4> order{0, 1, 2, 3};
    int permutation = 0;
    do {
        std::vector<LvTriangle> facets;
        for (auto i : order) facets.push_back(priority.facets[i]);
        const auto scene = priority.build(facets);
        for (int mode = 0; mode < 3; ++mode) {
            const auto hit = trace(scene, mode);
            row(out, "tie", 0, permutation, mode, hit);
            if (corrected)
                check(hit.flags == 0 && hit.echo_count == 1 && hit.echoes[0].normal.x == -1 &&
                      close(hit.echoes[0].signal, double(.8f) / 4, 1e-8), "coincident content priority");
        }
        ++permutation;
    } while (std::next_permutation(order.begin(), order.end()));

    std::mt19937_64 random(20261201);
    for (int witness = 0; witness < 256; ++witness) {
        Geometry geometry;
        for (int i = 0; i < 3; ++i) geometry.sheet(2 + 0.75e-6 * i, 7, .4f, .5f);
        for (int i = 0; i < 6; ++i)
            geometry.sheet(0.5 + double(random() % 6000) / 1000, 8 + i, .6f, 0,
                           (i % 2 == 0 ? 1 : -1) * (4 + double(random() % 6000) / 1000));
        auto facets = geometry.facets;
        std::array<LvResult, 3> reference;
        for (int permutation_index = 0; permutation_index < 8; ++permutation_index) {
            std::shuffle(facets.begin(), facets.end(), random);
            const auto scene = geometry.build(facets);
            for (int mode = 0; mode < 3; ++mode) {
                const auto hit = trace(scene, mode);
                if (permutation_index == 0) reference[mode] = hit;
                else if (corrected) check(same(hit, reference[mode]), "nine-facet BVH permutation invariance");
                row(out, "trees", witness, permutation_index, mode, hit);
            }
        }
    }
    std::cout << "sheet_api_output_differences_by_permutation=" << differing << '\n';
}

void capacities(std::ostream& out, bool corrected) {
    Geometry duplicates;
    for (int i = 0; i < 97; ++i) duplicates.sheet(2, 7, .4f, .5f, 0, i % 2 == 0);
    duplicates.sheet(3, 8, .5f, 0);
    const auto scene = duplicates.build();
    for (int mode = 0; mode < 3; ++mode) {
        const auto hit = trace(scene, mode);
        row(out, "duplicate-pile", 0, 0, mode, hit);
        if (corrected)
            check(hit.flags == 0 && hit.echo_count == 2 && close(hit.echoes[1].signal, .125 / 9, 1e-8),
                  "exact duplicate pile does not starve or attenuate the background");
    }

    Geometry layers;
    for (int i = 0; i < 40; ++i) layers.sheet(2 + i * .13e-6, 7, .4f, .5f);
    auto facets = layers.facets;
    std::array<LvResult, 3> reference;
    std::mt19937_64 random(1537);
    for (int i = 0; i < 24; ++i) {
        std::shuffle(facets.begin(), facets.end(), random);
        const auto dense = layers.build(facets);
        for (int mode = 0; mode < 3; ++mode) {
            const auto hit = trace(dense, mode);
            row(out, "physical-limit", 0, i, mode, hit);
            if (i == 0) reference[mode] = hit;
            if (corrected)
                check(hit.flags == LV_RESULT_CONTACT_LIMIT && hit.echo_count == 2 && same(hit, reference[mode]),
                      "physical budget and shortened prefix are canonical after saturation");
        }
    }
}

void across_instances(std::ostream& out, bool corrected) {
    Geometry near;
    near.sheet(2, 1, .2f, 0);
    auto scene = near.build();
    Geometry overlap;
    overlap.sheet(2, 2, .8f, 0);
    uint32_t id = 99;
    check(lv_add_mesh(scene.get(), overlap.vertices.data(), 3, overlap.facets.data(), 1, &id) == LV_OK,
          "overlapping instance");
    for (uint32_t swap = 0; swap < 2; ++swap) {
        LvInstance objects[] = {{10+swap, 0, identity, identity}, {11-swap, id, identity, identity}};
        for (int order = 0; order < 2; ++order) {
            check(lv_set_snapshot(scene.get(), 0, 2, objects, 2) == LV_OK, "publish overlapping instances");
            for (int mode = 0; mode < 3; ++mode) {
                const auto hit = trace(scene, mode);
                row(out, "instance-tie", swap, order, mode, hit);
                if (corrected)
                    check(hit.flags == 0 && hit.echo_count == 1 && hit.echoes[0].instance_id == 11-swap &&
                          hit.echoes[0].surface_id == 2 && close(hit.echoes[0].signal, double(.8f) / 4, 1e-8),
                          "coincident optical priority across instance IDs");
            }
            std::swap(objects[0], objects[1]);
        }
    }
}

LvVec3 add(LvVec3 a, LvVec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
LvVec3 sub(LvVec3 a, LvVec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
LvVec3 mul(LvVec3 v, double k) { return {v.x * k, v.y * k, v.z * k}; }
LvVec3 unit(LvVec3 v) { return mul(v, 1 / std::hypot(v.x, v.y, v.z)); }
LvVec3 cross(LvVec3 a, LvVec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

void edge_grid(std::ostream& out, bool corrected) {
    constexpr size_t count = 8192;
    std::mt19937_64 random(576321);
    int group = 0;
    for (double offset : {1., 1e3, 1e6}) for (double distance : {1., 1e3}) {
        const LvVec3 center{offset, -offset, .5 * offset};
        const LvVec3 a = {.125, .015625, .0625}, b = {.015625, .125, -.03125};
        const auto normal = cross(a, b);
        const auto n = unit(normal);
        const auto u = unit(a), v = unit(cross(n, u));
        Geometry geometry;
        geometry.vertices = {sub(sub(center, a), b), sub(add(center, a), b), add(add(center, a), b),
                             add(sub(center, a), b), center};
        geometry.facets = {{0, 1, 4, 10, .5f, .5f}, {1, 2, 4, 11, .5f, .5f},
                           {2, 3, 4, 12, .5f, .5f}, {3, 0, 4, 13, .5f, .5f}};
        const auto scene = geometry.build();
        std::vector<LvRay> rays;
        std::vector<double> ranges;
        for (size_t j = 0; j < count; ++j) {
            const double transverse = static_cast<double>(random() % 2048) / 2048 - .5;
            const auto target = j % 4 == 0 ? center : add(center, mul(add(a, b), transverse));
            const double angle = 6.283185307179586 * static_cast<double>(random() % (1 << 20)) / (1 << 20);
            const double cos_incidence = std::pow(10.0, -6.0 * static_cast<double>(j % 1024) / 1024);
            const auto tangent = add(mul(u, std::cos(angle)), mul(v, std::sin(angle)));
            const auto d = unit(add(tangent, mul(n, cos_incidence)));
            const auto origin = sub(target, mul(d, distance));
            const auto dot = [](long double x, long double y, long double z, LvVec3 w) {
                return x * w.x + y * w.y + z * w.z;
            };
            const long double t = dot(static_cast<long double>(center.x) - origin.x,
                                      static_cast<long double>(center.y) - origin.y,
                                      static_cast<long double>(center.z) - origin.z, normal) /
                                  dot(d.x, d.y, d.z, normal);
            // The analytic plane crossing is comfortably inside the quadrilateral for all cases.
            check(std::abs(t - distance) < .001L, "analytic range stays inside patch");
            rays.push_back({1, origin, d});
            ranges.push_back(static_cast<double>(t));
        }
        std::vector<LvResult> results(rays.size());
        check(lv_trace(scene.get(), rays.data(), static_cast<uint32_t>(rays.size()), &gates, results.data()) == LV_OK,
              "grid ray batch");
        size_t misses = 0, duplicate = 0;
        double max_error = 0;
        for (size_t j = 0; j < results.size(); ++j) {
            const auto& result = results[j];
            if (!result.echo_count) ++misses;
            else max_error = std::max(max_error, std::abs(result.echoes[0].distance_m - ranges[j]));
            if (result.echo_count > 1) ++duplicate;
        }
        std::cout << "grid offset=" << offset << " range=" << distance << " rays=" << count
                  << " misses=" << misses << " multiple=" << duplicate << " max_range_error_m=" << std::setprecision(9)
                  << max_error << '\n';
        LvResult measured{};
        measured.flags = static_cast<uint32_t>(misses);
        measured.echo_count = static_cast<uint32_t>(duplicate);
        measured.echoes[0].distance_m = max_error;
        row(out, "grid", group++, 0, 0, measured);
        if (corrected) check(misses == 0 && duplicate == 0 && max_error < 2e-5, "continuous coplanar grid");
    }
}

void moving_edges() {
    Geometry geometry;
    geometry.vertices = {{4,-1,-1}, {4,1,-1}, {4,1,1}, {4,-1,1}, {4,0,0}};
    geometry.facets = {{0,1,4,10,.5f,.5f}, {1,2,4,11,.5f,.5f},
                       {2,3,4,12,.5f,.5f}, {3,0,4,13,.5f,.5f}};
    const auto scene = geometry.build();
    auto endpoint = geometry.vertices;
    for (auto& vertex : endpoint) vertex.x += 4;
    check(lv_update_mesh_vertices(scene.get(), 0, geometry.vertices.data(), endpoint.data(),
          static_cast<uint32_t>(endpoint.size()), 0, 2) == LV_OK, "moving split plane");
    for (uint64_t t = 0; t < 3; ++t) for (double y : {-1., -.5, 0., .5, 1.}) {
        const LvRay ray{t, {0, y, y}, forward.direction};
        for (int mode = 0; mode < 2; ++mode) {
            const auto result = trace(scene, mode, ray);
            check(result.flags == 0 && result.echo_count == 1 &&
                  result.echoes[0].distance_m == 4 + 2 * t && close(result.echoes[0].signal,
                  .5 / ((4 + 2 * t) * (4 + 2 * t))), "edge or vertex owned once across deformation");
        }
    }
}

void folded_and_gated_edges() {
    Geometry geometry;
    geometry.vertices = {{5,0,-1}, {5,0,1}, {5,1,0}, {6,-1,0}};
    geometry.facets = {{0,1,2,10,.5f,.5f}, {1,0,3,11,.5f,.5f}};
    const auto scene = geometry.build();
    for (int mode = 0; mode < 2; ++mode) {
        for (double y : {-.5, 0., .5}) {
            const LvRay ray{1, {0, y, 0}, forward.direction};
            const auto result = trace(scene, mode, ray);
            check(result.flags == 0 && result.echo_count == 1 &&
                  std::abs(result.echoes[0].distance_m - (5 - std::min(y, 0.0))) < 1e-14,
                  "folded shared edge and two incident facets");
        }
        for (double edge_limit : {std::nextafter(5., 0.), 5., std::nextafter(5., 10.)}) {
            const auto far = trace(scene, mode, forward, LvOptics{0.01, edge_limit, 0});
            const auto near = trace(scene, mode, forward, LvOptics{edge_limit, 10, 0});
            check(far.flags == 0 && far.echo_count == (edge_limit >= 5 ? 1u : 0u) &&
                  near.flags == 0 && near.echo_count == (edge_limit <= 5 ? 1u : 0u),
                  "inclusive optical gates and adjacent binary64 numbers");
        }
    }
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 3) return 2;
    try {
        const bool corrected = std::string_view(argv[1]) == "corrected";
        std::ofstream out(argv[2]);
        out.exceptions(std::ios::badbit | std::ios::failbit);
        out << "study,scene,order,mode,flags,echo_count";
        for (uint32_t i = 0; i < LV_MAX_ECHOES; ++i)
            for (const char* field : {"distance", "power", "instance", "surface", "nx", "ny", "nz"})
                out << ',' << field << i;
        out << '\n' << std::setprecision(17);
        interfaces(out, corrected);
        capacities(out, corrected);
        across_instances(out, corrected);
        edge_grid(out, corrected);
        if (corrected) {
            moving_edges();
            folded_and_gated_edges();
            std::cout << "PASS interface, capacity, grid, fold and aperture controls\n";
        } else {
            std::cout << "RECORDED historical outcomes, without corrected-kernel assertions\n";
        }
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
