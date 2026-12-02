// Counter-expertise harness (Claude, 2026-12-01). Records, without asserting any expected echo
// count, how the output of lv_trace / lv_trace_pulses varies with the visit order of contacts.
// A mesh of <= 8 triangles is a single BVH leaf: its input order IS the visit order.
// Usage: OrderAudit.exe OUT.csv
#include "lidar_lab.h"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <numeric>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
constexpr LvPose fixed{{0, 0, 0}, {0, 0, 0, 1}};
constexpr LvOptics gates{.01, 10, 0};
constexpr LvRay ray{1, {0, 0, 0}, {0, 1, 0}};
constexpr LvPulse pulse{ray, 17};
constexpr LvPulseOptics narrow{gates, 0, 0, 0, 1, 0, 0, LV_PULSE_ALL, 0};
constexpr LvPulseOptics wide{gates, 0.002, 0, 0, 1, 0, 0, LV_PULSE_ALL, 0};

struct Layer {
    double depth, tilt, x;
    uint32_t surface;
    float refl, trans;
    double z = 0;
};

uint64_t fnv(const void* p, size_t n, uint64_t h) {
    auto b = static_cast<const unsigned char*>(p);
    for (size_t i = 0; i < n; ++i) h = (h ^ b[i]) * 1099511628211ull;
    return h;
}

uint64_t sig(const LvResult& r) {
    uint64_t h = 1469598103934665603ull;
    h = fnv(&r.flags, 4, h);
    h = fnv(&r.echo_count, 4, h);
    for (uint32_t j = 0; j < r.echo_count; ++j) {
        const auto& e = r.echoes[j];
        h = fnv(&e.distance_m, 8, h);
        h = fnv(&e.signal, 8, h);
        h = fnv(&e.instance_id, 4, h);
        h = fnv(&e.surface_id, 4, h);
    }
    return h;
}

struct Out {
    LvResult r[3];
};

Out trace(const std::vector<Layer>& L, const std::vector<uint32_t>& order) {
    std::vector<LvVec3> v(3 * L.size());
    for (size_t i = 0; i < L.size(); ++i) {
        const auto& l = L[i];
        v[3 * i] = {l.x - 1, l.depth - l.tilt, l.z - 1};
        v[3 * i + 1] = {l.x + 1, l.depth + l.tilt, l.z - 1};
        v[3 * i + 2] = {l.x, l.depth, l.z + 1};
    }
    std::vector<LvTriangle> t(order.size());
    for (size_t j = 0; j < order.size(); ++j) {
        uint32_t i = 3 * order[j];
        t[j] = {i, i + 1, i + 2, L[order[j]].surface, L[order[j]].refl, L[order[j]].trans};
    }
    std::unique_ptr<LvScene, decltype(&lv_destroy)> scene(lv_create(), lv_destroy);
    uint32_t id = UINT32_MAX;
    if (!scene || lv_add_mesh(scene.get(), v.data(), uint32_t(v.size()), t.data(), uint32_t(t.size()), &id) != LV_OK)
        throw std::runtime_error("mesh");
    const LvInstance inst{42, id, fixed, fixed};
    Out o{};
    if (lv_set_snapshot(scene.get(), 0, 2, &inst, 1) != LV_OK || lv_trace(scene.get(), &ray, 1, &gates, &o.r[0]) != LV_OK ||
        lv_trace_pulses(scene.get(), &pulse, 1, &narrow, &o.r[1]) != LV_OK ||
        lv_trace_pulses(scene.get(), &pulse, 1, &wide, &o.r[2]) != LV_OK)
        throw std::runtime_error("trace");
    return o;
}

std::string describe(const LvResult& r) {
    std::ostringstream s;
    s << std::setprecision(17) << "f" << r.flags << "|n" << r.echo_count;
    for (uint32_t j = 0; j < r.echo_count; ++j)
        s << "|" << r.echoes[j].distance_m << "@" << r.echoes[j].surface_id << ":" << r.echoes[j].signal;
    return s.str();
}

const char* API[3] = {"ray", "pulse_narrow", "pulse_wide"};

// For a set of visit orders, emit one row per API: distinct outputs, orders differing from the
// front-to-back order (orders[0]), echo-count range, and the front-to-back output itself.
void study(std::ostream& out, const std::string& exp, uint32_t seed, const std::string& regime,
           const std::vector<Layer>& L, const std::vector<std::vector<uint32_t>>& orders) {
    std::vector<Out> outs;
    outs.reserve(orders.size());
    for (const auto& o : orders) outs.push_back(trace(L, o));
    for (int a = 0; a < 3; ++a) {
        std::set<uint64_t> distinct;
        uint32_t differ = 0, cmin = 99, cmax = 0;
        const uint64_t fb = sig(outs[0].r[a]);
        for (const auto& o : outs) {
            uint64_t s = sig(o.r[a]);
            distinct.insert(s);
            differ += s != fb;
            cmin = std::min(cmin, o.r[a].echo_count);
            cmax = std::max(cmax, o.r[a].echo_count);
        }
        out << exp << ',' << seed << ',' << regime << ',' << L.size() << ',' << orders.size() << ',' << API[a] << ','
            << distinct.size() << ',' << differ << ',' << cmin << ',' << cmax << ',' << describe(outs[0].r[a]) << '\n';
    }
}

std::vector<std::vector<uint32_t>> all_orders(uint32_t n) {
    std::vector<uint32_t> p(n);
    std::iota(p.begin(), p.end(), 0u);
    std::vector<std::vector<uint32_t>> r;
    do r.push_back(p);
    while (std::next_permutation(p.begin(), p.end()));
    return r;
}

std::vector<std::vector<uint32_t>> random_orders(uint32_t n, uint32_t count, std::mt19937& rng) {
    std::vector<std::vector<uint32_t>> r;
    std::vector<uint32_t> p(n);
    std::iota(p.begin(), p.end(), 0u);
    r.push_back(p);
    for (uint32_t i = 1; i < count; ++i) {
        std::shuffle(p.begin(), p.end(), rng);
        r.push_back(p);
    }
    return r;
}

// A: single leaf, exhaustive permutations, contacts sorted front-to-back in index order.
void exp_permutations(std::ostream& out) {
    for (uint32_t seed = 0; seed < 1200; ++seed) {
        std::mt19937 rng(1000003u * seed + 7);
        const uint32_t k = 3 + seed % 4;
        const uint32_t regime = (seed / 4) % 3;
        std::uniform_real_distribution<double> gap(0, 1.5);
        std::vector<Layer> L;
        double off = 0;
        for (uint32_t i = 0; i < k; ++i) {
            Layer l{2 + off * 1e-6, 0, 0, 7, .4f, .5f};
            if (regime == 1) {
                l.surface = rng() % 10 < 7 ? 7 : 8;
                const uint32_t tr = rng() % 10;
                l.trans = tr == 0 ? 0.f : tr < 4 ? .3f : .5f;
                l.refl = rng() % 2 ? .4f : .2f;
                l.tilt = rng() % 2 ? .3 : 0;
            }
            L.push_back(l);
            if (regime == 2) off += (rng() % 3 == 0) ? 0.0 : 1e4;  // exact duplicates or >= 1 cm apart
            else off += std::round(gap(rng) * 100) / 100;      // 0.01 um quantum
        }
        static const char* names[3] = {"micro_same_surface", "micro_mixed_materials", "duplicates_or_cm"};
        study(out, "A_permutations", seed, names[regime], L, all_orders(k));
    }
}

// B: Codex nine-triangle witness geometry, 24 visit orders per seed via input permutations (multi-leaf).
void exp_trees(std::ostream& out) {
    for (uint32_t seed = 0; seed < 256; ++seed) {
        std::mt19937 rng(seed);
        std::vector<Layer> L;
        // replicate Codex geometry generation exactly (rng draws in the same order)
        std::vector<uint32_t> order(9);
        std::iota(order.begin(), order.end(), 0u);
        for (size_t i = order.size() - 1; i > 0; --i) std::swap(order[i], order[rng() % (i + 1)]);
        for (uint32_t i = 0; i < 9; ++i) {
            double x = 0, y = 2. + i * .75e-6, z = 0;
            if (i >= 3) {
                x = 3. + rng() % 15;
                if (rng() % 2) x = -x;
                y = 1.5 + .1 * (rng() % 19);
                z = .2 * (static_cast<int>(rng() % 13) - 6);
            }
            L.push_back({y, 0, x, 7, .4f, .5f, z});
        }
        std::mt19937 shuffle_rng(seed + 99991);
        auto orders = random_orders(9, 24, shuffle_rng);
        orders.insert(orders.begin() + 1, order);  // Codex input order as second entry
        study(out, "B_trees", seed, "codex_nine", L, orders);
    }
}

// C: collector saturation (LV_MAX_CONTACTS = 16) with near-duplicates and padding, multi-leaf trees.
void exp_saturation(std::ostream& out) {
    for (uint32_t seed = 0; seed < 64; ++seed) {
        std::mt19937 rng(77u + seed);
        std::vector<Layer> L;
        const uint32_t layers = 15 + seed % 6;  // 15..20 distinct surfaces
        for (uint32_t m = 0; m < layers; ++m) L.push_back({2 + .01 * m, 0, 0, 100 + m, .4f, .9f});
        for (uint32_t d = 0; d < 4; ++d) {
            uint32_t m = rng() % layers;
            L.push_back({2 + .01 * m + (rng() % 2 ? .5e-6 : 0.9e-6), 0, 0, 100 + m, .4f, .9f});
        }
        for (uint32_t p = 0; p < 4; ++p) L.push_back({1.5 + .1 * (rng() % 19), 0, (rng() % 2 ? 1. : -1.) * (3. + rng() % 15), 7, .4f, .5f});
        std::sort(L.begin(), L.end(), [](const Layer& a, const Layer& b) { return a.depth < b.depth; });
        study(out, "C_saturation", seed, "layers_" + std::to_string(layers), L, random_orders(uint32_t(L.size()), 24, rng));
    }
}
}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    try {
        std::ofstream out(argv[1]);
        out.exceptions(std::ios::badbit | std::ios::failbit);
        out << "experiment,seed,regime,triangles,orders,api,distinct_outputs,orders_differing_from_front_to_back,"
               "min_echoes,max_echoes,front_to_back_output\n";
        exp_permutations(out);
        exp_trees(out);
        exp_saturation(out);
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
