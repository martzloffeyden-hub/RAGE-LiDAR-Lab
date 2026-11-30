#include "../softbody/softbody.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

namespace {
constexpr double g = 9.81;
constexpr double axle_mass = 40, sprung_mass = 300;
constexpr double tire_k = 180000, spring_k = 18000;
constexpr double tire_c = 150, spring_c = 1800;
constexpr double tire_rest = .34, spring_rest = .60;
using State = std::array<double, 4>;

State derivative(const State& y) {
    const auto [axle, sprung, axle_v, sprung_v] = y;
    const double shock_n = -spring_k * (sprung - axle - spring_rest) -
                           spring_c * (sprung_v - axle_v);
    const double tire_n = -tire_k * (axle - tire_rest) - tire_c * axle_v;
    return {axle_v, sprung_v, (tire_n - shock_n) / axle_mass - g,
            shock_n / sprung_mass - g};
}

State advanced(const State& y, const State& velocity, double dt) {
    State result{};
    for (size_t i = 0; i < y.size(); ++i) result[i] = y[i] + velocity[i] * dt;
    return result;
}

void rk4(State& y, double dt) {
    const State a = derivative(y), b = derivative(advanced(y, a, .5 * dt));
    const State c = derivative(advanced(y, b, .5 * dt)), d = derivative(advanced(y, c, dt));
    for (size_t i = 0; i < y.size(); ++i)
        y[i] += dt / 6 * (a[i] + 2 * b[i] + 2 * c[i] + d[i]);
}

void ok(int result) {
    if (result != SB_OK) throw std::runtime_error("SoftBody ABI call failed");
}

State read(const SbCore* core) {
    SbNode nodes[3]{};
    ok(sb_copy_nodes(core, nodes, 3));
    return {nodes[1].position.z, nodes[2].position.z, nodes[1].velocity.z, nodes[2].velocity.z};
}

struct Metrics {
    double static_error, axle_rmse, sprung_rmse, peak_axle, peak_sprung;
};

Metrics trial(uint32_t hz, uint32_t iterations) {
    const SbNode nodes[] = {
        {{0, 0, 0}, {}, 0}, {{0, 0, tire_rest}, {}, axle_mass},
        {{0, 0, tire_rest + spring_rest}, {}, sprung_mass}
    };
    const SbBeam beams[] = {
        {0, 1, tire_k, tire_c, 0, 0, 0}, {1, 2, spring_k, spring_c, 0, 0, 0}
    };
    SbModel model{};
    model.nodes = nodes;
    model.node_count = 3;
    model.beams = beams;
    model.beam_count = 2;
    SbCore* raw = nullptr;
    ok(sb_create(&model, &raw));
    const std::unique_ptr<SbCore, decltype(&sb_destroy)> core(raw, &sb_destroy);
    const SbStepConfig config{1.0 / hz, {0, 0, -g}, 0, .25, iterations};
    SbStepStats stats{};
    for (uint32_t i = 0; i < hz * 8; ++i) ok(sb_step(core.get(), &config, &stats));
    const State rest = read(core.get());
    const double axle_equilibrium = tire_rest - (axle_mass + sprung_mass) * g / tire_k;
    const double sprung_equilibrium = axle_equilibrium + spring_rest - sprung_mass * g / spring_k;
    Metrics measured{};
    measured.static_error = std::max(std::abs(rest[0] - axle_equilibrium), std::abs(rest[1] - sprung_equilibrium));
    ok(sb_add_impulse(core.get(), 1, {0, 0, 80}));
    State reference = read(core.get()), check = reference;
    if (std::abs(reference[2] - rest[2] - 2.0) > 1e-10) throw std::runtime_error("impulse changed");
    for (uint32_t i = 0; i < 2 * hz; ++i) {
        for (int k = 0; k < 24; ++k) rk4(reference, config.dt / 24);
        for (int k = 0; k < 48; ++k) rk4(check, config.dt / 48);
        if (std::max(std::abs(reference[0] - check[0]), std::abs(reference[1] - check[1])) > 3e-8)
            throw std::runtime_error("reference failed grid convergence");
        ok(sb_step(core.get(), &config, &stats));
        const State actual = read(core.get());
        measured.axle_rmse += std::pow(actual[0] - reference[0], 2);
        measured.sprung_rmse += std::pow(actual[1] - reference[1], 2);
        measured.peak_axle = std::max(measured.peak_axle, std::abs(actual[0] - rest[0]));
        measured.peak_sprung = std::max(measured.peak_sprung, std::abs(actual[1] - rest[1]));
    }
    measured.axle_rmse = std::sqrt(measured.axle_rmse / (2 * hz));
    measured.sprung_rmse = std::sqrt(measured.sprung_rmse / (2 * hz));
    return measured;
}
}

int main() {
    std::cout << "hz,iterations,static_max_mm,axle_rmse_mm,sprung_rmse_mm,peak_axle_mm,peak_sprung_mm\n"
              << std::fixed << std::setprecision(6);
    try {
        for (uint32_t iterations : {1u, 4u, 12u}) {
            for (uint32_t hz : {60u, 120u, 240u, 480u}) {
                const Metrics m = trial(hz, iterations);
                if (!std::isfinite(m.axle_rmse) || !std::isfinite(m.sprung_rmse))
                    throw std::runtime_error("non-finite error");
                if (hz == 480 && iterations == 12 &&
                    (m.static_error > .0001 || m.axle_rmse > .001 || m.sprung_rmse > .001))
                    throw std::runtime_error("fine-grid suspension exceeded its error budget");
                std::cout << hz << ',' << iterations << ',' << 1000 * m.static_error << ','
                          << 1000 * m.axle_rmse << ',' << 1000 * m.sprung_rmse << ','
                          << 1000 * m.peak_axle << ',' << 1000 * m.peak_sprung << '\n';
            }
        }
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
