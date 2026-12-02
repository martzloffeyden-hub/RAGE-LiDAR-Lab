#include "lidar_lab.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <random>
#include <stdexcept>
#include <string_view>
#include <vector>

namespace {

constexpr LvVec3 U{.25, .03125, .125}, V{.03125, .25, -.0625};
constexpr LvPose Identity{{}, {0, 0, 0, 1}};
constexpr LvOptics Gates{.01, 2e6, 0};
constexpr LvPulseOptics Pulse{Gates, 0, 1e-7, 0, 1, 0, 17, LV_PULSE_ALL, 0};
constexpr uint32_t Screen = 100;
using Scene = std::unique_ptr<LvScene, decltype(&lv_destroy)>;

LvVec3 operator+(LvVec3 a, LvVec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
LvVec3 operator-(LvVec3 a, LvVec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
LvVec3 operator*(LvVec3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
LvVec3 unit(LvVec3 a) { return a * (1 / std::sqrt(a.x*a.x + a.y*a.y + a.z*a.z)); }

void check(bool pass, const char* message) {
    if (!pass) throw std::runtime_error(message);
}

struct Mesh {
    std::vector<LvVec3> vertices;
    std::vector<LvTriangle> faces;

    void quad(LvVec3 corner, LvVec3 u, LvVec3 v, uint32_t surface, float transmission) {
        const auto i = static_cast<uint32_t>(vertices.size());
        vertices.insert(vertices.end(), {corner, corner + u, corner + u + v, corner + v});
        faces.push_back({i, i + 1, i + 2, surface, .5f, transmission});
        faces.push_back({i, i + 2, i + 3, surface, .5f, transmission});
    }

    void patch(LvVec3 center, double u, double v, double width, double height, uint32_t surface) {
        quad(center + U*u + V*v, U*width, V*height, surface, .5f);
    }

    uint32_t register_at(LvScene* scene) const {
        uint32_t id{};
        check(lv_add_mesh(scene, vertices.data(), static_cast<uint32_t>(vertices.size()),
                         faces.data(), static_cast<uint32_t>(faces.size()), &id) == LV_OK,
              "mesh registration");
        return id;
    }
};

Scene build(std::string_view kind, LvVec3 center, bool reverse) {
    Mesh mesh, separately_transformed;
    LvPose shifted = Identity;
    if (kind == "tee" || kind == "split") {
        mesh.patch(center, -1, -1, 1, 2, 10);
        if (kind == "split") {
            // Only the face incident to the long edge is split, through the existing T vertex.
            const auto middle = static_cast<uint32_t>(mesh.vertices.size());
            mesh.vertices.push_back(center);
            auto upper = mesh.faces.front();
            mesh.faces.front().i2 = middle;
            upper.i1 = middle;
            mesh.faces.push_back(upper);
        }
        mesh.patch(center, 0, -1, 1, 1, 11);
        mesh.patch(center, 0, 0, 1, 1, 12);
    } else {
        mesh.patch(center, -1, -1, 2, 2, 10);
        if (kind == "overlap") {
            mesh.patch(center, -.75, -.5, 1.5, 1, 11);
        } else if (kind == "near") {
            mesh.patch(center + LvVec3{0x1p-22, 0, 0}, -1, -1, 2, 2, 11);
        } else if (kind == "rebased" || kind == "offgrid_rebase") {
            // Both patches have the same world plane, with independently evaluated local rays.
            shifted.position = {0x1.000004p-2, -0x1.000008p-2, 0x1.00001p-2};
            if (kind == "offgrid_rebase") shifted.position.x += 0x1p-28;
            separately_transformed.patch(center - shifted.position, -.75, -.5, 1.5, 1, 11);
        } else {
            check(false, "unknown fixture");
        }
    }
    mesh.quad(center + LvVec3{2, -8, -8}, {0, 16, 0}, {0, 0, 16}, Screen, 0);
    if (reverse) {
        std::reverse(mesh.faces.begin(), mesh.faces.end());
        for (auto& f : mesh.faces) std::swap(f.i0, f.i2);
    }
    Scene scene(lv_create(), lv_destroy);
    check(bool(scene), "scene allocation");
    const uint32_t primary = mesh.register_at(scene.get());
    std::array<LvInstance, 2> obj{{{9, primary, Identity, Identity}, {}}};
    if (!separately_transformed.faces.empty()) {
        obj[1] = {19, separately_transformed.register_at(scene.get()), shifted, shifted};
        if (reverse) std::swap(obj[0], obj[1]);
    }
    check(lv_set_snapshot(scene.get(), 0, 2, obj.data(), separately_transformed.faces.empty() ? 1 : 2) == LV_OK,
          "publish geometry");
    return scene;
}

std::vector<LvRay> rays_for(LvVec3 center, double range) {
    std::mt19937_64 random(6517011);
    std::vector<LvRay> rays;
    for (unsigned i = 0; i < 2048; ++i) {
        const double side = static_cast<double>(static_cast<int>(random() % 513) - 256) / 1024;
        const double twist = static_cast<double>(static_cast<int>(random() % 401) - 200) / 512;
        const double incidence = std::ldexp(1.0, -static_cast<int>((i / 9) % 17));
        const double u = (i % 3 == 0 ? 0.0 : (i % 3 == 1 ? -1.0 : 1.0)) *
                         (i % 4 == 0 ? .125 : 0x1p-27);
        const double v = i % 9 == 0 ? 0.0 : side;
        const LvVec3 point = center + U*u + V*v;
        const LvVec3 direction = i % 9 < 3 ? LvVec3{1, 0, 0} :
                                unit(U + V*twist + LvVec3{incidence, 0, 0});
        rays.push_back({1, point - direction*range, direction});
    }
    return rays;
}

void study(std::ostream& out) {
    out << "fixture,offset,nominal,index,order,mode,ox,oy,oz,dx,dy,dz,flags,front_count,front_range,"
           "last_front_range,screen_range,screen_power\n" << std::setprecision(17);
    for (const double offset : {0.0, 1e3, 1e6}) for (const double range : {.75, 1e3}) {
        const LvVec3 center{offset, -offset, .5 * offset};
        const auto rays = rays_for(center, range);
        std::vector<LvPulse> pulses;
        for (unsigned i = 0; i < rays.size(); ++i) pulses.push_back({rays[i], i + 1});
        for (const std::string_view kind : {"tee", "split", "overlap", "near", "rebased", "offgrid_rebase"}) {
            for (const bool reverse : {false, true}) {
                const auto scene = build(kind, center, reverse);
                std::vector<LvResult> results(rays.size());
                const auto count = static_cast<uint32_t>(rays.size());
                for (const bool pulse : {false, true}) {
                    if (pulse)
                        check(lv_trace_pulses(scene.get(), pulses.data(), count, &Pulse, results.data()) == LV_OK,
                              "trace pulse");
                    else
                        check(lv_trace(scene.get(), rays.data(), count, &Gates, results.data()) == LV_OK,
                              "trace ray");
                    for (unsigned i = 0; i < rays.size(); ++i) {
                        const auto& result = results[i];
                        const auto& ray = rays[i];
                        unsigned front_count = 0;
                        double front_range = 0, last_front_range = 0, screen_range = 0, screen_power = 0;
                        for (unsigned j = 0; j < result.echo_count; ++j) {
                            const auto& echo = result.echoes[j];
                            if (echo.surface_id == Screen) {
                                screen_range = echo.distance_m;
                                screen_power = echo.signal;
                            } else {
                                if (front_count++ == 0) front_range = echo.distance_m;
                                last_front_range = echo.distance_m;
                            }
                        }
                        out << kind << ',' << offset << ',' << range << ',' << i << ',' << reverse << ',' << pulse
                            << ',' << ray.origin.x << ',' << ray.origin.y << ',' << ray.origin.z
                            << ',' << ray.direction.x << ',' << ray.direction.y << ',' << ray.direction.z
                            << ',' << result.flags << ',' << front_count << ',' << front_range << ',' << last_front_range
                            << ',' << screen_range << ',' << screen_power << '\n';
                    }
                }
            }
        }
    }
}

} // namespace

int main(int argc, char** argv) {
    try {
        check(argc == 2, "usage: seam_probe output.csv");
        std::ofstream out(argv[1]);
        check(bool(out), "open output");
        study(out);
        out.flush();
        check(bool(out), "write output");
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
