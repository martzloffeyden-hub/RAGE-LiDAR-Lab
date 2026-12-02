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
#include <string>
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
LvVec3 cross(LvVec3 a, LvVec3 b) { return {a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x}; }
// Same convention as the kernel: world = position + rotate(rotation, local).
LvVec3 rotate(LvQuat q, LvVec3 v) {
    const LvVec3 axis{q.x, q.y, q.z};
    const LvVec3 t = cross(axis, v) * 2.0;
    return v + t * q.w + cross(axis, t);
}
LvQuat conjugate(LvQuat q) { return {-q.x, -q.y, -q.z, q.w}; }
LvQuat generic_rotation() {
    const double s = std::sin(.35) / std::sqrt(14.0), w = std::cos(.35);
    const double norm = std::sqrt(14 * s * s + w * w);
    return {s / norm, 2 * s / norm, 3 * s / norm, w / norm};
}
constexpr uint32_t SweepRays = 256;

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

    // Store every vertex from `first` on as a float32 export would.
    void round_from(size_t first) {
        for (size_t i = first; i < vertices.size(); ++i) {
            auto& p = vertices[i];
            p = {static_cast<double>(static_cast<float>(p.x)), static_cast<double>(static_cast<float>(p.y)),
                 static_cast<double>(static_cast<float>(p.z))};
        }
    }

    void flip() {
        std::reverse(faces.begin(), faces.end());
        for (auto& f : faces) std::swap(f.i0, f.i2);
    }

    uint32_t register_at(LvScene* scene) const {
        uint32_t id{};
        check(lv_add_mesh(scene, vertices.data(), static_cast<uint32_t>(vertices.size()),
                         faces.data(), static_cast<uint32_t>(faces.size()), &id) == LV_OK,
              "mesh registration");
        return id;
    }
};

Scene build(std::string_view kind, LvVec3 center, bool reverse, double shift = 0) {
    Mesh mesh, second, third;
    // Lattice translation: world_plane.inc can rebase it exactly. `offgrid` cannot.
    LvPose shifted{{0x1.000004p-2, -0x1.000008p-2, 0x1.00001p-2}, {0, 0, 0, 1}}, offgrid = shifted;
    offgrid.position.x += 0x1p-28;
    LvPose pose2 = Identity, pose3 = Identity;
    bool flip_all = false;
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
    } else if (kind == "sweep") {
        // Two distinct parallel layers separated by `shift` along x (normal gap 34/sqrt(5525) * shift).
        mesh.patch(center, -2, -2, 4, 4, 10);
        mesh.patch(center + LvVec3{shift, 0, 0}, -2, -2, 4, 4, 11);
    } else if (kind == "f32_overlap") {
        // A coplanar overlap whose second copy was stored with float32 vertices.
        mesh.patch(center, -2, -2, 4, 4, 10);
        const size_t first = mesh.vertices.size();
        mesh.patch(center, -14.7, -10.3, 28.1, 20.9, 11);
        mesh.round_from(first);
    } else {
        mesh.patch(center, -1, -1, 2, 2, 10);
        if (kind == "overlap") {
            mesh.patch(center, -.75, -.5, 1.5, 1, 11);
        } else if (kind == "near") {
            mesh.patch(center + LvVec3{0x1p-22, 0, 0}, -1, -1, 2, 2, 11);
        } else if (kind == "rebased" || kind == "offgrid_rebase") {
            // Both patches have the same world plane, with independently evaluated local rays.
            pose2 = kind == "rebased" ? shifted : offgrid;
            second.patch(center - pose2.position, -.75, -.5, 1.5, 1, 11);
        } else if (kind == "mixed") {
            // Three copies of one plane: identity, lattice-compatible and lattice-incompatible poses.
            pose2 = shifted;
            pose3 = offgrid;
            second.patch(center - shifted.position, -.75, -.5, 1.5, 1, 11);
            third.patch(center - offgrid.position, -.625, -.375, 1.25, .75, 12);
            flip_all = true;
        } else if (kind == "rotated" || kind == "rotated180") {
            pose2 = {center, kind == "rotated" ? generic_rotation() : LvQuat{0, 0, 1, 0}};
            Mesh world;
            world.patch(center, -.75, -.5, 1.5, 1, 11);
            second = world;
            for (auto& p : second.vertices) p = rotate(conjugate(pose2.rotation), p - center);
            flip_all = true;
        } else {
            check(false, "unknown fixture");
        }
    }
    mesh.quad(center + LvVec3{2, -8, -8}, {0, 16, 0}, {0, 0, 16}, Screen, 0);
    if (reverse) {
        mesh.flip();
        if (flip_all) {
            second.flip();
            third.flip();
        }
    }
    Scene scene(lv_create(), lv_destroy);
    check(bool(scene), "scene allocation");
    std::array<LvInstance, 3> obj{};
    uint32_t used = 0;
    obj[used++] = {9, mesh.register_at(scene.get()), Identity, Identity};
    if (!second.faces.empty()) obj[used++] = {19, second.register_at(scene.get()), pose2, pose2};
    if (!third.faces.empty()) obj[used++] = {29, third.register_at(scene.get()), pose3, pose3};
    if (reverse) std::reverse(obj.begin(), obj.begin() + used);
    check(lv_set_snapshot(scene.get(), 0, 2, obj.data(), used) == LV_OK, "publish geometry");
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

void emit(std::ostream& out, std::string_view kind, double offset, double range, bool reverse, const LvScene* scene,
          const std::vector<LvRay>& rays, const std::vector<LvPulse>& pulses, uint32_t count) {
    std::vector<LvResult> results(count);
    for (const bool pulse : {false, true}) {
        if (pulse)
            check(lv_trace_pulses(scene, pulses.data(), count, &Pulse, results.data()) == LV_OK, "trace pulse");
        else
            check(lv_trace(scene, rays.data(), count, &Gates, results.data()) == LV_OK, "trace ray");
        for (unsigned i = 0; i < count; ++i) {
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

void study(std::ostream& out) {
    out << "fixture,offset,nominal,index,order,mode,ox,oy,oz,dx,dy,dz,flags,front_count,front_range,"
           "last_front_range,screen_range,screen_power\n" << std::setprecision(17);
    for (const double offset : {0.0, 1e3, 1e6}) for (const double range : {.75, 1e3}) {
        const LvVec3 center{offset, -offset, .5 * offset};
        const auto rays = rays_for(center, range);
        std::vector<LvPulse> pulses;
        for (unsigned i = 0; i < rays.size(); ++i) pulses.push_back({rays[i], i + 1});
        const auto count = static_cast<uint32_t>(rays.size());
        for (const std::string_view kind : {"tee", "split", "overlap", "near", "rebased", "offgrid_rebase",
                                            "mixed", "rotated", "rotated180", "f32_overlap"})
            for (const bool reverse : {false, true}) {
                const auto scene = build(kind, center, reverse);
                emit(out, kind, offset, range, reverse, scene.get(), rays, pulses, count);
            }
        // Distinct-layer counterexample: separation 2^-k along x, one ordering.
        for (int k = 3; k <= 44; ++k) {
            const std::string name = (k < 10 ? "sweep0" : "sweep") + std::to_string(k);
            const auto scene = build("sweep", center, false, std::ldexp(1.0, -k));
            emit(out, name, offset, range, false, scene.get(), rays, pulses, SweepRays);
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
