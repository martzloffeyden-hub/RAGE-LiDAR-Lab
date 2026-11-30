#include "lidar_lab.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <exception>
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

constexpr uint64_t Turn = 100000000;
constexpr LvPose Identity{{0, 0, 0}, {0, 0, 0, 1}};
constexpr LvOptics LabOptics{0.4, 100.0, 0.0};
using Clock = std::chrono::steady_clock;
using Scene = std::unique_ptr<LvScene, decltype(&lv_destroy)>;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

bool close(double actual, double expected, double tolerance = 1e-10) {
    return std::abs(actual - expected) <= tolerance;
}

LvPose pose(double x, double y, double z, double yaw = 0) {
    return {{x, y, z}, {0, 0, std::sin(yaw / 2), std::cos(yaw / 2)}};
}

LvPose fixture_pose(LvPose a, LvPose b, double t) {
    double yaw_a = 2 * std::atan2(a.rotation.z, a.rotation.w);
    double yaw_b = 2 * std::atan2(b.rotation.z, b.rotation.w);
    return pose(std::lerp(a.position.x, b.position.x, t), std::lerp(a.position.y, b.position.y, t),
                std::lerp(a.position.z, b.position.z, t), std::lerp(yaw_a, yaw_b, t));
}

struct Geometry {
    std::vector<LvVec3> points;
    std::vector<LvTriangle> triangles;

    void quad(LvVec3 a, LvVec3 b, LvVec3 c, LvVec3 d, uint32_t surface, float rho, float tau = 0) {
        uint32_t i = static_cast<uint32_t>(points.size());
        points.insert(points.end(), {a, b, c, d});
        triangles.push_back({i, i + 1, i + 2, surface, rho, tau});
        triangles.push_back({i, i + 2, i + 3, surface, rho, tau});
    }

    void panel(double y, double half_width, uint32_t surface, float rho, float tau = 0) {
        quad({-half_width, y, -2}, {half_width, y, -2}, {half_width, y, 2}, {-half_width, y, 2}, surface, rho, tau);
    }

    void box(LvVec3 lo, LvVec3 hi, int subdiv, uint32_t surface, float rho) {
        const double bounds[2][3]{{lo.x, lo.y, lo.z}, {hi.x, hi.y, hi.z}};
        for (int axis = 0; axis < 3; ++axis) {
            int u = (axis + 1) % 3, v = (axis + 2) % 3;
            auto vertex = [&](int side, int i, int j) {
                double p[3];
                p[axis] = bounds[side][axis];
                p[u] = std::lerp(bounds[0][u], bounds[1][u], double(i) / subdiv);
                p[v] = std::lerp(bounds[0][v], bounds[1][v], double(j) / subdiv);
                return LvVec3{p[0], p[1], p[2]};
            };
            for (int side = 0; side < 2; ++side)
                for (int i = 0; i < subdiv; ++i)
                    for (int j = 0; j < subdiv; ++j) {
                        auto a = vertex(side, i, j), b = vertex(side, i + 1, j);
                        auto c = vertex(side, i + 1, j + 1), d = vertex(side, i, j + 1);
                        if (side == 0) quad(a, d, c, b, surface, rho);
                        else quad(a, b, c, d, surface, rho);
                    }
        }
    }

    uint32_t add(LvScene* scene) const {
        uint32_t mesh = UINT32_MAX;
        check(lv_add_mesh(scene, points.data(), static_cast<uint32_t>(points.size()), triangles.data(),
                          static_cast<uint32_t>(triangles.size()), &mesh) == LV_OK, "mesh registration");
        return mesh;
    }
};

void snapshot(LvScene* scene, const std::vector<LvInstance>& instances) {
    check(lv_set_snapshot(scene, 0, Turn, instances.data(), static_cast<uint32_t>(instances.size())) == LV_OK, "snapshot");
}

LvResult trace(LvScene* scene, LvRay ray, LvOptics optics = LabOptics) {
    LvResult out;
    check(lv_trace(scene, &ray, 1, &optics, &out) == LV_OK, "trace");
    return out;
}

std::vector<LvShot> schedule(uint64_t begin, uint64_t end) {
    uint64_t n = 0;
    check(lv_vlp16_schedule(begin, end, nullptr, 0, &n) == LV_OK && n <= UINT32_MAX, "schedule count");
    std::vector<LvShot> shots(n);
    check(lv_vlp16_schedule(begin, end, shots.data(), static_cast<uint32_t>(shots.size()), &n) == LV_OK, "schedule emit");
    return shots;
}

void test_schedule() {
    const auto boundary = schedule(562960, 618256);
    check(boundary.size() == 16 && boundary.front().time_ns == 564480 && boundary.back().time_ns == 617472,
          "phase-1 boundary window");
    const uint64_t begin = 6 * 3600ull * 1000000000ull + 915;
    const uint64_t end = begin + Turn;
    const auto all = schedule(begin, end);
    size_t cursor = 0;
    for (uint64_t column = begin / 55296; column <= end / 55296; ++column) {
        for (uint32_t laser = 0; laser < 16; ++laser) {
            uint64_t expected = column * 55296 + laser * 2304;
            if (expected < begin || expected >= end) continue;
            check(cursor < all.size(), "schedule missing firing");
            const LvShot& shot = all[cursor++];
            check(shot.time_ns == expected && shot.shot_id == column * 16 + laser && shot.laser == laser,
                  "integer schedule oracle");
            check(close(std::hypot(shot.local_direction.x, shot.local_direction.y, shot.local_direction.z), 1.0),
                  "unit direction");
        }
    }
    check(cursor == all.size(), "schedule unexpected extra firing");
    cursor = 0;
    constexpr std::array<uint64_t, 7> split_at{0, 29903, 557761, 16666661, 33333333, 79123456, Turn};
    for (size_t i = 1; i < split_at.size(); ++i) {
        const auto part = schedule(begin + split_at[i - 1], begin + split_at[i]);
        for (const auto& shot : part) {
            check(cursor < all.size() && shot.shot_id == all[cursor].shot_id && shot.time_ns == all[cursor].time_ns &&
                  shot.ring == all[cursor].ring && shot.local_direction.x == all[cursor].local_direction.x &&
                  shot.local_direction.y == all[cursor].local_direction.y && shot.local_direction.z == all[cursor].local_direction.z,
                  "split schedule differs");
            ++cursor;
        }
    }
    check(cursor == all.size(), "split schedule incomplete");
    LvShot sentinel{987, 0, {}, 0, 0};
    uint64_t count = 0;
    check(lv_vlp16_schedule(0, 55296, &sentinel, 1, &count) == LV_CAPACITY && count == 16 && sentinel.shot_id == 987,
          "capacity / no partial write");
    const LvShot sample{0, Turn / 2, {0, 1, 0}, 0, 0};
    LvPose last = pose(2, 4, 2, std::numbers::pi / 2);
    LvRay out;
    check(lv_sensor_rays(&sample, 1, 0, Turn, &Identity, &last, &out) == LV_OK, "sensor interpolation");
    check(close(out.origin.x, 1) && close(out.origin.y, 2) && close(out.origin.z, 1) &&
          close(out.direction.x, -std::sqrt(0.5)) && close(out.direction.y, std::sqrt(0.5)), "rigid interpolation oracle");
    std::cout << "PASS calendar: 16 boundary shots, " << all.size()
              << " after six hours, exact concatenation, short buffer, interpolated ego pose\n";
}

void test_optics() {
    Scene scene{lv_create(), lv_destroy};
    check(bool(scene), "allocation");
    Geometry layers;
    layers.panel(20, 2, 33, 0.6f);
    layers.panel(5, 2, 11, 0.1f, 0.8f);
    layers.panel(8, 2, 22, 0.2f, 0.5f);
    uint32_t mesh = layers.add(scene.get());
    snapshot(scene.get(), {{1, mesh, Identity, Identity}});
    const LvRay forward{0, {}, {0, 2, 0}};
    auto out = trace(scene.get(), forward);
    check(out.flags == 0 && out.echo_count == 3, "three ordered layers / no seam doubling");
    check(out.echoes[0].surface_id == 11 && close(out.echoes[0].distance_m, 5) &&
          close(out.echoes[0].signal, double(0.1f) / 25), "first echo oracle");
    check(out.echoes[1].surface_id == 22 && close(out.echoes[1].distance_m, 8), "middle echo oracle");
    check(out.echoes[2].surface_id == 33 && close(out.echoes[2].distance_m, 20) &&
          close(out.echoes[2].signal, double(0.8f) * 0.8f * 0.25 * 0.6f / 400), "two-way transmission oracle");
    check(trace(scene.get(), {0, {}, {1, 0, 0}}).echo_count == 0, "parallel miss");
    check(trace(scene.get(), {0, {}, {0, -1, 0}}).echo_count == 0, "behind the emitter");
    check(trace(scene.get(), forward, {0.4, 4.9, 0}).echo_count == 0, "max range");
    check(trace(scene.get(), {Turn + 1, {}, {0, 1, 0}}).flags == LV_RESULT_OUTSIDE_SNAPSHOT, "outside snapshot");
    check(trace(scene.get(), {0, {}, {0, 0, 0}}).flags == LV_RESULT_BAD_RAY, "invalid direction");

    Geometry near;
    near.panel(0.2, 2, 44, 0.8f);
    uint32_t blind = near.add(scene.get());
    snapshot(scene.get(), {{1, mesh, Identity, Identity}, {2, blind, Identity, Identity}});
    check(trace(scene.get(), forward).echo_count == 0, "blind zone still occludes");
    LvTriangle bad{42, 0, 1, 55, 0.5f, 0.0f};
    uint32_t sentinel = 876;
    check(lv_add_mesh(scene.get(), near.points.data(), static_cast<uint32_t>(near.points.size()), &bad, 1, &sentinel) == LV_BAD_ARGUMENT &&
          sentinel == 876, "invalid indices / no out id overwrite");
    LvInstance duplicate[]{LvInstance{1, mesh, Identity, Identity}, LvInstance{1, blind, Identity, Identity}};
    check(lv_set_snapshot(scene.get(), 0, Turn, duplicate, 2) == LV_BAD_ARGUMENT &&
          trace(scene.get(), forward).echo_count == 0, "invalid snapshot preserves previous data");

    Geometry dense_layers;
    for (uint32_t i = 1; i <= 18; ++i) dense_layers.panel(i, 2, i, 0.2f, 0.8f);
    uint32_t dense = dense_layers.add(scene.get());
    snapshot(scene.get(), {{1, dense, Identity, Identity}});
    out = trace(scene.get(), forward);
    check(out.echo_count == LV_MAX_ECHOES && (out.flags & LV_RESULT_CONTACT_LIMIT) &&
          (out.flags & LV_RESULT_ECHO_LIMIT) && close(out.echoes[3].distance_m, 4), "explicit hit and echo limits");
    dense_layers.panel(0.8, 2, 42, 0.8f);
    uint32_t masked = dense_layers.add(scene.get());
    snapshot(scene.get(), {{1, masked, Identity, Identity}});
    out = trace(scene.get(), forward);
    check(out.flags == 0 && out.echo_count == 1 && out.echoes[0].surface_id == 42, "hidden layers do not saturate contacts");
    std::cout << "PASS optics: seam, sorted layers, range, malformed input, blind zone, limits\n";
}

void test_instances() {
    Scene scene{lv_create(), lv_destroy};
    check(bool(scene), "allocation");
    Geometry backdrop, panel, offset;
    backdrop.panel(20, 10, 10, 0.6f);
    panel.panel(0, 0.25, 20, 0.7f);
    offset.quad({2, -0.2, -1}, {2, 0.2, -1}, {2, 0.2, 1}, {2, -0.2, 1}, 21, 0.7f);
    uint32_t wall = backdrop.add(scene.get()), plate = panel.add(scene.get()), rotating = offset.add(scene.get());
    auto distance_at = [&](uint64_t time) {
        const auto out = trace(scene.get(), {time, {}, {0, 1, 0}});
        check(out.flags == 0 && out.echo_count == 1, "one opaque echo");
        return out.echoes[0].distance_m;
    };
    snapshot(scene.get(), {{1, wall, Identity, Identity}, {2, plate, pose(-1, 5, 0), pose(1, 5, 0)}});
    check(close(distance_at(0), 20) && close(distance_at(Turn / 2), 5) && close(distance_at(Turn), 20),
          "moving panel foreground oracle");
    snapshot(scene.get(), {{1, wall, Identity, Identity}, {3, rotating, pose(0, 5, 0), pose(0, 5, 0, std::numbers::pi)}});
    check(close(distance_at(0), 20) && close(distance_at(Turn / 2), 7) && close(distance_at(Turn), 20),
          "swept rotation outside endpoint boxes");
    std::cout << "PASS instances: translation plus rotating off-centre surface swept through the beam\n";
}

double elapsed(Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

double quantile(std::vector<double> samples, double q) {
    std::sort(samples.begin(), samples.end());
    double i = q * (samples.size() - 1);
    return std::lerp(samples[static_cast<size_t>(i)], samples[static_cast<size_t>(std::ceil(i))], i - std::floor(i));
}

void record_cloud(const std::vector<LvShot>& shots, const std::vector<LvRay>& rays, const std::vector<LvResult>& results) {
    size_t points = 0;
    for (auto& result : results) points += result.echo_count;
    std::ofstream ply("dense-motion.ply", std::ios::binary);
    ply << "ply\nformat binary_little_endian 1.0\ncomment LV synthetic scene, world XYZ metres\n"
           "element vertex " << points << "\nproperty float x\nproperty float y\nproperty float z\n"
           "property float signal\nproperty uint time_ns\nproperty uint instance_id\nproperty uchar ring\n"
           "property uchar echo\nend_header\n";
    auto write = [&](auto value) { ply.write(reinterpret_cast<const char*>(&value), sizeof(value)); };
    for (size_t i = 0; i < rays.size(); ++i) {
        const auto& r = rays[i];
        for (uint32_t j = 0; j < results[i].echo_count; ++j) {
            const auto& hit = results[i].echoes[j];
            write(float(r.origin.x + r.direction.x * hit.distance_m));
            write(float(r.origin.y + r.direction.y * hit.distance_m));
            write(float(r.origin.z + r.direction.z * hit.distance_m));
            write(float(hit.signal));
            write(uint32_t(shots[i].time_ns));
            write(hit.instance_id);
            write(uint8_t(shots[i].ring));
            write(uint8_t(j));
        }
    }
    ply.flush();
    check(bool(ply), "PLY write");
    std::cout << "PLY " << points << " returns in dense-motion.ply\n";
}

void benchmark() {
    Scene scene{lv_create(), lv_destroy};
    check(bool(scene), "allocation");
    Geometry city, car;
    auto ground = [](int x, int y) {
        return LvVec3{double(x), double(y), 0.06 * std::sin(x * 0.05) * std::cos(y * 0.05)};
    };
    for (int x = -360; x < 360; x += 2)
        for (int y = -360; y < 360; y += 2)
            city.quad(ground(x, y), ground(x + 2, y), ground(x + 2, y + 2), ground(x, y + 2), 1u, 0.17f);
    uint32_t surface_id = 2;
    for (int x = -27; x < 27; ++x) {
        for (int y = -27; y < 27; ++y) {
            if ((x + 27) % 4 < 2 || (y + 27) % 4 < 2 || std::abs(x) < 2 || std::abs(y) < 2) continue;
            double height = 3.0 + ((x * x + y * y) % 17);
            city.box({x * 8.0, y * 8.0, 0.0}, {x * 8.0 + 6, y * 8.0 + 6, height}, 5, surface_id++, 0.47f);
        }
    }
    auto start = Clock::now();
    uint32_t city_mesh = city.add(scene.get());
    double city_build = elapsed(start);
    const size_t city_triangles = city.triangles.size();
    city = {};
    car.box({-0.85, -2, 0.16}, {0.85, 2, 1.12}, 2, 1, 0.25f);
    car.box({-0.72, -1.1, 1.12}, {0.72, 1.1, 1.65}, 2, 2, 0.09f);
    start = Clock::now();
    uint32_t car_mesh = car.add(scene.get());
    double car_build = elapsed(start);
    const std::vector<LvInstance> statics{{1, city_mesh, Identity, Identity}};
    auto instances = statics;
    uint32_t id = 2;
    for (int lane = -4; lane <= 4; ++lane) {
        for (int car_num = -21; car_num < 21; ++car_num) {
            if (std::abs(car_num) < 2) continue;
            double x = lane * 2.1 + 0.3, y = car_num * 5.2 + 0.3 * lane;
            double orientation = lane % 2 == 0 ? 0 : std::numbers::pi;
            instances.push_back({id++, car_mesh, pose(x, y, 0, orientation),
                pose(x + 0.04, y + (lane % 2 == 0 ? 1.2 : -1.2), 0, orientation + 0.012)});
        }
    }
    std::cout << std::fixed << std::setprecision(4) << "Dense world: " << city_triangles << " static triangles, "
              << car.triangles.size() << " triangles/model, " << instances.size() - 1 << " moving instances\n"
              << "BLAS builds ms: world=" << city_build << " car=" << car_build
              << " logical CPUs=" << std::thread::hardware_concurrency() << '\n';

    uint64_t full_count = 0;
    check(lv_vlp16_schedule(0, Turn, nullptr, 0, &full_count) == LV_OK, "count dense");
    std::vector<LvShot> shots(full_count);
    std::vector<LvRay> rays(full_count);
    std::vector<LvResult> results(full_count), serial_reference(full_count);
    LvPose start_pose = pose(0, 0, 1.5), end_pose = pose(0.03, 1.5, 1.51, 0.032);
    constexpr int Iterations = 32, Warmup = 4;
    enum { Calendar, Pose, Update, Trace, Total, Stages };
    constexpr std::array names{"calendar", "pose", "update", "trace", "total"};
    constexpr std::array modes{"static-1", "motion-1", "motion-4", "motion-4-60hz"};
    std::array<std::array<std::vector<double>, Stages>, modes.size()> timings;
    std::ofstream csv("benchmark.csv");
    csv << "iteration,mode,calendar_ms,pose_ms,update_ms,trace_ms,total_ms,rays,echoes,mobile_echoes\n" << std::setprecision(10);
    double tick_max_error = 0;

    for (int round = -Warmup; round < Iterations; ++round) {
        for (int m = 0; m < int(modes.size()); ++m) {
            int mode = (m + round + Warmup) % modes.size();
            bool tick = mode == 3;
            uint64_t slot = static_cast<uint64_t>(round + Warmup) % 6;
            uint64_t t0 = tick ? slot * Turn / 6 : 0, t1 = tick ? (slot + 1) * Turn / 6 : Turn;
            LvPose ego0 = start_pose, ego1 = end_pose;
            std::vector<LvInstance> tick_instances;
            if (tick) {
                double a = double(t0) / Turn, b = double(t1) / Turn;
                ego0 = fixture_pose(start_pose, end_pose, a);
                ego1 = fixture_pose(start_pose, end_pose, b);
                tick_instances = instances;
                for (auto& instance : tick_instances) {
                    LvPose from = instance.start, to = instance.end;
                    instance.start = fixture_pose(from, to, a);
                    instance.end = fixture_pose(from, to, b);
                }
            }
            const auto& frame = tick ? tick_instances : mode == 0 ? statics : instances;
            uint64_t n = 0;
            auto frame_start = Clock::now();
            start = Clock::now();
            check(lv_vlp16_schedule(t0, t1, shots.data(), static_cast<uint32_t>(shots.size()), &n) == LV_OK, "calendar dense");
            double calendar = elapsed(start);
            start = Clock::now();
            check(lv_sensor_rays(shots.data(), static_cast<uint32_t>(n), t0, t1, &ego0, &ego1, rays.data()) == LV_OK,
                  "rays dense");
            double transform = elapsed(start);
            start = Clock::now();
            check(lv_set_snapshot(scene.get(), t0, t1, frame.data(), static_cast<uint32_t>(frame.size())) == LV_OK, "snapshot dense");
            double update = elapsed(start);
            start = Clock::now();
            if (mode >= 2) {
                constexpr size_t Threads = 4, Chunk = 256;
                std::array<int32_t, Threads> statuses{};
                {
                    std::array<std::jthread, Threads> workers;
                    for (size_t i = 0; i < Threads; ++i) {
                        workers[i] = std::jthread([&, i] {
                            for (size_t first = i * Chunk; first < n; first += Threads * Chunk) {
                                size_t last = std::min(first + Chunk, size_t(n));
                                statuses[i] = lv_trace(scene.get(), rays.data() + first, uint32_t(last - first),
                                                      &LabOptics, results.data() + first);
                                if (statuses[i] != LV_OK) break;
                            }
                        });
                    }
                }
                check(std::all_of(statuses.begin(), statuses.end(), [](int32_t s) { return s == LV_OK; }), "threaded trace");
            } else {
                check(lv_trace(scene.get(), rays.data(), static_cast<uint32_t>(n), &LabOptics, results.data()) == LV_OK, "serial trace");
            }
            double cast = elapsed(start);
            double total = elapsed(frame_start);
            size_t echoes = 0, moving = 0;
            for (size_t i = 0; i < n; ++i) {
                const auto& r = results[i];
                check(r.flags == 0, "dense result flagged");
                echoes += r.echo_count;
                for (uint32_t i = 0; i < r.echo_count; ++i) moving += r.echoes[i].instance_id != 1;
            }
            check(echoes > n / 5 && (mode == 0 ? moving == 0 : tick || moving > 100), "nontrivial dense hits");
            if (round == -Warmup && mode == 1) serial_reference = results;
            if (mode == 2) {
                check(std::memcmp(serial_reference.data(), results.data(), n * sizeof(LvResult)) == 0,
                      "serial/parallel output must be bit identical");
            }
            if (tick) {
                uint64_t offset = shots[0].shot_id;
                for (size_t i = 0; i < n; ++i) {
                    const auto& expected = serial_reference[offset + i];
                    const auto& actual = results[i];
                    check(expected.flags == actual.flags && expected.echo_count == actual.echo_count, "tick echo count differs");
                    for (uint32_t j = 0; j < actual.echo_count; ++j) {
                        auto a = expected.echoes[j], b = actual.echoes[j];
                        check(a.instance_id == b.instance_id && a.surface_id == b.surface_id &&
                              close(a.distance_m, b.distance_m, 1e-5) && close(a.signal, b.signal, 1e-7), "tick echo differs");
                        tick_max_error = std::max(tick_max_error, std::abs(a.distance_m - b.distance_m));
                    }
                }
            }
            if (round == -Warmup && mode == 2) record_cloud(shots, rays, results);
            if (round < 0) continue;
            const std::array ms{calendar, transform, update, cast, total};
            csv << round << ',' << modes[mode];
            for (size_t stage = 0; stage < Stages; ++stage) {
                timings[mode][stage].push_back(ms[stage]);
                csv << ',' << ms[stage];
            }
            csv << ',' << n << ',' << echoes << ',' << moving << '\n';
        }
    }
    csv.flush();
    check(bool(csv), "CSV write");
    std::cout << "PASS dense determinism over serial and four concurrent callers, " << full_count << " rays / turn\n"
              << "PASS six 60 Hz windows, matching echo identities, maximum range delta " << std::scientific
              << tick_max_error << " m\n" << std::fixed;
    for (size_t mode = 0; mode < modes.size(); ++mode) {
        for (size_t stage = 0; stage < Stages; ++stage) {
            const auto& t = timings[mode][stage];
            std::cout << modes[mode] << ' ' << names[stage] << " ms n=" << t.size() << " p50="
                      << quantile(t, 0.50) << " p95=" << quantile(t, 0.95) << " p99=" << quantile(t, 0.99) << '\n';
        }
    }
}

}  // namespace

int main(int argc, char** argv) {
    static_assert(sizeof(LvPose) == 56 && sizeof(LvInstance) == 120 && sizeof(LvTriangle) == 24);
    static_assert(sizeof(LvShot) == 48 && sizeof(LvRay) == 56 && sizeof(LvEcho) == 48 && sizeof(LvResult) == 200);
    try {
        test_schedule();
        test_optics();
        test_instances();
        if (argc == 2 && std::string_view(argv[1]) == "--bench") benchmark();
        else check(argc == 1, "usage: lidar_bench.exe [--bench]");
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}
