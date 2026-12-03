#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include "lidar_lab.h"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <random>
#include <stdexcept>
#include <vector>

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
constexpr uint32_t Side = 64;
constexpr uint32_t Shots = Side * Side;
constexpr double Base = 32769;
constexpr double Thin = 1.0 / 256;
constexpr uint32_t Screen = 2;
constexpr LvOptics Gates{0.01, 30, 0};
constexpr LvPulseOptics Pulse{Gates, 0, 0, 0, 1, 0, 17, LV_PULSE_ALL, 0};

struct Case {
    const char* name;
    uint32_t layers;
    double spacing;
    bool duplicate;
};
constexpr std::array Cases{
    Case{"single", 1, 0, false},
    Case{"duplicate", 1, 0, true},
    Case{"spaced2", 2, 0.125, false},
    Case{"thin2", 2, Thin, false},
    Case{"thin12", 12, Thin, false}
};
constexpr std::array Names{"reference", "world", "hybrid", "hybrid_f32"};
constexpr unsigned Order[4][4]{{0,1,3,2}, {1,2,0,3}, {2,3,1,0}, {3,0,2,1}};

void check(bool ok, const char* operation) {
    if (!ok) throw std::runtime_error(operation);
}

template <typename T>
T procedure(HMODULE module, const char* name) {
    const FARPROC entry = GetProcAddress(module, name);
    check(entry != nullptr, name);
    return std::bit_cast<T>(entry);
}

HMODULE load(const wchar_t* filename) {
    HMODULE module = LoadLibraryW(filename);
    if (!module) throw std::runtime_error("LoadLibraryW error " + std::to_string(GetLastError()));
    return module;
}

struct Kernel {
    const HMODULE module;
    const decltype(&lv_create) create = procedure<decltype(&lv_create)>(module, "lv_create");
    const decltype(&lv_destroy) destroy = procedure<decltype(&lv_destroy)>(module, "lv_destroy");
    const decltype(&lv_add_mesh) add = procedure<decltype(&lv_add_mesh)>(module, "lv_add_mesh");
    const decltype(&lv_set_snapshot) snapshot =
        procedure<decltype(&lv_set_snapshot)>(module, "lv_set_snapshot");
    const decltype(&lv_trace) ray = procedure<decltype(&lv_trace)>(module, "lv_trace");
    const decltype(&lv_trace_pulses) pulse =
        procedure<decltype(&lv_trace_pulses)>(module, "lv_trace_pulses");
    explicit Kernel(const wchar_t* filename) : module(load(filename)) {}
    ~Kernel() { FreeLibrary(module); }
    Kernel(const Kernel&) = delete;
    Kernel& operator=(const Kernel&) = delete;
};

uint32_t sheet(const Kernel& kernel, LvScene* scene, double x, int slope, bool alternate, bool screen) {
    std::vector<LvVec3> vertices;
    std::vector<LvTriangle> faces;
    for (uint32_t i = 0; i <= Side; ++i) {
        for (uint32_t j = 0; j <= Side; ++j) {
            const double y = i / 8.0 - 4, z = j / 8.0 - 4;
            vertices.push_back({x + slope * (y / 8 + z / 16), y, z});
        }
    }
    const auto face = [&](uint32_t a, uint32_t b, uint32_t c) {
        faces.push_back({a, b, c, screen ? Screen : 1, screen ? 1.0f : 0.0f,
                         screen ? 0.0f : 0.75f});
    };
    for (uint32_t i = 0; i < Side; ++i) {
        for (uint32_t j = 0; j < Side; ++j) {
            const uint32_t a = i * (Side + 1) + j, b = a + Side + 1;
            if (alternate) {
                face(a, b, a + 1);
                face(a + 1, b, b + 1);
            } else {
                face(a, b, b + 1);
                face(a, b + 1, a + 1);
            }
        }
    }
    uint32_t id = 0;
    check(kernel.add(scene, vertices.data(), vertices.size(), faces.data(), faces.size(), &id)
              == LV_OK, "add sheet");
    return id;
}

using Scene = std::unique_ptr<LvScene, decltype(&lv_destroy)>;

Scene build(const Kernel& kernel, const Case& fixture) {
    Scene scene(kernel.create(), kernel.destroy);
    check(bool(scene), "create scene");
    std::vector<LvInstance> instances;
    const auto add = [&](uint32_t mesh, double x, LvQuat rotation) {
        const LvPose pose{{x, 0, 0}, rotation};
        instances.push_back({static_cast<uint32_t>(instances.size() + 1), mesh, pose, pose});
    };
    const uint32_t front = sheet(kernel, scene.get(), Base, 1, false, false);
    for (uint32_t n = 0; n < fixture.layers; ++n)
        add(front, n * fixture.spacing, {0, 0, 0, 1});
    if (fixture.duplicate)
        add(sheet(kernel, scene.get(), 0, -1, true, false), Base, {1, 0, 0, 0});
    add(sheet(kernel, scene.get(), Base + 4, 0, false, true), 0, {0, 0, 0, 1});
    check(kernel.snapshot(scene.get(), 0, 2, instances.data(), instances.size()) == LV_OK,
          "publish snapshot");
    return scene;
}

uint64_t thread_cycles() {
    ULONG64 cycles = 0;
    check(QueryThreadCycleTime(GetCurrentThread(), &cycles) != 0, "QueryThreadCycleTime");
    return cycles;
}

uint64_t fingerprint(const std::vector<LvResult>& results) {
    uint64_t value = 14695981039346656037ull;
    const auto add = [&](uint64_t word) {
        value = (value ^ word) * 1099511628211ull;
    };
    for (const auto& result : results) {
        add(result.flags);
        add(result.echo_count);
        for (uint32_t j = 0; j < result.echo_count; ++j) {
            const auto& echo = result.echoes[j];
            add(echo.surface_id);
            add(echo.instance_id);
            add(std::bit_cast<uint64_t>(echo.distance_m));
            add(std::bit_cast<uint64_t>(echo.signal));
        }
    }
    return value;
}

int wmain(int argc, wchar_t** argv) try {
    check(argc == 7, "expected output, blocks and four DLL paths");
    const fs::path output = argv[1];
    const unsigned blocks = std::stoul(argv[2]);
    check(blocks >= 4 && blocks % 4 == 0, "blocks must be a positive multiple of four");
    const std::array kernels{Kernel(argv[3]), Kernel(argv[4]), Kernel(argv[5]), Kernel(argv[6])};
    std::vector<std::vector<Scene>> scenes;
    for (const auto& fixture : Cases) {
        std::vector<Scene> models;
        for (const auto& kernel : kernels) models.push_back(build(kernel, fixture));
        scenes.push_back(std::move(models));
    }
    std::vector<LvRay> rays;
    std::vector<LvPulse> pulses;
    std::mt19937 random(806247);
    for (uint32_t i = 0; i < Side; ++i) {
        for (uint32_t j = 0; j < Side; ++j) {
            // Odd/even numerators exclude both diagonals and edges of every cell.
            const double y = (i + (1 + 2 * (random() % 16384)) / 32768.0) / 8 - 4;
            const double z = (j + (2 + 2 * (random() % 16383)) / 32768.0) / 8 - 4;
            rays.push_back({1, {Base - 12, y, z}, {1, 0, 0}});
        }
    }
    std::shuffle(rays.begin(), rays.end(), random);
    for (uint32_t i = 0; i < Shots; ++i) pulses.push_back({rays[i], i});
    std::vector<LvResult> results(Shots);
    const auto trace = [&](unsigned s, unsigned mode, unsigned k) {
        const auto* scene = scenes[s][k].get();
        return mode == 0 ? kernels[k].ray(scene, rays.data(), Shots, &Gates, results.data())
                         : kernels[k].pulse(scene, pulses.data(), Shots, &Pulse, results.data());
    };
    std::array<std::pair<unsigned, unsigned>, Cases.size() * 2> conditions{};
    for (unsigned s = 0; s < Cases.size(); ++s)
        for (unsigned m = 0; m < 2; ++m) conditions[2 * s + m] = {s, m};
    uint64_t checks[Cases.size()][2][Names.size()]{};
    for (auto [s, m] : conditions) {
        for (unsigned k = 0; k < Names.size(); ++k) {
            for (int warmup = 0; warmup < 3; ++warmup)
                check(trace(s, m, k) == LV_OK, "warmup trace");
            checks[s][m][k] = fingerprint(results);
        }
    }
    std::ofstream timing(output / "samples.csv");
    timing << "block,scenario,mode,order,variant,wall_ns,thread_cycles\n";
    for (unsigned block = 0; block < blocks; ++block) {
        std::shuffle(conditions.begin(), conditions.end(), random);
        for (auto [s, m] : conditions) {
            unsigned position = 0;
            for (unsigned k : Order[(block + 2 * s + m) % 4]) {
                const auto cycles = thread_cycles();
                const auto start = Clock::now();
                const auto status = trace(s, m, k);
                const auto duration = Clock::now() - start;
                const auto spent = thread_cycles() - cycles;
                check(status == LV_OK, "timed trace");
                check(fingerprint(results) == checks[s][m][k], "nondeterministic trace");
                timing << block << ',' << Cases[s].name << ',' << (m ? "pulse" : "ray") << ','
                       << position++ << ',' << Names[k] << ','
                       << std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count()
                       << ',' << spent << '\n';
            }
        }
    }
    timing.close();
    check(bool(timing), "write timings");
    std::ofstream evidence(output / "observations.csv");
    evidence << "scenario,mode,variant,shot,flags,echo_count,surface,range,signal\n"
             << std::setprecision(17);
    for (auto [s, m] : conditions) {
        for (unsigned k = 0; k < Names.size(); ++k) {
            check(trace(s, m, k) == LV_OK, "oracle trace");
            check(fingerprint(results) == checks[s][m][k], "trace differs from timed output");
            for (uint32_t i = 0; i < Shots; ++i) {
                const auto& result = results[i];
                const auto& echo = result.echoes[0];
                evidence << Cases[s].name << ',' << (m ? "pulse" : "ray") << ',' << Names[k] << ','
                         << i << ',' << result.flags << ',' << result.echo_count << ','
                         << echo.surface_id << ',' << echo.distance_m << ',' << echo.signal << '\n';
            }
        }
    }
    evidence.close();
    check(bool(evidence), "write observations");
    std::cout << blocks << " paired blocks per case and mode, " << Shots << " shots per trace\n";
    return 0;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
