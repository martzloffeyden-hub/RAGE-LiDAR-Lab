// Microbenchmark (Claude): cost of lv_add_mesh (BVH build) for random non-planar meshes.
#include "lidar_lab.h"
#include <chrono>
#include <cstdio>
#include <random>
#include <vector>
#include <algorithm>
int main() {
    for (unsigned n : {256u, 1024u, 4096u, 16384u}) {
        std::mt19937 rng(n);
        std::uniform_real_distribution<double> U(-5, 5);
        std::vector<LvVec3> v(3 * n);
        std::vector<LvTriangle> t(n);
        for (unsigned i = 0; i < n; ++i) {
            LvVec3 c{U(rng), U(rng), U(rng) * .3};
            for (unsigned k = 0; k < 3; ++k) v[3 * i + k] = {c.x + U(rng) * .05, c.y + U(rng) * .05, c.z + U(rng) * .05};
            t[i] = {3 * i, 3 * i + 1, 3 * i + 2, 1, .4f, 0.f};
        }
        std::vector<double> ms;
        for (int rep = 0; rep < 41; ++rep) {
            LvScene* s = lv_create();
            unsigned id;
            auto t0 = std::chrono::steady_clock::now();
            if (lv_add_mesh(s, v.data(), unsigned(v.size()), t.data(), n, &id) != LV_OK) return 1;
            auto t1 = std::chrono::steady_clock::now();
            lv_destroy(s);
            if (rep) ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
        }
        std::sort(ms.begin(), ms.end());
        std::printf("%u,%.4f,%.4f\n", n, ms[ms.size() / 2], ms[ms.size() * 9 / 10]);
    }
}
