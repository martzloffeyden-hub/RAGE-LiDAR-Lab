// Brute-force ray/triangle caster (Moller-Trumbore, double, no culling).
// usage: shot_caster tris.bin rays.bin hits.bin
// tris: per triangle 9 float64 + int32 ordinal (76 bytes, packed). rays: 6 float64 (o, d).
// hits: per hit int32 ray, int32 ordinal, float64 t, float64 d.n_hat (24 bytes).
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <thread>
#include <vector>

struct Hit { int32_t ray; int32_t ordinal; double t; double dn; };
struct Tri { double p[3], e1[3], e2[3], n[3]; int32_t ordinal; };

static bool read_all(const char* path, std::vector<unsigned char>& buf) {
    FILE* f = std::fopen(path, "rb");
    if (!f) return false;
    std::fseek(f, 0, SEEK_END);
    long n = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    buf.resize(static_cast<size_t>(n));
    size_t got = n ? std::fread(buf.data(), 1, buf.size(), f) : 0;
    std::fclose(f);
    return got == buf.size();
}

int main(int argc, char** argv) {
    if (argc != 4) { std::fprintf(stderr, "usage: %s tris rays hits\n", argv[0]); return 2; }
    std::vector<unsigned char> tb, rb;
    if (!read_all(argv[1], tb) || !read_all(argv[2], rb)) { std::fprintf(stderr, "read failure\n"); return 3; }
    const size_t TS = 9 * 8 + 4, RS = 6 * 8;
    if (tb.size() % TS || rb.size() % RS) { std::fprintf(stderr, "bad file size\n"); return 4; }
    size_t nt = tb.size() / TS, nr = rb.size() / RS;
    std::vector<Tri> tris(nt);
    for (size_t i = 0; i < nt; ++i) {
        double v[9];
        std::memcpy(v, tb.data() + i * TS, 72);
        std::memcpy(&tris[i].ordinal, tb.data() + i * TS + 72, 4);
        for (int k = 0; k < 3; ++k) {
            tris[i].p[k] = v[k];
            tris[i].e1[k] = v[3 + k] - v[k];
            tris[i].e2[k] = v[6 + k] - v[k];
        }
        const double* a = tris[i].e1; const double* b = tris[i].e2;
        double n0 = a[1] * b[2] - a[2] * b[1], n1 = a[2] * b[0] - a[0] * b[2], n2 = a[0] * b[1] - a[1] * b[0];
        double len = std::sqrt(n0 * n0 + n1 * n1 + n2 * n2);
        tris[i].n[0] = n0 / len; tris[i].n[1] = n1 / len; tris[i].n[2] = n2 / len;
    }
    std::vector<double> rays(nr * 6);
    std::memcpy(rays.data(), rb.data(), rb.size());
    unsigned nth = std::max(1u, std::thread::hardware_concurrency());
    std::vector<std::vector<Hit>> out(nth);
    std::atomic<size_t> next{0};
    const double eps = 1e-12;
    auto work = [&](unsigned id) {
        std::vector<Hit>& o = out[id];
        for (;;) {
            size_t r0 = next.fetch_add(16);
            if (r0 >= nr) break;
            size_t r1 = std::min(nr, r0 + 16);
            for (size_t r = r0; r < r1; ++r) {
                const double* ray = &rays[r * 6];
                const double ox = ray[0], oy = ray[1], oz = ray[2], dx = ray[3], dy = ray[4], dz = ray[5];
                for (size_t i = 0; i < nt; ++i) {
                    const Tri& T = tris[i];
                    // pvec = d x e2
                    double px = dy * T.e2[2] - dz * T.e2[1];
                    double py = dz * T.e2[0] - dx * T.e2[2];
                    double pz = dx * T.e2[1] - dy * T.e2[0];
                    double det = T.e1[0] * px + T.e1[1] * py + T.e1[2] * pz;
                    if (det == 0.0) continue;
                    double inv = 1.0 / det;
                    double tx = ox - T.p[0], ty = oy - T.p[1], tz = oz - T.p[2];
                    double u = (tx * px + ty * py + tz * pz) * inv;
                    if (u < -eps || u > 1.0 + eps) continue;
                    double qx = ty * T.e1[2] - tz * T.e1[1];
                    double qy = tz * T.e1[0] - tx * T.e1[2];
                    double qz = tx * T.e1[1] - ty * T.e1[0];
                    double v = (dx * qx + dy * qy + dz * qz) * inv;
                    if (v < -eps || u + v > 1.0 + eps) continue;
                    double t = (T.e2[0] * qx + T.e2[1] * qy + T.e2[2] * qz) * inv;
                    if (std::fabs(t - 10.0) > 0.06) continue;
                    o.push_back({static_cast<int32_t>(r), T.ordinal, t, dx * T.n[0] + dy * T.n[1] + dz * T.n[2]});
                }
            }
        }
    };
    std::vector<std::thread> th;
    for (unsigned i = 0; i < nth; ++i) th.emplace_back(work, i);
    for (auto& t : th) t.join();
    std::vector<Hit> all;
    for (auto& v : out) all.insert(all.end(), v.begin(), v.end());
    std::sort(all.begin(), all.end(), [](const Hit& a, const Hit& b) {
        return a.ray != b.ray ? a.ray < b.ray : a.ordinal < b.ordinal; });
    FILE* f = std::fopen(argv[3], "wb");
    if (!f) { std::fprintf(stderr, "write failure\n"); return 5; }
    if (!all.empty() && std::fwrite(all.data(), sizeof(Hit), all.size(), f) != all.size()) return 6;
    std::fclose(f);
    std::printf("caster triangles=%zu rays=%zu hits=%zu threads=%u\n", nt, nr, all.size(), nth);
    return 0;
}
