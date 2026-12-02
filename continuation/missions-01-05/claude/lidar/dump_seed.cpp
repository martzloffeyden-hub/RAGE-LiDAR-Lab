// Regenerates the regime-1 layers of order_audit seed N (same RNG draw sequence) and prints them.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
int main(int argc, char** argv) {
    unsigned seed = argc > 1 ? unsigned(std::atoi(argv[1])) : 1086;
    std::mt19937 rng(1000003u * seed + 7);
    unsigned k = 3 + seed % 4, regime = (seed / 4) % 3;
    std::uniform_real_distribution<double> gap(0, 1.5);
    double off = 0;
    for (unsigned i = 0; i < k; ++i) {
        unsigned surface = 7; float trans = .5f, refl = .4f; double tilt = 0;
        if (regime == 1) {
            surface = rng() % 10 < 7 ? 7 : 8;
            unsigned tr = rng() % 10;
            trans = tr == 0 ? 0.f : tr < 4 ? .3f : .5f;
            refl = rng() % 2 ? .4f : .2f;
            tilt = rng() % 2 ? .3 : 0;
        }
        std::printf("layer %u offset_um=%.2f surface=%u refl=%.1f trans=%.1f tilt=%.1f\n", i, off, surface, refl, trans, tilt);
        if (regime == 2) off += (rng() % 3 == 0) ? 0.0 : 1e4;
        else off += std::round(gap(rng) * 100) / 100;
    }
}
