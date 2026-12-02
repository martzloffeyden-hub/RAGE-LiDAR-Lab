#include <chrono>
#include <cstdint>
struct Profile {
    uint64_t mesh_build{}, geometry{}, directions{}, native{}, sampled_shots{}, sampled_total{}, traversal{}, receiver{};
};
inline thread_local Profile profile;
using ProfileClock = std::chrono::steady_clock;
inline uint64_t ns_since(ProfileClock::time_point begin) {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(ProfileClock::now()-begin).count();
}
