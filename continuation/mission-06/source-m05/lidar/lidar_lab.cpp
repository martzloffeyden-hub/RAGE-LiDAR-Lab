#include "lidar_lab.h"

#include "lab_counts.h"
#if M04_COUNT
static thread_local uint64_t work[work_field_count]{};
#define WORK(slot) (++work[slot])
uint64_t* lv_bvh_lab_counters() { return work; }
#else
#define WORK(slot) ((void)0)
uint64_t* lv_bvh_lab_counters() { return nullptr; }
#endif


#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <new>
#include <numbers>
#include <numeric>
#include <tuple>
#include <vector>

namespace {

using Vec = LvVec3;
using Quat = LvQuat;

constexpr double Infinity = std::numeric_limits<double>::infinity();
constexpr double RayStart = 1e-8;
constexpr double SameSurfaceDistance = 1e-6;

Vec operator+(Vec a, Vec b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec operator-(Vec a, Vec b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec operator*(Vec a, double s) { return {a.x * s, a.y * s, a.z * s}; }
double dot(Vec a, Vec b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec cross(Vec a, Vec b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
double length(Vec v) { return std::hypot(v.x, v.y, v.z); }
bool finite(Vec v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

double fraction_at(uint64_t time, uint64_t begin, uint64_t end) {
    if (time <= begin) return 0.0;
    if (time >= end) return 1.0;
    return static_cast<double>(time - begin) / static_cast<double>(end - begin);
}

double dot(Quat a, Quat b) { return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w; }
Quat operator*(Quat a, double s) { return {a.x * s, a.y * s, a.z * s, a.w * s}; }
Quat operator+(Quat a, Quat b) { return {a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w}; }
Quat inverse(Quat q) { return {-q.x, -q.y, -q.z, q.w}; }

Vec rotate(Quat q, Vec v) {
    Vec axis{q.x, q.y, q.z};
    Vec t = cross(axis, v) * 2.0;
    return v + t * q.w + cross(axis, t);
}

bool normalize(Quat& q) {
    double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
    if (!std::isfinite(norm) || norm < 1e-12) return false;
    q = q * (1.0 / norm);
    return true;
}

struct Motion {
    LvPose first, last;
    double angle{}, inverse_sine{};
    bool same_rotation{}, identity{};

    bool setup(LvPose a, LvPose b) {
        if (!finite(a.position) || !finite(b.position) || !finite(b.position - a.position) ||
            !normalize(a.rotation) || !normalize(b.rotation)) return false;
        double cosine = dot(a.rotation, b.rotation);
        if (cosine < 0) {
            b.rotation = b.rotation * -1.0;
            cosine = -cosine;
        }
        first = a;
        last = b;
        same_rotation = a.rotation.x == b.rotation.x && a.rotation.y == b.rotation.y &&
                        a.rotation.z == b.rotation.z && a.rotation.w == b.rotation.w;
        identity = same_rotation && a.rotation.x == 0 && a.rotation.y == 0 && a.rotation.z == 0;
        if (!same_rotation) {
            Quat delta = b.rotation + a.rotation * -1.0;
            double half_chord = 0.5 * std::hypot(std::hypot(delta.x, delta.y), std::hypot(delta.z, delta.w));
            angle = 2.0 * std::asin(std::min(1.0, half_chord));
            if (angle < 1e-12) angle = 0;
            else inverse_sine = 1.0 / std::sin(angle);
        }
        return true;
    }

    LvPose at(double t) const {
        Quat q = first.rotation;
        if (!same_rotation) {
            if (angle == 0) {
                q = first.rotation * (1.0 - t) + last.rotation * t;
                q = q * (1.0 / std::sqrt(dot(q, q)));
            } else {
                q = first.rotation * (std::sin((1.0 - t) * angle) * inverse_sine) +
                    last.rotation * (std::sin(t * angle) * inverse_sine);
            }
        }
        return {first.position + (last.position - first.position) * t, q};
    }
};

struct Bounds {
    Vec low{Infinity, Infinity, Infinity}, high{-Infinity, -Infinity, -Infinity};

    void add(Vec p) {
        low = {std::min(low.x, p.x), std::min(low.y, p.y), std::min(low.z, p.z)};
        high = {std::max(high.x, p.x), std::max(high.y, p.y), std::max(high.z, p.z)};
    }
    void add(Bounds b) { add(b.low); add(b.high); }
    Vec center() const { return low * 0.5 + high * 0.5; }
};

struct Ray {
    Vec origin, direction, inverse_direction;
    bool regular;

    static double reciprocal(double d) {
        return std::abs(d) < std::numeric_limits<double>::min() ? Infinity : 1.0 / d;
    }

    Ray(Vec o, Vec d) : origin(o), direction(d), inverse_direction{reciprocal(d.x), reciprocal(d.y), reciprocal(d.z)},
                        regular(finite(inverse_direction)) {}

    Ray relocated(Vec o) const {
        Ray ray = *this;
        ray.origin = o;
        return ray;
    }

    template<bool Regular> static bool slab(double o, double d, double id, double low, double high,
                                           double& near, double& far) {
        if constexpr (!Regular)
            if (d == 0) return o >= low && o <= high;
        const bool multiply = Regular || std::isfinite(id);
        const double t0 = multiply ? (low - o) * id : (low - o) / d;
        const double t1 = multiply ? (high - o) * id : (high - o) / d;
        constexpr double padding = 8 * std::numeric_limits<double>::epsilon();
        const double lower = std::min(t0, t1), upper = std::max(t0, t1);
        near = std::max(near, lower * (lower < 0 ? 1 + padding : 1 - padding));
        far = std::min(far, upper * (upper < 0 ? 1 - padding : 1 + padding));
        return near <= far;
    }

    template<bool Regular, int Skip> bool intersects_slabs(const Bounds& b, double near, double far) const {
        return (Skip == 0 || slab<Regular>(origin.x, direction.x, inverse_direction.x, b.low.x, b.high.x, near, far)) &&
               (Skip == 1 || slab<Regular>(origin.y, direction.y, inverse_direction.y, b.low.y, b.high.y, near, far)) &&
               (Skip == 2 || slab<Regular>(origin.z, direction.z, inverse_direction.z, b.low.z, b.high.z, near, far));
    }

    template<int Skip = -1> bool intersects(const Bounds& b, double far, double near = RayStart) const {
        return regular ? intersects_slabs<true, Skip>(b, near, far) : intersects_slabs<false, Skip>(b, near, far);
    }

    template<int Axis> bool clip_plane(double position, double& near, double& far) const {
        if constexpr (Axis == 0)
            return slab<false>(origin.x, direction.x, inverse_direction.x, position, position, near, far);
        if constexpr (Axis == 1)
            return slab<false>(origin.y, direction.y, inverse_direction.y, position, position, near, far);
        return slab<false>(origin.z, direction.z, inverse_direction.z, position, position, near, far);
    }
};

struct Node {
    Bounds bounds;
    uint32_t first{}, second{}, count{}, axis{};
};

#include "sah_partition.inc"

struct Bvh {
    std::vector<Node> nodes;
    std::vector<uint32_t> order;

    template<bool Sah> void build(const std::vector<Bounds>& bounds) {
        order.resize(bounds.size());
        std::iota(order.begin(), order.end(), 0u);
        if (order.empty()) return;
        nodes.reserve(2 * ((order.size() + 3) / 4));
        std::vector<Vec> centers;
        centers.reserve(bounds.size());
        for (auto b : bounds) centers.push_back(b.center());
        split<Sah>(bounds, centers, 0, static_cast<uint32_t>(order.size()));
    }

    template<class BoxAt> void refit(BoxAt box_at) {
        // Children are allocated after parents when the tree is built.
        for (size_t i = nodes.size(); i-- > 0;) {
            Node& node = nodes[i];
            if (node.count == 0) {
                node.bounds = nodes[node.first].bounds;
                node.bounds.add(nodes[node.second].bounds);
            } else {
                node.bounds = {};
                for (uint32_t j = 0; j < node.count; ++j)
                    node.bounds.add(box_at(order[node.first + j]));
            }
        }
    }

    template<bool Sah> uint32_t split(const std::vector<Bounds>& bounds, const std::vector<Vec>& centers,
                   uint32_t first, uint32_t last) {
        uint32_t index = static_cast<uint32_t>(nodes.size());
        nodes.emplace_back();
        if (last - first <= 8) {
            Bounds box;
            for (uint32_t i = first; i < last; ++i) box.add(bounds[order[i]]);
            nodes[index] = {box, first, 0, last - first};
            return index;
        }
        Bounds centroid_box;
        for (uint32_t i = first; i < last; ++i) centroid_box.add(centers[order[i]]);
        Vec extent = centroid_box.high - centroid_box.low;
        uint32_t axis = extent.x >= extent.y && extent.x >= extent.z ? 0 : extent.y >= extent.z ? 1 : 2;
        uint32_t mid = first;
        if constexpr (Sah) mid = sah_partition(bounds, centers, order, centroid_box, first, last, axis);
        if (mid==first) {
            auto component = [axis](Vec p) { return axis == 0 ? p.x : axis == 1 ? p.y : p.z; };
            mid = first + (last - first) / 2;
            std::nth_element(order.begin() + first, order.begin() + mid, order.begin() + last,
                             [&](uint32_t a, uint32_t b) {
                                 double x = component(centers[a]), y = component(centers[b]);
                                 return x == y ? a < b : x < y;
                             });
        }
        uint32_t left = split<Sah>(bounds, centers, first, mid);
        uint32_t right = split<Sah>(bounds, centers, mid, last);
        Bounds box = nodes[left].bounds;
        box.add(nodes[right].bounds);
        nodes[index] = {box, left, right, 0, axis};
        return index;
    }

    template<bool ClipPlane = false, class Visit> void trace(const Ray& ray, const double& far, Visit visit) const {
        if (nodes.empty()) return;
        if constexpr (ClipPlane) {
            const auto& bounds = nodes.front().bounds;
            if (bounds.low.x == bounds.high.x) return trace_plane<0>(bounds.low.x, ray, far, visit);
            if (bounds.low.y == bounds.high.y) return trace_plane<1>(bounds.low.y, ray, far, visit);
            if (bounds.low.z == bounds.high.z) return trace_plane<2>(bounds.low.z, ray, far, visit);
        }
        trace_nodes<-1, ClipPlane>(ray, RayStart, Infinity, far, visit);
    }

    template<int Axis, class Visit>
    void trace_plane(double position, const Ray& ray, const double& far, Visit& visit) const {
        double near = RayStart, plane_far = Infinity;
        WORK(planar_pretests);
        if (ray.clip_plane<Axis>(position, near, plane_far) && near <= far)
            trace_nodes<Axis, true>(ray, near, plane_far, far, visit);
    }

    template<int Axis, bool MeshTree, class Visit>
    void trace_nodes(const Ray& ray, double near, double plane_far, const double& far, Visit& visit) const {
        // Either split keeps both sides at least floor(n/4) until n <= 8.
        constexpr auto max_pending = [] {
            uint32_t count = UINT32_MAX;
            size_t pending = 1;
            for (; count > 8; ++pending) count -= count / 4;
            return pending;
        }();
        std::array<uint32_t, max_pending> pending;
        uint32_t size = 1;
        pending[0] = 0;
        while (size != 0) {
            WORK(MeshTree ? mesh_nodes : instance_nodes);
            const Node& node = nodes[pending[--size]];
            if constexpr (Axis < 0) {
                if (!ray.intersects(node.bounds, far)) continue;
            } else {
                // Every descendant shares the root's zero-width slab on this axis.
                double limit = std::min(plane_far, far);
                if (near > limit || !ray.intersects<Axis>(node.bounds, limit, near)) continue;
            }
            if (node.count != 0) {
                for (uint32_t i = 0; i < node.count; ++i) visit(order[node.first + i]);
            } else {
                double d = node.axis == 0 ? ray.direction.x : node.axis == 1 ? ray.direction.y : ray.direction.z;
                pending[size++] = d < 0 ? node.first : node.second;
                pending[size++] = d < 0 ? node.second : node.first;
            }
        }
    }
};

#include "watertight.inc"

struct Primitive {
    Triangle rest;
    LvTriangle source;
};

struct VertexPair {
    Vec first, last;

    Vec at(double t) const {
        return {std::lerp(first.x, last.x, t), std::lerp(first.y, last.y, t), std::lerp(first.z, last.z, t)};
    }
};

struct Mesh {
    std::vector<Primitive> triangles;
    uint32_t vertex_count{};
    Bvh bvh;
    double radius{};
    uint64_t begin{}, end{};
    std::vector<VertexPair> frames, staging;
    bool immutable = false;
};

struct Instance {
    uint32_t id, mesh;
    Motion pose;
    Bounds bounds;
};

Bounds swept(const Bounds& local, double mesh_radius, const Motion& motion) {
    Bounds bounds;
    if (!motion.same_rotation) {
        Vec radius{mesh_radius, mesh_radius, mesh_radius};
        bounds.add(motion.first.position - radius);
        bounds.add(motion.first.position + radius);
        bounds.add(motion.last.position - radius);
        bounds.add(motion.last.position + radius);
        return bounds;
    }
    for (unsigned corner = 0; corner < 8; ++corner) {
        Vec v{(corner & 1) ? local.high.x : local.low.x, (corner & 2) ? local.high.y : local.low.y,
              (corner & 4) ? local.high.z : local.low.z};
        Vec p = motion.identity ? v : rotate(motion.first.rotation, v);
        bounds.add(p + motion.first.position);
        bounds.add(p + motion.last.position);
    }
    return bounds;
}

Bounds swept(const Mesh& mesh, const Motion& motion) {
    return swept(mesh.bvh.nodes.front().bounds, mesh.radius, motion);
}

struct Snapshot {
    uint64_t begin{}, end{};
    std::vector<Instance> instances, staging;
    Bvh bvh;

    void refit() { bvh.refit([&](uint32_t i) { return instances[i].bounds; }); }
};

bool instance_from(const std::vector<std::shared_ptr<Mesh>>& meshes, const LvInstance& raw, Instance& obj) {
    obj = {raw.instance_id, raw.mesh_id, {}, {}};
    if (obj.mesh >= meshes.size() || !obj.pose.setup(raw.start, raw.end)) return false;
    obj.bounds = swept(*meshes[obj.mesh], obj.pose);
    return finite(obj.bounds.low) && finite(obj.bounds.high);
}

struct Contact {
    LvEcho echo;
    double diffuse;
    double transmission;
};

#include "contacts.inc"

}  // namespace

struct LvScene {
    std::vector<std::shared_ptr<Mesh>> meshes;
    Snapshot snapshot;
};

LvScene* lv_create(void) { return new (std::nothrow) LvScene; }
void lv_destroy(LvScene* scene) { delete scene; }

namespace {
int32_t append_mesh(LvScene& scene, std::shared_ptr<Mesh> mesh, uint32_t& mesh_id) {
    try {
        const auto id = static_cast<uint32_t>(scene.meshes.size());
        scene.meshes.push_back(std::move(mesh));
        mesh_id = id;
        return LV_OK;
    } catch (...) {
        return LV_NO_MEMORY;
    }
}

int32_t add_mesh(LvScene* scene, const LvVec3* vertices, uint32_t vertex_count,
                 const LvTriangle* triangles, uint32_t triangle_count, uint32_t* mesh_id, bool immutable) {
    if (!scene || !vertices || !triangles || !mesh_id || vertex_count == 0 || triangle_count == 0)
        return LV_BAD_ARGUMENT;
    if (scene->meshes.size() == UINT32_MAX) return LV_CAPACITY;
    for (uint32_t i = 0; i < vertex_count; ++i)
        if (!finite(vertices[i])) return LV_BAD_ARGUMENT;
    try {
        Mesh mesh;
        mesh.vertex_count = vertex_count;
        mesh.immutable = immutable;
        mesh.triangles.reserve(triangle_count);
        std::vector<Bounds> boxes;
        boxes.reserve(triangle_count);
        std::vector<bool> radius_done(vertex_count <= triangle_count ? vertex_count : 0);
        for (uint32_t i = 0; i < triangle_count; ++i) {
            const auto& t = triangles[i];
            if (t.i0 >= vertex_count || t.i1 >= vertex_count || t.i2 >= vertex_count ||
                !(t.reflectance >= 0 && t.reflectance <= 1) || !(t.transmission >= 0 && t.transmission <= 1))
                return LV_BAD_ARGUMENT;
            Vec a = vertices[t.i0], b = vertices[t.i1], c = vertices[t.i2];
            const auto facet = make_triangle(a, b, c);
            if (!std::isfinite(facet.area)) return LV_BAD_ARGUMENT;
            mesh.triangles.push_back({facet, t});
            Bounds box;
            box.add(a); box.add(b); box.add(c);
            boxes.push_back(box);
            if (radius_done.empty()) {
                mesh.radius = std::max({mesh.radius, length(a), length(b), length(c)});
            } else {
                for (uint32_t index : {t.i0, t.i1, t.i2}) {
                    if (radius_done[index]) continue;
                    mesh.radius = std::max(mesh.radius, length(vertices[index]));
                    radius_done[index] = true;
                }
            }
        }
        if (!std::isfinite(mesh.radius)) return LV_BAD_ARGUMENT;
        mesh.bvh.build<M04_MESH_SAH>(boxes);
        return append_mesh(*scene, std::make_shared<Mesh>(std::move(mesh)), *mesh_id);
    } catch (...) {
        return LV_NO_MEMORY;
    }
}
}  // namespace

int32_t lv_add_mesh(LvScene* scene, const LvVec3* vertices, uint32_t vertex_count,
                    const LvTriangle* triangles, uint32_t triangle_count, uint32_t* mesh_id) {
    return add_mesh(scene, vertices, vertex_count, triangles, triangle_count, mesh_id, false);
}

int32_t lv_add_static_mesh(LvScene* scene, const LvVec3* vertices, uint32_t vertex_count,
                           const LvTriangle* triangles, uint32_t triangle_count, uint32_t* mesh_id) {
    return add_mesh(scene, vertices, vertex_count, triangles, triangle_count, mesh_id, true);
}

int32_t lv_attach_static_mesh(LvScene* scene, const LvScene* source, uint32_t source_id, uint32_t* mesh_id) {
    if (!scene || !source || !mesh_id || source_id >= source->meshes.size() ||
        !source->meshes[source_id]->immutable) return LV_BAD_ARGUMENT;
    if (scene->meshes.size() == UINT32_MAX) return LV_CAPACITY;
    return append_mesh(*scene, source->meshes[source_id], *mesh_id);
}

int32_t lv_update_mesh_vertices(LvScene* scene, uint32_t mesh_id,
                                const LvVec3* start_vertices, const LvVec3* end_vertices,
                                uint32_t vertex_count, uint64_t begin_ns, uint64_t end_ns) {
    if (!scene || mesh_id >= scene->meshes.size() || !start_vertices || !end_vertices || begin_ns >= end_ns)
        return LV_BAD_ARGUMENT;
    Mesh& mesh = *scene->meshes[mesh_id];
    if (mesh.immutable || vertex_count != mesh.vertex_count) return LV_BAD_ARGUMENT;
    Snapshot& state = scene->snapshot;
    try {
        mesh.staging.resize(vertex_count);
    } catch (...) {
        return LV_NO_MEMORY;
    }
    Bounds limit;
    double radius_squared = 0.0;
    // This ceiling keeps both the cross product and its squared length finite.
    constexpr double MaxCoordinate = 1e75;
    auto supported = [](Vec v) {
        return std::abs(v.x) <= MaxCoordinate && std::abs(v.y) <= MaxCoordinate && std::abs(v.z) <= MaxCoordinate;
    };
    for (uint32_t i = 0; i < vertex_count; ++i) {
        Vec first = start_vertices[i], last = end_vertices[i];
        if (!supported(first) || !supported(last)) return LV_BAD_ARGUMENT;
        mesh.staging[i] = {first, last};
        limit.add(first);
        limit.add(last);
        radius_squared = std::max({radius_squared, dot(first, first), dot(last, last)});
    }
    double radius = std::sqrt(radius_squared);
    for (const Instance& obj : state.instances) {
        if (obj.mesh != mesh_id) continue;
        auto world = swept(limit, radius, obj.pose);
        if (!finite(world.low) || !finite(world.high)) return LV_BAD_ARGUMENT;
    }
    mesh.frames.swap(mesh.staging);
    mesh.begin = begin_ns;
    mesh.end = end_ns;
    mesh.radius = radius;
    mesh.bvh.refit([&](uint32_t i) {
        const auto& t = mesh.triangles[i].source;
        Bounds local;
        for (uint32_t v : {t.i0, t.i1, t.i2}) {
            local.add(mesh.frames[v].first);
            local.add(mesh.frames[v].last);
        }
        return local;
    });
    bool changed = false;
    for (Instance& obj : state.instances) {
        if (obj.mesh != mesh_id) continue;
        obj.bounds = swept(mesh, obj.pose);
        changed = true;
    }
    if (changed) state.refit();
    return LV_OK;
}

int32_t lv_set_snapshot(LvScene* scene, uint64_t begin_ns, uint64_t end_ns,
                        const LvInstance* instances, uint32_t count) {
    if (!scene || begin_ns >= end_ns || (count != 0 && !instances)) return LV_BAD_ARGUMENT;
    try {
        Snapshot next;
        next.begin = begin_ns;
        next.end = end_ns;
        next.instances.reserve(count);
        std::vector<Bounds> boxes;
        std::vector<uint32_t> ids;
        boxes.reserve(count);
        ids.reserve(count);
        for (uint32_t i = 0; i < count; ++i) {
            Instance obj;
            if (!instance_from(scene->meshes, instances[i], obj)) return LV_BAD_ARGUMENT;
            boxes.push_back(obj.bounds);
            ids.push_back(obj.id);
            next.instances.push_back(obj);
        }
        std::sort(ids.begin(), ids.end());
        if (std::adjacent_find(ids.begin(), ids.end()) != ids.end()) return LV_BAD_ARGUMENT;
        next.bvh.build<M04_INSTANCE_SAH>(boxes);
        scene->snapshot = std::move(next);
        return LV_OK;
    } catch (...) {
        return LV_NO_MEMORY;
    }
}

int32_t lv_refit_snapshot(LvScene* scene, uint64_t begin_ns, uint64_t end_ns,
                          const LvInstance* instances, uint32_t count) {
    if (!scene || begin_ns >= end_ns || (count != 0 && !instances)) return LV_BAD_ARGUMENT;
    Snapshot& state = scene->snapshot;
    if (state.begin >= state.end || count != state.instances.size()) return LV_BAD_ARGUMENT;
    try {
        state.staging.resize(count);
    } catch (...) {
        return LV_NO_MEMORY;
    }
    for (uint32_t i = 0; i < count; ++i) {
        if (instances[i].instance_id != state.instances[i].id || instances[i].mesh_id != state.instances[i].mesh ||
            !instance_from(scene->meshes, instances[i], state.staging[i])) return LV_BAD_ARGUMENT;
    }
    state.instances.swap(state.staging);
    state.begin = begin_ns;
    state.end = end_ns;
    state.refit();
    return LV_OK;
}

namespace {
constexpr uint64_t ColumnNs = 55296, LaserNs = 2304, TurnNs = 100000000;
constexpr std::array<int, 16> Elevation{-15, 1, -13, 3, -11, 5, -9, 7, -7, 9, -5, 11, -3, 13, -1, 15};

uint64_t first_shot(uint64_t time) {
    uint64_t in_column = (time % ColumnNs + LaserNs - 1) / LaserNs;
    return (time / ColumnNs) * Elevation.size() + std::min(in_column, uint64_t{Elevation.size()});
}
}  // namespace

int32_t lv_vlp16_schedule(uint64_t begin_ns, uint64_t end_ns, LvShot* out,
                         uint32_t capacity, uint64_t* needed) {
    if (!needed || begin_ns > end_ns || (!out && capacity != 0)) return LV_BAD_ARGUMENT;
    const uint64_t first = first_shot(begin_ns), last = first_shot(end_ns);
    *needed = last - first;
    if (!out) return LV_OK;
    if (*needed > capacity) return LV_CAPACITY;
    constexpr double Rad = std::numbers::pi / 180.0;
    constexpr double NsToAzimuth = 2.0 * std::numbers::pi / TurnNs;
    const auto channel = [] {
        std::array<std::pair<double, double>, Elevation.size()> values;
        for (size_t i = 0; i < Elevation.size(); ++i) {
            double el = Elevation[i] * Rad;
            values[i] = {std::cos(el), std::sin(el)};
        }
        return values;
    }();
    for (uint64_t id = first; id < last; ++id) {
        uint32_t laser = static_cast<uint32_t>(id % Elevation.size());
        uint64_t time = id / Elevation.size() * ColumnNs + laser * LaserNs;
        double az = (time % TurnNs) * NsToAzimuth;
        auto [cos_el, sin_el] = channel[laser];
        out[id - first] = {id, time, {std::sin(az) * cos_el, std::cos(az) * cos_el, sin_el},
                           laser, static_cast<uint32_t>((Elevation[laser] + 15) / 2)};
    }
    return LV_OK;
}

int32_t lv_sensor_rays(const LvShot* shots, uint32_t count, uint64_t begin_ns, uint64_t end_ns,
                       const LvPose* start, const LvPose* end, LvRay* out) {
    if (begin_ns >= end_ns || !start || !end || (count != 0 && (!shots || !out))) return LV_BAD_ARGUMENT;
    Motion motion;
    if (!motion.setup(*start, *end)) return LV_BAD_ARGUMENT;
    for (uint32_t i = 0; i < count; ++i)
        if (shots[i].time_ns < begin_ns || shots[i].time_ns > end_ns || !finite(shots[i].local_direction))
            return LV_BAD_ARGUMENT;
    double inverse_span = 1.0 / static_cast<double>(end_ns - begin_ns);
    for (uint32_t i = 0; i < count; ++i) {
        const auto& shot = shots[i];
        LvPose pose = motion.at(static_cast<double>(shot.time_ns - begin_ns) * inverse_span);
        out[i] = {shot.time_ns, pose.position, motion.identity ? shot.local_direction : rotate(pose.rotation, shot.local_direction)};
    }
    return LV_OK;
}

namespace {

bool valid_gates(const LvOptics& gates) {
    return std::isfinite(gates.max_range_m) && gates.min_range_m >= 0 && gates.min_range_m < gates.max_range_m &&
           gates.min_signal >= 0 && std::isfinite(gates.min_signal);
}

uint32_t prepare_ray(const Snapshot& state, const LvRay& raw, Vec& direction) {
    double norm2 = dot(raw.direction, raw.direction);
    if (!finite(raw.origin) || !std::isfinite(norm2) || norm2 < 1e-24) return LV_RESULT_BAD_RAY;
    if (state.begin >= state.end || raw.time_ns < state.begin || raw.time_ns > state.end)
        return LV_RESULT_OUTSIDE_SNAPSHOT;
    direction = std::abs(norm2 - 1.0) <= 1e-12 ? raw.direction : raw.direction * (1.0 / std::sqrt(norm2));
    return 0;
}

template<bool Pulse> void trace_contacts(const LvScene& scene, uint64_t time, double pose_fraction,
                                         const Ray& world, Contacts& contacts) {
    const Snapshot& state = scene.snapshot;
    WORK(trace_rays);
    state.bvh.trace(world, contacts.far, [&](uint32_t object_index) {
        const Instance& obj = state.instances[object_index];
        WORK(instance_bounds);
        if (!world.intersects(obj.bounds, contacts.far)) return;
        WORK(mesh_entries);
        const Mesh& mesh = *scene.meshes[obj.mesh];
        LvPose pose = obj.pose.at(pose_fraction);
        Vec origin = world.origin - pose.position;
        const Ray local = obj.pose.identity ? world.relocated(origin) :
                          Ray{rotate(inverse(pose.rotation), origin), rotate(inverse(pose.rotation), world.direction)};
        const RayProjection projected(local);
        bool deformed = !mesh.frames.empty();
        double vertex_fraction = deformed ? fraction_at(time, mesh.begin, mesh.end) : 0.0;
        mesh.bvh.trace<true>(local, contacts.far, [&](uint32_t index) {
            const Primitive& prim = mesh.triangles[index];
            const auto& t = prim.source;
            Triangle sampled;
            const Triangle* triangle = &prim.rest;
            if (deformed) {
                sampled = make_triangle(mesh.frames[t.i0].at(vertex_fraction),
                                        mesh.frames[t.i1].at(vertex_fraction), mesh.frames[t.i2].at(vertex_fraction));
                triangle = &sampled;
            }
            WORK(triangle_tests);
            double range = triangle->intersect(projected, contacts.far);
            if (!std::isfinite(range)) return;
            WORK(triangle_hits);
            Vec normal = obj.pose.identity ? triangle->normal : rotate(pose.rotation, triangle->normal);
            double reflectance = Pulse ? std::min(double(t.reflectance), 1.0 - t.transmission) : t.reflectance;
            double diffuse = reflectance * std::min(1.0, std::abs(dot(triangle->normal, local.direction)));
            // Canonicalize signed zeros before normal-based tie breaking.
            normal = {normal.x == 0 ? 0 : normal.x, normal.y == 0 ? 0 : normal.y, normal.z == 0 ? 0 : normal.z};
            contacts.insert({{range, 0.0, normal, obj.id, t.surface_id}, diffuse, t.transmission});
        });
    });
}

constexpr uint32_t BeamSamples = 5;
constexpr uint32_t MaxPulseContacts = LV_MAX_CONTACTS * BeamSamples;

struct PulseContact {
    LvEcho echo;
    uint32_t order;
};

uint64_t mix(uint64_t x) {
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ull;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebull;
    return x ^ (x >> 31);
}

double unit(uint64_t x) { return (static_cast<double>(x >> 11) + 0.5) * 0x1.0p-53; }

bool result_order(const LvEcho& a, const LvEcho& b) {
    if (a.distance_m != b.distance_m) return a.distance_m < b.distance_m;
    if (a.instance_id != b.instance_id) return a.instance_id < b.instance_id;
    return a.surface_id < b.surface_id;
}

void resolve_pulse(std::array<PulseContact, MaxPulseContacts>& pool, uint32_t count, uint64_t shot_key,
                   const LvPulseOptics& optics, LvResult& result) {
    if (count == 0) return;
    std::sort(pool.begin(), pool.begin() + count, [](const PulseContact& a, const PulseContact& b) {
        if (result_order(a.echo, b.echo)) return true;
        if (result_order(b.echo, a.echo)) return false;
        return a.order < b.order;
    });
    std::array<LvEcho, MaxPulseContacts> echoes;
    uint32_t found = 0, strongest = 0, second = 0;
    for (uint32_t i = 0; i < count;) {
        const LvEcho& first = pool[i++].echo;
        double power = first.signal, range = first.distance_m;
        const LvEcho* representative = &first;
        while (i < count) {
            double separation = pool[i].echo.distance_m - first.distance_m;
            if (separation != 0 && separation >= optics.range_resolution_m) break;
            const auto& next = pool[i++].echo;
            power += next.signal;
            range = std::lerp(range, next.distance_m, next.signal / power);
            if (next.signal > representative->signal) representative = &next;
        }
        if (power < optics.gates.min_signal) continue;
        echoes[found] = *representative;
        echoes[found].distance_m = range;
        echoes[found].signal = power;
        if (power > echoes[strongest].signal) {
            second = strongest;
            strongest = found;
        } else if (found > 0 && (second == strongest || power > echoes[second].signal)) {
            second = found;
        }
        ++found;
    }
    if (found == 0) return;
    auto emit = [&](uint32_t index) {
        LvEcho echo = echoes[index];
        if (optics.range_noise_sigma_m != 0) {
            uint64_t echo_key = mix(shot_key + index * 0x9e3779b97f4a7c15ull);
            double z = std::sqrt(-2.0 * std::log(unit(mix(echo_key + 1)))) *
                       std::cos(2.0 * std::numbers::pi * unit(mix(echo_key + 2)));
            echo.distance_m = std::clamp(echo.distance_m + z * optics.range_noise_sigma_m,
                                         optics.gates.min_range_m, optics.gates.max_range_m);
        }
        result.echoes[result.echo_count++] = echo;
    };
    if (optics.return_mode == LV_PULSE_ALL) {
        for (uint32_t i = 0; i < std::min(found, uint32_t{LV_MAX_ECHOES}); ++i) emit(i);
        if (found > LV_MAX_ECHOES) result.flags |= LV_RESULT_ECHO_LIMIT;
    } else if (optics.return_mode == LV_PULSE_FIRST) {
        emit(0);
    } else if (optics.return_mode == LV_PULSE_LAST) {
        emit(found - 1);
    } else {
        emit(strongest);
        if (optics.return_mode == LV_PULSE_STRONGEST_AND_LAST && found > 1)
            emit(strongest == found - 1 ? second : found - 1);
    }
    std::sort(result.echoes, result.echoes + result.echo_count, result_order);
}

}  // namespace

int32_t lv_trace(const LvScene* scene, const LvRay* rays, uint32_t count,
                 const LvOptics* optics, LvResult* out) {
    if (!scene || !optics || (count != 0 && (!rays || !out)) || !valid_gates(*optics)) return LV_BAD_ARGUMENT;
    const Snapshot& state = scene->snapshot;
    double inverse_span = state.begin < state.end ? 1.0 / static_cast<double>(state.end - state.begin) : 0.0;
    for (uint32_t i = 0; i < count; ++i) {
        LvResult& result = out[i];
        result = {};
        const LvRay& raw = rays[i];
        Vec direction;
        result.flags = prepare_ray(state, raw, direction);
        if (result.flags != 0) continue;
        Ray world{raw.origin, direction};
        double fraction = static_cast<double>(raw.time_ns - state.begin) * inverse_span;
        Contacts contacts(optics->max_range_m);
        trace_contacts<false>(*scene, raw.time_ns, fraction, world, contacts);
        contacts.finalize(false);
        if (contacts.limited) result.flags |= LV_RESULT_CONTACT_LIMIT;
        for (uint32_t c = 0; c < contacts.count; ++c) {
            const auto& item = contacts.items[c];
            const auto& hit = *item.hit;
            double range = hit.echo.distance_m;
            double power = (item.incoming * item.incoming) * hit.diffuse / (range * range);
            if (range >= optics->min_range_m && power > 0 && power >= optics->min_signal) {
                if (result.echo_count == LV_MAX_ECHOES) {
                    result.flags |= LV_RESULT_ECHO_LIMIT;
                    break;
                }
                LvEcho echo = hit.echo;
                echo.signal = power;
                result.echoes[result.echo_count++] = echo;
            }
        }
    }
    return LV_OK;
}

int32_t lv_trace_pulses(const LvScene* scene, const LvPulse* pulses, uint32_t count,
                        const LvPulseOptics* optics, LvResult* out) {
    constexpr double MaxPowerScale = std::numeric_limits<double>::max() / MaxPulseContacts * RayStart * RayStart;
    auto nonnegative = [](double value) { return value >= 0 && std::isfinite(value); };
    if (!scene || !optics || (count != 0 && (!pulses || !out)) || !valid_gates(optics->gates) ||
        !(optics->beam_half_angle_rad >= 0 && optics->beam_half_angle_rad < std::numbers::pi / 2) ||
        !nonnegative(optics->range_resolution_m) || !nonnegative(optics->extinction_per_m) ||
        !(optics->power_scale >= 0 && optics->power_scale <= MaxPowerScale) ||
        !nonnegative(optics->range_noise_sigma_m) || optics->return_mode > LV_PULSE_LAST ||
        optics->reserved != 0) return LV_BAD_ARGUMENT;
    const double sample_radius = std::tan(optics->beam_half_angle_rad) * std::sqrt(5.0 / 8.0);
    const double sample_weight = sample_radius > 0 ? 1.0 / BeamSamples : 1.0;
    const Snapshot& state = scene->snapshot;
    for (uint32_t i = 0; i < count; ++i) {
        auto& result = out[i];
        result = {};
        const auto& pulse = pulses[i];
        Vec direction;
        result.flags = prepare_ray(state, pulse.ray, direction);
        if (result.flags != 0) continue;
        uint64_t shot_key = mix(pulse.shot_id ^ mix(optics->seed));
        double t = fraction_at(pulse.ray.time_ns, state.begin, state.end);
        std::array<PulseContact, MaxPulseContacts> pool;
        uint32_t pool_count = 0;
        auto sample = [&](Vec outgoing) {
            Contacts contacts(optics->gates.max_range_m);
            trace_contacts<true>(*scene, pulse.ray.time_ns, t, Ray{pulse.ray.origin, outgoing}, contacts);
            contacts.finalize(true);
            if (contacts.limited) result.flags |= LV_RESULT_CONTACT_LIMIT;
            for (uint32_t c = 0; c < contacts.count; ++c) {
                const auto& item = contacts.items[c];
                const Contact* chosen = item.hit;
                double range = chosen->echo.distance_m;
                double extinction = optics->extinction_per_m == 0 ? 1.0 : std::exp(-2.0 * (optics->extinction_per_m * range));
                double power = optics->power_scale * sample_weight * item.incoming * item.incoming * chosen->diffuse *
                               extinction / range / range;
                if (range >= optics->gates.min_range_m && power > 0) {
                    pool[pool_count] = {chosen->echo, pool_count};
                    pool[pool_count++].echo.signal = power;
                }
            }
        };
        sample(direction);
        if (sample_radius > 0) {
            Vec axis = std::abs(direction.z) < 0.9 ? Vec{0, 0, 1} : Vec{1, 0, 0};
            Vec u = cross(axis, direction);
            u = u * (1.0 / std::sqrt(dot(u, u)));
            Vec v = cross(direction, u);
            double phase = 2.0 * std::numbers::pi * unit(shot_key);
            double s = std::sin(phase), c = std::cos(phase);
            Vec u_step = (u * c + v * s) * sample_radius, v_step = (v * c - u * s) * sample_radius;
            double scale = 1.0 / std::sqrt(1.0 + sample_radius * sample_radius);
            for (Vec d : {u_step, v_step, u_step * -1.0, v_step * -1.0})
                sample((direction + d) * scale);
        }
        resolve_pulse(pool, pool_count, shot_key, *optics, result);
    }
    return LV_OK;
}
