#ifndef SOFTBODY_V_LAB_CCD_H
#define SOFTBODY_V_LAB_CCD_H

#include "math3.h"

#include <array>
#include <vector>

namespace ccd {
using Triangle = std::array<SbVec3, 3>;
using Weights = std::array<double, 3>;

struct Box { SbVec3 lo, hi; };
struct Plane { SbVec3 point, normal; };
struct StaticTriangle { Triangle vertices; Plane plane; Box bounds; };

enum class Feature { Point, StaticVertex, Edges };
struct Hit {
    double time = 2;
    uint32_t triangle = 0;
    Weights weights{};
    Feature feature = Feature::Point;
    explicit operator bool() const { return time <= 1; }
};

bool same_plane(const Plane& a, const Plane& b);

class World {
    struct Node { Box bounds; uint32_t begin, end, right; };
    std::vector<StaticTriangle> triangles;
    std::vector<uint32_t> order;
    std::vector<Node> tree;

    uint32_t build(uint32_t begin, uint32_t end);
    template<class Visitor>
    void visit(uint32_t n, const Box& bounds, SbCcdStats& stats, const Visitor& visitor) const;

public:
    World() = default;
    explicit World(const std::vector<SbWorldTriangle>& input);
    bool empty() const { return triangles.empty(); }
    bool overlaps_body(const std::vector<SbVec3>& from, const std::vector<SbVec3>& to, SbCcdStats& stats) const;
    const Plane& plane(uint32_t t) const { return triangles[t].plane; }
    Hit point(SbVec3 from, SbVec3 to, SbCcdStats& stats) const;
    void face(const Triangle& from, const Triangle& to, const std::array<Hit, 3>& point_hits,
              std::vector<Hit>& hits, SbCcdStats& stats) const;
};
}

#endif
