// NodeBeam: a node-beam soft-body simulator written from BeamNG's public
// documentation (no BeamNG code or data is used). Single-threaded, fixed step,
// deterministic for a given compiler and flags.
#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <vector>

namespace nb {

constexpr double INF = std::numeric_limits<double>::infinity();
constexpr double GRAV = 9.81;
constexpr double PI = 3.14159265358979323846;

struct V3 {
    double x = 0, y = 0, z = 0;
    V3() = default;
    V3(double a, double b, double c) : x(a), y(b), z(c) {}
    V3 operator+(const V3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    V3 operator-(const V3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    V3 operator*(double s) const { return {x * s, y * s, z * s}; }
    V3 operator/(double s) const { return {x / s, y / s, z / s}; }
    V3 operator-() const { return {-x, -y, -z}; }
    V3& operator+=(const V3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    V3& operator-=(const V3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
};
inline double dot(const V3& a, const V3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 cross(const V3& a, const V3& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double norm(const V3& a) { return std::sqrt(dot(a, a)); }
inline V3 unit(const V3& a) { double n = norm(a); return n > 1e-12 ? a / n : V3(0, 0, 0); }

// Beam types documented for JBeam: NORMAL, BOUNDED, SUPPORT, ANISOTROPIC, HYDRO (+ others not used here).
enum class BeamType : uint8_t { Normal, Bounded, Support, Anisotropic, Hydro };

// Parameter set named after the JBeam beam arguments.
struct Material {
    BeamType type = BeamType::Normal;
    double beamSpring = 4300000;   // N/m (JBeam default)
    double beamDamp = 580;         // N/(m/s) (JBeam default)
    double beamDeform = 220000;    // N, force at which plastic deformation starts (JBeam default)
    double beamStrength = INF;     // N, force at which the beam breaks (JBeam default FLT_MAX)
    double deformLimitStress = INF;     // N, cap on the hardened deform threshold
    double deformLimit = INF;           // max plastic shortening, fraction of spawn length
    double deformLimitExpansion = INF;  // max plastic lengthening, fraction of spawn length
    double precompression = 1.0;        // rest length = spawn length * precompression
    // Extension: thin sheet folds at a fraction of the force that tears or stretches it, so the
    // threshold in tension can be higher than beamDeform (ratio 1 = JBeam semantics).
    double tensionRatio = 1.0;
    double minRestRatio = 0.0;          // crushed beams stop flowing at this fraction of spawn length
    // Extension to the JBeam semantics (off by default): a member that has been shortened gets
    // stiffer, k = beamSpring * (spawn length / rest length)^springGrowth, limited to springMax.
    // Exponent 1 is the k = EA/L of a shorter member; it sets how much a deep crush springs back.
    double springGrowth = 0.0, springMax = INF;
    // ANISOTROPIC: separate spring/damp in expansion; transitionZone blends them (fraction of L0)
    double springExpansion = -1, dampExpansion = -1, transitionZone = 0;
    // BOUNDED: rebound damping and limits beyond [Lmin, Lmax] (set by the builder, metres)
    double dampRebound = -1, limitSpring = 0, limitDamp = 0;
    double shortRange = INF, longRange = INF;  // allowed travel from rest length before the limit
    bool edgeCollision = false;  // the beam's segment collides with thin static shapes (poles)
    int dampGroup = -1;          // damping multiplied by Sim::dampScale[dampGroup] (rate-independent tyre loss)
    int zone = 0;  // reporting group
};

struct Node {
    V3 p, v, f, p0, vPrev;
    double m = 1, im = 1;
    double frictionCoef = 1, slidingFrictionCoef = 1;  // multipliers (rolling/static, sliding)
    bool loadSensitive = false;                        // tyre tread node
    double noLoadCoef = 1, fullLoadCoef = 0, loadSensitivitySlope = 0;
    double stribeckVelMult = 1, stribeckExponent = 1.75;
    bool collision = true;
    double contactZeta = -1;   // per-node contact damping ratio (< 0: use Sim::contactZeta)
    double contactShare = 1;   // share of the node's contact stiffness kept by the node itself (see TreadArc)
    int dampGroup = -1;        // contact damping multiplied by Sim::dampScale[dampGroup]
    int part = 0;
};

struct Beam {
    int a = 0, b = 0;
    Material m;
    double L0 = 0, Lorig = 0;   // current rest length, spawn rest length
    double k = 0;               // current stiffness (beamSpring unless springGrowth is used)
    double defC = INF, defT = INF;  // current deform thresholds in compression / tension
    double Lmin = 0, Lmax = INF;    // bounded limits (absolute lengths)
    int hydroInput = -1;
    double hydroGain = 0;           // L0 = Lorig * (1 + gain * input)
    bool broken = false;
    double plasticWork = 0;         // J dissipated in plastic flow
    double set = 0;                 // HYDRO: permanent change of length, added to the commanded one
    double dampJ = 0;               // impulse of the damping during this step (N s), for the energy books
    double force = 0;               // last axial force, tension positive
    double cDamp = 0;               // damping coefficient selected this step (applied implicitly)
    V3 u;                           // last unit axis
    double tBroken = -1;
};

struct Tri { int a, b, c; };

struct PressureGroup {
    std::vector<Tri> tris;
    double pGauge0 = 0, pAtm = 101325.0, V0 = 0;
    double V = 0, pGauge = 0;
    int part = 0;
};

// Closed hexahedral cell of crushable structure. Folded sheet metal cannot be flattened to
// zero thickness: below `solid` x its initial volume the cell pushes back like a compacted
// block. The force is the gradient of a function of the volume, so it conserves momentum and
// angular momentum. It also stops crushed layers from passing through each other.
// (Not a JBeam feature; it plays the part of self-collision between crushed layers.)
struct CrushCell {
    std::array<int, 8> n;    // a face (n0 n1 n2 n3) and the opposite face (n4 n5 n6 n7), same winding
    double V0 = 0, solid = 0.2;
    double bulk = 6e6;       // Pa per unit of relative volume below the solid limit
    double damp = 0;         // Pa s, active only below the limit while closing
    double V = 0;
};

// Tread between two neighbouring tyre nodes. A ring of 16 nodes is a polygon: contacts at
// the nodes only make it roll on corners. The arc carries `Sim::arcPoints` extra contact
// points on the circle through both nodes; they share the contact stiffness with the nodes.
struct TreadArc {
    int a, b;      // tread nodes
    int c0, c1;    // axle nodes (inner, outer): the circle's axis
    double sag;    // distance between the chord and the arc at mid-span
};

// Torsion bar, as in JBeam's `torsionbars`: resists the change of the angle between the planes
// (a b c) and (b c d) about the axis b-c. Anti-roll bar: b and c on the body, a and d on the arms.
struct TorsionBar {
    int a, b, c, d;
    double k;          // N m/rad
    double phi0 = 0;   // rest angle
    double strength;   // N m
    double torque = 0;
    bool broken = false;
};

// Skin of a deformable object: triangles whose normals point outwards, and the nodes that
// other skins must keep outside (JBeam "coltris": nodes collide with triangles, edges do not).
struct Skin {
    std::vector<Tri> tris;
    std::vector<int> nodes;
    double friction = 0.45;   // sheet metal on sheet metal
    int group = 0;            // skins of the same group never touch each other
};

struct SkinContact {
    int node;
    Tri t;
    double w[3];     // barycentric weights of the contact point
    V3 n;            // outward normal of the triangle
    double fn;
    V3 fDamp, fFric;
    double friction;
};

enum class Shape : uint8_t { Ground, Box, Cylinder };

struct Collider {
    Shape kind = Shape::Ground;
    V3 c;             // ground: ignored (z = c.z); box: centre; cylinder: base centre
    V3 half;          // box half extents (local x, y, z)
    double yaw = 0;   // box yaw about +z
    double radius = 0, height = 0;  // vertical cylinder
    double friction = 1.0;          // ground-model friction multiplier
    std::string name;
};

struct Contact {
    int node, collider;
    V3 n;
    double fn;
    V3 fDamp, fFric;
    int node2 = -1;     // second node of an arc contact
    double w2 = 0;      // barycentric weight of node2
    double share = 1;
};

struct Energy {
    double plastic = 0, damping = 0, friction = 0, contactDamping = 0, brakes = 0, external = 0;
    double lost() const { return plastic + damping + friction + contactDamping + brakes; }
};

struct Sim {
    double dt = 1.0 / 2000.0;  // BeamNG physics core rate: 2 kHz (BeamNG.tech technical paper, 2021)
    double t = 0;
    long long steps = 0;
    V3 gravity{0, 0, -GRAV};
    std::vector<Node> nodes;
    std::vector<Beam> beams;
    std::vector<PressureGroup> pressure;
    std::vector<CrushCell> cells;
    std::vector<TreadArc> arcs;
    std::vector<TorsionBar> bars;
    std::vector<Skin> skins;
    double skinOmega = 1000.0, skinZeta = 0.3;  // penalty contact between skins, on the reduced mass
    std::vector<SkinContact> skinContacts;
    double skinElastic = 0;       // energy stored in the skin contacts
    int arcPoints = 2;
    std::vector<double> dampScale;  // see Material::dampGroup and Node::dampGroup
    std::vector<Collider> colliders;
    std::vector<double> inputs = std::vector<double>(8, 0.0);  // hydro inputs
    double contactOmega = 1000.0;  // penalty contact natural frequency (rad/s), stiffness = m*omega^2
    double contactZeta = 1.0;      // penalty contact damping ratio
    Energy energy;
    bool books = true;             // keep the energy books (a few % of the time; the motion does not depend on them)
    std::vector<Contact> contacts;
    std::function<void(Sim&)> externalForces;  // powertrain, brakes, aero, rigs
    int brokenCount = 0;
    int edgeContacts = 0;  // beam-segment contacts in the last step

    int addNode(V3 p, double m, int part = 0);
    int addBeam(int a, int b, const Material& mat);
    void addCell(const std::array<int, 8>& n, double solid, double bulk, double damp);
    void addBar(int a, int b, int c, int d, double k, double strength = INF);
    void step();
    void run(double seconds) { long long n = (long long)std::llround(seconds / dt); for (long long i = 0; i < n; ++i) step(); }

    double kinetic() const;
    double potential() const;     // gravity + elastic beams + pressure gas + contact springs
    double elastic() const;
    double gasEnergy() const;
    // helpers
    V3 centerOfMass(const std::vector<int>& ids) const;
    V3 velocityOfMass(const std::vector<int>& ids) const;
    double mass(const std::vector<int>& ids) const;
    // Highest natural frequency of the beam network (rad/s), by power iteration on M^-1 K at the
    // current geometry. The semi-implicit Euler step is stable while omega * dt < 2.
    double maxOmega(int iterations = 200) const;
    void addForce(int i, const V3& f) { nodes[i].f += f; }
    void applyCouple(double torque, const V3& axis, const std::vector<int>& ids);

private:
    void beamForces();
    void pressureForces();
    void cellForces();
    void barForces();
    void contactForces();
    void skinForces();
    void frictionImpulses();
    void bookDissipation();
    void dampBeams();

    // state of the skin contacts
    struct SkinProbe {
        int node, skin, tri;
        bool inside;
        int c0, c1;      // candidate triangles: skinCand[c0..c1)
        double k = 0;    // contact stiffness, fixed while the contact lasts
        double skip = 0; // depth that carries no force: a node handed over to a deeper triangle must not gain energy
        double depth = 0;
    };
    std::vector<SkinProbe> skinProbes;
    std::vector<int> skinCand;
    void findSkinCandidates();
};

// Geometry helpers for colliders
bool penetration(const Collider& c, const V3& p, double& depth, V3& n);

}  // namespace nb
