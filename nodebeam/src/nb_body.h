// Procedural node-beam body shell shared by the offline car (nb_vehicle.cpp) and by the
// native module that deforms an existing vehicle (nb_capi.cpp).
//
// The shell is a set of transverse stations, front to back. Each station carries up to
// three rows of nodes (low = floor and rails, mid = bonnet, belt line and boot, high =
// cowl and roof). Two consecutive stations bound a "bay". The longitudinal crush force
// of a bay is prescribed in newtons and shared between its beams, so the crush curve does
// not depend on how many nodes the grid has.
#pragma once
#include <array>
#include <set>
#include <utility>
#include <vector>

#include "nb.h"

namespace nb {

enum Zone { Z_BUMPER = 1, Z_CRUMPLE, Z_FIREWALL, Z_CABIN, Z_ROOF, Z_GLASS, Z_REAR, Z_ENGINE, Z_MOUNT,
            Z_SUSP, Z_KNUCKLE, Z_HUB, Z_TYRE, Z_PIVOT, Z_COUNT };
const char* zoneName(int z);

Material makeMaterial(double k, double c, double deform, double strength, int zone, double cap = INF);

// Adds beams once per node pair.
struct Builder {
    Sim& s;
    std::set<std::pair<int, int>> seen;
    explicit Builder(Sim& sim) : s(sim) {}
    int beam(int a, int b, const Material& m);
};

enum Level { LOW = 0, MID = 1, HIGH = 2, DOOR = 3 };  // DOOR: door skin at bumper height, one node per side

struct BodyStation {
    double x;
    int nLow, nMid, nHigh;      // nodes per row (0 = no row)
    double yl, zl, ym, zm, yh, zh;  // half width and height of each row
};

struct BodyShape {
    std::vector<BodyStation> st;  // front to back
    int firewall = 6, aPillar = 7, bPillar = 8, bulkhead = 9;  // station indices
    double doorZ = 0.56, doorBulge = 0.03;  // height of the door row, and how far it stands out of the sill-belt line
};

BodyShape compactShape();  // the NB-Compact hatchback (original design)

struct BodyParams {
    double mass = 726, xCog = 0.14;  // kg carried by the grid, longitudinal position of its CoG
    // Longitudinal crush force of the first (bumper) and last (firewall) front bay, N. Between
    // them the force rises linearly with depth: that is what a linear residual-crush law
    // (Campbell, v = b0 + b1 C) requires of the structure.
    double crushF0 = 90e3, crushF1 = 200e3;
    double rearF0 = 130e3, rearF1 = 90e3;  // same for the rear, from the bumper to the bulkhead
    double cabinRatio = 2.2;      // survival cell capacity relative to crushF1 (HYPOTHESIS)
    double sideForce = 20e3;      // lateral yield force of one side pillar at belt height, N (HYPOTHESIS)
    double doorForce = 6e3;       // lateral yield force of the door structure per station at bumper height, N (HYPOTHESIS)
    double doorMembrane = 0.65;   // strength of the beams that hang the door between sill, belt and pillars
    double pillarForce = 4e3;     // force that folds an upper pillar, N: sets the strength of the roof (HYPOTHESIS)
    double bayStiffness = 6.0e7;  // axial stiffness of one bay, N/m
    // The first and last bays stand for the bumper system (cover, foam, crush cans): softer, so
    // that a low-speed hit is partly given back, and stiffening as it is crushed.
    double bumperStiffness = 3.0e6;
    double springGrowth = 1.5, springMax = 7.0e6;
    double damping = 450;         // N/(m/s) per beam
    double tensionRatio = 3.0;    // stretching against folding threshold of the body members
    double cap = 2.0;             // hardened threshold limit, in units of the initial one
    double minRest = 0.18;        // solid height of a crushed beam, fraction of its length
    double solidVolume = 0.22;    // volume fraction at which a crushed cell becomes a solid block
    double solidBulk = 8.0e6, solidDamp = 6.0e3;
};

// Panes of glass; the numbers are the window indices GTA V uses.
enum Pane { G_FRONT_LEFT = 0, G_FRONT_RIGHT = 1, G_REAR_LEFT = 2, G_REAR_RIGHT = 3, G_WINDSCREEN = 6, G_TAILGATE = 7 };

struct Body {
    BodyShape shape;
    std::vector<std::array<std::vector<int>, 4>> grid;  // [station][level], left (+y) to right
    std::vector<int> nodes;
    std::vector<int> glassBeams, glassPane;  // beams that stand for the glass, and the pane of each
    int outer(int st, int lv, int side) const {  // side 0 = left, 1 = right; -1 if the row is missing
        const std::vector<int>& r = grid[st][lv];
        return r.empty() ? -1 : side == 0 ? r.front() : r.back();
    }
};

// Engine and gearbox: a stiff block on breakable mounts, loaded by the radiator pack on its
// outboard side and pushed against the wall of the cabin on the other.
struct EngineParams {
    double x = 1.30, mass = 144;                 // m, kg
    double halfLength = 0.25, halfWidth = 0.28;  // m
    double z0 = 0.34, z1 = 0.70;                 // bottom and top, m
    bool rear = false;                           // behind the cabin instead of ahead of it
};

struct Engine {
    std::vector<int> nodes;
    int mountBegin = 0, mountEnd = 0;  // range of the mount beams
};

Engine addEngine(Sim& sim, Builder& B, const Body& body, const BodyParams& P, const EngineParams& E, V3 origin);

// Outer surface of the body (front face, sides, bonnet, roof, tail, floor) for skin contacts.
Skin bodySkin(const Sim& sim, const Body& body);

Body buildBody(Sim& sim, Builder& B, const BodyShape& shape, const BodyParams& P, V3 origin);

}  // namespace nb
