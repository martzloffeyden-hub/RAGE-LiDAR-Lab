#include "nb_body.h"

#include <algorithm>
#include <cmath>

namespace nb {

const char* zoneName(int z) {
    static const char* names[] = {"none", "bumper", "crumple", "firewall", "cabin", "roof", "glass", "rear",
                                  "engine", "mount", "suspension", "knuckle", "hub", "tyre", "pivot"};
    return (z >= 0 && z < Z_COUNT) ? names[z] : "?";
}

Material makeMaterial(double k, double c, double deform, double strength, int zone, double cap) {
    Material m;
    m.edgeCollision = zone == Z_BUMPER || zone == Z_CRUMPLE || zone == Z_FIREWALL || zone == Z_CABIN || zone == Z_REAR;
    m.beamSpring = k;
    m.beamDamp = c;
    m.beamDeform = deform;
    m.beamStrength = strength;
    m.deformLimitStress = cap;
    m.zone = zone;
    return m;
}

int Builder::beam(int a, int b, const Material& m) {
    if (a < 0 || b < 0 || a == b) return -1;
    auto key = std::minmax(a, b);
    if (seen.count(key)) return -1;
    seen.insert(key);
    return s.addBeam(a, b, m);
}

BodyShape compactShape() {
    BodyShape s;
    // x, nodes per row (low, mid, high), then half width and height of each row
    s.st = {
        {+1.95, 5, 5, 0, 0.62, 0.32, 0.62, 0.58, 0, 0},           // 0 bumper face
        {+1.76, 5, 5, 0, 0.59, 0.30, 0.655, 0.68, 0, 0},
        {+1.57, 5, 5, 0, 0.565, 0.29, 0.68, 0.73, 0, 0},
        {+1.38, 5, 5, 0, 0.55, 0.28, 0.705, 0.77, 0, 0},
        {+1.20, 5, 5, 0, 0.55, 0.275, 0.727, 0.80, 0, 0},
        {+1.01, 5, 5, 0, 0.57, 0.26, 0.76, 0.84, 0, 0},
        {+0.82, 5, 5, 3, 0.78, 0.24, 0.80, 0.88, 0.70, 1.00},     // 6 firewall and cowl
        {+0.25, 5, 2, 3, 0.80, 0.24, 0.82, 0.90, 0.66, 1.36},     // 7 A-pillar top
        {-0.40, 5, 2, 3, 0.80, 0.24, 0.82, 0.92, 0.66, 1.38},     // 8 B-pillar
        {-0.95, 5, 5, 3, 0.56, 0.28, 0.81, 0.935, 0.635, 1.34},   // 9 rear seat bulkhead
        {-1.20, 5, 5, 3, 0.52, 0.30, 0.80, 0.94, 0.62, 1.32},
        {-1.43, 5, 5, 3, 0.55, 0.31, 0.76, 0.947, 0.61, 1.26},
        {-1.67, 5, 5, 3, 0.59, 0.325, 0.71, 0.954, 0.60, 1.18},
        {-1.90, 5, 5, 3, 0.62, 0.34, 0.66, 0.96, 0.58, 1.10},     // 13 rear bumper
    };
    return s;
}

namespace {

// lateral position of each column as a fraction of the half width, and its share of the load
// (the two inner columns are the longitudinal rails)
const std::vector<double>& columns(int n) {
    static const std::vector<double> c2 = {1, -1}, c3 = {1, 0, -1}, c5 = {1, 0.62, 0, -0.62, -1}, none;
    return n == 5 ? c5 : n == 3 ? c3 : n == 2 ? c2 : none;
}
double columnShare(int n, int j) {
    static const double c5[5] = {0.8, 1.3, 0.8, 1.3, 0.8};
    return n == 5 ? c5[j] : 1.0;
}

struct Cand { int a, b; double w; };

}  // namespace

Skin bodySkin(const Sim& sim, const Body& body) {
    Skin S;
    const int NS = (int)body.grid.size(), FW = body.shape.firewall;
    std::vector<char> used(sim.nodes.size(), 0);
    auto tri = [&](int a, int b, int c, const V3& out) {
        const V3 A = sim.nodes[a].p, N = cross(sim.nodes[b].p - A, sim.nodes[c].p - A);
        if (dot(N, out) < 0) std::swap(b, c);
        S.tris.push_back({a, b, c});
        for (int id : {a, b, c}) if (!used[id]) { used[id] = 1; S.nodes.push_back(id); }
    };
    auto quad = [&](int a, int b, int c, int d, const V3& out) {  // a-b-c-d around the face
        tri(a, b, c, out);
        tri(a, c, d, out);
    };
    auto sheet = [&](const std::vector<int>& p, const std::vector<int>& q, const V3& out) {  // rows of the same size
        for (size_t j = 0; j + 1 < p.size(); ++j) {
            if (2 * j + 2 <= p.size()) quad(p[j], q[j], q[j + 1], p[j + 1], out);  // diagonals mirrored left/right
            else quad(q[j], q[j + 1], p[j + 1], p[j], out);
        }
    };
    auto G = [&](int i, int lv) -> const std::vector<int>& { return body.grid[i][lv]; };
    // axes of the car itself: it may already have been turned
    const V3 X = unit(sim.nodes[G(FW, LOW)[2]].p - sim.nodes[G(body.shape.bulkhead, LOW)[2]].p);
    const V3 Y = unit(sim.nodes[G(FW, LOW).front()].p - sim.nodes[G(FW, LOW).back()].p), Z = cross(X, Y);
    sheet(G(0, LOW), G(0, MID), X);
    sheet(G(NS - 1, LOW), G(NS - 1, MID), -X);
    for (int i = 0; i + 1 < NS; ++i) {
        for (int s = 0; s < 2; ++s) {
            auto e = [&](const std::vector<int>& r) { return s == 0 ? r.front() : r.back(); };
            const V3 out = s == 0 ? Y : -Y;
            const int l0 = e(G(i, LOW)), m0 = e(G(i, MID)), l1 = e(G(i + 1, LOW)), m1 = e(G(i + 1, MID));
            const bool d0 = !G(i, DOOR).empty(), d1 = !G(i + 1, DOOR).empty();
            if (d0 && d1) { quad(l0, e(G(i, DOOR)), e(G(i + 1, DOOR)), l1, out); quad(e(G(i, DOOR)), m0, m1, e(G(i + 1, DOOR)), out); }
            else if (d1) { const int d = e(G(i + 1, DOOR)); tri(l0, m0, d, out); tri(m0, m1, d, out); tri(l0, d, l1, out); }
            else if (d0) { const int d = e(G(i, DOOR)); tri(l1, m1, d, out); tri(m0, m1, d, out); tri(l0, l1, d, out); }
            else quad(l0, m0, m1, l1, out);
            if (G(i, HIGH).size() && G(i + 1, HIGH).size()) quad(e(G(i, MID)), e(G(i, HIGH)), e(G(i + 1, HIGH)), e(G(i + 1, MID)), out);
        }
        sheet(G(i, LOW), G(i + 1, LOW), -Z);
        if (i < FW) sheet(G(i, MID), G(i + 1, MID), Z);
        else sheet(G(i, HIGH), G(i + 1, HIGH), Z);
    }
    // cowl above the bonnet, tailgate above the rear bumper
    for (int i : {FW, NS - 1}) {
        const std::vector<int>&m = G(i, MID), &h = G(i, HIGH);
        if (m.size() != 5 || h.size() != 3) continue;
        const V3 out = i == FW ? X : -X;
        tri(m[0], m[1], h[0], out); tri(m[1], m[2], h[1], out); tri(m[1], h[1], h[0], out);
        tri(m[2], m[3], h[1], out); tri(m[3], h[2], h[1], out); tri(m[3], m[4], h[2], out);
    }
    return S;
}

Body buildBody(Sim& sim, Builder& B, const BodyShape& shape, const BodyParams& P, V3 O) {
    Body body;
    body.shape = shape;
    const std::vector<BodyStation>& st = shape.st;
    const int NS = (int)st.size(), FW = shape.firewall, AP = shape.aPillar, BP = shape.bPillar, BH = shape.bulkhead;
    body.grid.resize(NS);

    // ---------------------------------------------------------------- nodes and masses
    // Each station gets the mass of its tributary length; the rows share it with the
    // level weights (floor pan and rails heavier than the roof) and a linear fore-aft tilt
    // puts the CoG of the grid at the requested position.
    const double wLevel[3] = {1.6, 1.0, 0.45};
    std::vector<double> trib(NS);
    for (int i = 0; i < NS; ++i) {
        double f = i > 0 ? 0.5 * (st[i - 1].x - st[i].x) : 0, b = i + 1 < NS ? 0.5 * (st[i].x - st[i + 1].x) : 0;
        trib[i] = f + b;
        if (i == 0 || i == NS - 1) trib[i] *= 1.4;  // bumper beams and end panels
    }
    double N = 0, Sx = 0, Sxx = 0;
    for (int i = 0; i < NS; ++i) { N += trib[i]; Sx += trib[i] * st[i].x; Sxx += trib[i] * st[i].x * st[i].x; }
    const double alpha = (N * P.xCog - Sx) / (Sxx - P.xCog * Sx);
    const double mBar = P.mass / (N + alpha * Sx);
    for (int i = 0; i < NS; ++i) {
        const BodyStation& d = st[i];
        const int n[3] = {d.nLow, d.nMid, d.nHigh};
        const double ys[3] = {d.yl, d.ym, d.yh}, zs[3] = {d.zl, d.zm, d.zh};
        double wTot = 0;
        for (int lv = 0; lv < 3; ++lv) if (n[lv]) wTot += wLevel[lv];
        const double m = mBar * trib[i] * (1 + alpha * d.x);
        for (int lv = 0; lv < 3; ++lv)
            for (int j = 0; j < n[lv]; ++j) {
                int id = sim.addNode(O + V3(d.x, columns(n[lv])[j] * ys[lv], zs[lv]), m * wLevel[lv] / wTot / n[lv], 1);
                body.grid[i][lv].push_back(id);
                body.nodes.push_back(id);
            }
        // door skin: takes a quarter of the mass of the sill and belt nodes next to it
        if (i >= FW && i <= BH)
            for (int s = 0; s < 2; ++s) {
                Node &lo = sim.nodes[s ? body.grid[i][LOW].back() : body.grid[i][LOW].front()], &mi = sim.nodes[s ? body.grid[i][MID].back() : body.grid[i][MID].front()];
                const double take = 0.25 * (lo.m + mi.m), y = std::max(std::fabs(lo.p.y - O.y), std::fabs(mi.p.y - O.y)) + shape.doorBulge;
                for (Node* n : {&lo, &mi}) { n->m *= 0.75; n->im = 1 / n->m; }
                const int id = sim.addNode(O + V3(d.x, s ? -y : y, shape.doorZ), take, 1);
                body.grid[i][DOOR].push_back(id);
                body.nodes.push_back(id);
            }
    }
    auto G = [&](int i, int lv) -> const std::vector<int>& { return body.grid[i][lv]; };
    auto pos = [&](int id) { return sim.nodes[id].p; };

    // ---------------------------------------------------------------- bays
    // candidates carry a relative weight w; the bay normalises them so that the sum of the
    // longitudinal projections of the thresholds equals the prescribed crush force
    const double wDiag = 0.35;
    auto rows = [&](std::vector<Cand>& c, const std::vector<int>& ra, const std::vector<int>& rb, double w) {
        if (ra.size() == rb.size()) {
            const int n = (int)ra.size();
            for (int j = 0; j < n; ++j) c.push_back({ra[j], rb[j], w * columnShare(n, j)});
            for (int j = 0; j + 1 < n; ++j) { c.push_back({ra[j], rb[j + 1], w * wDiag}); c.push_back({ra[j + 1], rb[j], w * wDiag}); }
        }
    };
    auto normalise = [&](std::vector<Cand>& c, double F, double K, int zone, double breakRatio) {
        double S = 0, Sk = 0;
        for (const Cand& k : c) {
            V3 u = unit(pos(k.b) - pos(k.a));
            S += k.w * std::fabs(u.x);
            Sk += k.w * u.x * u.x;
        }
        for (const Cand& k : c) {
            const double D = F * k.w / S;
            Material m = makeMaterial(K * k.w / Sk, P.damping, D, breakRatio * D, zone, P.cap * D);
            m.minRestRatio = P.minRest;
            m.springGrowth = P.springGrowth;
            m.springMax = std::max(m.beamSpring, P.springMax);
            m.tensionRatio = P.tensionRatio;
            B.beam(k.a, k.b, m);
        }
        return F / S;  // threshold of a unit-weight longitudinal
    };
    // transverse frame of one station: row edges, verticals and X bracing between rows
    auto frame = [&](int i, double D, double K, int zone, double breakRatio) {
        auto m = [&](double w) {
            Material q = makeMaterial(K * w, P.damping, D * w, breakRatio * D * w, zone, P.cap * D * w);
            q.minRestRatio = P.minRest;
            q.tensionRatio = P.tensionRatio;
            return q;
        };
        for (int lv = LOW; lv <= MID; ++lv)
            for (size_t j = 0; j + 1 < G(i, lv).size(); ++j) B.beam(G(i, lv)[j], G(i, lv)[j + 1], m(1.0));
        const std::vector<int>&lo = G(i, LOW), &mi = G(i, MID);
        if (lo.size() == mi.size())
            for (size_t j = 0; j < lo.size(); ++j) {
                B.beam(lo[j], mi[j], m(0.7));
                if (j + 1 < lo.size()) { B.beam(lo[j], mi[j + 1], m(0.4)); B.beam(lo[j + 1], mi[j], m(0.4)); }
            }
    };

    // front and rear crumple zones: force prescribed bay by bay, rising towards the cabin
    auto crumpleZone = [&](int from, int to, double F0, double F1, bool front) {
        const int dir = to > from ? 1 : -1, n = std::abs(to - from);
        double unitD = 0;
        for (int k = 0; k < n; ++k) {
            const int a = from + dir * k, b = a + dir;  // a is the outboard station
            const double s = n > 1 ? (double)k / (n - 1) : 1.0, F = F0 + (F1 - F0) * s;
            const int zone = front ? (k == 0 ? Z_BUMPER : k >= n - 2 ? Z_FIREWALL : Z_CRUMPLE) : Z_REAR;
            std::vector<Cand> c;
            for (int lv = LOW; lv <= MID; ++lv) rows(c, G(a, lv), G(b, lv), 1.0);
            const std::vector<int>&la = G(a, LOW), &ma = G(a, MID), &lb = G(b, LOW), &mb = G(b, MID);
            if (la.size() == mb.size() && ma.size() == lb.size() && la.size() == ma.size())
                for (size_t j = 0; j < la.size(); ++j) { c.push_back({la[j], mb[j], wDiag}); c.push_back({ma[j], lb[j], wDiag}); }
            if (!front) {  // hatch frame: roof rails to the tailgate, light
                rows(c, G(a, HIGH), G(b, HIGH), 0.25);
            }
            const double d = normalise(c, F, k == 0 ? P.bumperStiffness : P.bayStiffness, zone, 8.0);
            if (k == 0) unitD = d;
            if (la.size() == 5 && lb.size() == 5 && ma.size() == 5 && mb.size() == 5)
                for (int j = 0; j < 4; ++j)
                    sim.addCell({la[j], la[j + 1], ma[j + 1], ma[j], lb[j], lb[j + 1], mb[j + 1], mb[j]}, P.solidVolume, P.solidBulk, P.solidDamp);
            const double kFrame = P.bayStiffness / 14.0;
            frame(a, k == 0 ? 1.6 * d : 0.5 * (d + unitD), kFrame, zone, 8.0);  // the bumper beam is stiffer than its bay
            unitD = d;
        }
        return unitD;
    };
    const double dFw = crumpleZone(0, FW, P.crushF0, P.crushF1, true);
    const double dBh = crumpleZone(NS - 1, BH, P.rearF0, P.rearF1, false);
    const double kFrame = P.bayStiffness / 14.0;
    frame(FW, 1.4 * dFw, kFrame, Z_FIREWALL, 6.0);
    frame(BH, 1.4 * dBh, kFrame, Z_REAR, 6.0);

    // ---------------------------------------------------------------- survival cell
    const double Fcab = P.cabinRatio * P.crushF1;
    for (int i = FW; i < BH; ++i) {
        const int a = i, b = i + 1;
        std::vector<Cand> c;
        const std::vector<int>&la = G(a, LOW), &lb = G(b, LOW), &ma = G(a, MID), &mb = G(b, MID), &ha = G(a, HIGH), &hb = G(b, HIGH);
        // floor pan: sills, rails and tunnel, X bracing
        static const double floorShare[5] = {2.0, 0.9, 1.2, 0.9, 2.0};
        for (int j = 0; j < 5; ++j) c.push_back({la[j], lb[j], floorShare[j]});
        for (int j = 0; j < 4; ++j) { c.push_back({la[j], lb[j + 1], 0.4}); c.push_back({la[j + 1], lb[j], 0.4}); }
        for (int s = 0; s < 2; ++s) {
            auto e = [&](const std::vector<int>& r) { return s == 0 ? r.front() : r.back(); };
            c.push_back({e(ma), e(mb), 0.7});                                   // belt line and door beams
            c.push_back({e(la), e(mb), 0.45}); c.push_back({e(ma), e(lb), 0.45});  // door panel shear
            if (a >= AP) c.push_back({e(ha), e(hb), 0.7});                      // roof rail
            else c.push_back({e(ha), e(hb), 0.8});                              // A-pillar
        }
        if (a == FW)  // toe pan and dash brace the firewall to the floor
            for (int j = 1; j < 4; ++j) c.push_back({ma[j], lb[j], 0.8});
        if (b == BH)  // seat back and wheel boxes brace the bulkhead
            for (int j = 1; j < 4; ++j) c.push_back({mb[j], la[j], 0.6});
        const double d = normalise(c, Fcab, 1.3 * P.bayStiffness, Z_CABIN, 3.0);
        // roof skin and glass
        const Material roof = makeMaterial(2.5e6, P.damping, 0.3 * d, d, Z_ROOF, 0.6 * d);
        const Material glass = makeMaterial(6.0e5, 60, 1e12, 9.0e3, Z_GLASS);
        auto pane = [&](int p, int q, int id) { int e = B.beam(p, q, glass); if (e >= 0) { body.glassBeams.push_back(e); body.glassPane.push_back(id); } };
        auto E = [&](int p, int q) { pane(p, q, G_WINDSCREEN); };
        for (size_t j = 0; j + 1 < ha.size(); ++j) {
            if (a >= AP) { B.beam(ha[j], hb[j + 1], roof); B.beam(ha[j + 1], hb[j], roof); }
            else { E(ha[j], hb[j + 1]); E(ha[j + 1], hb[j]); }  // windscreen
        }
        if (a >= AP) B.beam(ha[1], hb[1], roof); else E(ha[1], hb[1]);
        for (int s = 0; s < 2; ++s) {  // side windows
            auto e = [&](const std::vector<int>& r) { return s == 0 ? r.front() : r.back(); };
            const int id = (a < BP ? G_FRONT_LEFT : G_REAR_LEFT) + s;
            pane(e(ma), e(hb), id); pane(e(ha), e(mb), id);
        }
    }
    // transverse members of the cell
    const double dCab = 0.10 * Fcab;  // unit threshold of the cell, order of a sill share
    const Material cross = [&] { Material m = makeMaterial(4.0e6, P.damping, 0.8 * dCab, 3 * dCab, Z_CABIN, 2.0 * dCab); m.minRestRatio = P.minRest; return m; }();
    const Material pillar = [&] { Material m = makeMaterial(4.0e6, P.damping, 0.9 * dCab, 3 * dCab, Z_CABIN, 2.0 * dCab); m.minRestRatio = P.minRest; return m; }();
    const Material roofRail = makeMaterial(3.0e6, P.damping, 0.4 * dCab, 1.6 * dCab, Z_ROOF, 0.9 * dCab);
    for (int i = AP; i <= BP; ++i) {
        const std::vector<int>&lo = G(i, LOW), &mi = G(i, MID), &hi = G(i, HIGH);
        for (int j = 0; j < 4; ++j) B.beam(lo[j], lo[j + 1], cross);
        for (int s = 0; s < 2; ++s) {
            const int o = s == 0 ? 0 : 4, in = s == 0 ? 1 : 3, e = s == 0 ? 0 : 1, h = s == 0 ? 0 : 2;
            B.beam(lo[o], mi[e], pillar);
            Material upper = makeMaterial(3.0e6, P.damping, P.pillarForce, 6 * P.pillarForce, Z_ROOF, P.cap * P.pillarForce);
            upper.minRestRatio = P.minRest;
            upper.tensionRatio = P.tensionRatio;
            B.beam(mi[e], hi[h], upper);
            // the pillar foot is a cantilever: the brace to the inner floor node carries its
            // bending, and its threshold sets the lateral yield force at belt height
            V3 u = unit(pos(mi[e]) - pos(lo[in]));
            double D = P.sideForce / std::max(0.2, std::fabs(u.y));
            Material br = makeMaterial(3.0e6, P.damping, D, 6 * D, Z_CABIN, P.cap * D);
            br.minRestRatio = P.minRest;
            B.beam(lo[in], mi[e], br);
            // bending of the pillar and of the roof bow it carries
            Material br2 = makeMaterial(1.5e6, P.damping, P.pillarForce, 6 * P.pillarForce, Z_ROOF, P.cap * P.pillarForce);
            B.beam(mi[e], hi[1], br2);
        }
        B.beam(hi[0], hi[1], roofRail);
        B.beam(hi[1], hi[2], roofRail);
    }
    // doors: skin and side beams between the pillars, hung on the sill and the belt line. The
    // brace to the floor gives the lateral yield force; as the door is pushed in, the other
    // beams work in tension and take over (that is how a side structure stiffens with depth).
    for (int i = FW; i <= BH; ++i) {
        const std::vector<int>&lo = G(i, LOW), &mi = G(i, MID), &dr = G(i, DOOR);
        const bool post = i != AP;  // hinge pillar, B-pillar, wheel arch; the A-pillar station is mid-door
        for (int s = 0; s < 2; ++s) {
            auto e = [&](const std::vector<int>& r) { return s == 0 ? r.front() : r.back(); };
            const int in = lo[s == 0 ? 1 : 3];
            const double q = P.doorMembrane * dCab;
            Material up = makeMaterial(3.0e6, P.damping, (post ? 0.45 : 0.2) * q, 3 * dCab, Z_CABIN, 1.2 * q);
            up.minRestRatio = P.minRest;
            B.beam(e(lo), dr[s], up);
            B.beam(dr[s], e(mi), up);
            const V3 u = unit(pos(dr[s]) - pos(in));
            const double D = P.doorForce / std::max(0.2, std::fabs(u.y));
            Material br = makeMaterial(2.0e6, P.damping, D, 8 * D, Z_CABIN, 3 * D);
            br.minRestRatio = P.minRest;
            B.beam(in, dr[s], br);
            if (i == BH) continue;
            Material bar = makeMaterial(3.0e6, P.damping, 0.35 * q, 2.5 * dCab, Z_CABIN, 0.9 * q);  // side-impact beam
            Material web = makeMaterial(1.5e6, P.damping, 0.12 * q, 1.5 * dCab, Z_CABIN, 0.4 * q);
            for (Material* m : {&bar, &web}) m->minRestRatio = P.minRest;
            B.beam(dr[s], G(i + 1, DOOR)[s], bar);
            B.beam(dr[s], e(G(i + 1, LOW)), web);
            B.beam(dr[s], e(G(i + 1, MID)), web);
            B.beam(G(i + 1, DOOR)[s], e(lo), web);
            B.beam(G(i + 1, DOOR)[s], e(mi), web);
        }
    }
    // cowl (windscreen base) on the firewall, and the rear upper body
    for (int i = 0; i < NS; ++i) {
        const std::vector<int>&mi = G(i, MID), &hi = G(i, HIGH);
        if (hi.size() != 3 || mi.size() != 5) continue;
        const bool cowl = i == FW;
        const double d = cowl ? 0.5 * dCab : i == BH ? 1.2 * P.pillarForce : 0.30 * dCab;
        const Material m = makeMaterial(cowl ? 3.0e6 : 1.8e6, P.damping, d, 6 * d, cowl ? Z_FIREWALL : Z_ROOF, P.cap * d);
        B.beam(hi[0], hi[1], m); B.beam(hi[1], hi[2], m);
        B.beam(mi[0], hi[0], m); B.beam(mi[1], hi[0], m); B.beam(mi[4], hi[2], m); B.beam(mi[3], hi[2], m);
        B.beam(mi[2], hi[1], m); B.beam(mi[1], hi[1], m); B.beam(mi[3], hi[1], m);
        if (i > BH) {  // quarter panels and tailgate glass
            const std::vector<int>&mp = G(i - 1, MID), &hp = G(i - 1, HIGH);
            Material g = makeMaterial(6.0e5, 60, 1e12, 9.0e3, Z_GLASS);
            for (auto pr : {std::make_pair(mp[0], hi[0]), std::make_pair(hp[0], mi[0]), std::make_pair(mp[4], hi[2]), std::make_pair(hp[2], mi[4]),
                            std::make_pair(hp[1], mi[2]), std::make_pair(mp[2], hi[1])}) {
                int id = B.beam(pr.first, pr.second, g);
                if (id >= 0) { body.glassBeams.push_back(id); body.glassPane.push_back(G_TAILGATE); }
            }
        }
    }
    return body;
}

Engine addEngine(Sim& sim, Builder& B, const Body& body, const BodyParams& P, const EngineParams& E, V3 O) {
    Engine out;
    const std::vector<BodyStation>& st = body.shape.st;
    const int first = E.rear ? (int)st.size() - 1 : 0, wall = E.rear ? body.shape.bulkhead : body.shape.firewall, dir = E.rear ? -1 : 1;
    const double so = E.rear ? -1.0 : 1.0;  // outboard direction along x
    const Material eng = makeMaterial(4.0e6, 600, 1e9, INF, Z_ENGINE);
    std::vector<int> outer, inner;
    for (int face = 0; face < 2; ++face)
        for (double y : {E.halfWidth, -E.halfWidth})
            for (double z : {E.z0, E.z1}) {
                const int id = sim.addNode(O + V3(E.x + (face == 0 ? so : -so) * E.halfLength, y, z), E.mass / 8, 2);
                out.nodes.push_back(id);
                (face == 0 ? outer : inner).push_back(id);
            }
    for (size_t i = 0; i < out.nodes.size(); ++i)
        for (size_t j = i + 1; j < out.nodes.size(); ++j) B.beam(out.nodes[i], out.nodes[j], eng);
    // mounts: each corner of the block hangs on the two nearest nodes of the bays around it
    out.mountBegin = (int)sim.beams.size();
    const Material mount = makeMaterial(1.5e6, 300, 1.5e4, 3.5e4, Z_MOUNT, 3e4);
    std::vector<int> pool;
    for (int i = first + dir; i != wall + dir; i += dir)
        for (int lv : {LOW, MID}) pool.insert(pool.end(), body.grid[i][lv].begin(), body.grid[i][lv].end());
    for (int e : out.nodes) {
        std::vector<std::pair<double, int>> d;
        for (int id : pool) d.push_back({norm(sim.nodes[id].p - sim.nodes[e].p), id});
        std::sort(d.begin(), d.end());
        for (int i = 0; i < 2 && i < (int)d.size(); ++i) B.beam(e, d[i].second, mount);
    }
    out.mountEnd = (int)sim.beams.size();
    // Compression-only beams whose rest length is shorter than the initial distance: they act
    // once a gap is closed. Outboard face: the radiator pack, crushed between the block and the
    // last station in front of it. Inboard face: the block reaches the wall of the cabin.
    const double gap = 0.05;
    int ahead = first;
    for (int i = first + dir; i != wall; i += dir)
        if (so * st[i].x > so * E.x + E.halfLength + 0.06) ahead = i;
    for (int e : outer)
        for (int lv : {LOW, MID})
            for (int j = 1; j < 4; ++j) {
                const int g = body.grid[ahead][lv][j];
                Material pack = makeMaterial(0.6e6, 200, 0.03 * P.crushF1, INF, Z_ENGINE, 0.1 * P.crushF1);
                pack.type = BeamType::Support;
                pack.precompression = std::max(0.4, 1 - gap / norm(sim.nodes[g].p - sim.nodes[e].p));
                B.beam(e, g, pack);
            }
    for (int e : inner)
        for (int lv : {LOW, MID})
            for (int g : body.grid[wall][lv]) {
                Material support = makeMaterial(0.8e6, 300, 0.05 * P.crushF1, INF, Z_FIREWALL, 0.15 * P.crushF1);
                support.type = BeamType::Support;
                support.edgeCollision = false;
                support.precompression = std::max(0.5, 1 - gap / norm(sim.nodes[g].p - sim.nodes[e].p));
                B.beam(e, g, support);
            }
    return out;
}

}  // namespace nb
