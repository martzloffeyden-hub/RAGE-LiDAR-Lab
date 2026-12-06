// Unit checks of the NodeBeam laws against the semantics documented for JBeam,
// plus physical invariants (momentum, energy balance, determinism).
#include <cstdio>
#include <cstring>
#include <string>

#include "nb.h"

using namespace nb;

static int g_fail = 0, g_pass = 0;
#define CHECK(cond, ...)                                     \
    do {                                                     \
        char msg_[256];                                      \
        std::snprintf(msg_, sizeof msg_, __VA_ARGS__);       \
        if (cond) { ++g_pass; std::printf("PASS %s\n", msg_); } \
        else { ++g_fail; std::printf("FAIL %s\n", msg_); }  \
    } while (0)

static Material plain(double k, double c = 0) {
    Material m;
    m.beamSpring = k;
    m.beamDamp = c;
    m.beamDeform = INF;
    return m;
}

// Drive node b of a 2-node beam (node a fixed) along x at a prescribed length
// history; returns the beam force sampled at the end.
struct Rig {
    Sim s;
    int a, b, beam;
    Rig(const Material& m, double L) {
        s.gravity = V3(0, 0, 0);
        a = s.addNode(V3(0, 0, 0), 0.0);
        b = s.addNode(V3(L, 0, 0), 0.0);
        beam = s.addBeam(a, b, m);
    }
    double setLength(double L) {
        s.nodes[b].p = V3(L, 0, 0);
        s.step();
        return s.beams[beam].force;
    }
};

static void testElastic() {
    Sim s;
    s.gravity = V3(0, 0, 0);
    int a = s.addNode(V3(0, 0, 0), 1.0), b = s.addNode(V3(1.01, 0, 0), 1.0);
    Material m = plain(1e5);
    s.addBeam(a, b, m);
    s.beams[0].L0 = s.beams[0].Lorig = 1.0;
    double e0 = s.kinetic() + s.potential();
    // count zero crossings of the extension over 0.5 s
    double prev = 0.01, tcross0 = -1, tcrossN = -1;
    int crossings = 0;
    double emax = 0, eFirst = 0, eLast = 0;
    for (int i = 0; i < 1000; ++i) {
        s.step();
        double x = norm(s.nodes[b].p - s.nodes[a].p) - 1.0;
        if ((prev > 0) != (x > 0)) {
            double tc = s.t - s.dt * x / (x - prev);
            if (tcross0 < 0) tcross0 = tc;
            tcrossN = tc;
            ++crossings;
        }
        prev = x;
        double e = s.kinetic() + s.potential();
        emax = std::max(emax, std::fabs(e - e0) / e0);
        if (i < 100) eFirst += e / 100;
        if (i >= 900) eLast += e / 100;
    }
    double fMeas = (crossings - 1) / (2.0 * (tcrossN - tcross0));
    double fTh = std::sqrt(1e5 / 0.5) / (2 * PI);
    CHECK(std::fabs(fMeas / fTh - 1) < 0.005, "elastic beam frequency %.3f Hz vs %.3f Hz", fMeas, fTh);
    CHECK(std::fabs(eLast / eFirst - 1) < 0.002, "undamped elastic beam: no secular energy drift (%.4f %%; bounded symplectic oscillation %.1f %%)", 100 * (eLast / eFirst - 1), emax * 100);
}

static void testYieldAndSet() {
    Material m = plain(1e6);
    m.beamDeform = 1e4;  // yield at 10 kN = 1 cm of elastic compression
    Rig r(m, 1.0);
    double fy = 0;
    for (int i = 1; i <= 300; ++i) fy = r.setLength(1.0 - 0.0001 * i);  // compress 3 cm
    double setBefore = r.s.beams[r.beam].L0;
    CHECK(std::fabs(-fy / 1e4 - 1.0) < 0.06, "compression force capped near beamDeform: %.0f N (deform 10000, hardened)", -fy);
    // unload back to the spawn length: the force crosses zero at the new rest length
    double L0 = r.s.beams[r.beam].L0;
    double fUn = r.setLength(L0);
    CHECK(std::fabs(fUn) < 1e-6 && L0 < 0.985, "irreversible set: rest length %.4f m after 3 cm push (elastic 1 cm)", L0);
    CHECK(std::fabs(setBefore - L0) < 1e-12, "unloading does not change the rest length");
    double fBack = r.setLength(L0 + 0.005);
    CHECK(std::fabs(fBack - 5000) < 1.0, "5 mm past the new rest length the beam pulls back elastically: %.0f N", fBack);
}

static void testHardeningCap() {
    Material m = plain(1e6);
    m.beamDeform = 1e4;
    m.deformLimitStress = 1.5e4;
    Rig r(m, 1.0);
    double f = 0;
    for (int i = 1; i <= 6000; ++i) f = r.setLength(1.0 - 0.0001 * i);  // 60 cm
    double defC = r.s.beams[r.beam].defC;
    CHECK(std::fabs(defC - 1.5e4) < 1e-6, "hardened deform threshold capped at deformLimitStress: %.0f N", defC);
    CHECK(std::fabs(-f - 1.5e4) < 200, "flow force at the cap %.0f N", -f);
    double work = r.s.beams[r.beam].plasticWork;
    CHECK(work > 0.4 * 1.0e4 * 0.5 && work < 1.6e4 * 0.6, "plastic work %.0f J within [yield, cap] x flow", work);
}

static void testBreak() {
    Material glass = plain(1e6);
    glass.beamDeform = 3e4;
    glass.beamStrength = 1e4;  // brittle: breaks before it can deform
    Rig r(glass, 1.0);
    double L = 1.0, fLast = 0;
    while (!r.s.beams[r.beam].broken && L < 1.1) {
        L += 0.0001;
        double f = r.setLength(L);
        if (!r.s.beams[r.beam].broken) fLast = f;
    }
    CHECK(r.s.beams[r.beam].broken && r.s.beams[r.beam].plasticWork == 0, "brittle beam breaks with no plastic work");
    CHECK(fLast > 9.8e3 && fLast <= 1e4 + 1, "brittle break at beamStrength: last force %.0f N", fLast);

    Material duct = plain(1e6);
    duct.beamDeform = 1e4;
    duct.beamStrength = 1.2e4;
    Rig d(duct, 1.0);
    L = 1.0;
    while (!d.s.beams[d.beam].broken && L < 2.0) { L += 0.0005; d.setLength(L); }
    CHECK(d.s.beams[d.beam].broken && L > 1.15, "ductile beam yields, hardens, then breaks after %.0f cm of stretch", (L - 1) * 100);

    Material lim = plain(1e6);
    lim.beamDeform = 1e4;
    lim.deformLimit = 0.1;
    Rig q(lim, 1.0);
    L = 1.0;
    while (!q.s.beams[q.beam].broken && L > 0.5) { L -= 0.0005; q.setLength(L); }
    CHECK(q.s.beams[q.beam].broken && std::fabs(q.s.beams[q.beam].L0 - 0.9) < 0.002, "deformLimit 0.1 breaks at 10 %% plastic shortening (L0 %.4f)", q.s.beams[q.beam].L0);
}

static void testTypes() {
    Material sup = plain(1e5);
    sup.type = BeamType::Support;
    Rig s(sup, 1.0);
    double ft = s.setLength(1.05), fc = s.setLength(0.95);
    CHECK(ft == 0 && std::fabs(fc + 5000) < 1, "SUPPORT beam: no tension (%.0f N), compression %.0f N", ft, fc);

    Material bd = plain(2e4);
    bd.type = BeamType::Bounded;
    bd.longRange = 0.05;
    bd.shortRange = 0.05;
    bd.limitSpring = 1e6;
    Rig bo(bd, 1.0);
    double f1 = bo.setLength(1.04), f2 = bo.setLength(1.07);
    CHECK(std::fabs(f1 - 800) < 1 && std::fabs(f2 - (1400 + 2e4)) < 1, "BOUNDED: %.0f N inside, %.0f N past the long bound", f1, f2);

    Material an = plain(1e4);
    an.type = BeamType::Anisotropic;
    an.springExpansion = 2e5;
    an.transitionZone = 0.0;
    Rig a(an, 1.0);
    double fe = a.setLength(1.01), fcm = a.setLength(0.99);
    CHECK(std::fabs(fe - 2000) < 1 && std::fabs(fcm + 100) < 1, "ANISOTROPIC: expansion %.0f N, compression %.0f N", fe, fcm);
    an.transitionZone = 0.02;
    Rig a2(an, 1.0);
    double fz0 = a2.setLength(1.0 + 1e-7), fz1 = a2.setLength(1.03);
    double expect = 1e4 * 0.02 + 1.9e5 * 0.02 / 2 + 2e5 * 0.01;
    CHECK(fz0 < 0.01 && std::fabs(fz1 - expect) < 1, "ANISOTROPIC with transition zone is continuous: %.0f N at 3 cm (expected %.0f)", fz1, expect);

    Material hy = plain(1e6);
    hy.type = BeamType::Hydro;
    Rig h(hy, 1.0);
    h.s.beams[h.beam].hydroInput = 0;
    h.s.beams[h.beam].hydroGain = 0.1;
    h.s.inputs[0] = 0.5;
    double fh = h.setLength(1.0);
    CHECK(std::fabs(fh + 5e4) < 1, "HYDRO: input 0.5 with gain 0.1 lengthens the rest length by 5 %% (%.0f N)", fh);
}

static void testFriction() {
    for (int k = 0; k < 2; ++k) {
        double mu = 0.8;
        Sim s;
        Collider g;
        g.kind = Shape::Ground;
        s.colliders.push_back(g);
        int n = s.addNode(V3(0, 0, 0.0), 10.0);
        s.nodes[n].frictionCoef = mu;
        s.nodes[n].slidingFrictionCoef = mu;
        double push = k == 0 ? 0.7 * mu * 10 * GRAV : 1.3 * mu * 10 * GRAV;
        s.externalForces = [&](Sim& S) { S.nodes[n].f += V3(push, 0, 0); };
        s.run(0.2);
        double x0 = s.nodes[n].p.x, v0 = s.nodes[n].v.x;
        s.run(1.0);
        double a = (s.nodes[n].v.x - v0) / 1.0;
        if (k == 0) CHECK(std::fabs(s.nodes[n].p.x - x0) < 1e-6, "static friction holds a push of 0.7 mu m g (drift %.2e m)", s.nodes[n].p.x - x0);
        else CHECK(std::fabs(a - (push / 10 - mu * GRAV)) < 0.02, "sliding node accelerates at F/m - mu g: %.3f vs %.3f m/s2", a, push / 10 - mu * GRAV);
    }
    // documented load sensitivity: coefficient falls by slope per newton of node load
    double slope = 0.00019, noLoad = 1.28, fullLoad = 0.4;
    for (double massKg : {20.0, 200.0, 800.0}) {
        Sim s;
        Collider g;
        g.kind = Shape::Ground;
        s.colliders.push_back(g);
        int n = s.addNode(V3(0, 0, 0), massKg);
        Node& nd = s.nodes[n];
        nd.loadSensitive = true;
        nd.noLoadCoef = noLoad;
        nd.fullLoadCoef = fullLoad;
        nd.loadSensitivitySlope = slope;
        nd.v = V3(5, 0, 0);
        s.run(0.05);
        double v0 = s.nodes[n].v.x;
        s.run(0.1);
        double dec = (v0 - s.nodes[n].v.x) / 0.1;
        double fn = massKg * GRAV;
        double expect = std::max(fullLoad, noLoad - slope * fn) * GRAV;
        CHECK(std::fabs(dec / expect - 1) < 0.01, "load-sensitive friction at %.0f N: deceleration %.3f vs %.3f m/s2", fn, dec, expect);
    }
}

static void testPressure() {
    Sim s;
    s.gravity = V3(0, 0, 0);
    // regular tetrahedron around the origin, outward-oriented faces
    int a = s.addNode(V3(1, 1, 1), 1), b = s.addNode(V3(1, -1, -1), 1), c = s.addNode(V3(-1, 1, -1), 1), d = s.addNode(V3(-1, -1, 1), 1);
    PressureGroup g;
    g.tris = {{a, b, c}, {a, d, b}, {a, c, d}, {b, d, c}};
    s.pressure.push_back(g);
    s.step();
    PressureGroup& pg = s.pressure[0];
    double V = pg.V;
    if (V < 0) { for (Tri& t : pg.tris) std::swap(t.b, t.c); }
    // re-initialise at rest
    s.nodes[a].p = V3(1, 1, 1); s.nodes[b].p = V3(1, -1, -1); s.nodes[c].p = V3(-1, 1, -1); s.nodes[d].p = V3(-1, -1, 1);
    for (Node& n : s.nodes) n.v = V3();
    pg.V0 = std::fabs(V);
    pg.pGauge0 = 1e5;
    s.step();
    V3 dir = unit(s.nodes[a].p);
    CHECK(dot(s.nodes[a].v, dir) > 0, "positive gauge pressure pushes nodes outward");
    // scale to half volume: isothermal law gives p_abs x2
    double sc = std::cbrt(0.5);
    s.nodes[a].p = V3(1, 1, 1) * sc; s.nodes[b].p = V3(1, -1, -1) * sc; s.nodes[c].p = V3(-1, 1, -1) * sc; s.nodes[d].p = V3(-1, -1, 1) * sc;
    for (Node& n : s.nodes) n.v = V3();
    s.step();
    double pAbs = pg.pGauge + pg.pAtm;
    CHECK(std::fabs(pAbs / (2 * (1e5 + 101325)) - 1) < 1e-3, "isothermal gas: half volume doubles absolute pressure (%.0f Pa)", pAbs);
}

static Sim crashBox(double speed) {
    // a 2 x 2 x 4 node lattice of 1 m^3 cells moving into a rigid wall
    Sim s;
    s.gravity = V3(0, 0, 0);
    Material m;
    m.beamSpring = 2e6;
    m.beamDamp = 200;
    m.beamDeform = 1.2e4;
    m.beamStrength = 1e5;
    int idx[4][2][2];
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 2; ++j)
            for (int k = 0; k < 2; ++k) idx[i][j][k] = s.addNode(V3(-0.5 * i, 0.5 * j, 0.5 * k + 0.1), 10.0);
    auto B = [&](int p, int q) { s.addBeam(p, q, m); };
    for (int i = 0; i < 4; ++i) {
        B(idx[i][0][0], idx[i][1][0]); B(idx[i][0][1], idx[i][1][1]); B(idx[i][0][0], idx[i][0][1]); B(idx[i][1][0], idx[i][1][1]);
        B(idx[i][0][0], idx[i][1][1]); B(idx[i][1][0], idx[i][0][1]);
        if (i == 0) continue;
        for (int j = 0; j < 2; ++j)
            for (int k = 0; k < 2; ++k) {
                B(idx[i][j][k], idx[i - 1][j][k]);
                B(idx[i][j][k], idx[i - 1][1 - j][k]);
                B(idx[i][j][k], idx[i - 1][j][1 - k]);
                B(idx[i][j][k], idx[i - 1][1 - j][1 - k]);
            }
    }
    Collider w;
    w.kind = Shape::Box;
    w.c = V3(1.0 + 0.05, 0.25, 0.35);
    w.half = V3(1.0, 3.0, 3.0);
    s.colliders.push_back(w);
    for (Node& n : s.nodes) n.v = V3(speed, 0, 0);
    return s;
}

static void testInvariants() {
    // momentum conservation without external forces
    Sim s = crashBox(3.0);
    s.colliders.clear();
    s.nodes[0].v = V3(3, 2, -1);
    V3 p0;
    for (const Node& n : s.nodes) p0 += n.v * n.m;
    s.run(0.5);
    V3 p1;
    for (const Node& n : s.nodes) p1 += n.v * n.m;
    CHECK(norm(p1 - p0) < 1e-9 * norm(p0), "internal forces conserve momentum (|dp| = %.2e)", norm(p1 - p0));

    // energy balance of a plastic crash into the wall
    Sim c = crashBox(15.0);
    double e0 = c.kinetic() + c.potential();
    c.run(0.6);
    const Energy& E = c.energy;
    double diss = E.plastic + E.damping + E.friction + E.contactDamping;
    double e1 = c.kinetic() + c.potential() + diss;
    CHECK(std::fabs(e1 - e0) / e0 < 0.02, "crash energy balance closes within 2 %% (%.2f %%; plastic %.0f J of %.0f J)", 100 * (e1 - e0) / e0, E.plastic, e0);
    CHECK(E.plastic > 0.3 * e0, "most crash energy goes into plastic work (%.0f %%)", 100 * E.plastic / e0);

    // determinism
    Sim d1 = crashBox(15.0), d2 = crashBox(15.0);
    d1.run(0.3);
    d2.run(0.3);
    bool same = true;
    for (size_t i = 0; i < d1.nodes.size(); ++i)
        same = same && std::memcmp(&d1.nodes[i].p, &d2.nodes[i].p, sizeof(V3)) == 0;
    CHECK(same, "two identical runs are bit-identical");
}

int main() {
    testElastic();
    testYieldAndSet();
    testHardeningCap();
    testBreak();
    testTypes();
    testFriction();
    testPressure();
    testInvariants();
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
