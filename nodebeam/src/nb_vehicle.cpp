#include "nb_vehicle.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <utility>

namespace nb {

namespace {
Material mat(double k, double c, double deform, double strength, int zone, double cap = INF) {
    return makeMaterial(k, c, deform, strength, zone, cap);
}
}  // namespace

double engineTorqueCurve(double rpm) {
    // Shape through the published points: 125 Nm @ 3150-4450 rpm, 88 bhp @ 5750-6500 rpm.
    static const double pts[][2] = {{0, 0}, {600, 60}, {800, 72}, {1500, 95}, {2500, 115}, {3150, 125}, {4450, 125},
                                    {5000, 121}, {5750, 109}, {6500, 96}, {6800, 85}, {7100, 0}};
    const int n = sizeof(pts) / sizeof(pts[0]);
    if (rpm <= 0) return 0;
    for (int i = 1; i < n; ++i)
        if (rpm <= pts[i][0]) {
            double f = (rpm - pts[i - 1][0]) / (pts[i][0] - pts[i - 1][0]);
            return pts[i - 1][1] + f * (pts[i][1] - pts[i - 1][1]);
        }
    return 0;
}

Vehicle buildVehicle(Sim& sim, const VehicleParams& P, V3 O) {
    Vehicle veh;
    const int firstNode = (int)sim.nodes.size();
    veh.P = P;
    Builder B(sim);

    // ---------------------------------------------------------------- body grid
    const double mWheel = P.numRays * 2 * (P.hubNodeWeight + P.treadNodeWeight);
    const double mKnuckle = 5 * 4.0, mPivot = 6 * 1.5, mEngine = 8 * 18.0;
    const double xEngine = 1.30 - P.engineSetback, xTarget = -P.wheelbase / 2 + P.wheelbase * P.frontShare;
    BodyParams bp;
    bp.mass = P.mass - 4 * (mWheel + mKnuckle + mPivot) - mEngine;
    // wheels, knuckles and pivots are symmetric about x = 0
    bp.xCog = (P.mass * xTarget - mEngine * xEngine) / bp.mass;
    bp.crushF0 = P.crushF0 * P.strength;
    bp.crushF1 = P.crushF1 * P.strength;
    bp.rearF0 = P.rearF0 * P.strength;
    bp.rearF1 = P.rearF1 * P.strength;
    bp.bayStiffness = P.bayStiffness;
    bp.bumperStiffness = P.bumperStiffness;
    bp.springGrowth = P.springGrowth;
    bp.cap = P.crumpleCap;
    bp.minRest = P.minRest;
    bp.tensionRatio = P.tensionRatio;
    bp.solidVolume = P.solidVolume;
    bp.solidBulk = P.solidBulk;
    bp.sideForce = P.sideForce;
    bp.doorForce = P.doorForce;
    bp.doorMembrane = P.doorMembrane;
    veh.shell = buildBody(sim, B, compactShape(), bp, O);
    const Body& shell = veh.shell;
    const int FW = shell.shape.firewall, AP = shell.shape.aPillar, BP = shell.shape.bPillar, BH = shell.shape.bulkhead;
    veh.body = shell.nodes;
    veh.glassBeams = shell.glassBeams;
    veh.frontL = shell.outer(0, MID, 0);
    veh.frontR = shell.outer(0, MID, 1);
    veh.cabinRef = {shell.outer(BP, LOW, 0), shell.outer(BP, LOW, 1)};
    veh.frameFront = {shell.outer(AP, LOW, 0), shell.outer(AP, LOW, 1)};
    veh.frameRear = {shell.outer(BH, LOW, 0), shell.outer(BH, LOW, 1)};
    for (int i = AP; i <= BH; ++i) veh.cabinFloor.insert(veh.cabinFloor.end(), shell.grid[i][LOW].begin(), shell.grid[i][LOW].end());
    veh.firewallLow = {shell.outer(FW, LOW, 0), shell.outer(FW, LOW, 1)};
    for (int lv : {LOW, MID}) for (int j = 1; j < 4; ++j) veh.toePan.push_back(shell.grid[FW][lv][j]);

    // ---------------------------------------------------------------- engine
    EngineParams ep;
    ep.x = xEngine;
    ep.mass = mEngine;
    const Engine engine = addEngine(sim, B, shell, bp, ep, O);
    veh.engine = engine.nodes;
    veh.mountBeamsBegin = engine.mountBegin;
    veh.mountBeamsEnd = engine.mountEnd;

    // ---------------------------------------------------------------- corners
    const Material pivotM = mat(3.0e6, 300, 1.2e5, 3e5, Z_PIVOT);
    const Material knuckleM = mat(4.0e6, 300, 3e5, INF, Z_KNUCKLE);
    const Material armM = mat(3.0e6, 300, 6e4, 1.5e5, Z_SUSP);
    const Material tieM = mat(3.0e6, 300, 2.5e4, 8e4, Z_SUSP);
    const double r = P.tyreRadius;
    for (int corner = 0; corner < 4; ++corner) {
        Wheel w;
        w.front = corner < 2;
        w.side = (corner % 2 == 0) ? 1 : -1;
        w.steered = w.front;
        w.driven = w.front;
        const double xw = w.front ? P.wheelbase / 2 : -P.wheelbase / 2, s = w.side;
        auto at = [&](double x, double y, double z) { return O + V3(xw + x, s * y, z); };
        // each pivot hangs from a well-conditioned set of body nodes at two stations: the
        // nearest one and the nearest at least 0.28 m away from it (a rigid "subframe").
        // Stations ahead of x = 1.40 are excluded: they belong to the first crush length.
        auto pivot = [&](V3 p) {
            int id = sim.addNode(p, 1.5, 1);
            const std::vector<BodyStation>& st = shell.shape.st;
            std::vector<std::pair<double, int>> byX;
            for (int i = 0; i < (int)st.size(); ++i)
                if (st[i].x <= 1.40 && i != AP && st[i].nMid == 5) byX.push_back({std::fabs(st[i].x + O.x - p.x), i});
            std::sort(byX.begin(), byX.end());
            const int s0 = byX[0].second;
            int s1 = -1;
            for (auto& q : byX) if (std::fabs(st[q.second].x - st[s0].x) >= 0.28) { s1 = q.second; break; }
            for (int si : {s0, s1}) {
                const std::vector<int>&lo = shell.grid[si][LOW], &mi = shell.grid[si][MID];
                const int o = s > 0 ? 0 : 4, in = s > 0 ? 1 : 3;
                for (int g : {lo[o], lo[in], lo[4 - o], mi[o], mi[in]}) {
                    int b = B.beam(id, g, pivotM);
                    if (b >= 0) w.suspBeams.push_back(b);
                }
            }
            veh.body.push_back(id);
            return id;
        };
        w.axleIn = sim.addNode(at(0, 0.55, r), 4.0, 3);
        w.axleOut = sim.addNode(at(0, 0.84, r), 4.0, 3);
        w.lbj = sim.addNode(at(0, 0.63, 0.12), 4.0, 3);
        w.ubj = sim.addNode(at(-0.02, 0.60, 0.46), 4.0, 3);
        // steering arm on the kingpin line (LBJ-UBJ) and tie-rod inner pivot on the line of
        // the arms' inner pivots (front view): the usual no-bump-steer construction
        w.sa = sim.addNode(at(-0.14, 0.63 - 0.03 * (0.14 / 0.34), 0.26), 4.0, 3);
        w.knuckle = {w.axleIn, w.axleOut, w.lbj, w.ubj, w.sa};
        for (size_t i = 0; i < w.knuckle.size(); ++i)
            for (size_t j = i + 1; j < w.knuckle.size(); ++j) B.beam(w.knuckle[i], w.knuckle[j], knuckleM);
        int lf = pivot(at(0.22, 0.32, 0.14)), lr = pivot(at(-0.18, 0.32, 0.14));
        int uf = pivot(at(0.12, 0.36, 0.46)), ur = pivot(at(-0.12, 0.36, 0.46));
        w.barPivot = lr;
        int rk = pivot(at(-0.14, 0.32 + 0.04 * (0.12 / 0.32), 0.26)), tm = pivot(at(0.0, 0.52, 0.74));
        for (int b : {B.beam(lf, w.lbj, armM), B.beam(lr, w.lbj, armM), B.beam(uf, w.ubj, armM), B.beam(ur, w.ubj, armM)})
            w.suspBeams.push_back(b);
        Material tie = tieM;
        if (w.steered) tie.type = BeamType::Hydro;
        w.tieRod = B.beam(rk, w.sa, tie);
        w.suspBeams.push_back(w.tieRod);
        if (w.steered) {
            // gain so that input 1 turns the knuckle by steerMaxDeg about the kingpin (LBJ-UBJ)
            V3 k0 = sim.nodes[w.lbj].p, ax = unit(sim.nodes[w.ubj].p - k0), v = sim.nodes[w.sa].p - k0;
            double th = P.steerMaxDeg * PI / 180;
            V3 rot = v * std::cos(th) + cross(ax, v) * std::sin(th) + ax * dot(ax, v) * (1 - std::cos(th));
            double L1 = norm(k0 + rot - sim.nodes[rk].p), L = sim.beams[w.tieRod].Lorig;
            sim.beams[w.tieRod].hydroInput = 0;
            sim.beams[w.tieRod].hydroGain = L1 / L - 1;
        }
        // spring-damper: BOUNDED beam LBJ - top mount with preload and travel stops
        Material sp = mat(w.front ? P.springF : P.springR, w.front ? P.dampBumpF : P.dampBumpR, INF, INF, Z_SUSP);
        sp.type = BeamType::Bounded;
        sp.dampRebound = w.front ? P.dampReboundF : P.dampReboundR;
        sp.limitSpring = 2.0e5;
        sp.limitDamp = 3000;
        w.spring = B.beam(w.lbj, tm, sp);
        {
            Beam& b = sim.beams[w.spring];
            double axleShare = w.front ? P.frontShare : 1 - P.frontShare;
            double unsprung = mWheel + mKnuckle + 0.5 * mPivot * 0;  // pivots are sprung
            double load = (P.mass * axleShare / 2 - unsprung) * GRAV;
            double Ld = b.Lorig;
            b.L0 = b.Lorig = Ld + load / sp.beamSpring;
            b.Lmin = Ld - 0.08;  // 8 cm bump travel from design height
            b.Lmax = Ld + 0.10;  // 10 cm droop
        }
        w.suspBeams.push_back(w.spring);

        // ---------------------------------------------------- pressure wheel
        // Topology follows the JBeam beam families; values from BeamNG's documented
        // advanced example (hub 0.40 kg / tread 0.11 kg nodes, 16 rays).
        const int R = P.numRays;
        V3 c = at(0, 0.70, r), a = V3(0, s, 0), e1(1, 0, 0), e2(0, 0, 1);
        const double hs = P.hubSpringScale;
        Material hubSide = mat(1351000 * hs, 6, 15000, 66000, Z_HUB);
        Material hubTread = mat(901000 * hs, 6, 15000, 66000, Z_HUB);
        Material hubPer = mat(901000 * hs, 6, 15000, 66000, Z_HUB);
        const double td = P.tyreDampScale;
        w.dampGroup = (int)sim.dampScale.size();
        sim.dampScale.push_back(1.0);
        Material side = mat(P.tyrePSI * 550, 20 * td, 11000, 15000, Z_TYRE);
        side.type = BeamType::Anisotropic;
        side.springExpansion = 281000;
        side.dampExpansion = 30 * td;
        side.transitionZone = 0.09;
        side.precompression = 0.98;
        Material reinf = mat(15000, 140 * td, INF, INF, Z_TYRE);
        reinf.precompression = 0.98;
        Material tread = mat(50000, 50 * td, 10000, 13000, Z_TYRE);
        tread.precompression = 0.98;
        Material treadReinf = mat(120000, 40 * td, INF, INF, Z_TYRE);
        treadReinf.precompression = 0.98;
        Material per = mat(35000, 23 * td, 40000, 40000, Z_TYRE);
        per.precompression = 0.98;
        Material perReinf = mat(95000, 23 * td, INF, INF, Z_TYRE);
        perReinf.precompression = 0.98;
        for (Material* q : {&side, &reinf, &tread, &treadReinf, &per, &perReinf}) q->dampGroup = w.dampGroup;
        for (int i = 0; i < R; ++i) {
            double th = 2 * PI * i / R;
            V3 radial = e1 * std::cos(th) + e2 * std::sin(th);
            w.hubIn.push_back(sim.addNode(c - a * (P.hubWidth / 2) + radial * P.hubRadius, P.hubNodeWeight, 4));
            w.hubOut.push_back(sim.addNode(c + a * (P.hubWidth / 2) + radial * P.hubRadius, P.hubNodeWeight, 4));
            w.treadIn.push_back(sim.addNode(c - a * (P.tyreWidth / 2) + radial * r, P.treadNodeWeight, 5));
            w.treadOut.push_back(sim.addNode(c + a * (P.tyreWidth / 2) + radial * r, P.treadNodeWeight, 5));
        }
        for (int i = 0; i < R; ++i) {
            for (int id : {w.treadIn[i], w.treadOut[i]}) {
                Node& n = sim.nodes[id];
                n.loadSensitive = true;
                n.noLoadCoef = P.noLoadCoef;
                n.fullLoadCoef = P.fullLoadCoef;
                n.loadSensitivitySlope = P.loadSensitivitySlope;
                n.frictionCoef = P.frictionCoef;
                n.slidingFrictionCoef = P.slidingFrictionCoef;
                n.stribeckVelMult = P.stribeckSpeed;
                n.contactZeta = P.tyreContactZeta;
                n.dampGroup = w.dampGroup;
                if (P.smoothTread) n.contactShare = 1.0 / (1 + sim.arcPoints);
            }
            for (int id : {w.hubIn[i], w.hubOut[i]}) {
                sim.nodes[id].frictionCoef = 0.5;  // hubFrictionCoef (doc example)
                sim.nodes[id].slidingFrictionCoef = 0.5;
            }
            int j = (i + 1) % R, k = (i + 2) % R;
            for (int h : {w.hubIn[i], w.hubOut[i]}) { B.beam(h, w.axleIn, hubSide); B.beam(h, w.axleOut, hubSide); }
            B.beam(w.hubIn[i], w.hubOut[i], hubTread);
            B.beam(w.hubIn[i], w.hubIn[j], hubPer);
            B.beam(w.hubOut[i], w.hubOut[j], hubPer);
            B.beam(w.hubIn[i], w.hubOut[j], hubPer);
            B.beam(w.hubOut[i], w.hubIn[j], hubPer);
            B.beam(w.hubIn[i], w.treadIn[i], side);
            B.beam(w.hubOut[i], w.treadOut[i], side);
            // reinforcement beams cross the tyre section (hub on one side, tread on the
            // other): HYPOTHESIS on the topology, which BeamNG does not publish
            B.beam(w.hubIn[i], w.treadOut[i], reinf);
            B.beam(w.hubOut[i], w.treadIn[i], reinf);
            B.beam(w.treadIn[i], w.treadOut[i], tread);
            B.beam(w.treadIn[i], w.treadOut[j], treadReinf);
            B.beam(w.treadOut[i], w.treadIn[j], treadReinf);
            B.beam(w.treadIn[i], w.treadIn[j], per);
            B.beam(w.treadOut[i], w.treadOut[j], per);
            if (P.smoothTread) {
                const double sag = r * (1 - std::cos(PI / R));
                sim.arcs.push_back({w.treadIn[i], w.treadIn[j], w.axleIn, w.axleOut, sag});
                sim.arcs.push_back({w.treadOut[i], w.treadOut[j], w.axleIn, w.axleOut, sag});
            }
            B.beam(w.treadIn[i], w.treadIn[k], perReinf);
            B.beam(w.treadOut[i], w.treadOut[k], perReinf);
        }
        PressureGroup pg;
        pg.part = corner;
        // each triangle is oriented against its expected outward normal: -a / +a on the
        // inner / outer sidewall, radially out on the tread band, radially in on the hub band
        auto tri = [&](int p, int q, int t, int face) {
            V3 P0 = sim.nodes[p].p, P1 = sim.nodes[q].p, P2 = sim.nodes[t].p, g = (P0 + P1 + P2) / 3.0;
            V3 rad = g - c;
            rad -= a * dot(a, rad);
            V3 want = face == 0 ? -a : face == 1 ? a : face == 2 ? unit(rad) : -unit(rad);
            if (dot(cross(P1 - P0, P2 - P0), want) < 0) std::swap(q, t);
            pg.tris.push_back({p, q, t});
        };
        for (int i = 0; i < R; ++i) {
            int j = (i + 1) % R;
            int hi = w.hubIn[i], hj = w.hubIn[j], ho = w.hubOut[i], hoj = w.hubOut[j];
            int ti = w.treadIn[i], tj = w.treadIn[j], to = w.treadOut[i], toj = w.treadOut[j];
            tri(hi, hj, tj, 0); tri(hi, tj, ti, 0);      // inner sidewall
            tri(ho, hoj, toj, 1); tri(ho, toj, to, 1);   // outer sidewall
            tri(ti, tj, toj, 2); tri(ti, toj, to, 2);    // tread band
            tri(hi, ho, hoj, 3); tri(hi, hoj, hj, 3);    // hub band
        }
        double V = 0;
        for (const Tri& t : pg.tris) V += dot(sim.nodes[t.a].p - c, cross(sim.nodes[t.b].p - c, sim.nodes[t.c].p - c)) / 6;
        pg.V0 = V;
        pg.V = V;
        pg.pGauge0 = P.tyrePSI * 6894.757;
        sim.pressure.push_back(pg);
        for (int i = 0; i < R; ++i) for (int id : {w.hubIn[i], w.hubOut[i], w.treadIn[i], w.treadOut[i]}) w.rotating.push_back(id);
        veh.wheels.push_back(w);
    }
    // anti-roll bars: torsion axis across the body, arms to the lower ball joints
    for (int ax = 0; ax < 2; ++ax) {
        const Wheel &L = veh.wheels[2 * ax], &Rw = veh.wheels[2 * ax + 1];
        const double K = ax == 0 ? P.antiRollF : P.antiRollR;
        if (K <= 0) continue;
        const V3 b = sim.nodes[L.barPivot].p, u = unit(sim.nodes[Rw.barPivot].p - b), d = sim.nodes[L.lbj].p - b;
        const double arm = norm(d - u * dot(d, u)), span = norm(sim.nodes[L.lbj].p - sim.nodes[Rw.lbj].p);
        sim.addBar(L.lbj, L.barPivot, Rw.barPivot, Rw.lbj, K * (arm / span) * (arm / span), 2500);
    }
    veh.sprung = veh.body;
    veh.sprung.insert(veh.sprung.end(), veh.engine.begin(), veh.engine.end());
    for (int i = firstNode; i < (int)sim.nodes.size(); ++i) veh.all.push_back(i);
    V3 cg = sim.centerOfMass(veh.all);
    veh.cogX = cg.x - O.x;
    veh.cogHeight = cg.z - O.z;
    veh.pt.omegaE = 850 * 2 * PI / 60;
    return veh;
}

void placeVehicle(Sim& sim, const Vehicle& veh, double yaw, V3 shift) {
    const double c = std::cos(yaw), s = std::sin(yaw);
    for (int id : veh.all) {
        Node& n = sim.nodes[id];
        for (V3* p : {&n.p, &n.v, &n.vPrev}) *p = V3(c * p->x - s * p->y, s * p->x + c * p->y, p->z);
        n.p += shift;
    }
}

void setSpeed(Sim& sim, Vehicle& veh, double speed, double groundZ) {
    const V3 f = veh.forward(sim), v = unit(V3(f.x, f.y, 0)) * speed;
    for (int id : veh.all) sim.nodes[id].v = v;
    for (Wheel& w : veh.wheels) {
        const V3 c = (sim.nodes[w.axleIn].p + sim.nodes[w.axleOut].p) * 0.5;
        const V3 om = cross(V3(0, 0, 1), v) / std::max(0.2, c.z - groundZ);
        for (int id : w.rotating) sim.nodes[id].v = v + cross(om, sim.nodes[id].p - c);
    }
    veh.pt.omegaE = 2 * PI * 900 / 60;
}

void addVehicleSkin(Sim& sim, const Vehicle& veh, int group) {
    Skin k = bodySkin(sim, veh.shell);
    k.group = group;
    for (int id : veh.engine) k.nodes.push_back(id);
    for (const Wheel& w : veh.wheels)
        for (const std::vector<int>* r : {&w.treadIn, &w.treadOut}) k.nodes.insert(k.nodes.end(), r->begin(), r->end());
    sim.skins.push_back(k);
}

// ------------------------------------------------------------------ helpers
double wheelOmega(const Sim& s, const Wheel& w) {
    const Node& A = s.nodes[w.axleIn];
    const Node& Bn = s.nodes[w.axleOut];
    V3 a = unit(Bn.p - A.p), c = (A.p + Bn.p) * 0.5, vc = (A.v + Bn.v) * 0.5;
    double sum = 0;
    int n = 0;
    for (const std::vector<int>* ring : {&w.hubIn, &w.hubOut})
        for (int id : *ring) {
            V3 r = s.nodes[id].p - c;
            r -= a * dot(a, r);
            double r2 = dot(r, r);
            if (r2 < 1e-8) continue;
            sum += dot(cross(r, s.nodes[id].v - vc), a) / r2;
            ++n;
        }
    return n ? w.side * sum / n : 0;
}

// Forward-positive torque on the hub nodes about the axle; the reaction couple goes
// to `reaction` (knuckle for brakes, engine block for drive torque).
static void wheelTorque(Sim& s, const Wheel& w, double T, const std::vector<int>& reaction) {
    if (T == 0) return;
    const Node& A = s.nodes[w.axleIn];
    const Node& Bn = s.nodes[w.axleOut];
    V3 a = unit(Bn.p - A.p), c = (A.p + Bn.p) * 0.5;
    double Ta = T * w.side;
    int n = (int)(w.hubIn.size() + w.hubOut.size());
    for (const std::vector<int>* ring : {&w.hubIn, &w.hubOut})
        for (int id : *ring) {
            V3 r = s.nodes[id].p - c;
            r -= a * dot(a, r);
            double rl = norm(r);
            if (rl < 1e-6) continue;
            s.nodes[id].f += unit(cross(a, r)) * (Ta / (n * rl));
        }
    s.applyCouple(-Ta, a, reaction);
}

void applyWheelTorque(Sim& s, const Wheel& w, double T) { wheelTorque(s, w, T, w.knuckle); }

V3 Vehicle::forward(const Sim& s) const {
    V3 f = (s.nodes[frameFront[0]].p + s.nodes[frameFront[1]].p) * 0.5 - (s.nodes[frameRear[0]].p + s.nodes[frameRear[1]].p) * 0.5;
    return unit(f);
}
V3 Vehicle::left(const Sim& s) const {
    V3 f = forward(s), l = s.nodes[cabinRef[0]].p - s.nodes[cabinRef[1]].p;
    l -= f * dot(l, f);
    return unit(l);
}
double Vehicle::yaw(const Sim& s) const { V3 f = forward(s); return std::atan2(f.y, f.x); }
double Vehicle::steerAngle(const Sim& s, const Wheel& w) const {
    V3 a = unit(s.nodes[w.axleOut].p - s.nodes[w.axleIn].p) * w.side;
    V3 wf = cross(a, V3(0, 0, 1));
    return std::atan2(dot(wf, left(s)), dot(wf, forward(s)));
}
double Vehicle::length(const Sim& s) const {
    V3 f = forward(s);
    V3 front = (s.nodes[frontL].p + s.nodes[frontR].p) * 0.5, ref = (s.nodes[cabinRef[0]].p + s.nodes[cabinRef[1]].p) * 0.5;
    return dot(front - ref, f);
}
double Vehicle::lengthSide(const Sim& s, double side) const {
    V3 f = forward(s);
    int fr = side > 0 ? frontL : frontR, rf = side > 0 ? cabinRef[0] : cabinRef[1];
    return dot(s.nodes[fr].p - s.nodes[rf].p, f);
}

void Vehicle::updateWheelStates(const Sim& s) {
    for (Wheel& w : wheels) { w.omega = wheelOmega(s, w); w.load = 0; }
    for (const Contact& c : s.contacts) {
        const Node& n = s.nodes[c.node];
        if (n.part != 5) continue;
        for (Wheel& w : wheels)
            if (std::find(w.treadIn.begin(), w.treadIn.end(), c.node) != w.treadIn.end() ||
                std::find(w.treadOut.begin(), w.treadOut.end(), c.node) != w.treadOut.end()) { w.load += c.fn; break; }
    }
}

void Vehicle::forces(Sim& s) {
    const double dt = s.dt;
    // steering rack (rate limited)
    double ds = steerTarget - ctl.steer, lim = steerRate * dt;
    ctl.steer += std::max(-lim, std::min(lim, ds));
    ctl.steer = std::max(-1.0, std::min(1.0, ctl.steer));
    s.inputs[0] = ctl.steer;
    for (Wheel& w : wheels) {
        w.omega = wheelOmega(s, w);
        const double vTread = std::fabs(w.omega) * P.tyreRadius;
        s.dampScale[w.dampGroup] = P.hystereticSpeed > 0 ? 1.0 / std::max(1.0, vTread / P.hystereticSpeed) : 1.0;
    }

    // ------------------------------------------------------------ powertrain
    Powertrain& p = pt;
    const double R = P.gears[p.gear] * P.finalDrive;
    const double kDl = 12000, cDl = 200, Tcap = 1.6 * 125.0;
    double wW = 0;
    int nd = 0;
    for (const Wheel& w : wheels) if (w.driven) { wW += w.omega; ++nd; }
    wW /= std::max(1, nd);
    double clutch = p.clutch;
    if (p.shiftTimer > 0) { p.shiftTimer -= dt; clutch = 0; p.locked = false; }
    double rpm = engineRPM();
    double thr = std::max(0.0, std::min(1.0, ctl.throttle));
    if (p.shiftTimer > 0) thr = 0;  // the driver lifts during a shift
    double Te = thr * engineTorqueCurve(rpm) - (1 - thr) * (6 + 0.012 * p.omegaE);
    const double idle = 850 * 2 * PI / 60;
    if (p.omegaE < idle) Te += std::min(60.0, 2.0 * (idle - p.omegaE));
    double Tc = 0;
    if (p.locked) {
        p.twist += (p.omegaE / R - wW) * dt;
        double Tw = kDl * p.twist + cDl * (p.omegaE / R - wW);
        Tc = Tw / R;
        if (std::fabs(Tc) > Tcap * clutch) p.locked = false;
    }
    if (!p.locked) {
        double slip = p.omegaE - R * wW;
        Tc = Tcap * clutch * std::tanh(slip / 20.0);
        // a fully engaged clutch locks once the slip is small; it slips again only if the
        // shaft torque exceeds its capacity (checked in the locked branch)
        if (clutch > 0.999 && std::fabs(slip) < 30.0) { p.locked = true; p.twist = Tc * R / kDl; }
    }
    p.omegaE += (Te - Tc) / P.engineInertia * dt;
    if (p.omegaE < 0) p.omegaE = 0;
    p.torqueWheel = Tc * R * P.drivelineEff;
    for (const Wheel& w : wheels)
        if (w.driven) wheelTorque(s, w, p.torqueWheel / nd, engine);
    // upshift on the gearbox-side speed (wheel speed x ratio), not on a free-revving engine
    const double rpmGear = R * wW * 60 / (2 * PI);
    if (p.autoShift && ctl.throttle > 0.5 && p.shiftTimer <= 0 && rpmGear > 6400 && p.gear + 1 < (int)P.gears.size()) {
        ++p.gear;
        p.shiftTimer = 0.45;  // s, an ordinary driver with a manual gearbox
        p.locked = false;
    }

    // ------------------------------------------------------------ brakes
    for (Wheel& w : wheels) {
        if (P.abs) {
            const double vCar = norm(s.velocityOfMass(body)), slip = vCar > 2 ? 1 - std::fabs(w.omega) * P.tyreRadius / vCar : 0;
            w.pressure += (slip > 0.10 ? -25.0 : 6.0) * s.dt;
            w.pressure = std::max(0.0, std::min(1.0, w.pressure));
        }
        double Tb = ctl.brake * w.pressure * (w.front ? P.brakeTorqueF : P.brakeTorqueR);
        if (!w.front) Tb = std::max(Tb, ctl.handbrake * 1500.0);
        if (Tb <= 0) continue;
        double T = -Tb * std::max(-1.0, std::min(1.0, w.omega / 1.0));
        wheelTorque(s, w, T, w.knuckle);
        s.energy.brakes -= T * w.omega * s.dt;
    }

    // ------------------------------------------------------------ aero drag
    if (P.cdA > 0) {
        V3 v = s.velocityOfMass(sprung);
        double vm = norm(v);
        if (vm > 0.1) {
            V3 F = v * (-0.5 * 1.225 * P.cdA * vm);
            double M = s.mass(sprung);
            for (int id : sprung) s.nodes[id].f += F * (s.nodes[id].m / M);
            s.energy.external += dot(F, v) * dt;
        }
    }
}

}  // namespace nb
