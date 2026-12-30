// NodeBeam scenario bench. Usage:
//   nodebeam <scenario> [key=value ...] out=DIR
// Every scenario writes DIR/<name>.csv (time series), DIR/<name>.json (metrics)
// and, with replay=1, DIR/<name>.replay.json (node positions for the viewer).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "nb.h"
#include "nb_vehicle.h"

using namespace nb;

// ------------------------------------------------------------------ utilities
static std::map<std::string, std::string> g_args;
static double argd(const std::string& k, double def) { auto it = g_args.find(k); return it == g_args.end() ? def : std::atof(it->second.c_str()); }
static std::string args(const std::string& k, const std::string& def) { auto it = g_args.find(k); return it == g_args.end() ? def : it->second; }

struct Metrics {
    std::vector<std::pair<std::string, double>> num;
    std::vector<std::pair<std::string, std::string>> str;
    void set(const std::string& k, double v) { num.push_back({k, v}); }
    void tag(const std::string& k, const std::string& v) { str.push_back({k, v}); }
};

struct Series {
    std::vector<std::string> cols;
    std::vector<std::vector<double>> rows;
    void row(const std::vector<double>& r) { rows.push_back(r); }
    std::vector<double> col(const std::string& name) const {
        int k = (int)(std::find(cols.begin(), cols.end(), name) - cols.begin());
        std::vector<double> v;
        for (const auto& r : rows) v.push_back(r[k]);
        return v;
    }
};

static void writeSeries(const std::string& path, const Series& s) {
    std::ofstream f(path);
    for (size_t i = 0; i < s.cols.size(); ++i) f << (i ? "," : "") << s.cols[i];
    f << "\n";
    char buf[64];
    for (const auto& r : s.rows) {
        for (size_t i = 0; i < r.size(); ++i) { std::snprintf(buf, sizeof buf, "%.6g", r[i]); f << (i ? "," : "") << buf; }
        f << "\n";
    }
}

static std::string jsonEscape(const std::string& s) {
    std::string o;
    for (char c : s) { if (c == '"' || c == '\\') o += '\\'; o += c; }
    return o;
}

static void writeMetrics(const std::string& path, const std::string& scenario, const Metrics& m) {
    std::ofstream f(path);
    f << "{\n  \"scenario\": \"" << scenario << "\",\n  \"args\": {";
    bool first = true;
    for (auto& kv : g_args) { if (kv.first == "out") continue; f << (first ? "" : ", ") << "\"" << kv.first << "\": \"" << jsonEscape(kv.second) << "\""; first = false; }
    f << "},\n";
    for (auto& kv : m.str) f << "  \"" << kv.first << "\": \"" << jsonEscape(kv.second) << "\",\n";
    char buf[64];
    for (size_t i = 0; i < m.num.size(); ++i) {
        double v = m.num[i].second;
        if (std::isfinite(v)) std::snprintf(buf, sizeof buf, "%.6g", v); else std::snprintf(buf, sizeof buf, "null");
        f << "  \"" << m.num[i].first << "\": " << buf << (i + 1 < m.num.size() ? ",\n" : "\n");
    }
    f << "}\n";
}

// SAE J211 channel-frequency-class filter, applied forward and backward.
static std::vector<double> cfc(const std::vector<double>& x, double dt, double cls) {
    double wd = 2 * PI * cls * 2.0775, wa = std::sin(wd * dt / 2) / std::cos(wd * dt / 2);
    double den = 1 + std::sqrt(2.0) * wa + wa * wa;
    double a0 = wa * wa / den, a1 = 2 * a0, a2 = a0, b1 = -2 * (wa * wa - 1) / den, b2 = (-1 + std::sqrt(2.0) * wa - wa * wa) / den;
    auto pass = [&](const std::vector<double>& in) {
        std::vector<double> y(in.size());
        for (size_t n = 0; n < in.size(); ++n) {
            double x1 = n >= 1 ? in[n - 1] : in[0], x2 = n >= 2 ? in[n - 2] : in[0];
            double y1 = n >= 1 ? y[n - 1] : in[0], y2 = n >= 2 ? y[n - 2] : in[0];
            y[n] = a0 * in[n] + a1 * x1 + a2 * x2 + b1 * y1 + b2 * y2;
        }
        return y;
    };
    std::vector<double> f = pass(x);
    std::reverse(f.begin(), f.end());
    f = pass(f);
    std::reverse(f.begin(), f.end());
    return f;
}

// --------------------------------------------------------------- replay export
struct Replay {
    bool on = false;
    std::vector<int> nodes;
    std::vector<std::vector<int>> frames;  // millimetres
    std::vector<double> times;
    std::vector<std::vector<int>> brokenAt;  // per frame, beams broken so far (indices appended)
    void capture(const Sim& s) {
        if (!on) return;
        std::vector<int> f;
        f.reserve(nodes.size() * 3);
        for (int id : nodes) { const V3& p = s.nodes[id].p; f.push_back((int)std::lround(p.x * 1000)); f.push_back((int)std::lround(p.y * 1000)); f.push_back((int)std::lround(p.z * 1000)); }
        frames.push_back(f);
        times.push_back(s.t);
    }
    void write(const std::string& path, const Sim& s, const Vehicle& v) const {
        if (!on) return;
        std::ofstream f(path);
        f << "{\"nodes\":" << nodes.size() << ",\"parts\":[";
        for (size_t i = 0; i < nodes.size(); ++i) f << (i ? "," : "") << s.nodes[nodes[i]].part;
        f << "],\"beams\":[";
        for (size_t i = 0; i < s.beams.size(); ++i) f << (i ? "," : "") << s.beams[i].a << "," << s.beams[i].b;
        f << "],\"zones\":[";
        for (size_t i = 0; i < s.beams.size(); ++i) f << (i ? "," : "") << s.beams[i].m.zone;
        f << "],\"brokenTime\":[";
        char buf[32];
        for (size_t i = 0; i < s.beams.size(); ++i) { std::snprintf(buf, sizeof buf, "%.4f", s.beams[i].tBroken); f << (i ? "," : "") << buf; }
        f << "],\"plasticStrain\":[";
        for (size_t i = 0; i < s.beams.size(); ++i) { std::snprintf(buf, sizeof buf, "%.4f", std::fabs(s.beams[i].L0 / s.beams[i].Lorig - 1)); f << (i ? "," : "") << buf; }
        f << "],\"colliders\":[";
        for (size_t i = 0; i < s.colliders.size(); ++i) {
            const Collider& c = s.colliders[i];
            std::snprintf(buf, sizeof buf, "%d", (int)c.kind);
            f << (i ? "," : "") << "{\"kind\":" << buf << ",\"c\":[" << c.c.x << "," << c.c.y << "," << c.c.z << "],\"half\":[" << c.half.x << "," << c.half.y << "," << c.half.z
              << "],\"yaw\":" << c.yaw << ",\"radius\":" << c.radius << ",\"height\":" << c.height << "}";
        }
        f << "],\"times\":[";
        for (size_t i = 0; i < times.size(); ++i) { std::snprintf(buf, sizeof buf, "%.4f", times[i]); f << (i ? "," : "") << buf; }
        f << "],\"frames\":[";
        for (size_t i = 0; i < frames.size(); ++i) {
            f << (i ? "," : "") << "[";
            for (size_t k = 0; k < frames[i].size(); ++k) f << (k ? "," : "") << frames[i][k];
            f << "]";
        }
        f << "]}\n";
        (void)v;
    }
};

// Largest rise of the mechanical energy above its lowest value so far: a crash may only lose energy.
struct EnergyWatch {
    double low = 1e300, rise = 0;
    void look(const Sim& s) {
        const double e = s.kinetic() + s.potential() - s.energy.external;
        low = std::min(low, e);
        rise = std::max(rise, e - low);
    }
};

// ------------------------------------------------------------------ scenario base
struct Bench {
    Sim sim;
    Vehicle veh;
    Replay rep;
    std::string out, name;
    std::vector<int> brakeHold;
    std::function<void(Sim&)> extra;

    explicit Bench(const std::string& nm, double z0 = 0.0) : name(nm) {
        out = args("out", "results");
        VehicleParams P;
        P.crushF0 = argd("f0", P.crushF0);
        P.crushF1 = argd("f1", P.crushF1);
        P.strength = argd("strength", 1.0);
        P.bayStiffness = argd("bayk", P.bayStiffness);
        P.crumpleCap = argd("cap", P.crumpleCap);
        P.minRest = argd("minrest", P.minRest);
        P.tensionRatio = argd("tension", P.tensionRatio);
        P.solidVolume = argd("solid", P.solidVolume);
        P.solidBulk = argd("bulk", P.solidBulk);
        P.bumperStiffness = argd("bumperk", P.bumperStiffness);
        P.springGrowth = argd("growth", P.springGrowth);
        P.engineSetback = argd("setback", P.engineSetback);
        P.rearF0 = argd("r0", P.rearF0);
        P.rearF1 = argd("r1", P.rearF1);
        P.sideForce = argd("sidef", P.sideForce);
        P.doorForce = argd("doorf", P.doorForce);
        P.doorMembrane = argd("doorm", P.doorMembrane);
        P.tyreDampScale = argd("tyredamp", P.tyreDampScale);
        P.tyreContactZeta = argd("tyrezeta", P.tyreContactZeta);
        P.hystereticSpeed = argd("hyst", P.hystereticSpeed);
        P.smoothTread = argd("arcs", P.smoothTread) > 0;
        P.antiRollF = argd("arbf", P.antiRollF);
        P.abs = argd("abs", P.abs) > 0;
        P.brakeTorqueF = argd("bf", P.brakeTorqueF);
        P.brakeTorqueR = argd("br", P.brakeTorqueR);
        P.antiRollR = argd("arbr", P.antiRollR);
        P.stribeckSpeed = argd("stribeck", P.stribeckSpeed);
        P.cdA = argd("cda", P.cdA);
        P.tyrePSI = argd("psi", P.tyrePSI);
        P.frictionCoef = argd("mu", P.frictionCoef);
        P.slidingFrictionCoef = argd("mus", P.slidingFrictionCoef);
        Collider g;
        g.kind = Shape::Ground;
        g.friction = argd("ground", 1.0);
        g.name = "ground";
        sim.colliders.push_back(g);
        sim.dt = 1.0 / argd("rate", 2000);  // time-step convergence checks only: the reference rate is 2 kHz
        sim.skinOmega = argd("skinw", sim.skinOmega);
        sim.skinZeta = argd("skinz", sim.skinZeta);
        veh = buildVehicle(sim, P, V3(0, 0, z0));
        veh.pt.clutch = 0;
        sim.externalForces = [this](Sim& s) { veh.forces(s); if (extra) extra(s); };
        rep.on = argd("replay", 0) > 0;
        for (int i = 0; i < (int)sim.nodes.size(); ++i) rep.nodes.push_back(i);
    }
    void settle(double seconds = 1.0) {
        veh.ctl.brake = 0.4;
        sim.run(seconds);
        veh.ctl.brake = 0;
        sim.energy = Energy();
    }
    // set a rolling speed (m/s) along +x on every node, wheels spinning
    void launch(double v) {
        for (Node& n : sim.nodes) n.v = V3(v, 0, 0);
        for (Wheel& w : veh.wheels) {
            V3 c = (sim.nodes[w.axleIn].p + sim.nodes[w.axleOut].p) * 0.5;
            double rEff = std::max(0.2, c.z - sim.colliders[0].c.z);
            V3 om(0, v / rEff, 0);
            for (int id : w.rotating) sim.nodes[id].v = V3(v, 0, 0) + cross(om, sim.nodes[id].p - c);
        }
        veh.pt.omegaE = 2 * PI * 900 / 60;
    }
    V3 cog() const { return sim.centerOfMass(veh.sprung); }
    V3 cogVel() const { return sim.velocityOfMass(veh.sprung); }
    double frontX() const { double m = -1e9; for (int id : veh.body) m = std::max(m, sim.nodes[id].p.x); for (int id : veh.engine) m = std::max(m, sim.nodes[id].p.x); return m; }
    void finish(const Metrics& m, const Series& s) {
        writeSeries(out + "/" + name + ".csv", s);
        writeMetrics(out + "/" + name + ".json", name, m);
        rep.write(out + "/" + name + ".replay.json", sim, veh);
        std::printf("%s:", name.c_str());
        for (auto& kv : m.num) std::printf(" %s=%.4g", kv.first.c_str(), kv.second);
        std::printf("\n");
    }
    void zoneWork(Metrics& m, const std::string& prefix) const {
        std::vector<double> w(Z_COUNT, 0.0);
        std::vector<int> br(Z_COUNT, 0);
        for (const Beam& b : sim.beams) { w[b.m.zone] += b.plasticWork; if (b.broken) br[b.m.zone]++; }
        for (int z = 1; z < Z_COUNT; ++z) {
            if (w[z] > 0.5) m.set(prefix + "plastic_J_" + zoneName(z), w[z]);
            if (br[z] > 0) m.set(prefix + "broken_" + zoneName(z), br[z]);
        }
    }
    double steerAvg() const { return 0.5 * (veh.steerAngle(sim, veh.wheels[0]) + veh.steerAngle(sim, veh.wheels[1])); }
};

// ------------------------------------------------------------------ crash family
static Collider wallBox(double xFace, double yMin, double yMax, const std::string& nm) {
    Collider w;
    w.kind = Shape::Box;
    w.c = V3(xFace + 1.0, 0.5 * (yMin + yMax), 1.0);
    w.half = V3(1.0, 0.5 * (yMax - yMin), 1.0);
    w.friction = 0.5;
    w.name = nm;
    return w;
}

static int scenarioCrash(const std::string& kind) {
    double kmh = argd("speed", 56.0);
    char nm[96];
    std::snprintf(nm, sizeof nm, "%s_%02.0fkmh", kind.c_str(), kmh);
    Bench B(args("name", nm));
    B.settle(1.0);
    const double v0 = kmh / 3.6;
    double xf = B.frontX();
    int wallIdx = (int)B.sim.colliders.size();
    if (kind == "wall") B.sim.colliders.push_back(wallBox(xf + 0.05, -3, 3, "rigid wall"));
    else if (kind == "offset") {
        double halfW = 0.82, overlap = argd("overlap", 0.4);
        B.sim.colliders.push_back(wallBox(xf + 0.05, halfW - 2 * halfW * overlap, 3, "rigid offset barrier"));
    } else if (kind == "pole") {
        Collider p;
        p.kind = Shape::Cylinder;
        p.radius = argd("radius", 0.127);
        p.c = V3(xf + 0.05 + p.radius, argd("y", 0.0), 0);
        p.height = 3;
        p.friction = 0.5;
        p.name = "rigid pole";
        B.sim.colliders.push_back(p);
    }
    double L0 = B.veh.length(B.sim), L0l = B.veh.lengthSide(B.sim, 1), L0r = B.veh.lengthSide(B.sim, -1);
    double fw0 = 0.5 * (B.veh.lengthSide(B.sim, 1) + B.veh.lengthSide(B.sim, -1));
    auto firewall = [&](const std::vector<int>& ids) {
        V3 f = B.veh.forward(B.sim), fw;
        for (int id : ids) fw += B.sim.nodes[id].p / (double)ids.size();
        V3 ref = (B.sim.nodes[B.veh.cabinRef[0]].p + B.sim.nodes[B.veh.cabinRef[1]].p) * 0.5;
        return dot(fw - ref, f);
    };
    double fwL0 = firewall(B.veh.firewallLow), toe0 = firewall(B.veh.toePan);
    // deepest point of the bumper face: what a tape measure reads after a pole impact
    auto bumper = [&](int lv, int j) { return firewall({B.veh.shell.grid[0][lv][j]}); };
    double face0[2][5];
    for (int lv : {LOW, MID}) for (int j = 0; j < 5; ++j) face0[lv][j] = bumper(lv, j);
    (void)fw0;
    B.launch(v0);
    double ke0 = B.sim.kinetic(), pe0 = B.sim.potential();
    Series S;
    S.cols = {"t", "vx_cabin", "crush", "crush_left", "crush_right", "plastic_J", "broken", "vx_cog"};
    double tContact = -1, maxCrush = 0, vcogMin = 1e9, tSep = -1;
    const double T = B.sim.t + argd("duration", 1.5);
    int frame = 0;
    EnergyWatch watch;
    while (B.sim.t < T) {
        // after the rebound the driver brakes so the residual crush is read at rest
        if (tContact > 0 && B.sim.t > tContact + 0.3) B.veh.ctl.brake = 0.6;
        B.sim.step();
        watch.look(B.sim);
        if (tContact < 0) {
            for (const Contact& c : B.sim.contacts) if (c.collider == wallIdx) { tContact = B.sim.t; break; }
            if (B.sim.edgeContacts > 0) tContact = B.sim.t;
        }
        double vx = B.sim.velocityOfMass(B.veh.cabinFloor).x;
        double vcog = B.sim.velocityOfMass(B.veh.all).x;
        vcogMin = std::min(vcogMin, vcog);
        bool touching = B.sim.edgeContacts > 0;
        for (const Contact& c : B.sim.contacts) if (c.collider == wallIdx) { touching = true; break; }
        if (tContact > 0 && !touching && tSep < 0) tSep = B.sim.t;
        double L = B.veh.length(B.sim);
        maxCrush = std::max(maxCrush, L0 - L);
        S.row({B.sim.t, vx, L0 - L, L0l - B.veh.lengthSide(B.sim, 1), L0r - B.veh.lengthSide(B.sim, -1), B.sim.energy.plastic, (double)B.sim.brokenCount, vcog});
        if (++frame % (B.sim.t < (tContact < 0 ? 0 : tContact) + 0.25 ? 10 : 40) == 0) B.rep.capture(B.sim);
    }
    // pulse metrics from the cabin (B-pillar) velocity, CFC 60
    std::vector<double> t = S.col("t"), vx = S.col("vx_cabin");
    std::vector<double> a(vx.size(), 0.0);
    for (size_t i = 1; i + 1 < vx.size(); ++i) a[i] = (vx[i + 1] - vx[i - 1]) / (2 * B.sim.dt);
    std::vector<double> af = cfc(a, B.sim.dt, 60);
    size_t i0 = 0;
    while (i0 < t.size() && t[i0] < tContact) ++i0;
    double peak = 0, vmin = 1e9, tvmin = 0;
    for (size_t i = i0; i < t.size(); ++i) {
        peak = std::max(peak, -af[i] / GRAV);
        if (vx[i] < vmin) { vmin = vx[i]; tvmin = t[i]; }
    }
    // end of pulse: first time the velocity integrated from the CFC 60 cabin acceleration
    // reaches zero (NCAP-style time to zero velocity; the raw floor velocity vibrates)
    double tEnd = tvmin, vInt = v0;
    for (size_t i = i0; i < t.size(); ++i) {
        vInt += af[i] * B.sim.dt;
        if (vInt <= 0) { tEnd = t[i]; break; }
    }
    Metrics M;
    M.tag("reference_frame", "x forward, crush measured bumper face to B-pillar sill along heading");
    M.set("speed_kmh", kmh);
    M.set("mass_kg", B.sim.mass(B.veh.all));
    M.set("kinetic_J", ke0);
    M.set("t_contact_s", tContact);
    M.set("crush_dynamic_m", maxCrush);
    M.set("crush_residual_m", L0 - B.veh.length(B.sim));
    M.set("crush_residual_left_m", L0l - B.veh.lengthSide(B.sim, 1));
    M.set("crush_residual_right_m", L0r - B.veh.lengthSide(B.sim, -1));
    double deepest = 0;
    for (int lv : {LOW, MID}) for (int j = 0; j < 5; ++j) deepest = std::max(deepest, face0[lv][j] - bumper(lv, j));
    M.set("crush_max_residual_m", deepest);
    M.set("firewall_intrusion_m", fwL0 - firewall(B.veh.firewallLow));
    M.set("toepan_intrusion_m", toe0 - firewall(B.veh.toePan));
    M.set("pulse_peak_g_cfc60", peak);
    M.set("pulse_duration_s", tEnd - tContact);
    M.set("pulse_mean_g", v0 / std::max(1e-6, tEnd - tContact) / GRAV);
    M.set("t_separation_s", tSep);
    M.set("rebound_speed_ms", std::max(0.0, -vcogMin));          // whole-vehicle momentum
    M.set("restitution", std::max(0.0, -vcogMin) / v0);
    M.set("cabin_rebound_peak_ms", std::max(0.0, -vmin));        // floor-average, includes vibration
    const Energy& E = B.sim.energy;
    double diss = E.lost();
    M.set("energy_plastic_J", E.plastic);
    M.set("energy_damping_J", E.damping);
    M.set("energy_friction_J", E.friction);
    M.set("energy_contact_J", E.contactDamping);
    M.set("energy_brakes_J", E.brakes);
    double lost = ke0 + pe0 + E.external - B.sim.kinetic() - B.sim.potential();
    M.set("energy_mech_lost_J", lost);
    M.set("plastic_share_of_loss", E.plastic / lost);
    M.set("energy_booking_bias", (diss - lost) / ke0);  // booked dissipation minus measured loss, / initial KE
    M.set("energy_largest_rise", watch.rise / ke0);
    M.set("max_omega_dt_end", B.sim.maxOmega() * B.sim.dt);
    M.set("broken_beams", B.sim.brokenCount);
    int glassBroken = 0;
    for (int id : B.veh.glassBeams) glassBroken += B.sim.beams[id].broken;
    M.set("glass_beams_broken", glassBroken);
    int mounts = 0;
    for (int i = B.veh.mountBeamsBegin; i < B.veh.mountBeamsEnd; ++i) mounts += B.sim.beams[i].broken;
    M.set("engine_mounts_broken", mounts);
    M.set("toe_front_left_deg", B.veh.steerAngle(B.sim, B.veh.wheels[0]) * 180 / PI);
    M.set("toe_front_right_deg", B.veh.steerAngle(B.sim, B.veh.wheels[1]) * 180 / PI);
    // where the front crushed: remaining length of each bay, fraction of its initial length
    {
        const Body& sh = B.veh.shell;
        V3 f = B.veh.forward(B.sim);
        auto meanX = [&](int st) { V3 p; int n = 0; for (int lv : {LOW, MID}) for (int id : sh.grid[st][lv]) { p += B.sim.nodes[id].p; ++n; } return dot(p / n, f); };
        for (int i = 0; i < sh.shape.firewall; ++i) {
            char k[32];
            std::snprintf(k, sizeof k, "bay%d_length_ratio", i + 1);
            M.set(k, (meanX(i) - meanX(i + 1)) / (sh.shape.st[i].x - sh.shape.st[i + 1].x));
        }
    }
    B.zoneWork(M, "");
    B.finish(M, S);
    return 0;
}

// ------------------------------------------------------------------ two cars
// Lengths that a crash changes, measured in the car's own axes.
struct Gauge {
    double front = 0, rear = 0;   // bumper faces to the floor centre at the B-pillar
    double left = 0, right = 0;   // B-pillar at bumper height to the floor centre
    double door[2] = {0, 0}, belt[2] = {0, 0}, sill[2] = {0, 0};  // mid front door, belt line and sill at the B-pillar
    static Gauge of(const Sim& s, const Vehicle& v) {
        const Body& b = v.shell;
        const int BP = b.shape.bPillar, NS = (int)b.grid.size();
        const V3 f = v.forward(s), l = v.left(s), c = s.nodes[b.grid[BP][LOW][2]].p;
        auto mean = [&](int st) { V3 p; int n = 0; for (int lv : {LOW, MID}) for (int id : b.grid[st][lv]) { p += s.nodes[id].p; ++n; } return p / n; };
        Gauge g;
        g.front = dot(mean(0) - c, f);
        g.rear = dot(c - mean(NS - 1), f);
        const V3 cA = s.nodes[b.grid[b.shape.aPillar][LOW][2]].p;
        for (int k = 0; k < 2; ++k) {
            const double sg = k ? -1 : 1;
            (k ? g.right : g.left) = sg * dot(s.nodes[b.grid[BP][DOOR][k]].p - c, l);
            g.door[k] = sg * dot(s.nodes[b.grid[b.shape.aPillar][DOOR][k]].p - cA, l);
            g.belt[k] = sg * dot(s.nodes[b.outer(BP, MID, k)].p - c, l);
            g.sill[k] = sg * dot(s.nodes[b.outer(BP, LOW, k)].p - c, l);
        }
        return g;
    }
};

// Reversing into a rigid wall: rear crush against the CRASH3 rear stiffness of small cars.
static int scenarioRearWall() {
    const double kmh = argd("speed", 40);
    char nm[48];
    std::snprintf(nm, sizeof nm, "rearwall_%02.0fkmh", kmh);
    Bench B(args("name", nm));
    B.settle(1.0);
    Sim& s = B.sim;
    double xr = 1e9;
    for (int id : B.veh.body) xr = std::min(xr, s.nodes[id].p.x);
    Collider w = wallBox(0, -3, 3, "rigid wall");
    w.c.x = xr - 0.05 - w.half.x;
    s.colliders.push_back(w);
    const Gauge g0 = Gauge::of(s, B.veh);
    setSpeed(s, B.veh, -kmh / 3.6, 0);
    const double t0 = s.t;
    double dyn = 0, vMax = 0;
    Series S;
    S.cols = {"t", "vx", "crush"};
    while (s.t < t0 + argd("duration", 0.9)) {
        if (s.t > t0 + 0.4) B.veh.ctl.brake = 0.6;
        s.step();
        const double v = s.velocityOfMass(B.veh.all).x, c = g0.rear - Gauge::of(s, B.veh).rear;
        dyn = std::max(dyn, c);
        vMax = std::max(vMax, v);
        if (s.steps % 4 == 0) S.row({s.t, v, c});
        if (s.steps % 20 == 0) B.rep.capture(s);
    }
    Metrics M;
    M.set("speed_kmh", kmh);
    M.set("crush_rear_dynamic_m", dyn);
    M.set("crush_rear_residual_m", g0.rear - Gauge::of(s, B.veh).rear);
    M.set("restitution", vMax / (kmh / 3.6));
    M.set("broken_beams", s.brokenCount);
    M.set("max_omega_dt_end", s.maxOmega() * s.dt);
    B.zoneWork(M, "");
    B.finish(M, S);
    return 0;
}

// headon: both cars at `speed`, `overlap` = shared width fraction. rearend: car 1 at `speed`
// into car 2 at `speed2` (default 0). side: car 1 at `speed` into the side of car 2.
// Every skin must be a closed surface seen from outside: its volume is positive and does not
// depend on the heading. (A car turned by 180 degrees once had its faces inside out.)
static double skinVolume(const Sim& s, const Skin& k) {
    double v = 0;
    const V3 o = s.nodes[k.tris[0].a].p;
    for (const Tri& t : k.tris) v += dot(s.nodes[t.a].p - o, cross(s.nodes[t.b].p - o, s.nodes[t.c].p - o)) / 6;
    return v;
}

static int scenarioTwoCars(const std::string& kind) {
    const double kmh = argd("speed", 56), overlap = argd("overlap", 1.0);
    char nm[96];
    std::snprintf(nm, sizeof nm, "%s_%02.0fkmh%s", kind.c_str(), kmh, overlap < 1 ? "_offset" : "");
    Bench B(args("name", nm));
    Sim& s = B.sim;
    VehicleParams P2 = B.veh.P;
    P2.mass = argd("mass2", P2.mass);
    const double r2 = P2.mass / B.veh.P.mass;  // a heavier car of the same design is stronger in proportion
    P2.crushF0 *= r2; P2.crushF1 *= r2; P2.rearF0 *= r2; P2.rearF1 *= r2;
    P2.springF *= r2; P2.springR *= r2;
    Vehicle v2 = buildVehicle(s, P2, V3(0, 0, 0));
    v2.pt.clutch = 0;
    for (int i = (int)B.rep.nodes.size(); i < (int)s.nodes.size(); ++i) B.rep.nodes.push_back(i);  // both cars in the replay
    const double side = 0.2, halfW = 0.66, reach = 2.0;  // initial gap, bumper half width, bumper distance from the origin
    double yaw = 0, sp2 = argd("speed2", kind == "headon" ? kmh : 0);
    V3 at;
    if (kind == "headon") { yaw = PI; at = V3(2 * reach + side, 2 * halfW * (1 - overlap), 0); }
    else if (kind == "rearend") { at = V3(2 * reach + side, 2 * halfW * (1 - overlap), 0); }
    else { yaw = PI / 2; at = V3(reach + 0.85 + side, argd("aim", 0.3), 0); }  // struck at the B-pillar / rear door
    placeVehicle(s, v2, yaw, at);
    const bool swap = argd("swap", 0) > 0;  // order of the contact pairs: must not decide who crushes more
    addVehicleSkin(s, swap ? v2 : B.veh, 1);
    addVehicleSkin(s, swap ? B.veh : v2, 2);
    for (const Skin& k : s.skins)
        if (skinVolume(s, k) < 3) { std::printf("skin of %.2f m3: not closed or inside out\n", skinVolume(s, k)); return 1; }
    B.extra = [&](Sim& q) { v2.forces(q); };
    v2.ctl.brake = 0.4;
    B.settle(1.0);
    v2.ctl.brake = 0;
    Vehicle* car[2] = {&B.veh, &v2};
    Gauge g0[2] = {Gauge::of(s, *car[0]), Gauge::of(s, *car[1])};
    setSpeed(s, *car[0], kmh / 3.6, 0);
    setSpeed(s, *car[1], sp2 / 3.6, 0);
    V3 u0[2];
    for (int i = 0; i < 2; ++i) u0[i] = s.velocityOfMass(car[i]->all);
    const double m1 = s.mass(car[0]->all), m2 = s.mass(car[1]->all), ke0 = s.kinetic(), pe0 = s.potential();
    const V3 mom0 = u0[0] * m1 + u0[1] * m2;
    Series S;
    S.cols = {"t", "vx_1", "vy_1", "vx_2", "vy_2", "crush_1", "contacts"};
    std::vector<double> cab[2][2];
    double tHit = -1, tEnd = s.t + argd("duration", 0.9);
    V3 mom1;
    V3 uSep[2];
    double dv[2] = {0, 0};
    double tSep = -1;
    size_t maxContacts = 0;
    int frame = 0;
    EnergyWatch watch;
    while (s.t < tEnd) {
        s.step();
        watch.look(s);
        if (tHit < 0 && !s.skinContacts.empty()) tHit = s.t;
        if (tHit > 0 && s.t < tHit + 0.20)
            for (int i = 0; i < 2; ++i) dv[i] = std::max(dv[i], norm(s.velocityOfMass(car[i]->all) - u0[i]));
        if (tHit > 0 && s.t < tHit + 0.35 && !s.skinContacts.empty()) {  // last touch of the main impact
            tSep = s.t;
            for (int i = 0; i < 2; ++i) uSep[i] = s.velocityOfMass(car[i]->all);
            mom1 = uSep[0] * m1 + uSep[1] * m2;
        }
        maxContacts = std::max(maxContacts, s.skinContacts.size());
        if (tHit > 0 && s.t > tHit + 0.35) { B.veh.ctl.brake = 0.6; v2.ctl.brake = 0.6; }
        for (int i = 0; i < 2; ++i) {
            const V3 v = s.velocityOfMass(car[i]->cabinFloor);
            cab[i][0].push_back(v.x);
            cab[i][1].push_back(v.y);
        }
        if (++frame % 4 == 0) {
            const V3 a = s.velocityOfMass(car[0]->all), b = s.velocityOfMass(car[1]->all);
            S.row({s.t, a.x, a.y, b.x, b.y, g0[0].front - Gauge::of(s, *car[0]).front, (double)s.skinContacts.size()});
        }
        if (frame % (tHit > 0 && s.t < tHit + 0.25 ? 10 : 40) == 0) B.rep.capture(s);
    }
    Metrics M;
    M.set("speed_kmh", kmh);
    M.set("speed2_kmh", sp2);
    M.set("overlap", overlap);
    M.set("mass1_kg", m1);
    M.set("mass2_kg", m2);
    M.set("contact_duration_s", tSep - tHit);
    M.set("max_skin_contacts", (double)maxContacts);
    M.set("skin_volume_m3", skinVolume(s, s.skins[0]));
    for (int i = 0; i < 2; ++i) {
        const std::string k = i ? "car2_" : "car1_";
        const Gauge g = Gauge::of(s, *car[i]);
        M.set(k + "delta_v_kmh", dv[i] * 3.6);
        M.set(k + "crush_front_m", g0[i].front - g.front);
        M.set(k + "crush_rear_m", g0[i].rear - g.rear);
        M.set(k + "intrusion_left_m", g0[i].left - g.left);
        M.set(k + "intrusion_right_m", g0[i].right - g.right);
        if (kind == "side" && i == 1) {
            M.set("struck_mid_door_m", std::max(g0[i].door[0] - g.door[0], g0[i].door[1] - g.door[1]));
            M.set("struck_belt_m", std::max(g0[i].belt[0] - g.belt[0], g0[i].belt[1] - g.belt[1]));
            M.set("struck_sill_m", std::max(g0[i].sill[0] - g.sill[0], g0[i].sill[1] - g.sill[1]));
        }
        double peak = 0;
        std::vector<double> ax(cab[i][0].size(), 0.0), ay(ax);
        for (size_t q = 1; q + 1 < ax.size(); ++q) { ax[q] = (cab[i][0][q + 1] - cab[i][0][q - 1]) / (2 * s.dt); ay[q] = (cab[i][1][q + 1] - cab[i][1][q - 1]) / (2 * s.dt); }
        ax = cfc(ax, s.dt, 60);
        ay = cfc(ay, s.dt, 60);
        for (size_t q = 0; q < ax.size(); ++q) peak = std::max(peak, std::hypot(ax[q], ay[q]) / GRAV);
        M.set(k + "pulse_peak_g_cfc60", peak);
    }
    const V3 w0 = u0[0] - u0[1], w1 = uSep[0] - uSep[1];
    M.set("restitution", std::max(0.0, -dot(w1, w0) / dot(w0, w0)));
    M.set("momentum_change_share", norm(mom1 - mom0) / (m1 * norm(u0[0]) + m2 * norm(u0[1])));  // tyres on the road only
    const Energy& E = s.energy;
    const double lost = ke0 + pe0 + E.external - s.kinetic() - s.potential();
    M.set("energy_plastic_J", E.plastic);
    M.set("energy_mech_lost_J", lost);
    M.set("energy_booking_bias", (E.lost() - lost) / ke0);
    M.set("energy_largest_rise", watch.rise / ke0);
    M.set("broken_beams", s.brokenCount);
    B.finish(M, S);
    return 0;
}

// ------------------------------------------------------------------ repeated impacts
static int scenarioRepeat() {
    double kmh = argd("speed", 30.0);
    int times = (int)argd("times", 2);
    char nm[64];
    std::snprintf(nm, sizeof nm, "repeat_%dx%02.0fkmh", times, kmh);
    Bench B(args("name", nm));
    B.settle(1.0);
    Series S;
    S.cols = {"hit", "crush_residual", "plastic_J"};
    double L0 = B.veh.length(B.sim);
    Metrics M;
    M.set("speed_kmh", kmh);
    int wall = -1;
    double prev = 0;
    for (int h = 1; h <= times; ++h) {
        double xf = B.frontX();
        Collider w = wallBox(xf + 0.05, -3, 3, "rigid wall");
        if (wall < 0) { wall = (int)B.sim.colliders.size(); B.sim.colliders.push_back(w); }
        else B.sim.colliders[wall] = w;
        B.launch(kmh / 3.6);
        B.sim.run(1.0);
        B.sim.colliders[wall].c.x += 50;  // move the wall away, let the car settle
        B.veh.ctl.brake = 0.4;
        B.sim.run(0.5);
        B.veh.ctl.brake = 0;
        double c = L0 - B.veh.length(B.sim);
        S.row({(double)h, c, B.sim.energy.plastic});
        char k[48];
        std::snprintf(k, sizeof k, "crush_after_hit%d_m", h);
        M.set(k, c);
        std::snprintf(k, sizeof k, "increment_hit%d_m", h);
        M.set(k, c - prev);
        prev = c;
        B.rep.capture(B.sim);
    }
    M.set("energy_plastic_J", B.sim.energy.plastic);
    B.zoneWork(M, "");
    B.finish(M, S);
    return 0;
}

// ------------------------------------------------------------------ suspension family
static int scenarioBounce() {
    // Step method: a static extra load gives the heave stiffness (k = dF / dz); the
    // release gives the overshoot (damping ratio) and the time to the first peak
    // (damped frequency). Brakes stay on so the car cannot creep.
    Bench B(args("name", "bounce"));
    B.veh.ctl.brake = 0.4;
    B.sim.run(1.5);
    double Ms = B.sim.mass(B.veh.sprung);
    double F = argd("load_fraction", 0.3) * Ms * GRAV, load = 0;
    B.extra = [&](Sim& s) { for (int id : B.veh.sprung) s.nodes[id].f += V3(0, 0, -load * s.nodes[id].m / Ms); };
    auto avgZ = [&](double T) { double z = 0; int n = 0; double t1 = B.sim.t + T; while (B.sim.t < t1) { B.sim.step(); z += B.cog().z; ++n; } return z / n; };
    double z0 = avgZ(0.3);
    double tl = B.sim.t;
    while (B.sim.t < tl + 0.5) { load = F * (B.sim.t - tl) / 0.5; B.sim.step(); }
    load = F;
    B.sim.run(1.5);
    double z1 = avgZ(0.3);
    double k = F / (z0 - z1);
    load = 0;  // release
    double tr = B.sim.t, peak = -1e9, tPeak = 0;
    Series S;
    S.cols = {"t", "heave"};
    while (B.sim.t < tr + 3.0) {
        B.sim.step();
        double h = B.cog().z - z0;
        if (h > peak && B.sim.t < tr + 1.5) { peak = h; tPeak = B.sim.t - tr; }
        if (B.sim.steps % 4 == 0) S.row({B.sim.t - tr, h});
    }
    double os = peak / (z0 - z1);
    double zeta = os > 0 ? -std::log(os) / std::sqrt(PI * PI + std::log(os) * std::log(os)) : 1.0;
    Metrics M;
    M.set("sprung_mass_kg", Ms);
    M.set("heave_stiffness_Npm", k);
    M.set("heave_frequency_static_hz", std::sqrt(k / Ms) / (2 * PI));
    M.set("release_overshoot", os);
    M.set("heave_damping_ratio", zeta);
    M.set("heave_frequency_damped_hz", os > 0 ? 1.0 / (2 * tPeak) : NAN);
    M.set("static_cog_height_m", z0);
    B.finish(M, S);
    return 0;
}

static int scenarioDrop() {
    double h = argd("height", 0.5);
    char nm[48];
    std::snprintf(nm, sizeof nm, "drop_%03.0fcm", h * 100);
    Bench B(args("name", nm), h);
    Series S;
    S.cols = {"t", "cog_z", "az_g", "spring_fl"};
    double vzPrev = 0, minSpring = 1e9, peakG = 0;
    int bumpHits = 0;
    while (B.sim.t < 3.0) {
        B.sim.step();
        double vz = B.cogVel().z, az = (vz - vzPrev) / B.sim.dt;
        vzPrev = vz;
        const Beam& sp = B.sim.beams[B.veh.wheels[0].spring];
        double L = norm(B.sim.nodes[sp.b].p - B.sim.nodes[sp.a].p);
        minSpring = std::min(minSpring, L - (sp.Lmin + 0.08));
        if (B.sim.steps % 4 == 0) S.row({B.sim.t, B.cog().z, az / GRAV, L - (sp.Lmin + 0.08)});
        if (B.sim.steps % 40 == 0) B.rep.capture(B.sim);
    }
    std::vector<double> az = S.col("az_g");
    std::vector<double> azf = cfc(az, B.sim.dt * 4, 60);
    for (double a : azf) peakG = std::max(peakG, a);
    Metrics M;
    M.set("drop_height_m", h);
    M.set("peak_body_accel_g_cfc60", peakG);
    M.set("max_front_compression_m", -minSpring);
    M.set("bump_stop_engaged", -minSpring > 0.08 ? 1 : 0);
    M.set("energy_plastic_J", B.sim.energy.plastic);
    B.zoneWork(M, "");
    B.finish(M, S);
    (void)bumpHits;
    return 0;
}

// ------------------------------------------------------------------ driver helpers
struct SpeedPI {
    double kp = 0.8, ki = 0.25, integ = 0;
    void apply(Vehicle& v, double target, double speed, double dt) {
        double e = target - speed;
        integ = std::max(-2.0, std::min(2.0, integ + e * dt));
        double u = kp * e + ki * integ;
        v.ctl.throttle = std::max(0.0, std::min(1.0, u));
        v.ctl.brake = std::max(0.0, std::min(1.0, -u * 0.5));
    }
};

// pure pursuit on a polyline path (x, y)
struct Path {
    std::vector<V3> pts;
    size_t near(const V3& p, size_t hint) const {
        size_t best = hint;
        double bd = 1e18;
        for (size_t i = (hint > 50 ? hint - 50 : 0); i < std::min(pts.size(), hint + 400); ++i) {
            double d = (pts[i].x - p.x) * (pts[i].x - p.x) + (pts[i].y - p.y) * (pts[i].y - p.y);
            if (d < bd) { bd = d; best = i; }
        }
        return best;
    }
};

static double purePursuit(const Path& path, size_t& idx, const V3& pos, double yaw, double look, double wheelbase, double maxSteer) {
    idx = path.near(pos, idx);
    size_t j = idx;
    while (j + 1 < path.pts.size()) {
        double d = std::hypot(path.pts[j].x - pos.x, path.pts[j].y - pos.y);
        if (d >= look) break;
        ++j;
    }
    V3 g = path.pts[j];
    double dx = g.x - pos.x, dy = g.y - pos.y;
    double lx = std::cos(yaw) * dx + std::sin(yaw) * dy, ly = -std::sin(yaw) * dx + std::cos(yaw) * dy;
    double ld2 = lx * lx + ly * ly;
    double kappa = 2 * ly / std::max(1e-6, ld2);
    double delta = std::atan(kappa * wheelbase);
    return std::max(-1.0, std::min(1.0, delta / maxSteer));
}

static double cross_track(const Path& path, size_t idx, const V3& pos) {
    size_t i = std::min(idx, path.pts.size() - 2);
    V3 a = path.pts[i], b = path.pts[i + 1];
    double tx = b.x - a.x, ty = b.y - a.y, l = std::hypot(tx, ty);
    if (l < 1e-9) return 0;
    return ((pos.x - a.x) * (-ty) + (pos.y - a.y) * tx) / l;
}

// ------------------------------------------------------------------ longitudinal family
static int scenarioAccel() {
    Bench B(args("name", "accel"));
    B.settle(1.0);
    Vehicle& V = B.veh;
    V.pt.gear = 0;
    V.pt.clutch = 0;
    V.pt.omegaE = 2 * PI * argd("launch_rpm", 3500) / 60;
    V.ctl.throttle = 1;
    double t0 = B.sim.t, x0 = B.cog().x, t100 = NAN, t60 = NAN, tq = NAN;
    double vmax = 0, tAtVmax = 0;
    Series S;
    S.cols = {"t", "speed_kmh", "rpm", "gear", "wheel_torque", "omega_fl", "omega_rl"};
    const double T = argd("duration", 90);
    while (B.sim.t - t0 < T) {
        double el = B.sim.t - t0;
        V.pt.clutch = std::min(1.0, el / 0.6);
        B.sim.step();
        double v = B.cogVel().x * 3.6;
        if (std::isnan(t60) && v >= 60) t60 = el;
        if (std::isnan(t100) && v >= 100) t100 = el;
        if (std::isnan(tq) && B.cog().x - x0 >= 402.336) tq = el;
        if (v > vmax + 0.05) { vmax = v; tAtVmax = el; }
        if (B.sim.steps % 100 == 0) S.row({el, v, V.engineRPM(), (double)V.pt.gear + 1, V.pt.torqueWheel, V.wheels[0].omega, V.wheels[2].omega});
        if (el - tAtVmax > 8 && el > 40) break;
    }
    Metrics M;
    M.set("t_0_60kmh_s", t60);
    M.set("t_0_100kmh_s", t100);
    M.set("t_quarter_mile_s", tq);
    M.set("v_max_kmh", vmax);
    M.set("t_at_vmax_s", tAtVmax);
    // where the engine power goes at the end of the run, averaged over 1 s
    {
        const Energy e0 = B.sim.energy;
        double wheel = 0, ta = B.sim.t, xa = B.cog().x;
        for (int i = 0; i < 2000; ++i) {
            for (const Wheel& w : V.wheels) if (w.driven) wheel += 0.5 * V.pt.torqueWheel * w.omega * B.sim.dt;
            B.sim.step();
        }
        const double T1 = B.sim.t - ta, v = (B.cog().x - xa) / T1;
        const Energy& e1 = B.sim.energy;
        M.set("power_at_wheels_kw", wheel / T1 / 1000);
        M.set("power_aero_kw", 0.5 * 1.225 * V.P.cdA * v * v * v / 1000);
        M.set("power_beam_damping_kw", (e1.damping - e0.damping) / T1 / 1000);
        M.set("power_contact_damping_kw", (e1.contactDamping - e0.contactDamping) / T1 / 1000);
        M.set("power_tyre_slip_kw", (e1.friction - e0.friction) / T1 / 1000);
    }
    B.finish(M, S);
    return 0;
}

static int scenarioBrake() {
    double kmh = argd("speed", 100);
    char nm[48];
    std::snprintf(nm, sizeof nm, "brake_%03.0fkmh", kmh);
    Bench B(args("name", nm));
    B.settle(1.0);
    B.launch(kmh / 3.6);
    Vehicle& V = B.veh;
    V.steerTarget = 0;
    double t0 = B.sim.t, x0 = B.cog().x, ramp = 0.15;
    Series S;
    S.cols = {"t", "speed_kmh", "decel_g", "omega_fl", "omega_rl", "yaw_deg"};
    double vPrev = kmh / 3.6, tStop = NAN, dist = NAN, mfddStart = NAN, mfddEnd = NAN, xA = 0, xB = 0;
    bool lockF = false, lockR = false;
    double yaw0 = V.yaw(B.sim);
    while (B.sim.t - t0 < 10) {
        double el = B.sim.t - t0;
        V.ctl.brake = std::min(1.0, el / ramp) * argd("pedal", 1.0);
        B.sim.step();
        V3 vel = B.cogVel();
        double v = norm(vel);
        double vx = v;
        if (B.sim.steps % 20 == 0) S.row({el, vx * 3.6, (vPrev - vx) / (20 * B.sim.dt) / GRAV, V.wheels[0].omega, V.wheels[2].omega, (V.yaw(B.sim) - yaw0) * 180 / PI}), vPrev = vx;
        if (vx > 5) {
            for (const Wheel& w : V.wheels) {
                double rolling = vx / 0.27;
                if (std::fabs(w.omega) < 0.1 * rolling) (w.front ? lockF : lockR) = true;
            }
        }
        double v0 = kmh / 3.6;
        if (std::isnan(mfddStart) && vx <= 0.8 * v0) { mfddStart = el; xA = B.cog().x; }
        if (std::isnan(mfddEnd) && vx <= 0.1 * v0) { mfddEnd = el; xB = B.cog().x; }
        if (vx < 0.1) { tStop = el; dist = B.cog().x - x0; break; }
    }
    double v0 = kmh / 3.6, vb = 0.8 * v0, ve = 0.1 * v0;
    Metrics M;
    M.set("speed_kmh", kmh);
    M.set("stopping_distance_m", dist);
    M.set("stopping_time_s", tStop);
    M.set("mfdd_g", (vb * vb - ve * ve) / (2 * (xB - xA)) / GRAV);  // ECE R13 mean fully developed deceleration
    M.set("front_locked", lockF);
    M.set("rear_locked", lockR);
    M.set("yaw_drift_deg", (V.yaw(B.sim) - yaw0) * 180 / PI);
    B.finish(M, S);
    return 0;
}

// Rolling resistance: free rolling without aerodynamic drag. The deceleration times the
// effective mass (rotating parts included) over the weight is the coefficient Crr.
static int scenarioCoast() {
    const double kmh = argd("speed", 60);
    char nm[48];
    std::snprintf(nm, sizeof nm, "coast_%03.0fkmh", kmh);
    Bench B(args("name", nm));
    B.veh.P.cdA = 0;
    B.settle(1.0);
    B.launch(kmh / 3.6);
    B.sim.run(1.0);
    const double M0 = B.sim.mass(B.veh.all);
    double J = 0;  // rotating inertia over radius squared
    for (const Wheel& w : B.veh.wheels) {
        V3 c = (B.sim.nodes[w.axleIn].p + B.sim.nodes[w.axleOut].p) * 0.5;
        for (int id : w.rotating) { V3 r = B.sim.nodes[id].p - c; r.y = 0; J += B.sim.nodes[id].m * dot(r, r); }
    }
    const double v1 = B.sim.velocityOfMass(B.veh.all).x, t1 = B.sim.t, rEff = v1 / std::max(1.0, B.veh.wheels[2].omega);
    double zMin = 1e9, zMax = -1e9;
    while (B.sim.t < t1 + argd("duration", 2.0)) { B.sim.step(); double z = B.cog().z; zMin = std::min(zMin, z); zMax = std::max(zMax, z); }
    const double v2 = B.sim.velocityOfMass(B.veh.all).x, a = (v1 - v2) / (B.sim.t - t1);
    Metrics M;
    M.set("speed_kmh", kmh);
    M.set("rolling_radius_m", rEff);
    M.set("rolling_resistance_coefficient", a * (1 + J / (rEff * rEff) / M0) / GRAV);
    M.set("body_heave_range_mm", (zMax - zMin) * 1000);
    B.finish(M, Series());
    return 0;
}

// ------------------------------------------------------------------ lateral family
static int scenarioSkidpad() {
    double R = argd("radius", 40);
    char nm[48];
    std::snprintf(nm, sizeof nm, "skidpad_r%02.0f", R);
    Bench B(args("name", nm));
    B.settle(1.0);
    Vehicle& V = B.veh;
    V.pt.gear = 1;
    V.pt.clutch = 1;
    V.pt.autoShift = true;
    // circle to the left, tangent to +x at the start position
    V3 start = B.cog();
    Path path;
    for (int i = 0; i <= 20000; ++i) {
        double th = -PI / 2 + i * 0.0025;
        path.pts.push_back(V3(start.x + R * std::cos(th), start.y + R + R * std::sin(th), 0));
    }
    double v0 = argd("v_start", 30) / 3.6, rate = argd("ramp", 0.5) / 3.6;  // km/h per second
    B.launch(v0);
    V.pt.locked = false;
    SpeedPI pi;
    size_t idx = 0;
    double trim = 0;  // slow integral of the path error: without it the driver runs wide as understeer builds up
    Series S;
    S.cols = {"t", "speed_kmh", "ay_g", "steer_deg", "yaw_rate", "radius_err", "beta_deg"};
    double t0 = B.sim.t, maxAy = 0, yawPrev = V.yaw(B.sim), yawRate = 0;
    double sumX = 0, sumY = 0, sumXX = 0, sumXY = 0;
    int nFit = 0;
    bool lost = false;
    while (B.sim.t - t0 < argd("duration", 150)) {
        double el = B.sim.t - t0;
        double target = v0 + rate * el;
        V3 pos = B.cog(), vel = B.cogVel();
        double yaw = V.yaw(B.sim), speed = norm(vel);
        trim += 0.03 * (std::hypot(pos.x - start.x, pos.y - (start.y + R)) - R) * B.sim.dt;
        trim = std::max(-0.4, std::min(0.4, trim));
        V.steerTarget = trim + purePursuit(path, idx, pos, yaw, std::max(4.0, 0.6 * speed), V.P.wheelbase, V.P.steerMaxDeg * PI / 180);
        pi.apply(V, target, speed, B.sim.dt);
        B.sim.step();
        if (B.sim.steps % 40 == 0) {
            double y = V.yaw(B.sim);
            double d = y - yawPrev;
            while (d > PI) d -= 2 * PI;
            while (d < -PI) d += 2 * PI;
            yawRate = d / (40 * B.sim.dt);
            yawPrev = y;
            double ay = yawRate * speed / GRAV;
            double rerr = std::hypot(pos.x - start.x, pos.y - (start.y + R)) - R;
            double beta = std::atan2(dot(vel, V.left(B.sim)), dot(vel, V.forward(B.sim))) * 180 / PI;
            double steer = B.steerAvg() * 180 / PI;
            S.row({el, speed * 3.6, ay, steer, yawRate, rerr, beta});
            if (std::fabs(rerr) < 1.0 && el > 5) {
                maxAy = std::max(maxAy, ay);
                if (ay > 0.1 && ay < 0.4) { sumX += ay; sumY += steer; sumXX += ay * ay; sumXY += ay * steer; ++nFit; }
            }
            if (el > 5 && std::fabs(rerr) > 3.0) { lost = true; break; }
        }
    }
    Metrics M;
    M.set("radius_m", R);
    M.set("max_lateral_g_on_path", maxAy);
    double slope = nFit > 3 ? (nFit * sumXY - sumX * sumY) / (nFit * sumXX - sumX * sumX) : NAN;
    M.set("steer_gradient_deg_per_g", slope);
    M.set("understeer_gradient_deg_per_g", slope);  // constant radius: d(delta)/d(ay), Ackermann term constant
    M.set("ackermann_steer_deg", V.P.wheelbase / R * 180 / PI);
    M.set("left_path", lost ? 1 : 0);
    M.set("speed_at_end_kmh", norm(B.cogVel()) * 3.6);
    B.finish(M, S);
    return 0;
}

static int scenarioStepSteer() {
    double kmh = argd("speed", 80);
    char nm[48];
    std::snprintf(nm, sizeof nm, "stepsteer_%02.0fkmh", kmh);
    Bench B(args("name", nm));
    B.settle(1.0);
    Vehicle& V = B.veh;
    V.pt.gear = kmh > 70 ? 3 : 2;
    V.pt.clutch = 1;
    B.launch(kmh / 3.6);
    V.pt.omegaE = kmh / 3.6 / 0.27 * V.P.gears[V.pt.gear] * V.P.finalDrive;
    SpeedPI pi;
    double u = argd("input", 0.05), tStep = 2.0, rise = 0.1;
    double t0 = B.sim.t;
    Series S;
    S.cols = {"t", "steer_in", "steer_deg", "yaw_rate", "ay_g", "beta_deg", "speed_kmh", "roll_deg"};
    double yawPrev = V.yaw(B.sim);
    bool steering = false;
    while (B.sim.t - t0 < tStep + 4.0) {
        double el = B.sim.t - t0;
        if (el >= tStep && !steering) { steering = true; V.steerRate = u / rise; V.steerTarget = u; }
        V3 vel = B.cogVel();
        if (!steering) pi.apply(V, kmh / 3.6, norm(vel), B.sim.dt);
        else { V.ctl.throttle = std::max(V.ctl.throttle, 0.0); }  // hold throttle position (ISO 7401: constant)
        B.sim.step();
        if (B.sim.steps % 10 == 0) {
            double y = V.yaw(B.sim), d = y - yawPrev;
            while (d > PI) d -= 2 * PI;
            while (d < -PI) d += 2 * PI;
            double r = d / (10 * B.sim.dt);
            yawPrev = y;
            double speed = norm(vel);
            V3 L = V.left(B.sim);
            double roll = std::asin(std::max(-1.0, std::min(1.0, L.z))) * 180 / PI;
            S.row({el, V.ctl.steer, B.steerAvg() * 180 / PI, r, r * speed / GRAV, std::atan2(dot(vel, L), dot(vel, V.forward(B.sim))) * 180 / PI, speed * 3.6, roll});
        }
    }
    std::vector<double> t = S.col("t"), r = S.col("yaw_rate"), in = S.col("steer_in"), ay = S.col("ay_g"), st = S.col("steer_deg"), roll = S.col("roll_deg");
    // smooth the yaw rate (moving average 5 samples = 25 ms)
    std::vector<double> rs(r.size());
    for (size_t i = 0; i < r.size(); ++i) { double s = 0; int n = 0; for (int k = -2; k <= 2; ++k) { long j = (long)i + k; if (j >= 0 && j < (long)r.size()) { s += r[j]; ++n; } } rs[i] = s / n; }
    double rss = 0, ayss = 0, stss = 0, rollss = 0;
    int n = 0;
    // steady state: 1.0-1.5 s after the step, before the speed has decayed
    for (size_t i = 0; i < t.size(); ++i) if (t[i] > tStep + 1.0 && t[i] < tStep + 1.5) { rss += rs[i]; ayss += ay[i]; stss += st[i]; rollss += roll[i]; ++n; }
    rss /= std::max(1, n); ayss /= std::max(1, n); stss /= std::max(1, n); rollss /= std::max(1, n);
    double t50 = NAN, t90 = NAN, tPeak = NAN, peak = 0;
    for (size_t i = 0; i < t.size(); ++i) {
        if (std::isnan(t50) && in[i] >= 0.5 * u) t50 = t[i];
        if (!std::isnan(t50) && std::isnan(t90) && rs[i] >= 0.9 * rss) t90 = t[i];
        if (t[i] > tStep && t[i] < tStep + 1.0 && rs[i] > peak) { peak = rs[i]; tPeak = t[i]; }
    }
    Metrics M;
    M.set("speed_kmh", kmh);
    M.set("steer_input", u);
    M.set("road_wheel_steer_deg", stss);
    M.set("steady_yaw_rate_degs", rss * 180 / PI);
    M.set("steady_lateral_g", ayss);
    M.set("yaw_gain_per_s", rss / std::max(1e-9, stss * PI / 180));
    M.set("yaw_response_time_s", t90 - t50);  // ISO 7401: 50 % input to 90 % steady yaw rate
    M.set("yaw_peak_response_time_s", tPeak - t50);
    M.set("yaw_overshoot_pct", 100 * (peak / std::max(1e-9, rss) - 1));
    M.set("roll_gradient_deg_per_g", ayss > 0.02 ? std::fabs(rollss) / ayss : NAN);
    B.finish(M, S);
    return 0;
}

static int scenarioLaneChange() {
    double kmh = argd("speed", 60);
    char nm[48];
    std::snprintf(nm, sizeof nm, "lanechange_%02.0fkmh", kmh);
    Bench B(args("name", nm));
    B.settle(1.0);
    Vehicle& V = B.veh;
    V.pt.gear = kmh > 70 ? 3 : 2;
    V.pt.clutch = 1;
    B.launch(kmh / 3.6);
    V.pt.omegaE = kmh / 3.6 / 0.27 * V.P.gears[V.pt.gear] * V.P.finalDrive;
    V.steerRate = 4.0;
    // ISO 3888-1-like double lane change: 15 m entry, 30 m shift, 25 m offset 3.5 m, 25 m shift back, 30 m exit
    V3 s0 = B.cog();
    Path path;
    auto yOf = [&](double x) {
        double off = argd("offset", 3.5);
        if (x < 15) return 0.0;
        if (x < 45) return off * 0.5 * (1 - std::cos(PI * (x - 15) / 30));
        if (x < 70) return off;
        if (x < 95) return off * 0.5 * (1 + std::cos(PI * (x - 70) / 25));
        return 0.0;
    };
    for (double x = -5; x < 200; x += 0.05) path.pts.push_back(V3(s0.x + x, s0.y + yOf(x), 0));
    SpeedPI pi;
    size_t idx = 0;
    Series S;
    S.cols = {"t", "x", "y", "path_y", "steer_deg", "ay_g", "yaw_rate", "beta_deg"};
    double yawPrev = V.yaw(B.sim), maxDev = 0, maxAy = 0, maxBeta = 0, maxR = 0;
    double t0 = B.sim.t;
    while (B.cog().x - s0.x < 140 && B.sim.t - t0 < 20) {
        V3 pos = B.cog(), vel = B.cogVel();
        double speed = norm(vel), yaw = V.yaw(B.sim);
        V.steerTarget = purePursuit(path, idx, pos, yaw, std::max(5.0, 0.55 * speed), V.P.wheelbase, V.P.steerMaxDeg * PI / 180);
        pi.apply(V, kmh / 3.6, speed, B.sim.dt);
        B.sim.step();
        if (B.sim.steps % 10 == 0) {
            double y = V.yaw(B.sim), d = y - yawPrev;
            while (d > PI) d -= 2 * PI;
            while (d < -PI) d += 2 * PI;
            double r = d / (10 * B.sim.dt);
            yawPrev = y;
            double beta = std::atan2(dot(vel, V.left(B.sim)), dot(vel, V.forward(B.sim))) * 180 / PI;
            double dev = std::fabs(cross_track(path, idx, pos));
            maxDev = std::max(maxDev, dev);
            maxAy = std::max(maxAy, std::fabs(r * speed / GRAV));
            maxBeta = std::max(maxBeta, std::fabs(beta));
            maxR = std::max(maxR, std::fabs(r));
            S.row({B.sim.t - t0, pos.x - s0.x, pos.y - s0.y, yOf(pos.x - s0.x), B.steerAvg() * 180 / PI, r * speed / GRAV, r, beta});
            if (B.sim.steps % 80 == 0) B.rep.capture(B.sim);
        }
    }
    Metrics M;
    M.set("speed_kmh", kmh);
    M.set("max_path_deviation_m", maxDev);
    M.set("max_lateral_g", maxAy);
    M.set("max_yaw_rate_degs", maxR * 180 / PI);
    M.set("max_sideslip_deg", maxBeta);
    M.set("completed", (B.cog().x - s0.x >= 140 && maxDev < 1.0) ? 1 : 0);
    B.finish(M, S);
    return 0;
}

// ------------------------------------------------------------------ damage then drive
// Hit a kerb (or an offset barrier) and then let the car coast straight with the
// steering held at zero: the lateral drift over 60 m measures how the damage
// changed the car's behaviour (a straight, undamaged car drifts ~0).
static int scenarioDamageDrive(const std::string& kind) {
    double kmh = argd("speed", 40);
    char nm[64];
    std::snprintf(nm, sizeof nm, "%s_%02.0fkmh_drive", kind.c_str(), kmh);
    Bench B(args("name", nm));
    B.settle(1.0);
    Vehicle& V = B.veh;
    V.steerTarget = 0;
    double xf = B.frontX();
    if (kind == "kerb") {
        // a 15 cm kerb face hit by the front-left wheel at 30 degrees
        Collider k;
        k.kind = Shape::Box;
        double ang = argd("angle", 30) * PI / 180;
        k.yaw = ang;
        k.half = V3(0.15, 2.0, argd("height", 0.15) / 2);
        double xw = B.sim.nodes[V.wheels[0].axleIn].p.x;
        k.c = V3(xw + 0.6 + 2.0 * std::sin(ang), 0.70 + 2.0 * std::cos(ang) - 0.3, k.half.z);
        k.friction = 0.8;
        k.name = "kerb";
        B.sim.colliders.push_back(k);
    } else if (kind == "baseline") {
        // nothing to hit
    } else {
        B.sim.colliders.push_back(wallBox(xf + 0.05, 0.82 - 2 * 0.82 * 0.3, 3, "rigid offset barrier"));
    }
    B.launch(kmh / 3.6);
    B.sim.run(argd("hit_time", 1.2));
    // remove obstacles, straighten the car on the ground, roll straight at 40 km/h
    while (B.sim.colliders.size() > 1) B.sim.colliders.pop_back();
    B.veh.ctl.brake = 0.5;
    B.sim.run(1.0);
    B.veh.ctl.brake = 0;
    // rigidly rotate the car so it faces +x again, keep the deformed shape
    double yaw = V.yaw(B.sim);
    V3 c = B.cog();
    for (Node& n : B.sim.nodes) {
        V3 d = n.p - c;
        n.p = V3(c.x + std::cos(-yaw) * d.x - std::sin(-yaw) * d.y, c.y + std::sin(-yaw) * d.x + std::cos(-yaw) * d.y, n.p.z);
        n.v = V3();
    }
    B.sim.run(0.5);
    Metrics M;
    M.set("toe_front_left_deg", V.steerAngle(B.sim, V.wheels[0]) * 180 / PI);
    M.set("toe_front_right_deg", V.steerAngle(B.sim, V.wheels[1]) * 180 / PI);
    M.set("toe_rear_left_deg", V.steerAngle(B.sim, V.wheels[2]) * 180 / PI);
    M.set("toe_rear_right_deg", V.steerAngle(B.sim, V.wheels[3]) * 180 / PI);
    double plSusp = 0;
    int brSusp = 0;
    for (const Beam& b : B.sim.beams)
        if (b.m.zone == Z_SUSP || b.m.zone == Z_HUB || b.m.zone == Z_KNUCKLE || b.m.zone == Z_PIVOT) { plSusp += b.plasticWork; brSusp += b.broken; }
    M.set("suspension_plastic_J", plSusp);
    M.set("suspension_broken", brSusp);
    int flat = 0;
    for (const PressureGroup& g : B.sim.pressure) flat += g.pGauge < 0.5 * g.pGauge0;
    M.set("tyres_below_half_pressure", flat);
    // coast at 40 km/h, steering locked at zero, no driver correction
    double v = argd("drive_speed", 40) / 3.6;
    B.launch(v);
    V3 p0 = B.cog();
    double yaw0 = V.yaw(B.sim);
    Series S;
    S.cols = {"x", "y", "yaw_deg"};
    while (B.cog().x - p0.x < 60 && B.sim.t < 200) {
        B.sim.step();
        if (B.sim.steps % 100 == 0) S.row({B.cog().x - p0.x, B.cog().y - p0.y, (V.yaw(B.sim) - yaw0) * 180 / PI});
    }
    M.set("drift_after_60m_m", B.cog().y - p0.y);
    M.set("heading_change_deg", (V.yaw(B.sim) - yaw0) * 180 / PI);
    M.set("speed_after_60m_kmh", norm(B.cogVel()) * 3.6);
    B.zoneWork(M, "");
    B.finish(M, S);
    return 0;
}

// ------------------------------------------------------------------ static info
static int scenarioSettle() {
    Bench B(args("name", "settle"));
    double z0 = B.cog().z;
    B.settle(2.0);
    B.veh.updateWheelStates(B.sim);
    Metrics M;
    M.set("nodes", (double)B.sim.nodes.size());
    M.set("beams", (double)B.sim.beams.size());
    M.set("mass_kg", B.sim.mass(B.veh.all));
    M.set("cog_x_design_m", B.veh.cogX);
    M.set("cog_height_design_m", B.veh.cogHeight);
    M.set("cog_height_static_m", B.cog().z);
    M.set("sag_m", z0 - B.cog().z);
    double tot = 0;
    for (const Wheel& w : B.veh.wheels) tot += w.load;
    for (int i = 0; i < 4; ++i) {
        const char* nmw[] = {"fl", "fr", "rl", "rr"};
        M.set(std::string("load_") + nmw[i] + "_N", B.veh.wheels[i].load);
    }
    M.set("front_share", (B.veh.wheels[0].load + B.veh.wheels[1].load) / tot);
    M.set("ground_load_over_weight", tot / (B.sim.mass(B.veh.all) * GRAV));
    M.set("tyre_pressure_kpa", B.sim.pressure[0].pGauge / 1000);
    M.set("broken_at_rest", B.sim.brokenCount);
    M.set("plastic_at_rest_J", B.sim.energy.plastic);
    double body = 0;
    for (const Beam& b : B.sim.beams) body += b.m.zone <= Z_REAR;
    M.set("body_beams", body);
    M.set("max_omega_dt", B.sim.maxOmega() * B.sim.dt);  // explicit stability limit: 2
    B.finish(M, Series());
    return 0;
}

int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("usage: nodebeam <settle|wall|offset|pole|rearwall|headon|rearend|side|repeat|bounce|drop|accel|brake|coast|skidpad|stepsteer|lanechange|kerb|offsetdrive|baseline> [key=value] out=DIR\n");
        return 2;
    }
    std::string sc = argv[1];
    for (int i = 2; i < argc; ++i) {
        std::string a = argv[i];
        size_t e = a.find('=');
        if (e != std::string::npos) g_args[a.substr(0, e)] = a.substr(e + 1);
    }
    if (sc == "settle") return scenarioSettle();
    if (sc == "wall" || sc == "offset" || sc == "pole") return scenarioCrash(sc);
    if (sc == "headon" || sc == "rearend" || sc == "side") return scenarioTwoCars(sc);
    if (sc == "rearwall") return scenarioRearWall();
    if (sc == "repeat") return scenarioRepeat();
    if (sc == "bounce") return scenarioBounce();
    if (sc == "drop") return scenarioDrop();
    if (sc == "accel") return scenarioAccel();
    if (sc == "brake") return scenarioBrake();
    if (sc == "coast") return scenarioCoast();
    if (sc == "skidpad") return scenarioSkidpad();
    if (sc == "stepsteer") return scenarioStepSteer();
    if (sc == "lanechange") return scenarioLaneChange();
    if (sc == "kerb") return scenarioDamageDrive("kerb");
    if (sc == "offsetdrive") return scenarioDamageDrive("offset");
    if (sc == "baseline") return scenarioDamageDrive("baseline");
    std::printf("unknown scenario %s\n", sc.c_str());
    return 2;
}
