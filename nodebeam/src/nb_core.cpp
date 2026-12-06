// NodeBeam core: beams, pressure, contacts, friction, integration.
// Semantics follow the public JBeam documentation; where BeamNG publishes a
// parameter without its formula, the chosen formula is marked HYPOTHESIS.
#include "nb.h"

#include <algorithm>

namespace nb {

int Sim::addNode(V3 p, double m, int part) {
    Node n;
    n.p = p;
    n.p0 = p;
    n.m = m;
    n.im = m > 0 ? 1.0 / m : 0.0;
    n.part = part;
    nodes.push_back(n);
    return (int)nodes.size() - 1;
}

int Sim::addBeam(int a, int b, const Material& mat) {
    Beam bm;
    bm.a = a;
    bm.b = b;
    bm.m = mat;
    double L = norm(nodes[b].p - nodes[a].p);
    bm.Lorig = L * mat.precompression;
    bm.L0 = bm.Lorig;
    bm.defC = mat.beamDeform;
    bm.defT = mat.beamDeform;
    if (mat.type == BeamType::Bounded) {
        bm.Lmin = bm.L0 - mat.shortRange;
        bm.Lmax = bm.L0 + mat.longRange;
    }
    beams.push_back(bm);
    return (int)beams.size() - 1;
}

// ---------------------------------------------------------------- elastic law
// Anisotropic beams: stiffness k in compression, ke in expansion, blended linearly
// over a transition zone z = transitionZone * L0 (HYPOTHESIS: JBeam names a
// "wheelSideTransitionZone" without publishing its formula).
static double elasticForce(const Beam& b, double x) {
    const Material& m = b.m;
    double k = m.beamSpring;
    if (m.type != BeamType::Anisotropic || x <= 0) return k * x;
    double ke = m.springExpansion >= 0 ? m.springExpansion : k;
    double z = m.transitionZone * b.L0;
    if (z <= 0) return ke * x;
    if (x < z) return k * x + (ke - k) * x * x / (2 * z);
    return k * z + (ke - k) * z / 2 + ke * (x - z);
}

static double elasticEnergy(const Beam& b, double x) {
    const Material& m = b.m;
    double k = m.beamSpring;
    if (m.type != BeamType::Anisotropic || x <= 0) return 0.5 * k * x * x;
    double ke = m.springExpansion >= 0 ? m.springExpansion : k;
    double z = m.transitionZone * b.L0;
    if (z <= 0) return 0.5 * ke * x * x;
    if (x < z) return 0.5 * k * x * x + (ke - k) * x * x * x / (6 * z);
    double ez = 0.5 * k * z * z + (ke - k) * z * z / 6;
    double fz = k * z + (ke - k) * z / 2;
    return ez + fz * (x - z) + 0.5 * ke * (x - z) * (x - z);
}

// Extension x at which the elastic force equals F (monotonic law).
static double invertForce(const Beam& b, double F) {
    const Material& m = b.m;
    double k = m.beamSpring;
    if (F <= 0 || m.type != BeamType::Anisotropic) return F / k;
    double ke = m.springExpansion >= 0 ? m.springExpansion : k;
    double z = m.transitionZone * b.L0;
    if (z <= 0) return F / ke;
    double fz = k * z + (ke - k) * z / 2;
    if (F >= fz) return z + (F - fz) / ke;
    double a = (ke - k) / (2 * z);
    if (std::fabs(a) < 1e-12) return F / k;
    return (-k + std::sqrt(k * k + 4 * a * F)) / (2 * a);
}

void Sim::beamForces() {
    for (Beam& b : beams) {
        if (b.broken) continue;
        Node& A = nodes[b.a];
        Node& B = nodes[b.b];
        V3 d = B.p - A.p;
        double L = norm(d);
        if (L < 1e-9) continue;
        V3 u = d / L;
        double vrel = dot(B.v - A.v, u);  // extension rate
        const Material& m = b.m;
        if (m.type == BeamType::Hydro && b.hydroInput >= 0)
            b.L0 = b.Lorig * (1.0 + b.hydroGain * inputs[b.hydroInput]);
        double x = L - b.L0;
        if (m.type == BeamType::Support && x >= 0) {
            b.force = 0;
            continue;
        }
        double fe = elasticForce(b, x);
        // Plastic flow: the rest length moves so that the elastic force equals the
        // current deform threshold; the threshold then grows with the rest-length
        // ratio, capped by deformLimitStress (JBeam: "limits the beamDeform gain").
        // HYPOTHESIS: the growth law (ratio of rest lengths) is not published.
        if (fe < -b.defC) {
            double xt = invertForce(b, -b.defC);
            // a fully crushed beam (minRestRatio) stops flowing and answers elastically
            double L0new = std::min(b.L0, std::max(L - xt, m.minRestRatio * b.Lorig));
            double flow = b.L0 - L0new;
            if (flow > 0) {
                double w = b.defC * flow;  // plastic work = flow force x plastic shortening
                b.plasticWork += w;
                energy.plastic += w;
                double ratio = b.L0 / L0new;
                b.L0 = L0new;
                b.defC = std::min(m.deformLimitStress, b.defC * ratio);
            }
            x = L - b.L0;
            fe = elasticForce(b, x);
        } else if (fe > b.defT) {
            double xt = invertForce(b, b.defT);
            double L0new = L - xt;
            double ratio = L0new / b.L0;
            double w = b.defT * (L0new - b.L0);
            b.L0 = L0new;
            b.plasticWork += w;
            energy.plastic += w;
            fe = b.defT;
            b.defT = std::min(m.deformLimitStress, b.defT * ratio);
            x = xt;
        }
        bool brk = std::fabs(fe) > m.beamStrength;
        if (b.L0 < b.Lorig * (1.0 - m.deformLimit)) brk = true;
        if (b.L0 > b.Lorig * (1.0 + m.deformLimitExpansion)) brk = true;
        if (brk) {
            // the elastic energy still stored in the beam is released as dissipation
            energy.plastic += elasticEnergy(b, x);
            b.broken = true;
            b.force = 0;
            b.tBroken = t;
            ++brokenCount;
            continue;
        }
        // damping coefficient for this step; applied implicitly in dampBeams()
        double c = m.beamDamp;
        if (m.type == BeamType::Anisotropic && vrel > 0 && m.dampExpansion >= 0) c = m.dampExpansion;
        if (m.type == BeamType::Bounded && vrel > 0 && m.dampRebound >= 0) c = m.dampRebound;
        double flim = 0;
        if (m.type == BeamType::Bounded) {
            if (L > b.Lmax) { flim = m.limitSpring * (L - b.Lmax); if (vrel > 0) c += m.limitDamp; }
            else if (L < b.Lmin) { flim = m.limitSpring * (L - b.Lmin); if (vrel < 0) c += m.limitDamp; }
        }
        double F = fe + flim;
        b.force = F + c * vrel;
        b.u = u;
        b.cDamp = c;
        A.f += u * F;
        B.f -= u * F;
    }
}

// --------------------------------------------------------------- pressure
// Closed triangle surfaces with an isothermal ideal gas: p_abs * V = const.
// HYPOTHESIS: BeamNG documents pressure in psi/Pa for pressure wheels but not
// the gas law; isothermal is the simplest consistent choice.
void Sim::pressureForces() {
    for (PressureGroup& g : pressure) {
        if (g.tris.empty()) continue;
        V3 o = nodes[g.tris[0].a].p;
        double V = 0;
        for (const Tri& t : g.tris) {
            V3 a = nodes[t.a].p - o, b = nodes[t.b].p - o, c = nodes[t.c].p - o;
            V += dot(a, cross(b, c)) / 6.0;
        }
        g.V = V;
        if (V <= 1e-9) { g.pGauge = 0; continue; }
        double pAbs = (g.pGauge0 + g.pAtm) * g.V0 / V;
        g.pGauge = pAbs - g.pAtm;
        for (const Tri& t : g.tris) {
            V3 a = nodes[t.a].p, b = nodes[t.b].p, c = nodes[t.c].p;
            V3 F = cross(b - a, c - a) * (0.5 * g.pGauge / 3.0);
            nodes[t.a].f += F;
            nodes[t.b].f += F;
            nodes[t.c].f += F;
        }
    }
}

// --------------------------------------------------------------- contacts
bool penetration(const Collider& c, const V3& p, double& depth, V3& n) {
    switch (c.kind) {
    case Shape::Ground:
        depth = c.c.z - p.z;
        n = V3(0, 0, 1);
        return depth > 0;
    case Shape::Box: {
        double cy = std::cos(c.yaw), sy = std::sin(c.yaw);
        V3 d = p - c.c;
        double lx = cy * d.x + sy * d.y, ly = -sy * d.x + cy * d.y, lz = d.z;
        double px = c.half.x - std::fabs(lx), py = c.half.y - std::fabs(ly), pz = c.half.z - std::fabs(lz);
        if (px <= 0 || py <= 0 || pz <= 0) return false;
        V3 ln;
        if (px <= py && px <= pz) { depth = px; ln = V3(lx > 0 ? 1 : -1, 0, 0); }
        else if (py <= pz) { depth = py; ln = V3(0, ly > 0 ? 1 : -1, 0); }
        else { depth = pz; ln = V3(0, 0, lz > 0 ? 1 : -1); }
        n = V3(cy * ln.x - sy * ln.y, sy * ln.x + cy * ln.y, ln.z);
        return true;
    }
    case Shape::Cylinder: {
        V3 d = p - c.c;
        if (d.z < 0 || d.z > c.height) return false;
        double r = std::sqrt(d.x * d.x + d.y * d.y);
        if (r >= c.radius) return false;
        double side = c.radius - r, top = c.height - d.z;
        if (top < side) { depth = top; n = V3(0, 0, 1); }
        else { depth = side; n = r > 1e-9 ? V3(d.x / r, d.y / r, 0) : V3(-1, 0, 0); }
        return true;
    }
    }
    return false;
}

// Penalty normal force scaled by node mass (k = m w^2, c = 2 zeta m w), then
// Coulomb friction solved after all other forces: the node sticks if the force
// that cancels its tangential velocity this step stays within mu_static * Fn,
// otherwise it slides with the Stribeck-blended coefficient.
// Tyre nodes use the documented load sensitivity: the coefficient falls from
// noLoadCoef by loadSensitivitySlope per newton of node load, floored at
// fullLoadCoef (HYPOTHESIS: linear with a floor; BeamNG gives no formula).
void Sim::contactForces() {
    contacts.clear();
    const double w = contactOmega;
    for (int i = 0; i < (int)nodes.size(); ++i) {
        Node& n = nodes[i];
        if (!n.collision || n.im == 0) continue;
        for (int ci = 0; ci < (int)colliders.size(); ++ci) {
            double d;
            V3 nrm;
            if (!penetration(colliders[ci], n.p, d, nrm)) continue;
            double vn = dot(n.v, nrm);
            double zeta = n.contactZeta >= 0 ? n.contactZeta : contactZeta;
            double kc = n.m * w * w, cc = 2 * zeta * n.m * w;
            double fn = kc * d - cc * vn;
            if (fn <= 0) continue;
            n.f += nrm * fn;
            V3 fDamp = nrm * (fn - kc * d);  // damping part of the normal force
            contacts.push_back({i, ci, nrm, fn, fDamp, V3()});
        }
    }
    edgeContacts = 0;
    // Beam segments against vertical cylinders (poles): a pole thinner than the node
    // spacing would otherwise pass between nodes. The penalty force is shared by the two
    // end nodes with the barycentric weight of the closest point.
    for (int ci = 0; ci < (int)colliders.size(); ++ci) {
        const Collider& col = colliders[ci];
        if (col.kind != Shape::Cylinder) continue;
        for (Beam& b : beams) {
            if (b.broken || !b.m.edgeCollision) continue;
            Node& A = nodes[b.a];
            Node& B = nodes[b.b];
            double ax = A.p.x - col.c.x, ay = A.p.y - col.c.y, dx = B.p.x - A.p.x, dy = B.p.y - A.p.y;
            double l2 = dx * dx + dy * dy;
            if (l2 < 1e-12) continue;
            double s = -(ax * dx + ay * dy) / l2;
            if (s <= 0.02 || s >= 0.98) continue;  // ends are handled as node contacts
            double px = ax + s * dx, py = ay + s * dy, d = std::sqrt(px * px + py * py);
            double z = A.p.z + s * (B.p.z - A.p.z) - col.c.z;
            if (d >= col.radius || z < 0 || z > col.height || d < 1e-9) continue;
            V3 nrm(px / d, py / d, 0);
            V3 v = A.v * (1 - s) + B.v * s;
            double m = 0.5 * (A.m + B.m);
            double fn = m * w * w * (col.radius - d) - 2 * contactZeta * m * w * dot(v, nrm);
            if (fn <= 0) continue;
            A.f += nrm * (fn * (1 - s));
            B.f += nrm * (fn * s);
            ++edgeContacts;
        }
    }
    for (Contact& c : contacts) {
        Node& n = nodes[c.node];
        double base = 1.0;
        if (n.loadSensitive) base = std::max(n.fullLoadCoef, n.noLoadCoef - n.loadSensitivitySlope * c.fn);
        double g = colliders[c.collider].friction;
        double muS = n.frictionCoef * base * g, muK = n.slidingFrictionCoef * base * g;
        V3 vt = n.v - c.n * dot(n.v, c.n);
        V3 ft = n.f - c.n * dot(n.f, c.n);
        V3 req = -(vt * (n.m / dt)) - ft;
        double reqN = norm(req);
        V3 F;
        if (reqN <= muS * c.fn) {
            F = req;
        } else {
            double s = norm(vt);
            double vs = std::max(1e-6, n.stribeckVelMult);
            double mu = muK + (muS - muK) * std::exp(-std::pow(s / vs, n.stribeckExponent));
            F = req * (mu * c.fn / reqN);
        }
        n.f += F;
        c.fFric = F;
    }
}

// Dissipation is booked with the mid-step velocity (v_n + v_n+1) / 2, which makes
// the kinetic-energy identity of the semi-implicit Euler step exact.
void Sim::bookDissipation() {
    for (const Contact& c : contacts) {
        const Node& n = nodes[c.node];
        V3 vm = (n.v + n.vPrev) * 0.5;
        energy.contactDamping -= dot(c.fDamp, vm) * dt;
        energy.friction -= dot(c.fFric, vm) * dt;
    }
}

// Beam damping applied implicitly on the end-of-step velocities: the relative
// velocity along each beam decays by exp(-c (1/ma + 1/mb) dt), which is stable for
// any coefficient. HYPOTHESIS: BeamNG's damping integration is not published; the
// documented node weights and damping values (e.g. 0.11 kg tread nodes) are not
// stable with explicit damping at 2 kHz, so an implicit scheme is required here.
void Sim::dampBeams() {
    for (Beam& b : beams) {
        if (b.broken || b.cDamp <= 0) continue;
        Node& A = nodes[b.a];
        Node& B = nodes[b.b];
        double ims = A.im + B.im;
        if (ims <= 0) continue;
        double vr = dot(B.v - A.v, b.u);
        double dv = vr * (1.0 - std::exp(-b.cDamp * ims * dt));
        A.v += b.u * (dv * A.im / ims);
        B.v -= b.u * (dv * B.im / ims);
        double mu = 1.0 / ims;
        double w = 0.5 * mu * (vr * vr - (vr - dv) * (vr - dv));
        b.dampWork += w;
        energy.damping += w;
    }
}

void Sim::step() {
    for (Node& n : nodes) n.f = gravity * n.m;
    if (externalForces) externalForces(*this);
    beamForces();
    pressureForces();
    contactForces();
    for (Node& n : nodes) {
        n.vPrev = n.v;
        if (n.im == 0) { n.v = V3(); continue; }
        n.v += n.f * (n.im * dt);
    }
    dampBeams();
    for (Node& n : nodes) n.p += n.v * dt;
    bookDissipation();
    t += dt;
    ++steps;
}

// ------------------------------------------------------------- diagnostics
double Sim::kinetic() const {
    double e = 0;
    for (const Node& n : nodes) e += 0.5 * n.m * dot(n.v, n.v);
    return e;
}

double Sim::elastic() const {
    double e = 0;
    for (const Beam& b : beams) {
        if (b.broken) continue;
        double L = norm(nodes[b.b].p - nodes[b.a].p);
        double x = L - b.L0;
        if (b.m.type == BeamType::Support && x >= 0) continue;
        e += elasticEnergy(b, x);
        if (b.m.type == BeamType::Bounded) {
            if (L > b.Lmax) e += 0.5 * b.m.limitSpring * (L - b.Lmax) * (L - b.Lmax);
            if (L < b.Lmin) e += 0.5 * b.m.limitSpring * (L - b.Lmin) * (L - b.Lmin);
        }
    }
    return e;
}

double Sim::gasEnergy() const {
    double e = 0;
    for (const PressureGroup& g : pressure) {
        if (g.V <= 0 || g.V0 <= 0) continue;
        double p0 = g.pGauge0 + g.pAtm;
        e += -p0 * g.V0 * std::log(g.V / g.V0) + g.pAtm * (g.V - g.V0);
    }
    return e;
}

double Sim::potential() const {
    double e = 0;
    for (const Node& n : nodes) e -= n.m * dot(gravity, n.p);
    for (const Node& n : nodes) {
        if (!n.collision || n.im == 0) continue;
        for (const Collider& c : colliders) {
            double d;
            V3 nrm;
            if (penetration(c, n.p, d, nrm)) e += 0.5 * n.m * contactOmega * contactOmega * d * d;
        }
    }
    return e + elastic() + gasEnergy();
}

V3 Sim::centerOfMass(const std::vector<int>& ids) const {
    V3 s;
    double m = 0;
    for (int i : ids) { s += nodes[i].p * nodes[i].m; m += nodes[i].m; }
    return m > 0 ? s / m : s;
}

V3 Sim::velocityOfMass(const std::vector<int>& ids) const {
    V3 s;
    double m = 0;
    for (int i : ids) { s += nodes[i].v * nodes[i].m; m += nodes[i].m; }
    return m > 0 ? s / m : s;
}

double Sim::mass(const std::vector<int>& ids) const {
    double m = 0;
    for (int i : ids) m += nodes[i].m;
    return m;
}

void Sim::applyCouple(double torque, const V3& axis, const std::vector<int>& ids) {
    if (ids.size() < 2 || torque == 0) return;
    int P = ids[0], Q = ids[1];
    double best = -1;
    for (size_t i = 0; i < ids.size(); ++i)
        for (size_t j = i + 1; j < ids.size(); ++j) {
            V3 r = nodes[ids[j]].p - nodes[ids[i]].p;
            r -= axis * dot(r, axis);
            double l = dot(r, r);
            if (l > best) { best = l; P = ids[i]; Q = ids[j]; }
        }
    V3 r = nodes[Q].p - nodes[P].p;
    r -= axis * dot(r, axis);
    double l2 = dot(r, r);
    if (l2 < 1e-12) return;
    V3 F = cross(axis, r) * (torque / l2);
    nodes[Q].f += F;
    nodes[P].f -= F;
}

}  // namespace nb
