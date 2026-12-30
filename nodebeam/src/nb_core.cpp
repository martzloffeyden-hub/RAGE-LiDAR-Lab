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
    bm.k = mat.beamSpring;
    bm.defC = mat.beamDeform;
    bm.defT = mat.beamDeform * mat.tensionRatio;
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
    double k = b.k;
    if (m.type != BeamType::Anisotropic || x <= 0) return k * x;
    double ke = m.springExpansion >= 0 ? m.springExpansion : k;
    double z = m.transitionZone * b.L0;
    if (z <= 0) return ke * x;
    if (x < z) return k * x + (ke - k) * x * x / (2 * z);
    return k * z + (ke - k) * z / 2 + ke * (x - z);
}

static double elasticEnergy(const Beam& b, double x) {
    const Material& m = b.m;
    double k = b.k;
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
    double k = b.k;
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
        V3 u = d * (1.0 / L);
        double vrel = dot(B.v - A.v, u);  // extension rate
        const Material& m = b.m;
        bool flowed = false;
        if (m.type == BeamType::Hydro && b.hydroInput >= 0)
            b.L0 = b.Lorig * (1.0 + b.hydroGain * inputs[b.hydroInput]) + b.set;  // a bent actuator stays bent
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
            flowed = true;
            // a fully crushed beam (minRestRatio) stops flowing and answers elastically
            double k0 = b.k, xt = invertForce(b, -b.defC);
            double L0new = std::min(b.L0, std::max(L - xt, m.minRestRatio * b.Lorig));
            if (m.springGrowth > 0)  // the flow force is reached with the stiffness of the new length
                for (int it = 0; it < 2; ++it) {
                    b.k = std::max(k0, std::min(m.springMax, m.beamSpring * std::pow(b.Lorig / L0new, m.springGrowth)));
                    L0new = std::min(b.L0, std::max(L + b.defC / b.k, m.minRestRatio * b.Lorig));
                }
            double flow = b.L0 - L0new;
            if (flow > 0) {
                // plastic work = flow force x plastic shortening, less the elastic energy that a
                // stiffer member no longer stores at the same force
                double w = b.defC * flow - 0.5 * b.defC * b.defC * (1.0 / k0 - 1.0 / b.k);
                b.plasticWork += w;
                energy.plastic += w;
                double ratio = b.L0 / L0new;
                b.set -= flow;
                b.L0 = L0new;
                b.defC = std::min(m.deformLimitStress, b.defC * ratio);
            }
            x = L - b.L0;
            fe = elasticForce(b, x);
        } else if (fe > b.defT) {
            flowed = true;
            double xt = invertForce(b, b.defT);
            double L0new = L - xt;
            double ratio = L0new / b.L0;
            double w = b.defT * (L0new - b.L0);
            b.set += L0new - b.L0;
            b.L0 = L0new;
            b.plasticWork += w;
            energy.plastic += w;
            fe = b.defT;
            b.defT = std::min(m.deformLimitStress * m.tensionRatio, b.defT * ratio);
            x = xt;
        }
        bool brk = std::fabs(fe) > m.beamStrength;
        if (flowed && (b.L0 < b.Lorig * (1.0 - m.deformLimit) || b.L0 > b.Lorig * (1.0 + m.deformLimitExpansion))) brk = true;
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
        if (m.dampGroup >= 0) c *= dampScale[m.dampGroup];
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

// ------------------------------------------------------------ crushable cells
namespace {
// outward faces of the hexahedron, two triangles each (local node numbers)
const int CELL_TRIS[12][3] = {{0, 1, 2}, {0, 2, 3}, {4, 6, 5}, {4, 7, 6}, {0, 4, 5}, {0, 5, 1},
                              {1, 5, 6}, {1, 6, 2}, {2, 6, 7}, {2, 7, 3}, {3, 7, 4}, {3, 4, 0}};

double cellVolume(const std::vector<Node>& nodes, const std::array<int, 8>& n) {
    const V3 o = nodes[n[0]].p;
    V3 q[8];
    for (int i = 0; i < 8; ++i) q[i] = nodes[n[i]].p - o;
    double v = 0;
    for (const auto& t : CELL_TRIS) v += dot(q[t[0]], cross(q[t[1]], q[t[2]]));
    return v / 6.0;
}
}  // namespace

void Sim::addCell(const std::array<int, 8>& n, double solid, double bulk, double damp) {
    CrushCell c;
    c.n = n;
    c.V0 = cellVolume(nodes, n);
    if (c.V0 < 0) {  // wrong winding: swap the two faces
        c.n = {n[4], n[5], n[6], n[7], n[0], n[1], n[2], n[3]};
        c.V0 = -c.V0;
    }
    c.V = c.V0;
    c.solid = solid;
    c.bulk = bulk;
    c.damp = damp;
    cells.push_back(c);
}

void Sim::cellForces() {
    for (CrushCell& c : cells) {
        c.V = cellVolume(nodes, c.n);
        const double Vs = c.solid * c.V0;
        if (c.V >= Vs) continue;
        const V3 o = nodes[c.n[0]].p;
        V3 q[8], g[8];
        for (int i = 0; i < 8; ++i) q[i] = nodes[c.n[i]].p - o;
        for (const auto& t : CELL_TRIS) {  // gradient of the volume with respect to each node
            g[t[0]] += cross(q[t[1]], q[t[2]]) / 6.0;
            g[t[1]] += cross(q[t[2]], q[t[0]]) / 6.0;
            g[t[2]] += cross(q[t[0]], q[t[1]]) / 6.0;
        }
        double dV = 0;
        for (int i = 0; i < 8; ++i) dV += dot(g[i], nodes[c.n[i]].v);
        const double pd = dV < 0 ? -c.damp * dV / c.V0 : 0.0;
        const double p = c.bulk * (Vs - c.V) / c.V0 + pd;
        for (int i = 0; i < 8; ++i) nodes[c.n[i]].f += g[i] * p;
        energy.damping -= pd * dV * dt;
    }
}

// ---------------------------------------------------------------- torsion bars
namespace {
// Dihedral angle about r[1]-r[2] and its gradient (Blondel & Karplus 1996: no singularity
// except when an arm is aligned with the axis).
double dihedral(const V3* r, V3* g) {
    const V3 F = r[0] - r[1], G = r[1] - r[2], H = r[3] - r[2];
    const V3 A = cross(F, G), B = cross(H, G);
    const double a2 = dot(A, A), b2 = dot(B, B), gl = norm(G);
    if (a2 < 1e-12 || b2 < 1e-12 || gl < 1e-6) return NAN;
    if (g) {
        const double fg = dot(F, G) / (a2 * gl), hg = dot(H, G) / (b2 * gl);
        g[0] = A * (-gl / a2);
        g[3] = B * (gl / b2);
        g[1] = A * (gl / a2 + fg) - B * hg;
        g[2] = B * (hg - gl / b2) - A * fg;
    }
    return std::atan2(dot(cross(B, A), G) / gl, dot(A, B));
}
double wrapAngle(double x) {
    while (x > PI) x -= 2 * PI;
    while (x < -PI) x += 2 * PI;
    return x;
}
}  // namespace

void Sim::addBar(int a, int b, int c, int d, double k, double strength) {
    TorsionBar t{a, b, c, d, k, 0, strength, 0, false};
    const V3 r[4] = {nodes[a].p, nodes[b].p, nodes[c].p, nodes[d].p};
    t.phi0 = dihedral(r, nullptr);
    bars.push_back(t);
}

void Sim::barForces() {
    for (TorsionBar& t : bars) {
        if (t.broken) continue;
        const int id[4] = {t.a, t.b, t.c, t.d};
        const V3 r[4] = {nodes[t.a].p, nodes[t.b].p, nodes[t.c].p, nodes[t.d].p};
        V3 g[4];
        const double phi = dihedral(r, g);
        if (std::isnan(phi)) continue;
        t.torque = t.k * wrapAngle(phi - t.phi0);
        if (std::fabs(t.torque) > t.strength) {
            energy.plastic += 0.5 * t.torque * t.torque / t.k;
            t.broken = true;
            continue;
        }
        for (int i = 0; i < 4; ++i) nodes[id[i]].f -= g[i] * t.torque;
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

// Penalty normal force scaled by node mass (k = m w^2, c = 2 zeta m w). Friction is solved
// afterwards at velocity level (frictionImpulses).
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
            if (n.dampGroup >= 0) zeta *= dampScale[n.dampGroup];
            double kc = n.m * n.contactShare * w * w, cc = 2 * zeta * n.m * n.contactShare * w;
            double fn = kc * d - cc * vn;
            if (fn <= 0) continue;
            n.f += nrm * fn;
            V3 fDamp = nrm * (fn - kc * d);  // damping part of the normal force
            Contact ct{i, ci, nrm, fn, fDamp, V3()};
            ct.share = n.contactShare;
            contacts.push_back(ct);
        }
    }
    // tread arcs: extra contact points on the circle between two tyre nodes
    for (const TreadArc& arc : arcs) {
        Node& A = nodes[arc.a];
        Node& B = nodes[arc.b];
        const V3 c = (nodes[arc.c0].p + nodes[arc.c1].p) * 0.5, ax = unit(nodes[arc.c1].p - nodes[arc.c0].p);
        V3 r = (A.p + B.p) * 0.5 - c;
        r = unit(r - ax * dot(r, ax));
        for (int k = 1; k <= arcPoints; ++k) {
            const double s = (double)k / (arcPoints + 1);
            const V3 p = A.p * (1 - s) + B.p * s + r * (4 * arc.sag * s * (1 - s));
            for (int ci = 0; ci < (int)colliders.size(); ++ci) {
                double d;
                V3 nrm;
                if (!penetration(colliders[ci], p, d, nrm)) continue;
                const double m = 0.5 * (A.m + B.m) * A.contactShare;
                const double zeta = (A.contactZeta >= 0 ? A.contactZeta : contactZeta) * (A.dampGroup >= 0 ? dampScale[A.dampGroup] : 1.0);
                const double kc = m * w * w, vn = dot(A.v * (1 - s) + B.v * s, nrm);
                const double fn = kc * d - 2 * zeta * m * w * vn;
                if (fn <= 0) continue;
                A.f += nrm * (fn * (1 - s));
                B.f += nrm * (fn * s);
                Contact ct{arc.a, ci, nrm, fn, nrm * (fn - kc * d), V3()};
                ct.node2 = arc.b;
                ct.w2 = s;
                ct.share = A.contactShare;
                contacts.push_back(ct);
            }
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
}

// ---------------------------------------------------------- contacts between skins
// Broad phase, every 8 steps: triangles whose enlarged bounding box holds the node. The state
// of a node (which triangle it went through) survives from one search to the next.
void Sim::findSkinCandidates() {
    // distance covered in 8 steps by the fastest pair of surfaces, with some room for the crush
    double fastest = 0;
    std::vector<V3> mean;
    for (const Skin& S : skins) {
        V3 v;
        for (int id : S.nodes) v += nodes[id].v;
        mean.push_back(S.nodes.empty() ? v : v / (double)S.nodes.size());
    }
    for (size_t i = 0; i < skins.size(); ++i)
        for (size_t j = i + 1; j < skins.size(); ++j) if (skins[i].group != skins[j].group) fastest = std::max(fastest, norm(mean[i] - mean[j]));
    const double margin = std::max(0.20, 0.05 + 10 * dt * fastest);
    struct Box { V3 lo, hi; };
    auto grow = [](Box& b, const V3& p) {
        b.lo = V3(std::min(b.lo.x, p.x), std::min(b.lo.y, p.y), std::min(b.lo.z, p.z));
        b.hi = V3(std::max(b.hi.x, p.x), std::max(b.hi.y, p.y), std::max(b.hi.z, p.z));
    };
    auto holds = [&](const Box& b, const V3& p) {
        return p.x > b.lo.x - margin && p.x < b.hi.x + margin && p.y > b.lo.y - margin && p.y < b.hi.y + margin && p.z > b.lo.z - margin && p.z < b.hi.z + margin;
    };
    const Box none{V3(1e9, 1e9, 1e9), V3(-1e9, -1e9, -1e9)};
    std::vector<SkinProbe> next;
    skinCand.clear();
    std::vector<Box> tb;
    for (int si = 0; si < (int)skins.size(); ++si) {
        const Skin& S = skins[si];
        Box all = none;
        tb.assign(S.tris.size(), none);
        for (size_t k = 0; k < S.tris.size(); ++k) {
            for (int id : {S.tris[k].a, S.tris[k].b, S.tris[k].c}) grow(tb[k], nodes[id].p);
            grow(all, tb[k].lo);
            grow(all, tb[k].hi);
        }
        for (int sj = 0; sj < (int)skins.size(); ++sj) {
            if (sj == si || skins[sj].group == S.group) continue;
            for (int id : skins[sj].nodes) {
                const V3& p = nodes[id].p;
                if (!holds(all, p)) continue;
                SkinProbe q{id, si, -1, false, (int)skinCand.size(), 0};
                for (size_t k = 0; k < S.tris.size(); ++k) if (holds(tb[k], p)) skinCand.push_back((int)k);
                q.c1 = (int)skinCand.size();
                if (q.c1 == q.c0) continue;
                for (const SkinProbe& o : skinProbes)
                    if (o.node == id && o.skin == si) {
                        q.tri = o.tri; q.inside = o.inside; q.k = o.k; q.skip = o.skip; q.depth = o.depth;
                        break;
                    }
                next.push_back(q);
            }
        }
    }
    skinProbes.swap(next);
}

void Sim::skinForces() {
    skinContacts.clear();
    skinElastic = 0;
    if (skins.size() < 2) return;
    if (steps % 8 == 0) findSkinCandidates();
    struct Hit { double d = 0, w[3] = {0, 0, 0}, out = 0; V3 n; };
    // signed distance to the plane, barycentric coordinates of the projection, and how far the
    // projection lies outside the triangle (0 = inside)
    auto measure = [&](const Tri& t, const V3& p, Hit& h) {
        const V3 a = nodes[t.a].p, e1 = nodes[t.b].p - a, e2 = nodes[t.c].p - a, N = cross(e1, e2);
        const double n2 = dot(N, N);
        if (n2 < 1e-10) return false;
        const V3 r = p - a;
        h.n = N * (1.0 / std::sqrt(n2));
        h.d = dot(r, h.n);
        h.w[1] = dot(cross(r, e2), N) / n2;
        h.w[2] = dot(cross(e1, r), N) / n2;
        h.w[0] = 1 - h.w[1] - h.w[2];
        h.out = std::max(0.0, -std::min(h.w[0], std::min(h.w[1], h.w[2])));
        return true;
    };
    for (SkinProbe& q : skinProbes) {
        const Skin& S = skins[q.skin];
        const Node& P = nodes[q.node];
        Hit h, best;
        int tri = -1;
        const int before = q.inside ? q.tri : -1;
        if (q.inside) {
            // stay on the triangle that was crossed while the node remains behind it
            if (measure(S.tris[q.tri], P.p, h) && h.out < 0.25 && h.d < 0 && h.d > -0.30) { best = h; tri = q.tri; }
            else {
                double score = 0.30;
                for (int c = q.c0; c < q.c1; ++c) {
                    const Tri& t = S.tris[skinCand[c]];
                    if (!measure(t, P.p, h) || h.d >= 0 || h.out > 0.25) continue;
                    const double cost = -h.d + 0.5 * h.out;
                    if (cost < score) { score = cost; best = h; tri = skinCand[c]; }
                }
                if (tri < 0) q.inside = false;
            }
        }
        if (!q.inside) {
            // near an edge the step may cross the planes of two faces: keep the one hit most squarely
            double closing = 0;
            for (int c = q.c0; c < q.c1; ++c) {
                const Tri& t = S.tris[skinCand[c]];
                if (!measure(t, P.p, h) || h.d >= 0 || h.out > 0.02) continue;
                const double vn = dot(P.v - (nodes[t.a].v * h.w[0] + nodes[t.b].v * h.w[1] + nodes[t.c].v * h.w[2]), h.n);
                if (h.d - vn * dt < -1e-9 || -vn <= closing) continue;  // was already behind this triangle: not a crossing
                closing = -vn;
                best = h;
                tri = skinCand[c];
                q.inside = true;
            }
        }
        if (tri < 0) { q.depth = q.skip = 0; continue; }
        q.tri = tri;
        SkinContact k;
        k.node = q.node;
        k.t = S.tris[tri];
        // unclamped weights: the force is then the exact gradient of the penetration energy
        for (int i = 0; i < 3; ++i) k.w[i] = best.w[i];
        Node &A = nodes[k.t.a], &B = nodes[k.t.b], &C = nodes[k.t.c], &N = nodes[q.node];
        const double im = N.im + k.w[0] * k.w[0] * A.im + k.w[1] * k.w[1] * B.im + k.w[2] * k.w[2] * C.im, m = 1.0 / im;
        if (before < 0) q.k = m * skinOmega * skinOmega;
        // the depth that carries force is continuous when the contact moves to another triangle
        if (before >= 0 && before != tri) q.skip = std::max(0.0, -best.d - q.depth);
        q.skip = std::min(q.skip, -best.d);
        q.depth = -best.d - q.skip;
        const double kc = q.k, vn = dot(N.v - (A.v * k.w[0] + B.v * k.w[1] + C.v * k.w[2]), best.n);
        const double fe = kc * q.depth, fn = std::max(0.0, fe - 2 * skinZeta * m * skinOmega * vn);
        skinElastic += 0.5 * kc * q.depth * q.depth;
        k.n = best.n;
        k.fn = fn;
        k.fDamp = best.n * (fn - fe);
        k.friction = S.friction;
        const V3 F = best.n * fn;
        N.f += F;
        A.f -= F * k.w[0];
        B.f -= F * k.w[1];
        C.f -= F * k.w[2];
        skinContacts.push_back(k);
    }
}

// Coulomb friction as velocity impulses, contact after contact, once every other force has been
// integrated: a contact point sticks if the impulse that stops its tangential motion stays
// within mu_static * Fn * dt, otherwise it slides with the Stribeck-blended coefficient.
// Tyre nodes use the documented load sensitivity: the coefficient falls from noLoadCoef by
// loadSensitivitySlope per newton of node load, floored at fullLoadCoef (HYPOTHESIS: linear
// with a floor; BeamNG gives no formula).
void Sim::frictionImpulses() {
    for (Contact& c : contacts) {
        Node& A = nodes[c.node];
        Node* B = c.node2 >= 0 ? &nodes[c.node2] : nullptr;
        const double wa = 1 - c.w2, wb = c.w2;
        double base = 1.0;
        if (A.loadSensitive) base = std::max(A.fullLoadCoef, A.noLoadCoef - A.loadSensitivitySlope * c.fn / c.share);
        const double g = colliders[c.collider].friction;
        const double muS = A.frictionCoef * base * g, muK = A.slidingFrictionCoef * base * g;
        V3 v = B ? A.v * wa + B->v * wb : A.v;
        V3 vt = v - c.n * dot(v, c.n);
        const double im = B ? wa * wa * A.im + wb * wb * B->im : A.im, s = norm(vt);
        if (s < 1e-12) continue;
        double J = s / im;  // impulse that stops the contact point
        if (J > muS * c.fn * dt) {
            const double vs = std::max(1e-6, A.stribeckVelMult);
            const double mu = muK + (muS - muK) * std::exp(-std::pow(s / vs, A.stribeckExponent));
            J = std::min(J, mu * c.fn * dt);
        }
        const V3 I = vt * (-J / s);
        A.v += I * (wa * A.im);
        if (B) B->v += I * (wb * B->im);
        c.fFric = I * (1.0 / dt);
    }
    for (SkinContact& k : skinContacts) {
        Node &N = nodes[k.node], &A = nodes[k.t.a], &B = nodes[k.t.b], &C = nodes[k.t.c];
        const V3 v = N.v - (A.v * k.w[0] + B.v * k.w[1] + C.v * k.w[2]), vt = v - k.n * dot(v, k.n);
        const double s = norm(vt), im = N.im + k.w[0] * k.w[0] * A.im + k.w[1] * k.w[1] * B.im + k.w[2] * k.w[2] * C.im;
        if (s < 1e-12) continue;
        const double J = std::min(s / im, k.friction * k.fn * dt);
        const V3 I = vt * (-J / s);
        N.v += I * N.im;
        A.v -= I * (k.w[0] * A.im);
        B.v -= I * (k.w[1] * B.im);
        C.v -= I * (k.w[2] * C.im);
        k.fFric = I * (1.0 / dt);
    }
}

// Dissipation is booked with the mid-step velocity (v_n + v_n+1) / 2, which makes
// the kinetic-energy identity of the semi-implicit Euler step exact. Booking friction with the
// slip speed seen by the friction solver counted a loss for nodes that never move.
void Sim::bookDissipation() {
    for (const Beam& b : beams) {
        if (b.dampJ == 0) continue;
        const Node &A = nodes[b.a], &B = nodes[b.b];
        energy.damping += 0.5 * b.dampJ * dot(B.v + B.vPrev - A.v - A.vPrev, b.u);
    }
    for (const Contact& c : contacts) {
        const Node& n = nodes[c.node];
        V3 vm = (n.v + n.vPrev) * 0.5;
        if (c.node2 >= 0) vm = vm * (1 - c.w2) + (nodes[c.node2].v + nodes[c.node2].vPrev) * (0.5 * c.w2);
        energy.contactDamping -= dot(c.fDamp, vm) * dt;
        energy.friction -= dot(c.fFric, vm) * dt;
    }
    for (const SkinContact& k : skinContacts) {
        auto mid = [&](int id) { return (nodes[id].v + nodes[id].vPrev) * 0.5; };
        const V3 vm = mid(k.node) - (mid(k.t.a) * k.w[0] + mid(k.t.b) * k.w[1] + mid(k.t.c) * k.w[2]);
        energy.contactDamping -= dot(k.fDamp, vm) * dt;
        energy.friction -= dot(k.fFric, vm) * dt;
    }
}

// Beam damping applied implicitly on the end-of-step velocities, beam after beam: the impulse
// J = c dt vr / (1 + c (1/ma + 1/mb) dt) is the backward-Euler solution for the relative
// velocity along the beam, stable for any coefficient. HYPOTHESIS: BeamNG's damping
// integration is not published; the documented node weights and damping values (e.g. 0.11 kg
// tread nodes) are not stable with explicit damping at 2 kHz, so an implicit scheme is needed.
void Sim::dampBeams() {
    for (Beam& b : beams) {
        b.dampJ = 0;
        if (b.broken || b.cDamp <= 0) continue;
        Node& A = nodes[b.a];
        Node& B = nodes[b.b];
        const double ims = A.im + B.im, cdt = b.cDamp * dt;
        const double vr = dot(B.v - A.v, b.u), J = cdt * vr / (1.0 + cdt * ims);
        A.v += b.u * (J * A.im);
        B.v -= b.u * (J * B.im);
        b.dampJ = J;
    }
}

void Sim::step() {
    for (Node& n : nodes) n.f = gravity * n.m;
    if (externalForces) externalForces(*this);
    beamForces();
    pressureForces();
    cellForces();
    barForces();
    contactForces();
    skinForces();
    for (Node& n : nodes) {
        n.vPrev = n.v;
        if (n.im == 0) { n.v = V3(); continue; }
        n.v += n.f * (n.im * dt);
    }
    frictionImpulses();
    dampBeams();
    for (Node& n : nodes) n.p += n.v * dt;
    if (books) bookDissipation();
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
    for (const TorsionBar& t : bars) {
        if (t.broken) continue;
        const V3 r[4] = {nodes[t.a].p, nodes[t.b].p, nodes[t.c].p, nodes[t.d].p};
        const double phi = dihedral(r, nullptr);
        if (!std::isnan(phi)) { double x = wrapAngle(phi - t.phi0); e += 0.5 * t.k * x * x; }
    }
    for (const CrushCell& c : cells) {
        double d = c.solid * c.V0 - cellVolume(nodes, c.n);
        if (d > 0) e += 0.5 * c.bulk * d * d / c.V0;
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
    double e = skinElastic;
    for (const Node& n : nodes) e -= n.m * dot(gravity, n.p);
    for (const Node& n : nodes) {
        if (!n.collision || n.im == 0) continue;
        for (const Collider& c : colliders) {
            double d;
            V3 nrm;
            if (penetration(c, n.p, d, nrm)) e += 0.5 * n.m * n.contactShare * contactOmega * contactOmega * d * d;
        }
    }
    for (const TreadArc& arc : arcs) {
        const Node &A = nodes[arc.a], &B = nodes[arc.b];
        const V3 c = (nodes[arc.c0].p + nodes[arc.c1].p) * 0.5, ax = unit(nodes[arc.c1].p - nodes[arc.c0].p);
        V3 r = (A.p + B.p) * 0.5 - c;
        r = unit(r - ax * dot(r, ax));
        for (int k = 1; k <= arcPoints; ++k) {
            const double s = (double)k / (arcPoints + 1), m = 0.5 * (A.m + B.m) * A.contactShare;
            const V3 p = A.p * (1 - s) + B.p * s + r * (4 * arc.sag * s * (1 - s));
            for (const Collider& col : colliders) {
                double d;
                V3 nrm;
                if (penetration(col, p, d, nrm)) e += 0.5 * m * contactOmega * contactOmega * d * d;
            }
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

double Sim::maxOmega(int iterations) const {
    const int n = (int)nodes.size();
    std::vector<V3> x(n), y(n);
    unsigned h = 12345;  // deterministic pseudo-random start vector
    auto rnd = [&] { h = h * 1103515245u + 12345u; return ((h >> 8) & 0xffff) / 65535.0 - 0.5; };
    for (V3& v : x) { double a = rnd(), b = rnd(), c = rnd(); v = V3(a, b, c); }
    double lambda = 0;
    for (int it = 0; it < iterations; ++it) {
        std::fill(y.begin(), y.end(), V3());
        for (const Beam& b : beams) {
            if (b.broken) continue;
            V3 u = unit(nodes[b.b].p - nodes[b.a].p);
            double k = b.k;
            if (b.m.type == BeamType::Anisotropic) k = std::max(k, b.m.springExpansion);
            V3 f = u * (k * dot(x[b.b] - x[b.a], u));
            y[b.a] -= f;
            y[b.b] += f;
        }
        double xy = 0, xx = 0, yy = 0;
        for (int i = 0; i < n; ++i) {
            xy += dot(x[i], y[i]);
            xx += nodes[i].m * dot(x[i], x[i]);
            y[i] = y[i] * nodes[i].im;
            yy += dot(y[i], y[i]);
        }
        lambda = xy / xx;  // Rayleigh quotient
        double s = 1.0 / std::sqrt(yy);
        for (int i = 0; i < n; ++i) x[i] = y[i] * s;
    }
    return std::sqrt(std::max(0.0, lambda));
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
