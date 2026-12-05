// SoftBody V 2 - cage noeuds-poutres facon BeamNG (aucune reference a GTA).
// Le vehicule est une cage de 3 x 7 x 3 noeuds massiques (masse de handling repartie, moteur a l'avant) reliee par des poutres
// XPBD (aretes, diagonales de faces et de volume) zonees : ecrasement avant, cellule habitacle rigide, toit renforce, ecrasement
// arriere. Les poutres plastifient avec ecrouissage (calibre sur la loi de Campbell : rien sous ~8 km/h, ~55 cm a 56 km/h contre
// un mur rigide). Un choc devient un crash virtuel : la cage avance a la vitesse equivalente contre un mur dont l'empreinte vient
// des sondes (mur, poteau, choc decale), l'impulsion du mur etant bornee par le dv reellement mesure dans GTA.
using System;
using System.Collections.Generic;

namespace SoftBodyV
{
    public sealed class CageSettings
    {
        public bool Enabled = true;
        public double SubstepHz = 240;
        public int Iterations = 2;
        public double BeamK = 5.0e6;           // N/m (BeamNG : 4,3e6) ; plasticite a effort borne
        public double DampingRatio = 0.15;
        public double FrontYield = 7000;       // N par poutre, zone d'ecrasement avant (calibre sur Campbell, tests)
        public double Hardening = 2.5;         // ecrouissage : seuil x (1 + H x eps + H2 x eps^2)
        public double Hardening2 = 0.0;
        public double CabinFactor = 15.0;      // cellule habitacle
        public double RoofFactor = 1.6;        // toit (par rapport a l'avant)
        public double SideFactor = 1.2;        // flancs de l'habitacle (portes, bas de caisse)
        public double RearFactor = 1.6;
        public double CellStiffness = 4.0;    // raideur des poutres hors zones d'ecrasement (habitacle, toit, flancs) x BeamK
        public double Strength = 1.0;          // multiplicateur global des seuils
        public double Restitution = 0.1;       // rebond suppose dans le dv mesure de GTA
        public double CrashTimeMax = 0.35;     // s, duree maximale du crash virtuel
        public double MinRestRatio = 0.3;      // une poutre d'ecrasement peut se replier jusqu'a 30 % de sa longueur
        public double VolumeFloor = 0.25;      // volume signe minimal des tetraedres (port d'essai_chassis.py)
        public double WallStiffness = 0.2;     // obstacle deformable : 20 % de la penetration corrigee par passe
    }

    public sealed class Cage
    {
        public const int NX = 3, NY = 7, NZ = 3;
        public Lattice L;
        public V3[] Rest;
        public V3[] Normal;            // normale sortante des noeuds de surface (zero a l'interieur)
        public double Mass;
        public V3 Min, Max;
        public int[] Cabin;            // noeuds de reference pour le repere rigide (plancher et ceinture de l'habitacle)
        public bool Crashing, Awake;
        public double CrashTime, JLimit, Mcar;
        public int QuietFrames;
        private M3 fitR = M3.Identity;
        private V3 fitC, fitC0;
        private readonly CageSettings cs;

        public static int Id(int i, int j, int k) { return (j * NZ + k) * NX + i; }

        // Hauteur du dessus de caisse le long du vehicule (fraction de la hauteur, de l'arriere -1 a l'avant +1) : profil berline.
        public static double TopFrac(double yf)
        {
            double[] xs = { -1, -0.75, -0.45, 0.1, 0.35, 0.55, 1 };
            double[] ys = { 0.55, 0.62, 0.95, 0.97, 0.8, 0.62, 0.55 };
            if (yf <= xs[0]) return ys[0];
            for (int i = 1; i < xs.Length; i++)
                if (yf <= xs[i]) return ys[i - 1] + (ys[i] - ys[i - 1]) * (yf - xs[i - 1]) / (xs[i] - xs[i - 1]);
            return ys[ys.Length - 1];
        }

        public static double Zone(double yf) { return yf > 0.42 ? 1 : (yf < -0.6 ? -1 : 0); }

        private Cage(CageSettings s) { cs = s; }

        public static Cage Build(CageSettings s, V3 bmin, V3 bmax, double mass)
        {
            var c = new Cage(s) { Min = bmin, Max = bmax, Mass = mass, Mcar = mass };
            double H = bmax.Z - bmin.Z;
            int n = NX * NY * NZ;
            var pts = new V3[n]; var w = new double[n];
            c.Normal = new V3[n];
            double wsum = 0;
            for (int j = 0; j < NY; j++)
            {
                double y = bmin.Y + 0.05 + (bmax.Y - bmin.Y - 0.1) * j / (NY - 1);
                double yf = -1 + 2.0 * j / (NY - 1);
                double z0 = bmin.Z + 0.22 * H, z2 = bmin.Z + TopFrac(yf) * H, z1 = Math.Min(bmin.Z + 0.5 * H, z2 - 0.1);
                double[] zs = { z0, z1, z2 };
                for (int k = 0; k < NZ; k++)
                    for (int i = 0; i < NX; i++)
                    {
                        double x = i == 0 ? bmin.X + 0.08 : (i == 2 ? bmax.X - 0.08 : (bmin.X + bmax.X) * 0.5);
                        int id = Id(i, j, k);
                        pts[id] = new V3(x, y, zs[k]);
                        double wt = k == 0 ? 1.4 : (k == 1 ? 1.0 : 0.6);
                        if (i == 1 && k < 2 && yf > 0.4) wt += 2.5;              // bloc moteur
                        w[id] = wt; wsum += wt;
                        V3 nn = V3.Zero;
                        if (i == 0) nn = nn + new V3(-1, 0, 0); if (i == NX - 1) nn = nn + new V3(1, 0, 0);
                        if (j == 0) nn = nn + new V3(0, -1, 0); if (j == NY - 1) nn = nn + new V3(0, 1, 0);
                        if (k == 0) nn = nn + new V3(0, 0, -1); if (k == NZ - 1) nn = nn + new V3(0, 0, 1);
                        c.Normal[id] = nn.Normalized();
                    }
            }
            var m = new double[n];
            for (int i = 0; i < n; i++) m[i] = mass * w[i] / wsum;
            // Poutres : toutes les paires de sommets de chaque cellule (aretes, diagonales de faces, diagonales de volume).
            var edges = new List<int[]>(); var seen = new HashSet<long>();
            var tets = new List<int[]>();
            for (int j = 0; j < NY - 1; j++)
                for (int k = 0; k < NZ - 1; k++)
                    for (int i = 0; i < NX - 1; i++)
                    {
                        int[] cell = new int[8];
                        for (int q = 0; q < 8; q++) cell[q] = Id(i + (q & 1), j + ((q >> 1) & 1), k + ((q >> 2) & 1));
                        // Aretes (sommets differant d'un bit) + une diagonale par face (paires a 2 bits d'ecart, alternees) :
                        // le volume est tenu par les tetraedres, ce qui economise ~35 % de poutres.
                        for (int a = 0; a < 8; a++)
                            for (int b = a + 1; b < 8; b++)
                            {
                                int diff = a ^ b, bits = (diff & 1) + ((diff >> 1) & 1) + ((diff >> 2) & 1);
                                if (bits == 3) continue;
                                if (bits == 2 && ((a & ~diff) != 0) == (((i + j + k) & 1) == 0)) continue;
                                int u = Math.Min(cell[a], cell[b]), v = Math.Max(cell[a], cell[b]);
                                if (seen.Add((long)u * 1000 + v)) edges.Add(new[] { u, v });
                            }
                        // 6 tetraedres par cellule (decoupage de Kuhn, comme chassis_fixture) : 0 -> 7 par permutations des axes.
                        int[][] perms = { new[] { 1, 2, 4 }, new[] { 1, 4, 2 }, new[] { 2, 1, 4 }, new[] { 2, 4, 1 }, new[] { 4, 1, 2 }, new[] { 4, 2, 1 } };
                        foreach (var pr in perms) tets.Add(new[] { cell[0], cell[pr[0]], cell[pr[0] + pr[1]], cell[7] });
                    }
            var k_ = new double[edges.Count]; var d_ = new double[edges.Count]; var y_ = new double[edges.Count]; var b_ = new double[edges.Count];
            var h_ = new double[edges.Count];
            double ly = bmax.Y - bmin.Y;
            for (int e = 0; e < edges.Count; e++)
            {
                V3 a = pts[edges[e][0]], b = pts[edges[e][1]];
                double yf = ((a.Y + b.Y) * 0.5 - bmin.Y) / ly * 2 - 1;
                double zone = Zone(yf);
                double f = zone > 0 ? 1.0 : (zone < 0 ? s.RearFactor : s.CabinFactor);
                bool roof = a.Z > bmin.Z + 0.8 * H && b.Z > bmin.Z + 0.8 * H;
                bool sameSide = Math.Abs(a.X - b.X) < 0.01 && Math.Abs(a.X - (bmin.X + bmax.X) * 0.5) > 0.1;
                bool lateral = Math.Abs(a.X - b.X) > 0.5 * (a - b).Length;
                bool midLayer = Math.Abs(a.Z - b.Z) < 0.01 && a.Z > bmin.Z + 0.3 * H && a.Z < bmin.Z + 0.7 * H;
                if (zone == 0 && roof && !lateral) f = s.RoofFactor;
                else if (zone == 0 && sameSide) f = s.SideFactor;                      // plan de porte : intrusion
                else if (zone == 0 && lateral && midLayer) f = s.SideFactor * 1.5;    // hauteur de porte (barre de porte)
                // traverses de plancher et de toit : resistance d'habitacle (le cote oppose reste en place)
                double mm = Math.Min(m[edges[e][0]], m[edges[e][1]]);
                k_[e] = zone == 0 ? s.BeamK * s.CellStiffness : s.BeamK;
                d_[e] = s.DampingRatio * 2 * Math.Sqrt(k_[e] * mm);
                y_[e] = s.FrontYield * f * s.Strength;
                b_[e] = double.PositiveInfinity;
                h_[e] = s.Hardening;
            }
            c.L = new Lattice(pts, m, edges, k_, d_, y_, b_);
            c.L.Hardening = h_;
            c.L.Hardening2 = s.Hardening2;
            c.L.ForceLimited = true;
            c.L.WallStiffness = s.WallStiffness;
            c.L.WallFriction = 0.9;
            c.L.MinRestRatio = s.MinRestRatio;
            c.L.MaxRestRatio = 1.6;
            int nt = tets.Count;
            c.L.TA = new int[nt]; c.L.TB = new int[nt]; c.L.TC = new int[nt]; c.L.TD = new int[nt]; c.L.TSign = new double[nt]; c.L.TMin = new double[nt];
            for (int t = 0; t < nt; t++)
            {
                var tt = tets[t];
                c.L.TA[t] = tt[0]; c.L.TB[t] = tt[1]; c.L.TC[t] = tt[2]; c.L.TD[t] = tt[3];
                V3 e1 = pts[tt[1]] - pts[tt[0]], e2 = pts[tt[2]] - pts[tt[0]], e3 = pts[tt[3]] - pts[tt[0]];
                double v = V3.Dot(e1, V3.Cross(e2, e3));
                c.L.TSign[t] = Math.Sign(v);
                double ty = (pts[tt[0]].Y + pts[tt[1]].Y + pts[tt[2]].Y + pts[tt[3]].Y) * 0.25;
                double tz = Zone((ty - bmin.Y) / ly * 2 - 1);
                c.L.TMin[t] = (tz == 0 ? Math.Max(s.VolumeFloor, 0.6) : s.VolumeFloor) * Math.Abs(v);
            }
            c.Rest = (V3[])pts.Clone();
            var cab = new List<int>();
            for (int j = 0; j < NY; j++)
            {
                double yf = -1 + 2.0 * j / (NY - 1);
                if (Zone(yf) == 0) for (int k = 0; k < 2; k++) for (int i = 0; i < NX; i++) cab.Add(Id(i, j, k));
            }
            c.Cabin = cab.ToArray();
            c.fitC0 = Centroid(pts, c.Cabin);
            c.fitC = c.fitC0;
            c.L.WallMask = new bool[n];
            return c;
        }

        private static V3 Centroid(V3[] x, int[] ids) { V3 s = V3.Zero; foreach (int i in ids) s = s + x[i]; return s / ids.Length; }

        // Demarre un crash virtuel : la cage avance vers l'obstacle (direction n, repere vehicule) a vEq ; le mur est tangent au
        // noeud le plus avance dans l'empreinte. footprint(u, z) dit si un point du plan de contact est couvert par l'obstacle.
        public void StartCrash(V3 n, double vEq, Func<V3, bool> footprint, double jLimit)
        {
            n = n.Normalized();
            if (n.LengthSq < 0.5 || vEq <= 0) return;
            double d = double.NegativeInfinity;
            int hits = 0;
            for (int i = 0; i < L.Nodes; i++)
            {
                bool on = Normal[i].LengthSq > 0.5 && V3.Dot(Normal[i], n) > 0.3 && footprint(L.X[i]);
                L.WallMask[i] = on;
                if (on) { hits++; d = Math.Max(d, V3.Dot(L.X[i], n)); }
            }
            if (hits == 0)
            {
                // Empreinte vide (sondes sans impact) : la face entiere tournee vers l'obstacle.
                for (int i = 0; i < L.Nodes; i++)
                {
                    L.WallMask[i] = Normal[i].LengthSq > 0.5 && V3.Dot(Normal[i], n) > 0.3;
                    if (L.WallMask[i]) d = Math.Max(d, V3.Dot(L.X[i], n));
                }
            }
            V3 vcm = V3.Zero;
            for (int i = 0; i < L.Nodes; i++) vcm = vcm + L.V[i] * L.Mass[i];
            vcm = vcm / Mass;
            for (int i = 0; i < L.Nodes; i++) L.V[i] = L.V[i] - vcm + n * vEq;
            L.WallN = n; L.WallD = d; L.WallOn = true; L.WallImpulse = 0;
            LaunchV = vEq;
            JLimit = jLimit;
            Crashing = true; Awake = true; CrashTime = 0; QuietFrames = 0; PostTime = 0;
        }

        // Avance de dt (s). Le mur ne pousse que tant que son impulsion reste sous JLimit (dv reel de GTA x masse) ; il est
        // retire quand la cage ne s'en approche plus ou apres CrashTimeMax. Rend vrai si la cage dort.
        public bool Advance(double dt, Settings ss)
        {
            if (!Awake) return true;
            dt = Math.Max(1.0 / 480, Math.Min(0.1, dt));
            // Au plus 6 sous-pas par image : lors d'un a-coup du jeu, le crash virtuel ralentit au lieu de couter plus.
            int n = Math.Max(1, Math.Min(6, (int)Math.Ceiling(dt * (Crashing ? cs.SubstepHz : 240) - 1e-9)));
            dt = Math.Min(dt, n / (Crashing ? cs.SubstepHz : 240.0));
            double h = dt / n;
            for (int s = 0; s < n; s++)
            {
                if (Crashing)
                {
                    bool want = L.WallImpulse < JLimit;
                    if (want && !L.WallOn)
                    {
                        // Le mur avait cede (impulsion atteinte) : il reprend tangent a la cage, sans la repousser d'un coup.
                        double d = double.NegativeInfinity;
                        for (int i = 0; i < L.Nodes; i++) if (L.WallMask[i]) d = Math.Max(d, V3.Dot(L.X[i], L.WallN));
                        L.WallD = d;
                    }
                    L.WallOn = want;
                }
                L.Step(h, Crashing ? cs.Iterations : 2);
            }
            if (Crashing)
            {
                CrashTime += dt;
                double vn = 0;
                for (int i = 0; i < L.Nodes; i++) vn += V3.Dot(L.V[i], L.WallN) * L.Mass[i];
                vn /= Mass;
                if (vn <= 0.05 || CrashTime >= cs.CrashTimeMax) EndCrash();
            }
            Fit();
            if (!Crashing)
            {
                for (int i = 0; i < L.Nodes; i++) L.V[i] = L.V[i] * 0.85;   // amortissement de fin de crash : la caisse s'immobilise
                PostTime += dt;
                // Sommeil sur la vitesse de deformation (repere de l'habitacle) : une rotation d'ensemble ne compte pas.
                if (lastDisp == null) lastDisp = new V3[L.Nodes];
                double rate = 0;
                for (int i = 0; i < L.Nodes; i++) { V3 d = Disp(i); rate = Math.Max(rate, (d - lastDisp[i]).Length / dt); lastDisp[i] = d; }
                QuietFrames = rate < ss.SleepSpeed * 3 ? QuietFrames + 1 : 0;
                if (QuietFrames >= ss.SleepFrames || PostTime > 2.5) { Awake = false; for (int i = 0; i < L.Nodes; i++) L.V[i] = V3.Zero; }
            }
            return !Awake;
        }

        private V3[] lastDisp;

        // Le dv reel du chassis continue de croitre pendant le choc : la cage recoit la meme vitesse de fermeture en plus.
        public double LaunchV, PostTime;
        public void Boost(double vEq)
        {
            if (!Crashing || vEq <= LaunchV + 0.2) return;
            V3 add = L.WallN * (vEq - LaunchV);
            for (int i = 0; i < L.Nodes; i++) L.V[i] = L.V[i] + add;
            LaunchV = vEq;
        }

        public void EndCrash()
        {
            Crashing = false;
            L.WallOn = false;
            // Retire le mouvement d'ensemble (translation et rotation autour du centre de masse), garde la vibration.
            V3 vcm = V3.Zero, xcm = V3.Zero;
            for (int i = 0; i < L.Nodes; i++) { vcm = vcm + L.V[i] * L.Mass[i]; xcm = xcm + L.X[i] * L.Mass[i]; }
            vcm = vcm / Mass; xcm = xcm / Mass;
            V3 am = V3.Zero;
            double ixx = 0, iyy = 0, izz = 0, ixy = 0, ixz = 0, iyz = 0;
            for (int i = 0; i < L.Nodes; i++)
            {
                V3 r = L.X[i] - xcm, v = L.V[i] - vcm;
                double m = L.Mass[i];
                am = am + V3.Cross(r, v) * m;
                ixx += m * (r.Y * r.Y + r.Z * r.Z); iyy += m * (r.X * r.X + r.Z * r.Z); izz += m * (r.X * r.X + r.Y * r.Y);
                ixy -= m * r.X * r.Y; ixz -= m * r.X * r.Z; iyz -= m * r.Y * r.Z;
            }
            M3 inv, it = new M3 { A00 = ixx, A01 = ixy, A02 = ixz, A10 = ixy, A11 = iyy, A12 = iyz, A20 = ixz, A21 = iyz, A22 = izz };
            V3 w = Inverse(it, out inv) ? inv * am : V3.Zero;
            for (int i = 0; i < L.Nodes; i++) L.V[i] = L.V[i] - vcm - V3.Cross(w, L.X[i] - xcm);
        }

        // Repere rigide de l'habitacle (Kabsch par decomposition polaire) : la deformation se lit dans ce repere.
        // Ponderation : un noeud dont les poutres ont plastifie compte peu (le cote ecrase ne doit pas biaiser le repere).
        private double[] fitW;
        public void Fit()
        {
            if (fitW == null) fitW = new double[L.Nodes];
            for (int i = 0; i < L.Nodes; i++) fitW[i] = 0;
            for (int e = 0; e < L.Edges; e++)
            {
                double eps = Math.Abs(L.Rest[e] - L.InitialRest[e]) / L.InitialRest[e];
                if (eps > fitW[L.EI[e]]) fitW[L.EI[e]] = eps;
                if (eps > fitW[L.EJ[e]]) fitW[L.EJ[e]] = eps;
            }
            double ws = 0; V3 c = V3.Zero, c0 = V3.Zero;
            foreach (int i in Cabin) { double w = 1.0 / (1.0 + 200.0 * fitW[i]); ws += w; c = c + L.X[i] * w; c0 = c0 + Rest[i] * w; }
            c = c / ws; c0 = c0 / ws;
            fitC0 = c0;
            double a00 = 0, a01 = 0, a02 = 0, a10 = 0, a11 = 0, a12 = 0, a20 = 0, a21 = 0, a22 = 0;
            foreach (int i in Cabin)
            {
                double w = 1.0 / (1.0 + 200.0 * fitW[i]);
                V3 p = (L.X[i] - c) * w, q = Rest[i] - fitC0;
                a00 += p.X * q.X; a01 += p.X * q.Y; a02 += p.X * q.Z;
                a10 += p.Y * q.X; a11 += p.Y * q.Y; a12 += p.Y * q.Z;
                a20 += p.Z * q.X; a21 += p.Z * q.Y; a22 += p.Z * q.Z;
            }
            var r = new M3 { A00 = a00, A01 = a01, A02 = a02, A10 = a10, A11 = a11, A12 = a12, A20 = a20, A21 = a21, A22 = a22 };
            for (int it = 0; it < 12; it++)
            {
                M3 inv;
                if (!Inverse(r, out inv)) { r = M3.Identity; break; }
                M3 t = inv.Transposed();
                r = new M3
                {
                    A00 = 0.5 * (r.A00 + t.A00), A01 = 0.5 * (r.A01 + t.A01), A02 = 0.5 * (r.A02 + t.A02),
                    A10 = 0.5 * (r.A10 + t.A10), A11 = 0.5 * (r.A11 + t.A11), A12 = 0.5 * (r.A12 + t.A12),
                    A20 = 0.5 * (r.A20 + t.A20), A21 = 0.5 * (r.A21 + t.A21), A22 = 0.5 * (r.A22 + t.A22)
                };
            }
            fitR = r; fitC = c;
        }

        private static bool Inverse(M3 m, out M3 inv)
        {
            double det = m.A00 * (m.A11 * m.A22 - m.A12 * m.A21) - m.A01 * (m.A10 * m.A22 - m.A12 * m.A20) + m.A02 * (m.A10 * m.A21 - m.A11 * m.A20);
            inv = M3.Identity;
            if (Math.Abs(det) < 1e-12) return false;
            double id = 1.0 / det;
            inv = new M3
            {
                A00 = (m.A11 * m.A22 - m.A12 * m.A21) * id, A01 = (m.A02 * m.A21 - m.A01 * m.A22) * id, A02 = (m.A01 * m.A12 - m.A02 * m.A11) * id,
                A10 = (m.A12 * m.A20 - m.A10 * m.A22) * id, A11 = (m.A00 * m.A22 - m.A02 * m.A20) * id, A12 = (m.A02 * m.A10 - m.A00 * m.A12) * id,
                A20 = (m.A10 * m.A21 - m.A11 * m.A20) * id, A21 = (m.A01 * m.A20 - m.A00 * m.A21) * id, A22 = (m.A00 * m.A11 - m.A01 * m.A10) * id
            };
            return true;
        }

        // Deplacement d'un noeud dans le repere de l'habitacle (deformation pure, mouvement d'ensemble retire).
        public V3 Disp(int i) { return fitR.Transposed() * (L.X[i] - fitC) + fitC0 - Rest[i]; }

        // Enfoncement d'un noeud de surface : composante du deplacement vers l'interieur (>= 0).
        public double Inward(int i) { return Normal[i].LengthSq > 0.5 ? Math.Max(0, -V3.Dot(Disp(i), Normal[i])) : 0; }

        // Deplacement interpole en un point de repos p (ponderation inverse au carre de la distance des 6 noeuds les plus proches).
        public int[] NearestFor(V3 p, out double[] weights)
        {
            var idx = new List<int>();
            for (int i = 0; i < Rest.Length; i++) idx.Add(i);
            idx.Sort((a, b) => (Rest[a] - p).LengthSq.CompareTo((Rest[b] - p).LengthSq));
            int[] near = idx.GetRange(0, 6).ToArray();
            weights = new double[6];
            double s = 0;
            for (int q = 0; q < 6; q++) { weights[q] = 1.0 / ((Rest[near[q]] - p).LengthSq + 0.01); s += weights[q]; }
            for (int q = 0; q < 6; q++) weights[q] /= s;
            return near;
        }

        public V3 Interp(int[] near, double[] w)
        {
            V3 d = V3.Zero;
            for (int q = 0; q < near.Length; q++) d = d + Disp(near[q]) * w[q];
            return d;
        }

        // Mesures de zone pour les casses (repere vehicule, m).
        public double FrontCrush() { return FaceMean(1, NY - 1, 1); }
        public double RearCrush() { return FaceMean(1, 0, -1); }
        private double FaceMean(int axis, int j, int sign)
        {
            double s = 0; int c = 0;
            for (int k = 0; k < NZ; k++) for (int i = 0; i < NX; i++) { s += Math.Max(0, -sign * Disp(Id(i, j, k)).Y); c++; }
            return s / c;
        }

        // Intrusion de porte : enfoncement du noeud a mi-hauteur par rapport au bas de caisse et au pavillon du meme cote
        // (mesure des essais de choc lateral), insensible a la distorsion d'ensemble de la cage.
        public double SideIntrusion(int side, int j)
        {
            int i = side < 0 ? 0 : NX - 1;
            double sg = side < 0 ? 1 : -1;
            double mid = sg * Disp(Id(i, j, 1)).X, sill = sg * Disp(Id(i, j, 0)).X, rail = sg * Disp(Id(i, j, NZ - 1)).X;
            return Math.Max(0, mid - 0.5 * (sill + rail));
        }

        public double RoofCrush()
        {
            double s = 0; int c = 0;
            for (int j = 0; j < NY; j++) if (Zone(-1 + 2.0 * j / (NY - 1)) == 0) for (int i = 0; i < NX; i++) { s += Math.Max(0, -Disp(Id(i, j, NZ - 1)).Z); c++; }
            return c > 0 ? s / c : 0;
        }

        public double MinVolumeRatio()
        {
            double m = double.PositiveInfinity;
            for (int t = 0; t < L.TA.Length; t++) m = Math.Min(m, L.VolumeRatio(t));
            return m;
        }

        public void Reset()
        {
            for (int i = 0; i < L.Nodes; i++) { L.X[i] = Rest[i]; L.V[i] = V3.Zero; }
            for (int e = 0; e < L.Edges; e++) { L.Rest[e] = L.InitialRest[e]; L.Active[e] = true; }
            Crashing = false; Awake = false; L.WallOn = false; fitR = M3.Identity; fitC = fitC0;
        }
    }

    public enum BreakKind { SmashWindow, DoorLoose, DoorOff }

    public struct BreakAction
    {
        public BreakKind Kind;
        public int Index;
        public override string ToString() { return Kind + ":" + Index; }
    }

    // Casses facon BeamNG deduites de la cage : vitres (index GTA 0 AVG, 1 AVD, 2 ARG, 3 ARD, 6 pare-brise, 7 lunette), portes
    // (0 AVG, 1 AVD, 2 ARG, 3 ARD, 4 capot, 5 coffre) dont la serrure lache ou qui se detachent. Chaque casse n'a lieu qu'une fois.
    public static class Breakage
    {
        public static List<BreakAction> Evaluate(Cage c, HashSet<int> done)
        {
            var a = new List<BreakAction>();
            double front = c.FrontCrush(), rear = c.RearCrush(), roof = c.RoofCrush();
            double lf = c.SideIntrusion(-1, 4), rf = c.SideIntrusion(1, 4);
            double lr = Math.Max(c.SideIntrusion(-1, 2), c.SideIntrusion(-1, 3)), rr = Math.Max(c.SideIntrusion(1, 2), c.SideIntrusion(1, 3));
            double pillar = Math.Max(-c.Disp(Cage.Id(0, 4, 2)).Y, -c.Disp(Cage.Id(2, 4, 2)).Y);
            Win(a, done, 6, front > 0.30 || roof > 0.08 || pillar > 0.07);
            Win(a, done, 7, rear > 0.30 || roof > 0.10);
            Win(a, done, 0, lf > 0.07 || roof > 0.12);
            Win(a, done, 1, rf > 0.07 || roof > 0.12);
            Win(a, done, 2, lr > 0.07 || roof > 0.12);
            Win(a, done, 3, rr > 0.07 || roof > 0.12);
            double[] door = { lf, rf, lr, rr, front, rear };
            double[] loose = { 0.16, 0.16, 0.16, 0.16, 0.22, 0.22 }, off = { 0.30, 0.30, 0.30, 0.30, 0.55, 0.55 };
            for (int d = 0; d < 6; d++)
            {
                if (door[d] > off[d] && done.Add(20 + d)) { done.Add(10 + d); a.Add(new BreakAction { Kind = BreakKind.DoorOff, Index = d }); }
                else if (door[d] > loose[d] && done.Add(10 + d)) a.Add(new BreakAction { Kind = BreakKind.DoorLoose, Index = d });
            }
            return a;
        }

        private static void Win(List<BreakAction> a, HashSet<int> done, int idx, bool cond)
        {
            if (cond && done.Add(idx)) a.Add(new BreakAction { Kind = BreakKind.SmashWindow, Index = idx });
        }
    }

    // Table mesuree au banc E8 (Blista, face avant) : profondeur lue par GET_VEHICLE_DEFORMATION_AT_POS en fonction du produit
    // P = degat x rayon de SET_VEHICLE_DAMAGE (le produit seul compte ; plafond 0,273 m ; appels repetes additifs).
    public static class DentTable
    {
        public static readonly double[] P = { 600, 750, 1000, 1250, 1500, 2000, 2500, 3000, 4000, 5000, 6000, 8000, 10000, 12000, 20000, 50000 };
        public static readonly double[] D = { 0, 0.0024, 0.0048, 0.0072, 0.0116, 0.0185, 0.0275, 0.0344, 0.0527, 0.068, 0.0839, 0.1107, 0.132, 0.1526, 0.2205, 0.2731 };
        public const double MaxDepth = 0.2731;

        public static double Depth(double p)
        {
            if (p <= P[0]) return 0;
            for (int i = 1; i < P.Length; i++) if (p <= P[i]) return D[i - 1] + (D[i] - D[i - 1]) * (p - P[i - 1]) / (P[i] - P[i - 1]);
            return MaxDepth;
        }

        public static double PFor(double depth)
        {
            if (depth <= 0) return 0;
            for (int i = 1; i < D.Length; i++) if (depth <= D[i]) return P[i - 1] + (P[i] - P[i - 1]) * (depth - D[i - 1]) / (D[i] - D[i - 1]);
            return P[P.Length - 1];
        }
    }

    // Bosse a creuser en boucle fermee : on lit la deformation de GTA, on complete par increments, on apprend le gain local.
    public sealed class DentPoint
    {
        public V3 At, Probe, Inward;   // point d'appel, point de lecture (repere vehicule), direction vers l'interieur
        public double Target, Measured, Gain = 1, LastPredicted, LastBefore, SumPredicted, SumObserved;
        public int Calls, Node = -1;
        public bool Done;

        // Prochain produit P a appliquer (0 = rien) d'apres la profondeur mesuree ; stepMax borne l'increment.
        public double Next(double measured, double stepMax, int maxCalls)
        {
            Measured = measured;
            if (LastPredicted > 0)
            {
                double obs = measured - LastBefore;
                SumPredicted += LastPredicted; SumObserved += Math.Max(0, obs);
                Gain = Math.Max(0.3, Math.Min(3.0, 0.5 * Gain + 0.5 * obs / LastPredicted));
                LastPredicted = 0;
            }
            double remaining = Math.Min(Target, DentTable.MaxDepth) - measured;
            // Point qui ne repond pas (hors de la tole, deformation partie ailleurs) : on arrete au lieu de forcer.
            bool deaf = Calls >= 2 && SumObserved < 0.25 * SumPredicted;
            if (remaining < 0.008 || Calls >= maxCalls || deaf) { Done = true; return 0; }
            double want = Math.Min(remaining, stepMax) / Gain;
            double p = DentTable.PFor(Math.Min(want, DentTable.MaxDepth));
            if (p <= DentTable.P[0]) { Done = true; return 0; }
            LastPredicted = DentTable.Depth(p) * Gain;
            LastBefore = measured;
            Calls++;
            return p;
        }
    }
}
