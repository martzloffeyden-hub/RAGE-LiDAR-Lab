// SoftBody V - noyau pur (aucune reference a GTA) : solveur masses-ressorts XPBD porte depuis
// RAGE-LiDAR-Lab/recherche-2026-11-29/softbody/essai_chassis.py (classe Lattice), carrosserie par panneaux,
// estimation du point de contact, poses d'os, couplage d'impulsion et lecture de l'INI.
// Unites SI : metres, kilogrammes, secondes. Repere vehicule : X droite, Y avant, Z haut.
using System;
using System.Collections.Generic;
using System.Globalization;

namespace SoftBodyV
{
    public struct V3
    {
        public double X, Y, Z;
        public V3(double x, double y, double z) { X = x; Y = y; Z = z; }
        public static readonly V3 Zero = new V3(0, 0, 0);
        public static V3 operator +(V3 a, V3 b) { return new V3(a.X + b.X, a.Y + b.Y, a.Z + b.Z); }
        public static V3 operator -(V3 a, V3 b) { return new V3(a.X - b.X, a.Y - b.Y, a.Z - b.Z); }
        public static V3 operator -(V3 a) { return new V3(-a.X, -a.Y, -a.Z); }
        public static V3 operator *(V3 a, double s) { return new V3(a.X * s, a.Y * s, a.Z * s); }
        public static V3 operator *(double s, V3 a) { return new V3(a.X * s, a.Y * s, a.Z * s); }
        public static V3 operator /(V3 a, double s) { return new V3(a.X / s, a.Y / s, a.Z / s); }
        public static double Dot(V3 a, V3 b) { return a.X * b.X + a.Y * b.Y + a.Z * b.Z; }
        public static V3 Cross(V3 a, V3 b) { return new V3(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X); }
        public double LengthSq { get { return X * X + Y * Y + Z * Z; } }
        public double Length { get { return Math.Sqrt(LengthSq); } }
        public V3 Normalized() { double l = Length; return l > 1e-12 ? this / l : Zero; }
        public double this[int i] { get { return i == 0 ? X : (i == 1 ? Y : Z); } }
        public static V3 Axis(int i, double v) { return i == 0 ? new V3(v, 0, 0) : (i == 1 ? new V3(0, v, 0) : new V3(0, 0, v)); }
        public override string ToString() { return string.Format(CultureInfo.InvariantCulture, "({0:0.000};{1:0.000};{2:0.000})", X, Y, Z); }
    }

    // Matrice 3x3, convention colonne (v' = M v). Les colonnes sont les axes locaux exprimes dans le repere parent.
    public struct M3
    {
        public double A00, A01, A02, A10, A11, A12, A20, A21, A22;
        public static readonly M3 Identity = new M3 { A00 = 1, A11 = 1, A22 = 1 };
        public static V3 operator *(M3 m, V3 v)
        {
            return new V3(m.A00 * v.X + m.A01 * v.Y + m.A02 * v.Z, m.A10 * v.X + m.A11 * v.Y + m.A12 * v.Z, m.A20 * v.X + m.A21 * v.Y + m.A22 * v.Z);
        }
        public static M3 operator *(M3 a, M3 b)
        {
            return new M3
            {
                A00 = a.A00 * b.A00 + a.A01 * b.A10 + a.A02 * b.A20, A01 = a.A00 * b.A01 + a.A01 * b.A11 + a.A02 * b.A21, A02 = a.A00 * b.A02 + a.A01 * b.A12 + a.A02 * b.A22,
                A10 = a.A10 * b.A00 + a.A11 * b.A10 + a.A12 * b.A20, A11 = a.A10 * b.A01 + a.A11 * b.A11 + a.A12 * b.A21, A12 = a.A10 * b.A02 + a.A11 * b.A12 + a.A12 * b.A22,
                A20 = a.A20 * b.A00 + a.A21 * b.A10 + a.A22 * b.A20, A21 = a.A20 * b.A01 + a.A21 * b.A11 + a.A22 * b.A21, A22 = a.A20 * b.A02 + a.A21 * b.A12 + a.A22 * b.A22
            };
        }
        public V3 Col(int i) { return i == 0 ? new V3(A00, A10, A20) : (i == 1 ? new V3(A01, A11, A21) : new V3(A02, A12, A22)); }
        public static M3 FromCols(V3 x, V3 y, V3 z) { return new M3 { A00 = x.X, A10 = x.Y, A20 = x.Z, A01 = y.X, A11 = y.Y, A21 = y.Z, A02 = z.X, A12 = z.Y, A22 = z.Z }; }
        public M3 Transposed() { return new M3 { A00 = A00, A01 = A10, A02 = A20, A10 = A01, A11 = A11, A12 = A21, A20 = A02, A21 = A12, A22 = A22 }; }

        // Rotation d'angle a (radians) autour de l'axe unitaire u (Rodrigues).
        public static M3 AxisAngle(V3 u, double a)
        {
            u = u.Normalized();
            if (u.LengthSq < 0.5 || Math.Abs(a) < 1e-12) return Identity;
            double c = Math.Cos(a), s = Math.Sin(a), t = 1 - c;
            return new M3
            {
                A00 = t * u.X * u.X + c, A01 = t * u.X * u.Y - s * u.Z, A02 = t * u.X * u.Z + s * u.Y,
                A10 = t * u.X * u.Y + s * u.Z, A11 = t * u.Y * u.Y + c, A12 = t * u.Y * u.Z - s * u.X,
                A20 = t * u.X * u.Z - s * u.Y, A21 = t * u.Y * u.Z + s * u.X, A22 = t * u.Z * u.Z + c
            };
        }

        // Plus petite rotation qui amene la direction a sur la direction b ; angle rendu en sortie.
        public static M3 Between(V3 a, V3 b, out V3 axis, out double angle)
        {
            a = a.Normalized(); b = b.Normalized();
            V3 c = V3.Cross(a, b);
            angle = Math.Atan2(c.Length, V3.Dot(a, b));
            axis = c.Normalized();
            if (axis.LengthSq < 0.5) { angle = 0; return Identity; }
            return AxisAngle(axis, angle);
        }

        // Angle de rotation (radians) d'une matrice de rotation.
        public double Angle() { return Math.Acos(Math.Max(-1.0, Math.Min(1.0, (A00 + A11 + A22 - 1) * 0.5))); }
    }

    // Port direct de Lattice (essai_chassis.py) : contraintes de distance XPBD (compliance 1/k, multiplicateurs remis a zero
    // a chaque sous-pas), plasticite parfaite a seuil avec repos borne a [0,7 ; 1,3] du repos initial, rupture, amortissement
    // axial exponentiel. Les noeuds de masse nulle sont des ancrages fixes dans le repere du vehicule.
    public sealed class Lattice
    {
        public V3[] X, V, Initial;
        public double[] Mass, InvMass;
        public int[] EI, EJ;
        public double[] K, Damping, Yield, Breaking, Rest, InitialRest;
        public bool[] Active;
        public double ReleasedElasticEnergy;
        public double MinRestRatio = 0.7, MaxRestRatio = 1.3;
        public V3[] Force;             // force exterieure par noeud (N), optionnelle : sert aux etalons du banc
        public double[] Hardening;     // ecrouissage : seuil = Yield x (1 + H x eps + H2 x eps^2), eps = deformation plastique relative
        public double Hardening2;      // terme quadratique : le metal replie talonne (moteur, tablier)
        // Plasticite a effort borne (rigide-plastique) : l'effort de chaque poutre est plafonne a son seuil pendant la resolution ;
        // au-dela la poutre s'ecoule et son repos suit. Travail plastique = seuil x allongement, sans rebond elastique parasite.
        public bool ForceLimited;
        // Contrainte de volume signe par tetraedre (port de minimum_volume d'essai_chassis.py) : evite les mailles retournees.
        public int[] TA, TB, TC, TD;
        public double[] TSign, TMin;
        // Mur plan (port du parametre wall, generalise) : n.x <= WallD pour les noeuds de WallMask ; impulsion cumulee.
        public bool WallOn;
        public V3 WallN;
        public double WallD, WallImpulse;
        public double WallFriction = 0;      // 0..1 : part du glissement tangentiel annulee pour un noeud en contact (adherence)
        public double WallStiffness = 1.0;   // part de la penetration corrigee par passe (< 1 : obstacle deformable, impulsion etalee)
        public bool[] WallMask;
        private double[] lambda;
        private V3[] prev;

        public Lattice(IList<V3> points, IList<double> mass, IList<int[]> edges, IList<double> k, IList<double> damping, IList<double> yield, IList<double> breaking)
        {
            int n = points.Count, m = edges.Count;
            X = new V3[n]; V = new V3[n]; Initial = new V3[n]; prev = new V3[n]; Mass = new double[n]; InvMass = new double[n];
            for (int i = 0; i < n; i++) { X[i] = points[i]; Initial[i] = points[i]; Mass[i] = mass[i]; InvMass[i] = mass[i] > 0 ? 1.0 / mass[i] : 0.0; }
            EI = new int[m]; EJ = new int[m]; K = new double[m]; Damping = new double[m]; Yield = new double[m]; Breaking = new double[m];
            Rest = new double[m]; InitialRest = new double[m]; Active = new bool[m]; lambda = new double[m];
            for (int e = 0; e < m; e++)
            {
                EI[e] = edges[e][0]; EJ[e] = edges[e][1]; K[e] = k[e]; Damping[e] = damping[e]; Yield[e] = yield[e]; Breaking[e] = breaking[e];
                Rest[e] = (X[EJ[e]] - X[EI[e]]).Length; InitialRest[e] = Rest[e]; Active[e] = true;
                if (!(Rest[e] > 0) || !(K[e] > 0)) throw new ArgumentException("liaison degeneree " + e);
            }
        }

        public int Nodes { get { return X.Length; } }
        public int Edges { get { return EI.Length; } }
        public double Length(int e) { return (X[EJ[e]] - X[EI[e]]).Length; }

        public double Kinetic()
        {
            double s = 0;
            for (int i = 0; i < X.Length; i++) s += 0.5 * Mass[i] * V[i].LengthSq;
            return s;
        }

        public double Elastic()
        {
            double s = 0;
            for (int e = 0; e < EI.Length; e++) if (Active[e]) { double d = Length(e) - Rest[e]; s += 0.5 * K[e] * d * d; }
            return s;
        }

        public V3 Momentum()
        {
            V3 p = V3.Zero;
            for (int i = 0; i < X.Length; i++) p = p + V[i] * Mass[i];
            return p;
        }

        // Un pas de duree h, comme Lattice.step (sans mur ni projection de volume, inutiles ici : GTA garde la collision).
        public void Step(double h, int iterations)
        {
            int n = X.Length, m = EI.Length;
            if (Force != null) for (int i = 0; i < n; i++) V[i] = V[i] + Force[i] * (h * InvMass[i]);
            for (int i = 0; i < n; i++) { prev[i] = X[i]; if (InvMass[i] > 0) X[i] = X[i] + V[i] * h; }
            for (int e = 0; e < m; e++) lambda[e] = 0;
            for (int it = 0; it < iterations; it++)
            {
                for (int e = 0; e < m; e++)
                {
                    if (!Active[e]) continue;
                    int i = EI[e], j = EJ[e];
                    double wi = InvMass[i], wj = InvMass[j];
                    if (wi + wj <= 0) continue;
                    V3 d = X[j] - X[i];
                    double dist = d.Length;
                    if (dist < 1e-12) continue;
                    double alpha = 1.0 / (K[e] * h * h);
                    double corr = (-dist + Rest[e] - alpha * lambda[e]) / (wi + wj + alpha);
                    if (ForceLimited)
                    {
                        double lim = YieldNow(e) * h * h;
                        double nl = Math.Max(-lim, Math.Min(lim, lambda[e] + corr));
                        corr = nl - lambda[e];
                    }
                    lambda[e] += corr;
                    V3 shift = d * (corr / dist);
                    X[i] = X[i] - shift * wi;
                    X[j] = X[j] + shift * wj;
                }
                if (TA != null) ProjectVolumes();
                if (WallOn) for (int i = 0; i < n; i++)
                {
                    if (WallMask != null && !WallMask[i] || InvMass[i] <= 0) continue;
                    double pen = (V3.Dot(X[i], WallN) - WallD) * WallStiffness;
                    if (pen <= 0) continue;
                    X[i] = X[i] - WallN * pen;
                    if (WallFriction > 0)
                    {
                        V3 d = X[i] - prev[i];
                        X[i] = X[i] - (d - WallN * V3.Dot(d, WallN)) * WallFriction;
                    }
                    WallImpulse += Mass[i] * pen / h;
                }
            }
            for (int i = 0; i < n; i++) V[i] = InvMass[i] > 0 ? (X[i] - prev[i]) / h : V3.Zero;
            if (WallOn && WallStiffness >= 1) for (int i = 0; i < n; i++)
            {
                if (WallMask != null && !WallMask[i] || InvMass[i] <= 0) continue;
                if (V3.Dot(X[i], WallN) < WallD - 1e-6) continue;
                double vn = V3.Dot(V[i], WallN);
                if (vn <= 0) continue;
                V[i] = V[i] - WallN * vn;
                WallImpulse += Mass[i] * vn;
            }
            if (ForceLimited)
            {
                for (int e = 0; e < m; e++)
                {
                    if (!Active[e]) continue;
                    double lim = YieldNow(e) * h * h;
                    if (Math.Abs(lambda[e]) < 0.999 * lim) continue;
                    // Ecoulement : le repos prend la longueur courante plus la part elastique (effort / raideur).
                    double rest = Length(e) + lambda[e] / (h * h) / K[e];
                    Rest[e] = Math.Max(MinRestRatio * InitialRest[e], Math.Min(MaxRestRatio * InitialRest[e], rest));
                }
            }
            else for (int e = 0; e < m; e++)
            {
                if (!Active[e]) continue;
                double len = Length(e), residual = len - Rest[e], trial = residual * K[e];
                if (Math.Abs(trial) > Breaking[e])
                {
                    Active[e] = false;
                    ReleasedElasticEnergy += 0.5 * K[e] * residual * residual;
                    continue;
                }
                double yieldE = Yield[e];
                if (Hardening != null && Hardening[e] > 0)
                {
                    double eps = Math.Abs(Rest[e] - InitialRest[e]) / InitialRest[e];
                    yieldE *= 1 + Hardening[e] * eps + Hardening2 * eps * eps;
                }
                if (Math.Abs(trial) > yieldE)
                {
                    double relaxed = len - Math.Sign(trial) * yieldE / K[e];
                    Rest[e] = Math.Max(MinRestRatio * InitialRest[e], Math.Min(MaxRestRatio * InitialRest[e], relaxed));
                    double kept = len - Rest[e];
                    ReleasedElasticEnergy += 0.5 * K[e] * (residual * residual - kept * kept);
                }
            }
            for (int e = 0; e < m; e++)
            {
                if (!Active[e] || Damping[e] <= 0) continue;
                int i = EI[e], j = EJ[e];
                double wi = InvMass[i], wj = InvMass[j];
                if (wi + wj <= 0) continue;
                V3 d = X[j] - X[i];
                double len = d.Length;
                if (len < 1e-12) continue;
                V3 axis = d / len;
                double rel = V3.Dot(V[j] - V[i], axis);
                double damp = -ExpM1(-Damping[e] * h * (wi + wj));
                V3 imp = axis * (rel * damp / (wi + wj));
                V[i] = V[i] + imp * wi;
                V[j] = V[j] - imp * wj;
            }
        }

        private double YieldNow(int e)
        {
            double y = Yield[e];
            if (Hardening != null && Hardening[e] > 0)
            {
                double eps = Math.Abs(Rest[e] - InitialRest[e]) / InitialRest[e];
                y *= 1 + Hardening[e] * eps + Hardening2 * eps * eps;
            }
            return y;
        }

        private void ProjectVolumes()
        {
            for (int t = 0; t < TA.Length; t++)
            {
                int a = TA[t], b = TB[t], c = TC[t], d = TD[t];
                V3 e = X[b] - X[a], f = X[c] - X[a], g = X[d] - X[a];
                V3 gb = V3.Cross(f, g) * TSign[t];
                double deficit = TMin[t] - V3.Dot(e, gb);
                if (deficit <= 0) continue;
                V3 gc = V3.Cross(g, e) * TSign[t], gd = V3.Cross(e, f) * TSign[t];
                V3 ga = -(gb + gc + gd);
                double den = InvMass[a] * ga.LengthSq + InvMass[b] * gb.LengthSq + InvMass[c] * gc.LengthSq + InvMass[d] * gd.LengthSq;
                if (den <= 1e-12) continue;
                double l = deficit / den;
                X[a] = X[a] + ga * (l * InvMass[a]); X[b] = X[b] + gb * (l * InvMass[b]);
                X[c] = X[c] + gc * (l * InvMass[c]); X[d] = X[d] + gd * (l * InvMass[d]);
            }
        }

        // Volume signe relatif du tetraedre t (1 = repos, < 0 = retourne).
        public double VolumeRatio(int t)
        {
            V3 e = X[TB[t]] - X[TA[t]], f = X[TC[t]] - X[TA[t]], g = X[TD[t]] - X[TA[t]];
            return V3.Dot(e, V3.Cross(f, g)) * TSign[t] / (TMin[t] * 4.0);
        }

        private static double ExpM1(double x) { return Math.Abs(x) < 1e-5 ? x + 0.5 * x * x : Math.Exp(x) - 1.0; }
    }

    public enum PanelKind { Hinged, Bumper }

    // Description d'un panneau de carrosserie pilote par un os.
    public sealed class PanelSpec
    {
        public string Bone;
        public PanelKind Kind;
        public int Door = -1;          // index de porte GTA (0-3 portes, 4 capot, 5 coffre), -1 sinon
        public int Bumper = -1;        // 1 pare-chocs avant, 0 arriere, -1 sinon
        public double Mass;            // kg
        public double K;               // N/m, raideur des ancrages selon la normale du panneau
        public double Yield;           // N, seuil plastique des ancrages selon la normale
        public double Reach;           // m, distance d'ancrage ; la deformation plastique par axe est bornee a 0,3 x Reach
        public double Buckle;          // gain de flambage (soulevement du bord libre quand le panneau raccourcit)
        public int NormalAxis;         // 0 X, 1 Y, 2 Z
        public V3 Span;                // vecteur du bord libre depuis l'os (m) ; nul = un seul noeud
        public bool SpanToFront, SpanToRear; // bord libre cale sur l'avant / l'arriere de la boite englobante
        public bool Lateral;           // pare-chocs : deux noeuds gauche/droite autour de l'os
    }

    public sealed class Settings
    {
        public bool Enabled = true;
        public double MinImpactKmh = 6;       // variation de vitesse cumulee sur l'evenement qui declenche un choc
        public double MinFrameKmh = 0.8;      // variation minimale d'une image de contact pour prolonger l'evenement
        public int ImpactWindowFrames = 10;   // duree maximale d'accumulation avant confirmation
        public double MaxImpactKmh = 150;     // au-dela : valeur bornee (teleportation, erreur de lecture)
        public double InertiaGain = 0.15;     // part de -dv recue par tous les panneaux (inertie)
        public double ContactGain = 1.0;      // part de +dv recue par les panneaux au point de contact
        public double ContactRadius = 0.65;   // m, rayon d'influence du contact
        public double CrushTime = 0.024;      // s, duree de poussee de l'obstacle sur les panneaux au contact
        public double LeverTrust = 0.7;       // confiance dans le bras de levier deduit de la variation de lacet
        public double ContactHeight = -0.35;  // hauteur du contact horizontal, en fraction de la demi-hauteur (pare-chocs)
        public double Stiffness = 1.0;        // multiplicateur global de raideur
        public double Strength = 1.0;         // multiplicateur global des seuils plastiques
        public double DampingRatio = 0.12;    // amortissement axial (fraction du critique)
        public double SubstepHz = 240;
        public int Iterations = 4;
        public int MaxSubsteps = 8;
        public double MaxShift = 0.45;        // m, translation maximale d'une piece
        public double MaxAngleDeg = 30;       // degres, rotation maximale d'une piece
        public double Coupling = 1.0;         // gain de la reaction d'impulsion sur le chassis (0 = coupe)
        public double MaxCouplingDv = 0.5;    // m/s, borne de la reaction par image
        public double SleepSpeed = 0.01;      // m/s
        public int SleepFrames = 20;
        public double TrackRadius = 70;
        public int MaxTracked = 16;
        public int MaxBodies = 20;
        public int MaxAwake = 8;
        public bool NpcVehicles = true;
        public bool Log = true;
        public bool Trace = false;            // journal detaille : chaque injection et l'etat des panneaux au repos
        public double CouplingRadius = 0.7;   // m, liaisons faibles entre noeuds de panneaux voisins
        public double CouplingStiffness = 0.15;
        public CageSettings Cage = new CageSettings();
        public bool Dents = true;             // bosses de tole par SET_VEHICLE_DAMAGE en boucle fermee (table du banc E8)
        public double DentStep = 0.08;        // m, increment maximal par appel
        public int DentCallsPerFrame = 2;
        public int DentMaxCalls = 8;          // appels maximum par point
        public double DentRadius = 40;        // rayon passe a la native (seul degat x rayon compte)
        public double DentMin = 0.012;        // m, enfoncement minimal d'un noeud pour creuser une bosse
        public double DentScale = 0.75;       // part de l'enfoncement de la cage visee (les bosses voisines se recouvrent)
        public bool Breakage = true;          // vitres, serrures et charnieres qui lachent selon la deformation de la cage
    }

    // Catalogue des panneaux (os de carrosserie standards des vehicules GTA). Les os absents d'un modele sont ignores.
    public static class Catalog
    {
        public static List<PanelSpec> Default()
        {
            var l = new List<PanelSpec>();
            l.Add(new PanelSpec { Bone = "bonnet", Kind = PanelKind.Hinged, Door = 4, Mass = 14, K = 32000, Yield = 1300, Reach = 0.40, Buckle = 1.6, NormalAxis = 2, SpanToFront = true });
            l.Add(new PanelSpec { Bone = "boot", Kind = PanelKind.Hinged, Door = 5, Mass = 12, K = 32000, Yield = 1300, Reach = 0.40, Buckle = 1.6, NormalAxis = 2, SpanToRear = true });
            l.Add(new PanelSpec { Bone = "door_dside_f", Kind = PanelKind.Hinged, Door = 0, Mass = 20, K = 40000, Yield = 1100, Reach = 0.30, NormalAxis = 0, Span = new V3(0, -0.85, 0) });
            l.Add(new PanelSpec { Bone = "door_pside_f", Kind = PanelKind.Hinged, Door = 1, Mass = 20, K = 40000, Yield = 1100, Reach = 0.30, NormalAxis = 0, Span = new V3(0, -0.85, 0) });
            l.Add(new PanelSpec { Bone = "door_dside_r", Kind = PanelKind.Hinged, Door = 2, Mass = 18, K = 40000, Yield = 1100, Reach = 0.30, NormalAxis = 0, Span = new V3(0, -0.75, 0) });
            l.Add(new PanelSpec { Bone = "door_pside_r", Kind = PanelKind.Hinged, Door = 3, Mass = 18, K = 40000, Yield = 1100, Reach = 0.30, NormalAxis = 0, Span = new V3(0, -0.75, 0) });
            l.Add(new PanelSpec { Bone = "bumper_f", Kind = PanelKind.Bumper, Bumper = 1, Mass = 6, K = 30000, Yield = 750, Reach = 0.50, NormalAxis = 1, Lateral = true });
            l.Add(new PanelSpec { Bone = "bumper_r", Kind = PanelKind.Bumper, Bumper = 0, Mass = 6, K = 30000, Yield = 750, Reach = 0.50, NormalAxis = 1, Lateral = true });
            return l;
        }
    }

    // Pose de repos d'un os dans le repere du vehicule (lue dans le jeu, ou fabriquee par les tests).
    public struct BoneRest
    {
        public string Name;
        public M3 Rot;
        public V3 Pos;
    }

    public sealed class Panel
    {
        public PanelSpec Spec;
        public BoneRest Rest;
        public int A, B = -1;          // noeuds du solveur
        public V3 A0, B0;
        public double L0;
        public bool Released;          // porte ouverte, piece arrachee : le jeu pilote l'os
        public bool GameDriven;        // pose ecrasee a plusieurs reprises par le jeu : rendue au jeu pour de bon
        public int Overwrites;
        public M3 Rot;                 // pose courante calculee
        public V3 Pos;
        public double Shift, AngleDeg; // amplitude courante (translation du pivot, rotation)
    }

    // Une carrosserie souple : panneaux + reseau masses-ressorts dans le repere du vehicule.
    public sealed class Body
    {
        public readonly List<Panel> Panels = new List<Panel>();
        public Lattice L;
        public V3 Center, Half;        // boite englobante du modele
        public V3 LastContact;
        public double LastDv;
        public int Impacts, QuietFrames;
        public bool Awake;

        public static Body Build(Settings s, V3 bmin, V3 bmax, IList<PanelSpec> specs, IList<BoneRest> rests)
        {
            var b = new Body();
            b.Center = (bmin + bmax) * 0.5;
            b.Half = (bmax - bmin) * 0.5;
            var pts = new List<V3>(); var mass = new List<double>(); var edges = new List<int[]>();
            var k = new List<double>(); var damp = new List<double>(); var yield = new List<double>(); var brk = new List<double>();
            for (int p = 0; p < specs.Count; p++)
            {
                var sp = specs[p];
                var pn = new Panel { Spec = sp, Rest = rests[p], Rot = rests[p].Rot, Pos = rests[p].Pos };
                V3 o = rests[p].Pos, a0, b0;
                bool two = true;
                if (sp.Lateral)
                {
                    double w = Math.Max(0.3, 0.7 * b.Half.X);
                    // Les os de pare-chocs sont souvent a une extremite (Blista : x = -0,62 m) : noeuds centres sur l'axe du vehicule.
                    a0 = new V3(b.Center.X - w, o.Y, o.Z); b0 = new V3(b.Center.X + w, o.Y, o.Z);
                }
                else if (sp.SpanToFront || sp.SpanToRear)
                {
                    a0 = o;
                    double edge = sp.SpanToFront ? bmax.Y - 0.15 : bmin.Y + 0.15;
                    double len = Math.Abs(edge - o.Y);
                    if (len < 0.4) edge = o.Y + (sp.SpanToFront ? 0.6 : -0.6);
                    b0 = new V3(o.X, edge, o.Z - 0.04);
                }
                else if (sp.Span.LengthSq > 1e-6) { a0 = o; b0 = o + sp.Span; }
                else { a0 = o; b0 = o; two = false; }
                double nodeMass = two ? sp.Mass * 0.5 : sp.Mass;
                pn.A = AddNode(pts, mass, a0, nodeMass);
                pn.A0 = a0;
                AnchorNode(s, b, sp, pn.A, a0, pts, mass, edges, k, damp, yield, brk, nodeMass);
                if (two)
                {
                    pn.B = AddNode(pts, mass, b0, nodeMass);
                    pn.B0 = b0;
                    pn.L0 = (b0 - a0).Length;
                    AnchorNode(s, b, sp, pn.B, b0, pts, mass, edges, k, damp, yield, brk, nodeMass);
                    double kp = 2.0 * sp.K * s.Stiffness;
                    AddEdge(edges, k, damp, yield, brk, pn.A, pn.B, kp, s.DampingRatio * 2 * Math.Sqrt(kp * nodeMass * 0.5), 1.2 * sp.Yield * s.Strength);
                }
                b.Panels.Add(pn);
            }
            // Liaisons faibles entre noeuds de panneaux voisins : le choc se propage un peu a la carrosserie voisine.
            for (int p = 0; p < b.Panels.Count; p++)
                for (int q = p + 1; q < b.Panels.Count; q++)
                    foreach (int i in NodesOf(b.Panels[p]))
                        foreach (int j in NodesOf(b.Panels[q]))
                        {
                            double d = (pts[j] - pts[i]).Length;
                            if (d < 0.05 || d > s.CouplingRadius) continue;
                            double kc = s.CouplingStiffness * Math.Min(b.Panels[p].Spec.K, b.Panels[q].Spec.K) * s.Stiffness;
                            double mm = Math.Min(mass[i], mass[j]);
                            AddEdge(edges, k, damp, yield, brk, i, j, kc, s.DampingRatio * 2 * Math.Sqrt(kc * mm * 0.5),
                                Math.Min(b.Panels[p].Spec.Yield, b.Panels[q].Spec.Yield) * 0.5 * s.Strength);
                        }
            b.L = new Lattice(pts, mass, edges, k, damp, yield, brk);
            return b;
        }

        private static IEnumerable<int> NodesOf(Panel p) { yield return p.A; if (p.B >= 0) yield return p.B; }

        private static int AddNode(List<V3> pts, List<double> mass, V3 x, double m) { pts.Add(x); mass.Add(m); return pts.Count - 1; }

        private static void AddEdge(List<int[]> edges, List<double> k, List<double> damp, List<double> yield, List<double> brk, int i, int j, double kk, double c, double y)
        {
            edges.Add(new[] { i, j }); k.Add(kk); damp.Add(c); yield.Add(y); brk.Add(double.PositiveInfinity);
        }

        // Trois ancrages fixes (masse nulle) places vers l'interieur de la caisse, un par axe : ressort 3D a raideur et seuil par axe.
        private static void AnchorNode(Settings s, Body b, PanelSpec sp, int node, V3 x, List<V3> pts, List<double> mass, List<int[]> edges,
            List<double> k, List<double> damp, List<double> yield, List<double> brk, double nodeMass)
        {
            V3 rel = x - b.Center;
            for (int ax = 0; ax < 3; ax++)
            {
                double sign = ax == 2 ? -1.0 : (rel[ax] >= 0 ? -1.0 : 1.0);
                int anchor = AddNode(pts, mass, x + V3.Axis(ax, sign * sp.Reach), 0.0);
                double f = ax == sp.NormalAxis ? 1.0 : 1.5;
                double kk = sp.K * f * s.Stiffness;
                double c = s.DampingRatio * 2 * Math.Sqrt(kk * nodeMass);
                AddEdge(edges, k, damp, yield, brk, anchor, node, kk, c, sp.Yield * f * s.Strength);
            }
        }

        // Poussee de l'obstacle : un noeud au contact est entraine (cinematique) a une vitesse qui decroit lineairement
        // de v0 a 0 pendant CrushTime, soit un enfoncement v0 x CrushTime / 2, puis rendu au solveur (retour elastique).
        private double lastDt = 1.0 / 30;
        private V3[] pushV;
        private double[] pushT, pushTau, invMassSaved;

        // Injection d'un choc : dv et dw = variations de vitesse et de rotation du chassis pendant l'image (repere vehicule).
        // Tous les panneaux recoivent -dv x InertiaGain (ils continuent sur leur lancee) ; ceux proches du contact sont pousses
        // par l'obstacle a dv x ContactGain x poids.
        // Cumuls de l'evenement en cours (un choc = plusieurs images de contact) : le point de contact est estime sur le cumul,
        // car chaque image melange impact horizontal, tangage et rebond de suspension (mesure au banc E7).
        private V3 eventH;
        private double eventYaw, eventVert;

        public void Inject(Settings s, V3 dv, V3 dw) { Inject(s, dv, dw, true); }

        public void Inject(Settings s, V3 dv, V3 dw, bool start)
        {
            double mag = dv.Length;
            if (mag < 1e-6) return;
            double cap = s.MaxImpactKmh / 3.6;
            if (mag > cap) { dv = dv * (cap / mag); mag = cap; }
            if (start) { eventH = V3.Zero; eventYaw = 0; eventVert = 0; }
            V3 dvh = new V3(dv.X, dv.Y, 0);
            eventH = eventH + dvh; eventYaw += dw.Z; eventVert += dv.Z;
            bool vertical = Math.Abs(eventVert) > 2 * eventH.Length;
            LastContact = Contact.Estimate(eventH, eventYaw, eventVert, Half, s.LeverTrust, s.ContactHeight) + Center;
            V3 pushDv = vertical ? new V3(0, 0, dv.Z) : dvh;
            LastDv = mag;
            Impacts++;
            double sig2 = 2 * s.ContactRadius * s.ContactRadius;
            var lat = L;
            if (pushV == null)
            {
                pushV = new V3[lat.Nodes]; pushT = new double[lat.Nodes]; pushTau = new double[lat.Nodes]; invMassSaved = new double[lat.Nodes];
                for (int i = 0; i < lat.Nodes; i++) invMassSaved[i] = lat.InvMass[i];
            }
            for (int i = 0; i < lat.Nodes; i++)
            {
                if (invMassSaved[i] <= 0) continue;
                double w = Math.Exp(-(lat.X[i] - LastContact).LengthSq / sig2) * s.ContactGain;
                if (w >= 0.1 && s.CrushTime > 0)
                {
                    // Poussees additives : un choc etale sur plusieurs images enfonce autant qu'un choc d'un seul bloc.
                    // L'obstacle tient la piece au moins 1,6 image : entre deux images d'un meme contact, pas de retour elastique.
                    double tau = Math.Max(s.CrushTime, 1.6 * lastDt);
                    V3 depth = pushDv * (w * s.CrushTime * 0.5);
                    if (pushT[i] > 0) depth = depth + pushV[i] * (pushT[i] * pushT[i] / (2 * pushTau[i]));
                    V3 v0 = depth * (2.0 / tau);
                    pushV[i] = v0; pushT[i] = tau; pushTau[i] = tau;
                    lat.InvMass[i] = 0;
                    lat.V[i] = v0;
                }
                else if (pushT[i] <= 0) lat.V[i] = lat.V[i] - dv * s.InertiaGain;
            }
            Awake = true;
            QuietFrames = 0;
        }

        // Avance le solveur de dt ; rend la quantite de mouvement relative gagnee par les panneaux pendant l'image.
        public V3 Advance(Settings s, double dt)
        {
            dt = Math.Max(1.0 / 480, Math.Min(0.1, dt));
            lastDt = dt;
            int n = Math.Max(1, Math.Min(s.MaxSubsteps, (int)Math.Ceiling(dt * s.SubstepHz - 1e-9)));
            double h = dt / n;
            V3 p0 = L.Momentum();
            if (v0 == null || v0.Length != L.Nodes) v0 = new V3[L.Nodes];
            for (int i = 0; i < L.Nodes; i++) v0[i] = L.V[i];
            for (int i = 0; i < n; i++)
            {
                bool pushing = false;
                if (pushT != null)
                    for (int k = 0; k < L.Nodes; k++)
                    {
                        if (pushT[k] <= 0) continue;
                        double t0 = pushT[k], t1 = Math.Max(0, t0 - h);
                        // deplacement exact de la rampe lineaire entre t0 et t1 (temps restants)
                        double d = (t0 * t0 - t1 * t1) / (2 * pushTau[k]);
                        L.X[k] = L.X[k] + pushV[k] * d;
                        pushT[k] = t1;
                        pushing = true;
                    }
                L.Step(h, s.Iterations);
                if (pushing)
                    for (int k = 0; k < L.Nodes; k++)
                    {
                        if (invMassSaved[k] <= 0 || L.InvMass[k] > 0) continue;
                        if (pushT[k] > 0) L.V[k] = pushV[k] * (pushT[k] / pushTau[k]);
                        else { L.InvMass[k] = invMassSaved[k]; L.V[k] = V3.Zero; }
                    }
            }
            double vmax = 0;
            for (int i = 0; i < L.Nodes; i++) vmax = Math.Max(vmax, L.V[i].Length);
            QuietFrames = vmax < s.SleepSpeed ? QuietFrames + 1 : 0;
            if (QuietFrames >= s.SleepFrames)
            {
                Awake = false;
                for (int i = 0; i < L.Nodes; i++) L.V[i] = V3.Zero;
            }
            // Point d'application de la reaction : barycentre des noeuds pondere par leur variation de quantite de mouvement.
            double wsum = 0; V3 at = V3.Zero;
            for (int i = 0; i < L.Nodes; i++)
            {
                double w = L.Mass[i] * (L.V[i] - v0[i]).Length;
                wsum += w; at = at + L.X[i] * w;
            }
            LastGainPoint = wsum > 1e-12 ? at / wsum : Center;
            return L.Momentum() - p0;
        }

        public V3 LastGainPoint;
        private V3[] v0;

        // Pose de chaque os a partir des noeuds : pivot sur la charniere (ou au milieu pour un pare-chocs), rotation qui suit
        // le segment des deux noeuds, flambage du bord libre quand le panneau raccourcit, bornes de translation et d'angle.
        public void UpdatePoses(Settings s)
        {
            double maxAngle = s.MaxAngleDeg * Math.PI / 180.0;
            foreach (var p in Panels)
            {
                V3 a = L.X[p.A];
                M3 r = M3.Identity;
                V3 pivot0 = p.A0, t = a - p.A0;
                if (p.B >= 0)
                {
                    V3 bb = L.X[p.B];
                    if (p.Spec.Lateral) { pivot0 = (p.A0 + p.B0) * 0.5; t = (a + bb) * 0.5 - pivot0; }
                    V3 seg0 = p.B0 - p.A0, seg = bb - a;
                    V3 ax; double ang;
                    r = M3.Between(seg0, seg, out ax, out ang);
                    if (p.Spec.Buckle > 0 && p.L0 > 0.1)
                    {
                        double shorten = Math.Max(0, p.L0 - seg.Length);
                        double theta = p.Spec.Buckle * Math.Asin(Math.Min(1.0, shorten / p.L0));
                        V3 hinge = V3.Cross(seg0.Normalized(), new V3(0, 0, 1));
                        if (theta > 1e-6 && hinge.LengthSq > 0.25) r = M3.AxisAngle(hinge, theta) * r;
                    }
                    double total = r.Angle();
                    if (total > maxAngle)
                    {
                        // Ramene la rotation a l'angle maximal en gardant son axe (interpolation sur l'axe-angle).
                        V3 axis = new V3(r.A21 - r.A12, r.A02 - r.A20, r.A10 - r.A01);
                        r = axis.LengthSq > 1e-18 ? M3.AxisAngle(axis, maxAngle) : M3.Identity;
                        total = maxAngle;
                    }
                    p.AngleDeg = total * 180.0 / Math.PI;
                }
                else p.AngleDeg = 0;
                double tl = t.Length;
                if (tl > s.MaxShift) t = t * (s.MaxShift / tl);
                p.Shift = Math.Min(tl, s.MaxShift);
                p.Rot = r * p.Rest.Rot;
                p.Pos = r * (p.Rest.Pos - pivot0) + pivot0 + t;
            }
        }

        // Cage v2 : les noeuds des panneaux suivent la cage (ponderation des 6 noeuds de cage les plus proches, facon flexbody).
        public SoftBodyV.Cage Cage;
        private int[][] nearA, nearB;
        private double[][] wA, wB;

        public void AttachCage(SoftBodyV.Cage c)
        {
            Cage = c;
            nearA = new int[Panels.Count][]; nearB = new int[Panels.Count][]; wA = new double[Panels.Count][]; wB = new double[Panels.Count][];
            for (int p = 0; p < Panels.Count; p++)
            {
                nearA[p] = c.NearestFor(Panels[p].A0, out wA[p]);
                if (Panels[p].B >= 0) nearB[p] = c.NearestFor(Panels[p].B0, out wB[p]);
            }
        }

        public void FollowCage()
        {
            for (int p = 0; p < Panels.Count; p++)
            {
                var pn = Panels[p];
                L.X[pn.A] = pn.A0 + Cage.Interp(nearA[p], wA[p]);
                if (pn.B >= 0) L.X[pn.B] = pn.B0 + Cage.Interp(nearB[p], wB[p]);
            }
        }

        // Amplitude maximale courante d'une piece (m), toutes pieces confondues.
        public double MaxShift()
        {
            double m = 0;
            foreach (var p in Panels) if (!p.Released) m = Math.Max(m, p.Shift);
            return m;
        }

        // Remet la carrosserie a neuf (reparation, desactivation du mod).
        public void Reset()
        {
            for (int i = 0; i < L.Nodes; i++)
            {
                L.X[i] = L.Initial[i]; L.V[i] = V3.Zero;
                if (pushT != null) { pushT[i] = 0; L.InvMass[i] = invMassSaved[i]; }
            }
            for (int e = 0; e < L.Edges; e++) { L.Rest[e] = L.InitialRest[e]; L.Active[e] = true; }
            foreach (var p in Panels) { p.Rot = p.Rest.Rot; p.Pos = p.Rest.Pos; p.Shift = 0; p.AngleDeg = 0; }
            Awake = false; QuietFrames = 0;
        }
    }

    public static class Contact
    {
        // Point de contact (repere centre sur la boite) d'un choc dont le cumul horizontal est h, le cumul de variation de lacet
        // yaw et le cumul vertical vert. La ligne d'action de l'impulsion horizontale passe a r0 = (h x b)/|h|^2 avec
        // b = (0, 0, Iz.yaw/m) (boite pleine) ; on la remonte vers l'obstacle (direction -h) jusqu'au bord de la boite, a la
        // hauteur heightFrac x demi-hauteur. Choc surtout vertical (reception, tonneau) : centre de la face du dessous/dessus.
        public static V3 Estimate(V3 h, double yaw, double vert, V3 half, double leverTrust, double heightFrac)
        {
            h = new V3(h.X, h.Y, 0);
            double h2 = h.LengthSq;
            if (Math.Abs(vert) > 2 * Math.Sqrt(h2) || h2 < 1e-12)
                return Math.Abs(vert) < 1e-9 ? V3.Zero : new V3(0, 0, vert > 0 ? -half.Z : half.Z);
            double bz = (half.X * half.X + half.Y * half.Y) / 3.0 * yaw * leverTrust;
            V3 r0 = V3.Cross(h, new V3(0, 0, bz)) / h2;
            r0 = new V3(Clamp(r0.X, half.X), Clamp(r0.Y, half.Y), 0);
            V3 d = (-h).Normalized();
            double t = double.PositiveInfinity;
            for (int k = 0; k < 2; k++)
            {
                if (Math.Abs(d[k]) < 1e-9) continue;
                double face = d[k] > 0 ? half[k] : -half[k];
                t = Math.Min(t, (face - r0[k]) / d[k]);
            }
            if (double.IsInfinity(t) || t < 0) t = 0;
            V3 c = r0 + d * t;
            return new V3(c.X, c.Y, heightFrac * half.Z);
        }

        private static double Clamp(double v, double h) { return Math.Max(-h, Math.Min(h, v)); }
    }

    // Detection d'un choc etale : GTA freine le chassis sur 4 a 5 images (banc E7). Les variations de vitesse des images de
    // contact sont cumulees (vecteur) ; au seuil, le cumul est rendu d'un coup puis chaque image suivante du meme contact.
    public sealed class ImpactGate
    {
        private V3 pending;
        private int frames;
        public bool Active;

        public V3 Feed(V3 dv, bool collided, Settings s)
        {
            if (!collided || dv.Length * 3.6 < s.MinFrameKmh) { pending = V3.Zero; frames = 0; Active = false; return V3.Zero; }
            if (Active) return dv;
            pending = pending + dv;
            frames++;
            if (pending.Length * 3.6 >= s.MinImpactKmh) { V3 r = pending; pending = V3.Zero; frames = 0; Active = true; return r; }
            if (frames >= s.ImpactWindowFrames) { pending = V3.Zero; frames = 0; }
            return V3.Zero;
        }
    }

    public static class Physics
    {
        // Correction mesuree en jeu (banc E3b, 80/80) : a GET_FRAME_TIME <= 1/60 s le gain d'impulsion native vaut 0,5.
        public static double ImpulseFrameFactor(float frameTime) { return frameTime <= 1f / 60f ? 2.0 : 1.0; }

        // Reaction du chassis a l'image : oppose de la quantite de mouvement relative gagnee par les panneaux, bornee en dv.
        public static V3 Reaction(V3 panelMomentumGain, double vehicleMass, double gain, double maxDv)
        {
            if (vehicleMass <= 0 || gain <= 0) return V3.Zero;
            V3 j = -panelMomentumGain * gain;
            double dv = j.Length / vehicleMass;
            if (dv > maxDv) j = j * (maxDv / dv);
            return j;
        }

        public static bool IsImpact(double dvMs, bool collided, Settings s) { return collided && dvMs * 3.6 >= s.MinImpactKmh; }
    }

    // Lecture INI minimale : [Section] / Cle = valeur, commentaires ; et #, decimales avec point (virgule toleree).
    public sealed class Ini
    {
        private readonly Dictionary<string, string> values = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);

        public static Ini Parse(string text)
        {
            var ini = new Ini();
            string section = "";
            foreach (string raw in (text ?? "").Split('\n'))
            {
                string line = raw.Trim();
                if (line.Length == 0 || line[0] == ';' || line[0] == '#') continue;
                if (line[0] == '[') { int e = line.IndexOf(']'); section = e > 0 ? line.Substring(1, e - 1).Trim() : ""; continue; }
                int eq = line.IndexOf('=');
                if (eq <= 0) continue;
                string v = line.Substring(eq + 1);
                int c = v.IndexOf(';');
                if (c >= 0) v = v.Substring(0, c);
                ini.values[section + "." + line.Substring(0, eq).Trim()] = v.Trim();
            }
            return ini;
        }

        public double D(string sec, string key, double def, double min, double max)
        {
            string v;
            if (!values.TryGetValue(sec + "." + key, out v)) return def;
            double d;
            if (!double.TryParse(v.Replace(',', '.'), NumberStyles.Float, CultureInfo.InvariantCulture, out d) || double.IsNaN(d)) return def;
            return Math.Max(min, Math.Min(max, d));
        }

        public int I(string sec, string key, int def, int min, int max) { return (int)Math.Round(D(sec, key, def, min, max)); }

        public bool B(string sec, string key, bool def)
        {
            string v;
            if (!values.TryGetValue(sec + "." + key, out v)) return def;
            v = v.ToLowerInvariant();
            if (v == "true" || v == "1" || v == "oui" || v == "on") return true;
            if (v == "false" || v == "0" || v == "non" || v == "off") return false;
            return def;
        }

        public static Settings Load(string text)
        {
            var i = Parse(text);
            var s = new Settings();
            s.Enabled = i.B("General", "Enabled", s.Enabled);
            s.Log = i.B("General", "Log", s.Log);
            s.Trace = i.B("General", "Trace", s.Trace);
            s.NpcVehicles = i.B("General", "NpcVehicles", s.NpcVehicles);
            s.MinImpactKmh = i.D("Detection", "MinImpactKmh", s.MinImpactKmh, 2, 60);
            s.MaxImpactKmh = i.D("Detection", "MaxImpactKmh", s.MaxImpactKmh, 20, 400);
            s.MinFrameKmh = i.D("Detection", "MinFrameKmh", s.MinFrameKmh, 0.1, 10);
            s.ImpactWindowFrames = i.I("Detection", "ImpactWindowFrames", s.ImpactWindowFrames, 1, 60);
            s.TrackRadius = i.D("Detection", "TrackRadius", s.TrackRadius, 10, 200);
            s.MaxTracked = i.I("Detection", "MaxTracked", s.MaxTracked, 1, 64);
            s.InertiaGain = i.D("Body", "InertiaGain", s.InertiaGain, 0, 1);
            s.ContactGain = i.D("Body", "ContactGain", s.ContactGain, 0, 3);
            s.ContactRadius = i.D("Body", "ContactRadius", s.ContactRadius, 0.2, 2);
            s.CrushTime = i.D("Body", "CrushTime", s.CrushTime, 0, 0.1);
            s.LeverTrust = i.D("Body", "LeverTrust", s.LeverTrust, 0, 1);
            s.ContactHeight = i.D("Body", "ContactHeight", s.ContactHeight, -1, 1);
            s.Stiffness = i.D("Body", "Stiffness", s.Stiffness, 0.2, 5);
            s.Strength = i.D("Body", "Strength", s.Strength, 0.2, 5);
            s.DampingRatio = i.D("Body", "DampingRatio", s.DampingRatio, 0, 1);
            s.MaxShift = i.D("Body", "MaxShift", s.MaxShift, 0, 0.8);
            s.MaxAngleDeg = i.D("Body", "MaxAngleDeg", s.MaxAngleDeg, 0, 60);
            s.CouplingRadius = i.D("Body", "CouplingRadius", s.CouplingRadius, 0, 2);
            s.CouplingStiffness = i.D("Body", "CouplingStiffness", s.CouplingStiffness, 0, 1);
            s.Coupling = i.D("Physics", "Coupling", s.Coupling, 0, 2);
            s.MaxCouplingDv = i.D("Physics", "MaxCouplingDv", s.MaxCouplingDv, 0, 3);
            s.SubstepHz = i.D("Solver", "SubstepHz", s.SubstepHz, 60, 960);
            s.Iterations = i.I("Solver", "Iterations", s.Iterations, 1, 16);
            s.MaxSubsteps = i.I("Solver", "MaxSubsteps", s.MaxSubsteps, 1, 16);
            var c = s.Cage;
            c.Enabled = i.B("Cage", "Enabled", c.Enabled);
            c.SubstepHz = i.D("Cage", "SubstepHz", c.SubstepHz, 120, 2000);
            c.Iterations = i.I("Cage", "Iterations", c.Iterations, 1, 8);
            c.BeamK = i.D("Cage", "BeamK", c.BeamK, 1e5, 2e7);
            c.DampingRatio = i.D("Cage", "DampingRatio", c.DampingRatio, 0, 1);
            c.FrontYield = i.D("Cage", "FrontYield", c.FrontYield, 1000, 1e6);
            c.Hardening = i.D("Cage", "Hardening", c.Hardening, 0, 50);
            c.CabinFactor = i.D("Cage", "CabinFactor", c.CabinFactor, 1, 50);
            c.RoofFactor = i.D("Cage", "RoofFactor", c.RoofFactor, 0.2, 20);
            c.SideFactor = i.D("Cage", "SideFactor", c.SideFactor, 0.2, 20);
            c.RearFactor = i.D("Cage", "RearFactor", c.RearFactor, 0.2, 20);
            c.Strength = i.D("Cage", "Strength", c.Strength, 0.1, 10);
            c.Restitution = i.D("Cage", "Restitution", c.Restitution, 0, 0.8);
            c.CrashTimeMax = i.D("Cage", "CrashTimeMax", c.CrashTimeMax, 0.05, 2);
            s.Dents = i.B("Dents", "Enabled", s.Dents);
            s.DentStep = i.D("Dents", "Step", s.DentStep, 0.01, 0.27);
            s.DentCallsPerFrame = i.I("Dents", "CallsPerFrame", s.DentCallsPerFrame, 1, 100);
            s.DentMaxCalls = i.I("Dents", "MaxCallsPerPoint", s.DentMaxCalls, 1, 50);
            s.DentRadius = i.D("Dents", "Radius", s.DentRadius, 1, 500);
            s.DentMin = i.D("Dents", "MinDepth", s.DentMin, 0.002, 0.2);
            s.DentScale = i.D("Dents", "Scale", s.DentScale, 0.1, 2);
            s.Breakage = i.B("Breakage", "Enabled", s.Breakage);
            s.MaxBodies = i.I("Budget", "MaxBodies", s.MaxBodies, 1, 64);
            s.MaxAwake = i.I("Budget", "MaxAwake", s.MaxAwake, 1, 32);
            s.SleepFrames = i.I("Budget", "SleepFrames", s.SleepFrames, 2, 600);
            s.SleepSpeed = i.D("Budget", "SleepSpeed", s.SleepSpeed, 0.001, 0.5);
            return s;
        }
    }
}
