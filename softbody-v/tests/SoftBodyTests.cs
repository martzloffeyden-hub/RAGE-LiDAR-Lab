// Banc d'essai console du noyau SoftBody V (aucune dependance a GTA). Code de sortie 0 = tout passe.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using SoftBodyV;

internal static class SoftBodyTests
{
    private static int fails, checks;
    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    private static void Check(bool ok, string name, string detail)
    {
        checks++;
        if (!ok) fails++;
        Console.WriteLine((ok ? "OK   " : "ECHEC ") + name + (detail == null ? "" : "  [" + detail + "]"));
    }

    private static string F(double v) { return v.ToString("0.000000", Inv); }

    private static Lattice Bar(double k, double damping, double yield, double breaking)
    {
        return new Lattice(new[] { new V3(0, 0, 0), new V3(1, 0, 0) }, new double[] { 0, 4 }, new[] { new[] { 0, 1 } },
            new[] { k }, new[] { damping }, new[] { yield }, new[] { breaking });
    }

    // Controles du banc Python (essai_chassis.py, axial_checks / mount_check) rejoues sur le port C#.
    private static void PortChecks()
    {
        foreach (int hz in new[] { 120, 240, 480 })
        {
            double h = 1.0 / hz;
            var st = Bar(10000, 200, double.PositiveInfinity, double.PositiveInfinity);
            st.Force = new[] { V3.Zero, new V3(100, 0, 0) };
            for (int i = 0; i < 2 * hz; i++) st.Step(h, 1);
            double stretch = st.X[1].X - 1;
            Check(Math.Abs(stretch - 0.01) < 1e-8, "etalon statique F/k a " + hz + " Hz", "allongement " + F(stretch) + " m");

            var osc = Bar(10000, 0, double.PositiveInfinity, double.PositiveInfinity);
            osc.V[1] = new V3(1, 0, 0);
            double e0 = osc.Kinetic() + osc.Elastic();
            for (int i = 0; i < hz / 10; i++) osc.Step(h, 1);
            double frac = (osc.Kinetic() + osc.Elastic()) / e0;
            double expected = Math.Pow(1 + (10000.0 / 4) * h * h, -(hz / 10));
            Check(Math.Abs(frac - expected) < 1e-9, "bilan d'energie implicite a " + hz + " Hz", "retenue " + F(frac) + " attendu " + F(expected));
        }
        double[] changed = new double[2];
        double[] speeds = { 0.5, 5.0 };
        for (int s = 0; s < 2; s++)
        {
            var bar = Bar(10000, 55, 500, double.PositiveInfinity);
            bar.V[1] = new V3(-speeds[s], 0, 0);
            for (int i = 0; i < 480; i++) bar.Step(1.0 / 240, 1);
            changed[s] = bar.Rest[0] - 1;
            Check(bar.Active[0] && Math.Abs(bar.X[1].X - bar.Rest[0]) < 1e-6, "eprouvette " + speeds[s] + " m/s relaxee sur son repos", "repos " + F(bar.Rest[0]));
        }
        Check(changed[0] == 0 && Math.Abs(changed[1] + 0.02643) < 0.00005, "plasticite : 0,5 m/s intacte, 5 m/s -26,43 mm (banc Python)",
            "dl=" + F(changed[0]) + " / " + F(changed[1]));

        int[] broken = new int[2]; double[] gap = new double[2];
        int[] spd = { 6, 12 };
        for (int s = 0; s < 2; s++)
        {
            var m = new Lattice(new[] { new V3(0, -0.2, 0), new V3(0, 0.2, 0), new V3(0.4, -0.2, 0), new V3(0.4, 0.2, 0) }, new double[] { 0, 0, 2, 2 },
                new[] { new[] { 0, 2 }, new[] { 1, 3 }, new[] { 2, 3 } }, new double[] { 10000, 10000, 10000 }, new double[] { 100, 100, 100 },
                new[] { double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity }, new[] { 900.0, 900.0, double.PositiveInfinity });
            m.Force = new[] { V3.Zero, V3.Zero, new V3(600, 0, 0), new V3(600, 0, 0) };
            for (int i = 0; i < 240; i++) m.Step(1.0 / 240, 4);
            Check(Math.Abs(m.X[2].X - 0.46) < 1e-8, "attache : 60 mm sous 600 N (" + spd[s] + " m/s)", F(m.X[2].X - 0.4));
            m.Force = null;
            m.V[2] = new V3(spd[s], 0, 0); m.V[3] = new V3(spd[s], 0, 0);
            for (int i = 0; i < 48; i++) m.Step(1.0 / 240, 4);
            broken[s] = (m.Active[0] ? 0 : 1) + (m.Active[1] ? 0 : 1);
            gap[s] = m.X[2].X;
        }
        Check(broken[0] == 0 && broken[1] == 2 && gap[0] < 0.41 && gap[1] > 1.0, "rupture : 6 m/s tient, 12 m/s rompt les deux attaches",
            broken[0] + "/" + broken[1] + " ecart " + F(gap[1]));
    }

    // Vehicule synthetique proche d'une compacte (Blista) : boite de 1,9 x 4,0 x 1,4 m.
    private static readonly V3 BMin = new V3(-0.95, -2.0, -0.6), BMax = new V3(0.95, 2.0, 0.8);

    private static Body Car(Settings s)
    {
        var specs = new List<PanelSpec>(); var rests = new List<BoneRest>();
        var pos = new Dictionary<string, V3>
        {
            { "bonnet", new V3(0, 0.9, 0.45) }, { "boot", new V3(0, -1.45, 0.5) },
            { "door_dside_f", new V3(-0.9, 0.6, 0.1) }, { "door_pside_f", new V3(0.9, 0.6, 0.1) },
            { "door_dside_r", new V3(-0.9, -0.35, 0.1) }, { "door_pside_r", new V3(0.9, -0.35, 0.1) },
            { "bumper_f", new V3(0, 1.95, -0.2) }, { "bumper_r", new V3(0, -1.95, -0.2) }
        };
        foreach (var sp in Catalog.Default())
        {
            specs.Add(sp);
            rests.Add(new BoneRest { Name = sp.Bone, Rot = M3.Identity, Pos = pos[sp.Bone] });
        }
        return Body.Build(s, BMin, BMax, specs, rests);
    }

    private static Panel P(Body b, string name) { foreach (var p in b.Panels) if (p.Spec.Bone == name) return p; return null; }

    // Choc : dv applique au chassis pendant une image (restitution 0,1), puis 4 s a fps images/s.
    private static Body Crash(Settings s, V3 dir, double kmh, double fps, out V3 momentumSum, out int framesToSleep)
    {
        var b = Car(s);
        V3 dv = dir.Normalized() * (kmh / 3.6 * 1.1);
        V3 p0 = b.L.Momentum();
        b.Inject(s, dv, V3.Zero);
        momentumSum = b.L.Momentum() - p0;
        framesToSleep = -1;
        for (int f = 0; f < (int)(4 * fps); f++)
        {
            momentumSum = momentumSum + b.Advance(s, 1.0 / fps);
            if (!b.Awake && framesToSleep < 0) { framesToSleep = f; break; }
        }
        b.UpdatePoses(s);
        return b;
    }

    private static void BodyChecks()
    {
        var s = new Settings();
        V3 front = new V3(0, -1, 0), rear = new V3(0, 1, 0), left = new V3(1, 0, 0);
        V3 mom; int sleep;
        double[] kmh = { 8, 15, 25, 50, 80 };
        double[] bump = new double[kmh.Length];
        for (int i = 0; i < kmh.Length; i++)
        {
            var b = Crash(s, front, kmh[i], 30, out mom, out sleep);
            bump[i] = P(b, "bumper_f").Shift;
            Console.WriteLine(string.Format(Inv, "     frontal {0,3} km/h : pare-chocs AV {1:0.000} m, capot {2:0.000} m / {3:0.0} deg, porte AVG {4:0.000} m, coffre {5:0.000} m, repos en {6} images",
                kmh[i], bump[i], P(b, "bonnet").Shift, P(b, "bonnet").AngleDeg, P(b, "door_dside_f").Shift, P(b, "boot").Shift, sleep));
            if (kmh[i] == 50)
            {
                Check(P(b, "bumper_f").Shift > P(b, "door_dside_f").Shift && P(b, "bumper_f").Shift > P(b, "boot").Shift && P(b, "bonnet").Shift > P(b, "boot").Shift,
                    "frontal 50 km/h : l'avant se deforme plus que portes et coffre", null);
                Check(P(b, "bonnet").AngleDeg > 1.5, "frontal 50 km/h : le capot flambe (rotation)", P(b, "bonnet").AngleDeg.ToString("0.0", Inv) + " deg");
                Check(sleep > 0, "frontal 50 km/h : la carrosserie se stabilise et s'endort", sleep + " images");
                Check(mom.Length < 1e-9, "quantite de mouvement : reaction cumulee nulle sur l'evenement", mom.Length.ToString("E2", Inv));
            }
        }
        Check(bump[0] < 0.01, "8 km/h : pas de deformation permanente notable", F(bump[0]));
        Check(bump[2] > 0.015 && bump[2] < 0.10, "25 km/h : pare-chocs enfonce de 1,5 a 10 cm", F(bump[2]));
        Check(bump[3] > 0.06, "50 km/h : pare-chocs enfonce de plus de 6 cm", F(bump[3]));
        Check(bump[4] <= s.MaxShift + 1e-12, "80 km/h : deformation bornee par MaxShift", F(bump[4]));
        Check(bump[0] <= bump[1] + 1e-4 && bump[1] < bump[2] && bump[2] < bump[3] && bump[3] <= bump[4], "deformation croissante avec la vitesse", null);

        var side = Crash(s, left, 40, 30, out mom, out sleep);
        Check(P(side, "door_dside_f").Shift > 2 * P(side, "door_pside_f").Shift && P(side, "door_dside_f").Shift > 0.015,
            "lateral 40 km/h cote conducteur : portes gauches enfoncees, pas les droites",
            F(P(side, "door_dside_f").Shift) + " / " + F(P(side, "door_pside_f").Shift));
        var back = Crash(s, rear, 40, 30, out mom, out sleep);
        Check(P(back, "bumper_r").Shift > 2 * P(back, "bumper_f").Shift && P(back, "boot").Shift > P(back, "bonnet").Shift,
            "arriere 40 km/h : pare-chocs AR et coffre", F(P(back, "bumper_r").Shift) + " / " + F(P(back, "bumper_f").Shift));

        var b30 = Crash(s, front, 40, 30, out mom, out sleep);
        var b60 = Crash(s, front, 40, 60, out mom, out sleep);
        double r = P(b60, "bumper_f").Shift / Math.Max(1e-9, P(b30, "bumper_f").Shift);
        Check(r > 0.8 && r < 1.25, "independance a la cadence : 30 et 60 images/s a 25 % pres", r.ToString("0.000", Inv));
        var again = Crash(s, front, 40, 30, out mom, out sleep);
        Check(P(again, "bumper_f").Shift == P(b30, "bumper_f").Shift && P(again, "bonnet").AngleDeg == P(b30, "bonnet").AngleDeg, "determinisme", null);

        // Vibration amortie d'un panneau hors contact (porte AVG) apres un choc frontal a 25 km/h.
        var v = Car(s);
        v.Inject(s, new V3(0, -25 / 3.6 * 1.1, 0), V3.Zero);
        var door = P(v, "door_dside_f");
        int crossings = 0; double prev = 0, firstPeak = 0, latePeak = 0;
        for (int f = 0; f < 60; f++)
        {
            v.Advance(s, 1.0 / 60);
            double y = v.L.X[door.A].Y - door.A0.Y;
            if (f > 0 && Math.Sign(y) != Math.Sign(prev) && Math.Abs(y) > 1e-5) crossings++;
            if (f < 15) firstPeak = Math.Max(firstPeak, Math.Abs(y)); else if (f >= 30) latePeak = Math.Max(latePeak, Math.Abs(y));
            prev = y;
        }
        Check(crossings >= 2 && latePeak < 0.5 * firstPeak && firstPeak > 0.003, "vibration amortie des panneaux hors contact",
            "passages " + crossings + ", crete " + F(firstPeak) + " -> " + F(latePeak));

        // Poses : charniere fixe, bornes d'angle et de translation, matrices orthonormees.
        var bp = Car(s);
        var bonnet = P(bp, "bonnet");
        V3 sg0 = bonnet.B0 - bonnet.A0;
        V3 up = V3.Cross(V3.Cross(sg0, new V3(0, 0, 1)), sg0).Normalized() * 0.05;   // perpendiculaire : pas de raccourcissement
        V3 sg1 = sg0 + up;
        bp.L.X[bonnet.B] = bp.L.X[bonnet.B] + up;
        bp.UpdatePoses(s);
        double expectAng = Math.Atan2(V3.Cross(sg0, sg1).Length, V3.Dot(sg0, sg1)) * 180 / Math.PI;
        Check((bonnet.Pos - bonnet.Rest.Pos).Length < 1e-12 && Math.Abs(bonnet.AngleDeg - expectAng) < 0.05, "pose : rotation autour de la charniere du capot",
            bonnet.AngleDeg.ToString("0.000", Inv) + " / " + expectAng.ToString("0.000", Inv) + " deg, pivot " + (bonnet.Pos - bonnet.Rest.Pos).Length.ToString("E2", Inv));
        V3 fwd = bonnet.Rot.Col(1);
        Check(fwd.Z > 0, "pose : le bord avant du capot se souleve", F(fwd.Z));
        bp.L.X[bonnet.B] = bp.L.X[bonnet.B] + new V3(0, 0, 1.0);
        bp.L.X[bonnet.A] = bp.L.X[bonnet.A] + new V3(0, -0.5, 0);
        bp.UpdatePoses(s);
        Check(bonnet.AngleDeg <= s.MaxAngleDeg + 1e-9 && (bonnet.Pos - bonnet.Rest.Pos).Length <= s.MaxShift + 1e-9, "pose : bornes d'angle et de translation",
            bonnet.AngleDeg.ToString("0.00", Inv) + " deg");
        M3 o = bonnet.Rot * bonnet.Rot.Transposed();
        Check(Math.Abs(o.A00 - 1) + Math.Abs(o.A11 - 1) + Math.Abs(o.A22 - 1) + Math.Abs(o.A01) + Math.Abs(o.A02) + Math.Abs(o.A12) < 1e-9, "pose : matrice orthonormee", null);
        bp.Reset();
        Check(bonnet.Pos.X == bonnet.Rest.Pos.X && bonnet.Pos.Y == bonnet.Rest.Pos.Y && bonnet.AngleDeg == 0, "remise a zero : pose de repos", null);
    }

    private static void ContactChecks()
    {
        V3 half = new V3(0.95, 2.0, 0.7);
        V3 c = Contact.Estimate(new V3(0, -10, 0), 0, 0, half, 0.7, -0.35);
        Check(Math.Abs(c.Y - 2.0) < 1e-9 && Math.Abs(c.X) < 1e-9 && Math.Abs(c.Z + 0.245) < 1e-9, "contact frontal centre, a hauteur de pare-chocs", c.ToString());
        // Choc excentre : l'impulsion horizontale passe a r = (0,6 ; 2,0) ; variation de lacet = (r x J)_z / Iz pour une boite pleine.
        V3 r = new V3(0.6, 2.0, 0), dv = new V3(0, -10, 0);
        double yaw = V3.Cross(r, dv).Z / ((half.X * half.X + half.Y * half.Y) / 3);
        V3 e = Contact.Estimate(dv, yaw, 0, half, 1.0, 0);
        Check((e - r).Length < 1e-9, "contact excentre retrouve par le bras de levier (lacet)", e.ToString());
        V3 side = Contact.Estimate(new V3(8, 0, 0), 0, 0, half, 0.7, -0.35);
        Check(Math.Abs(side.X + 0.95) < 1e-9, "contact lateral cote gauche", side.ToString());
        // Choc frontal mesure au banc E7 : chaque image melange recul, tangage et rebond ; le cumul reste frontal.
        V3 pitchy = Contact.Estimate(new V3(0.27, -2.6 - 1.4 - 5.8 - 1.9, 0), 0.3, 2.5 - 3.0 + 1.4 - 1.4, half, 0.7, -0.35);
        Check(pitchy.Y > 1.9 && Math.Abs(pitchy.X) < 0.3, "choc frontal avec tangage et rebond : contact a l'avant", pitchy.ToString());
        V3 land = Contact.Estimate(new V3(0.5, 0.3, 0), 0, 6, half, 0.7, -0.35);
        Check(Math.Abs(land.Z + 0.7) < 1e-9, "reception de saut : contact sous la caisse", land.ToString());
        V3 axis; double ang;
        M3 m = M3.Between(new V3(0, 1, 0), new V3(0, 1, 1), out axis, out ang);
        V3 got = m * new V3(0, 1, 0);
        Check((got - new V3(0, 1, 1).Normalized()).Length < 1e-12 && Math.Abs(ang - Math.PI / 4) < 1e-12, "rotation minimale entre deux directions", got.ToString());
    }

    private static void PhysicsChecks()
    {
        Check(Physics.ImpulseFrameFactor(1f / 60f) == 2 && Physics.ImpulseFrameFactor(0.0166f) == 2 && Physics.ImpulseFrameFactor(0.01667f) == 1
              && Physics.ImpulseFrameFactor(0.034f) == 1, "impulsion : x2 si GET_FRAME_TIME <= 1/60 s (banc E3b)", null);
        V3 j = Physics.Reaction(new V3(0, 3000, 0), 1200, 1.0, 0.8);
        Check(Math.Abs(j.Length / 1200 - 0.8) < 1e-12 && j.Y < 0, "reaction bornee a MaxCouplingDv et opposee", F(j.Y));
        Check(Physics.Reaction(new V3(0, 30, 0), 1200, 0, 0.8).Length == 0, "couplage coupe a 0", null);
        var s = new Settings();
        // Choc etale mesure au banc E7 (frontal 15 km/h : 4, 2, 1, 1, 1, 2 km/h par image en contact).
        var g = new ImpactGate();
        double[] seq = { 4, 2, 1, 1, 1, 2 };
        double got = 0; int first = -1;
        for (int k = 0; k < seq.Length; k++) { V3 r = g.Feed(new V3(0, -seq[k] / 3.6, 0), true, s); if (r.Length > 0 && first < 0) first = k; got += r.Length * 3.6; }
        Check(first == 1 && Math.Abs(got - 11) < 1e-9, "detection d'un choc etale : confirme a la 2e image, tout le dv rendu", first + " / " + got.ToString("0.0", Inv) + " km/h");
        var g2 = new ImpactGate(); double brake = 0;
        for (int k = 0; k < 60; k++) brake += g2.Feed(new V3(0, -1.3 / 3.6, 0), false, s).Length;
        Check(brake == 0, "freinage a 1 g sans contact : jamais un choc", null);
        var g3 = new ImpactGate(); double scrape = 0;
        for (int k = 0; k < 60; k++) scrape += g3.Feed(new V3(0, (k % 2 == 0 ? 0.5 : -0.5) / 3.6, 0), true, s).Length;
        Check(scrape == 0, "frottement en contact sans perte de vitesse : pas de choc", null);
        // Poussees additives : 50 km/h en 4 images (13, 7, 21, 17 km/h, profil mesure) ~ un seul bloc.
        var one = Car(s); one.Inject(s, new V3(0, -58 / 3.6, 0), V3.Zero);
        var split = Car(s);
        foreach (double k in new double[] { 13, 7, 21, 17 }) { split.Inject(s, new V3(0, -k / 3.6, 0), V3.Zero); split.Advance(s, 1.0 / 25); }
        for (int f = 0; f < 120; f++) { one.Advance(s, 1.0 / 25); split.Advance(s, 1.0 / 25); }
        one.UpdatePoses(s); split.UpdatePoses(s);
        double ratio = P(split, "bumper_f").Shift / Math.Max(1e-9, P(one, "bumper_f").Shift);
        Check(ratio > 0.75 && ratio < 1.25, "choc etale sur 4 images : meme enfoncement qu'en un bloc (25 %)", ratio.ToString("0.00", Inv) + " (" + F(P(split, "bumper_f").Shift) + " m)");
        Check(!Physics.IsImpact(1.0, true, s) && Physics.IsImpact(2.5, true, s) && !Physics.IsImpact(5, false, s), "detection : seuil et drapeau de collision", null);
    }

    private static void IniChecks()
    {
        var s = Ini.Load("[General]\nEnabled = false ; coupe\n[Detection]\nMinImpactKmh = 9.5\n[Body]\nStiffness = 1,5\nMaxShift = 3\n# commentaire\n[Budget]\nMaxAwake=4\n");
        Check(!s.Enabled && s.MinImpactKmh == 9.5 && s.Stiffness == 1.5 && s.MaxShift == 0.8 && s.MaxAwake == 4, "INI : point decimal, virgule toleree, bornes", null);
        var d = Ini.Load("");
        Check(d.Enabled && d.MinImpactKmh == 6 && d.Coupling == 1.0, "INI vide : valeurs par defaut", null);
        string shipped = null;
        try { shipped = System.IO.File.ReadAllText(System.IO.Path.Combine(AppDomain.CurrentDomain.BaseDirectory, @"..\SoftBody.ini")); } catch (Exception) { }
        if (shipped != null)
        {
            var z = Ini.Load(shipped);
            var def = new Settings();
            Check(z.Enabled && z.MinImpactKmh == def.MinImpactKmh && z.InertiaGain == def.InertiaGain && z.MaxAwake == def.MaxAwake && z.Coupling == def.Coupling,
                "SoftBody.ini livre = valeurs par defaut du code", null);
        }
    }

    private static void Cost()
    {
        var s = new Settings();
        var b = Car(s);
        var sw = Stopwatch.StartNew();
        int frames = 0;
        for (int k = 0; k < 20; k++)
        {
            b.Inject(s, new V3(0, -12, 0), V3.Zero);
            for (int f = 0; f < 50; f++) { b.Advance(s, 1.0 / 30); b.UpdatePoses(s); frames++; }
        }
        double us = sw.Elapsed.TotalMilliseconds * 1000 / frames;
        Check(us < 300, "cout solveur : un vehicule eveille a 30 images/s", us.ToString("0", Inv) + " us/image, " + b.L.Nodes + " noeuds, " + b.L.Edges + " liaisons");
    }


    // ----- v2 : cage noeuds-poutres facon BeamNG -----
    private static readonly V3 CMin = new V3(-0.95, -2.0, -0.6), CMax = new V3(0.95, 2.14, 0.85);

    private static Cage Crash2(double kmh, V3 n, Func<V3, bool> fp, double jScale, out double ms)
    {
        var s = new Settings();
        var c = Cage.Build(s.Cage, CMin, CMax, 1200);
        double v = kmh / 3.6;
        c.StartCrash(n, v, fp, 1200 * v * jScale);
        var sw = new Stopwatch(); double tot = 0; int nc = 0;
        for (int f = 0; f < 300 && c.Awake; f++)
        {
            bool cr = c.Crashing; sw.Restart(); c.Advance(1.0 / 30, s);
            if (cr && f > 0) { tot += sw.Elapsed.TotalMilliseconds; nc++; }
        }
        ms = nc > 0 ? tot / nc : 0;
        return c;
    }

    private static void CageChecks()
    {
        var s = new Settings();
        var c0 = Cage.Build(s.Cage, CMin, CMax, 1200);
        double msum = 0; foreach (double m in c0.L.Mass) msum += m;
        Check(c0.L.Nodes == 63 && Math.Abs(msum - 1200) < 1e-6, "cage : 63 noeuds, masse de handling repartie", c0.L.Edges + " poutres, " + c0.L.TA.Length + " tetraedres");
        Func<V3, bool> all = p => true;
        V3 fwd = new V3(0, 1, 0);
        double ms, worst = 0;
        Crash2(40, fwd, all, 1, out ms);   // prechauffage JIT avant la mesure de cout
        double[] v = { 15, 30, 50, 80 };
        double[] cr = new double[v.Length];
        double minVol = 1;
        for (int i = 0; i < v.Length; i++)
        {
            var c = Crash2(v[i], fwd, all, 1, out ms);
            cr[i] = c.FrontCrush(); worst = Math.Max(worst, ms); minVol = Math.Min(minVol, c.MinVolumeRatio());
            Console.WriteLine(string.Format(Inv, "     mur rigide {0,3} km/h : ecrasement avant {1:0.000} m (Campbell {2:0.000}), habitacle endormi={3}", v[i], cr[i], Math.Max(0, (v[i] - 8) / 0.87) / 100, !c.Awake));
        }
        Check(cr[0] < 0.12 && cr[1] > 0.12 && cr[1] < 0.35 && cr[2] > 0.3 && cr[2] < 0.65 && cr[3] > 0.6 && cr[3] < 1.1, "loi de Campbell : 15/30/50/80 km/h dans les fourchettes",
            F(cr[0]) + " / " + F(cr[1]) + " / " + F(cr[2]) + " / " + F(cr[3]));
        Check(cr[0] < cr[1] && cr[1] < cr[2] && cr[2] < cr[3], "ecrasement croissant avec la vitesse", null);
        Check(minVol >= 0.2, "aucune maille retournee (volume signe >= 0,2)", minVol.ToString("0.00", Inv));
        Check(worst < 1.0, "cout du crash virtuel < 1 ms par image (30 images/s)", worst.ToString("0.000", Inv) + " ms");

        var off = Crash2(50, fwd, p => p.X < -0.2, 1, out ms);
        double lfc = -off.Disp(Cage.Id(0, 6, 1)).Y, rfc = -off.Disp(Cage.Id(2, 6, 1)).Y;
        Check(lfc > 2 * rfc && lfc > 0.15, "choc decale 40 % a gauche : l'avant gauche s'ecrase, pas le droit", F(lfc) + " / " + F(rfc));
        var pole = Crash2(50, fwd, p => Math.Abs(p.X) < 0.2, 1, out ms);
        double pc = -pole.Disp(Cage.Id(1, 6, 1)).Y, ps = -pole.Disp(Cage.Id(0, 6, 1)).Y;
        Check(pc > ps + 0.1, "poteau : le centre s'enfonce plus que les cotes (enroulement)", F(pc) + " / " + F(ps));
        // Choc lateral voiture contre voiture : l'autre voiture frappe a hauteur de porte (bande mediane, comme le diront les sondes).
        var side = Crash2(50, new V3(-1, 0, 0), p => p.Y > -0.9 && p.Y < 1.0 && p.Z > CMin.Z + 0.3 * (CMax.Z - CMin.Z) && p.Z < CMin.Z + 0.7 * (CMax.Z - CMin.Z), 1, out ms);
        double li = Math.Max(side.SideIntrusion(-1, 3), side.SideIntrusion(-1, 4)), ri = Math.Max(side.SideIntrusion(1, 3), side.SideIntrusion(1, 4));
        Check(li > 0.08 && ri < 0.3 * li, "lateral 50 km/h : portes gauches enfoncees, cote droit intact", F(li) + " / " + F(ri));
        var back = Crash2(30, new V3(0, -1, 0), all, 1, out ms);
        Check(back.RearCrush() > 0.1 && back.FrontCrush() < 0.03, "arriere 30 km/h : zone arriere ecrasee, avant intact", F(back.RearCrush()) + " / " + F(back.FrontCrush()));
        var half = Crash2(50, fwd, all, 0.5, out ms);
        Check(half.FrontCrush() < 0.7 * cr[2], "impulsion bornee par le dv reel : moitie de dv, ecrasement nettement moindre", F(half.FrontCrush()));

        var done = new HashSet<int>();
        var hard = Crash2(56, fwd, all, 1, out ms);
        var acts = Breakage.Evaluate(hard, done);
        string list = string.Join(",", acts.ConvertAll(x => x.ToString()).ToArray());
        Check(list.Contains("DoorLoose:4") || list.Contains("DoorOff:4"), "56 km/h : le capot saute (serrure)", list);
        Check(!list.Contains("SmashWindow:7") && !list.Contains("Door:5"), "56 km/h frontal : lunette arriere et coffre intacts", null);
        Check(Breakage.Evaluate(hard, done).Count == 0, "chaque casse n'a lieu qu'une fois", null);
        var sideActs = string.Join(",", Breakage.Evaluate(side, new HashSet<int>()).ConvertAll(x => x.ToString()).ToArray());
        Check(sideActs.Contains("SmashWindow:0") && !sideActs.Contains("SmashWindow:1"), "lateral gauche : vitre avant gauche brisee, droite intacte", sideActs);

        // Bosses en boucle fermee : la zone repond a 50 % de la table (gain inconnu), cible 20 cm.
        Check(Math.Abs(DentTable.Depth(DentTable.PFor(0.1)) - 0.1) < 1e-9 && DentTable.PFor(0.3) == 50000, "table E8 : inversion exacte, plafond", null);
        var dp = new DentPoint { Target = 0.2 };
        double depth = 0; int calls = 0;
        for (int k = 0; k < 20; k++)
        {
            double pp = dp.Next(depth, s.DentStep, s.DentMaxCalls);
            if (pp <= 0) break;
            depth += 0.5 * DentTable.Depth(pp); calls++;
        }
        Check(depth > 0.18 && depth < 0.21 && calls <= s.DentMaxCalls, "bosse en boucle fermee : cible atteinte malgre un gain local de 0,5", F(depth) + " m en " + calls + " appels");
        var deaf = new DentPoint { Target = 0.2 };
        int dc = 0;
        for (int k = 0; k < 20; k++) { double pp = deaf.Next(0.0, s.DentStep, s.DentMaxCalls); if (pp <= 0) break; dc++; }
        Check(dc <= 2, "bosse : un point qui ne repond pas est abandonne (pas d'emballement)", dc + " appels");

        // Les os des panneaux suivent la cage (flexbody) : pare-chocs AV recule avec l'avant a 50 km/h.
        var b = Car(s);
        var cg = Crash2(50, fwd, all, 1, out ms);
        b.AttachCage(cg);
        b.FollowCage();
        b.UpdatePoses(s);
        Check(P(b, "bumper_f").Shift > 0.2 && P(b, "boot").Shift < 0.25 * P(b, "bumper_f").Shift, "os : le pare-chocs AV suit l'ecrasement de la cage, le coffre bien moins",
            F(P(b, "bumper_f").Shift) + " / " + F(P(b, "boot").Shift));
    }

    private static int Main()
    {
        PortChecks();
        BodyChecks();
        ContactChecks();
        PhysicsChecks();
        IniChecks();
        CageChecks();
        Cost();
        Console.WriteLine((fails == 0 ? "TESTS_OK " : "TESTS_ECHEC ") + (checks - fails) + "/" + checks);
        return fails == 0 ? 0 : 1;
    }
}
