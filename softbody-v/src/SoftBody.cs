// SoftBody V - script ScriptHookVDotNet 3 : carrosserie souple pour GTA V Legacy (mode histoire).
// Chaque choc detecte (variation de vitesse du chassis + drapeau de collision du jeu) est converti par le solveur
// masses-ressorts de SoftBodyRules.cs en deformation plastique et en vibration amortie des panneaux, appliquees par
// pose d'os (EntityBone.PoseMatrix, valide au banc E5). GTA reste proprietaire des collisions et de sa propre deformation.
// Le mod n'inflige aucun degat : il deplace des os et rend au chassis la reaction des panneaux (impulsion bornee).
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Windows.Forms;
using GTA;
using GTA.Math;
using GTA.Native;
using GTA.UI;

namespace SoftBodyV
{
    internal sealed class Track
    {
        public Vehicle Veh;
        public Vector3 V, W;
        public bool Init;
        public readonly ImpactGate Gate = new ImpactGate();
        public V3 EventDv;
        public Vector3 VPrev;          // vitesse deux images avant (avant le choc quand la porte confirme a la 2e image)
        public V3 CrashN;              // direction de l'obstacle (repere vehicule) du choc en cours
    }

    internal sealed class Soft
    {
        public Vehicle Veh;
        public int Handle;
        public Body Body;
        public EntityBone[] Bones;
        public Matrix[] RestM;
        public float Mass, BodyHealth;
        public bool Deformed, WasCrashing;
        public readonly List<DentPoint> Dents = new List<DentPoint>();
        public readonly HashSet<int> Broken = new HashSet<int>();
        public int DentCursor;
        // Sondes asynchrones en vol (lues a l'image suivante, regle mesuree au banc E1) et choc en attente de demarrage.
        public int[] ProbeH;
        public double[] ProbeA, ProbeB;
        public V3 ProbeN, ProbeC, ProbeT1, ProbeT2;
        public double ProbeS1, ProbeS2;
        public Vector3 ProbeVPrev;
        public Track ProbeTrack;
        public int ProbeFrame;
        public double ProbeJ;
        public Track ProbeWait;
    }

    public sealed class SoftBodyScript : Script
    {
        private const string IniPath = @"scripts\SoftBody.ini";
        private const string LogPath = @"scripts\SoftBody.log";
        private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
        private static readonly int[] SkipClasses = { 8, 13, 14, 15, 16, 21 };

        private Settings S = new Settings();
        private bool enabled;
        private readonly Dictionary<int, Track> tracks = new Dictionary<int, Track>();
        private readonly Dictionary<int, Soft> bodies = new Dictionary<int, Soft>();
        private readonly HashSet<int> noPanelModels = new HashSet<int>();
        private readonly List<Soft> scratch = new List<Soft>();
        private readonly List<int> dead = new List<int>();
        private readonly Stopwatch watch = new Stopwatch();
        // Statistiques publiees pour le banc (AppDomain "SoftBody.Stats", tableau reutilise, mis a jour a chaque image) :
        // 0 actif, 1 suivis, 2 corps, 3 eveilles, 4 chocs, 5 cout image ms, 6 cout moyen ms, 7 cout max 10 s ms, 8 ecritures image,
        // 9 reecritures (pose ecrasee par le jeu), 10 impulsions de couplage, 11 image, 12 dernier choc km/h, 13 handle dernier choc,
        // 14 deformation max du dernier vehicule touche (m), 15 x contact, 16 y contact, 17 z contact.
        // 18 crashs virtuels, 19 rayons de sonde, 20 appels de bosse, 21 casses, 22 ecrasement avant / 23 arriere du dernier vehicule (m).
        private readonly double[] stats = new double[24];
        private int frame, nextRefresh, verifyCursor, impacts, overwrites, couplings, writes, lastHandle, cageCrashes, probes, dentCalls, breaks;
        private double costEma, costWindowMax, costLogMax, costLogSum;
        private int costLogN, nextWindow, nextStatsLog;
        private double tDetect, tBodies, tSolve, tCreate;
        private static readonly Queue<string> logQueue = new Queue<string>();
        private static bool logBusy;

        public SoftBodyScript()
        {
            try
            {
                if (File.Exists(LogPath) && new FileInfo(LogPath).Length > 1500000) File.Copy(LogPath, LogPath + ".1", true);
                if (File.Exists(LogPath + ".1") && File.Exists(LogPath) && new FileInfo(LogPath).Length > 1500000) File.Delete(LogPath);
            }
            catch (Exception) { }
            LoadSettings();
            enabled = S.Enabled;
            Warmup();
            AppDomain.CurrentDomain.SetData("SoftBody.Stats", stats);
            Interval = 0;
            Tick += OnTick;
            KeyDown += OnKeyDown;
            Aborted += OnAborted;
            Log(string.Format(Inv, "Demarre v2.0 : {0}, Ctrl+Alt+S pour activer/couper, choc des {1} km/h, rayon {2} m, {3} vehicules suivis, couplage {4}",
                enabled ? "ACTIF" : "coupe", S.MinImpactKmh, S.TrackRadius, S.MaxTracked, S.Coupling));
        }

        // Compile (JIT) au chargement toutes les methodes du mod (sans les executer) et les chemins du solveur, plutot qu'au
        // premier choc (pic de ~10 ms mesure au banc E7 sur le premier choc apres chargement).
        private static void PrepareAll(Type t)
        {
            const System.Reflection.BindingFlags all = System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.Static |
                System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.DeclaredOnly;
            foreach (var m in t.GetMethods(all))
                if (!m.IsAbstract && !m.ContainsGenericParameters) { try { System.Runtime.CompilerServices.RuntimeHelpers.PrepareMethod(m.MethodHandle); } catch (Exception) { } }
            foreach (var c in t.GetConstructors(all)) { try { System.Runtime.CompilerServices.RuntimeHelpers.PrepareMethod(c.MethodHandle); } catch (Exception) { } }
            foreach (var n in t.GetNestedTypes(all)) if (!n.ContainsGenericParameters) PrepareAll(n);
        }

        private void Warmup()
        {
            try
            {
                var w = new Stopwatch(); w.Start();
                foreach (var t in typeof(SoftBodyScript).Assembly.GetTypes()) if (!t.ContainsGenericParameters) PrepareAll(t);
                var specs = Catalog.Default();
                var rests = new List<BoneRest>();
                foreach (var sp in specs) rests.Add(new BoneRest { Name = sp.Bone, Rot = M3.Identity, Pos = new V3(0, 0, 0.3) + sp.Span * -0.5 });
                var b = Body.Build(S, new V3(-0.9, -2, -0.6), new V3(0.9, 2, 0.8), specs, rests);
                var g = new ImpactGate();
                g.Feed(new V3(0, -3, 0), true, S);
                b.Inject(S, new V3(0, -8, 0), new V3(0, 0, 0.1));
                for (int i = 0; i < 3; i++) { b.Advance(S, 1.0 / 30); b.UpdatePoses(S); }
                Physics.Reaction(new V3(0, 1, 0), 1000, 1, 1);
                ToMatrix(M3.Identity, V3.Zero, Matrix.Identity);
                Log(string.Format(Inv, "Prechauffage du solveur : {0:0.0} ms", w.Elapsed.TotalMilliseconds));
            }
            catch (Exception e) { Log("Prechauffage : " + e.Message); }
        }

        private void LoadSettings()
        {
            try { S = File.Exists(IniPath) ? Ini.Load(File.ReadAllText(IniPath)) : new Settings(); }
            catch (Exception e) { S = new Settings(); Log("INI illisible, valeurs par defaut : " + e.Message); }
        }

        private void OnKeyDown(object sender, KeyEventArgs e)
        {
            if (e.KeyCode == Keys.S && e.Control && e.Alt && !e.Shift) SetEnabled(!enabled, true);
        }

        private void SetEnabled(bool on, bool notify)
        {
            if (on == enabled) return;
            enabled = on;
            if (!on) RestoreAll();
            if (notify) Notification.PostTicker(on ? "SoftBody V : carrosserie souple ~g~activee" : "SoftBody V : ~r~coupee~s~ (carrosseries remises a neuf)", true);
            Log(on ? "ACTIVE" : "COUPE");
        }

        private void OnTick(object sender, EventArgs e)
        {
            watch.Restart();
            writes = 0;
            tDetect = tBodies = tSolve = tCreate = 0;
            try
            {
                Requests();
                if (enabled) Step();
            }
            catch (Exception ex) { Log("TICK " + ex.GetType().Name + " " + ex.Message); }
            double ms = watch.Elapsed.TotalMilliseconds;
            if (ms > 4.0 && S.Log)
                Log(string.Format(Inv, "PIC {0:0.0} ms : detection {1:0.0}, creation {2:0.0}, solveur {3:0.0}, corps {4:0.0}, entretien {5:0.0}, suivis {6}",
                    ms, tDetect, tCreate, tSolve, tBodies - tDetect, ms - tBodies, tracks.Count));
            Publish(ms);
        }

        // Commandes du banc d'essai (AppDomain "SoftBody.Request" : on, off, reset, reload).
        private void Requests()
        {
            string req = AppDomain.CurrentDomain.GetData("SoftBody.Request") as string;
            if (req == null) return;
            AppDomain.CurrentDomain.SetData("SoftBody.Request", null);
            if (req == "on") SetEnabled(true, false);
            else if (req == "off") SetEnabled(false, false);
            else if (req == "reset") { RestoreAll(); impacts = 0; overwrites = 0; couplings = 0; costWindowMax = 0; cageCrashes = 0; probes = 0; dentCalls = 0; breaks = 0; }
            else if (req == "reload") { LoadSettings(); RestoreAll(); }
            Log("REQUETE " + req);
        }

        private void Step()
        {
            frame++;
            Ped player = Game.Player.Character;
            if (player == null) return;
            if (warmProbe != 0)
            {
                var o1 = new OutputArgument(); var o2 = new OutputArgument(); var o3 = new OutputArgument(); var o4 = new OutputArgument();
                Function.Call<int>(Hash.GET_SHAPE_TEST_RESULT, warmProbe, o1, o2, o3, o4);
                if (o1.GetResult<bool>()) { }
                warmProbe = 0;
            }
            if (frame >= nextRefresh) { Refresh(player); nextRefresh = frame + 15; }
            float ft = Game.LastFrameTime;
            foreach (var t in tracks.Values)
            {
                Vehicle v = t.Veh;
                Vector3 vel = v.Velocity, w = v.WorldRotationVelocity;
                if (t.Init)
                {
                    Vector3 dv = vel - t.V;
                    bool contact = dv.Length() * 3.6f >= S.MinFrameKmh && v.HasCollided;
                    if (S.Trace && S.Log && dv.Length() * 3.6f >= 5f)
                        Log(string.Format(Inv, "DV {0} {1:0.0} km/h contact={2} porte={3}", v.Handle, dv.Length() * 3.6f, contact, t.Gate.Active));
                    bool was = t.Gate.Active;
                    V3 inj = t.Gate.Feed(new V3(dv.X, dv.Y, dv.Z), contact, S);
                    if (inj.LengthSq > 0 && v.Exists()) Impact(t, new Vector3((float)inj.X, (float)inj.Y, (float)inj.Z), w - t.W, !was);
                    else if (was && !t.Gate.Active) EndEvent(t);
                }
                t.VPrev = t.Init ? t.V : vel;
                t.V = vel; t.W = w; t.Init = true;
            }
            int awake = 0;
            scratch.Clear();
            foreach (var p in bodies.Values) scratch.Add(p);
            tDetect = watch.Elapsed.TotalMilliseconds;
            foreach (var p in scratch) if (p.ProbeH != null && frame > p.ProbeFrame && p.Veh.Exists()) CollectProbes(p);
            foreach (var p in scratch)
                if (p.ProbeWait != null && probeFrame != frame && p.Veh.Exists())
                {
                    var tw = p.ProbeWait;
                    p.ProbeWait = null;
                    probeFrame = frame;
                    IssueProbes(p, p.Veh.Matrix, tw);
                    p.ProbeJ = p.Mass * Math.Max(0, -V3.Dot(tw.EventDv, tw.CrashN)) / (1 + S.Cage.Restitution);
                }
            foreach (var p in scratch)
            {
                if (!p.Body.Awake) continue;
                if (!p.Veh.Exists()) { bodies.Remove(p.Handle); continue; }
                if (awake >= S.MaxAwake) continue;
                awake++;
                Released(p);
                double a0 = watch.Elapsed.TotalMilliseconds;
                V3 gain = V3.Zero;
                if (p.Body.Cage != null)
                {
                    var cg = p.Body.Cage;
                    if (cg.Crashing && p.ProbeTrack != null)
                    {
                        // Borne d'impulsion : variation reelle de vitesse du chassis depuis l'impact (le drapeau de collision peut manquer).
                        Vector3 nw = ToWorldDir(p.Veh.Matrix, cg.L.WallN);
                        double dvTot = Vector3.Dot(p.ProbeVPrev - p.ProbeTrack.V, nw);
                        double j = p.Mass * Math.Max(0, dvTot) / (1 + S.Cage.Restitution);
                        if (j > cg.JLimit) { cg.JLimit = j; cg.Boost(j / p.Mass); }
                    }
                    cg.Advance(ft, S);
                    p.Body.FollowCage();
                    p.Body.Awake = cg.Awake;
                    if (p.WasCrashing && !cg.Crashing) AfterCrash(p);
                    p.WasCrashing = cg.Crashing;
                    if (!cg.Awake) AfterCrash(p);
                }
                else gain = p.Body.Advance(S, ft);
                p.Body.UpdatePoses(S);
                if (!p.Body.Awake && S.Log && S.Trace)
                {
                    var sb = new System.Text.StringBuilder("REPOS " + p.Veh.DisplayName);
                    foreach (var pn in p.Body.Panels)
                        sb.Append(string.Format(Inv, " {0}={1:0.000}m/{2:0.0}d{3}", pn.Spec.Bone, pn.Shift, pn.AngleDeg, pn.Released ? "(jeu)" : ""));
                    Log(sb.ToString());
                }
                tSolve += watch.Elapsed.TotalMilliseconds - a0;
                if (p.Body.Cage == null) Couple(p, gain, ft);
                p.Deformed = true;
                Write(p);
            }
            stats[3] = awake;
            if (S.Dents) DentWork();
            tBodies = watch.Elapsed.TotalMilliseconds;
            if (scratch.Count > 0 && frame % 5 == 0) Maintain(scratch[verifyCursor++ % scratch.Count]);
        }

        // Vehicules suivis : celui du joueur d'abord, puis les plus proches (voitures, utilitaires ; ni motos, ni bateaux, ni aeronefs).
        private void Refresh(Ped player)
        {
            Vector3 pp = player.Position;
            var keep = new List<Vehicle>();
            Vehicle mine = player.CurrentVehicle;
            if (Eligible(mine)) keep.Add(mine);
            if (S.NpcVehicles)
            {
                Vehicle[] near = World.GetNearbyVehicles(pp, (float)S.TrackRadius);
                Array.Sort(near, (a, b) => pp.DistanceToSquared(a.Position).CompareTo(pp.DistanceToSquared(b.Position)));
                foreach (var v in near)
                {
                    if (keep.Count >= S.MaxTracked) break;
                    if (mine != null && v.Handle == mine.Handle) continue;
                    if (Eligible(v)) keep.Add(v);
                }
            }
            if (!gameWarm && keep.Count > 0) WarmGame(keep[0]);
            var next = new Dictionary<int, Track>();
            foreach (var v in keep)
            {
                Track t;
                if (!tracks.TryGetValue(v.Handle, out t)) t = new Track { Veh = v };
                next[v.Handle] = t;
            }
            tracks.Clear();
            foreach (var kv in next) tracks[kv.Key] = kv.Value;
            // Corps de vehicules disparus : on les oublie (le jeu a supprime l'instance et ses poses).
            dead.Clear();
            foreach (var kv in bodies) if (!kv.Value.Veh.Exists()) dead.Add(kv.Key);
            foreach (int h in dead) bodies.Remove(h);
        }

        // Premier vehicule suivi : creation a blanc d'un corps (lecture seule) et reecriture de sa pose actuelle, pour compiler
        // ces chemins hors d'un choc (sinon ~30 ms au premier choc apres chargement, mesure au banc).
        private bool gameWarm;
        private int warmProbe, probeFrame = -1;
        private void WarmGame(Vehicle v)
        {
            gameWarm = true;
            try
            {
                var w = new Stopwatch(); w.Start();
                Soft p = Create(v);
                if (p != null) { Released(p); Write(p); }
                if (v.HasCollided) { }
                Local(v.Matrix, v.WorldRotationVelocity);
                // Premiers appels des natives du couplage et de l'entretien (resolution du gestionnaire natif) : force nulle, sans effet.
                if (v.BodyHealth < -1e9f) { }
                Function.Call(Hash.APPLY_FORCE_TO_ENTITY, v, 1, 0f, 0f, 0f, 0f, 0f, 0f, 0, false, true, false, false, true);
                // Natives des bosses et des casses : degat nul, lecture, test de porte (sans effet).
                Function.Call(Hash.SET_VEHICLE_DAMAGE, v, 0f, 0f, 0f, 0f, 0f, true);
                Function.Call<Vector3>(Hash.GET_VEHICLE_DEFORMATION_AT_POS, v, 0f, 0f, 0f);
                Function.Call<bool>(Hash.GET_IS_DOOR_VALID, v, 0);
                Function.Call<int>(Hash.GET_ENTITY_TYPE, v);
                Vector3 vp = v.Position;
                warmProbe = Function.Call<int>(Hash.START_SHAPE_TEST_LOS_PROBE, vp.X, vp.Y, vp.Z + 3f, vp.X, vp.Y, vp.Z + 4f, 1, v.Handle, 7);
                Log(string.Format(Inv, "Prechauffage jeu : {0:0.0} ms sur {1}", w.Elapsed.TotalMilliseconds, v.DisplayName));
            }
            catch (Exception e) { Log("Prechauffage jeu : " + e.Message); }
        }

        private bool Eligible(Vehicle v)
        {
            if (v == null || !v.Exists()) return false;
            if (noPanelModels.Contains(v.Model.Hash)) return false;
            if (tracks.ContainsKey(v.Handle)) return true;
            int cls = Function.Call<int>(Hash.GET_VEHICLE_CLASS, v);
            if (Array.IndexOf(SkipClasses, cls) >= 0) { noPanelModels.Add(v.Model.Hash); return false; }
            return true;
        }

        private void Impact(Track t, Vector3 dv, Vector3 dw, bool start)
        {
            Vehicle v = t.Veh;
            Soft p;
            if (!bodies.TryGetValue(v.Handle, out p))
            {
                double c0 = watch.Elapsed.TotalMilliseconds;
                p = Create(v);
                tCreate += watch.Elapsed.TotalMilliseconds - c0;
                if (p == null) return;
                bodies[v.Handle] = p;
            }
            Matrix m = v.Matrix;
            V3 dvl = Local(m, dv), dwl = Local(m, dw);
            if (p.Body.Cage != null) CageImpact(t, p, m, dvl, start);
            else p.Body.Inject(S, dvl, dwl, start);
            if (S.Log && S.Trace)
                Log(string.Format(Inv, "INJ {0} dv={1} dw={2} contact={3}", v.DisplayName, dvl, dwl, p.Body.LastContact));
            if (start) { impacts++; t.EventDv = V3.Zero; }
            t.EventDv = t.EventDv + dvl;
            lastHandle = v.Handle;
            stats[12] = t.EventDv.Length * 3.6;
            stats[13] = v.Handle;
            stats[15] = p.Body.LastContact.X; stats[16] = p.Body.LastContact.Y; stats[17] = p.Body.LastContact.Z;
        }

        // v2 : debut de choc -> sondes d'empreinte et crash virtuel de la cage ; images suivantes -> borne d'impulsion mise a jour.
        private void CageImpact(Track t, Soft p, Matrix m, V3 dvl, bool start)
        {
            var cage = p.Body.Cage;
            double e = S.Cage.Restitution;
            V3 ev = t.EventDv + dvl;   // cumul de l'evenement, image courante comprise
            if (start)
            {
                bool upright = m.M33 > 0.5f;
                V3 dir = upright ? new V3(-ev.X, -ev.Y, 0) : -ev;
                if (dir.Length < 0.3) return;   // choc vertical d'une voiture a l'endroit : suspension, pas de carrosserie
                t.CrashN = dir.Normalized();
                // La reserve asynchrone compte 10 requetes en vol (banc E1) : un seul vehicule sonde par image, les autres attendent.
                if (probeFrame == frame) { p.ProbeWait = t; p.Body.Awake = true; return; }
                probeFrame = frame;
                IssueProbes(p, m, t);
                p.ProbeJ = p.Mass * Math.Max(0, -V3.Dot(ev, t.CrashN)) / (1 + e);
                p.Body.Awake = true;
                return;
            }
            else if (cage.Crashing)
            {
                cage.JLimit = p.Mass * Math.Max(0, -V3.Dot(ev, t.CrashN)) / (1 + e);
                cage.Boost(cage.JLimit / p.Mass);
            }
            else if (p.ProbeH != null) p.ProbeJ = Math.Max(p.ProbeJ, p.Mass * Math.Max(0, -V3.Dot(ev, t.CrashN)) / (1 + e));
            p.Body.Awake = true;
        }

        // Sondes d'empreinte : 3 x 3 rayons asynchrones lances depuis la face heurtee vers l'obstacle (au plus 9 en vol : la
        // reserve en compte 10, banc E1). Ils sont lus a l'image suivante, ou le crash virtuel demarre avec l'empreinte.
        private void IssueProbes(Soft p, Matrix m, Track t)
        {
            var cage = p.Body.Cage;
            V3 n = t.CrashN;
            V3 c = (cage.Min + cage.Max) * 0.5, h = (cage.Max - cage.Min) * 0.5;
            V3 t1 = Math.Abs(n.Z) > 0.7 ? new V3(1, 0, 0) : V3.Cross(new V3(0, 0, 1), n).Normalized();
            V3 t2 = V3.Cross(n, t1).Normalized();
            double reach = Math.Abs(n.X) * h.X + Math.Abs(n.Y) * h.Y + Math.Abs(n.Z) * h.Z;
            double ext1 = Math.Abs(t1.X) * h.X + Math.Abs(t1.Y) * h.Y + Math.Abs(t1.Z) * h.Z;
            double ext2 = Math.Abs(t2.X) * h.X + Math.Abs(t2.Y) * h.Y + Math.Abs(t2.Z) * h.Z;
            p.ProbeH = new int[9]; p.ProbeA = new double[9]; p.ProbeB = new double[9];
            Vector3 pos = new Vector3(m.M41, m.M42, m.M43);
            for (int k = 0; k < 9; k++)
            {
                double a = ext1 * (-0.7 + 0.7 * (k % 3)), b = ext2 * (-0.6 + 0.6 * (k / 3));
                V3 basePt = c + t1 * a + t2 * b + n * (reach - 0.3);
                Vector3 from = ToWorldDir(m, basePt) + pos, to = ToWorldDir(m, basePt + n * 1.8) + pos;
                p.ProbeH[k] = Function.Call<int>(Hash.START_SHAPE_TEST_LOS_PROBE, from.X, from.Y, from.Z, to.X, to.Y, to.Z, 31, p.Veh.Handle, 7);
                p.ProbeA[k] = a; p.ProbeB[k] = b;
                probes++;
            }
            p.ProbeN = n; p.ProbeC = c; p.ProbeT1 = t1; p.ProbeT2 = t2;
            p.ProbeS1 = ext1 * 0.35 + 0.05; p.ProbeS2 = ext2 * 0.3 + 0.05;
            p.ProbeVPrev = t.VPrev; p.ProbeTrack = t; p.ProbeFrame = frame;
        }

        private void CollectProbes(Soft p)
        {
            var la = new List<double>(); var lb = new List<double>();
            var count = new Dictionary<int, int>();
            for (int k = 0; k < p.ProbeH.Length; k++)
            {
                if (p.ProbeH[k] == 0) continue;
                var hit = new OutputArgument(); var end = new OutputArgument(); var nor = new OutputArgument(); var ent = new OutputArgument();
                int status = Function.Call<int>(Hash.GET_SHAPE_TEST_RESULT, p.ProbeH[k], hit, end, nor, ent);
                if (status != 2 || !hit.GetResult<bool>()) continue;
                la.Add(p.ProbeA[k]); lb.Add(p.ProbeB[k]);
                int eh = ent.GetResult<int>();
                int cnt; count.TryGetValue(eh, out cnt); count[eh] = cnt + 1;
            }
            p.ProbeH = null;
            double massO = double.PositiveInfinity; Vector3 velO = Vector3.Zero;
            // Obstacle : un vehicule ou un pieton touche prime sur le decor (entite 0).
            int best = 0, bestN = -1;
            foreach (var kv in count) if (kv.Key != 0 && kv.Value > bestN) { best = kv.Key; bestN = kv.Value; }
            if (best != 0 && Function.Call<bool>(Hash.DOES_ENTITY_EXIST, best))
            {
                int type = Function.Call<int>(Hash.GET_ENTITY_TYPE, best);
                velO = Function.Call<Vector3>(Hash.GET_ENTITY_VELOCITY, best);
                if (type == 1) massO = 80;
                else if (type == 2)
                {
                    massO = 1500;
                    Track ot;
                    if (tracks.TryGetValue(best, out ot) && ot.Init) velO = ot.VPrev;
                    try { var ov = (Vehicle)Entity.FromHandle(best); if (ov != null && ov.HandlingData.Mass > 50f) massO = ov.HandlingData.Mass; } catch (Exception) { }
                }
            }
            Func<V3, bool> fp;
            if (la.Count == 0) fp = delegate (V3 q) { return true; };
            else
            {
                double[] aa = la.ToArray(), bb = lb.ToArray();
                V3 cc = p.ProbeC, t1 = p.ProbeT1, t2 = p.ProbeT2;
                double s1 = p.ProbeS1, s2 = p.ProbeS2;
                fp = delegate (V3 q)
                {
                    double qa = V3.Dot(q - cc, t1), qb = V3.Dot(q - cc, t2);
                    for (int k = 0; k < aa.Length; k++) if (Math.Abs(qa - aa[k]) <= s1 && Math.Abs(qb - bb[k]) <= s2) return true;
                    return false;
                };
            }
            var t = p.ProbeTrack;
            double e = S.Cage.Restitution;
            Matrix m = p.Veh.Matrix;
            Vector3 nw = ToWorldDir(m, p.ProbeN);
            double vrel = Vector3.Dot(p.ProbeVPrev - velO, nw);
            double jl = Math.Max(p.ProbeJ, p.Mass * Math.Max(0, -V3.Dot(t.EventDv, p.ProbeN)) / (1 + e));
            if (vrel < 0.5) vrel = jl / p.Mass * (1 + e);
            double veq = double.IsInfinity(massO) ? vrel : vrel * massO / (p.Mass + massO);
            // Choc plastique : energie absorbee par ce vehicule = 1/2 M dv^2 ; son propre dv (sans rebond) borne la vitesse equivalente par dessous.
            veq = Math.Max(veq, jl / p.Mass);
            p.Body.Cage.StartCrash(p.ProbeN, veq, fp, jl);
            p.WasCrashing = true;
            cageCrashes++;
            if (S.Log && S.Trace)
                Log(string.Format(Inv, "CAGE {0} n={1} vrel={2:0.0} m/s veq={3:0.0} masse_obstacle={4:0} touches={5}/9 J={6:0}", p.Veh.DisplayName, p.ProbeN, vrel, veq, massO, la.Count, p.Body.Cage.JLimit));
        }

        private static Vector3 ToWorldDir(Matrix m, V3 l)
        {
            return new Vector3(m.M11, m.M12, m.M13) * (float)l.X + new Vector3(m.M21, m.M22, m.M23) * (float)l.Y + new Vector3(m.M31, m.M32, m.M33) * (float)l.Z;
        }

        // Fin d'un choc (plus de contact) : une ligne de journal par choc, avec le dv cumule.
        private void EndEvent(Track t)
        {
            Vehicle v = t.Veh;
            double kmh = t.EventDv.Length * 3.6;
            Soft p;
            bool mine = Game.Player.Character.CurrentVehicle != null && Game.Player.Character.CurrentVehicle.Handle == v.Handle;
            if (S.Log && (mine || kmh >= 25) && bodies.TryGetValue(v.Handle, out p))
                Log(string.Format(Inv, "CHOC {0} {1} dv={2:0} km/h local=({3:0.0};{4:0.0};{5:0.0}) contact={6} panneaux={7}",
                    mine ? "JOUEUR" : "pnj", v.DisplayName, kmh, t.EventDv.X, t.EventDv.Y, t.EventDv.Z, p.Body.LastContact, p.Body.Panels.Count));
            t.EventDv = V3.Zero;
        }

        private Soft Create(Vehicle v)
        {
            if (bodies.Count >= S.MaxBodies && !Evict()) return null;
            var a = new OutputArgument();
            var b = new OutputArgument();
            Function.Call(Hash.GET_MODEL_DIMENSIONS, v.Model.Hash, a, b);
            Vector3 mn = a.GetResult<Vector3>(), mx = b.GetResult<Vector3>();
            var specs = new List<PanelSpec>();
            var rests = new List<BoneRest>();
            var bones = new List<EntityBone>();
            var restM = new List<Matrix>();
            bool any = false;
            foreach (var sp in Catalog.Default())
            {
                if (!v.Bones.Contains(sp.Bone)) continue;
                EntityBone bone = v.Bones[sp.Bone];
                if (bone == null || !bone.IsValid) continue;
                any = true;
                if (IsReleased(v, sp)) continue;   // porte ouverte ou piece arrachee : pose de repos non fiable
                Matrix pm = bone.PoseMatrix;
                specs.Add(sp);
                rests.Add(new BoneRest { Name = sp.Bone, Rot = RotOf(pm), Pos = new V3(pm.M41, pm.M42, pm.M43) });
                bones.Add(bone);
                restM.Add(pm);
            }
            if (!any) { noPanelModels.Add(v.Model.Hash); return null; }
            if (specs.Count == 0) return null;
            float mass = 1500f;
            try { HandlingData hd = v.HandlingData; if (hd != null && hd.IsValid && hd.Mass > 50f) mass = hd.Mass; } catch (Exception) { }
            var body = Body.Build(S, new V3(mn.X, mn.Y, mn.Z), new V3(mx.X, mx.Y, mx.Z), specs, rests);
            if (S.Cage.Enabled) body.AttachCage(Cage.Build(S.Cage, new V3(mn.X, mn.Y, mn.Z), new V3(mx.X, mx.Y, mx.Z), mass));
            return new Soft { Veh = v, Handle = v.Handle, Body = body, Bones = bones.ToArray(), RestM = restM.ToArray(), Mass = mass, BodyHealth = v.BodyHealth };
        }

        // Budget : libere le corps endormi le plus eloigne du joueur (sa carrosserie est remise a neuf).
        private bool Evict()
        {
            Vector3 pp = Game.Player.Character.Position;
            Soft worst = null;
            float far = -1;
            foreach (var p in bodies.Values)
            {
                if (p.Body.Awake) continue;
                float d = p.Veh.Exists() ? pp.DistanceToSquared(p.Veh.Position) : float.MaxValue;
                if (d > far) { far = d; worst = p; }
            }
            if (worst == null) return false;
            Restore(worst);
            bodies.Remove(worst.Handle);
            return true;
        }

        // Fin du crash virtuel (et mise en sommeil) : casses facon BeamNG puis cibles des bosses de tole.
        private void AfterCrash(Soft p)
        {
            var cage = p.Body.Cage;
            if (S.Breakage)
                foreach (var act in Breakage.Evaluate(cage, p.Broken))
                {
                    if (act.Kind == BreakKind.SmashWindow) Function.Call(Hash.SMASH_VEHICLE_WINDOW, p.Veh, act.Index);
                    else if (!Function.Call<bool>(Hash.GET_IS_DOOR_VALID, p.Veh, act.Index)) continue;
                    else if (act.Kind == BreakKind.DoorLoose) Function.Call(Hash.SET_VEHICLE_DOOR_OPEN, p.Veh, act.Index, true, false);
                    else Function.Call(Hash.SET_VEHICLE_DOOR_BROKEN, p.Veh, act.Index, false);
                    breaks++;
                    if (S.Log) Log("CASSE " + p.Veh.DisplayName + " " + act);
                }
            if (!S.Dents) return;
            var keep = new Dictionary<int, DentPoint>();
            foreach (var d in p.Dents) keep[d.Node] = d;
            p.Dents.Clear();
            for (int i = 0; i < cage.L.Nodes; i++)
            {
                if (cage.Normal[i].LengthSq < 0.5 || cage.Normal[i].Z < -0.6) continue;
                double depth = cage.Inward(i);
                if (depth < S.DentMin) continue;
                DentPoint dp;
                if (!keep.TryGetValue(i, out dp)) dp = new DentPoint { Node = i, At = cage.Rest[i], Probe = cage.Rest[i], Inward = -cage.Normal[i] };
                dp.Target = depth * S.DentScale; dp.Done = false;
                p.Dents.Add(dp);
            }
            if (S.Log && S.Trace)
                Log(string.Format(Inv, "BOSSES {0} cibles={1} avant={2:0.00} arriere={3:0.00} toit={4:0.00}", p.Veh.DisplayName, p.Dents.Count, cage.FrontCrush(), cage.RearCrush(), cage.RoofCrush()));
        }

        // Bosses en boucle fermee, budget d'appels par image : lecture GET_VEHICLE_DEFORMATION_AT_POS, complement par SET_VEHICLE_DAMAGE.
        private void DentWork()
        {
            int budget = S.DentCallsPerFrame;
            var called = new List<V3>();
            foreach (var p in scratch)
            {
                if (budget <= 0) break;
                if (p.Dents.Count == 0 || !p.Veh.Exists()) continue;
                called.Clear();
                for (int q = 0; q < p.Dents.Count && budget > 0; q++)
                {
                    var d = p.Dents[(p.DentCursor + q) % p.Dents.Count];
                    if (d.Done) continue;
                    // Une seule bosse par zone et par image : des bosses voisines lancees ensemble s'additionneraient.
                    bool near = false;
                    foreach (var c in called) if ((c - d.At).Length < 0.7) { near = true; break; }
                    if (near) continue;
                    Vector3 def = Function.Call<Vector3>(Hash.GET_VEHICLE_DEFORMATION_AT_POS, p.Veh, (float)d.Probe.X, (float)d.Probe.Y, (float)d.Probe.Z);
                    double meas = def.Length();   // norme : la tole ne se deforme pas toujours selon la normale de la boite
                    double pp = d.Next(meas, S.DentStep, S.DentMaxCalls);
                    budget--;
                    if (pp <= 0) continue;
                    Function.Call(Hash.SET_VEHICLE_DAMAGE, p.Veh, (float)d.At.X, (float)d.At.Y, (float)d.At.Z, (float)(pp / S.DentRadius), (float)S.DentRadius, true);
                    called.Add(d.At);
                    dentCalls++;
                    budget--;
                }
                p.DentCursor++;
                bool all = true;
                foreach (var d in p.Dents) if (!d.Done) { all = false; break; }
                if (all) p.Dents.Clear();
            }
        }

        private static bool IsReleased(Vehicle v, PanelSpec sp)
        {
            if (sp.Door >= 0)
            {
                if (Function.Call<bool>(Hash.IS_VEHICLE_DOOR_DAMAGED, v, sp.Door)) return true;
                return Function.Call<float>(Hash.GET_VEHICLE_DOOR_ANGLE_RATIO, v, sp.Door) > 0.01f;
            }
            if (sp.Bumper >= 0) return Function.Call<bool>(Hash.IS_VEHICLE_BUMPER_BROKEN_OFF, v, sp.Bumper == 1);
            return false;
        }

        private static void Released(Soft p)
        {
            foreach (var pn in p.Body.Panels) pn.Released = pn.GameDriven || IsReleased(p.Veh, pn.Spec);
        }

        private void Write(Soft p)
        {
            for (int i = 0; i < p.Bones.Length; i++)
            {
                var pn = p.Body.Panels[i];
                if (pn.Released) continue;
                p.Bones[i].PoseMatrix = ToMatrix(pn.Rot, pn.Pos, p.RestM[i]);
                writes++;
            }
        }

        // Entretien d'un corps par image (tourniquet) : reparation detectee, porte refermee, pose ecrasee par le jeu.
        private void Maintain(Soft p)
        {
            if (!p.Veh.Exists()) { bodies.Remove(p.Handle); return; }
            float bh = p.Veh.BodyHealth;
            if (bh > p.BodyHealth + 50f)
            {
                Restore(p);
                p.Body.Reset();
                p.Deformed = false;
                foreach (var pn in p.Body.Panels) { pn.GameDriven = false; pn.Overwrites = 0; }
                if (p.Body.Cage != null) p.Body.Cage.Reset();
                p.Dents.Clear(); p.Broken.Clear();
                if (S.Log) Log("REPARE " + p.Veh.DisplayName + " : carrosserie souple remise a neuf");
            }
            p.BodyHealth = bh;
            if (p.Body.Awake || !p.Deformed) return;
            Released(p);
            // Pose ecrasee par le jeu (piece endommagee qu'il anime lui-meme) : reecrite une fois, puis rendue au jeu.
            for (int i = 0; i < p.Bones.Length; i++)
            {
                var pn = p.Body.Panels[i];
                if (pn.Released) continue;
                Matrix cur = p.Bones[i].PoseMatrix;
                double d = Math.Abs(cur.M41 - pn.Pos.X) + Math.Abs(cur.M42 - pn.Pos.Y) + Math.Abs(cur.M43 - pn.Pos.Z);
                V3 c1 = pn.Rot.Col(1);
                d += Math.Abs(cur.M21 - c1.X) + Math.Abs(cur.M22 - c1.Y) + Math.Abs(cur.M23 - c1.Z);
                if (d <= 0.003) continue;
                overwrites++;
                pn.Overwrites++;
                if (pn.Overwrites >= 2)
                {
                    pn.GameDriven = true;
                    pn.Released = true;
                    if (S.Log) Log(string.Format(Inv, "OS RENDU AU JEU {0} {1} (pose ecrasee {2} fois, ecart {3:0.000})", p.Veh.DisplayName, pn.Spec.Bone, pn.Overwrites, d));
                }
                else
                {
                    p.Bones[i].PoseMatrix = ToMatrix(pn.Rot, pn.Pos, p.RestM[i]);
                    writes++;
                }
            }
        }

        // Reaction des panneaux sur le chassis : impulsion native type 1 (dv = J/m, masse de handling), x2 si l'image dure <= 1/60 s.
        private void Couple(Soft p, V3 gain, float ft)
        {
            if (S.Coupling <= 0) return;
            V3 j = Physics.Reaction(gain, p.Mass, S.Coupling, S.MaxCouplingDv);
            if (j.Length / p.Mass < 0.01) return;
            Matrix m = p.Veh.Matrix;
            double f = Physics.ImpulseFrameFactor(ft);
            Vector3 jw = (new Vector3(m.M11, m.M12, m.M13) * (float)j.X + new Vector3(m.M21, m.M22, m.M23) * (float)j.Y + new Vector3(m.M31, m.M32, m.M33) * (float)j.Z) * (float)f;
            V3 at = p.Body.LastGainPoint;
            Function.Call(Hash.APPLY_FORCE_TO_ENTITY, p.Veh, 1, jw.X, jw.Y, jw.Z, (float)at.X, (float)at.Y, (float)at.Z, 0, false, true, false, false, true);
            couplings++;
        }

        private void Restore(Soft p)
        {
            if (!p.Veh.Exists()) return;
            for (int i = 0; i < p.Bones.Length; i++)
            {
                if (IsReleased(p.Veh, p.Body.Panels[i].Spec)) continue;
                p.Bones[i].PoseMatrix = p.RestM[i];
            }
        }

        private void RestoreAll()
        {
            foreach (var p in bodies.Values) { try { Restore(p); } catch (Exception) { } }
            bodies.Clear();
            tracks.Clear();
        }

        private void Publish(double ms)
        {
            if (frame >= nextWindow) { costWindowMax = 0; nextWindow = frame + 300; }
            costEma = costEma <= 0 ? ms : costEma + (ms - costEma) * 0.05;
            costWindowMax = Math.Max(costWindowMax, ms);
            costLogMax = Math.Max(costLogMax, ms);
            costLogSum += ms; costLogN++;
            stats[0] = enabled ? 1 : 0;
            // Autorite sur la tole : quand la cage creuse les bosses, RealCrashV ne creuse pas les siennes (pas de cumul).
            AppDomain.CurrentDomain.SetData("SoftBody.DentAuthority", enabled && S.Cage.Enabled && S.Dents);
            stats[1] = tracks.Count;
            stats[2] = bodies.Count;
            stats[4] = impacts;
            stats[5] = ms;
            stats[6] = costEma;
            stats[7] = costWindowMax;
            stats[8] = writes;
            stats[9] = overwrites;
            stats[10] = couplings;
            stats[11] = frame;
            Soft last;
            if (lastHandle != 0 && bodies.TryGetValue(lastHandle, out last))
            {
                stats[14] = last.Body.MaxShift();
                if (last.Body.Cage != null) { stats[22] = last.Body.Cage.FrontCrush(); stats[23] = last.Body.Cage.RearCrush(); }
            }
            stats[18] = cageCrashes; stats[19] = probes; stats[20] = dentCalls; stats[21] = breaks;
            if (enabled && S.Log && frame >= nextStatsLog)
            {
                if (nextStatsLog > 0)
                    Log(string.Format(Inv, "STATS suivis={0} corps={1} chocs={2} cout moy={3:0.000} ms max={4:0.000} ms reecritures={5} couplages={6}",
                        tracks.Count, bodies.Count, impacts, costLogSum / Math.Max(1, costLogN), costLogMax, overwrites, couplings));
                nextStatsLog = frame + 1800;
                costLogMax = 0; costLogSum = 0; costLogN = 0;
            }
        }

        private void OnAborted(object sender, EventArgs e)
        {
            try { RestoreAll(); } catch (Exception) { }
            AppDomain.CurrentDomain.SetData("SoftBody.DentAuthority", false);
            Log("Arrete : carrosseries remises a neuf");
        }

        private static V3 Local(Matrix m, Vector3 v)
        {
            return new V3(v.X * m.M11 + v.Y * m.M12 + v.Z * m.M13, v.X * m.M21 + v.Y * m.M22 + v.Z * m.M23, v.X * m.M31 + v.Y * m.M32 + v.Z * m.M33);
        }

        private static M3 RotOf(Matrix m)
        {
            return M3.FromCols(new V3(m.M11, m.M12, m.M13), new V3(m.M21, m.M22, m.M23), new V3(m.M31, m.M32, m.M33));
        }

        private static Matrix ToMatrix(M3 r, V3 p, Matrix rest)
        {
            Matrix m = rest;
            V3 x = r.Col(0), y = r.Col(1), z = r.Col(2);
            m.M11 = (float)x.X; m.M12 = (float)x.Y; m.M13 = (float)x.Z;
            m.M21 = (float)y.X; m.M22 = (float)y.Y; m.M23 = (float)y.Z;
            m.M31 = (float)z.X; m.M32 = (float)z.Y; m.M33 = (float)z.Z;
            m.M41 = (float)p.X; m.M42 = (float)p.Y; m.M43 = (float)p.Z;
            return m;
        }

        // Journal asynchrone : l'ecriture disque (analysee par l'antivirus) ne bloque jamais l'image du jeu.
        private static void Log(string line)
        {
            lock (logQueue)
            {
                logQueue.Enqueue(DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss", Inv) + " " + line + Environment.NewLine);
                if (logBusy) return;
                logBusy = true;
            }
            System.Threading.ThreadPool.QueueUserWorkItem(FlushLog);
        }

        private static void FlushLog(object unused)
        {
            while (true)
            {
                string text;
                lock (logQueue)
                {
                    if (logQueue.Count == 0) { logBusy = false; return; }
                    var sb = new System.Text.StringBuilder();
                    while (logQueue.Count > 0) sb.Append(logQueue.Dequeue());
                    text = sb.ToString();
                }
                try { File.AppendAllText(LogPath, text); } catch (Exception) { }
            }
        }
    }
}
