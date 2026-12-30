// Commandes de base : identification, scene, teleportation, entites, rayons, horloge, rechargement.
using System;
using System.Collections;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Reflection;
using GTA;
using GTA.Math;
using GTA.Native;

namespace RageLab
{
    internal static partial class Tasks
    {
        public static IEnumerable<object> Create(Ctx c)
        {
            switch (c.C.Name)
            {
                case "ping": return Once(c, Ping);
                case "env": return Once(c, Env);
                case "scene": return Once(c, Scene);
                case "wait": return Wait(c);
                case "teleport": return Teleport(c);
                case "spawn": return Spawn(c);
                case "delete": return Once(c, Delete);
                case "entity": return Once(c, EntityState);
                case "rays": return Rays(c);
                case "clock": return Clock(c);
                case "reload": return Once(c, Reload);
                case "shape_schedule": return ShapeSchedule(c);
                case "pose_age": return PoseAge(c);
                case "impulse": return Impulse(c);
                case "stream_range": return StreamRange(c);
                case "bone_pose": return BonePose(c);
                case "softbody_crash": return SoftCrash(c);
                case "deform_probe": return DeformProbe(c);
                case "lidar": return Lidar(c);
                case "hs_crash": return HighSpeedCrash(c);
                case "road_node": return Once(c, RoadNode);
            }
            throw new ArgumentException("unknown command " + c.C.Name);
        }

        private static IEnumerable<object> Once(Ctx c, Action<Ctx> body)
        {
            body(c);
            yield break;
        }

        private static IEnumerable<object> Wait(Ctx c)
        {
            int n = c.I("ticks", 1);
            for (int i = 0; i < n; i++) yield return null;
            c.Result["ticks"] = n;
        }

        internal static Dictionary<string, object> Pose(Entity e)
        {
            var d = new Dictionary<string, object>();
            if (e == null || !e.Exists()) { d["exists"] = false; return d; }
            d["exists"] = true;
            d["handle"] = e.Handle;
            d["model"] = e.Model.Hash;
            d["pos"] = Agent.Vec(e.Position);
            var q = e.Quaternion;
            d["quat"] = new double[] { q.X, q.Y, q.Z, q.W };
            d["rot"] = Agent.Vec(e.Rotation);
            d["vel"] = Agent.Vec(N.Velocity(e.Handle));
            d["rotvel_native"] = Agent.Vec(N.RotVel(e.Handle));
            d["rotvel_world"] = Agent.Vec(e.WorldRotationVelocity);
            d["frozen"] = e.IsPositionFrozen;
            d["gravity"] = e.HasGravity;
            d["static"] = Function.Call<bool>((Hash)N.IS_ENTITY_STATIC, e.Handle);
            d["has_physics"] = Function.Call<bool>((Hash)N.DOES_ENTITY_HAVE_PHYSICS, e.Handle);
            d["lod_dist"] = Function.Call<int>((Hash)N.GET_ENTITY_LOD_DIST, e.Handle);
            Vector3 mn, mx;
            N.Dimensions(e.Model, out mn, out mx);
            d["dim_min"] = Agent.Vec(mn);
            d["dim_max"] = Agent.Vec(mx);
            var v = e as Vehicle;
            if (v != null)
            {
                try { d["mass"] = v.HandlingData.Mass; } catch (Exception ex) { d["mass_error"] = ex.Message; }
            }
            return d;
        }

        private static void Ping(Ctx c)
        {
            c.Result["agent"] = Agent.Version;
            c.Result["shvdn"] = typeof(Script).Assembly.GetName().Version.ToString();
            c.Result["game_version"] = Game.FileVersion.ToString();
            c.Result["frame"] = Game.FrameCount;
            c.Result["game_ms"] = Game.GameTime;
            c.Result["fps"] = Game.FPS;
            c.Result["tick"] = c.A.TickIndex;
            c.Result["player"] = Pose(Game.Player.Character);
            c.Result["heading"] = Game.Player.Character.Heading;
            c.Result["camera"] = Agent.Vec(Function.Call<Vector3>((Hash)N.GET_FINAL_RENDERED_CAM_COORD));
        }

        private static void Env(Ctx c)
        {
            Ping(c);
            var asm = new List<object>();
            foreach (Assembly a in AppDomain.CurrentDomain.GetAssemblies())
            {
                string loc = "";
                try { loc = a.IsDynamic ? "dynamic" : a.Location; } catch (Exception) { }
                asm.Add(a.GetName().Name + "|" + a.GetName().Version + "|" + loc);
            }
            c.Result["assemblies"] = asm;
            c.Result["resolution"] = new int[] { GTA.UI.Screen.Resolution.Width, GTA.UI.Screen.Resolution.Height };
            c.Result["weather"] = World.Weather.ToString();
            c.Result["clock"] = Function.Call<int>(Hash.GET_CLOCK_HOURS) + ":" + Function.Call<int>(Hash.GET_CLOCK_MINUTES);
            c.Result["process"] = Process.GetCurrentProcess().MainModule.FileName;
            c.Result["process_version"] = Process.GetCurrentProcess().MainModule.FileVersionInfo.FileVersion;
            c.Result["clr"] = Environment.Version.ToString();
            c.Result["qpc_hz"] = Stopwatch.Frequency;
        }

        private static void Scene(Ctx c)
        {
            var l = c.A.Lock;
            if (c.Has("lock")) { l.Active = c.B("lock", true); if (!l.Active) l.Release(); }
            l.Population = c.B("population_off", l.Population);
            l.Wanted = c.B("wanted_off", l.Wanted);
            l.PlayerInvincible = c.B("invincible", l.PlayerInvincible);
            if (c.Has("weather"))
                Function.Call((Hash)N.SET_WEATHER_TYPE_NOW_PERSIST, c.S("weather", "EXTRASUNNY"));
            if (c.Has("hour"))
                Function.Call((Hash)N.SET_CLOCK_TIME, c.I("hour", 12), 0, 0);
            if (c.Has("clear_radius"))
            {
                Vector3 at = c.V("clear_at", Game.Player.Character.Position);
                Function.Call((Hash)N.CLEAR_AREA, at.X, at.Y, at.Z, (float)c.D("clear_radius", 100), true, false, false, false);
                foreach (var v in World.GetNearbyVehicles(at, (float)c.D("clear_radius", 100)))
                    if (!c.A.Spawned.Contains(v) && v != Game.Player.Character.CurrentVehicle) { try { v.Delete(); } catch (Exception) { } }
                foreach (var p in World.GetNearbyPeds(at, (float)c.D("clear_radius", 100)))
                    if (p != Game.Player.Character && !c.A.Spawned.Contains(p)) { try { p.Delete(); } catch (Exception) { } }
            }
            if (c.Has("freeze_player")) Game.Player.Character.IsPositionFrozen = c.B("freeze_player", false);
            if (c.Has("player_visible")) Game.Player.Character.IsVisible = c.B("player_visible", true);
            if (c.Has("player_collision"))
                Function.Call((Hash)N.SET_ENTITY_COLLISION, Game.Player.Character.Handle, c.B("player_collision", true), true);
            c.Result["lock"] = l.Active;
            c.Result["weather"] = World.Weather.ToString();
            c.Result["clock"] = Function.Call<int>(Hash.GET_CLOCK_HOURS) + ":" + Function.Call<int>(Hash.GET_CLOCK_MINUTES);
        }

        // Teleportation avec attente de la collision autour du joueur et d'un chargement de scene borne.
        private static IEnumerable<object> Teleport(Ctx c)
        {
            Ped p = Game.Player.Character;
            Vector3 to = c.V("pos", p.Position);
            int timeout = c.I("timeout_ticks", 900);
            bool scene = c.B("load_scene", true);
            if (p.IsInVehicle()) p.Task.WarpOutOfVehicle(p.CurrentVehicle);
            p.IsPositionFrozen = true;
            Function.Call((Hash)N.SET_ENTITY_COORDS, p.Handle, to.X, to.Y, to.Z, false, false, false, false);
            if (c.Has("heading")) p.Heading = (float)c.D("heading", 0);
            if (scene) Function.Call((Hash)N.NEW_LOAD_SCENE_START_SPHERE, to.X, to.Y, to.Z, (float)c.D("scene_radius", 150), 0);
            int t = 0, collisionTick = -1, sceneTick = -1;
            while (t < timeout)
            {
                Function.Call((Hash)N.REQUEST_COLLISION_AT_COORD, to.X, to.Y, to.Z);
                bool col = Function.Call<bool>((Hash)N.HAS_COLLISION_LOADED_AROUND_ENTITY, p.Handle);
                bool sc = !scene || Function.Call<bool>((Hash)N.IS_NEW_LOAD_SCENE_LOADED);
                if (col && collisionTick < 0) collisionTick = t;
                if (sc && sceneTick < 0) sceneTick = t;
                if (col && sc) break;
                ++t;
                yield return null;
            }
            if (scene) Function.Call((Hash)N.NEW_LOAD_SCENE_STOP);
            bool found;
            float gz = N.GroundZ(new Vector3(to.X, to.Y, to.Z + 50f), out found);
            if (c.B("snap_ground", false) && found)
                Function.Call((Hash)N.SET_ENTITY_COORDS, p.Handle, to.X, to.Y, gz + 1.0f, false, false, false, false);
            int settle = c.I("settle_ticks", 30);
            for (int i = 0; i < settle; i++) yield return null;
            p.IsPositionFrozen = c.B("freeze", false);
            c.Result["collision_tick"] = collisionTick;
            c.Result["scene_tick"] = sceneTick;
            c.Result["ground_found"] = found;
            c.Result["ground_z"] = gz;
            c.Result["player"] = Pose(p);
        }

        internal static IEnumerable<object> LoadModel(Model m, int timeout, Ctx c)
        {
            if (!m.IsInCdImage) throw new ArgumentException("model not in cd image: " + m.Hash);
            int t = 0;
            m.Request();
            while (!m.IsLoaded && t < timeout) { m.Request(); ++t; yield return null; }
            if (!m.IsLoaded) throw new TimeoutException("model did not load: " + m.Hash);
            c.Result["model_load_ticks"] = t;
        }

        internal static Model ParseModel(string name)
        {
            long h;
            if (name.StartsWith("0x", StringComparison.OrdinalIgnoreCase) && long.TryParse(name.Substring(2), System.Globalization.NumberStyles.HexNumber, Agent.Inv, out h))
                return new Model(unchecked((int)(uint)h));
            return new Model(name);
        }

        // Cree une entite de laboratoire (prop ou vehicule), suivie et supprimee au nettoyage.
        internal static IEnumerable<object> SpawnEntity(Ctx c, Dictionary<string, object> spec, List<Entity> into)
        {
            string kind = spec.ContainsKey("kind") ? Convert.ToString(spec["kind"], Agent.Inv) : "prop";
            Model m = ParseModel(Convert.ToString(spec["model"], Agent.Inv));
            foreach (var x in LoadModel(m, 600, c)) yield return x;
            Vector3 pos = Ctx.ToVec(spec["pos"]);
            Vector3 rot = spec.ContainsKey("rot") ? Ctx.ToVec(spec["rot"]) : Vector3.Zero;
            Entity e;
            if (kind == "vehicle")
            {
                e = Vehicle.Create(m, pos, rot.Z);
                if (e != null) Function.Call((Hash)N.SET_ENTITY_ROTATION, e.Handle, rot.X, rot.Y, rot.Z, 2, true);
            }
            else
            {
                bool dynamic = !spec.ContainsKey("dynamic") || Convert.ToBoolean(spec["dynamic"], Agent.Inv);
                e = Prop.CreateNoOffset(m, pos, rot, dynamic);
            }
            if (e == null || !e.Exists()) throw new InvalidOperationException("spawn failed for " + spec["model"]);
            e.IsPersistent = true;
            c.A.Spawned.Add(e);
            into.Add(e);
            if (e is Prop && spec.ContainsKey("ground") && Convert.ToBoolean(spec["ground"], Agent.Inv)) Function.Call(Hash.PLACE_OBJECT_ON_GROUND_PROPERLY, e.Handle);
            if (spec.ContainsKey("frozen")) Function.Call((Hash)N.FREEZE_ENTITY_POSITION, e.Handle, Convert.ToBoolean(spec["frozen"], Agent.Inv));
            if (spec.ContainsKey("gravity"))
            {
                bool g = Convert.ToBoolean(spec["gravity"], Agent.Inv);
                if (e is Vehicle) Function.Call((Hash)N.SET_VEHICLE_GRAVITY, e.Handle, g);
                Function.Call((Hash)N.SET_ENTITY_HAS_GRAVITY, e.Handle, g);
            }
            if (spec.ContainsKey("invincible")) Function.Call(Hash.SET_ENTITY_INVINCIBLE, e.Handle, Convert.ToBoolean(spec["invincible"], Agent.Inv));
            if (spec.ContainsKey("lod_dist")) Function.Call((Hash)N.SET_ENTITY_LOD_DIST, e.Handle, Convert.ToInt32(spec["lod_dist"], Agent.Inv));
            m.MarkAsNoLongerNeeded();
        }

        private static IEnumerable<object> Spawn(Ctx c)
        {
            var list = new List<Entity>();
            foreach (var x in SpawnEntity(c, c.Args, list)) yield return x;
            int settle = c.I("settle_ticks", 2);
            for (int i = 0; i < settle; i++) yield return null;
            c.Result["entity"] = Pose(list[0]);
        }

        private static void Delete(Ctx c)
        {
            if (c.Has("handles"))
            {
                int n = 0;
                foreach (object o in c.L("handles"))
                {
                    int h = Convert.ToInt32(o, Agent.Inv);
                    var e = c.A.Spawned.Find(x => x != null && x.Handle == h);
                    if (e != null && e.Exists()) { e.Delete(); n++; }
                    c.A.Spawned.Remove(e);
                }
                c.Result["deleted"] = n;
            }
            else c.Result["deleted"] = c.A.Cleanup();
        }

        private static void EntityState(Ctx c)
        {
            int h = c.I("handle", 0);
            Entity e = h == 0 ? (Entity)Game.Player.Character : Entity.FromHandle(h);
            c.Result["entity"] = Pose(e);
        }

        // Lot de rayons synchrones ou asynchrones. Chaque rayon : {"from":[..],"to":[..],"flags":511}.
        private static IEnumerable<object> Rays(Ctx c)
        {
            IList rays = c.L("rays");
            string mode = c.S("mode", "sync");
            int ignore = c.I("ignore", Game.Player.Character.Handle);
            int options = c.I("options", 7);
            int defFlags = c.I("flags", 511);
            int maxTicks = c.I("max_ticks", 30);
            var outRows = new List<object>();
            var handles = new int[rays.Count];
            var results = new ProbeResult[rays.Count];
            var issueTick = new int[rays.Count];
            var readyTick = new int[rays.Count];
            for (int i = 0; i < rays.Count; i++)
            {
                var r = (Dictionary<string, object>)rays[i];
                Vector3 a = Ctx.ToVec(r["from"]), b = Ctx.ToVec(r["to"]);
                int flags = r.ContainsKey("flags") ? Convert.ToInt32(r["flags"], Agent.Inv) : defFlags;
                issueTick[i] = c.A.TickIndex;
                if (mode == "sync")
                {
                    handles[i] = N.StartSync(a, b, flags, ignore, options);
                    results[i] = handles[i] == 0 ? new ProbeResult() : N.Result(handles[i], true);
                    readyTick[i] = c.A.TickIndex;
                }
                else handles[i] = N.StartAsync(a, b, flags, ignore, options);
            }
            if (mode != "sync")
            {
                var pending = new List<int>();
                for (int i = 0; i < rays.Count; i++) if (handles[i] != 0) pending.Add(i); else readyTick[i] = -1;
                int t = 0;
                while (pending.Count > 0 && t < maxTicks)
                {
                    yield return null;
                    ++t;
                    for (int k = pending.Count - 1; k >= 0; k--)
                    {
                        int i = pending[k];
                        var r = N.Result(handles[i], true);
                        if (r.Status != 1) { results[i] = r; readyTick[i] = c.A.TickIndex; pending.RemoveAt(k); }
                    }
                }
                foreach (int i in pending) { results[i].Status = 1; readyTick[i] = -1; }
            }
            for (int i = 0; i < rays.Count; i++)
            {
                var d = new Dictionary<string, object>();
                d["handle"] = handles[i];
                d["status"] = results[i].Status;
                d["hit"] = results[i].Hit;
                d["pos"] = Agent.Vec(results[i].Pos);
                d["normal"] = Agent.Vec(results[i].Normal);
                d["entity"] = results[i].Entity;
                d["material"] = results[i].Material;
                d["latency_ticks"] = readyTick[i] < 0 ? -1 : readyTick[i] - issueTick[i];
                outRows.Add(d);
            }
            c.Result["results"] = outRows;
        }

        // Horloge : relation tick de script / image RAGE / temps de jeu / horloge de l'hote.
        private static IEnumerable<object> Clock(Ctx c)
        {
            int n = c.I("ticks", 600);
            var w = c.Open("clock.csv", Stamp.Header + ",last_frame_time,fps,native_frame");
            for (int i = 0; i < n; i++)
            {
                var s = c.Now();
                w.Row(s, Game.LastFrameTime, Game.FPS, Function.Call<int>((Hash)N.GET_FRAME_COUNT));
                yield return null;
            }
            c.Result["rows"] = w.Rows;
        }

        // Demande a SHVDN de recharger tous les scripts au prochain tick (commande de console Reload()).
        private static void Reload(Ctx c)
        {
            Type t = null;
            foreach (Assembly a in AppDomain.CurrentDomain.GetAssemblies())
            {
                if (a.GetName().Name != "ScriptHookVDotNet") continue;
                t = a.GetType("ScriptHookVDotNet");
                if (t != null) break;
            }
            if (t == null) throw new InvalidOperationException("ScriptHookVDotNet type not found");
            MethodInfo m = t.GetMethod("Reload", BindingFlags.Static | BindingFlags.Public | BindingFlags.NonPublic);
            if (m == null) throw new InvalidOperationException("Reload() not found");
            Agent.Log("reload requested");
            try { m.Invoke(null, null); }
            catch (TargetInvocationException ex)
            {
                c.Result["invoke_error"] = ex.InnerException == null ? ex.Message : ex.InnerException.GetType().Name + ": " + ex.InnerException.Message;
            }
            c.Result["requested"] = true;
        }
    }
}
