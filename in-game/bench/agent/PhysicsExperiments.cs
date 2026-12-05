// Experiences physiques : reponse a l'impulsion native, portee de la collision chargee, pose d'os par instance.
using System;
using System.Collections;
using System.Collections.Generic;
using GTA;
using GTA.Math;
using GTA.Native;

namespace RageLab
{
    internal static partial class Tasks
    {
        // Corps libre (gravite coupee) remis au repos avant chaque impulsion ; journal par tick avant et apres l'appel natif.
        private static IEnumerable<object> Impulse(Ctx c)
        {
            var spec = (Dictionary<string, object>)c.Args["target"];
            var owned = new List<Entity>();
            foreach (var x in SpawnEntity(c, spec, owned)) yield return x;
            Entity e = owned[0];
            c.Owned.AddRange(owned);
            Function.Call((Hash)N.FREEZE_ENTITY_POSITION, e.Handle, false);
            Function.Call((Hash)N.SET_ENTITY_HAS_GRAVITY, e.Handle, false);
            if (e is Vehicle) Function.Call((Hash)N.SET_VEHICLE_GRAVITY, e.Handle, false);
            Function.Call((Hash)N.ACTIVATE_PHYSICS, e.Handle);
            Vector3 home = Ctx.ToVec(spec["pos"]);
            Vector3 homeRot = spec.ContainsKey("rot") ? Ctx.ToVec(spec["rot"]) : Vector3.Zero;
            int zeroLead = c.I("zero_lead", 15), freeLead = c.I("free_lead", 5);
            var pulses = new List<Dictionary<string, object>>();
            foreach (object o in c.L("pulses")) pulses.Add((Dictionary<string, object>)o);
            int ticks = c.I("ticks", 200);
            var wState = c.Open("state.csv", Stamp.Header + ",stage,pulse,px,py,pz,qx,qy,qz,qw,vx,vy,vz,wnx,wny,wnz,wwx,wwy,wwz,frame_time,native_frame_time");
            var wPulse = c.Open("pulses.csv", "pulse,tick,frame,type,fx,fy,fz,ox,oy,oz,component,local_force,local_offset,scale_by_mass,time_warp,repeat");
            double mass = double.NaN;
            var veh = e as Vehicle;
            if (veh != null) { try { mass = veh.HandlingData.Mass; } catch (Exception) { } }
            int cam = 0;
            if (c.Has("camera"))
            {
                var cd = (Dictionary<string, object>)c.Args["camera"];
                cam = Cam.Start(Ctx.ToVec(cd["pos"]), Ctx.ToVec(cd["look"]), (float)Ctx.Num(cd, "fov", 50));
            }
            int t0 = c.A.TickIndex;
            for (int k = 0; k < ticks; k++)
            {
                int active = -1;
                bool zero = false;
                for (int p = 0; p < pulses.Count; p++)
                {
                    int pt = Convert.ToInt32(pulses[p]["t"], Agent.Inv);
                    int rep = (int)Ctx.Num(pulses[p], "repeat", 1);
                    if (k >= pt - zeroLead && k < pt - freeLead) zero = true;
                    if (k >= pt && k < pt + rep) active = p;
                }
                if (zero)
                {
                    Function.Call((Hash)N.SET_ENTITY_COORDS_NO_OFFSET, e.Handle, home.X, home.Y, home.Z, false, false, false);
                    Function.Call((Hash)N.SET_ENTITY_ROTATION, e.Handle, homeRot.X, homeRot.Y, homeRot.Z, 2, true);
                    Function.Call((Hash)N.SET_ENTITY_VELOCITY, e.Handle, 0f, 0f, 0f);
                    e.WorldRotationVelocity = Vector3.Zero;
                }
                Row(c, wState, e, "pre", active, t0);
                if (active >= 0)
                {
                    var p = pulses[active];
                    int type = (int)Ctx.Num(p, "type", 1);
                    Vector3 f = Ctx.ToVec(p["f"]);
                    Vector3 off = p.ContainsKey("off") ? Ctx.ToVec(p["off"]) : Vector3.Zero;
                    int comp = (int)Ctx.Num(p, "component", 0);
                    bool lf = p.ContainsKey("local_force") && Convert.ToBoolean(p["local_force"], Agent.Inv);
                    bool lo = !p.ContainsKey("local_offset") || Convert.ToBoolean(p["local_offset"], Agent.Inv);
                    bool sbm = p.ContainsKey("scale_by_mass") && Convert.ToBoolean(p["scale_by_mass"], Agent.Inv);
                    bool tw = !p.ContainsKey("time_warp") || Convert.ToBoolean(p["time_warp"], Agent.Inv);
                    // Correction mesuree en jeu (E3b) : a dt <= 1/60 s, une seule sous-etape physique ne recoit que J/2.
                    bool fix = p.ContainsKey("compensate") && Convert.ToBoolean(p["compensate"], Agent.Inv);
                    if (fix && (type == 1 || type == 3) && Function.Call<float>(Hash.GET_FRAME_TIME) <= 1f / 60f) f = f * 2f;
                    if (f.Length() > 0) N.ApplyForce(e.Handle, type, f, off, comp, lf, lo, sbm, tw);
                    wPulse.Row(active, k, Game.FrameCount, type, f, off, comp, lf, lo, sbm, tw, (int)Ctx.Num(p, "repeat", 1));
                    Row(c, wState, e, "post", active, t0);
                }
                yield return null;
            }
            Cam.Stop(cam);
            c.Result["mass_handling"] = mass;
            c.Result["target"] = Pose(e);
        }

        private static void Row(Ctx c, Csv w, Entity e, string stage, int pulse, int t0)
        {
            var s = c.Now();
            s.Tick -= t0;
            w.Row(s, stage, pulse, e.Position, e.Quaternion, N.Velocity(e.Handle), N.RotVel(e.Handle), e.WorldRotationVelocity, Game.LastFrameTime,
                  Function.Call<float>(Hash.GET_FRAME_TIME));
        }

        // Portee de la collision statique chargee : rayons verticaux sur des anneaux autour d'un centre,
        // echantillonnes dans le temps, avec un point de focus de streaming optionnel distinct du joueur.
        private static IEnumerable<object> StreamRange(Ctx c)
        {
            Vector3 center = c.V("center", Game.Player.Character.Position);
            var radii = new List<float>();
            foreach (object o in c.L("radii")) radii.Add(Convert.ToSingle(o, Agent.Inv));
            int az = c.I("azimuths", 16);
            float zTop = (float)c.D("z_top", 600), zBottom = (float)c.D("z_bottom", -250);
            int flags = c.I("flags", 1);
            int ticks = c.I("ticks", 300), every = Math.Max(1, c.I("sample_every", 30));
            bool ground = c.B("ground_z", true);
            Ped p = Game.Player.Character;
            if (c.Has("player_pos"))
            {
                Vector3 pp = c.V("player_pos", p.Position);
                p.IsPositionFrozen = true;
                Function.Call((Hash)N.SET_ENTITY_COORDS, p.Handle, pp.X, pp.Y, pp.Z, false, false, false, false);
            }
            bool focus = c.Has("focus");
            Vector3 fpos = c.V("focus", Vector3.Zero);
            var w = c.Open("samples.csv", Stamp.Header + ",sample,radius,azimuth,x,y,status,hit,hz,entity,ground_found,ground_z,player_x,player_y,player_z,cam_x,cam_y,cam_z,col_around_player");
            int sample = 0;
            for (int k = 0; k < ticks; k++)
            {
                if (focus) Function.Call((Hash)N.SET_FOCUS_POS_AND_VEL, fpos.X, fpos.Y, fpos.Z, 0f, 0f, 0f);
                if (k % every == 0)
                {
                    Vector3 pl = p.Position;
                    Vector3 cam = Function.Call<Vector3>((Hash)N.GET_FINAL_RENDERED_CAM_COORD);
                    bool col = Function.Call<bool>((Hash)N.HAS_COLLISION_LOADED_AROUND_ENTITY, p.Handle);
                    for (int ri = 0; ri < radii.Count; ri++)
                    {
                        for (int ai = 0; ai < az; ai++)
                        {
                            double ang = 2 * Math.PI * (ai + 0.5 * (ri % 2)) / az;
                            float x = center.X + radii[ri] * (float)Math.Cos(ang), y = center.Y + radii[ri] * (float)Math.Sin(ang);
                            var s = c.Now();
                            int h = N.StartSync(new Vector3(x, y, zTop), new Vector3(x, y, zBottom), flags, p.Handle, 7);
                            var r = h == 0 ? new ProbeResult() : N.Result(h, false);
                            bool gf = false;
                            float gz = 0;
                            if (ground) gz = N.GroundZ(new Vector3(x, y, zTop), out gf);
                            w.Row(s, sample, radii[ri], ai, x, y, h == 0 ? -1 : r.Status, r.Hit, r.Pos.Z, r.Entity, gf, gz, pl, cam, col);
                        }
                    }
                    ++sample;
                    w.Flush();
                }
                yield return null;
            }
            if (focus) Function.Call((Hash)N.CLEAR_FOCUS);
            if (c.Has("player_pos")) p.IsPositionFrozen = false;
            c.Result["samples"] = sample;
            c.Result["rows"] = w.Rows;
        }

        // Pose d'os par instance : deux vehicules jumeaux ; un seul os d'un seul vehicule est deplace.
        // Phases : reference, pose appliquee (une fois ou a chaque tick), remise en etat. Rayons verticaux
        // sur la zone de l'os des deux vehicules et lecture des matrices a chaque tick.
        private static IEnumerable<object> BonePose(Ctx c)
        {
            var owned = new List<Entity>();
            foreach (object o in c.L("vehicles"))
                foreach (var x in SpawnEntity(c, (Dictionary<string, object>)o, owned)) yield return x;
            c.Owned.AddRange(owned);
            if (owned.Count < 2) throw new ArgumentException("need two vehicles");
            string boneName = c.S("bone", "bonnet");
            Vector3 offset = c.V("offset", new Vector3(0, 0, 0.5f));
            string mode = c.S("mode", "every_tick");
            int phase = c.I("phase_ticks", 90);
            int settle = c.I("settle_ticks", 60);
            var probes = new List<Vector3>();
            foreach (object o in c.L("probe_offsets")) probes.Add(Ctx.ToVec(o));
            if (probes.Count == 0) probes.Add(Vector3.Zero);
            for (int i = 0; i < settle; i++) yield return null;
            var bones = new EntityBone[owned.Count];
            for (int i = 0; i < owned.Count; i++) bones[i] = owned[i].Bones[boneName];
            if (bones[0] == null || !bones[0].IsValid) throw new ArgumentException("bone not found: " + boneName);
            Matrix basePose = bones[0].PoseMatrix;
            Vector3 boneWorld0 = bones[0].Position;
            var w = c.Open("bones.csv", Stamp.Header + ",phase,veh,bone_index,bx,by,bz,rx,ry,rz,m41,m42,m43");
            var wr = c.Open("rays.csv", Stamp.Header + ",phase,veh,probe,hit,hz,entity,ox,oy,oz");
            int cam = 0;
            if (c.Has("camera"))
            {
                var cd = (Dictionary<string, object>)c.Args["camera"];
                cam = Cam.Start(Ctx.ToVec(cd["pos"]), Ctx.ToVec(cd["look"]), (float)Ctx.Num(cd, "fov", 50));
            }
            string[] names = { "baseline", "posed", "restored" };
            int t0 = c.A.TickIndex;
            for (int ph = 0; ph < 3; ph++)
            {
                c.A.Status = "bone_pose:" + names[ph];
                for (int k = 0; k < phase; k++)
                {
                    if (ph == 1 && (mode == "every_tick" || k == 0))
                    {
                        Matrix m = basePose;
                        m.M41 += offset.X; m.M42 += offset.Y; m.M43 += offset.Z;
                        bones[0].PoseMatrix = m;
                    }
                    if (ph == 2 && k == 0) bones[0].PoseMatrix = basePose;
                    var s = c.Now(); s.Tick -= t0;
                    for (int v = 0; v < owned.Count; v++)
                    {
                        var b = bones[v];
                        Matrix pm = b.PoseMatrix;
                        w.Row(s, names[ph], v, b.Index, b.Position, b.RelativePosition, pm.M41, pm.M42, pm.M43);
                        Vector3 baseAt = owned[v].GetOffsetPosition(owned[0].GetPositionOffset(boneWorld0));
                        for (int q = 0; q < probes.Count; q++)
                        {
                            Vector3 a = baseAt + probes[q] + new Vector3(0, 0, 3f);
                            int h = N.StartSync(a, a - new Vector3(0, 0, 6f), 2 | 16, Game.Player.Character.Handle, 7);
                            var r = h == 0 ? new ProbeResult() : N.Result(h, false);
                            wr.Row(s, names[ph], v, q, r.Hit, r.Pos.Z, r.Entity == owned[v].Handle ? 1 : (r.Entity == 0 ? 0 : 2), a);
                        }
                    }
                    yield return null;
                }
            }
            Cam.Stop(cam);
            c.Result["bone"] = boneName;
            c.Result["bone_index"] = bones[0].Index;
            c.Result["vehicles"] = owned.Count;
        }
    }
}
