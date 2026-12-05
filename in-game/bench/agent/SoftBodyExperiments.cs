// Essai de choc controle pour SoftBody V (softbody-v/ in this repository) : un vehicule est lance contre un obstacle fige ou contre un
// second vehicule. A chaque tick, l'agent lit lui-meme les poses d'os de carrosserie (mesure independante de ce que le
// mod croit ecrire) et les statistiques que SoftBody V publie dans l'AppDomain ("SoftBody.Stats").
using System;
using System.Collections.Generic;
using GTA;
using GTA.Math;
using GTA.Native;

namespace RageLab
{
    internal static partial class Tasks
    {
        private static readonly string[] SoftBones = { "bonnet", "boot", "door_dside_f", "door_pside_f", "door_dside_r", "door_pside_r", "bumper_f", "bumper_r" };

        private static IEnumerable<object> SoftCrash(Ctx c)
        {
            string request = c.S("request", "reset");
            AppDomain.CurrentDomain.SetData("SoftBody.Request", request);
            yield return null;
            yield return null;
            if (request == "reset") { AppDomain.CurrentDomain.SetData("SoftBody.Request", "on"); yield return null; }
            var owned = new List<Entity>();
            foreach (object o in c.L("entities"))
                foreach (var x in SpawnEntity(c, (Dictionary<string, object>)o, owned)) yield return x;
            c.Owned.AddRange(owned);
            var mover = owned[c.I("mover", 0)] as Vehicle;
            if (mover == null) throw new ArgumentException("mover must be a vehicle");
            var watch = new List<Vehicle>();
            foreach (object o in c.L("watch")) { var v = owned[Convert.ToInt32(o, Agent.Inv)] as Vehicle; if (v != null) watch.Add(v); }
            if (watch.Count == 0) watch.Add(mover);
            float speed = (float)(c.D("speed_kmh", 40) / 3.6);
            int settle = c.I("settle_ticks", 60), idle = c.I("idle_ticks", 60), approach = c.I("approach_ticks", 180), record = c.I("record_ticks", 240);
            for (int i = 0; i < settle; i++) yield return null;
            var bones = new List<EntityBone>[watch.Count];
            var names = new List<string>[watch.Count];
            var present = new List<string>();
            for (int v = 0; v < watch.Count; v++)
            {
                bones[v] = new List<EntityBone>();
                names[v] = new List<string>();
                foreach (string name in SoftBones)
                {
                    if (!watch[v].Bones.Contains(name)) continue;
                    var b = watch[v].Bones[name];
                    if (b == null || !b.IsValid) continue;
                    bones[v].Add(b);
                    names[v].Add(name);
                    present.Add(v + ":" + name);
                }
            }
            var wb = c.Open("bones.csv", Stamp.Header + ",phase,veh,bone,px,py,pz,fx,fy,fz,ux,uy,uz");
            var ws = c.Open("state.csv", Stamp.Header + ",phase,frame_time,speed,vx,vy,vz,collided,sb_enabled,sb_tracked,sb_bodies,sb_awake,sb_impacts,sb_cost,sb_cost_ema,sb_cost_max,sb_writes,sb_overwrites,sb_couplings,sb_last_kmh,sb_last_handle,sb_last_shift,sb_cage,sb_probes,sb_dents,sb_breaks,sb_front,sb_rear");
            List<Vector3>[] grids = null;
            Csv wd = null;
            if (c.B("grid", false))
            {
                wd = c.Open("deform.csv", Stamp.Header + ",op,veh,pt,x,y,z,dx,dy,dz");
                grids = new List<Vector3>[watch.Count];
                for (int v = 0; v < watch.Count; v++) { grids[v] = SurfaceGrid(watch[v], (float)c.D("step", 0.35)); SampleDeform(wd, c.Now(), "avant", v, watch[v], grids[v]); }
            }
            int cam = 0;
            if (c.Has("camera"))
            {
                var cd = (Dictionary<string, object>)c.Args["camera"];
                cam = Cam.Start(Ctx.ToVec(cd["pos"]), Ctx.ToVec(cd["look"]), (float)Ctx.Num(cd, "fov", 50));
            }
            int t0 = c.A.TickIndex, impactTick = -1;
            float impactSpeed = 0;
            string tag = c.S("tag", "choc");
            string phase = "idle";
            int total = idle + approach + record, k = 0, recorded = 0;
            Vector3 fwd = mover.ForwardVector;
            for (; k < total; k++)
            {
                if (phase == "idle" && k >= idle) phase = "approach";
                if (phase == "approach")
                {
                    if (mover.HasCollided && k > idle + 2) { phase = "crash"; impactTick = c.A.TickIndex - t0; impactSpeed = mover.Speed; }
                    else if (k >= idle + approach) break;
                    else mover.Velocity = fwd * speed + new Vector3(0, 0, mover.Velocity.Z);
                }
                if (phase == "crash")
                {
                    recorded++;
                    if (recorded == record / 2) c.A.Status = "softbody:" + tag + ":apres";
                    if (recorded >= record) break;
                }
                var s = c.Now(); s.Tick -= t0;
                Vector3 vel = mover.Velocity;
                var st = AppDomain.CurrentDomain.GetData("SoftBody.Stats") as double[];
                var row = new List<object> { s, phase, Function.Call<float>(Hash.GET_FRAME_TIME), vel.Length(), vel.X, vel.Y, vel.Z, mover.HasCollided ? 1 : 0 };
                if (st != null && st.Length >= 15) { row.Add(st[0]); row.Add(st[1]); row.Add(st[2]); row.Add(st[3]); row.Add(st[4]); row.Add(st[5]); row.Add(st[6]); row.Add(st[7]); row.Add(st[8]); row.Add(st[9]); row.Add(st[10]); row.Add(st[12]); row.Add(st[13]); row.Add(st[14]);
                    if (st.Length >= 24) { row.Add(st[18]); row.Add(st[19]); row.Add(st[20]); row.Add(st[21]); row.Add(st[22]); row.Add(st[23]); }
                    else for (int q = 0; q < 6; q++) row.Add(-1); }
                else for (int q = 0; q < 20; q++) row.Add(-1);
                ws.Row(row.ToArray());
                for (int v = 0; v < watch.Count; v++)
                    for (int q = 0; q < bones[v].Count; q++)
                    {
                        Matrix m = bones[v][q].PoseMatrix;
                        wb.Row(s, phase, v, names[v][q], m.M41, m.M42, m.M43, m.M21, m.M22, m.M23, m.M31, m.M32, m.M33);
                    }
                yield return null;
            }
            c.A.Status = "softbody:" + tag + ":fin";
            if (grids != null) for (int v = 0; v < watch.Count; v++) if (watch[v].Exists()) SampleDeform(wd, c.Now(), "apres", v, watch[v], grids[v]);
            Cam.Stop(cam);
            var stEnd = AppDomain.CurrentDomain.GetData("SoftBody.Stats") as double[];
            c.Result["softbody_loaded"] = stEnd != null;
            c.Result["impact_tick"] = impactTick;
            c.Result["impact_speed"] = impactSpeed;
            c.Result["bones"] = present;
            c.Result["mover"] = mover.Handle;
            var handles = new List<int>();
            foreach (var v in watch) handles.Add(v.Handle);
            c.Result["watch_handles"] = handles;
        }
    }
}
