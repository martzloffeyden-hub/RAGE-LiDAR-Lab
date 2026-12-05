// Experiences sur les requetes de forme (shape tests) : admission asynchrone et age de pose.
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
        private sealed class Req
        {
            public int Id, Ray, Handle, IssueTick, IssueFrame, ReadyTick = -1, Polls, Status = -1;
            public bool Sync, Hit;
            public string Final = "";
            public ProbeResult R;
        }

        // Interpreteur de calendrier : a chaque tick t, emettre N requetes asynchrones et M synchrones,
        // puis interroger chaque requete en attente selon son age. Chaque requete et chaque lecture sont journalisees.
        private static IEnumerable<object> ShapeSchedule(Ctx c)
        {
            Vector3 anchor = c.V("anchor", Game.Player.Character.Position);
            string kind = c.S("ray_kind", "ground");
            int flags = c.I("flags", 1), options = c.I("options", 7);
            int ticks = c.I("ticks", 60);
            int firstPollAge = c.I("first_poll_age", 1), pollEvery = Math.Max(1, c.I("poll_every", 1));
            int limitAge = c.I("limit_age", 40);
            bool pollFirst = c.S("order", "poll_first") == "poll_first";
            bool material = c.B("material", false);
            bool syncRead = c.B("sync_read", true);
            int ignore = c.I("ignore", Game.Player.Character.Handle);
            var steps = new Dictionary<int, int[]>();
            foreach (object o in c.L("steps"))
            {
                var s = (Dictionary<string, object>)o;
                int t = Convert.ToInt32(s["t"], Agent.Inv);
                steps[t] = new int[] { (int)Ctx.Num(s, "async", 0), (int)Ctx.Num(s, "sync", 0) };
            }
            var reqs = new List<Req>();
            var pending = new List<Req>();
            var wReq = c.Open("requests.csv", "id,mode,ray,issue_tick,issue_frame,issue_game_ms,handle,accepted");
            var wPoll = c.Open("polls.csv", "id,tick,frame,age,status,hit");
            var wTick = c.Open("ticks.csv", Stamp.Header + ",issued_async,accepted_async,issued_sync,accepted_sync,pending_before,polled,ready,nonexistent,frame_time");
            int t0 = c.A.TickIndex;
            for (int t = 0; t < ticks || (pending.Count > 0 && t < ticks + limitAge + 2); t++)
            {
                Stamp now = c.Now();
                int pendingBefore = pending.Count, polled = 0, ready = 0, gone = 0;
                int ia = 0, aa = 0, isy = 0, asy = 0;
                if (pollFirst) PollPending(c, pending, t0, firstPollAge, pollEvery, limitAge, material, wPoll, ref polled, ref ready, ref gone);
                int[] step;
                if (t < ticks && steps.TryGetValue(t, out step))
                {
                    for (int k = 0; k < step[0]; k++)
                    {
                        var r = Issue(c, reqs, kind, anchor, flags, ignore, options, false, wReq);
                        ++ia; if (r.Handle != 0) { ++aa; pending.Add(r); }
                    }
                    for (int k = 0; k < step[1]; k++)
                    {
                        var r = Issue(c, reqs, kind, anchor, flags, ignore, options, true, wReq);
                        ++isy;
                        if (r.Handle != 0 && !syncRead) { ++asy; pending.Add(r); }
                        else if (r.Handle != 0)
                        {
                            ++asy;
                            r.R = N.Result(r.Handle, material);
                            r.Polls = 1; r.Status = r.R.Status; r.Hit = r.R.Hit;
                            wPoll.Row(r.Id, c.A.TickIndex - t0, Game.FrameCount, 0, r.R.Status, r.R.Hit);
                            if (r.R.Status == 2) { r.ReadyTick = r.IssueTick; r.Final = "ready"; }
                            else if (r.R.Status == 0) r.Final = "nonexistent";
                            else pending.Add(r);
                        }
                    }
                }
                if (!pollFirst) PollPending(c, pending, t0, firstPollAge, pollEvery, limitAge, material, wPoll, ref polled, ref ready, ref gone);
                wTick.Row(now, ia, aa, isy, asy, pendingBefore, polled, ready, gone, Game.LastFrameTime);
                yield return null;
            }
            foreach (var r in pending) r.Final = "pending_at_limit";
            var wFinal = c.Open("final.csv", "id,mode,ray,issue_tick,handle,final,ready_age,polls,hit,hx,hy,hz,entity,material,written");
            var counts = new Dictionary<string, object>();
            foreach (var r in reqs)
            {
                if (r.Handle == 0) r.Final = "refused";
                wFinal.Row(r.Id, r.Sync ? "sync" : "async", r.Ray, r.IssueTick, r.Handle, r.Final, r.ReadyTick < 0 ? -1 : r.ReadyTick - r.IssueTick,
                    r.Polls, r.Hit, r.R.Pos, r.R.Entity, r.R.Material, r.R.Written);
                string key = (r.Sync ? "sync_" : "async_") + r.Final;
                counts[key] = counts.ContainsKey(key) ? (int)counts[key] + 1 : 1;
            }
            c.Result["counts"] = counts;
            c.Result["requests"] = reqs.Count;
        }

        private static Req Issue(Ctx c, List<Req> reqs, string kind, Vector3 anchor, int flags, int ignore, int options, bool sync, Csv w)
        {
            int id = reqs.Count;
            int ray = id % 256;
            float dx = (ray % 16) * 0.5f - 3.75f, dy = (ray / 16) * 0.5f - 3.75f;
            Vector3 a, b;
            if (kind == "sky") { a = anchor + new Vector3(dx, dy, 100f); b = anchor + new Vector3(dx, dy, 160f); }
            else { a = anchor + new Vector3(dx, dy, 30f); b = anchor + new Vector3(dx, dy, -30f); }
            var r = new Req { Id = id, Ray = ray, Sync = sync, IssueTick = c.A.TickIndex, IssueFrame = Game.FrameCount };
            r.Handle = sync ? N.StartSync(a, b, flags, ignore, options) : N.StartAsync(a, b, flags, ignore, options);
            reqs.Add(r);
            w.Row(id, sync ? "sync" : "async", ray, c.A.TickIndex, Game.FrameCount, Game.GameTime, r.Handle, r.Handle != 0);
            return r;
        }

        private static void PollPending(Ctx c, List<Req> pending, int t0, int firstPollAge, int pollEvery, int limitAge, bool material,
                                        Csv w, ref int polled, ref int ready, ref int gone)
        {
            for (int i = 0; i < pending.Count; )
            {
                var r = pending[i];
                int age = c.A.TickIndex - r.IssueTick;
                if (age > limitAge) { r.Final = "pending_at_limit"; pending.RemoveAt(i); continue; }
                if (age < firstPollAge || (age - firstPollAge) % pollEvery != 0) { i++; continue; }
                var res = N.Result(r.Handle, material);
                ++r.Polls; ++polled;
                r.Status = res.Status;
                w.Row(r.Id, c.A.TickIndex - t0, Game.FrameCount, age, res.Status, res.Hit);
                if (res.Status == 1) { i++; continue; }
                if (res.Status == 2) { r.R = res; r.Hit = res.Hit; r.ReadyTick = c.A.TickIndex; r.Final = "ready"; ++ready; }
                else { r.Final = "nonexistent"; ++gone; }
                pending.RemoveAt(i);
            }
        }

        // Age de pose : une cible se deplace le long d'un axe ; des rayons paralleles a l'axe frappent sa face avant.
        // Chaque tick journalise la pose (avant mouvement, apres mouvement, apres sondes) et des sondes synchrones et
        // asynchrones identiques, dans un ordre alterne. L'analyse hors ligne retrouve la pose compatible avec chaque impact.
        private static IEnumerable<object> PoseAge(Ctx c)
        {
            var spec = (Dictionary<string, object>)c.Args["target"];
            var owned = new List<Entity>();
            foreach (var x in SpawnEntity(c, spec, owned)) yield return x;
            Entity e = owned[0];
            c.Owned.AddRange(owned);
            Vector3 S = Ctx.ToVec(spec["pos"]);
            Vector3 axis = c.V("axis", new Vector3(1, 0, 0));
            axis.Normalize();
            Vector3 lateral = Vector3.Cross(axis, Vector3.WorldUp);
            lateral.Normalize();
            string motion = c.S("motion", "kinematic");
            float step = (float)c.D("step_m", 0.25);
            float speed = (float)c.D("speed", 10);
            int staticTicks = c.I("static_ticks", 30), moveTicks = c.I("move_ticks", 90), tail = c.I("tail_ticks", 10);
            float rayFrom = (float)c.D("ray_from", 30), rayLen = (float)c.D("ray_len", 80);
            bool probeBeforeMove = c.B("probe_before_move", false);
            bool doSync = c.B("sync", true), doAsync = c.B("async", true);
            int flags = c.I("flags", 511), options = c.I("options", 7);
            int ignore = Game.Player.Character.Handle;
            var offsets = new List<Vector3>();
            foreach (object o in c.L("rays")) { IList l = Ctx.AsList(o); offsets.Add(lateral * Convert.ToSingle(l[0], Agent.Inv) + Vector3.WorldUp * Convert.ToSingle(l[1], Agent.Inv)); }
            if (offsets.Count == 0) offsets.Add(Vector3.Zero);
            if (motion != "static") Function.Call((Hash)N.FREEZE_ENTITY_POSITION, e.Handle, motion == "kinematic");
            if (motion == "velocity" || motion == "kinematic_free")
            {
                Function.Call((Hash)N.SET_ENTITY_HAS_GRAVITY, e.Handle, false);
                if (e is Vehicle) Function.Call((Hash)N.SET_VEHICLE_GRAVITY, e.Handle, false);
            }
            var rot = e.Rotation;
            var wPose = c.Open("poses.csv", Stamp.Header + ",stage,px,py,pz,qx,qy,qz,qw,vx,vy,vz,cmdx,cmdy,cmdz");
            var wProbe = c.Open("probes.csv", "id,mode,ray,issue_tick,issue_frame,ready_tick,status,hit,hx,hy,hz,entity,ox,oy,oz,dx,dy,dz,written");
            var pend = new List<Req>();
            var origin = new List<Vector3>();
            int ids = 0, ready = 0, hitsTarget = 0;
            int total = staticTicks + moveTicks + tail;
            Vector3 cmd = e.Position, P0 = e.Position;
            int t0 = c.A.TickIndex;
            for (int k = 0; k < total; k++)
            {
                // lecture des sondes asynchrones en attente (age >= 1)
                for (int i = pend.Count - 1; i >= 0; i--)
                {
                    var r = pend[i];
                    var res = N.Result(r.Handle, false);
                    if (res.Status == 1 && c.A.TickIndex - r.IssueTick < 30) continue;
                    WriteProbe(c, wProbe, r, res, origin, axis, t0);
                    if (res.Status == 2) { ready++; if (res.Hit && res.Entity == e.Handle) hitsTarget++; }
                    pend.RemoveAt(i);
                }
                wPose.Row(c.Now(), "pre", e.Position, e.Quaternion, N.Velocity(e.Handle), cmd);
                bool moving = k >= staticTicks && k < staticTicks + moveTicks;
                if (probeBeforeMove) FireProbes(c, k, offsets, S, axis, rayFrom, rayLen, flags, ignore, options, doSync, doAsync, wProbe, pend, origin, ref ids, e, ref ready, ref hitsTarget, t0);
                if (moving)
                {
                    int m = k - staticTicks + 1;
                    if (m == 1) P0 = e.Position;
                    if (motion == "kinematic" || motion == "kinematic_free")
                    {
                        cmd = P0 + axis * (step * m);
                        Function.Call((Hash)N.SET_ENTITY_COORDS_NO_OFFSET, e.Handle, cmd.X, cmd.Y, cmd.Z, false, false, false);
                        Function.Call((Hash)N.SET_ENTITY_ROTATION, e.Handle, rot.X, rot.Y, rot.Z, 2, true);
                    }
                    else if (motion == "velocity")
                    {
                        Vector3 v = axis * speed;
                        Function.Call((Hash)N.SET_ENTITY_VELOCITY, e.Handle, v.X, v.Y, v.Z);
                        e.WorldRotationVelocity = Vector3.Zero;
                    }
                }
                else if (motion == "velocity" && k >= staticTicks + moveTicks)
                {
                    Function.Call((Hash)N.SET_ENTITY_VELOCITY, e.Handle, 0f, 0f, 0f);
                }
                wPose.Row(c.Now(), "post_move", e.Position, e.Quaternion, N.Velocity(e.Handle), cmd);
                if (!probeBeforeMove) FireProbes(c, k, offsets, S, axis, rayFrom, rayLen, flags, ignore, options, doSync, doAsync, wProbe, pend, origin, ref ids, e, ref ready, ref hitsTarget, t0);
                wPose.Row(c.Now(), "post_probe", e.Position, e.Quaternion, N.Velocity(e.Handle), cmd);
                yield return null;
            }
            c.Result["target"] = Pose(e);
            c.Result["probes"] = ids;
            c.Result["ready"] = ready;
            c.Result["hits_target"] = hitsTarget;
            c.Result["axis"] = Agent.Vec(axis);
            c.Result["start"] = Agent.Vec(S);
            c.Result["t0"] = t0;
        }

        private static void FireProbes(Ctx c, int k, List<Vector3> offsets, Vector3 S, Vector3 axis, float rayFrom, float rayLen, int flags, int ignore,
                                       int options, bool doSync, bool doAsync, Csv w, List<Req> pend, List<Vector3> origin, ref int ids, Entity e,
                                       ref int ready, ref int hitsTarget, int t0)
        {
            bool syncFirst = (k % 2) == 0;
            for (int pass = 0; pass < 2; pass++)
            {
                bool sync = (pass == 0) == syncFirst;
                if (sync && !doSync) continue;
                if (!sync && !doAsync) continue;
                for (int i = 0; i < offsets.Count; i++)
                {
                    Vector3 a = S + axis * rayFrom + offsets[i];
                    Vector3 b = a - axis * rayLen;
                    var r = new Req { Id = ids++, Ray = i, Sync = sync, IssueTick = c.A.TickIndex, IssueFrame = Game.FrameCount };
                    origin.Add(a);
                    r.Handle = sync ? N.StartSync(a, b, flags, ignore, options) : N.StartAsync(a, b, flags, ignore, options);
                    if (r.Handle == 0) { WriteProbe(c, w, r, new ProbeResult(), origin, axis, t0); continue; }
                    if (sync)
                    {
                        var res = N.Result(r.Handle, false);
                        WriteProbe(c, w, r, res, origin, axis, t0);
                        if (res.Status == 2) { ready++; if (res.Hit && res.Entity == e.Handle) hitsTarget++; }
                    }
                    else pend.Add(r);
                }
            }
        }

        private static void WriteProbe(Ctx c, Csv w, Req r, ProbeResult res, List<Vector3> origin, Vector3 axis, int t0)
        {
            Vector3 o = origin[r.Id];
            w.Row(r.Id, r.Sync ? "sync" : "async", r.Ray, r.IssueTick - t0, r.IssueFrame, r.Handle == 0 ? -1 : c.A.TickIndex - t0,
                  r.Handle == 0 ? -1 : res.Status, res.Hit, res.Pos, res.Entity, o, -axis, res.Written);
        }
    }
}
