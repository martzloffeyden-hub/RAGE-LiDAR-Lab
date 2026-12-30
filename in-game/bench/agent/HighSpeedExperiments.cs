// E10 : chocs a tres haute vitesse. Le vehicule lance (conduit par le joueur si player_drives) est force a la vitesse
// voulue jusqu'a une distance de lacher, puis roule librement jusqu'au contact : le contact lui-meme n'est jamais force.
// Chaque tick est journalise (pose, vitesse, rotation, normale et materiau du dernier contact, roues, sante) pour le
// vehicule lance et pour l'autre corps. Un mur peut etre construit en props figes jointifs (dimensions lues au moteur).
using System;
using System.Collections.Generic;
using System.IO;
using System.Runtime.InteropServices;
using GTA;
using GTA.Math;
using GTA.Native;

namespace RageLab
{
    internal static partial class Tasks
    {
        private const ulong GET_COLLISION_NORMAL_OF_LAST_HIT_FOR_ENTITY = 0xE465D4AB7CA6AE72UL;
        private const ulong GET_LAST_MATERIAL_HIT_BY_ENTITY = 0x5C3D0A935F535C4CUL;
        private const ulong SET_ENTITY_MAX_SPEED = 0x0E46A3FCBDE2A1B1UL;
        private const ulong GET_VEHICLE_IS_DUMMY = 0x8533CAFDE1F0F336UL;
        private const ulong SET_DISABLE_SUPERDUMMY = 0xB088E9A47AE6EDD5UL;
        private const ulong IS_VEHICLE_ON_ALL_WHEELS = 0xB104CD1BABF302E2UL;
        private const ulong HAS_ENTITY_COLLIDED_WITH_ANYTHING = 0x8BAD02F0368D9E14UL;

        // Mur de props figes jointifs : start = centre du premier element, heading = direction du mur (deg).
        private static IEnumerable<object> BuildWall(Ctx c, Dictionary<string, object> w, List<Entity> into)
        {
            Model m = ParseModel(Convert.ToString(w["model"], Agent.Inv));
            foreach (var x in LoadModel(m, 600, c)) yield return x;
            Vector3 mn, mx;
            N.Dimensions(m, out mn, out mx);
            bool alongY = Convert.ToBoolean(w.ContainsKey("along_y") ? w["along_y"] : false, Agent.Inv);
            float len = alongY ? (mx.Y - mn.Y) : (mx.X - mn.X);
            float overlap = (float)Ctx.Num(w, "overlap", 0.05);
            int count = (int)Ctx.Num(w, "count", 8);
            float heading = (float)Ctx.Num(w, "heading", 0);
            Vector3 start = Ctx.ToVec(w["start"]);
            float rad = heading * (float)Math.PI / 180f;
            var dir = new Vector3(-(float)Math.Sin(rad), (float)Math.Cos(rad), 0f);
            // l'axe long du modele (X local) doit suivre dir : rot.z = heading - 90 si le modele est long en X
            float rotZ = alongY ? heading : heading - 90f;
            float zoff = (float)Ctx.Num(w, "z_offset", 0);
            for (int i = 0; i < count; i++)
            {
                Vector3 p = start + dir * (i * (len - overlap)) + new Vector3(0, 0, zoff);
                var e = Prop.CreateNoOffset(m, p, new Vector3(0, 0, rotZ), false);
                if (e == null || !e.Exists()) throw new InvalidOperationException("wall spawn failed");
                e.IsPersistent = true;
                Function.Call((Hash)N.FREEZE_ENTITY_POSITION, e.Handle, true);
                c.A.Spawned.Add(e);
                into.Add(e);
            }
            m.MarkAsNoLongerNeeded();
            c.Result["wall_element_len"] = len;
            c.Result["wall_dims_min"] = Agent.Vec(mn);
            c.Result["wall_dims_max"] = Agent.Vec(mx);
        }

        // Emulation exacte des boucles par tick de Menyoo (desassemblees dans Menyoo.asi, voir E10) sur un vehicule donne.
        private static bool MenyooTick(Vehicle v, bool invincible, bool autofix)
        {
            int h = v.Handle;
            if (invincible)
            {
                Function.Call(Hash.SET_VEHICLE_CAN_BREAK, h, false);
                Function.Call(Hash.SET_VEHICLE_CAN_BE_VISIBLY_DAMAGED, h, false);
                Function.Call(Hash.SET_VEHICLE_TYRES_CAN_BURST, h, false);
                Function.Call(Hash.SET_ENTITY_CAN_BE_DAMAGED, h, false);
                Function.Call(Hash.SET_ENTITY_INVINCIBLE, h, true);
            }
            if (autofix && Function.Call<bool>(Hash.GET_DOES_VEHICLE_HAVE_DAMAGE_DECALS, h))
            {
                Function.Call(Hash.SET_VEHICLE_FIXED, h);
                Function.Call(Hash.SET_VEHICLE_DIRT_LEVEL, h, 0f);
                Function.Call(Hash.SET_VEHICLE_ENGINE_HEALTH, h, 2000f);
                Function.Call(Hash.SET_VEHICLE_PETROL_TANK_HEALTH, h, 2000f);
                Function.Call(Hash.SET_VEHICLE_BODY_HEALTH, h, 2000f);
                Function.Call(Hash.SET_VEHICLE_UNDRIVEABLE, h, false);
                return true;
            }
            return false;
        }

        private static IEnumerable<object> HighSpeedCrash(Ctx c)
        {
            Ped ped = Game.Player.Character;
            AppDomain.CurrentDomain.SetData("SoftBody.Request", c.S("softbody", "off"));
            if (c.Has("elan")) AppDomain.CurrentDomain.SetData("ElanV.Request", c.S("elan", "on"));
            var owned = new List<Entity>();
            foreach (object o in c.L("entities"))
                foreach (var x in SpawnEntity(c, (Dictionary<string, object>)o, owned)) yield return x;
            var wall = new List<Entity>();
            if (c.Has("wall")) foreach (var x in BuildWall(c, (Dictionary<string, object>)c.Args["wall"], wall)) yield return x;
            c.Owned.AddRange(owned);
            c.Owned.AddRange(wall);
            var mover = owned[c.I("mover", 0)] as Vehicle;
            if (mover == null) throw new ArgumentException("mover must be a vehicle");
            int oi = c.I("other", owned.Count > 1 ? 1 : -1);
            Entity other = oi >= 0 && oi < owned.Count ? owned[oi] : null;
            var otherVeh = other as Vehicle;
            if (c.B("player_drives", true))
            {
                ped.IsPositionFrozen = false;
                Function.Call(Hash.SET_PED_INTO_VEHICLE, ped.Handle, mover.Handle, -1);
            }
            if (!c.B("player_drives", true) && c.Has("mover_driver"))
            {
                // conducteur IA dans le vehicule lance (le joueur reste dehors) : separe "vehicule du joueur" et "vehicule conduit"
                Ped md = mover.CreatePedOnSeat(VehicleSeat.Driver, new Model(c.S("mover_driver", "a_m_y_business_01")));
                if (md != null) { md.IsPersistent = true; md.BlockPermanentEvents = true; c.A.Spawned.Add(md); c.Owned.Add(md); }
            }
            if (c.Has("max_speed")) Function.Call((Hash)SET_ENTITY_MAX_SPEED, mover.Handle, (float)c.D("max_speed", 150));
            if (otherVeh != null && c.Has("other_superdummy_off")) Function.Call((Hash)SET_DISABLE_SUPERDUMMY, otherVeh.Handle, c.B("other_superdummy_off", true));
            if (otherVeh != null && c.Has("other_driver"))
            {
                // conducteur IA qui roule droit devant a other_speed (m/s), pour un vrai vehicule de trafic
                Ped drv = otherVeh.CreatePedOnSeat(VehicleSeat.Driver, new Model(c.S("other_driver", "a_m_y_business_01")));
                if (drv != null) { drv.IsPersistent = true; drv.BlockPermanentEvents = true; c.A.Spawned.Add(drv); c.Owned.Add(drv);
                    if (c.B("other_task", true)) Function.Call(Hash.TASK_VEHICLE_DRIVE_WANDER, drv.Handle, otherVeh.Handle, (float)c.D("other_speed", 20), 786603); }
            }
            int settle = c.I("settle_ticks", 45);
            for (int i = 0; i < settle; i++) yield return null;
            if (otherVeh != null && c.Has("other_speed") && !c.Has("other_driver")) otherVeh.Velocity = otherVeh.ForwardVector * (float)c.D("other_speed", 0);

            float speed = (float)(c.D("speed_kmh", 300) / 3.6);
            float releaseAt = (float)c.D("release_at", 50);   // metres parcourus avant le lacher
            float ts = (float)c.D("time_scale", 1.0);
            int approachMax = c.I("approach_ticks", 900), record = c.I("record_ticks", 120);
            Vector3 start = mover.Position;
            Vector3 dir = mover.ForwardVector; dir.Z = 0; dir.Normalize();
            Function.Call((Hash)N.SET_TIME_SCALE, ts);
            bool emInv = false, emFix = false, fixContactDone = false;
            foreach (object o in c.L("menyoo")) { string f = Convert.ToString(o, Agent.Inv); if (f == "invincible") emInv = true; if (f == "autofix") emFix = true; }

            var w = c.Open("hs.csv", Stamp.Header + ",phase,frame_time,px,py,pz,vx,vy,vz,speed,fx,fy,fz,rx,ry,rz,collided,nx,ny,nz,mat,wheels,hag,body,engine,o_px,o_py,o_pz,o_vx,o_vy,o_vz,o_collided,o_dummy,o_fx,o_fy,menyoo_fix,elan_on,elan_restores");
            int t0 = c.A.TickIndex, releaseTick = -1, k = 0;
            string phase = "approach";
            float vRelease = 0;
            try
            {
                for (; k < approachMax + record; k++)
                {
                    if (!mover.Exists()) break;
                    if (phase == "approach")
                    {
                        float done = Vector3.Dot(mover.Position - start, dir);
                        // lacher par ecart a l'autre corps (cible mobile) ou par distance parcourue (obstacle fixe)
                        bool release = c.Has("release_gap") && other != null && other.Exists()
                            ? Vector3.Dot(other.Position - mover.Position, dir) - (float)c.D("length_sum", 4.6) <= (float)c.D("release_gap", 10)
                            : done >= releaseAt;
                        if (release) { phase = "free"; releaseTick = k; vRelease = mover.Speed; c.A.Status = "hs:" + c.S("tag", "x") + ":libre"; }
                        else if (k >= approachMax) break;
                        else
                        {
                            mover.Velocity = dir * speed + new Vector3(0, 0, Math.Min(0f, mover.Velocity.Z));
                            Function.Call((Hash)N.SET_ENTITY_ANGULAR_VELOCITY, mover.Handle, 0f, 0f, 0f);
                        }
                    }
                    else if (k - releaseTick >= record) break;
                    bool fixedNow = (emInv || emFix) && MenyooTick(mover, emInv, emFix);
                    bool contactNow = phase == "free" && Function.Call<bool>((Hash)HAS_ENTITY_COLLIDED_WITH_ANYTHING, mover.Handle) && !fixContactDone;
                    if (contactNow && c.B("fix_on_contact", false)) fixContactDone = true;
                    if (phase == "free" && ((c.Has("fix_at_free_tick") && k - releaseTick == c.I("fix_at_free_tick", -1)) || (contactNow && c.B("fix_on_contact", false))))
                    {
                        // test direct : une seule reparation native, sans aucun contact
                        string how = c.S("fix_native", "fixed");
                        if (how == "fixed") Function.Call(Hash.SET_VEHICLE_FIXED, mover.Handle);
                        else if (how == "deformation") Function.Call(Hash.SET_VEHICLE_DEFORMATION_FIXED, mover.Handle);
                        else if (how == "body") Function.Call(Hash.SET_VEHICLE_BODY_HEALTH, mover.Handle, 2000f);
                        fixedNow = true;
                    }
                    var s = c.Now(); s.Tick -= t0;
                    Vector3 v = mover.Velocity, p = mover.Position, f = mover.ForwardVector;
                    Vector3 r = N.RotVel(mover.Handle);
                    Vector3 n = Function.Call<Vector3>((Hash)GET_COLLISION_NORMAL_OF_LAST_HIT_FOR_ENTITY, mover.Handle);
                    int mat = Function.Call<int>((Hash)GET_LAST_MATERIAL_HIT_BY_ENTITY, mover.Handle);
                    bool col = Function.Call<bool>((Hash)HAS_ENTITY_COLLIDED_WITH_ANYTHING, mover.Handle);
                    var row = new List<object> { s, phase, Function.Call<float>(Hash.GET_FRAME_TIME), p.X, p.Y, p.Z, v.X, v.Y, v.Z, v.Length(), f.X, f.Y, f.Z, r.X, r.Y, r.Z,
                        col ? 1 : 0, n.X, n.Y, n.Z, mat, Function.Call<bool>((Hash)IS_VEHICLE_ON_ALL_WHEELS, mover.Handle) ? 1 : 0,
                        Function.Call<float>((Hash)N.GET_ENTITY_HEIGHT_ABOVE_GROUND, mover.Handle), mover.BodyHealth, mover.EngineHealth };
                    if (other != null && other.Exists())
                    {
                        Vector3 op = other.Position, ov = other.Velocity, of = other.ForwardVector;
                        row.Add(op.X); row.Add(op.Y); row.Add(op.Z); row.Add(ov.X); row.Add(ov.Y); row.Add(ov.Z);
                        row.Add(Function.Call<bool>((Hash)HAS_ENTITY_COLLIDED_WITH_ANYTHING, other.Handle) ? 1 : 0);
                        row.Add(otherVeh != null && Function.Call<bool>((Hash)GET_VEHICLE_IS_DUMMY, otherVeh.Handle) ? 1 : 0);
                        row.Add(of.X); row.Add(of.Y);
                    }
                    else for (int q = 0; q < 10; q++) row.Add("");
                    row.Add(fixedNow ? 1 : 0);
                    var el = AppDomain.CurrentDomain.GetData("ElanV.Stats") as double[];
                    row.Add(el != null ? el[0] : -1); row.Add(el != null ? el[1] : -1);
                    w.Row(row.ToArray());
                    yield return null;
                }
            }
            finally
            {
                Function.Call((Hash)N.SET_TIME_SCALE, 1.0f);
                if (ped.IsInVehicle()) ped.Task.WarpOutOfVehicle(ped.CurrentVehicle);
                AppDomain.CurrentDomain.SetData("SoftBody.Request", "on");
            }
            c.A.Status = "hs:" + c.S("tag", "x") + ":fin";
            c.Result["release_tick"] = releaseTick;
            c.Result["release_speed"] = vRelease;
            c.Result["start"] = Agent.Vec(start);
            c.Result["dir"] = Agent.Vec(dir);
            c.Result["mover_mass"] = mover.HandlingData.IsValid ? mover.HandlingData.Mass : -1f;
            c.Result["other_mass"] = otherVeh != null && otherVeh.HandlingData.IsValid ? otherVeh.HandlingData.Mass : -1f;
            c.Result["wall_count"] = wall.Count;
        }

        // Noeud routier le plus proche (position + cap) : sert a trouver une vraie glissiere d'autoroute.
        private static void RoadNode(Ctx c)
        {
            Vector3 at = c.V("pos", Game.Player.Character.Position);
            var op = new OutputArgument(); var oh = new OutputArgument();
            bool ok = Function.Call<bool>(Hash.GET_CLOSEST_VEHICLE_NODE_WITH_HEADING, at.X, at.Y, at.Z, op, oh, c.I("node_type", 1), 3.0f, 0);
            c.Result["found"] = ok;
            c.Result["pos"] = Agent.Vec(op.GetResult<Vector3>());
            c.Result["heading"] = oh.GetResult<float>();
        }
    }
}
