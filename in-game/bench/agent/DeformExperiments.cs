// E8 Deformation native de GTA : reponse de SET_VEHICLE_DAMAGE (degat, rayon, point, focus, multiplicateur de handling)
// lue par GET_VEHICLE_DEFORMATION_AT_POS sur une grille de points de la boite englobante, vehicule neuf a chaque operation.
// Sert aussi a cartographier la deformation laissee par un vrai choc (commande softbody_crash, argument grid).
using System;
using System.Collections.Generic;
using GTA;
using GTA.Math;
using GTA.Native;

namespace RageLab
{
    internal static partial class Tasks
    {
        // Grille de surface : points sur les 5 faces (sans le dessous) de la boite du modele, pas `step`, 5 cm a l'interieur.
        internal static List<Vector3> SurfaceGrid(Vehicle v, float step)
        {
            var a = new OutputArgument(); var b = new OutputArgument();
            Function.Call(Hash.GET_MODEL_DIMENSIONS, v.Model.Hash, a, b);
            Vector3 mn = a.GetResult<Vector3>(), mx = b.GetResult<Vector3>();
            var pts = new List<Vector3>();
            float i = 0.05f;
            for (float x = mn.X + step / 2; x < mx.X; x += step)
                for (float z = mn.Z + 0.25f; z < mx.Z; z += step)
                {
                    pts.Add(new Vector3(x, mx.Y - i, z));
                    pts.Add(new Vector3(x, mn.Y + i, z));
                }
            for (float y = mn.Y + step / 2; y < mx.Y; y += step)
            {
                for (float z = mn.Z + 0.25f; z < mx.Z; z += step)
                {
                    pts.Add(new Vector3(mn.X + i, y, z));
                    pts.Add(new Vector3(mx.X - i, y, z));
                }
                for (float x = mn.X + step / 2; x < mx.X; x += step) pts.Add(new Vector3(x, y, mx.Z - i));
            }
            return pts;
        }

        internal static void SampleDeform(Csv w, Stamp s, string tag, int veh, Vehicle v, List<Vector3> pts)
        {
            for (int k = 0; k < pts.Count; k++)
            {
                Vector3 p = pts[k];
                Vector3 d = Function.Call<Vector3>(Hash.GET_VEHICLE_DEFORMATION_AT_POS, v.Handle, p.X, p.Y, p.Z);
                w.Row(s, tag, veh, k, p.X, p.Y, p.Z, d.X, d.Y, d.Z);
            }
        }

        private static IEnumerable<object> DeformProbe(Ctx c)
        {
            var spec = (Dictionary<string, object>)c.Args["vehicle"];
            float step = (float)c.D("step", 0.35);
            var w = c.Open("deform.csv", Stamp.Header + ",op,veh,pt,x,y,z,dx,dy,dz");
            var wo = c.Open("ops.csv", "op,damage,radius,ax,ay,az,focus,mult,repeat,model_mult,body_before,body_after");
            int n = 0;
            foreach (object o in c.L("ops"))
            {
                var op = (Dictionary<string, object>)o;
                var list = new List<Entity>();
                foreach (var x in SpawnEntity(c, spec, list)) yield return x;
                var v = (Vehicle)list[0];
                for (int i = 0; i < c.I("settle_ticks", 20); i++) yield return null;
                var pts = SurfaceGrid(v, step);
                c.A.Status = "deform:" + n;
                SampleDeform(w, c.Now(), "avant_" + n, 0, v, pts);
                HandlingData hd = v.HandlingData;
                float before = hd.DeformationDamageMultiplier;
                float mult = op.ContainsKey("mult") ? (float)Ctx.Num(op, "mult", before) : before;
                if (op.ContainsKey("mult")) hd.DeformationDamageMultiplier = mult;
                if (op.ContainsKey("visible")) { Function.Call(Hash.SET_VEHICLE_CAN_BE_VISIBLY_DAMAGED, v.Handle, true); Function.Call(Hash.SET_ENTITY_CAN_BE_DAMAGED, v.Handle, true); }
                if (op.ContainsKey("unpersist")) v.IsPersistent = false;
                if (op.ContainsKey("wake"))
                {
                    Function.Call(Hash.ACTIVATE_PHYSICS, v.Handle);
                    for (int i = 0; i < 3; i++) { v.Velocity = v.ForwardVector * 0.6f; yield return null; }
                }
                float bh0 = v.BodyHealth;
                Vector3 at = Ctx.ToVec(op["at"]);
                int rep = (int)Ctx.Num(op, "repeat", 1);
                bool focus = !op.ContainsKey("focus") || Convert.ToBoolean(op["focus"], Agent.Inv);
                for (int r = 0; r < rep; r++)
                {
                    Function.Call(Hash.SET_VEHICLE_DAMAGE, v.Handle, at.X, at.Y, at.Z, (float)Ctx.Num(op, "damage", 100), (float)Ctx.Num(op, "radius", 0.5), focus);
                    yield return null;
                }
                for (int i = 0; i < c.I("wait_ticks", 10); i++) yield return null;
                SampleDeform(w, c.Now(), "apres_" + n, 0, v, pts);
                wo.Row(n, Ctx.Num(op, "damage", 100), Ctx.Num(op, "radius", 0.5), at.X, at.Y, at.Z, focus ? 1 : 0, mult, rep, before, bh0, v.BodyHealth);
                if (op.ContainsKey("mult")) hd.DeformationDamageMultiplier = before;
                c.A.Spawned.Remove(v);
                v.Delete();
                n++;
                yield return null;
            }
            c.Result["ops"] = n;
        }
    }
}
