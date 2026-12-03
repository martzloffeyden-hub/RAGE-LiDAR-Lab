using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Windows.Forms;
using GTA;
using GTA.Math;
using GTA.Native;

public sealed class CampaignProbe : Script
{
    private const int IssueTicks = 480, DrainTicks = 180, Capacity = 8;
    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
    private static readonly string Input = Path.Combine("scripts", "RageLabCampaign");
    private sealed class Ray
    {
        public string Name;
        public Vector3 From, To;
        public IntersectFlags Mask;
        public ShapeTestOptions Options;
    }

    private struct Stamp
    {
        public int Frame, Ms;
        public long Host;
        public static Stamp Read()
        {
            return new Stamp { Frame = Game.FrameCount, Ms = Game.GameTime, Host = Stopwatch.GetTimestamp() };
        }
        public string Csv() { return Cell(Frame) + "," + Cell(Ms) + "," + Cell(Host); }
    }

    private sealed class Request
    {
        public int Id;
        public bool Sync;
        public int Ignore;
        public Ray Ray;
        public ShapeTestHandle Handle;
    }

    private readonly List<Ray> plan = new List<Ray>();
    private readonly List<Request> pending = new List<Request>();
    private StreamWriter samples, rays, events, status;
    private Model model;
    private Entity target;
    private string boneName;
    private int tick, pair, generation;
    private int issueUntil;
    private Vector3 impulse, offset;
    private int impulseTick;
    private bool armed, allowHoldingKey;

    public CampaignProbe()
    {
        Interval = 0;
        KeyDown += OnKeyDown;
        KeyUp += (s, e) => { if (e.KeyCode == Keys.F7) allowHoldingKey = false; };
        Tick += Update;
        Aborted += (s, e) => Close("script_aborted");
    }

    private static string Cell(object value)
    {
        if (value is float) return ((float)value).ToString("R", Inv);
        if (value is double) return ((double)value).ToString("R", Inv);
        return Convert.ToString(value, Inv);
    }
    private static string Join(params object[] values) { return string.Join(",", Array.ConvertAll(values, Cell)); }
    private static string V(Vector3 v) { return Join(v.X, v.Y, v.Z); }
    private static string Q(Quaternion v) { return Join(v.X, v.Y, v.Z, v.W); }
    private static int Bit(bool value) { return value ? 1 : 0; }
    private static Vector3 ParseVector(string[] parts, int i)
    {
        var xyz = new float[3];
        for (int n = 0; n < 3; ++n)
        {
            xyz[n] = float.Parse(parts[i+n], NumberStyles.Float, Inv);
            if (!(System.Math.Abs(xyz[n]) <= 100000)) throw new FormatException("Invalid coordinate.");
        }
        return new Vector3(xyz[0], xyz[1], xyz[2]);
    }

    private void ReadPlan(out string[] lines, out string pulsePlan)
    {
        plan.Clear();
        lines = File.ReadAllLines(Path.Combine(Input, "plan.csv"));
        if (lines.Length < 2 || lines.Length > 25) throw new FormatException("Expected 1 to 24 fixed rays.");
        string[] header = lines[0].Split(',');
        if (header.Length != 2 || header[0].Length == 0) throw new FormatException("Expected model,bone.");
        model = new Model(header[0]);
        boneName = header[1];
        for (int i = 1; i < lines.Length; ++i)
        {
            string[] row = lines[i].Split(',');
            if (row.Length != 9 || !System.Text.RegularExpressions.Regex.IsMatch(row[0], @"\A[A-Za-z0-9_-]+\z") ||
                plan.Exists(x => x.Name == row[0])) throw new FormatException("Expected a unique ray name and eight values.");
            Vector3 from = ParseVector(row, 1), to = ParseVector(row, 4);
            int mask = int.Parse(row[7], Inv), options = int.Parse(row[8], Inv);
            if (from == to || mask <= 0 || (mask & ~511) != 0 || (options & ~7) != 0)
                throw new FormatException("Invalid ray or mask.");
            plan.Add(new Ray { Name = row[0], From = from, To = to,
                Mask = (IntersectFlags)mask, Options = (ShapeTestOptions)options });
        }
        var pulseFile = Path.Combine(Input, "pulse.csv");
        pulsePlan = File.Exists(pulseFile) ? File.ReadAllText(pulseFile) : null;
        armed = pulsePlan != null;
        if (armed)
        {
            string[] pulse = pulsePlan.Trim().Split(',');
            if (pulse.Length != 7 || header[0] != "lab_articulated_proxy")
                throw new FormatException("Expected a pulse on the original articulated fixture.");
            impulseTick = int.Parse(pulse[0], Inv);
            impulse = ParseVector(pulse, 1);
            offset = ParseVector(pulse, 4);
            if (impulseTick < 60 || impulseTick >= IssueTicks - 60 || impulse.Length() > .5f || offset.Length() > .5f)
                throw new FormatException("Pulse exceeds the calibration envelope.");
        }
    }

    private static StreamWriter Open(string folder, string name, string header)
    {
        var writer = new StreamWriter(File.Open(Path.Combine(folder, name), FileMode.CreateNew, FileAccess.Write, FileShare.Read));
        writer.WriteLine(header);
        return writer;
    }

    private void OnKeyDown(object sender, KeyEventArgs key)
    {
        if (!key.Shift) return;
        if (key.KeyCode == Keys.F7 && samples == null && !allowHoldingKey)
        {
            allowHoldingKey = true;
            try
            {
                string[] planSnapshot;
                string pulseSnapshot;
                ReadPlan(out planSnapshot, out pulseSnapshot);
                string folder = Path.Combine(Input, DateTime.UtcNow.ToString("yyyyMMddTHHmmssfff'Z'", Inv));
                Directory.CreateDirectory(folder);
                File.WriteAllLines(Path.Combine(folder, "plan.csv"), planSnapshot);
                if (armed) File.WriteAllText(Path.Combine(folder, "pulse.csv"), pulseSnapshot);
                status = Open(folder, "run.csv", "event,host_hz,model_hash,probe_tick,pending");
                status.WriteLine(Join("begin", Stopwatch.Frequency, model.Hash, 0, 0));
                samples = Open(folder, "samples.csv", "tick,stage,frame0,ms0,h0,frame1,ms1,h1,handle,generation,archetype,collision_model,collision_area,lod_setting,collided,px,py,pz,qx,qy,qz,qw,vx,vy,vz,wx,wy,wz,cogx,cogy,cogz,bone_valid,bx,by,bz,bqx,bqy,bqz,bqw,cx,cy,cz,ox,oy,oz");
                rays = Open(folder, "rays.csv", "id,slot,mode,event,tick,frame0,ms0,h0,frame1,ms1,h1,ignore,status,hit,entity,material,x,y,z,nx,ny,nz");
                events = Open(folder, "events.csv", "event,tick,frame0,ms0,h0,frame1,ms1,h1,handle,generation,jx,jy,jz,rx,ry,rz");
                tick = pair = generation = 0;
                target = null;
                issueUntil = IssueTicks;
            }
            catch (Exception e)
            {
                File.AppendAllText(Path.Combine("scripts", "RageLabCampaign-errors.log"), e + Environment.NewLine);
                Close("start_error");
            }
        }
        else if (samples != null && key.KeyCode == Keys.F6) issueUntil = System.Math.Min(issueUntil, tick);
        else if (samples != null && key.KeyCode == Keys.F8)
        {
            Stamp stamp = Stamp.Read();
            events.WriteLine(Join("marker", tick, stamp.Csv(), stamp.Csv(), 0, generation, ",,,,,"));
        }
    }

    private void Close(string reason)
    {
        foreach (var writer in new[] {rays, samples, events})
        {
            if (writer == null) continue;
            try { writer.Dispose(); }
            catch (IOException) { reason = "capture_write_error"; }
        }
        var receipt = status;
        rays = samples = events = status = null;
        int unresolved = pending.Count;
        pending.Clear();
        if (receipt != null)
            using (receipt) receipt.WriteLine(Join(reason, Stopwatch.Frequency, model.Hash, tick, unresolved));
    }

    private void FindTarget()
    {
        if (target != null && target.Exists() && target.Model.Hash == model.Hash) return;
        target = null;
        if ((tick-1) % 8 != 0 || !model.IsLoaded) return;
        var props = World.GetAllProps(model);
        var vehicles = World.GetAllVehicles(model);
        if (props.Length + vehicles.Length != 1) return;
        target = props.Length == 1 ? (Entity)props[0] : vehicles[0];
        ++generation;
    }

    private void SampleScene(string stage)
    {
        Stamp before = Stamp.Read();
        Vector3 camera = Function.Call<Vector3>(Hash.GET_FINAL_RENDERED_CAM_COORD);
        Vector3 observer = Game.Player.Character.Position;
        bool loaded = model.IsLoaded, collisionModel = model.IsCollisionLoaded;
        Entity entity = target;
        var fields = new string[31];
        fields[0] = "0";
        fields[1] = Cell(generation);
        fields[2] = Cell(Bit(loaded));
        fields[3] = Cell(Bit(collisionModel));
        if (entity != null && entity.Exists() && entity.Model.Hash == model.Hash)
        {
            EntityBone bone = boneName.Length == 0 ? null : entity.Bones[boneName];
            bool boneValid = bone != null && bone.Index >= 0;
            string row = Join(entity.Handle, generation, Bit(loaded), Bit(collisionModel),
                Bit(Function.Call<bool>(Hash.HAS_COLLISION_LOADED_AROUND_ENTITY, entity.Handle)),
                entity.LodDistance, Bit(entity.HasCollided), V(entity.Position), Q(entity.Quaternion), V(entity.Velocity),
                V(Function.Call<Vector3>(Hash.GET_ENTITY_ROTATION_VELOCITY, entity.Handle)), V(entity.CenterOfGravityOffset),
                Bit(boneValid), boneValid ? V(bone.Position) : ",,", boneValid ? Q(bone.Quaternion) : ",,,");
            fields = row.Split(',');
        }
        Stamp after = Stamp.Read();
        samples.WriteLine(Join(tick, stage, before.Csv(), after.Csv(), string.Join(",", fields), V(camera), V(observer)));
    }

    private void Record(Request r, string activity, Stamp before, Stamp after, string code, ShapeTestResult result,
                        MaterialHash material)
    {
        bool hit = activity == "poll" && code == "Ready" && result.DidHit;
        Entity entity = null;
        bool hasEntity = hit && result.TryGetHitEntity(out entity);
        rays.WriteLine(Join(r.Id, r.Ray.Name, r.Sync ? "sync" : "async", activity, tick, before.Csv(), after.Csv(),
            r.Ignore, code, Bit(hit), hasEntity ? entity.Handle : 0, hit ? (uint)material : 0,
            hit ? V(result.HitPosition) : ",,", hit ? V(result.SurfaceNormal) : ",,"));
    }

    private bool Poll(Request r)
    {
        var before = Stamp.Read();
        ShapeTestResult result;
        MaterialHash material;
        var code = r.Handle.GetResultIncludingMaterial(out result, out material);
        Record(r, "poll", before, Stamp.Read(), code.ToString(), result, material);
        return code != ShapeTestStatus.NotReady;
    }

    private void Submit(int id, Ray ray, bool sync, Entity ignore)
    {
        var r = new Request { Id = id, Ray = ray, Sync = sync, Ignore = ignore.Handle };
        var before = Stamp.Read();
        r.Handle = sync ? ShapeTest.StartExpensiveSyncTestLOSProbe(ray.From, ray.To, ray.Mask, ignore, ray.Options) :
                          ShapeTest.StartTestLOSProbe(ray.From, ray.To, ray.Mask, ignore, ray.Options);
        Record(r, "issue", before, Stamp.Read(), r.Handle.IsRequestFailed ? "RequestFailed" : "issued",
               default(ShapeTestResult), default(MaterialHash));
        if (!r.Handle.IsRequestFailed && (!sync || !Poll(r))) pending.Add(r);
    }

    private void Pulse()
    {
        var before = Stamp.Read();
        string label = "no_eligible_target";
        if (target != null && target.Exists() && target.Model.Hash == model.Hash && !target.HasCollided &&
            World.GetAllProps(model).Length + World.GetAllVehicles(model).Length == 1)
        {
            label = "sham";
            if (impulse.Length() > 0)
            {
                label = "native_call";
                target.ApplyWorldForceWorldOffset(impulse, offset, ForceType.ExternalImpulse, false, false, false);
            }
        }
        events.WriteLine(Join(label, tick, before.Csv(), Stamp.Read().Csv(), target == null ? 0 : target.Handle,
                             generation, V(impulse), V(offset)));
    }

    private void Update(object sender, EventArgs args)
    {
        if (samples == null) return;
        ++tick;
        try
        {
            FindTarget();
            SampleScene("pre");
            for (int i = pending.Count - 1; i >= 0; --i)
                if (Poll(pending[i])) pending.RemoveAt(i);
            if (armed && tick == impulseTick && tick <= issueUntil) Pulse();
            if (tick <= issueUntil && tick % 2 == 0 && pending.Count <= Capacity - 2)
            {
                Ray ray = plan[pair % plan.Count];
                bool syncFirst = (pair / plan.Count) % 2 == 0;
                Entity ignore = Game.Player.Character;
                Submit(pair, ray, syncFirst, ignore);
                Submit(pair++, ray, !syncFirst, ignore);
            }
            SampleScene("post");
            if (tick % 16 == 0) { samples.Flush(); rays.Flush(); events.Flush(); status.Flush(); }
            if (tick >= issueUntil && pending.Count == 0) Close(issueUntil == IssueTicks ? "complete" : "stopped");
            else if (tick >= issueUntil + DrainTicks) Close("pending_at_drain_limit");
        }
        catch (Exception e)
        {
            File.AppendAllText(Path.Combine("scripts", "RageLabCampaign-errors.log"), e + Environment.NewLine);
            Close("capture_error");
        }
    }
}
