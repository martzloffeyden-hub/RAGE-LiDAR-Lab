using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Windows.Forms;
using GTA;
using GTA.Math;
using GTA.Native;

// Optional story-mode telemetry. Loading the script alone starts no probe.
public sealed class RageBoundaryProbe : Script
{
    private sealed class Request
    {
        public ShapeTestHandle Handle;
        public Vector3 Origin, Target;
        public int Pair, SubmitFrame, SubmitTime, Options;
        public bool ReportedStall;
    }

    private const int Pairs = 12, Capacity = 4, StallFrames = 120;
    private readonly List<Request> pending = new List<Request>(Capacity);
    private StreamWriter output;
    private int frame, pairsIssued;
    private bool stoppedSubmitting;

    public RageBoundaryProbe()
    {
        Interval = 0;
        KeyDown += Begin;
        Tick += Update;
        Aborted += delegate { Close(); };
    }

    private void Begin(object sender, KeyEventArgs args)
    {
        if (args.KeyCode != Keys.F9 || !args.Shift || output != null) return;
        string directory = Path.Combine("scripts", "RageLabTelemetry");
        Directory.CreateDirectory(directory);
        string stamp = DateTime.UtcNow.ToString("yyyyMMdd-HHmmss-fff", CultureInfo.InvariantCulture);
        output = new StreamWriter(new FileStream(Path.Combine(directory, "shape-" + stamp + ".csv"), FileMode.CreateNew));
        output.WriteLine("pair,options,submit_frame,read_frame,submit_game_ms,read_game_ms,status,hit,has_hit_entity,material,origin_x,origin_y,origin_z,target_x,target_y,target_z,hit_x,hit_y,hit_z,normal_x,normal_y,normal_z");
        pairsIssued = 0;
        stoppedSubmitting = false;
    }

    private void Close()
    {
        if (output == null) return;
        output.Dispose();
        output = null;
    }

    private void Record(Request request, int now, string status, ShapeTestResult result, MaterialHash material)
    {
        bool validHit = status == "Ready" && result.DidHit;
        Entity entity;
        bool hasEntity = validHit && result.TryGetHitEntity(out entity);
        output.WriteLine(String.Format(CultureInfo.InvariantCulture,
            "{0},{1},{2},{3},{4},{5},{6},{7},{8},{9:X8},{10:R},{11:R},{12:R},{13:R},{14:R},{15:R},{16:R},{17:R},{18:R},{19:R},{20:R},{21:R}",
            request.Pair, request.Options, request.SubmitFrame, frame, request.SubmitTime, now, status, validHit ? 1 : 0,
            hasEntity ? 1 : 0, validHit ? (uint)material : 0,
            request.Origin.X, request.Origin.Y, request.Origin.Z, request.Target.X, request.Target.Y, request.Target.Z,
            result.HitPosition.X, result.HitPosition.Y, result.HitPosition.Z,
            result.SurfaceNormal.X, result.SurfaceNormal.Y, result.SurfaceNormal.Z));
    }

    private void Submit(Entity ignore, Vector3 from, Vector3 to, ShapeTestOptions options, int now)
    {
        Request request = new Request {
            Pair = pairsIssued, Options = (int)options, Origin = from, Target = to,
            SubmitFrame = frame, SubmitTime = now,
            Handle = ShapeTest.StartTestLOSProbe(from, to, IntersectFlags.Everything, ignore, options)
        };
        if (request.Handle.IsRequestFailed)
            Record(request, now, "RequestFailed", default(ShapeTestResult), default(MaterialHash));
        else
            pending.Add(request);
    }

    private void Update(object sender, EventArgs args)
    {
        ++frame;
        if (output == null) return;
        int now = Game.GameTime;
        for (int i = pending.Count - 1; i >= 0; --i)
        {
            Request request = pending[i];
            ShapeTestResult result;
            MaterialHash material;
            ShapeTestStatus status = request.Handle.GetResultIncludingMaterial(out result, out material);
            if (status == ShapeTestStatus.NotReady)
            {
                if (!request.ReportedStall && frame - request.SubmitFrame >= StallFrames)
                {
                    Record(request, now, "PendingAtLimit", default(ShapeTestResult), default(MaterialHash));
                    output.Flush();
                    request.ReportedStall = true;
                    stoppedSubmitting = true;
                }
                continue;
            }
            Record(request, now, status.ToString(), result, material);
            pending.RemoveAt(i);
        }
        if (!stoppedSubmitting && pairsIssued < Pairs && pending.Count <= Capacity - 2)
        {
            Ped ped = Game.Player.Character;
            Entity ignore = (Entity)ped.CurrentVehicle ?? ped;
            Vector3 from = GameplayCamera.Position;
            Vector3 to = from + GameplayCamera.Direction * 30f;
            Submit(ignore, from, to, (ShapeTestOptions)0, now);
            Submit(ignore, from, to, ShapeTestOptions.Default, now);
            ++pairsIssued;
        }
        if ((stoppedSubmitting || pairsIssued == Pairs) && pending.Count == 0) Close();
    }
}
