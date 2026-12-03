using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Windows.Forms;
using GTA;
using GTA.Math;
using GTA.Native;

// Optional story-mode telemetry. Loading the script alone starts no probe.
public sealed class RageBoundaryProbe : Script
{
    private struct Stamp
    {
        public int ScriptTick, GameFrame, GameMs;
        public long HostTick;

        public string Csv()
        {
            return string.Format(CultureInfo.InvariantCulture, "{0},{1},{2},{3}",
                                 ScriptTick, GameFrame, GameMs, HostTick);
        }
    }

    private sealed class Request
    {
        public ShapeTestHandle Handle;
        public Vector3 Origin, Target;
        public int Pair, Options, IgnoreHandle;
        public Stamp IssueBefore, IssueAfter, LastPending;
        public bool ReportedStall, SawPending;
    }

    private const int Pairs = 12, Capacity = 4;
    internal const uint StallTicks = 120, DrainTicks = 360;
    private readonly List<Request> pending = new List<Request>(Capacity);
    private StreamWriter output;
    private int frame, pairsIssued;
    private bool stoppedSubmitting, unresolvedDrain;

    public RageBoundaryProbe()
    {
        Interval = 0;
        KeyDown += Begin;
        Tick += Update;
        Aborted += delegate { Close(); };
    }

    private void Begin(object sender, KeyEventArgs args)
    {
        if (args.KeyCode != Keys.F9 || !args.Shift || output != null || unresolvedDrain) return;
        string directory = Path.Combine("scripts", "RageLabTelemetry");
        Directory.CreateDirectory(directory);
        string stamp = DateTime.UtcNow.ToString("yyyyMMdd-HHmmss-fff", CultureInfo.InvariantCulture);
        output = new StreamWriter(new FileStream(Path.Combine(directory, "shape-" + stamp + ".csv"), FileMode.CreateNew));
        output.WriteLine("pair,options,submit_frame,read_frame,submit_game_ms,read_game_ms,status,hit,has_hit_entity,material,origin_x,origin_y,origin_z,target_x,target_y,target_z,hit_x,hit_y,hit_z,normal_x,normal_y,normal_z," +
            "issue_before_tick,issue_before_frame,issue_before_ms,issue_before_host," +
            "issue_after_tick,issue_after_frame,issue_after_ms,issue_after_host," +
            "read_before_tick,read_before_frame,read_before_ms,read_before_host," +
            "read_after_tick,read_after_frame,read_after_ms,read_after_host," +
            "last_pending_tick,last_pending_frame,last_pending_ms,last_pending_host,host_hz,ignore_handle,hit_handle");
        pairsIssued = 0;
        stoppedSubmitting = false;
    }

    private void Close()
    {
        if (output == null) return;
        output.Dispose();
        output = null;
    }

    private Stamp Sample()
    {
        return new Stamp {ScriptTick = frame, GameFrame = Game.FrameCount,
                          GameMs = Game.GameTime, HostTick = Stopwatch.GetTimestamp()};
    }

    // Keep diagnostic labels tied to the script clock. A pending observation is
    // evidence about response availability at a poll.
    internal static string PendingDiagnostic(int issued, int observed, bool reportedStall)
    {
        uint age = unchecked((uint)(observed - issued));
        if (age >= DrainTicks) return "UnresolvedAtDrainLimit";
        if (!reportedStall && age >= StallTicks) return "PendingAtLimit";
        return null;
    }

    private void Record(Request request, Stamp before, Stamp after, string status,
                        ShapeTestResult result, MaterialHash material)
    {
        bool validHit = status == "Ready" && result.DidHit;
        Entity entity = null;
        bool hasEntity = validHit && result.TryGetHitEntity(out entity);
        Vector3 position = validHit ? result.HitPosition : default(Vector3);
        Vector3 normal = validHit ? result.SurfaceNormal : default(Vector3);
        output.Write(String.Format(CultureInfo.InvariantCulture,
            "{0},{1},{2},{3},{4},{5},{6},{7},{8},{9:X8},{10:R},{11:R},{12:R},{13:R},{14:R},{15:R},{16:R},{17:R},{18:R},{19:R},{20:R},{21:R}",
            request.Pair, request.Options, request.IssueBefore.ScriptTick, after.ScriptTick,
            request.IssueBefore.GameMs, after.GameMs, status, validHit ? 1 : 0,
            hasEntity ? 1 : 0, validHit ? (uint)material : 0,
            request.Origin.X, request.Origin.Y, request.Origin.Z, request.Target.X, request.Target.Y, request.Target.Z,
            position.X, position.Y, position.Z, normal.X, normal.Y, normal.Z));
        output.WriteLine("," + request.IssueBefore.Csv() + "," + request.IssueAfter.Csv() +
                         "," + before.Csv() + "," + after.Csv() + "," +
                         (request.SawPending ? request.LastPending.Csv() : ",,,") + "," +
                         string.Format(CultureInfo.InvariantCulture, "{0},{1},{2}",
                                       Stopwatch.Frequency, request.IgnoreHandle, hasEntity ? entity.Handle : 0));
    }

    private void Submit(Entity ignore, Vector3 from, Vector3 to, ShapeTestOptions options)
    {
        Request request = new Request {
            Pair = pairsIssued, Options = (int)options, Origin = from, Target = to,
            IgnoreHandle = ignore == null ? 0 : ignore.Handle,
            IssueBefore = Sample()
        };
        request.Handle = ShapeTest.StartTestLOSProbe(from, to, IntersectFlags.Everything, ignore, options);
        request.IssueAfter = Sample();
        if (request.Handle.IsRequestFailed)
            Record(request, request.IssueBefore, request.IssueAfter, "RequestFailed",
                   default(ShapeTestResult), default(MaterialHash));
        else
            pending.Add(request);
    }

    private void Update(object sender, EventArgs args)
    {
        frame = unchecked(frame + 1);
        if (output == null) return;
        for (int i = pending.Count - 1; i >= 0; --i)
        {
            Request request = pending[i];
            ShapeTestResult result;
            MaterialHash material;
            Stamp before = Sample();
            ShapeTestStatus status = request.Handle.GetResultIncludingMaterial(out result, out material);
            Stamp after = Sample();
            if (status == ShapeTestStatus.NotReady)
            {
                request.SawPending = true;
                request.LastPending = after;
                string diagnostic = PendingDiagnostic(request.IssueBefore.ScriptTick, after.ScriptTick,
                                                      request.ReportedStall);
                if (diagnostic != null)
                {
                    Record(request, before, after, diagnostic, default(ShapeTestResult), default(MaterialHash));
                    output.Flush();
                    request.ReportedStall = true;
                    stoppedSubmitting = true;
                    if (diagnostic == "UnresolvedAtDrainLimit")
                    {
                        pending.RemoveAt(i);
                        unresolvedDrain = true;
                    }
                }
                continue;
            }
            Record(request, before, after, status.ToString(), result, material);
            pending.RemoveAt(i);
        }
        if (!stoppedSubmitting && pairsIssued < Pairs && pending.Count <= Capacity - 2)
        {
            Ped ped = Game.Player.Character;
            Entity ignore = (Entity)ped.CurrentVehicle ?? ped;
            Vector3 from = GameplayCamera.Position;
            Vector3 to = from + GameplayCamera.Direction * 30f;
            Submit(ignore, from, to, (ShapeTestOptions)0);
            Submit(ignore, from, to, ShapeTestOptions.Default);
            ++pairsIssued;
        }
        if ((stoppedSubmitting || pairsIssued == Pairs) && pending.Count == 0) Close();
    }
}
