using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using LidarV;

internal static class ManagedChecks
{
    private static void Check(bool success, string message)
    {
        if (!success) throw new InvalidOperationException(message);
    }

    private static List<Firing> Generate(ScanPattern pattern, double begin, double end, int budget)
    {
        List<Firing> rays = new List<Firing>();
        pattern.Generate(begin, end, budget, new Rng(53), rays);
        return rays;
    }

    private static Tuple<double,int> Key(Firing ray)
    {
        return Tuple.Create(ray.T, ray.Channel);
    }

    private static double Next(double time)
    {
        return BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(time) + 1);
    }

    private static int Clock(bool legacy)
    {
        int failures = 0, windows = 0, outside = 0, missing = 0, thinned = 0;
        foreach (SensorProfile p in new[] {Profiles.Vlp16(), Profiles.Hdl32(), Profiles.Hdl64(), Profiles.Os1()})
        {
            ScanPattern pattern = new ScanPattern(p);
            foreach (int k in new[] {0, 3, 113, 1907, 1000001, 150000003})
            {
                for (int c = 0; c < p.Channels; c++)
                {
                    double first = k*p.ColumnPeriod + p.FireUs[c]*1e-6;
                    double second = (k+2)*p.ColumnPeriod + p.FireUs[(c+3)%p.Channels]*1e-6;
                    foreach (double split in new[] { first, Next(first) })
                    {
                        double begin = Math.Max(0, first - .37*p.ColumnPeriod);
                        var expected = new HashSet<Tuple<double,int>>();
                        for (int col = Math.Max(0, k-2); col <= k+4; col++)
                            for (int i = 0; i < p.Channels; i++)
                            {
                                double t = col*p.ColumnPeriod + p.FireUs[i]*1e-6;
                                if (begin <= t && t < second) expected.Add(Tuple.Create(t, i));
                            }
                        var combined = new HashSet<Tuple<double,int>>();
                        foreach (var range in new[] {Tuple.Create(begin, split), Tuple.Create(split, second)})
                        {
                            var full = Generate(pattern, range.Item1, range.Item2, 4096);
                            var few = Generate(pattern, range.Item1, range.Item2, 3);
                            var exact = new HashSet<Tuple<double,int>>();
                            foreach (var ray in full)
                            {
                                if (!combined.Add(Key(ray))) failures++;
                                exact.Add(Key(ray));
                                if (ray.T < range.Item1 || ray.T >= range.Item2) outside++;
                            }
                            double last = double.NegativeInfinity;
                            foreach (var ray in few)
                            {
                                if (!legacy) Check(exact.Contains(Key(ray)) && last <= ray.T, "invalid thinned firing");
                                last = ray.T;
                            }
                            if (!legacy) Check(few.Count == Math.Min(3, exact.Count), "thinned budget");
                            if (few.Count < full.Count) thinned++;
                            windows++;
                        }
                        foreach (var wanted in expected) if (!combined.Contains(wanted)) missing++;
                        if (!combined.SetEquals(expected)) failures++;
                    }
                }
            }
        }
        Console.WriteLine("clock windows={0} thinned={1} outside={2} missing={3} mismatches={4}",
                          windows, thinned, outside, missing, failures);
        Check(legacy ? outside > 0 && missing > 0 : outside == 0 && missing == 0 && failures == 0,
              "interleaved rotating firing oracle");
        return windows;
    }

#if CURRENT
    private static void SweepEdges()
    {
        int checks = 0;
        foreach (double period in new[] {.1, 1.0, .03, 1.0/17})
            foreach (long index in new[] {1L, 3, 5, 37, 1024, 99999, 150000003})
            {
                double at = index*period;
                double previous = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(at)-1);
                Check(ScanPattern.SweepIndex(previous, period) == index-1, "one ULP before sweep");
                Check(ScanPattern.SweepIndex(at, period) == index, "exact sweep start");
                Check(ScanPattern.SweepIndex(Next(at), period) == index, "one ULP after sweep");
                checks += 3;
            }
        Console.WriteLine("sweep boundary controls=" + checks);
    }

    private static void NativeGate()
    {
        NHit oldHit = new NHit {Status = 2, Hit = 1, X = 77};
        NHit oldMiss = new NHit {Status = 2, X = 77};
        Check(!ShapeBatch.IsReady(-1, 1, oldHit), "global failure with old hit");
        Check(!ShapeBatch.IsReady(0, 1, oldMiss), "short batch with old miss");
        Check(!ShapeBatch.IsReady(2, 1, oldHit), "overlong batch");
        Check(!ShapeBatch.IsReady(1, 1, new NHit {Status=1, Hit=1}), "pending is distinct from hit");
        Check(!ShapeBatch.IsReady(1, 1, new NHit {Status=0, Hit=1}), "invalid is distinct from hit");
        Check(ShapeBatch.IsReady(1, 1, oldHit) && ShapeBatch.IsReady(1, 1, oldMiss), "ready hit and miss");
        Console.WriteLine("native gate controls=6");
    }

    private static Pose At(float x)
    {
        return new Pose {O = new V3(x,0,0), R = new V3(1,0,0), F = new V3(0,1,0), U = new V3(0,0,1)};
    }

    private static void Recording(string output)
    {
        SensorProfile profile = Profiles.Vlp16();
        var points = new List<SensorSample> { new SensorSample { X = 2, Time = .09f } };
        var ok = new Recorder(Path.Combine(output, "commit"), profile, At(0), "fixture");
        ok.Sweep(points, .09, At(9));
        ok.Sweep(points, .12, At(12));
        ok.Map(new LidarPoint {World = new V3(2,1,0)});
        ok.Dispose();
        Check(ok.Frames == 2 && ok.Points == 2 && ok.DroppedSweeps == 0 && ok.DroppedMapPoints == 0, "capture commits");
        var track = File.ReadAllLines(Path.Combine(ok.Dir, "trajectoire_tum.txt"));
        Check(track.Length == 3 && track[1].StartsWith("0.090000 9.0000 ") &&
              track[2].StartsWith("0.120000 12.0000 "), "timestamp and pose share one observation");
        Check(Directory.GetFiles(Path.Combine(ok.Dir, "balayages"), "*.pcd").Length == 2, "PCD per TUM row");
        Check(File.Exists(Path.Combine(ok.Dir, "carte_monde.ply")), "drained map");
        var bad = new Recorder(Path.Combine(output, "failure"), profile, At(0), "fixture");
        Directory.CreateDirectory(Path.Combine(bad.Dir, "balayages", "000000.pcd"));
        bad.Sweep(points, .1, At(10));
        bool errno = false;
        try { bad.Dispose(); }
        catch (IOException error) { errno = error.InnerException != null; }
        Check(errno && bad.Frames == 0 && bad.Points == 0, "writer failure is observable and not committed");
        Console.WriteLine("recorder commit and injected write failure passed");
    }
#endif

    public static void Main(string[] args)
    {
        Clock(args[0] == "legacy");
#if CURRENT
        SweepEdges();
        NativeGate();
        Recording(args[0]);
#endif
    }
}
