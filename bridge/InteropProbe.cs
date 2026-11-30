using System;
using System.Globalization;
using System.Runtime.InteropServices;

internal static unsafe class InteropProbe
{
    [StructLayout(LayoutKind.Sequential)]
    private struct Vec3
    {
        public double X, Y, Z;
        public Vec3(double x, double y, double z) { X = x; Y = y; Z = z; }
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct Node
    {
        public Vec3 Position, Velocity;
        public double Mass;
        public Node(double x, double y, double z, double speed)
        {
            Position = new Vec3(x, y, z);
            Velocity = new Vec3(speed, 0, 0);
            Mass = 1;
        }
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct Face { public uint A, B, C; }

    [StructLayout(LayoutKind.Sequential)]
    private struct Binding
    {
        public fixed uint Nodes[4];
        public fixed double Weights[4];
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct Surface
    {
        public Binding* Bindings;
        public uint VertexCount;
        public Face* Faces;
        public uint FaceCount;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct Model
    {
        public Node* Nodes;
        public uint NodeCount;
        public IntPtr Beams;
        public uint BeamCount;
        public IntPtr Tetrahedra;
        public uint TetCount;
        public Surface Visual, Collision;
        public IntPtr World;
        public uint WorldCount;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct Step
    {
        public double Dt;
        public Vec3 Gravity;
        public double Friction, MinimumTetRatio;
        public uint Iterations;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct Stats
    {
        public Vec3 WorldImpulse, Momentum;
        public double Kinetic, Elastic, GravityPotential, ReleasedElastic, MinSignedVolume, MaxDepth;
        public uint Contacts, NewBreaks, ChangedRest, Inverted;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct Hit
    {
        public double Distance;
        public Vec3 Point, Normal;
        public uint Face;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct Triangle
    {
        public uint A, B, C, SurfaceId;
        public float Reflectance, Transmission;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct Pose
    {
        public Vec3 Position;
        public double Qx, Qy, Qz, Qw;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct Instance
    {
        public uint InstanceId, MeshId;
        public Pose Start, End;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct Ray
    {
        public ulong Time;
        public Vec3 Origin, Direction;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct Optics { public double MinRange, MaxRange, MinSignal; }

    [StructLayout(LayoutKind.Sequential)]
    private struct Echo
    {
        public double Distance, Signal;
        public Vec3 Normal;
        public uint InstanceId, SurfaceId;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct Result
    {
        public uint Flags, EchoCount;
        public Echo First, Second, Third, Fourth;
    }

    private const string SoftBody = "SoftBodyCore.dll";
    private const string Lidar = "lidar_lab.dll";
    private const uint Visual = 0, Collision = 1;
    private const ulong Start = 1000000000, Interval = 8333334, End = Start + Interval;
    private const CallingConvention Cdecl = CallingConvention.Cdecl;

    [DllImport(SoftBody, CallingConvention = Cdecl)] private static extern uint sb_abi_version();
    [DllImport(SoftBody, CallingConvention = Cdecl)] private static extern int sb_create(Model* model, IntPtr* core);
    [DllImport(SoftBody, CallingConvention = Cdecl)] private static extern void sb_destroy(IntPtr core);
    [DllImport(SoftBody, CallingConvention = Cdecl)] private static extern int sb_step(IntPtr core, Step* step, Stats* stats);
    [DllImport(SoftBody, CallingConvention = Cdecl)] private static extern int sb_add_impulse(IntPtr core, uint node, Vec3 impulse);
    [DllImport(SoftBody, CallingConvention = Cdecl)] private static extern int sb_copy_vertices(IntPtr core, uint surface, Vec3* output, uint count);
    [DllImport(SoftBody, CallingConvention = Cdecl)] private static extern int sb_raycast(IntPtr core, uint surface, Vec3 origin, Vec3 direction, double maxDistance, Hit* output);

    [DllImport(Lidar, CallingConvention = Cdecl)] private static extern IntPtr lv_create();
    [DllImport(Lidar, CallingConvention = Cdecl)] private static extern void lv_destroy(IntPtr scene);
    [DllImport(Lidar, CallingConvention = Cdecl)] private static extern int lv_add_mesh(IntPtr scene, Vec3* vertices, uint count, Triangle* triangles, uint trianglesCount, uint* mesh);
    [DllImport(Lidar, CallingConvention = Cdecl)] private static extern int lv_set_snapshot(IntPtr scene, ulong begin, ulong end, Instance* instances, uint count);
    [DllImport(Lidar, CallingConvention = Cdecl)] private static extern int lv_refit_snapshot(IntPtr scene, ulong begin, ulong end, Instance* instances, uint count);
    [DllImport(Lidar, CallingConvention = Cdecl)] private static extern int lv_update_mesh_vertices(IntPtr scene, uint mesh, Vec3* start, Vec3* end, uint count, ulong begin, ulong finish);
    [DllImport(Lidar, CallingConvention = Cdecl)] private static extern int lv_trace(IntPtr scene, Ray* rays, uint count, Optics* optics, Result* result);

    private static void Check(bool condition, string message)
    {
        if (!condition) throw new InvalidOperationException(message);
    }

    private static void Ok(int code, string method) { Check(code == 0, method + " returned " + code); }

    private static void Near(double actual, double expected, string value)
    {
        Check(Math.Abs(actual - expected) <= 1e-8,
            String.Format(CultureInfo.InvariantCulture, "{0} expected {1:G17}, got {2:G17}", value, expected, actual));
    }

    private static IntPtr CreatePlate()
    {
        Node* nodes = stackalloc Node[4];
        nodes[0] = new Node(4, -1, -1, 12);
        nodes[1] = new Node(4, -1, 1, 24);
        nodes[2] = new Node(4, 1, -1, 36);
        nodes[3] = new Node(4.05, -1, -1, 18);
        Binding* bindings = stackalloc Binding[6];
        for (int i = 0; i < 6; ++i)
        {
            bindings[i] = new Binding();
            bindings[i].Nodes[0] = i == 3 ? 3u : (uint)(i % 3);
            bindings[i].Weights[0] = 1;
        }
        Face face = new Face { A = 0, B = 1, C = 2 };
        Surface collision = new Surface { Bindings = bindings, VertexCount = 3, Faces = &face, FaceCount = 1 };
        Surface visual = collision;
        visual.Bindings = bindings + 3;
        Model model = new Model { Nodes = nodes, NodeCount = 4, Visual = visual, Collision = collision };
        IntPtr core = IntPtr.Zero;
        Ok(sb_create(&model, &core), "sb_create");
        Check(core != IntPtr.Zero, "sb_create returned no handle");
        return core;
    }

    private static void Run(IntPtr core, IntPtr scene)
    {
        Vec3 origin = new Vec3(0, -.5, -.5), direction = new Vec3(1, 0, 0);
        Vec3* first = stackalloc Vec3[3];
        Vec3* last = stackalloc Vec3[3];
        Hit hit = new Hit();
        Ok(sb_copy_vertices(core, Visual, first, 3), "visual start");
        Ok(sb_raycast(core, Collision, origin, direction, 10, &hit), "collision start");
        Near(hit.Distance, 4, "collision start");

        var step = new Step { Dt = Interval * 1e-9, Iterations = 4 };
        Stats stats = new Stats();
        Ok(sb_step(core, &step, &stats), "sb_step");
        Ok(sb_copy_vertices(core, Visual, last, 3), "visual end");
        Ok(sb_raycast(core, Collision, origin, direction, 10, &hit), "collision end");
        double collisionEnd = 4 + 21 * step.Dt;
        Near(hit.Distance, collisionEnd, "collision end");
        Ok(sb_raycast(core, Visual, origin, direction, 10, &hit), "visual end");
        double visualEnd = 4.025 + 24 * step.Dt;
        Near(hit.Distance, visualEnd, "visual end");

        Triangle frontFace = new Triangle { A = 0, B = 1, C = 2, SurfaceId = 10, Reflectance = .2f, Transmission = .6f };
        uint front = 0, back = 0;
        Ok(lv_add_mesh(scene, first, 3, &frontFace, 1, &front), "add front");
        Vec3* wall = stackalloc Vec3[3];
        wall[0] = new Vec3(6, -1, -1);
        wall[1] = new Vec3(6, -1, 1);
        wall[2] = new Vec3(6, 1, -1);
        Triangle backFace = new Triangle { A = 0, B = 1, C = 2, SurfaceId = 20, Reflectance = .8f };
        Ok(lv_add_mesh(scene, wall, 3, &backFace, 1, &back), "add back");
        Pose identity = new Pose { Qw = 1 };
        Instance* instances = stackalloc Instance[2];
        instances[0] = new Instance { InstanceId = 71, MeshId = front, Start = identity, End = identity };
        instances[1] = new Instance { InstanceId = 72, MeshId = back, Start = identity, End = identity };
        Ok(lv_set_snapshot(scene, Start, End, instances, 2), "publish poses");
        Ok(lv_update_mesh_vertices(scene, front, first, last, 3, Start, End), "publish geometry");
        Check(lv_update_mesh_vertices(scene, front, first, last, 2, Start, End) == -1, "wrong vertex count accepted");
        instances[0].End.Position = new Vec3(.25, 0, 0);
        Ok(lv_refit_snapshot(scene, Start, End, instances, 2), "refit poses");
        instances[0].InstanceId = 900;
        Check(lv_refit_snapshot(scene, Start, End, instances, 2) == -1, "incompatible instance accepted");

        // The writer must own copies of both endpoints.
        first[0].X = last[0].X = 100;
        Ray* rays = stackalloc Ray[5];
        for (int i = 0; i < 3; ++i)
            rays[i] = new Ray { Time = Start + (ulong)i * Interval / 2, Origin = origin, Direction = direction };
        rays[3] = new Ray { Time = Start - 1, Origin = origin, Direction = direction };
        rays[4] = new Ray { Time = End + 1, Origin = origin, Direction = direction };
        Optics optics = new Optics { MinRange = .1, MaxRange = 10, MinSignal = 1e-6 };
        Result* results = stackalloc Result[5];
        Ok(lv_trace(scene, rays, 5, &optics, results), "batch trace");
        Console.WriteLine("case,relative_ns,visual_echo_m,back_echo_m,collision_m,bias_m,flags");
        for (int i = 0; i < 3; ++i)
        {
            Result r = results[i];
            Check(r.Flags == 0 && r.EchoCount == 2, "expected two echoes");
            Near(r.First.Distance, 4.025 + (visualEnd + .25 - 4.025) * i / 2, "visual echo");
            Near(r.Second.Distance, 6, "back echo");
            Check(r.First.InstanceId == 71 && r.First.SurfaceId == 10 &&
                r.Second.InstanceId == 72 && r.Second.SurfaceId == 20, "echo provenance");
            Console.WriteLine("ray_{0},{1},{2:F9},{3:F9},,,{4}", i, rays[i].Time - Start, r.First.Distance, r.Second.Distance, r.Flags);
        }
        for (int i = 3; i < 5; ++i)
        {
            Check(results[i].Flags == 2 && results[i].EchoCount == 0, "accepted a stale shot");
            Console.WriteLine("ray_{0},{1},,,,,{2}", i, (long)rays[i].Time - (long)Start, results[i].Flags);
        }
        Console.WriteLine("local_start,0,,,4.000000000,,0");
        Console.WriteLine("local_end,{0},{1:F9},,{2:F9},,0", Interval, visualEnd, collisionEnd);

        Vec3* middle = stackalloc Vec3[3];
        Ok(sb_copy_vertices(core, Visual, first, 3), "second window start");
        step.Dt *= .5;
        Ok(sb_step(core, &step, &stats), "first half step");
        Ok(sb_copy_vertices(core, Visual, middle, 3), "middle vertices");
        Ok(sb_raycast(core, Visual, origin, direction, 10, &hit), "middle oracle");
        Ok(sb_add_impulse(core, 3, new Vec3(48, 0, 0)), "middle impulse");
        Ok(sb_step(core, &step, &stats), "second half step");
        Ok(sb_copy_vertices(core, Visual, last, 3), "second window end");
        instances[0].InstanceId = 71;
        instances[0].End = identity;
        ulong eventTime = End + Interval / 2;
        Ray middleRay = new Ray { Time = eventTime, Origin = origin, Direction = direction };
        Ok(lv_update_mesh_vertices(scene, front, first, last, 3, End, End + Interval), "coarse vertex window");
        Ok(lv_refit_snapshot(scene, End, End + Interval, instances, 2), "coarse pose window");
        Ok(lv_trace(scene, &middleRay, 1, &optics, results), "coarse trace");
        double coarseError = results[0].First.Distance - hit.Distance;
        Check(results[0].Flags == 0 && results[0].EchoCount == 2, "coarse echo missing");
        Near(coarseError, step.Dt * 12, "coarse midpoint bias");
        Ok(lv_update_mesh_vertices(scene, front, first, middle, 3, End, eventTime), "piecewise vertex window");
        Ok(lv_refit_snapshot(scene, End, eventTime, instances, 2), "piecewise pose window");
        Ok(lv_trace(scene, &middleRay, 1, &optics, results), "piecewise trace");
        Check(results[0].Flags == 0 && results[0].EchoCount == 2, "piecewise echo missing");
        double piecewiseError = results[0].First.Distance - hit.Distance;
        Near(piecewiseError, 0, "piecewise midpoint bias");
        Console.WriteLine("coarse_clock,{0},,,,{1:F9},0", Interval / 2, coarseError);
        Console.WriteLine("piecewise_clock,{0},,,,{1:F9},0", Interval / 2, piecewiseError);
    }

    private static int Main()
    {
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        IntPtr core = IntPtr.Zero, scene = IntPtr.Zero;
        try
        {
            Check(IntPtr.Size == 8 && sizeof(Vec3) == 24 && sizeof(Node) == 56 &&
                sizeof(Face) == 12 && sizeof(Binding) == 48 && sizeof(Surface) == 32 &&
                sizeof(Model) == 128 && sizeof(Step) == 56 && sizeof(Stats) == 112 &&
                sizeof(Hit) == 64 && sizeof(Triangle) == 24 && sizeof(Pose) == 56 &&
                sizeof(Instance) == 120 && sizeof(Ray) == 56 && sizeof(Optics) == 24 &&
                sizeof(Echo) == 48 && sizeof(Result) == 200, "unexpected Windows x64 layout");
            Check(sb_abi_version() == 1, "unknown SoftBody ABI");
            core = CreatePlate();
            scene = lv_create();
            Check(scene != IntPtr.Zero, "lv_create returned no handle");
            Run(core, scene);
            return 0;
        }
        catch (Exception e)
        {
            Console.Error.WriteLine(e.Message);
            return 1;
        }
        finally
        {
            if (scene != IntPtr.Zero) lv_destroy(scene);
            if (core != IntPtr.Zero) sb_destroy(core);
        }
    }
}
