// Detached test of the real logger against scripted SHVDN return values.
using System;
using System.IO;
using System.Windows.Forms;
using GTA;
using GTA.Math;

namespace GTA.Math
{
    public struct Vector3
    {
        public float X, Y, Z;
        public Vector3(float x, float y, float z) { X = x; Y = y; Z = z; }
        public float Length() { return (float)System.Math.Sqrt(X*X+Y*Y+Z*Z); }
        public static bool operator ==(Vector3 a, Vector3 b) { return a.X == b.X && a.Y == b.Y && a.Z == b.Z; }
        public static bool operator !=(Vector3 a, Vector3 b) { return !(a == b); }
        public override bool Equals(object b) { return b is Vector3 && this == (Vector3)b; }
        public override int GetHashCode() { return X.GetHashCode() ^ Y.GetHashCode() ^ Z.GetHashCode(); }
    }
    public struct Quaternion { public float X, Y, Z, W; }
}

namespace GTA.Native
{
    public enum Hash { HAS_COLLISION_LOADED_AROUND_ENTITY, GET_ENTITY_ROTATION_VELOCITY, GET_FINAL_RENDERED_CAM_COORD }
    public static class Function
    {
        public static T Call<T>(Hash hash, params int[] handles)
        {
            return hash == Hash.HAS_COLLISION_LOADED_AROUND_ENTITY ? (T)(object)true : default(T);
        }
    }
}

namespace GTA
{
    public enum IntersectFlags { Objects = 16 }
    public enum ShapeTestOptions { None }
    public enum ShapeTestStatus { NonExistent, NotReady, Ready }
    public enum MaterialHash { Fixture = 17 }
    public enum ForceType { ExternalImpulse }
    public class Script
    {
        public int Interval;
        public event EventHandler Tick, Aborted;
        public event KeyEventHandler KeyDown, KeyUp;
        public void Press(Keys key)
        {
            var args = new KeyEventArgs(key | Keys.Shift);
            KeyDown(this, args);
            KeyUp(this, args);
        }
        public void Frame() { ++Game.FrameCount; Tick(this, EventArgs.Empty); }
        public void Abort() { Aborted(this, EventArgs.Empty); }
    }
    public struct Model
    {
        public int Hash;
        public Model(string unused) { Hash = 41; }
        public bool IsLoaded { get { return World.TargetAlive; } }
        public bool IsCollisionLoaded { get { return IsLoaded; } }
    }
    public class EntityBone
    {
        public int Index = 1;
        public Vector3 Position = new Vector3(0, 1, 0);
        public Quaternion Quaternion = new Quaternion { W = 1 };
    }
    public class Entity
    {
        public static int PulseCount;
        public int Handle = 18, LodDistance = 40;
        public Model Model = new Model("fixture");
        public Vector3 Position, Velocity, CenterOfGravityOffset;
        public Quaternion Quaternion = new Quaternion { W = 1 };
        public bool HasCollided;
        public bool Exists() { return World.TargetAlive; }
        public System.Collections.Generic.Dictionary<string,EntityBone> Bones =
            new System.Collections.Generic.Dictionary<string,EntityBone> { { "lab_knuckle", new EntityBone() } };
        public void ApplyWorldForceWorldOffset(Vector3 f, Vector3 r, ForceType kind, bool a, bool b, bool c)
        { ++PulseCount; }
    }
    public class Vehicle : Entity { }
    public class Prop : Entity { }
    public class Player { public Entity Character = new Entity { Handle = 55 }; }
    public static class Game
    {
        public static int FrameCount;
        public static int GameTime { get { return FrameCount*16; } }
        public static Player Player = new Player();
    }
    public static class World
    {
        public static bool TargetAlive = true;
        public static Prop Target = new Prop();
        public static Vehicle[] GetAllVehicles(Model m) { return new Vehicle[0]; }
        public static Prop[] GetAllProps(Model m) { return TargetAlive ? new[] { Target } : new Prop[0]; }
    }
    public struct ShapeTestResult
    {
        public bool DidHit;
        public Vector3 HitPosition, SurfaceNormal;
        public bool TryGetHitEntity(out Entity entity) { entity = World.Target; return DidHit; }
    }
    public struct ShapeTestHandle
    {
        public int ReadyFrame;
        public bool IsRequestFailed { get { return ReadyFrame == -1; } }
        public ShapeTestStatus GetResultIncludingMaterial(out ShapeTestResult r, out MaterialHash m)
        {
            r = new ShapeTestResult { DidHit = World.TargetAlive, HitPosition = new Vector3(-.05f,.08f,.05f),
                SurfaceNormal = new Vector3(-1,0,0) };
            m = MaterialHash.Fixture;
            return Game.FrameCount < ReadyFrame ? ShapeTestStatus.NotReady : ShapeTestStatus.Ready;
        }
    }
    public static class ShapeTest
    {
        public static bool Hold;
        public static ShapeTestHandle StartExpensiveSyncTestLOSProbe(Vector3 o, Vector3 d, IntersectFlags f, Entity e,
            ShapeTestOptions s) { return new ShapeTestHandle { ReadyFrame = Game.FrameCount }; }
        public static ShapeTestHandle StartTestLOSProbe(Vector3 o, Vector3 d, IntersectFlags f, Entity e,
            ShapeTestOptions s) { return new ShapeTestHandle { ReadyFrame = Hold ? int.MaxValue : Game.FrameCount+2 }; }
    }
}

internal static class ProbeHarness
{
    private static void Run(string output, bool hold)
    {
        Directory.CreateDirectory(output);
        Environment.CurrentDirectory = output;
        var scripts = Path.Combine("scripts", "RageLabCampaign");
        Directory.CreateDirectory(scripts);
        File.WriteAllText(Path.Combine(scripts, "plan.csv"), "lab_articulated_proxy,lab_knuckle\nroot,-2,.08,.05,2,.08,.05,16,0\n");
        if (!hold) File.WriteAllText(Path.Combine(scripts, "pulse.csv"), "90,0.2,0,0,0,0.1,0");
        Entity.PulseCount = Game.FrameCount = 0;
        ShapeTest.Hold = hold;
        var probe = new CampaignProbe();
        probe.Press(Keys.F7);
        for (int i = 1; i < 680; ++i)
        {
            World.TargetAlive = i < 20 || i > 40;
            if (i == 45) probe.Press(Keys.F8);
            probe.Frame();
        }
        if (Entity.PulseCount != (hold ? 0 : 1)) throw new InvalidOperationException("Unexpected pulse count.");
        probe.Abort();
    }

    private static void Main(string[] args)
    {
        string root = Path.GetFullPath(args[0]);
        Run(Path.Combine(root, "normal"), false);
        Run(Path.Combine(root, "blocked"), true);
    }
}
