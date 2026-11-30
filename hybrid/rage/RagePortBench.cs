using System;
using System.Collections.Generic;
using System.Globalization;
using GTA;
using GTA.Math;
using RageLab;

// The test build defines its own host surface and loads no game or wrapper.
namespace GTA.Math
{
    public struct Vector3
    {
        public readonly float X, Y, Z;
        public Vector3(float x, float y, float z) { X = x; Y = y; Z = z; }
    }

    public struct Quaternion
    {
        public readonly float X, Y, Z, W;
        public Quaternion(float x, float y, float z, float w) { X = x; Y = y; Z = z; W = w; }
    }
}

namespace GTA.Native
{
    public enum Hash : ulong { GET_ENTITY_ROTATION_VELOCITY = 0x213B91045D09B983 }
    public static class Function
    {
        public static T Call<T>(Hash hash, int handle)
        {
            if (hash != Hash.GET_ENTITY_ROTATION_VELOCITY || (handle != 27 && handle != 38))
                throw new InvalidOperationException("Unexpected host sample");
            return (T)(object)new Vector3(1, 2, 3);
        }
    }
}

namespace GTA
{
    public enum ForceType { ExternalImpulse = 3 }

    public struct Model
    {
        public readonly int Hash;
        public Model(int hash) { Hash = hash; }
    }

    public class Entity
    {
        public int Handle;
        public Model Model;
        public bool IsAlive = true, ThrowDuringDispatch, HasCollided;
        public Entity Suppressed;
        public Vector3 Position, Velocity, CenterOfGravityOffset;
        public Quaternion Quaternion = new Quaternion(0, 0, 0, 1);
        public readonly List<OffsetImpulse> Received = new List<OffsetImpulse>();

        public bool Exists() { return IsAlive; }

        public void ApplyWorldForceWorldOffset(Vector3 force, Vector3 offset, ForceType type,
                                               bool scaleByMass, bool audio, bool scaleByTime)
        {
            if (type != ForceType.ExternalImpulse || scaleByMass || audio || scaleByTime)
                throw new InvalidOperationException("Unexpected impulse mode");
            Received.Add(new OffsetImpulse(new WorldVector(force.X, force.Y, force.Z),
                                           new WorldVector(offset.X, offset.Y, offset.Z)));
            if (ThrowDuringDispatch) throw new InvalidOperationException("Transport failed after a possible side effect");
        }

        public void SetNoCollision(Entity second, bool thisFrameOnly)
        {
            if (!thisFrameOnly) throw new InvalidOperationException("Unexpected persistent filter");
            Suppressed = second;
        }
    }
}

internal static class RagePortBench
{
    private static void Check(bool pass, string name)
    {
        if (!pass) throw new InvalidOperationException(name);
    }

    private static void Wrench(OffsetImpulse[] plan, WorldVector center, out WorldVector linear, out WorldVector angular)
    {
        linear = new WorldVector();
        angular = new WorldVector();
        foreach (OffsetImpulse item in plan)
        {
            linear += item.Impulse;
            angular += WorldVector.Cross(item.Offset - center, item.Impulse);
        }
    }

    private static WorldVector Sample(Random random, double scale)
    {
        return new WorldVector(random.NextDouble() * 2 - 1, random.NextDouble() * 2 - 1,
                               random.NextDouble() * 2 - 1) * scale;
    }

    private static void VerifyPlan(out double maximumLinear, out double maximumAngular)
    {
        WorldVector c = new WorldVector(.125, -.25, .5), j = new WorldVector(0, 10, 0), k = new WorldVector(0, 0, 15);
        OffsetImpulse[] p;
        Check(ImpulsePlan.TryCreate(j, k, c, 2, 10, 80, out p) && p.Length == 1, "Off-centre single impulse");
        Check((p[0].Offset - c - new WorldVector(1.5, 0, 0)).Length < 1e-14, "World offset includes calibration origin");
        Check(ImpulsePlan.TryCreate(new WorldVector(), k, c, 2, 10, 80, out p) && p.Length == 2, "Pure torque couple");
        Check(!ImpulsePlan.TryCreate(j, k, c, .3, 2, 10, out p) && p == null, "Impulses over cap");
        Check(!ImpulsePlan.TryCreate(j, k, c, 2, .1, 80, out p) && p == null, "Offset over cap");
        Check(!ImpulsePlan.TryCreate(j, new WorldVector(double.NaN, 0, 0), c, 2, 2, 80, out p), "Non-finite wrench");
        Check(ImpulsePlan.TryCreate(new WorldVector(), new WorldVector(), c, 2, 10, 80, out p) && p.Length == 0,
              "Zero wrench");

        maximumLinear = maximumAngular = 0;
        var random = new Random(909);
        for (int i = 0; i < 4096; ++i)
        {
            j = Sample(random, 25);
            k = Sample(random, 50);
            c = Sample(random, .5);
            Check(ImpulsePlan.TryCreate(j, k, c, 2, 12, 100, out p), "Random wrench admission");
            Check(p.Length >= 1 && p.Length <= 3, "Bounded calls");
            foreach (OffsetImpulse item in p)
                Check((item.Offset - c).Length <= 2 + 1e-14 && item.Impulse.Length <= 100, "Explicit command caps");
            WorldVector outJ, outK;
            Wrench(p, c, out outJ, out outK);
            maximumLinear = System.Math.Max(maximumLinear, (outJ - j).Length);
            maximumAngular = System.Math.Max(maximumAngular, (outK - k).Length);
        }
        Check(maximumLinear < 1e-10 && maximumAngular < 1e-10, "Random wrench conservation");
    }

    private static void VerifyTransport(out double relativeLinearError, out double relativeAngularError)
    {
        var entity = new Entity { Handle = 27, Model = new Model(12), Position = new Vector3(9, 8, 7),
            Velocity = new Vector3(6, 5, 4), CenterOfGravityOffset = new Vector3(.125f, .25f, .5f), HasCollided = true };
        var other = new Entity { Handle = 38, Model = new Model(14) };
        var lease = new RageLease(1, 7, 27, 12);
        var otherLease = new RageLease(2, 7, 38, 14);
        bool expireAfterFirst = false;
        var port = new RageEntityPort(delegate(uint id, uint generation) {
            if (generation != 7) return null;
            if (id == 2) return other;
            if (id != 1 || (expireAfterFirst && entity.Received.Count > 0)) return null;
            return entity;
        });
        RageObservation observed, ignored;
        Check(port.TryObserve(lease, 100, out observed), "Initial observation");
        Check(observed.TimeNs == 100 && observed.Position.X == 9 && observed.Velocity.Y == 5 &&
              observed.AngularVelocity.Z == 3 && observed.RawCenterOfGravityOffset.X == .125 &&
              observed.Rotation.W == 1 && observed.HadCollision, "Observation mapping");
        Check(!port.TryObserve(new RageLease(1, 6, 27, 12), 100, out ignored), "Generation mismatch");
        Check(!port.TryObserve(new RageLease(1, 7, 27, 99), 100, out ignored), "Model mismatch");
        entity.Quaternion = new Quaternion();
        Check(!port.TryObserve(lease, 100, out ignored), "Invalid orientation");
        entity.Quaternion = observed.Rotation;
        WorldVector c = new WorldVector(.117, .236, .58);
        WorldVector j = new WorldVector(0, 11.3, 0), k = new WorldVector(0, 15.2, 17.3);
        Check(port.Dispatch(observed, 99, 3, j, k, c, 2, 2, 4, 100).State == DispatchState.Rejected, "Future observation");
        Check(port.Dispatch(observed, 104, 3, j, k, c, 2, 2, 4, 100).State == DispatchState.Rejected, "Stale observation");
        Check(port.Dispatch(observed, 103, 3, j, k, c, double.Epsilon, 2, 4, 100).State == DispatchState.Rejected,
              "Underflowing unit conversion");
        Check(port.Dispatch(observed, 103, 3, j, k, c, 2, 2, 4, 4).State == DispatchState.Rejected,
              "Over-budget impulse");
        var distantReference = new WorldVector(100000000, 0, 0);
        var exactTorque = new WorldVector(0, 0, 15);
        OffsetImpulse[] exactPlan;
        Check(ImpulsePlan.TryCreate(j, exactTorque, distantReference, 2, 100000003, 100, out exactPlan) &&
              exactPlan.Length == 1, "Double precision preserves the offset");
        Check(port.Dispatch(observed, 103, 3, j, exactTorque, distantReference, 2, 2, 100000003, 100).State ==
              DispatchState.Rejected, "Float conversion erases the offset");
        Check(entity.Received.Count == 0, "Preflight is side-effect free");
        DispatchResult result = port.Dispatch(observed, 103, 3, j, k, c, 2, 2, 4, 100);
        Check(result.State == DispatchState.Dispatched && result.CompletedCalls == 3 && entity.Received.Count == 3,
              "General wrench dispatch");
        WorldVector jNative, kNative;
        Wrench(entity.Received.ToArray(), c, out jNative, out kNative);
        relativeLinearError = (jNative * .5 - j).Length / j.Length;
        relativeAngularError = (kNative * .5 - k).Length / k.Length;
        Check(relativeLinearError < 1e-6 && relativeAngularError < 1e-6, "Float transport precision");
        entity.Received.Clear();
        expireAfterFirst = true;
        result = port.Dispatch(observed, 103, 3, j, k, c, 2, 2, 4, 100);
        Check(result.State == DispatchState.Interrupted && result.CompletedCalls == 1 && entity.Received.Count == 1,
              "A mid-batch lease loss leaves an explicit partial result");
        entity.Received.Clear();
        expireAfterFirst = false;
        entity.ThrowDuringDispatch = true;
        result = port.Dispatch(observed, 103, 3, j, k, c, 2, 2, 4, 100);
        Check(result.State == DispatchState.Uncertain && result.CompletedCalls == 0 && entity.Received.Count == 1,
              "A throwing host does not imply no effect");
        Check(!port.TrySuppressPairForFrame(lease, lease), "No self-pair");
        Check(port.TrySuppressPairForFrame(lease, otherLease) && entity.Suppressed == other, "Transient pair call");
        other.IsAlive = false;
        Check(!port.TrySuppressPairForFrame(lease, otherLease), "Missing pair member");
    }

    private static int Main()
    {
        var culture = CultureInfo.InvariantCulture;
        try
        {
            double planLinear, planAngular, linear, angular;
            VerifyPlan(out planLinear, out planAngular);
            VerifyTransport(out linear, out angular);
            Console.WriteLine(string.Format(culture, "{{\"assertions_pass\": true, \"random_wrenches\": 4096, " +
                "\"max_linear_residual_ns\": {0:R}, \"max_angular_residual_nms\": {1:R}, " +
                "\"transport_relative_linear_error\": {2:R}, \"transport_relative_angular_error\": {3:R}, " +
                "\"rejected_quantized_away_lever\": true, \"touched_gta\": false}}",
                planLinear, planAngular, linear, angular));
            return 0;
        }
        catch (Exception exception)
        {
            Console.Error.WriteLine(exception.ToString());
            return 1;
        }
    }
}
