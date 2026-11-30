using System;
using GTA;
using GTA.Math;
using GTA.Native;

namespace RageLab
{
    public struct RageLease
    {
        public readonly uint BodyId, Generation;
        public readonly int Handle, ModelHash;

        public RageLease(uint bodyId, uint generation, int handle, int modelHash)
        {
            BodyId = bodyId;
            Generation = generation;
            Handle = handle;
            ModelHash = modelHash;
        }
    }

    public struct RageObservation
    {
        public readonly RageLease Lease;
        public readonly ulong TimeNs;
        public readonly WorldVector Position, Velocity, AngularVelocity, RawCenterOfGravityOffset;
        public readonly Quaternion Rotation;
        public readonly bool HadCollision;

        internal RageObservation(RageLease lease, ulong timeNs, WorldVector position, WorldVector velocity,
            WorldVector angularVelocity, WorldVector rawCenterOfGravityOffset, Quaternion rotation, bool hadCollision)
        {
            Lease = lease;
            TimeNs = timeNs;
            Position = position;
            Velocity = velocity;
            AngularVelocity = angularVelocity;
            RawCenterOfGravityOffset = rawCenterOfGravityOffset;
            Rotation = rotation;
            HadCollision = hadCollision;
        }
    }

    public enum DispatchState { Rejected, NoCommand, Dispatched, Interrupted, Uncertain }

    public struct DispatchResult
    {
        public readonly DispatchState State;
        public readonly int CompletedCalls;

        internal DispatchResult(DispatchState state, int completedCalls)
        {
            State = state;
            CompletedCalls = completedCalls;
        }
    }

    public sealed class RageEntityPort
    {
        private readonly Func<uint, uint, Entity> resolve;

        public RageEntityPort(Func<uint, uint, Entity> resolve)
        {
            if (resolve == null) throw new ArgumentNullException("resolve");
            this.resolve = resolve;
        }

        private Entity Resolve(RageLease lease)
        {
            if (lease.Generation == 0 || lease.Handle == 0)
                return null;
            Entity entity = resolve(lease.BodyId, lease.Generation);
            if (ReferenceEquals(entity, null) || entity.Handle != lease.Handle || !entity.Exists() ||
                entity.Model.Hash != lease.ModelHash)
                return null;
            return entity;
        }

        private static WorldVector ToWorld(Vector3 v) { return new WorldVector(v.X, v.Y, v.Z); }
        private static Vector3 ToNative(WorldVector v) { return new Vector3((float)v.X, (float)v.Y, (float)v.Z); }

        public bool TryObserve(RageLease lease, ulong timeNs, out RageObservation observation)
        {
            observation = default(RageObservation);
            Entity entity = Resolve(lease);
            if (entity == null) return false;
            WorldVector position = ToWorld(entity.Position);
            WorldVector velocity = ToWorld(entity.Velocity);
            WorldVector angularVelocity = ToWorld(Function.Call<Vector3>(Hash.GET_ENTITY_ROTATION_VELOCITY, entity.Handle));
            WorldVector gravityOffset = ToWorld(entity.CenterOfGravityOffset);
            Quaternion rotation = entity.Quaternion;
            double rotationNormSquared = (double)rotation.X * rotation.X + (double)rotation.Y * rotation.Y +
                                         (double)rotation.Z * rotation.Z + (double)rotation.W * rotation.W;
            if (!position.IsFinite || !velocity.IsFinite || !angularVelocity.IsFinite || !gravityOffset.IsFinite ||
                !(Math.Abs(rotationNormSquared - 1) <= .01))
                return false;
            observation = new RageObservation(lease, timeNs, position, velocity, angularVelocity, gravityOffset,
                                              rotation, entity.HasCollided);
            return true;
        }

        // The host scheduler owns authority, sample generation, command uniqueness and acknowledgement.
        public DispatchResult Dispatch(RageObservation sample, ulong nowNs, ulong maxAgeNs,
            WorldVector linear, WorldVector angularAtCom, WorldVector referenceToCom,
            double nativeUnitsPerNewtonSecond, double maxArm, double maxOffset, double maxImpulse)
        {
            if (sample.Lease.Generation == 0 || nowNs < sample.TimeNs || nowNs - sample.TimeNs > maxAgeNs ||
                !(nativeUnitsPerNewtonSecond > 0 && WorldVector.Finite(nativeUnitsPerNewtonSecond)))
                return new DispatchResult(DispatchState.Rejected, 0);

            OffsetImpulse[] plan;
            if (!ImpulsePlan.TryCreate(linear, angularAtCom, referenceToCom, maxArm, maxOffset, maxImpulse, out plan))
                return new DispatchResult(DispatchState.Rejected, 0);
            WorldVector transportLinear = new WorldVector(), transportAngular = new WorldVector();
            foreach (OffsetImpulse entry in plan)
            {
                WorldVector scaled = entry.Impulse * nativeUnitsPerNewtonSecond;
                if (!(scaled.Length <= float.MaxValue))
                    return new DispatchResult(DispatchState.Rejected, 0);
                WorldVector restored = ToWorld(ToNative(scaled)) / nativeUnitsPerNewtonSecond;
                if (!(restored.Length > 0 && restored.Length <= maxImpulse * 1.00001))
                    return new DispatchResult(DispatchState.Rejected, 0);
                transportLinear += restored;
                transportAngular += WorldVector.Cross(ToWorld(ToNative(entry.Offset)) - referenceToCom, restored);
            }
            // Rounding a large offset can erase the lever even when the transported impulse remains finite.
            double angularScale = Math.Max(angularAtCom.Length, linear.Length * maxArm);
            if (!((transportLinear - linear).Length <= Math.Max(1e-10, linear.Length * 1e-5) &&
                  (transportAngular - angularAtCom).Length <= Math.Max(1e-10, angularScale * 1e-5)))
                return new DispatchResult(DispatchState.Rejected, 0);
            int completed = 0;
            foreach (OffsetImpulse entry in plan)
            {
                Entity entity;
                try { entity = Resolve(sample.Lease); }
                catch (Exception) { entity = null; }
                if (entity == null)
                    return new DispatchResult(completed == 0 ? DispatchState.Rejected : DispatchState.Interrupted, completed);
                try
                {
                    entity.ApplyWorldForceWorldOffset(ToNative(entry.Impulse * nativeUnitsPerNewtonSecond),
                        ToNative(entry.Offset), ForceType.ExternalImpulse, false, false, false);
                }
                catch (Exception)
                {
                    return new DispatchResult(DispatchState.Uncertain, completed);
                }
                ++completed;
            }
            return new DispatchResult(completed == 0 ? DispatchState.NoCommand : DispatchState.Dispatched, completed);
        }

        public bool TrySuppressPairForFrame(RageLease a, RageLease b)
        {
            if (a.Handle == b.Handle) return false;
            Entity first = Resolve(a), second = Resolve(b);
            if (first == null || second == null) return false;
            first.SetNoCollision(second, true);
            return true;
        }
    }
}
