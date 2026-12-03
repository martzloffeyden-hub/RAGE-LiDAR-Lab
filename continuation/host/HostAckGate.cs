using System;
using System.Threading;
using Hy = RageLab.HybridNative;

namespace RageLab
{
    public enum AckState
    {
        Ignored, Pending, NoObservedEffect, AwaitingExternal, Applied, NotApplied, Uncertain
    }

    public struct WrenchCalibration
    {
        public uint Generation;
        public int ModelHash;
        public WorldVector ReferenceToComLocal, AngularX, AngularY, AngularZ;
        public double DeltaVPerNewtonSecond, NativeUnitsPerNewtonSecond;
    }

    public struct AckPolicy
    {
        public ulong MaxStateAgeNs, DeadlineAfterIssueNs;
        public double LinearTolerance, AngularTolerance, MinOrientationDot;
        public double MaxArm, MaxOffset, MaxImpulse;
    }

    public sealed unsafe class HostAckGate
    {
        private readonly IntPtr exchange;
        private readonly RageEntityPort port;
        private readonly AckPolicy policy;
        private readonly int owner = Thread.CurrentThread.ManagedThreadId;
        private RageObservation baseline;
        private WorldVector expectedV, expectedOmega;
        private Frame basis;
        private ulong token, deadline, lastNow, lastSample;
        private bool dispatching;

        public AckState State { get; private set; }

        public HostAckGate(IntPtr exchange, RageEntityPort port, AckPolicy policy)
        {
            if (exchange == IntPtr.Zero || port == null || policy.MaxStateAgeNs == 0 || policy.DeadlineAfterIssueNs == 0 ||
                !Positive(policy.LinearTolerance) || !Positive(policy.AngularTolerance) ||
                !(policy.MinOrientationDot > 0 && policy.MinOrientationDot <= 1) ||
                !Positive(policy.MaxArm) || !Positive(policy.MaxOffset) || !Positive(policy.MaxImpulse))
                throw new ArgumentException("A live exchange, port and bounded acknowledgement policy are required.");
            this.exchange = exchange;
            this.port = port;
            this.policy = policy;
        }

        private static bool Positive(double x) { return x > 0 && WorldVector.Finite(x); }
        private static WorldVector ToWorld(Hy.Vec3 v) { return new WorldVector(v.X, v.Y, v.Z); }
        private bool Active { get { return State == AckState.Pending || State == AckState.NoObservedEffect || State == AckState.AwaitingExternal; } }

        private void CheckThread()
        {
            if (Thread.CurrentThread.ManagedThreadId != owner)
                throw new InvalidOperationException("Use the host owner thread.");
        }

        private struct Frame
        {
            public WorldVector Q;
            public double W;

            public static bool TryGet(RageObservation observation, out Frame frame)
            {
                var r = observation.Rotation;
                var q = new WorldVector(r.X, r.Y, r.Z);
                double norm = Math.Sqrt(q.X*q.X + q.Y*q.Y + q.Z*q.Z + (double)r.W*r.W);
                frame = new Frame();
                if (!(Math.Abs(norm - 1) <= .01)) return false;
                frame.Q = q / norm;
                frame.W = r.W / norm;
                return true;
            }

            private static WorldVector Rotate(WorldVector q, double w, WorldVector v)
            {
                var t = WorldVector.Cross(q, v) * 2;
                return v + t*w + WorldVector.Cross(q, t);
            }

            public WorldVector ToWorld(WorldVector v) { return Rotate(Q, W, v); }
            public WorldVector ToLocal(WorldVector v) { return Rotate(Q * -1, W, v); }
            public double Agreement(Frame other)
            {
                return Math.Abs(Q.X*other.Q.X + Q.Y*other.Q.Y + Q.Z*other.Q.Z + W*other.W);
            }
        }

        private AckState Finish(uint disposition, AckState result)
        {
            if (Hy.hy_finish(exchange, token, disposition) != Hy.Ok)
            {
                State = AckState.Uncertain;
                throw new InvalidOperationException("The native offer changed during acknowledgement.");
            }
            State = result;
            return result;
        }

        public AckState Issue(Hy.Window offer, RageObservation sample, Hy.Impulse impulse,
                              WrenchCalibration calibration, ulong nowNs)
        {
            CheckThread();
            if (Active || State == AckState.Uncertain || offer.Token <= token || nowNs < lastNow)
                return AckState.Ignored;
            Hy.Window live = new Hy.Window();
            if (Hy.hy_observe(exchange, nowNs, &live) != Hy.Ok || live.Token != offer.Token ||
                live.Tick != offer.Tick || live.Begin != offer.Begin || live.End != offer.End)
                return AckState.Ignored;
            lastNow = nowNs;
            token = offer.Token;
            var lease = sample.Lease;
            var j = ToWorld(impulse.Linear);
            var k = ToWorld(impulse.Angular);
            if (sample.TimeNs != nowNs || nowNs < offer.End || nowNs - offer.Begin > policy.MaxStateAgeNs ||
                ulong.MaxValue - nowNs < policy.DeadlineAfterIssueNs || lease.Generation == 0 || lease.Handle == 0 ||
                lease.BodyId != impulse.Key.Id || lease.Generation != impulse.Key.Generation ||
                lease.Generation != calibration.Generation || lease.ModelHash != calibration.ModelHash ||
                sample.HadCollision || !sample.Velocity.IsFinite || !sample.AngularVelocity.IsFinite ||
                !Frame.TryGet(sample, out basis) || !j.IsFinite || !k.IsFinite ||
                !calibration.ReferenceToComLocal.IsFinite || !calibration.AngularX.IsFinite ||
                !calibration.AngularY.IsFinite || !calibration.AngularZ.IsFinite ||
                !Positive(calibration.DeltaVPerNewtonSecond) || !Positive(calibration.NativeUnitsPerNewtonSecond))
                return Finish(Hy.NotApplied, AckState.NotApplied);

            var local = basis.ToLocal(k);
            expectedV = j * calibration.DeltaVPerNewtonSecond;
            expectedOmega = basis.ToWorld(calibration.AngularX*local.X +
                              calibration.AngularY*local.Y + calibration.AngularZ*local.Z);
            var referenceToCom = basis.ToWorld(calibration.ReferenceToComLocal);
            if (!WorldVector.Finite(expectedV.Length) || !WorldVector.Finite(expectedOmega.Length) || !referenceToCom.IsFinite ||
                (j.Length > 0 && expectedV.Length <= 2*policy.LinearTolerance) ||
                (k.Length > 0 && expectedOmega.Length <= 2*policy.AngularTolerance))
                return Finish(Hy.NotApplied, AckState.NotApplied);

            baseline = sample;
            lastSample = sample.TimeNs;
            deadline = nowNs + policy.DeadlineAfterIssueNs;
            State = AckState.Pending;
            DispatchResult dispatch;
            dispatching = true;
            try
            {
                dispatch = port.Dispatch(sample, nowNs, 0, j, k, referenceToCom, calibration.NativeUnitsPerNewtonSecond,
                                         policy.MaxArm, policy.MaxOffset, policy.MaxImpulse);
            }
            catch (Exception) { return Finish(Hy.Uncertain, AckState.Uncertain); }
            finally { dispatching = false; }
            if (dispatch.State == DispatchState.Dispatched && dispatch.CompletedCalls > 0) return State;
            if (dispatch.State == DispatchState.NoCommand && j.Length == 0 && k.Length == 0)
                return State = AckState.AwaitingExternal;
            if (dispatch.State == DispatchState.Rejected && dispatch.CompletedCalls == 0)
                return Finish(Hy.NotApplied, AckState.NotApplied);
            return Finish(Hy.Uncertain, AckState.Uncertain);
        }

        private AckState AdmitTime(ulong command, ulong nowNs)
        {
            if (dispatching || !Active || command != token || nowNs < lastNow) return AckState.Ignored;
            lastNow = nowNs;
            return nowNs > deadline ? Finish(Hy.Uncertain, AckState.Uncertain) : State;
        }

        public AckState Observe(ulong command, RageObservation sample, ulong nowNs,
                                WorldVector passiveDeltaV, WorldVector passiveDeltaOmega, bool bounded)
        {
            CheckThread();
            AckState admitted = AdmitTime(command, nowNs);
            if (admitted != AckState.Pending && admitted != AckState.NoObservedEffect &&
                admitted != AckState.AwaitingExternal) return admitted;
            var lease = sample.Lease;
            if (lease.BodyId != baseline.Lease.BodyId || sample.TimeNs <= lastSample || sample.TimeNs > nowNs ||
                nowNs - sample.TimeNs > policy.MaxStateAgeNs) return AckState.Ignored;
            lastSample = sample.TimeNs;
            Frame measured;
            if (lease.Generation != baseline.Lease.Generation || lease.Handle != baseline.Lease.Handle ||
                lease.ModelHash != baseline.Lease.ModelHash || sample.HadCollision || !bounded ||
                !Frame.TryGet(sample, out measured) || basis.Agreement(measured) + 1e-14 < policy.MinOrientationDot)
                return Finish(Hy.Uncertain, AckState.Uncertain);
            var dv = sample.Velocity - baseline.Velocity - passiveDeltaV;
            var dw = sample.AngularVelocity - baseline.AngularVelocity - passiveDeltaOmega;
            if (!dv.IsFinite || !dw.IsFinite) return Finish(Hy.Uncertain, AckState.Uncertain);
            if ((dv - expectedV).Length <= policy.LinearTolerance && (dw - expectedOmega).Length <= policy.AngularTolerance)
                return State = AckState.AwaitingExternal;
            if (admitted == AckState.AwaitingExternal)
                return Finish(Hy.Uncertain, AckState.Uncertain);
            if (dv.Length <= policy.LinearTolerance && dw.Length <= policy.AngularTolerance)
                return State = AckState.NoObservedEffect;
            return State = AckState.Pending;
        }

        public AckState Poll(ulong command, ulong nowNs)
        {
            CheckThread();
            return AdmitTime(command, nowNs);
        }

        public AckState ConfirmExternal(ulong command, ulong nowNs, bool committed)
        {
            CheckThread();
            AckState admitted = AdmitTime(command, nowNs);
            if (admitted != AckState.AwaitingExternal) return admitted;
            if (nowNs - lastSample > policy.MaxStateAgeNs)
                return Finish(Hy.Uncertain, AckState.Uncertain);
            return committed ? Finish(Hy.Applied, AckState.Applied) : Finish(Hy.Uncertain, AckState.Uncertain);
        }

        // Call only after the caller has reconciled both participants.
        public bool Reconcile(ulong observedNs, out ulong discardedSteps)
        {
            CheckThread();
            discardedSteps = 0;
            if (State != AckState.Uncertain || observedNs < lastNow) return false;
            ulong skipped = 0;
            if (Hy.hy_rebase(exchange, observedNs, &skipped) != Hy.Ok) return false;
            discardedSteps = skipped;
            lastNow = observedNs;
            State = AckState.Ignored;
            return true;
        }
    }
}
