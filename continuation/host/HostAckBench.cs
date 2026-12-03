using System;
using System.Globalization;
using GTA;
using GTA.Math;
using RageLab;
using Hy = RageLab.HybridNative;

internal static unsafe class HostAckBench
{
    private const ulong Ms = 1000000;
    private static readonly RageLease Identity = new RageLease(77, 4, 27, 900);
    private static readonly float Half = (float)Math.Sqrt(.5);
    private static readonly Quaternion Basis = new Quaternion(0, Half, 0, Half);
    private static readonly WorldVector Zero = new WorldVector();
    private static readonly WorldVector V = new WorldVector(3, 0, 0), Omega = new WorldVector(1, 2, 3);
    private static readonly WrenchCalibration Calibration = new WrenchCalibration
    {
        Generation=4, ModelHash=900, ReferenceToComLocal=new WorldVector(.10, 0, 0),
        AngularX=new WorldVector(.25, 0, 0), AngularY=new WorldVector(0, .5, 0),
        AngularZ=new WorldVector(0, 0, 1), DeltaVPerNewtonSecond=.5, NativeUnitsPerNewtonSecond=1
    };

    private static void Check(bool value, string label)
    {
        if (!value) throw new InvalidOperationException(label);
    }

    private static void Is(AckState actual, AckState expected, string label)
    {
        Check(actual == expected, label + " expected " + expected + " but received " + actual);
        Console.WriteLine("{0},{1}", label, actual);
    }

    private sealed class Fixture : IDisposable
    {
        public readonly Entity Entity = new Entity { Handle=27, Model=new Model(900),
            Quaternion=Basis, Velocity=new Vector3(3, 0, 0) };
        public readonly IntPtr Exchange;
        public readonly HostAckGate Gate;
        public readonly RageEntityPort Port;
        public int ResolveCalls, StopAt = int.MaxValue;

        public Fixture()
        {
            IntPtr opened = IntPtr.Zero;
            var clock = new Hy.ClockConfig { Frequency=100, MaximumSteps=1 };
            Check(Hy.hy_create(&clock, &opened) == Hy.Ok, "clock setup");
            Exchange = opened;
            Port = new RageEntityPort((id, generation) =>
                ++ResolveCalls < StopAt && id == Identity.BodyId && generation == Identity.Generation ? Entity : null);
            Gate = new HostAckGate(Exchange, Port, new AckPolicy { MaxStateAgeNs=20*Ms, DeadlineAfterIssueNs=25*Ms,
                LinearTolerance=.02, AngularTolerance=.02, MinOrientationDot=.999, MaxArm=3, MaxOffset=6, MaxImpulse=100 });
        }

        public Hy.Window Clock(ulong now)
        {
            Hy.Window w;
            Check(Hy.hy_observe(Exchange, now, &w) == Hy.Ok, "clock observation");
            return w;
        }

        public int Prepare(ulong now, out Hy.Window offer, out Hy.Impulse copy, uint rowCount=1)
        {
            var w = Clock(now);
            var point = new Hy.Vec3(0, 2, 0);
            Hy.Dof* bodies = stackalloc Hy.Dof[2];
            bodies[0] = new Hy.Dof { Key=new Hy.Key {Id=11, Generation=1}, Com=point,
                Velocity=new Hy.Vec3(-1,0,0), Rotation=new Hy.Quaternion {W=1}, InverseMass=1 };
            bodies[1] = new Hy.Dof { Key=new Hy.Key {Id=77, Generation=4},
                Velocity=new Hy.Vec3(3,0,0), Rotation=new Hy.Quaternion {Y=Math.Sqrt(.5), W=Math.Sqrt(.5)},
                InversePrincipalInertia=new Hy.Vec3(.25,.5,1), InverseMass=.5 };
            Hy.Row* rows = stackalloc Hy.Row[2];
            rows[0] = new Hy.Row { A=Hy.Anchor.Single(point,0), B=Hy.Anchor.Single(point,1),
                Direction=new Hy.Vec3(1,0,0), Target=1, ImpulseLimit=100 };
            var second = new Hy.Vec3(0,0,2);
            rows[1] = new Hy.Row { A=Hy.Anchor.Single(second,0), B=Hy.Anchor.Single(second,1),
                Direction=new Hy.Vec3(0,1,0), Target=1, ImpulseLimit=100 };
            Hy.Impulse* result = stackalloc Hy.Impulse[2];
            Hy.Window p;
            int status = Hy.hy_prepare(Exchange, w.Tick, w.Begin, bodies, 2, rows, rowCount,
                                       4, result, null, &p);
            offer = status == Hy.Ok ? p : new Hy.Window();
            copy = status == Hy.Ok ? result[1] : new Hy.Impulse();
            if (status == Hy.Ok && rowCount == 1)
                Check(Math.Abs(copy.Linear.X + 2) < 1e-12 && Math.Abs(copy.Angular.Z - 4) < 1e-12, "native wrench");
            return status;
        }

        public RageObservation Capture(ulong time)
        {
            RageObservation sample;
            Check(Port.TryObserve(Identity, time, out sample), "fake host capture");
            return sample;
        }

        public void Dispose() { Hy.hy_destroy(Exchange); }
    }

    private static RageObservation Sample(ulong time, WorldVector dv, WorldVector dw, Quaternion orientation,
                                          RageLease lease, bool collision=false)
    {
        return new RageObservation(lease, time, Zero, V + dv, Omega + dw, Zero, orientation, collision);
    }

    private static void DelayAndNoise()
    {
        using (var f = new Fixture())
        {
            Hy.Window offer;
            Hy.Impulse command;
            Check(f.Prepare(10*Ms, out offer, out command) == Hy.Ok, "prepare");
            var baseline = f.Capture(10*Ms);
            var wrong = offer;
            wrong.Tick++;
            Is(f.Gate.Issue(wrong, baseline, command, Calibration, 10*Ms), AckState.Ignored, "wrong_window");
            Is(f.Gate.Issue(offer, baseline, command, Calibration, 10*Ms), AckState.Pending, "scheduled");
            Is(f.Gate.Issue(offer, baseline, command, Calibration, 10*Ms), AckState.Ignored, "duplicate_dispatch");
            Check(f.Entity.Received.Count == 1, "more than one impulse");
            Is(f.Gate.ConfirmExternal(offer.Token, 11*Ms, true), AckState.Pending, "premature_confirmation");
            Is(f.Gate.Observe(offer.Token+1, Sample(11*Ms, Zero, Zero, Basis, Identity), 11*Ms, Zero, Zero, true),
               AckState.Ignored, "wrong_token");
            Is(f.Gate.Observe(offer.Token, Sample(12*Ms, Zero, Zero, Basis, Identity), 11*Ms, Zero, Zero, true),
               AckState.Ignored, "future_capture");
            var passiveV = new WorldVector(.05, -.1, .02);
            var passiveOmega = new WorldVector(.03, 0, -.01);
            var quiet = Sample(12*Ms, passiveV, passiveOmega, Basis, Identity);
            Is(f.Gate.Observe(offer.Token, quiet, 13*Ms, passiveV, passiveOmega, true),
               AckState.NoObservedEffect, "bounded_no_effect_yet");
            Is(f.Gate.Observe(offer.Token, quiet, 14*Ms, passiveV, passiveOmega, true), AckState.Ignored, "duplicate_capture");
            var rotationSign = new Quaternion(0, -Half, 0, -Half);
            var effect = Sample(18*Ms, passiveV + new WorldVector(-1.006, .004, .005),
                                passiveOmega + new WorldVector(.002, 0, 1.007), rotationSign, Identity);
            Is(f.Gate.Observe(offer.Token, effect, 19*Ms, passiveV, passiveOmega, true),
               AckState.AwaitingExternal, "delayed_noisy_match");
            Check(f.Clock(19*Ms).Tick == 0, "host observation committed both participants");
            Is(f.Gate.ConfirmExternal(offer.Token, 20*Ms, true), AckState.Applied, "both_applied");
            Check(f.Clock(20*Ms).Tick == 1, "native ledger did not commit");
            Is(f.Gate.ConfirmExternal(offer.Token, 21*Ms, true), AckState.Ignored, "duplicate_acknowledgement");
        }
    }

    private static void DeadlineAndWrongBasis()
    {
        using (var f = new Fixture())
        {
            Hy.Window offer;
            Hy.Impulse command;
            Check(f.Prepare(10*Ms, out offer, out command) == Hy.Ok, "deadline prepare");
            Check(f.Gate.Issue(offer, f.Capture(10*Ms), command, Calibration, 10*Ms) == AckState.Pending, "deadline issue");
            Is(f.Gate.Observe(offer.Token, Sample(12*Ms, Zero, Zero, Basis, Identity), 12*Ms, Zero, Zero, true),
               AckState.NoObservedEffect, "silent_host");
            var wrong = Sample(31*Ms, new WorldVector(-1, 0, 0), new WorldVector(0, 0, 4), Basis, Identity);
            Is(f.Gate.Observe(offer.Token, wrong, 32*Ms, Zero, Zero, true), AckState.Pending, "wrong_inertia_basis");
            Is(f.Gate.Poll(offer.Token, 36*Ms), AckState.Uncertain, "silent_or_wrong_basis_timeout");
            Check(f.Prepare(37*Ms, out offer, out command) == Hy.Faulted, "native retry survived timeout");
            ulong skipped;
            Check(!f.Gate.Reconcile(35*Ms, out skipped), "rewound reconciliation clock");
            Check(f.Gate.Reconcile(37*Ms, out skipped) && skipped == 3, "explicit reconciliation failed");
            Console.WriteLine("discarded_after_reconcile,{0}", skipped);
            Check(f.Prepare(40*Ms, out offer, out command) == Hy.Ok, "reconciled prepare");
            Is(f.Gate.Issue(offer, f.Capture(40*Ms), command, Calibration, 40*Ms), AckState.Pending, "new_offer_after_reconcile");
            var changed = Sample(41*Ms, new WorldVector(-1, 0, 0), new WorldVector(0, 0, 1),
                                 new Quaternion(0, 0, 0, 1), Identity);
            Is(f.Gate.Observe(offer.Token, changed, 41*Ms, Zero, Zero, true), AckState.Uncertain, "rotated_sample");
        }
    }

    private static void CancelAndEmpty()
    {
        using (var f = new Fixture())
        {
            Hy.Window offer;
            Hy.Impulse command;
            Check(f.Prepare(10*Ms, out offer, out command) == Hy.Ok, "cancel prepare");
            Is(f.Gate.Issue(offer, f.Capture(9*Ms), command, Calibration, 10*Ms), AckState.NotApplied, "stale_pre_dispatch");
            Check(f.Clock(10*Ms).Tick == 0 && f.Entity.Received.Count == 0, "cancel wrote host");
            Check(f.Prepare(10*Ms, out offer, out command) == Hy.Ok, "cancelled step unavailable");
            var low = Calibration;
            low.AngularX = new WorldVector(.0025, 0, 0);
            Is(f.Gate.Issue(offer, f.Capture(10*Ms), command, low, 10*Ms), AckState.NotApplied,
               "unobservable_torque");
            Check(f.Prepare(10*Ms, out offer, out command, 0) == Hy.Ok, "no-op prepare");
            Is(f.Gate.Issue(offer, f.Capture(10*Ms), command, Calibration, 10*Ms), AckState.AwaitingExternal, "empty_host_command");
            Is(f.Gate.ConfirmExternal(offer.Token, 10*Ms, true), AckState.Applied, "empty_host_verified");
            Check(f.Entity.Received.Count == 0, "empty command had a side effect");
        }
    }

    private static void Ambiguities()
    {
        using (var f = new Fixture())
        {
            Hy.Window offer;
            Hy.Impulse command;
            Check(f.Prepare(10*Ms, out offer, out command) == Hy.Ok, "interrupt prepare");
            var before = f.Capture(10*Ms);
            f.Entity.ThrowDuringDispatch = true;
            Is(f.Gate.Issue(offer, before, command, Calibration, 10*Ms),
               AckState.Uncertain, "exception_after_possible_side_effect");
            Check(f.Entity.Received.Count == 1 && f.Prepare(11*Ms, out offer, out command) == Hy.Faulted, "replayed partial motion");
        }
        using (var f = new Fixture())
        {
            Hy.Window offer;
            Hy.Impulse command;
            Check(f.Prepare(10*Ms, out offer, out command, 2) == Hy.Ok, "partial plan prepare");
            var before = f.Capture(10*Ms);
            f.StopAt = f.ResolveCalls + 2;
            Is(f.Gate.Issue(offer, before, command, Calibration, 10*Ms), AckState.Uncertain, "lost_lease_during_plan");
            Check(f.ResolveCalls == f.StopAt && f.Entity.Received.Count == 1, "partial plan fixture");
        }
        for (int i=0; i<4; ++i)
        {
            using (var f = new Fixture())
            {
                Hy.Window offer;
                Hy.Impulse command;
                Check(f.Prepare(10*Ms, out offer, out command) == Hy.Ok, "uncertainty prepare");
                Check(f.Gate.Issue(offer, f.Capture(10*Ms), command, Calibration, 10*Ms) == AckState.Pending, "uncertainty issue");
                var id = i == 0 ? new RageLease(77, 5, 27, 900) : Identity;
                var effect = Sample(12*Ms, new WorldVector(-1, 0, 0), new WorldVector(0, 0, 1), Basis, id, i == 1);
                var result = f.Gate.Observe(offer.Token, effect, 12*Ms, Zero, Zero, i != 2);
                if (i < 3) Is(result, AckState.Uncertain, i == 0 ? "reused_identity" :
                    i == 1 ? "uncontrolled_collision" : "unbounded_passive_motion");
                else
                {
                    Check(result == AckState.AwaitingExternal, "could not verify host");
                    Is(f.Gate.ConfirmExternal(offer.Token, 12*Ms, false), AckState.Uncertain, "external_failed_after_host");
                }
            }
        }
    }

    private static void ConfirmFreshness(bool legacy)
    {
        for (int i = 0; i < 5; ++i)
        using (var f = new Fixture())
        {
            Hy.Window offer;
            Hy.Impulse command;
            Check(f.Prepare(10*Ms, out offer, out command) == Hy.Ok, "freshness prepare");
            Check(f.Gate.Issue(offer, f.Capture(10*Ms), command, Calibration, 10*Ms) == AckState.Pending,
                  "freshness issue");
            var dv = new WorldVector(-1,0,0);
            var dw = new WorldVector(0,0,1);
            Check(f.Gate.Observe(offer.Token, Sample(11*Ms, dv, dw, Basis, Identity), 11*Ms, Zero, Zero, true)
                  == AckState.AwaitingExternal, "match before delayed commit");
            if (i == 0)
                Is(f.Gate.ConfirmExternal(offer.Token, 32*Ms, true), legacy ? AckState.Applied : AckState.Uncertain,
                   "expired_observation_before_commit");
            else
            {
                var invalid = i == 1 ? Sample(14*Ms, dv, dw, Basis, Identity, true) :
                              i == 2 ? Sample(14*Ms, Zero, Zero, Basis, Identity) :
                              i == 3 ? Sample(14*Ms, dv, dw, Basis, new RageLease(77, 5, 27, 900)) :
                                       Sample(14*Ms, dv, dw, Basis, Identity);
                var check = f.Gate.Observe(offer.Token, invalid, 14*Ms, Zero, Zero, true);
                Is(check, legacy || i == 4 ? AckState.AwaitingExternal : AckState.Uncertain,
                   new[] {"", "observe_collision_after_match", "observe_response_reversed",
                          "observe_lease_reused", "observe_fresh_match"}[i]);
                Is(f.Gate.ConfirmExternal(offer.Token, 33*Ms, true),
                   legacy || i == 4 ? AckState.Applied : AckState.Ignored,
                   new[] {"", "collision_after_match", "response_reversed", "lease_reused_after_match",
                          "fresh_matching_observation"}[i]);
            }
        }
    }

    private static int Main(string[] args)
    {
        try
        {
            CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
            Check(Hy.HasExpectedX64Layout() && Hy.hy_abi_version() == 1, "x64 exchange ABI");
            Console.WriteLine("control,result");
            DelayAndNoise();
            DeadlineAndWrongBasis();
            CancelAndEmpty();
            Ambiguities();
            ConfirmFreshness(args.Length == 1 && args[0] == "legacy");
            return 0;
        }
        catch (Exception e) { Console.Error.WriteLine(e.Message); return 1; }
    }
}
