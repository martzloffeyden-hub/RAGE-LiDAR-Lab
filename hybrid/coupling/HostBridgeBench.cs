using System;
using System.Globalization;
using GTA;
using GTA.Math;
using RageLab;
using Hy = RageLab.HybridNative;

internal static unsafe class HostBridgeBench
{
    private static void Require(bool value, string label)
    {
        if (!value) throw new InvalidOperationException(label);
    }

    private static WorldVector World(Hy.Vec3 v) { return new WorldVector(v.X, v.Y, v.Z); }
    private static void Near(WorldVector a, WorldVector b, string label) { Require((a-b).Length<1e-6,label); }

    private static void CheckBridge(IntPtr clock)
    {
        Entity entity = new Entity { Handle=27, Model=new Model(900), Velocity=new Vector3(3,0,0) };
        var port = new RageEntityPort((id,generation) => id==77 && generation==4 ? entity : null);
        var lease = new RageLease(77,4,27,900);
        Hy.Window window = new Hy.Window(), proposal = new Hy.Window();
        Require(Hy.hy_observe(clock,10000000,&window)==Hy.Ok && window.Tick==0,"observe first");
        RageObservation received;
        Require(port.TryObserve(lease,window.Begin,out received),"managed observation");
        var probe = new Hy.Vec3(0,2,0);
        var rotation = new Hy.Quaternion { W=1 };
        Hy.Dof* bodies = stackalloc Hy.Dof[2];
        bodies[0] = new Hy.Dof { Key=new Hy.Key { Id=11,Generation=1 }, Com=probe,
            Velocity=new Hy.Vec3(-1,0,0), Rotation=rotation, InverseMass=1 };
        bodies[1] = new Hy.Dof { Key=new Hy.Key { Id=lease.BodyId,Generation=lease.Generation },
            Velocity=new Hy.Vec3(received.Velocity.X,received.Velocity.Y,received.Velocity.Z),
            Rotation=new Hy.Quaternion { X=received.Rotation.X,Y=received.Rotation.Y,Z=received.Rotation.Z,W=received.Rotation.W },
            InversePrincipalInertia=new Hy.Vec3(1,.5,.25),InverseMass=.5 };
        // The fake angular source reports a fixed signature. This physical test starts with zero spin.
        var row = new Hy.Row { A=Hy.Anchor.Single(probe,0), B=Hy.Anchor.Single(probe,1),
            Direction=new Hy.Vec3(1,0,0),Target=1,ImpulseLimit=100 };
        Hy.Impulse* changes=stackalloc Hy.Impulse[2];
        Require(Hy.hy_prepare(clock,window.Tick,window.Begin,bodies,2,&row,1,4,changes,null,&proposal)==Hy.Ok,
                "first native proposal");
        Require(changes[1].Key.Id==lease.BodyId && changes[1].Key.Generation==lease.Generation,"lease ABI");
        var center = new WorldVector(.25,0,0);
        var dispatch = port.Dispatch(received,window.End,20000000,World(changes[1].Linear),World(changes[1].Angular),
                                     center,1,3,8,100);
        Require(dispatch.State==DispatchState.Dispatched && dispatch.CompletedCalls==entity.Received.Count,"managed dispatch");
        Hy.Window second = new Hy.Window();
        Require(Hy.hy_observe(clock,window.End,&second)==Hy.Ok && second.Token==proposal.Token && second.Tick==0,
                "native call return committed clock");
        WorldVector actualJ=new WorldVector(), actualK=new WorldVector();
        foreach (OffsetImpulse call in entity.Received)
        {
            actualJ += call.Impulse;
            actualK += WorldVector.Cross(call.Offset-center,call.Impulse);
        }
        Near(actualJ,new WorldVector(-2,0,0),"observed host force");
        Near(actualK,new WorldVector(0,0,4),"observed host torque");
        Near(World(changes[0].Linear)+actualJ,new WorldVector(),"independent external reaction");
        Require(Hy.hy_finish(clock,proposal.Token,Hy.Applied)==Hy.Ok,"verified first offer");
        Require(Hy.hy_finish(clock,proposal.Token,Hy.Applied)==Hy.Stale,"duplicate acknowledge");
        Console.WriteLine("managed_observed_host_jx_ns,{0:R}",actualJ.X);
        Console.WriteLine("managed_observed_host_kz_nms,{0:R}",actualK.Z);

        Require(Hy.hy_observe(clock,20000000,&window)==Hy.Ok && window.Tick==1,"observe next");
        Require(port.TryObserve(lease,window.Begin,out received),"observe next lease");
        Require(Hy.hy_prepare(clock,window.Tick,window.Begin,bodies,2,&row,1,4,changes,null,&proposal)==Hy.Ok,"offer next");
        entity.ThrowDuringDispatch = true;
        dispatch = port.Dispatch(received,window.End,20000000,World(changes[1].Linear),World(changes[1].Angular),
                                 center,1,3,8,100);
        Require(dispatch.State==DispatchState.Uncertain && entity.Received.Count==2,"fake partial dispatch");
        Require(Hy.hy_finish(clock,proposal.Token,Hy.Uncertain)==Hy.Ok,"record ambiguity");
        Require(Hy.hy_prepare(clock,window.Tick,window.Begin,bodies,2,&row,1,4,changes,null,&proposal)==Hy.Faulted &&
                entity.Received.Count==2,"uncertain dispatch retried");
        ulong lost = 0;
        Require(Hy.hy_rebase(clock,20000000,&lost)==Hy.Ok && lost==1,"reconciled skip");
        Console.WriteLine("managed_uncertain_retry_blocked,1");
    }

    private static int Main()
    {
        CultureInfo.CurrentCulture=CultureInfo.InvariantCulture;
        IntPtr clock=IntPtr.Zero;
        try
        {
            Require(Hy.HasExpectedX64Layout() && Hy.hy_abi_version()==1,"C# x64 ABI layout");
            var cfg = new Hy.ClockConfig { Frequency=100,MaximumSteps=1 };
            Require(Hy.hy_create(&cfg,&clock)==Hy.Ok,"create native exchange");
            Console.WriteLine("metric,value");
            CheckBridge(clock);
            return 0;
        }
        catch (Exception e) { Console.Error.WriteLine(e.Message); return 1; }
        finally { if (clock!=IntPtr.Zero) Hy.hy_destroy(clock); }
    }
}
