using System;
using GTA.Math;
using GTA.Native;
using RageLidarLab;

namespace GTA.Math
{
    public struct Vector3
    {
        public readonly float X,Y,Z;
        public Vector3(float x,float y,float z) { X=x; Y=y; Z=z; }
    }
}

namespace GTA.Native
{
    public enum Hash
    {
        DOES_ENTITY_EXIST, GET_ENTITY_MODEL, GET_FRAME_COUNT, GET_ENTITY_BONE_INDEX_BY_NAME,
        HAS_COLLISION_FOR_MODEL_LOADED, HAS_COLLISION_LOADED_AROUND_ENTITY,
        GET_WORLD_POSITION_OF_ENTITY_BONE, GET_ENTITY_MATRIX
    }

    public sealed class OutputArgument : IDisposable
    {
        public static int Live;
        internal Vector3 Value;
        public OutputArgument() { ++Live; }
        public T GetResult<T>() { return (T)(object)Value; }
        public void Dispose() { --Live; }
    }

    public static class Function
    {
        public static int Frame, Model, Bone, Calls;
        public static bool AdvanceFrame, RecycleModel, BadBasis, InvalidBonePosition, ModelLoaded, AreaLoaded;
        public static T Call<T>(Hash id,params object[] args)
        {
            ++Calls;
            object result;
            switch (id)
            {
                case Hash.DOES_ENTITY_EXIST: result = (int)args[0]==17; break;
                case Hash.GET_ENTITY_MODEL: result = Model; break;
                case Hash.GET_FRAME_COUNT: result = Frame; break;
                case Hash.GET_ENTITY_BONE_INDEX_BY_NAME: result = (string)args[1]=="lab" ? Bone : -1; break;
                case Hash.HAS_COLLISION_FOR_MODEL_LOADED: result = ModelLoaded && (int)args[0]==Model; break;
                case Hash.HAS_COLLISION_LOADED_AROUND_ENTITY: result = AreaLoaded && (int)args[0]==17; break;
                case Hash.GET_WORLD_POSITION_OF_ENTITY_BONE:
                    result = new Vector3((int)args[1],InvalidBonePosition ? float.NaN : 5,6);
                    break;
                default: throw new InvalidOperationException("Unexpected query");
            }
            return (T)result;
        }
        public static void Call(Hash id,params object[] args)
        {
            ++Calls;
            if (id!=Hash.GET_ENTITY_MATRIX || (int)args[0]!=17 || args.Length!=5)
                throw new InvalidOperationException("Unexpected matrix dispatch");
            ((OutputArgument)args[1]).Value=new Vector3(0,1,0);
            ((OutputArgument)args[2]).Value=new Vector3(BadBasis ? -1 : 1,0,0);
            ((OutputArgument)args[3]).Value=new Vector3(0,0,1);
            ((OutputArgument)args[4]).Value=new Vector3(1,2,3);
            if (AdvanceFrame) ++Frame;
            if (RecycleModel) ++Model;
        }
    }
}

internal static class FixtureObservationBench
{
    private static void Check(bool success,string name)
    {
        if (!success || OutputArgument.Live!=0) throw new InvalidOperationException(name);
        Console.WriteLine(name+",pass");
    }

    public static int Main()
    {
        try
        {
            Console.WriteLine("control,result");
            Check(FixtureObservation.Capture(0,1,"lab")==null && FixtureObservation.Capture(17,0,"lab")==null &&
                  FixtureObservation.Capture(17,1," ")==null && Function.Calls==0,"invalid_admission_no_calls");
            Function.Model=37;
            Function.Bone=4;
            Function.Frame=14;
            Function.ModelLoaded=true;
            var sample=FixtureObservation.Capture(17,37,"lab");
            Check(sample!=null && sample.Frame==14 && sample.BoneIndex==4 && sample.BonePosition.X==4 &&
                  sample.Right.X==1 && sample.Forward.Y==1 && sample.Up.Z==1 && sample.Origin.Z==3 &&
                  sample.ModelCollisionLoaded && !sample.SurroundingCollisionLoaded,"matrix_order_and_independent_readiness");
            Function.InvalidBonePosition=true;
            Check(FixtureObservation.Capture(17,37,"lab")==null,"nonfinite_pose");
            Function.InvalidBonePosition=false;
            Function.BadBasis=true;
            Check(FixtureObservation.Capture(17,37,"lab")==null,"wrong_handed_basis");
            Function.BadBasis=false;
            Function.AdvanceFrame=true;
            Check(FixtureObservation.Capture(17,37,"lab")==null,"frame_advanced");
            Function.AdvanceFrame=false;
            Function.RecycleModel=true;
            Check(FixtureObservation.Capture(17,37,"lab")==null,"recycled_handle");
            return 0;
        }
        catch (Exception e) { Console.Error.WriteLine(e.Message); return 1; }
    }
}
