using System;
using GTA.Math;
using GTA.Native;

namespace RageLidarLab
{
    // Call from an existing script thread during an operator-requested fixture run.
    // This type has no Script base class, tick handler, or automatic entry point.
    public sealed class FixtureObservation
    {
        public readonly int Frame;
        public readonly int Handle;
        public readonly int Model;
        public readonly int BoneIndex;
        public readonly bool ModelCollisionLoaded;
        public readonly bool SurroundingCollisionLoaded;
        public readonly Vector3 Right, Forward, Up, Origin, BonePosition;

        private FixtureObservation(int frame, int handle, int model, int boneIndex,
            bool modelCollisionLoaded, bool surroundingCollisionLoaded,
            Vector3 right, Vector3 forward, Vector3 up, Vector3 origin, Vector3 bonePosition)
        {
            Frame = frame;
            Handle = handle;
            Model = model;
            BoneIndex = boneIndex;
            ModelCollisionLoaded = modelCollisionLoaded;
            SurroundingCollisionLoaded = surroundingCollisionLoaded;
            Right = right;
            Forward = forward;
            Up = up;
            Origin = origin;
            BonePosition = bonePosition;
        }

        private static double Dot(Vector3 a, Vector3 b)
        {
            return (double)a.X*b.X + (double)a.Y*b.Y + (double)a.Z*b.Z;
        }

        private static bool Finite(Vector3 v)
        {
            return !double.IsInfinity(Dot(v,v)) && !double.IsNaN(Dot(v,v));
        }

        private static bool ValidBasis(Vector3 r, Vector3 f, Vector3 u)
        {
            const double tolerance = .01;
            Vector3 cross = new Vector3(r.Y*f.Z-r.Z*f.Y, r.Z*f.X-r.X*f.Z, r.X*f.Y-r.Y*f.X);
            return Math.Abs(Dot(r,r)-1)<tolerance && Math.Abs(Dot(f,f)-1)<tolerance &&
                Math.Abs(Dot(u,u)-1)<tolerance && Math.Abs(Dot(r,f))<tolerance &&
                Math.Abs(Dot(r,u))<tolerance && Math.Abs(Dot(f,u))<tolerance &&
                Math.Abs(Dot(cross,u)-1)<tolerance;
        }

        public static FixtureObservation Capture(int handle, int expectedModel, string boneName)
        {
            if (handle == 0 || expectedModel == 0 || string.IsNullOrWhiteSpace(boneName)
                || !Function.Call<bool>(Hash.DOES_ENTITY_EXIST, handle)
                || Function.Call<int>(Hash.GET_ENTITY_MODEL, handle) != expectedModel)
            {
                return null;
            }

            int frame = Function.Call<int>(Hash.GET_FRAME_COUNT);
            int boneIndex = Function.Call<int>(Hash.GET_ENTITY_BONE_INDEX_BY_NAME, handle, boneName);
            if (boneIndex < 0)
                return null;

            bool modelReady = Function.Call<bool>(Hash.HAS_COLLISION_FOR_MODEL_LOADED, expectedModel);
            bool surroundingReady = Function.Call<bool>(Hash.HAS_COLLISION_LOADED_AROUND_ENTITY, handle);
            Vector3 bonePosition = Function.Call<Vector3>(Hash.GET_WORLD_POSITION_OF_ENTITY_BONE, handle, boneIndex);
            using (var forward = new OutputArgument())
            using (var right = new OutputArgument())
            using (var up = new OutputArgument())
            using (var position = new OutputArgument())
            {
                Function.Call(Hash.GET_ENTITY_MATRIX, handle, forward, right, up, position);
                if (frame != Function.Call<int>(Hash.GET_FRAME_COUNT)
                    || !Function.Call<bool>(Hash.DOES_ENTITY_EXIST, handle)
                    || Function.Call<int>(Hash.GET_ENTITY_MODEL, handle) != expectedModel)
                {
                    return null;
                }

                Vector3 r=right.GetResult<Vector3>(), f=forward.GetResult<Vector3>(),
                    u=up.GetResult<Vector3>(), origin=position.GetResult<Vector3>();
                if (!ValidBasis(r,f,u) || !Finite(origin) || !Finite(bonePosition)) return null;
                return new FixtureObservation(frame, handle, expectedModel, boneIndex,
                    modelReady, surroundingReady, r, f, u, origin, bonePosition);
            }
        }
    }
}
