using System;
using System.Runtime.InteropServices;

namespace RageLab
{
    public static unsafe class HybridNative
    {
        private const string Dll = "HybridExchange.dll";
        private const CallingConvention Cdecl = CallingConvention.Cdecl;
        public const int Ok = 0, NoStep = 1, Busy = 2, Stale = 3, Faulted = 4;
        public const uint Applied = 0, NotApplied = 1, Uncertain = 2;

        [StructLayout(LayoutKind.Sequential)]
        public struct Vec3
        {
            public double X, Y, Z;
            public Vec3(double x, double y, double z) { X=x; Y=y; Z=z; }
        }
        [StructLayout(LayoutKind.Sequential)]
        public struct Quaternion { public double X, Y, Z, W; }
        [StructLayout(LayoutKind.Sequential)]
        public struct Key { public uint Id, Generation; }
        [StructLayout(LayoutKind.Sequential)]
        public struct Dof
        {
            public Key Key;
            public Vec3 Com, Velocity, Omega;
            public Quaternion Rotation;
            public Vec3 InversePrincipalInertia;
            public double InverseMass;
        }
        [StructLayout(LayoutKind.Sequential)]
        public struct Anchor
        {
            public Vec3 Point;
            public uint Count;
            public fixed uint Index[12];
            public fixed double Weight[12];

            public static Anchor Single(Vec3 p, uint index)
            {
                Anchor result = new Anchor { Point=p, Count=1 };
                result.Index[0] = index;
                result.Weight[0] = 1;
                return result;
            }
        }
        [StructLayout(LayoutKind.Sequential)]
        public struct Row
        {
            public Anchor A, B;
            public Vec3 Direction;
            public double Target, Regularization, ImpulseLimit;
            public uint Mode;
        }
        [StructLayout(LayoutKind.Sequential)]
        public struct Impulse { public Key Key; public Vec3 Linear, Angular; }
        [StructLayout(LayoutKind.Sequential)]
        public struct SolveStats
        {
            public uint Active, Observed, Clipped, Unresponsive;
            public double Residual;
        }
        [StructLayout(LayoutKind.Sequential)]
        public struct ClockConfig { public ulong Epoch; public uint Frequency, MaximumSteps; }
        [StructLayout(LayoutKind.Sequential)]
        public struct Window { public ulong Tick, Begin, End, Due, Token; public uint Ready; }

        [DllImport(Dll, CallingConvention=Cdecl)] public static extern uint hy_abi_version();
        [DllImport(Dll, CallingConvention=Cdecl)] public static extern int hy_create(ClockConfig* config, IntPtr* exchange);
        [DllImport(Dll, CallingConvention=Cdecl)] public static extern void hy_destroy(IntPtr exchange);
        [DllImport(Dll, CallingConvention=Cdecl)] public static extern int hy_observe(IntPtr exchange, ulong observed, Window* window);
        [DllImport(Dll, CallingConvention=Cdecl)] public static extern int hy_prepare(IntPtr exchange, ulong tick, ulong begin,
            Dof* dofs, uint dofCount, Row* rows, uint rowCount, uint iterations, Impulse* output, SolveStats* stats, Window* proposal);
        [DllImport(Dll, CallingConvention=Cdecl)] public static extern int hy_finish(IntPtr exchange, ulong token, uint disposition);
        [DllImport(Dll, CallingConvention=Cdecl)] public static extern int hy_rebase(IntPtr exchange, ulong observed, ulong* lost);

        public static bool HasExpectedX64Layout()
        {
            return IntPtr.Size==8 && sizeof(Vec3)==24 && sizeof(Key)==8 && sizeof(Dof)==144 &&
                sizeof(Anchor)==176 && sizeof(Row)==408 && sizeof(Impulse)==56 && sizeof(SolveStats)==24 &&
                sizeof(ClockConfig)==16 && sizeof(Window)==48;
        }
    }
}
