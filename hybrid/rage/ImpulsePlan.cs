using System;
using System.Collections.Generic;

namespace RageLab
{
    public struct WorldVector
    {
        public readonly double X, Y, Z;

        public WorldVector(double x, double y, double z) { X = x; Y = y; Z = z; }

        public bool IsFinite {
            get { return Finite(X) && Finite(Y) && Finite(Z); }
        }

        public double Length {
            get {
                double scale = Math.Max(Math.Abs(X), Math.Max(Math.Abs(Y), Math.Abs(Z)));
                if (scale == 0 || !Finite(scale)) return scale;
                WorldVector scaled = this / scale;
                return scale * Math.Sqrt(scaled.X * scaled.X + scaled.Y * scaled.Y + scaled.Z * scaled.Z);
            }
        }

        public static bool Finite(double x) { return !double.IsNaN(x) && !double.IsInfinity(x); }
        public static WorldVector operator +(WorldVector a, WorldVector b) { return new WorldVector(a.X + b.X, a.Y + b.Y, a.Z + b.Z); }
        public static WorldVector operator -(WorldVector a, WorldVector b) { return new WorldVector(a.X - b.X, a.Y - b.Y, a.Z - b.Z); }
        public static WorldVector operator *(WorldVector a, double s) { return new WorldVector(a.X * s, a.Y * s, a.Z * s); }
        public static WorldVector operator /(WorldVector a, double s) { return new WorldVector(a.X / s, a.Y / s, a.Z / s); }
        public static WorldVector Cross(WorldVector a, WorldVector b)
        {
            return new WorldVector(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
        }
    }

    public struct OffsetImpulse
    {
        public readonly WorldVector Impulse, Offset;

        public OffsetImpulse(WorldVector impulse, WorldVector offset)
        {
            Impulse = impulse;
            Offset = offset;
        }
    }

    public static class ImpulsePlan
    {
        public static bool TryCreate(WorldVector linear, WorldVector angularAtCom, WorldVector referenceToCom,
                                     double maxArm, double maxOffset, double maxImpulse, out OffsetImpulse[] plan)
        {
            plan = null;
            double linearLength = linear.Length, angularLength = angularAtCom.Length;
            if (!WorldVector.Finite(linearLength) || !WorldVector.Finite(angularLength) ||
                !(maxArm > 0 && maxArm <= float.MaxValue && maxOffset > 0 && maxOffset <= float.MaxValue &&
                  maxImpulse > 0 && maxImpulse <= float.MaxValue) || referenceToCom.Length > maxOffset ||
                !referenceToCom.IsFinite || linearLength > maxImpulse || angularLength > 3 * maxArm * maxImpulse)
                return false;

            var entries = new List<OffsetImpulse>(3);
            WorldVector residual = angularAtCom;
            if (linearLength > 0)
            {
                WorldVector arm = WorldVector.Cross(linear / linearLength, angularAtCom) / linearLength;
                if (!(arm.Length <= maxArm) || !((referenceToCom + arm).Length <= maxOffset))
                    arm = new WorldVector();
                residual = residual - WorldVector.Cross(arm, linear);
                entries.Add(new OffsetImpulse(linear, referenceToCom + arm));
            }
            if (residual.Length > 1e-14 * angularLength)
            {
                WorldVector a = residual / residual.Length;
                WorldVector axis = Math.Abs(a.X) <= Math.Abs(a.Y) && Math.Abs(a.X) <= Math.Abs(a.Z)
                    ? new WorldVector(1, 0, 0)
                    : (Math.Abs(a.Y) <= Math.Abs(a.Z) ? new WorldVector(0, 1, 0) : new WorldVector(0, 0, 1));
                WorldVector tangent = WorldVector.Cross(a, axis);
                double usableArm = Math.Min(maxArm, maxOffset - referenceToCom.Length);
                if (!(usableArm > 0))
                    return false;
                WorldVector armDirection = tangent / tangent.Length;
                WorldVector arm = armDirection * usableArm;
                WorldVector impulse = WorldVector.Cross(residual, armDirection) * (0.5 / usableArm);
                entries.Add(new OffsetImpulse(impulse, referenceToCom + arm));
                entries.Add(new OffsetImpulse(impulse * -1, referenceToCom - arm));
            }

            foreach (OffsetImpulse entry in entries)
                if (!(entry.Impulse.Length <= maxImpulse && entry.Offset.Length <= maxOffset))
                    return false;
            plan = entries.ToArray();
            return true;
        }
    }
}
