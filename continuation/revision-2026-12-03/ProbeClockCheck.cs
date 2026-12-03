using System;

internal static class ProbeClockCheck
{
    public static void Main()
    {
        int checks = 0;
        foreach (int start in new[] {0, 1024, int.MaxValue-5, -12})
        {
            foreach (int age in new[] {0, 119, 120, 359, 360, 361})
            {
                foreach (bool warned in new[] {false, true})
                {
                    string expected = age >= 360 ? "UnresolvedAtDrainLimit" :
                        age >= 120 && !warned ? "PendingAtLimit" : null;
                    string got = RageBoundaryProbe.PendingDiagnostic(start, unchecked(start+age), warned);
                    if (got != expected) throw new InvalidOperationException("Unexpected pending label");
                    checks++;
                }
            }
        }
        Console.WriteLine("Probe script-tick state controls=" + checks);
    }
}
