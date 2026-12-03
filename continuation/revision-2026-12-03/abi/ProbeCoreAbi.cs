using System;
using System.IO;
using System.Runtime.InteropServices;
using LidarV;

internal static unsafe class ProbeCoreAbi
{
    [DllImport("kernel32.dll", EntryPoint = "LoadLibraryW", CharSet = CharSet.Unicode)]
    private static extern IntPtr LoadLibrary(string path);

    [DllImport("ScriptHookV.dll", CallingConvention = CallingConvention.Cdecl)]
    private static extern void stub_reset();

    [DllImport("ScriptHookV.dll", CallingConvention = CallingConvention.Cdecl)]
    private static extern int stub_invalid_calls();

    [DllImport("ScriptHookV.dll", CallingConvention = CallingConvention.Cdecl)]
    private static extern int stub_starts();

    private static void Require(bool condition, string test)
    {
        if (!condition)
            throw new InvalidOperationException(test);
        Console.WriteLine(test + "\tOK");
    }

    private static bool IsFixtureHit(NHit v)
    {
        return v.Status == 2 && v.Hit == 1 && v.X == 4.0f && v.Y == -6.0f && v.Z == 7.5f
            && v.Nx == 0.0f && v.Ny == -1.0f && v.Nz == 0.0f && v.Mat == 0xf0abad01 && v.Ent == 12345;
    }

    private static void Main(string[] args)
    {
        Console.WriteLine("verification\tresultat");
        Require(IntPtr.Size == 8 && sizeof(NRay) == 24 && sizeof(NHit) == 40, "ABI x64 NRay=24 NHit=40");
        Core core = new Core(Path.GetFullPath(args[0]));
        Require(core.Version() == 3 && core.Init(null, 65536, 0) == 0, "DLL v3 sans fournisseur dans le processus");
        core.SetNatives(101, 102, 103, 0);

        NRay* rays = stackalloc NRay[4];
        NHit* hits = stackalloc NHit[3];
        int* handles = stackalloc int[4];
        for (int i = 0; i < 4; ++i)
        {
            rays[i] = new NRay { Ox = 1.0f, Oy = -2.5f, Oz = 3.25f, Ex = 7.0f, Ey = -8.0f, Ez = 9.5f };
            handles[i] = -100;
        }
        hits[0] = new NHit { Status = 2, Hit = 1, X = 88.0f };
        Require(core.CastSync(rays, 1, 219, -4, 7, hits) == -1
            && hits[0].Status == 2 && hits[0].Hit == 1 && hits[0].X == 88.0f,
            "CastSync=-1 conserve un hit sentinelle");
        Require(core.Collect(handles, 1, hits) == -1
            && hits[0].Status == 2 && hits[0].Hit == 1 && hits[0].X == 88.0f,
            "Collect=-1 conserve un hit sentinelle");

        Require(LoadLibrary(Path.GetFullPath(args[1])) != IntPtr.Zero
            && core.Init(null, 65536, 0) == 1, "Invocateur factice charge sans rendu");
        stub_reset();
        int accepted = core.Cast(rays, 4, 219, -4, 7, handles);
        Require(accepted == 2 && handles[0] == 41 && handles[1] == 42 && handles[2] == 0
            && handles[3] == -100 && stub_starts() == 3, "Cast arrete sur le premier handle nul");
        handles[2] = 123;
        Require(core.Collect(handles, 3, hits) == 3
            && hits[0].Status == 1 && hits[1].Status == 2 && hits[1].Hit == 0
            && hits[2].Status == 0, "Collect expose pending miss terminal et invalide");
        Require(core.Collect(handles, 1, hits) == 1 && IsFixtureHit(hits[0]),
            "Collect expose le payload d'un hit terminal");

        stub_reset();
        hits[2] = new NHit { Status = 2, Hit = 1, X = 88.0f };
        Require(core.CastSync(rays, 3, 219, -4, 7, hits) == 3 && IsFixtureHit(hits[0])
            && hits[1].Status == 2 && hits[1].Hit == 0 && hits[2].Status == 0
            && hits[2].Hit == 0 && hits[2].X == 88.0f,
            "CastSync retourne la taille traitee avec miss et handle nul");
        Require(stub_invalid_calls() == 0 && stub_starts() == 3,
            "Ordre exact des six coordonnees et trois parametres");
        core.Shutdown();
    }
}
