// Appels natifs bruts utilises par les experiences : les hachages sont ecrits explicitement
// pour ne pas dependre des noms de l'enumeration Hash d'une version donnee de SHVDN.
using System;
using GTA;
using GTA.Math;
using GTA.Native;

namespace RageLab
{
    internal struct ProbeResult
    {
        public int Status;      // 0 inexistant/rejete, 1 en attente, 2 pret
        public bool Hit;
        public Vector3 Pos, Normal;
        public int Entity;
        public uint Material;
        public int Written;     // bits : 1 impact, 2 position, 4 normale, 8 entite, 16 materiau (sinon sentinelle intacte)
    }

    internal static class N
    {
        public const ulong START_SHAPE_TEST_LOS_PROBE = 0x7EE9F5D83DD4F90EUL;
        public const ulong START_EXPENSIVE_SYNCHRONOUS_SHAPE_TEST_LOS_PROBE = 0x377906D8A31E5586UL;
        public const ulong GET_SHAPE_TEST_RESULT = 0x3D87450E15D98694UL;
        public const ulong GET_SHAPE_TEST_RESULT_INCLUDING_MATERIAL = 0x65287525D951F6BEUL;
        public const ulong APPLY_FORCE_TO_ENTITY = 0xC5F68BE9613E2D18UL;
        public const ulong SET_ENTITY_COORDS_NO_OFFSET = 0x239A3351AC1DA385UL;
        public const ulong SET_ENTITY_VELOCITY = 0x1C99BB7B6E96D16FUL;
        public const ulong GET_ENTITY_VELOCITY = 0x4805D2B1D8CF94A9UL;
        public const ulong GET_ENTITY_ROTATION_VELOCITY = 0x213B91045D09B983UL;
        public const ulong SET_ENTITY_HAS_GRAVITY = 0x4A4722448F18EEF5UL;
        public const ulong SET_VEHICLE_GRAVITY = 0x89F149B6131E57DAUL;
        public const ulong FREEZE_ENTITY_POSITION = 0x428CA6DBD1094446UL;
        public const ulong GET_MODEL_DIMENSIONS = 0x03E8D3D5F549087AUL;
        public const ulong HAS_COLLISION_LOADED_AROUND_ENTITY = 0xE9676F61BC0B3321UL;
        public const ulong REQUEST_COLLISION_AT_COORD = 0x07503F7948F491A7UL;
        public const ulong SET_FOCUS_POS_AND_VEL = 0xBB7454BAFF08FE25UL;
        public const ulong CLEAR_FOCUS = 0x31B73D1EA9F01DA2UL;
        public const ulong GET_GROUND_Z_FOR_3D_COORD = 0xC906A7DAB05C8D2BUL;
        public const ulong CLEAR_AREA = 0xA56F01F3765B93A0UL;
        public const ulong SET_ENTITY_ROTATION = 0x8524A8B0171D5E07UL;
        public const ulong SET_ENTITY_QUATERNION = 0x77B21BE7AC540F07UL;
        public const ulong SET_ENTITY_DYNAMIC = 0x1718DE8E3F2823CAUL;
        public const ulong ACTIVATE_PHYSICS = 0x710311ADF0E20730UL;
        public const ulong SET_ENTITY_COLLISION = 0x1A9205C1B9EE827FUL;
        public const ulong NEW_LOAD_SCENE_START_SPHERE = 0xACCFB4ACF53551B0UL;
        public const ulong IS_NEW_LOAD_SCENE_LOADED = 0x01B8247A7A8B9AD1UL;
        public const ulong NEW_LOAD_SCENE_STOP = 0xC197616D221FF4A4UL;
        public const ulong GET_FINAL_RENDERED_CAM_COORD = 0xA200EB1EE790F448UL;
        public const ulong SET_ENTITY_ANGULAR_VELOCITY = 0x8339643499D1222EUL;
        public const ulong SET_VEHICLE_FORWARD_SPEED = 0xAB54A438726D25D5UL;
        public const ulong GET_ENTITY_HEIGHT_ABOVE_GROUND = 0x1DD55701034110E5UL;
        public const ulong SET_ENTITY_LOD_DIST = 0x5927F96A78577363UL;
        public const ulong GET_ENTITY_LOD_DIST = 0x4159C2762B5791D6UL;
        public const ulong SET_WEATHER_TYPE_NOW_PERSIST = 0xED712CA327900C8AUL;
        public const ulong NETWORK_OVERRIDE_CLOCK_TIME = 0xE679E3E06E363892UL;
        public const ulong SET_CLOCK_TIME = 0x47C3B5848C3E45D8UL;
        public const ulong IS_ENTITY_STATIC = 0x1218E6886D3D8327UL;
        public const ulong DOES_ENTITY_HAVE_PHYSICS = 0xDA95EA3317CC5064UL;
        public const ulong GET_ENTITY_COLLISION_DISABLED = 0xCCF1E97BEFDAE480UL;
        public const ulong GET_FRAME_COUNT = 0xFC8202EFC642E6F2UL;
        public const ulong SET_ENTITY_COORDS = 0x06843DA7060A026BUL;
        public const ulong SET_GAME_PAUSED = 0x577D1284D6873711UL;
        public const ulong SET_TIME_SCALE = 0x1D408577D440E81EUL;

        public static int StartAsync(Vector3 a, Vector3 b, int flags, int ignore, int options)
        {
            return Function.Call<int>((Hash)START_SHAPE_TEST_LOS_PROBE, a.X, a.Y, a.Z, b.X, b.Y, b.Z, flags, ignore, options);
        }

        public static int StartSync(Vector3 a, Vector3 b, int flags, int ignore, int options)
        {
            return Function.Call<int>((Hash)START_EXPENSIVE_SYNCHRONOUS_SHAPE_TEST_LOS_PROBE, a.X, a.Y, a.Z, b.X, b.Y, b.Z, flags, ignore, options);
        }

        // Tampon de sortie a sentinelles : on distingue un champ ecrit par le moteur d'un champ laisse intact.
        private static IntPtr buf = IntPtr.Zero;
        private const byte Sentinel = 0xCD;
        private static bool Untouched(int off, int len)
        {
            for (int i = 0; i < len; i++) if (System.Runtime.InteropServices.Marshal.ReadByte(buf, off + i) != Sentinel) return false;
            return true;
        }
        private static float F(int off) { return BitConverter.ToSingle(BitConverter.GetBytes(System.Runtime.InteropServices.Marshal.ReadInt32(buf, off)), 0); }

        public static ProbeResult Result(int handle, bool material)
        {
            if (buf == IntPtr.Zero) buf = System.Runtime.InteropServices.Marshal.AllocHGlobal(160);
            for (int i = 0; i < 160; i++) System.Runtime.InteropServices.Marshal.WriteByte(buf, i, Sentinel);
            var hit = new InputArgument(buf);
            var pos = new InputArgument(buf + 16);
            var nrm = new InputArgument(buf + 48);
            var ent = new InputArgument(buf + 80);
            var mat = new InputArgument(buf + 96);
            var r = new ProbeResult();
            if (material) r.Status = Function.Call<int>((Hash)GET_SHAPE_TEST_RESULT_INCLUDING_MATERIAL, handle, hit, pos, nrm, mat, ent);
            else r.Status = Function.Call<int>((Hash)GET_SHAPE_TEST_RESULT, handle, hit, pos, nrm, ent);
            if (!Untouched(0, 4)) { r.Written |= 1; r.Hit = System.Runtime.InteropServices.Marshal.ReadInt32(buf, 0) != 0; }
            if (!Untouched(16, 20)) { r.Written |= 2; r.Pos = new Vector3(F(16), F(24), F(32)); }
            if (!Untouched(48, 20)) { r.Written |= 4; r.Normal = new Vector3(F(48), F(56), F(64)); }
            if (!Untouched(80, 4)) { r.Written |= 8; r.Entity = System.Runtime.InteropServices.Marshal.ReadInt32(buf, 80); }
            if (material && !Untouched(96, 4)) { r.Written |= 16; r.Material = (uint)System.Runtime.InteropServices.Marshal.ReadInt32(buf, 96); }
            return r;
        }

        public static Vector3 Velocity(int h) { return Function.Call<Vector3>((Hash)GET_ENTITY_VELOCITY, h); }
        public static Vector3 RotVel(int h) { return Function.Call<Vector3>((Hash)GET_ENTITY_ROTATION_VELOCITY, h); }

        public static void Dimensions(Model m, out Vector3 min, out Vector3 max)
        {
            var a = new OutputArgument();
            var b = new OutputArgument();
            Function.Call((Hash)GET_MODEL_DIMENSIONS, m.Hash, a, b);
            min = a.GetResult<Vector3>();
            max = b.GetResult<Vector3>();
        }

        public static float GroundZ(Vector3 p, out bool found)
        {
            var z = new OutputArgument();
            found = Function.Call<bool>((Hash)GET_GROUND_Z_FOR_3D_COORD, p.X, p.Y, p.Z, z, false, false);
            return z.GetResult<float>();
        }

        // APPLY_FORCE_TO_ENTITY(entity, forceType, x,y,z, offX,offY,offZ, component, localForce, localOffset, scaleByMass, playAudio, scaleByTimeWarp)
        public static void ApplyForce(int h, int type, Vector3 f, Vector3 off, int component, bool localForce, bool localOffset, bool scaleByMass, bool timeWarp)
        {
            Function.Call((Hash)APPLY_FORCE_TO_ENTITY, h, type, f.X, f.Y, f.Z, off.X, off.Y, off.Z, component, localForce, localOffset, scaleByMass, false, timeWarp);
        }
    }

    // Camera scriptee pour les mesures visuelles et de LOD (natives directes, sans API obsolete).
    internal static class Cam
    {
        public static int Start(Vector3 pos, Vector3 look, float fov)
        {
            int cam = Function.Call<int>(Hash.CREATE_CAM_WITH_PARAMS, "DEFAULT_SCRIPTED_CAMERA", pos.X, pos.Y, pos.Z, 0f, 0f, 0f, fov, false, 2);
            Function.Call(Hash.POINT_CAM_AT_COORD, cam, look.X, look.Y, look.Z);
            Function.Call(Hash.SET_CAM_ACTIVE, cam, true);
            Function.Call(Hash.RENDER_SCRIPT_CAMS, true, false, 0, true, false, 0);
            return cam;
        }
        public static void Stop(int cam)
        {
            if (cam == 0) return;
            Function.Call(Hash.RENDER_SCRIPT_CAMS, false, false, 0, true, false, 0);
            Function.Call(Hash.SET_CAM_ACTIVE, cam, false);
            Function.Call(Hash.DESTROY_CAM, cam, false);
        }
    }
}
