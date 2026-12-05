// RAGE-LiDAR-Lab - agent d'experimentation en jeu (SHVDN3, C# 5).
// Boite aux lettres de fichiers : scripts\RageLab\mailbox\cmd_<id>.json -> res_<id>.json.
// Les commandes longues sont des coroutines executees une image a la fois sur le thread du jeu.
using System;
using System.Collections;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text;
using System.Web.Script.Serialization;
using GTA;
using GTA.Math;
using GTA.Native;

namespace RageLab
{
    public sealed class Agent : Script
    {
        public const string Version = "1.3.0";
        internal static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
        internal static readonly string Root = Path.Combine("scripts", "RageLab");
        internal static readonly string Inbox = Path.Combine(Root, "mailbox");
        internal static readonly string Runs = Path.Combine(Root, "runs");

        private readonly JavaScriptSerializer json = new JavaScriptSerializer { MaxJsonLength = 64 * 1024 * 1024 };
        private readonly Stopwatch clock = Stopwatch.StartNew();
        private readonly Queue<Command> queue = new Queue<Command>();
        private long lastPollMs = -1000, lastBeatMs = -1000;
        private Command active;
        private IEnumerator<object> activeTask;
        private string lastError = "";
        private int handled;

        internal int TickIndex;
        internal readonly SceneLock Lock = new SceneLock();
        internal readonly List<Entity> Spawned = new List<Entity>();
        internal readonly List<IDisposable> OpenFiles = new List<IDisposable>();
        internal string Status = "idle";

        public Agent()
        {
            Interval = 0;
            Directory.CreateDirectory(Inbox);
            Directory.CreateDirectory(Runs);
            Tick += OnTick;
            Aborted += OnAborted;
            Log("start agent " + Version + " shvdn=" + typeof(Script).Assembly.GetName().Version);
        }

        internal static void Log(string line)
        {
            try
            {
                File.AppendAllText(Path.Combine(Root, "agent.log"),
                    DateTime.UtcNow.ToString("yyyy-MM-dd HH:mm:ss.fff", Inv) + " " + line + Environment.NewLine);
            }
            catch (IOException) { }
        }

        private void OnAborted(object sender, EventArgs e)
        {
            Log("aborted: cleanup " + Spawned.Count + " entities");
            CloseFiles();
            Cleanup();
            Lock.Release();
            WriteBeat("unloaded");
        }

        internal void CloseFiles()
        {
            foreach (var f in OpenFiles) { try { f.Dispose(); } catch (Exception) { } }
            OpenFiles.Clear();
        }

        internal int Cleanup()
        {
            int n = 0;
            foreach (var e in Spawned)
            {
                try { if (e != null && e.Exists()) { e.Delete(); n++; } } catch (Exception) { }
            }
            Spawned.Clear();
            try { Function.Call(Hash.CLEAR_FOCUS); } catch (Exception) { }
            return n;
        }

        private void OnTick(object sender, EventArgs e)
        {
            ++TickIndex;
            long now = clock.ElapsedMilliseconds;
            try { Lock.Apply(); } catch (Exception ex) { lastError = "lock: " + ex.Message; }
            if (now - lastPollMs >= 50) { lastPollMs = now; PollInbox(); }
            if (activeTask == null && queue.Count > 0) StartNext();
            if (activeTask != null) StepActive();
            if (now - lastBeatMs >= 500) { lastBeatMs = now; WriteBeat(Status); }
        }

        private void PollInbox()
        {
            string[] files;
            try { files = Directory.GetFiles(Inbox, "cmd_*.json"); }
            catch (IOException) { return; }
            if (files.Length == 0) return;
            Array.Sort(files, StringComparer.Ordinal);
            foreach (var path in files)
            {
                Command c = null;
                try
                {
                    string text = File.ReadAllText(path, Encoding.UTF8);
                    File.Delete(path);
                    var d = json.Deserialize<Dictionary<string, object>>(text);
                    c = new Command();
                    c.Id = Convert.ToInt64(d["id"], Inv);
                    c.Name = Convert.ToString(d["cmd"], Inv);
                    object a;
                    c.Args = d.TryGetValue("args", out a) && a is Dictionary<string, object> ? (Dictionary<string, object>)a : new Dictionary<string, object>();
                }
                catch (Exception ex)
                {
                    Log("bad command file " + path + ": " + ex.Message);
                    continue;
                }
                if (c.Name == "abort") { AbortActive("abort requested"); Reply(c, true, Ok("aborted", active == null ? 0 : 1), null); }
                else if (c.Name == "status") Reply(c, true, StatusResult(), null);
                else queue.Enqueue(c);
            }
        }

        private Dictionary<string, object> StatusResult()
        {
            var r = new Dictionary<string, object>();
            r["agent"] = Version;
            r["busy"] = active == null ? null : active.Name;
            r["queue"] = queue.Count;
            r["tick"] = TickIndex;
            r["frame"] = Game.FrameCount;
            r["last_error"] = lastError;
            return r;
        }

        private static Dictionary<string, object> Ok(string k, object v)
        {
            var r = new Dictionary<string, object>();
            r[k] = v;
            return r;
        }

        private void AbortActive(string why)
        {
            if (active == null) return;
            try { if (activeTask != null) activeTask.Dispose(); } catch (Exception) { }
            CloseFiles();
            if (active.Ctx != null) active.Ctx.ReleaseOwned();
            Reply(active, false, null, why);
            active = null;
            activeTask = null;
            Status = "idle";
        }

        private void StartNext()
        {
            active = queue.Dequeue();
            active.StartFrame = Game.FrameCount;
            active.StartTick = TickIndex;
            active.Watch = Stopwatch.StartNew();
            Status = "running " + active.Name + " #" + active.Id;
            var ctx = new Ctx(this, active);
            active.Ctx = ctx;
            try
            {
                IEnumerable<object> task = Tasks.Create(ctx);
                activeTask = task.GetEnumerator();
            }
            catch (Exception ex)
            {
                Finish(false, ex.GetType().Name + ": " + ex.Message);
            }
        }

        private void StepActive()
        {
            bool more;
            try { more = activeTask.MoveNext(); }
            catch (Exception ex)
            {
                lastError = ex.ToString();
                Log("task " + active.Name + " failed: " + ex);
                Finish(false, ex.GetType().Name + ": " + ex.Message);
                return;
            }
            if (!more) Finish(true, null);
        }

        private void Finish(bool ok, string error)
        {
            try { if (activeTask != null) activeTask.Dispose(); } catch (Exception) { }
            CloseFiles();
            if (active.Ctx != null && !active.Ctx.B("keep", false)) active.Ctx.ReleaseOwned();
            var result = active.Ctx != null ? active.Ctx.Result : null;
            Reply(active, ok, result, error);
            active = null;
            activeTask = null;
            Status = "idle";
        }

        private void Reply(Command c, bool ok, Dictionary<string, object> result, string error)
        {
            var r = new Dictionary<string, object>();
            r["id"] = c.Id;
            r["cmd"] = c.Name;
            r["ok"] = ok;
            r["error"] = error;
            r["result"] = result;
            r["start_frame"] = c.StartFrame;
            r["end_frame"] = Game.FrameCount;
            r["ticks"] = TickIndex - c.StartTick;
            r["wall_ms"] = c.Watch == null ? 0.0 : c.Watch.Elapsed.TotalMilliseconds;
            string text;
            try { text = json.Serialize(r); }
            catch (Exception ex)
            {
                r["result"] = null; r["ok"] = false; r["error"] = "serialize: " + ex.Message;
                text = json.Serialize(r);
            }
            string final = Path.Combine(Inbox, "res_" + c.Id.ToString("D8", Inv) + ".json");
            string tmp = final + ".tmp";
            try
            {
                File.WriteAllText(tmp, text, new UTF8Encoding(false));
                if (File.Exists(final)) File.Delete(final);
                File.Move(tmp, final);
            }
            catch (IOException ex) { Log("reply failed " + c.Id + ": " + ex.Message); }
            ++handled;
        }

        private void WriteBeat(string status)
        {
            try
            {
                var b = new Dictionary<string, object>();
                b["agent"] = Version;
                b["pid"] = Process.GetCurrentProcess().Id;
                b["utc"] = DateTime.UtcNow.ToString("o", Inv);
                b["status"] = status;
                b["tick"] = TickIndex;
                b["frame"] = Game.FrameCount;
                b["game_ms"] = Game.GameTime;
                b["fps"] = Game.FPS;
                b["queue"] = queue.Count;
                b["handled"] = handled;
                b["last_error"] = lastError.Length > 400 ? lastError.Substring(0, 400) : lastError;
                Ped p = Game.Player.Character;
                b["player"] = p != null && p.Exists() ? Vec(p.Position) : null;
                string path = Path.Combine(Root, "heartbeat.json");
                File.WriteAllText(path + ".tmp", json.Serialize(b), new UTF8Encoding(false));
                if (File.Exists(path)) File.Delete(path);
                File.Move(path + ".tmp", path);
            }
            catch (Exception) { }
        }

        internal static double[] Vec(Vector3 v) { return new double[] { v.X, v.Y, v.Z }; }
    }

    internal sealed class Command
    {
        public long Id;
        public string Name;
        public Dictionary<string, object> Args;
        public int StartFrame, StartTick;
        public Stopwatch Watch;
        public Ctx Ctx;
    }

    // Horodatage commun : tick de script, image RAGE, temps de jeu, compteur haute resolution de l'hote.
    internal struct Stamp
    {
        public int Tick, Frame, GameMs;
        public long Qpc;
        public static Stamp Read(Agent a)
        {
            return new Stamp { Tick = a.TickIndex, Frame = Game.FrameCount, GameMs = Game.GameTime, Qpc = Stopwatch.GetTimestamp() };
        }
        public string Csv() { return Tick.ToString(Agent.Inv) + "," + Frame.ToString(Agent.Inv) + "," + GameMs.ToString(Agent.Inv) + "," + Qpc.ToString(Agent.Inv); }
        public const string Header = "tick,frame,game_ms,qpc";
    }

    internal sealed class Ctx
    {
        public readonly Agent A;
        public readonly Command C;
        public readonly Dictionary<string, object> Result = new Dictionary<string, object>();
        public readonly List<Entity> Owned = new List<Entity>();
        private string runDir;

        public int ReleaseOwned()
        {
            int n = 0;
            foreach (var e in Owned)
            {
                try { if (e != null && e.Exists()) { e.Delete(); n++; } } catch (Exception) { }
                A.Spawned.Remove(e);
            }
            Owned.Clear();
            return n;
        }

        public Ctx(Agent a, Command c) { A = a; C = c; }

        public Dictionary<string, object> Args { get { return C.Args; } }

        public bool Has(string k) { return C.Args.ContainsKey(k) && C.Args[k] != null; }
        public double D(string k, double def) { return Has(k) ? Convert.ToDouble(C.Args[k], Agent.Inv) : def; }
        public int I(string k, int def) { return Has(k) ? Convert.ToInt32(C.Args[k], Agent.Inv) : def; }
        public bool B(string k, bool def) { return Has(k) ? Convert.ToBoolean(C.Args[k], Agent.Inv) : def; }
        public string S(string k, string def) { return Has(k) ? Convert.ToString(C.Args[k], Agent.Inv) : def; }
        public Vector3 V(string k, Vector3 def) { return Has(k) ? ToVec(C.Args[k]) : def; }
        public IList L(string k) { return Has(k) ? AsList(C.Args[k]) : new ArrayList(); }

        public static IList AsList(object o)
        {
            var l = o as IList;
            if (l != null) return l;
            throw new FormatException("expected a list");
        }
        public static Vector3 ToVec(object o)
        {
            IList l = AsList(o);
            if (l.Count != 3) throw new FormatException("expected [x,y,z]");
            return new Vector3(Convert.ToSingle(l[0], Agent.Inv), Convert.ToSingle(l[1], Agent.Inv), Convert.ToSingle(l[2], Agent.Inv));
        }
        public static double Num(Dictionary<string, object> d, string k, double def)
        {
            object o;
            return d.TryGetValue(k, out o) && o != null ? Convert.ToDouble(o, Agent.Inv) : def;
        }

        public string RunDir
        {
            get
            {
                if (runDir != null) return runDir;
                string tag = S("tag", C.Name);
                foreach (char ch in Path.GetInvalidFileNameChars()) tag = tag.Replace(ch, '_');
                runDir = Path.Combine(Agent.Runs, DateTime.UtcNow.ToString("yyyyMMdd'T'HHmmss'Z'", Agent.Inv) + "_" + C.Id.ToString("D6", Agent.Inv) + "_" + tag);
                Directory.CreateDirectory(runDir);
                Result["run_dir"] = Path.GetFullPath(runDir);
                return runDir;
            }
        }

        public Csv Open(string name, string header)
        {
            var w = new Csv(Path.Combine(RunDir, name), header);
            A.OpenFiles.Add(w);
            return w;
        }

        public Stamp Now() { return Stamp.Read(A); }
    }

    internal sealed class Csv : IDisposable
    {
        private StreamWriter w;
        public int Rows;
        public Csv(string path, string header)
        {
            w = new StreamWriter(new FileStream(path, FileMode.CreateNew, FileAccess.Write, FileShare.Read), new UTF8Encoding(false), 1 << 16);
            w.NewLine = "\n";
            w.WriteLine(header);
        }
        public void Row(params object[] cells)
        {
            var sb = new StringBuilder(128);
            for (int i = 0; i < cells.Length; i++)
            {
                if (i > 0) sb.Append(',');
                Cell(sb, cells[i]);
            }
            w.WriteLine(sb.ToString());
            ++Rows;
        }
        public static void Cell(StringBuilder sb, object v)
        {
            if (v == null) return;
            if (v is float) sb.Append(((float)v).ToString("R", Agent.Inv));
            else if (v is double) sb.Append(((double)v).ToString("R", Agent.Inv));
            else if (v is bool) sb.Append((bool)v ? '1' : '0');
            else if (v is Vector3) { var x = (Vector3)v; sb.Append(x.X.ToString("R", Agent.Inv)).Append(',').Append(x.Y.ToString("R", Agent.Inv)).Append(',').Append(x.Z.ToString("R", Agent.Inv)); }
            else if (v is Quaternion) { var q = (Quaternion)v; sb.Append(q.X.ToString("R", Agent.Inv)).Append(',').Append(q.Y.ToString("R", Agent.Inv)).Append(',').Append(q.Z.ToString("R", Agent.Inv)).Append(',').Append(q.W.ToString("R", Agent.Inv)); }
            else if (v is Stamp) sb.Append(((Stamp)v).Csv());
            else sb.Append(Convert.ToString(v, Agent.Inv));
        }
        public void Flush() { if (w != null) w.Flush(); }
        public void Dispose() { if (w != null) { w.Flush(); w.Dispose(); w = null; } }
    }

    // Verrou de scene : supprime la population ambiante et l'avis de recherche a chaque image tant qu'il est actif.
    internal sealed class SceneLock
    {
        public bool Active;
        public bool Population = true;
        public bool Wanted = true;
        public bool PlayerInvincible = true;
        public void Apply()
        {
            if (!Active) return;
            if (Population)
            {
                Function.Call(Hash.SET_PED_DENSITY_MULTIPLIER_THIS_FRAME, 0f);
                Function.Call(Hash.SET_SCENARIO_PED_DENSITY_MULTIPLIER_THIS_FRAME, 0f, 0f);
                Function.Call(Hash.SET_VEHICLE_DENSITY_MULTIPLIER_THIS_FRAME, 0f);
                Function.Call(Hash.SET_RANDOM_VEHICLE_DENSITY_MULTIPLIER_THIS_FRAME, 0f);
                Function.Call(Hash.SET_PARKED_VEHICLE_DENSITY_MULTIPLIER_THIS_FRAME, 0f);
            }
            if (Wanted && Function.Call<int>(Hash.GET_PLAYER_WANTED_LEVEL, Game.Player.Handle) != 0)
            {
                Function.Call(Hash.SET_PLAYER_WANTED_LEVEL, Game.Player.Handle, 0, false);
                Function.Call(Hash.SET_PLAYER_WANTED_LEVEL_NOW, Game.Player.Handle, false);
            }
            if (PlayerInvincible) Function.Call(Hash.SET_ENTITY_INVINCIBLE, Game.Player.Character.Handle, true);
        }
        public void Release()
        {
            if (!Active) return;
            Active = false;
            try { Function.Call(Hash.SET_ENTITY_INVINCIBLE, Game.Player.Character.Handle, false); } catch (Exception) { }
        }
    }
}
