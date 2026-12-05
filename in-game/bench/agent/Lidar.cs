// Pilotage du mod LiDAR V (scripts\LidarV.dll) par donnees partagees de l'AppDomain (aucune reference directe).
using System;
using System.Collections.Generic;
using GTA;

namespace RageLab
{
    internal static partial class Tasks
    {
        private static IEnumerable<object> Lidar(Ctx c)
        {
            string op = c.S("op", "status");
            AppDomain d = AppDomain.CurrentDomain;
            if (op == "command")
            {
                d.SetData("LidarV.Command", c.S("value", ""));
                int wait = c.I("wait_ticks", 2);
                for (int i = 0; i < wait; i++) yield return null;
            }
            foreach (string k in new[] { "LidarV.Status", "LidarV.Ack", "LidarV.Version" })
            {
                object v = d.GetData(k);
                c.Result[k] = v == null ? null : v.ToString();
            }
        }
    }
}
