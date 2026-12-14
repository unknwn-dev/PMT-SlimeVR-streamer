using System.Diagnostics;
using System.Net.Sockets;
using PicoSteamVrBridge.Math3D;
using PicoSteamVrBridge.Protocol;
using PicoSteamVrBridge.Sim;
using PicoSteamVrBridge.SlimeVr;

namespace PicoSteamVrBridge;

/// <summary>
/// Listens for binary tracker frames over UDP (from the Android sender or the
/// built-in mock simulator) and forwards them to SlimeVR's VRChat-OSC input
/// (default 127.0.0.1:9001), which exports them to SteamVR as virtual trackers.
/// </summary>
public static class Program
{
    public static async Task<int> Main(string[] args)
    {
        var opts = Options.Parse(args);
        if (opts.Error is not null)
        {
            Console.Error.WriteLine($"error: {opts.Error}\n");
            Console.Error.WriteLine(Options.Usage);
            return 2;
        }
        if (opts.Help)
        {
            Console.WriteLine(Options.Usage);
            return 0;
        }
        if (opts.SelfTest)
        {
            return SelfTest.Run();
        }

        var converter = new OscConverter(opts.HeadAlign, opts.YawOffsetDeg, opts.PositionOffset);
        var writer = new OscWriter();

        using var osc = new UdpClient();
        osc.Connect(opts.SlimeHost, opts.SlimePort);

        using var cts = new CancellationTokenSource();
        Console.CancelKeyPress += (_, e) => { e.Cancel = true; cts.Cancel(); };

        long sent = 0, bad = 0, dropped = 0, oscErrors = 0, lastSeq = -1;
        long lastReportAt = 0, lastReportSent = 0;
        var dumpLeft = opts.Dump;
        var lastPos = new Dictionary<int, (float X, float Y, float Z)>();
        var maxDelta = new Dictionary<int, float>();
        var lastRot = new Dictionary<int, Quat>();
        var maxRotDelta = new Dictionary<int, float>();
        var eulMin = new Dictionary<int, (float Rx, float Ry, float Rz)>();
        var eulMax = new Dictionary<int, (float Rx, float Ry, float Rz)>();
        // Knee bend = angle between the thigh frame (#4/#5, PICO hip joint)
        // and the shin frame (#2/#3, PICO knee joint) — exactly the relative
        // rotation SlimeVR draws as the knee flexion.
        Quat? lastThighL = null, lastShinL = null, lastThighR = null, lastShinR = null;
        float kneeL = 0f, kneeR = 0f;
        float kneeLMin = float.MaxValue, kneeLMax = float.MinValue;
        float kneeRMin = float.MaxValue, kneeRMax = float.MinValue;
        var sw = Stopwatch.StartNew();

        void Report()
        {
            long at = sw.ElapsedMilliseconds;
            if (at - lastReportAt < 5000) return;
            double rate = (sent - lastReportSent) / Math.Max(0.001, (at - lastReportAt) / 1000.0);
            lastReportAt = at;
            lastReportSent = sent;
            Console.WriteLine($"[stats] sent={sent} rate={rate:F1}/s bad={bad} dropped={dropped} oscErr={oscErrors}");
            if (maxDelta.Count > 0)
            {
                var parts = maxDelta.OrderBy(kv => kv.Key).Select(kv => $"#{kv.Key}={kv.Value:F2}m");
                Console.WriteLine($"[move] travel: {string.Join("  ", parts)}");
                maxDelta.Clear();
            }
            if (maxRotDelta.Count > 0)
            {
                // Angle in degrees between consecutive rotations (q and -q are the
                // same rotation, so take the sign-invariant dot product).
                var parts = maxRotDelta.OrderBy(kv => kv.Key)
                    .Select(kv => $"#{kv.Key}={kv.Value:F0}deg");
                Console.WriteLine($"[move] rotate: {string.Join("  ", parts)}");
                maxRotDelta.Clear();
            }
            if (eulMax.Count > 0)
            {
                // YXZ euler range over the window: shows WHICH axis carries the
                // motion (knee flexion must show up in rx, not ry/rz).
                var parts = eulMax.OrderBy(kv => kv.Key).Select(kv =>
                {
                    var lo = eulMin[kv.Key];
                    return $"#{kv.Key} rx[{lo.Rx:F0}..{kv.Value.Rx:F0}] " +
                           $"ry[{lo.Ry:F0}..{kv.Value.Ry:F0}] rz[{lo.Rz:F0}..{kv.Value.Rz:F0}]";
                });
                Console.WriteLine($"[move] euler: {string.Join("  ", parts)}");
                eulMin.Clear();
                eulMax.Clear();
            }
            if (kneeLMax > float.MinValue)
            {
                Console.WriteLine(
                    $"[move] knee: L {kneeLMin:F0}..{kneeLMax:F0}deg   R {kneeRMin:F0}..{kneeRMax:F0}deg");
                kneeLMin = float.MaxValue; kneeLMax = float.MinValue;
                kneeRMin = float.MaxValue; kneeRMax = float.MinValue;
            }
        }

        static float AngleDeg(Quat q)
        {
            float dot = MathF.Abs(q.W); // unit quaternions: cos(theta/2)
            return MathF.Acos(MathF.Min(1f, dot)) * 2f * (180f / MathF.PI);
        }

        void Handle(TrackerFrame frame)
        {            if (lastSeq >= 0 && frame.Sequence > (uint)lastSeq + 1)
                dropped += frame.Sequence - (uint)lastSeq - 1;
            lastSeq = frame.Sequence;

            foreach (var t in frame.Trackers)
            {
                var p = t.Position;
                if (lastPos.TryGetValue(t.Id, out var prev))
                {
                    float dx = p.X - prev.X, dy = p.Y - prev.Y, dz = p.Z - prev.Z;
                    float d = MathF.Sqrt(dx * dx + dy * dy + dz * dz);
                    if (!maxDelta.TryGetValue(t.Id, out var m) || d > m) maxDelta[t.Id] = d;
                }
                lastPos[t.Id] = (p.X, p.Y, p.Z);

                var r = t.Rotation;
                if (lastRot.TryGetValue(t.Id, out var prevR))
                {
                    float dot = MathF.Abs(prevR.W * r.W + prevR.X * r.X + prevR.Y * r.Y + prevR.Z * r.Z);
                    float deg = MathF.Acos(MathF.Min(1f, dot)) * 2f * (180f / MathF.PI);
                    if (!maxRotDelta.TryGetValue(t.Id, out var m) || deg > m) maxRotDelta[t.Id] = deg;
                }
                lastRot[t.Id] = r;

                // Left knee: #4 = L_HIP frame (thigh bone), #2 = L_KNEE frame (shin bone).
                // Right knee: #5 = R_HIP, #3 = R_KNEE.
                if (t.Id == 4) lastThighL = r;
                else if (t.Id == 2) lastShinL = r;
                else if (t.Id == 5) lastThighR = r;
                else if (t.Id == 3) lastShinR = r;

                var (erx, ery, erz) = OscConverter.TrackerEulerDeg(r);
                if (eulMax.TryGetValue(t.Id, out var hi))
                {
                    eulMax[t.Id] = (MathF.Max(hi.Rx, erx), MathF.Max(hi.Ry, ery), MathF.Max(hi.Rz, erz));
                    var lo = eulMin[t.Id];
                    eulMin[t.Id] = (MathF.Min(lo.Rx, erx), MathF.Min(lo.Ry, ery), MathF.Min(lo.Rz, erz));
                }
                else
                {
                    eulMax[t.Id] = (erx, ery, erz);
                    eulMin[t.Id] = (erx, ery, erz);
                }
            }

            // Knee bend angle: rotation of the shin frame relative to the thigh
            // frame. This is what a straight-vs-bent leg looks like numerically.
            if (lastThighL is { } tl && lastShinL is { } sl)
                kneeL = AngleDeg(tl.Conjugate() * sl);
            if (lastThighR is { } tr && lastShinR is { } sr)
                kneeR = AngleDeg(tr.Conjugate() * sr);
            if (lastThighL is not null && lastShinL is not null)
            {
                kneeLMin = MathF.Min(kneeLMin, kneeL);
                kneeLMax = MathF.Max(kneeLMax, kneeL);
            }
            if (lastThighR is not null && lastShinR is not null)
            {
                kneeRMin = MathF.Min(kneeRMin, kneeR);
                kneeRMax = MathF.Max(kneeRMax, kneeR);
            }

            writer.Clear();
            converter.Write(writer, frame);
            var bundle = writer.ToBundle();
            try
            {
                osc.Send(bundle, bundle.Length);
                sent++;
            }
            catch (SocketException)
            {
                // SlimeVR not running / port closed - UDP is fire-and-forget.
                oscErrors++;
            }

            if (dumpLeft > 0)
            {
                dumpLeft--;
                Console.WriteLine($"[dump] seq={frame.Sequence} trackers={frame.Trackers.Length} bundle={bundle.Length}B head={frame.HeadValid}");
                foreach (var t in frame.Trackers)
                {
                    var (x, y, z) = OscConverter.TrackerEulerDeg(t.Rotation);
                    Console.WriteLine(
                        $"  #{t.Id} joint={t.Joint} pos=({t.Position.X:F3},{t.Position.Y:F3},{t.Position.Z:F3}) " +
                        $"oscEuler=({x:F1},{y:F1},{z:F1})");
                }
                if (frame.HeadValid)
                    Console.WriteLine($"  head pos=({frame.HeadPosition.X:F3},{frame.HeadPosition.Y:F3},{frame.HeadPosition.Z:F3}) yaw={frame.HeadRotation.Yaw() * 180f / MathF.PI:F1} deg");
            }
        }

        try
        {
            if (opts.Sim)
            {
                Console.WriteLine($"[sim ] generating mock frames at {Options.SimRate} Hz -> osc {opts.SlimeHost}:{opts.SlimePort}");
                var sim = new MockTrackerSim();
                using var timer = new PeriodicTimer(TimeSpan.FromSeconds(1.0 / Options.SimRate));
                while (await timer.WaitForNextTickAsync(cts.Token))
                {
                    Handle(sim.NextFrame());
                    Report();
                }
            }
            else
            {
                using var listener = new UdpClient(opts.ListenPort);
                Console.WriteLine($"[recv] listening for tracker frames on udp/{opts.ListenPort}");
                Console.WriteLine($"[osc ] forwarding to slimevr at {opts.SlimeHost}:{opts.SlimePort} (head-align {(opts.HeadAlign ? "on" : "off")})");
                while (!cts.IsCancellationRequested)
                {
                    UdpReceiveResult result;
                    try
                    {
                        result = await listener.ReceiveAsync(cts.Token);
                    }
                    catch (OperationCanceledException)
                    {
                        break;
                    }

                    if (!TrackerFrame.TryParse(result.Buffer, out var frame, out var error))
                    {
                        bad++;
                        if (bad <= 5) Console.WriteLine($"[recv] dropped datagram: {error}");
                        continue;
                    }

                    Handle(frame);
                    Report();
                }
            }
        }
        catch (OperationCanceledException)
        {
            // Ctrl+C shutdown.
        }

        Console.WriteLine($"[exit] sent={sent} bad={bad} dropped={dropped} oscErr={oscErrors}");
        return 0;
    }

    private sealed class Options
    {
        public const int SimRate = 90;
        public const string Usage = """
            PicoSteamVrBridge - PICO Motion Tracker -> SlimeVR OSC bridge (PC side)

            usage: PicoSteamVrBridge [options]

              --listen-port <n>     UDP port for tracker frames from the headset   (default 9500)
              --slime-host <ip>     SlimeVR OSC input host                        (default 127.0.0.1)
              --slime-port <n>      SlimeVR OSC input port                        (default 9001)
              --head-align          enable head-message alignment (experimental:
                                    leaks head pitch into all trackers — off by default)
              --no-head-align       explicit alias for the default (off)
              --yaw-offset <deg>    manual yaw rotation applied to all poses      (default 0)
              --pos-offset <x,y,z>  manual position offset in meters              (default 0,0,0)
              --sim                 run the built-in mock tracker simulator instead of listening
              --selftest            verify the OSC conversion against SlimeVR's receive math
              --dump <n>            print the first n converted frames
              --help                show this help

            examples:
              PicoSteamVrBridge --sim --dump 3            # test pipeline without headset
              PicoSteamVrBridge                           # bridge live headset data
              PicoSteamVrBridge --yaw-offset 90           # manual calibration fallback
            """;

        public int ListenPort { get; private set; } = 9500;
        public string SlimeHost { get; private set; } = "127.0.0.1";
        public int SlimePort { get; private set; } = 9001;
        // Off by default: SlimeVR's head-align picks up head PITCH from the HMD
        // and rotates EVERY tracker when the user looks down (confirmed live).
        // A one-time SlimeVR yaw reset (Ctrl+Alt+Shift+U) calibrates instead.
        public bool HeadAlign { get; private set; } = false;
        public float YawOffsetDeg { get; private set; }
        public Vec3 PositionOffset { get; private set; }
        public bool Sim { get; private set; }
        public bool SelfTest { get; private set; }
        public int Dump { get; private set; }
        public bool Help { get; private set; }
        public string? Error { get; private set; }

        public static Options Parse(string[] args)
        {
            var o = new Options();
            for (int i = 0; i < args.Length; i++)
            {
                string Next(string name)
                {
                    if (i + 1 >= args.Length)
                    {
                        o.Error = $"{name} requires a value";
                        return "";
                    }
                    return args[++i];
                }

                switch (args[i])
                {
                    case "--help" or "-h" or "/?":
                        o.Help = true;
                        break;
                    case "--listen-port":
                        if (!int.TryParse(Next("--listen-port"), out var lp)) o.Error ??= "invalid --listen-port";
                        else o.ListenPort = lp;
                        break;
                    case "--slime-host":
                        o.SlimeHost = Next("--slime-host");
                        break;
                    case "--slime-port":
                        if (!int.TryParse(Next("--slime-port"), out var sp)) o.Error ??= "invalid --slime-port";
                        else o.SlimePort = sp;
                        break;
                    case "--no-head-align":
                        o.HeadAlign = false;
                        break;
                    case "--head-align":
                        o.HeadAlign = true;
                        break;
                    case "--yaw-offset":
                        if (!float.TryParse(Next("--yaw-offset"), System.Globalization.NumberStyles.Float,
                                System.Globalization.CultureInfo.InvariantCulture, out var yaw))
                            o.Error ??= "invalid --yaw-offset";
                        else o.YawOffsetDeg = yaw;
                        break;
                    case "--pos-offset":
                    {
                        var parts = Next("--pos-offset").Split(',');
                        if (parts.Length != 3 ||
                            !float.TryParse(parts[0], System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var x) ||
                            !float.TryParse(parts[1], System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var y) ||
                            !float.TryParse(parts[2], System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var z))
                            o.Error ??= "--pos-offset expects x,y,z (meters, invariant culture)";
                        else
                            o.PositionOffset = new Vec3(x, y, z);
                        break;
                    }
                    case "--sim":
                        o.Sim = true;
                        break;
                    case "--selftest":
                        o.SelfTest = true;
                        break;
                    case "--dump":
                        if (!int.TryParse(Next("--dump"), out var d)) o.Error ??= "invalid --dump";
                        else o.Dump = d;
                        break;
                    default:
                        o.Error ??= $"unknown option {args[i]}";
                        break;
                }
            }
            return o;
        }
    }
}
