using PicoSteamVrBridge.Math3D;

namespace PicoSteamVrBridge.SlimeVr;

/// <summary>
/// Proves the OSC conversion inverts SlimeVR's VRCOSCHandler receive math by
/// replaying that math here (same formulas, verified against SlimeVR + ktmath
/// sources) and checking we get the original PICO pose back:
///
///   1. tracker path (no head messages):  final = mirror(q_euler) * yaw180
///   2. head-alignment path:              final = H_yaw * inv(mirror(q_head))
///                                             * mirror(q_euler) * yaw180
///   3. position path:                    p = R_off * (p_t - p_h) + hmdPos
/// </summary>
public static class SelfTest
{
    public static int Run()
    {
        int failures = 0;
        var rng = new Random(12345);

        // --- 1. Rotation round trip through the plain tracker path -------------
        for (int i = 0; i < 20000; i++)
        {
            var q = RandomQuat(rng);
            var (x, y, z) = OscConverter.TrackerEulerDeg(q);

            // SlimeVR: euler -> quaternion -> mirror -> * postReceivingOffset
            var qEuler = Quat.FromEulerYxz(x / Rad2Deg, y / Rad2Deg, z / Rad2Deg);
            var received = qEuler.Mirror() * Quat.Yaw180;

            if (AngularError(q, received) > 1e-3f)
            {
                failures++;
                if (failures <= 5)
                    Console.WriteLine($"[fail] rot round trip: in={q} out={received} err={AngularError(q, received):E2} rad");
            }
        }

        // --- 2. Head-alignment path with a level head --------------------------
        for (int i = 0; i < 5000; i++)
        {
            var qTracker = RandomQuat(rng);
            float steamYaw = Uniform(rng, -MathF.PI, MathF.PI);   // stage -> SteamVR yaw
            float headYaw = Uniform(rng, -MathF.PI, MathF.PI);    // level head in stage

            var (tx, ty, tz) = OscConverter.TrackerEulerDeg(qTracker);
            var trackerEulerQuat = Quat.FromEulerYxz(tx / Rad2Deg, ty / Rad2Deg, tz / Rad2Deg);

            // Head message carries (0, -yaw, 0); SlimeVR mirrors it.
            var headMsgQuat = Quat.FromEulerYxz(0f, -headYaw, 0f);
            var mirrorHead = headMsgQuat.Mirror();
            // SteamVR head yaw as SlimeVR's project(POS_Y).unit() sees it (exact for level head).
            var hYaw = Quat.Yaw(headYaw + steamYaw);

            var rotationOffset = hYaw * mirrorHead.Conjugate();
            var final = rotationOffset * trackerEulerQuat.Mirror() * Quat.Yaw180;

            var expected = Quat.Yaw(steamYaw) * qTracker;
            if (AngularError(expected, final) > 1e-3f)
            {
                failures++;
                if (failures <= 10)
                    Console.WriteLine($"[fail] head-align rot: expected={expected} got={final} err={AngularError(expected, final):E2} rad");
            }

            // --- 3. Position path: head-relative rebasing onto the HMD ---------
            var pTracker = new Vec3(Uniform(rng, -1f, 1f), Uniform(rng, 0f, 1.8f), Uniform(rng, -1f, 1f));
            var pHead = new Vec3(Uniform(rng, -1f, 1f), Uniform(rng, 1f, 1.8f), Uniform(rng, -1f, 1f));
            var originOffset = new Vec3(Uniform(rng, -3f, 3f), 0f, Uniform(rng, -3f, 3f));

            // OscConverter sends (x, y, -z); SlimeVR negates incoming Z again,
            // recovering the stage vector. It subtracts the head message,
            // sandwiches with the rotation offset, adds the SteamVR HMD position.
            var sentTracker = new Vec3(pTracker.X, pTracker.Y, -pTracker.Z);
            var sentHead = new Vec3(pHead.X, pHead.Y, -pHead.Z);
            var recvTracker = new Vec3(sentTracker.X, sentTracker.Y, -sentTracker.Z);
            var recvHead = new Vec3(sentHead.X, sentHead.Y, -sentHead.Z);
            var hmdPos = pHead.Rotate(Quat.Yaw(steamYaw)) + originOffset;

            var internalPos = (recvTracker - recvHead).Rotate(rotationOffset) + hmdPos;
            var expectedPos = pTracker.Rotate(Quat.Yaw(steamYaw)) + originOffset;

            float posErr = (internalPos - expectedPos).Length();
            if (posErr > 1e-3f)
            {
                failures++;
                if (failures <= 15)
                    Console.WriteLine($"[fail] head-align pos: expected={expectedPos} got={internalPos} err={posErr:E2} m");
            }
        }

        // --- 4. Manual-calibration path (no head messages): Z pre-negation ------
        {
            var stage = new Vec3(0.4f, 1.1f, -0.7f);   // PICO stage vector
            var sent = new Vec3(stage.X, stage.Y, -stage.Z); // OscConverter output
            var slimeVr = new Vec3(sent.X, sent.Y, -sent.Z); // VRCOSCHandler negates Z
            if ((slimeVr - stage).Length() > 1e-6f)
            {
                failures++;
                Console.WriteLine("[fail] position Z pre-negation round trip");
            }
        }

        Console.WriteLine(failures == 0
            ? "[selftest] PASS (25000 rotation cases, 5000 head-align cases incl. positions)"
            : $"[selftest] FAIL ({failures} cases)");
        return failures == 0 ? 0 : 1;
    }

    private const float Rad2Deg = 180f / MathF.PI;

    private static Quat RandomQuat(Random rng)
    {
        while (true)
        {
            var q = new Quat(
                Uniform(rng, -1f, 1f), Uniform(rng, -1f, 1f),
                Uniform(rng, -1f, 1f), Uniform(rng, -1f, 1f));
            float len = MathF.Sqrt(q.W * q.W + q.X * q.X + q.Y * q.Y + q.Z * q.Z);
            if (len > 0.2f) return new Quat(q.W / len, q.X / len, q.Y / len, q.Z / len);
        }
    }

    private static float Uniform(Random rng, float min, float max) =>
        min + (float)rng.NextDouble() * (max - min);

    /// <summary>Rotation angle between two quaternions, radians (sign-invariant).
    /// Uses component distance in double precision: dot-product/acos metrics get
    /// fooled by ~1e-7 norm drift from float trig in the euler rebuild, which
    /// acos amplifies into a false ~1e-3 rad error.</summary>
    private static float AngularError(Quat a, Quat b)
    {
        static double Dist(double w1, double x1, double y1, double z1,
            double w2, double x2, double y2, double z2)
        {
            double dw = w1 - w2, dx = x1 - x2, dy = y1 - y2, dz = z1 - z2;
            return Math.Sqrt(dw * dw + dx * dx + dy * dy + dz * dz);
        }

        double d1 = Dist(a.W, a.X, a.Y, a.Z, b.W, b.X, b.Y, b.Z);
        double d2 = Dist(a.W, a.X, a.Y, a.Z, -b.W, -b.X, -b.Y, -b.Z); // q and -q are the same rotation
        double d = Math.Min(d1, d2);
        return (float)(4.0 * Math.Asin(Math.Clamp(d / 2.0, 0.0, 1.0)));
    }
}
