using PicoSteamVrBridge.Math3D;
using PicoSteamVrBridge.Protocol;

namespace PicoSteamVrBridge.SlimeVr;

/// <summary>
/// Converts PICO poses (right-handed stage space: Y-up, -Z forward) into the
/// VRChat-OSC messages SlimeVR expects, inverting SlimeVR's VRCOSCHandler
/// receive math EXACTLY (verified against SlimeVR + ktmath sources):
///
///   receive:  euler YXZ(deg) -> q (ktmath) -> mirror (w,-x,-y,z)
///             -> * postReceivingOffset (180° yaw)   [trackers]
///             -> receivingRotationOffset applied    [head-alignment mode]
///
/// We want the final SlimeVR rotation to equal the PICO rotation q_t, so the
/// sent euler must satisfy  mirror(q_send) * yaw180 == q_t, which gives the
/// compact send quaternion  q_send = (-q.y, q.z, -q.w, q.x).
///
/// Positions: SlimeVR negates incoming Z on every position message, so the
/// converter pre-negates Z ((x, y, -z) sent -> (x, y, z) stored) keeping
/// positions consistent with the rotations. In head-alignment mode SlimeVR
/// re-bases tracker positions onto the SteamVR HMD position using the head
/// messages, making placement origin-free.
///
/// Head messages (alignment mode): SlimeVR builds
///   receivingRotationOffset = headYawSteamVr * inv(mirror(q_head_msg)).
/// Sending the head YAW ONLY, mirror-compensated (msg euler = (0, -yaw, 0)),
/// yields a pure stage->SteamVR yaw rotation, correct for any head pose.
/// (SlimeVR's own yawAlign() also sends yaw-only head rotations.)
/// </summary>
public sealed class OscConverter
{
    private const float Rad2Deg = 180f / MathF.PI;

    private readonly bool _headAlign;
    private readonly Quat _manualYaw;      // identity when offset = 0
    private readonly Vec3 _manualOffset;   // zero when offset = 0

    public OscConverter(bool headAlign, float yawOffsetDeg, Vec3 positionOffsetMeters)
    {
        _headAlign = headAlign;
        _manualYaw = Quat.Yaw(yawOffsetDeg / Rad2Deg);
        _manualOffset = positionOffsetMeters;
    }

    /// <summary>
    /// Queues one OSC bundle's worth of messages for a frame. Head messages go
    /// first so SlimeVR applies the updated alignment offset to the trackers
    /// that follow in the same bundle.
    /// </summary>
    public void Write(OscWriter writer, TrackerFrame frame)
    {
        if (_headAlign && frame.HeadValid)
        {
            var (hp, hq) = Transform(frame.HeadPosition, frame.HeadRotation);
            writer.AddHeadMessage("position", hp.X, hp.Y, -hp.Z); // SlimeVR negates incoming Z

            // Head rotation message carries yaw only, mirror-compensated:
            // mirror(yaw(θ)) == yaw(-θ), so the message euler is (0, -yaw, 0).
            float yawDeg = -hq.Yaw() * Rad2Deg;
            writer.AddHeadMessage("rotation", 0f, yawDeg, 0f);
        }

        foreach (var t in frame.Trackers)
        {
            // Drop joints PICO reports as fully invalid; SlimeVR times them out
            // gracefully instead of freezing a stale pose.
            if (t.Status == 2 || t.Confidence == 2) continue;

            var (p, q) = Transform(t.Position, t.Rotation);
            writer.AddTrackerMessage(t.Id, "position", p.X, p.Y, -p.Z); // SlimeVR negates incoming Z

            var (x, y, z) = TrackerEulerDeg(q);
            writer.AddTrackerMessage(t.Id, "rotation", x, y, z);
        }
    }

    /// <summary>Manual calibration: rotate about stage vertical, then translate.</summary>
    private (Vec3, Quat) Transform(Vec3 p, Quat q) =>
        (p.Rotate(_manualYaw) + _manualOffset, _manualYaw * q);

    /// <summary>PICO quaternion -> OSC YXZ euler (degrees) for a tracker rotation message.</summary>
    public static (float X, float Y, float Z) TrackerEulerDeg(Quat q)
    {
        // Inverse of SlimeVR's (mirror + 180° yaw) receive transform.
        var send = new Quat(-q.Y, q.Z, -q.W, q.X);
        var (x, y, z) = send.ToEulerYxz();
        return (x * Rad2Deg, y * Rad2Deg, z * Rad2Deg);
    }

    /// <summary>The inverse transform of <see cref="TrackerEulerDeg"/> — used by tests
    /// to prove the round trip through SlimeVR's math reproduces the input.</summary>
    public static Quat SimulateSlimeVrReceive(float xDeg, float yDeg, float zDeg)
    {
        var qEuler = Quat.FromEulerYxz(xDeg / Rad2Deg, yDeg / Rad2Deg, zDeg / Rad2Deg);
        return qEuler.Mirror() * Quat.Yaw180; // rot = mirror(q); rot * postReceivingOffset
    }
}
