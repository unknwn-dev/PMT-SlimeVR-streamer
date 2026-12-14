using PicoSteamVrBridge.Math3D;
using PicoSteamVrBridge.Protocol;

namespace PicoSteamVrBridge.Sim;

/// <summary>
/// Generates a synthetic 6-tracker + head stream in PICO stage conventions
/// (right-handed, Y-up, -Z forward), walking slowly in a 0.5 m circle with
/// alternating leg swings. Produces exactly the wire frames the Android sender
/// emits, so the whole receive -> convert -> OSC pipeline can be validated
/// without the headset.
///
/// Tracker ids follow the VRChat OSC convention that SlimeVR maps:
///   1 = waist (pelvis), 2 = left lower leg, 3 = right lower leg,
///   4 = left upper leg, 5 = right upper leg, 6 = chest.
/// </summary>
public sealed class MockTrackerSim
{
    private const float Rate = 90f;
    private float _t;
    private uint _seq;
    private readonly long _startUs = Environment.TickCount64 * 1000L;

    public TrackerFrame NextFrame()
    {
        _t += 1f / Rate;
        float t = _t;

        // Walker path: circle of radius 0.5 m, one lap per ~25 s.
        const float radius = 0.5f;
        const float angularRate = 0.25f;
        float theta = angularRate * t;
        var center = new Vec3(radius * MathF.Sin(theta), 0f, -radius * (1f - MathF.Cos(theta)));

        // Heading: forward = (-sin(yaw), 0, -cos(yaw)) == circle tangent.
        float yaw = MathF.Atan2(-MathF.Cos(theta), MathF.Sin(theta));

        float fwdX = -MathF.Sin(yaw), fwdZ = -MathF.Cos(yaw);
        float rightX = MathF.Cos(yaw), rightZ = -MathF.Sin(yaw);

        float bob = 0.015f * MathF.Sin(6f * t);
        float legPhase = 2f * MathF.PI * 0.9f * t;
        float swingL = MathF.Sin(legPhase);
        float swingR = MathF.Sin(legPhase + MathF.PI);

        var head = Pose(
            Offset(center, fwdX, fwdZ, rightX, rightZ, 0f, 1.62f + bob, 0f),
            Quat.FromEulerYxz(0.10f * MathF.Sin(0.35f * t), yaw + 0.3f * MathF.Sin(0.5f * t), 0f));

        var waist = Pose(
            Offset(center, fwdX, fwdZ, rightX, rightZ, 0f, 1.02f + bob, 0f),
            Quat.FromEulerYxz(0.05f * MathF.Sin(4f * t), yaw, 0.05f * MathF.Sin(4f * t + 1f)));

        var leftThigh = Pose(
            Offset(center, fwdX, fwdZ, rightX, rightZ, 0.10f * swingL, 0.75f + bob, -0.10f),
            Quat.FromEulerYxz(-0.55f * swingL, yaw, 0f));

        var rightThigh = Pose(
            Offset(center, fwdX, fwdZ, rightX, rightZ, 0.10f * swingR, 0.75f + bob, 0.10f),
            Quat.FromEulerYxz(-0.55f * swingR, yaw, 0f));

        var leftShin = Pose(
            Offset(center, fwdX, fwdZ, rightX, rightZ,
                0.16f * swingL, 0.45f + 0.05f * MathF.Max(0f, swingL), -0.10f),
            Quat.FromEulerYxz(-0.20f * swingL, yaw, 0f));

        var rightShin = Pose(
            Offset(center, fwdX, fwdZ, rightX, rightZ,
                0.16f * swingR, 0.45f + 0.05f * MathF.Max(0f, swingR), 0.10f),
            Quat.FromEulerYxz(-0.20f * swingR, yaw, 0f));

        var chest = Pose(
            Offset(center, fwdX, fwdZ, rightX, rightZ, 0f, 1.32f + bob, 0f),
            Quat.FromEulerYxz(0.08f * MathF.Sin(2f * t), yaw, 0.06f * MathF.Sin(2f * t + 0.7f)));

        return new TrackerFrame
        {
            Flags = TrackerProtocol.FlagHeadValid,
            TimestampUs = (ulong)Math.Max(0, Environment.TickCount64 * 1000L - _startUs),
            Sequence = _seq++,
            HeadValid = true,
            HeadPosition = head.Pos,
            HeadRotation = head.Rot,
            Trackers = new[]
            {
                Sample(1, 0, waist),      // waist   <- PICO pelvis  (joint 0)
                Sample(2, 4, leftShin),   // L shin  <- PICO L knee  (joint 4)
                Sample(3, 5, rightShin),  // R shin  <- PICO R knee  (joint 5)
                Sample(4, 1, leftThigh),  // L thigh <- PICO L hip   (joint 1)
                Sample(5, 2, rightThigh), // R thigh <- PICO R hip   (joint 2)
                Sample(6, 6, chest),      // chest   <- PICO spine2  (joint 6)
            },
        };
    }

    private static Vec3 Offset(Vec3 center, float fwdX, float fwdZ, float rightX, float rightZ,
        float lateral, float height, float forward) =>
        new(
            center.X + rightX * lateral + fwdX * forward,
            height,
            center.Z + rightZ * lateral + fwdZ * forward);

    private static (Vec3 Pos, Quat Rot) Pose(Vec3 pos, Quat rot) => (pos, rot);

    private static TrackerSample Sample(byte id, byte joint, (Vec3 Pos, Quat Rot) pose) =>
        new(id, joint, 0, 0, pose.Pos, pose.Rot);
}
