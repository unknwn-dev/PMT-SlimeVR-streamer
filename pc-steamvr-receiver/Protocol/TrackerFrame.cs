using PicoSteamVrBridge.Math3D;

namespace PicoSteamVrBridge.Protocol;

/// <summary>
/// Binary wire protocol: headset sender -> PC receiver, little-endian UDP datagrams.
///
/// Layout:
///   offset size  field
///   0      4     magic 'P','T','R','1'
///   4      1     protocol version (1)
///   5      1     flags (bit0 = head pose valid)
///   6      1     tracker count (6 in the standard setup)
///   7      1     reserved
///   8      8     sender monotonic timestamp, microseconds (u64)
///   16     4     sequence number (u32, wraps)
///   20     28    head pose: pos[3]f32 + quat[4]f32 (w,x,y,z)  [present when flags&1]
///   48     32*N  per tracker:
///                  u8 id       - VRChat OSC tracker id (1=waist,2=left lower leg,
///                                3=right lower leg,4=left upper leg,5=right upper leg)
///                  u8 joint    - PICO XrBodyJointBD index the pose came from
///                                (0=pelvis,1=left hip,2=right hip,4=left knee,5=right knee;
///                                PICO stores a bone's pose in its parent joint)
///                  u8 confidence 0=ok,1=limited,2=invalid
///                  u8 status     0=ok,1=limited,2=invalid
///                  f32[3] pos   - meters, PICO stage space (RH, Y-up, -Z forward)
///                  f32[4] quat  - (w,x,y,z)
/// </summary>
public static class TrackerProtocol
{
    public const byte Magic0 = (byte)'P';
    public const byte Magic1 = (byte)'T';
    public const byte Magic2 = (byte)'R';
    public const byte Magic3 = (byte)'1';
    public const byte Version = 1;

    public const byte FlagHeadValid = 1 << 0;

    public const int HeaderSize = 20;
    public const int HeadSize = 28;          // 3*f32 pos + 4*f32 quat
    public const int TrackerSize = 32;       // 4*u8 + 3*f32 + 4*f32

    public static int ExpectedSize(int trackerCount, bool headValid) =>
        HeaderSize + (headValid ? HeadSize : 0) + trackerCount * TrackerSize;
}

public readonly record struct TrackerSample(
    byte Id,
    byte Joint,
    byte Confidence,
    byte Status,
    Vec3 Position,
    Quat Rotation);

public sealed class TrackerFrame
{
    public byte Flags;
    public ulong TimestampUs;
    public uint Sequence;
    public bool HeadValid;
    public Vec3 HeadPosition;
    public Quat HeadRotation;
    public TrackerSample[] Trackers = Array.Empty<TrackerSample>();

    /// <summary>
    /// Parses a datagram. Returns false (with a reason) on malformed input so the
    /// caller can count bad packets instead of crashing the stream.
    /// </summary>
    public static bool TryParse(ReadOnlySpan<byte> datagram, out TrackerFrame frame, out string? error)
    {
        frame = new TrackerFrame();
        error = null;

        if (datagram.Length < TrackerProtocol.HeaderSize)
        {
            error = "short header";
            return false;
        }

        if (datagram[0] != TrackerProtocol.Magic0 || datagram[1] != TrackerProtocol.Magic1 ||
            datagram[2] != TrackerProtocol.Magic2 || datagram[3] != TrackerProtocol.Magic3)
        {
            error = "bad magic";
            return false;
        }

        if (datagram[4] != TrackerProtocol.Version)
        {
            error = $"unsupported version {datagram[4]}";
            return false;
        }

        byte flags = datagram[5];
        int count = datagram[6];
        ulong ts = ReadU64(datagram, 8);
        uint seq = ReadU32(datagram, 16);

        bool headValid = (flags & TrackerProtocol.FlagHeadValid) != 0;
        int expected = TrackerProtocol.ExpectedSize(count, headValid);
        if (datagram.Length < expected)
        {
            error = $"truncated: {datagram.Length} < {expected}";
            return false;
        }

        frame.Flags = flags;
        frame.TimestampUs = ts;
        frame.Sequence = seq;
        frame.HeadValid = headValid;

        int offset = TrackerProtocol.HeaderSize;
        if (headValid)
        {
            frame.HeadPosition = ReadVec3(datagram, offset);
            frame.HeadRotation = ReadQuat(datagram, offset + 12);
            offset += TrackerProtocol.HeadSize;
        }

        var trackers = new TrackerSample[count];
        for (int i = 0; i < count; i++)
        {
            byte id = datagram[offset];
            byte joint = datagram[offset + 1];
            byte conf = datagram[offset + 2];
            byte status = datagram[offset + 3];
            var pos = ReadVec3(datagram, offset + 4);
            var rot = ReadQuat(datagram, offset + 16);
            trackers[i] = new TrackerSample(id, joint, conf, status, pos, rot);
            offset += TrackerProtocol.TrackerSize;
        }

        frame.Trackers = trackers;
        return true;
    }

    private static uint ReadU32(ReadOnlySpan<byte> s, int o) =>
        (uint)(s[o] | (s[o + 1] << 8) | (s[o + 2] << 16) | (s[o + 3] << 24));

    private static ulong ReadU64(ReadOnlySpan<byte> s, int o)
    {
        uint lo = ReadU32(s, o);
        uint hi = ReadU32(s, o + 4);
        return ((ulong)hi << 32) | lo;
    }

    private static float ReadF32(ReadOnlySpan<byte> s, int o)
    {
        uint bits = ReadU32(s, o);
        return BitConverter.UInt32BitsToSingle(bits);
    }

    private static Vec3 ReadVec3(ReadOnlySpan<byte> s, int o) =>
        new(ReadF32(s, o), ReadF32(s, o + 4), ReadF32(s, o + 8));

    private static Quat ReadQuat(ReadOnlySpan<byte> s, int o) =>
        new(ReadF32(s, o), ReadF32(s, o + 4), ReadF32(s, o + 8), ReadF32(s, o + 12));
}
