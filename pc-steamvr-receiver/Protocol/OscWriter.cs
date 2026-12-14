using System.Buffers.Binary;
using System.Text;

namespace PicoSteamVrBridge.Protocol;

/// <summary>
/// Minimal OSC 1.0 writer: addresses, float args, and bundles.
/// SlimeVR's JavaOSC accepts standard bundles; we send one bundle per frame
/// containing all head + tracker messages to minimize UDP datagram count.
/// </summary>
public sealed class OscWriter
{
    private readonly List<byte[]> _messages = new();

    public void Clear() => _messages.Clear();

    /// <summary>"/tracking/trackers/{id}/position" or ".../rotation" with 3 float args.</summary>
    public void AddTrackerMessage(int trackerId, string kind, float a, float b, float c) =>
        AddMessage($"/tracking/trackers/{trackerId}/{kind}", a, b, c);

    /// <summary>Head pose messages drive SlimeVR's automatic space alignment (auto mode only).</summary>
    public void AddHeadMessage(string kind, float a, float b, float c) =>
        AddMessage($"/tracking/trackers/head/{kind}", a, b, c);

    public void AddMessage(string address, params float[] args)
    {
        var buffer = new List<byte>(address.Length + 16 + args.Length * 4);

        // Address string, null-terminated, padded to a 4-byte boundary.
        AppendAscii(buffer, address);
        buffer.Add(0);
        while (buffer.Count % 4 != 0) buffer.Add(0);

        // Type tags: ',' followed by one 'f' per argument, null-terminated, padded.
        AppendAscii(buffer, "," + new string('f', args.Length));
        buffer.Add(0);
        while (buffer.Count % 4 != 0) buffer.Add(0);

        // Arguments: big-endian IEEE-754 floats (OSC network byte order).
        Span<byte> scratch = stackalloc byte[4];
        foreach (var arg in args)
        {
            BinaryPrimitives.WriteInt32BigEndian(scratch, BitConverter.SingleToInt32Bits(arg));
            foreach (var b in scratch) buffer.Add(b);
        }

        _messages.Add(buffer.ToArray());
    }

    /// <summary>Serializes all queued messages into a single OSC bundle (timetag = "immediately").</summary>
    public byte[] ToBundle()
    {
        var bundle = new List<byte>(256);
        AppendAscii(bundle, "#bundle");
        bundle.Add(0);
        // Immediate timetag: 64-bit value of 1 (all zero seconds, low bit set).
        bundle.AddRange(new byte[] { 0, 0, 0, 0, 0, 0, 0, 1 });

        Span<byte> size = stackalloc byte[4];
        foreach (var message in _messages)
        {
            BinaryPrimitives.WriteInt32BigEndian(size, message.Length);
            foreach (var b in size) bundle.Add(b);
            bundle.AddRange(message);
        }

        return bundle.ToArray();
    }

    private static void AppendAscii(List<byte> buffer, string value)
    {
        foreach (var c in value) buffer.Add((byte)c);
    }
}
