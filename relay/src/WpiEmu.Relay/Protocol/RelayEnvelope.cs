using System.Buffers.Binary;

namespace WpiEmu.Relay.Protocol;

public enum RelayPacketType : byte
{
    ChallengeRequest = 1,
    ChallengeResponse = 2,
    CreateRoom = 3,
    CreateRoomAck = 4,
    JoinRoom = 5,
    JoinRoomAck = 6,
    ForwardUnicast = 7,
    ForwardBroadcast = 8,
    KeepAlive = 9,
    LeaveRoom = 10,
    PeerDisconnected = 11,
    ProbePing = 12,
    ProbePong = 13,
}

public enum RelayAckStatus : byte
{
    Ok = 0,
    BadCookie = 1,
    RoomExistsOrNotFound = 2,
    ServerFullOrBadToken = 3,
    RoomFullOrInvalid = 4,
}

public enum DisconnectReason : byte
{
    Left = 0,
    Timeout = 1,
    HostClosed = 2,
}

public readonly record struct RoomId(ulong Hi, ulong Lo)
{
    public static RoomId Zero => new(0, 0);

    public static RoomId FromBytes(ReadOnlySpan<byte> bytes) =>
        new(BinaryPrimitives.ReadUInt64BigEndian(bytes[..8]),
            BinaryPrimitives.ReadUInt64BigEndian(bytes[8..16]));

    public void WriteTo(Span<byte> dest)
    {
        BinaryPrimitives.WriteUInt64BigEndian(dest[..8], Hi);
        BinaryPrimitives.WriteUInt64BigEndian(dest[8..16], Lo);
    }

    public string ToHex()
    {
        Span<byte> buf = stackalloc byte[16];
        WriteTo(buf);
        return Convert.ToHexStringLower(buf);
    }
}

public readonly record struct RelayHeader(
    RelayPacketType Type,
    byte Flags,
    RoomId RoomId,
    ushort SenderPeerId,
    ushort DestPeerId);

public static class RelayEnvelope
{
    public const byte ProtocolVersion = 1;
    public const int HeaderBytes = 28;
    public const int MaxDatagramBytes = 1200;
    public const int MaxPayloadBytes = MaxDatagramBytes - HeaderBytes;
    public const int MinChallengeRequestBytes = 68;
    public const int MinProbePingBytes = 64;
    public const ushort HostPeerId = 1;
    public const ushort BroadcastPeerId = 0xFFFF;

    private static ReadOnlySpan<byte> Magic => "WPR1"u8;

    public static bool TryDecode(ReadOnlySpan<byte> datagram, out RelayHeader header, out ReadOnlySpan<byte> payload)
    {
        header = default;
        payload = default;
        if (datagram.Length < HeaderBytes || datagram.Length > MaxDatagramBytes)
            return false;
        if (!datagram[..4].SequenceEqual(Magic))
            return false;
        if (datagram[4] != ProtocolVersion)
            return false;
        byte typeByte = datagram[5];
        if (typeByte < (byte)RelayPacketType.ChallengeRequest || typeByte > (byte)RelayPacketType.ProbePong)
            return false;

        header = new RelayHeader(
            (RelayPacketType)typeByte,
            datagram[6],
            RoomId.FromBytes(datagram[8..24]),
            BinaryPrimitives.ReadUInt16BigEndian(datagram[24..26]),
            BinaryPrimitives.ReadUInt16BigEndian(datagram[26..28]));
        payload = datagram[HeaderBytes..];
        return true;
    }

    public static byte[] Encode(RelayHeader header, ReadOnlySpan<byte> payload)
    {
        if (payload.Length > MaxPayloadBytes)
            throw new ArgumentOutOfRangeException(nameof(payload), "Payload exceeds MTU limit.");
        byte[] buf = new byte[HeaderBytes + payload.Length];
        EncodeInto(header, payload, buf);
        return buf;
    }

    public static int EncodeInto(RelayHeader header, ReadOnlySpan<byte> payload, Span<byte> dest)
    {
        int total = HeaderBytes + payload.Length;
        if (payload.Length > MaxPayloadBytes || dest.Length < total)
            throw new ArgumentException("Invalid payload or buffer size.");
        Magic.CopyTo(dest[..4]);
        dest[4] = ProtocolVersion;
        dest[5] = (byte)header.Type;
        dest[6] = header.Flags;
        dest[7] = 0;
        header.RoomId.WriteTo(dest[8..24]);
        BinaryPrimitives.WriteUInt16BigEndian(dest[24..26], header.SenderPeerId);
        BinaryPrimitives.WriteUInt16BigEndian(dest[26..28], header.DestPeerId);
        payload.CopyTo(dest[HeaderBytes..total]);
        return total;
    }
}
