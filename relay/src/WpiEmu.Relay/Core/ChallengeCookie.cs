using System.Buffers.Binary;
using System.Net;
using System.Security.Cryptography;

namespace WpiEmu.Relay.Core;

/// <summary>
/// Stateless HMAC-SHA256 anti-amplification challenge cookie bound to the client IP, UDP port,
/// and a rolling 15-second time bucket.
/// </summary>
public sealed class ChallengeCookie
{
    private readonly byte[] _secret;
    private readonly TimeSpan _bucketSize;

    public ChallengeCookie(TimeSpan bucketSize, byte[]? secret = null)
    {
        _bucketSize = bucketSize > TimeSpan.Zero ? bucketSize : TimeSpan.FromSeconds(15);
        _secret = secret is { Length: 32 } ? (byte[])secret.Clone() : RandomNumberGenerator.GetBytes(32);
    }

    public byte[] Issue(IPEndPoint remote, DateTimeOffset now)
    {
        long bucket = now.ToUnixTimeSeconds() / Math.Max(1, (long)_bucketSize.TotalSeconds);
        return Compute(remote, bucket);
    }

    public bool Verify(IPEndPoint remote, ReadOnlySpan<byte> cookie, DateTimeOffset now)
    {
        if (cookie.Length != 32) return false;
        long bucket = now.ToUnixTimeSeconds() / Math.Max(1, (long)_bucketSize.TotalSeconds);
        byte[] current = Compute(remote, bucket);
        if (CryptographicOperations.FixedTimeEquals(current, cookie)) return true;
        byte[] previous = Compute(remote, bucket - 1);
        return CryptographicOperations.FixedTimeEquals(previous, cookie);
    }

    private byte[] Compute(IPEndPoint remote, long bucket)
    {
        byte[] ipBytes = remote.Address.GetAddressBytes();
        Span<byte> input = stackalloc byte[ipBytes.Length + 2 + 8];
        ipBytes.CopyTo(input);
        BinaryPrimitives.WriteUInt16BigEndian(input[ipBytes.Length..(ipBytes.Length + 2)], (ushort)remote.Port);
        BinaryPrimitives.WriteInt64BigEndian(input[(ipBytes.Length + 2)..], bucket);
        return HMACSHA256.HashData(_secret, input);
    }
}
