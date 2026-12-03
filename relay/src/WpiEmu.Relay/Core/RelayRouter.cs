using System.Buffers.Binary;
using System.Net;
using System.Security.Cryptography;
using WpiEmu.Relay.Protocol;

namespace WpiEmu.Relay.Core;

public readonly record struct OutboundDatagram(IPEndPoint Destination, byte[] Data);

/// <summary>
/// Pure, deterministic UDP room router for the opaque E2E relay. Never inspects or decrypts game payloads.
/// </summary>
public sealed class RelayRouter
{
    private sealed class PeerEntry
    {
        public required ushort PeerId { get; init; }
        public required IPEndPoint EndPoint { get; set; }
        public required DateTimeOffset LastSeen { get; set; }
        public required TokenBucket Limiter { get; init; }
    }

    private sealed class RoomEntry
    {
        public required RoomId Id { get; init; }
        public required byte[] HostJoinToken { get; init; }
        public required byte[] ClientJoinToken { get; init; }
        public required int MaxPeers { get; init; }
        public ushort NextPeerId { get; set; } = 2;
        public Dictionary<ushort, PeerEntry> Peers { get; } = new();
    }

    private readonly RelayOptions _options;
    private readonly ChallengeCookie _cookies;
    private readonly Dictionary<RoomId, RoomEntry> _rooms = new();
    private readonly Dictionary<IPAddress, (TokenBucket Bucket, DateTimeOffset LastSeen)> _ipLimiters = new();
    private readonly TokenBucket _globalLimiter;

    public RelayRouter(RelayOptions? options = null, DateTimeOffset? initialTime = null, byte[]? cookieSecret = null)
    {
        _options = options ?? new RelayOptions();
        DateTimeOffset start = initialTime ?? DateTimeOffset.UtcNow;
        _cookies = new ChallengeCookie(_options.CookieBucket, cookieSecret);
        _globalLimiter = new TokenBucket(_options.MaxPacketsPerSecondGlobal, start);
    }

    public int ActiveRoomCount => _rooms.Count;
    public int ActivePeerCount => _rooms.Values.Sum(r => r.Peers.Count);
    public long DroppedInvalid { get; private set; }
    public long DroppedRateLimited { get; private set; }
    public long ForwardedPackets { get; private set; }

    public void HandleDatagram(IPEndPoint sender, ReadOnlySpan<byte> datagram, DateTimeOffset now, List<OutboundDatagram> outbound)
    {
        if (!_globalLimiter.TryConsume(now) || !AllowIp(sender.Address, now))
        {
            DroppedRateLimited++;
            return;
        }

        if (!RelayEnvelope.TryDecode(datagram, out RelayHeader header, out ReadOnlySpan<byte> payload))
        {
            DroppedInvalid++;
            return;
        }

        switch (header.Type)
        {
            case RelayPacketType.ProbePing:
                HandleProbePing(sender, datagram.Length, payload, outbound);
                break;
            case RelayPacketType.ChallengeRequest:
                HandleChallengeRequest(sender, datagram.Length, payload, now, outbound);
                break;
            case RelayPacketType.CreateRoom:
                HandleCreateRoom(sender, header.RoomId, payload, now, outbound);
                break;
            case RelayPacketType.JoinRoom:
                HandleJoinRoom(sender, header.RoomId, payload, now, outbound);
                break;
            case RelayPacketType.ForwardUnicast:
                HandleForwardUnicast(sender, header, payload, now, outbound);
                break;
            case RelayPacketType.ForwardBroadcast:
                HandleForwardBroadcast(sender, header, payload, now, outbound);
                break;
            case RelayPacketType.KeepAlive:
                HandleKeepAlive(sender, header, payload, now, outbound);
                break;
            case RelayPacketType.LeaveRoom:
                HandleLeaveRoom(sender, header, outbound);
                break;
            default:
                DroppedInvalid++;
                break;
        }
    }

    public void SweepExpired(DateTimeOffset now, List<OutboundDatagram> outbound)
    {
        List<RoomId>? deadRooms = null;
        foreach (RoomEntry room in _rooms.Values)
        {
            if (room.Peers.TryGetValue(RelayEnvelope.HostPeerId, out PeerEntry? host) &&
                (now - host.LastSeen) > _options.IdleTimeout)
            {
                NotifyRoomClosed(room, outbound);
                deadRooms ??= new List<RoomId>();
                deadRooms.Add(room.Id);
                continue;
            }

            List<ushort>? expiredPeers = null;
            foreach (PeerEntry peer in room.Peers.Values)
            {
                if (peer.PeerId != RelayEnvelope.HostPeerId && (now - peer.LastSeen) > _options.IdleTimeout)
                {
                    expiredPeers ??= new List<ushort>();
                    expiredPeers.Add(peer.PeerId);
                }
            }
            if (expiredPeers is not null)
            {
                foreach (ushort pid in expiredPeers)
                {
                    room.Peers.Remove(pid);
                    NotifyHostPeerDisconnected(room, pid, DisconnectReason.Timeout, outbound);
                }
            }
        }

        if (deadRooms is not null)
        {
            foreach (RoomId id in deadRooms) _rooms.Remove(id);
        }

        // Prune stale IP rate-limiter buckets to keep memory bounded
        if (_ipLimiters.Count > 1024)
        {
            var staleIps = _ipLimiters.Where(kv => (now - kv.Value.LastSeen) > TimeSpan.FromMinutes(2)).Select(kv => kv.Key).ToList();
            foreach (IPAddress ip in staleIps) _ipLimiters.Remove(ip);
        }
    }

    private bool AllowIp(IPAddress ip, DateTimeOffset now)
    {
        if (!_ipLimiters.TryGetValue(ip, out var entry))
        {
            entry = (new TokenBucket(_options.MaxPacketsPerSecondPerIp, now), now);
        }
        bool ok = entry.Bucket.TryConsume(now);
        _ipLimiters[ip] = (entry.Bucket, now);
        return ok;
    }

    private void HandleProbePing(IPEndPoint sender, int rawLength, ReadOnlySpan<byte> payload, List<OutboundDatagram> outbound)
    {
        if (rawLength < RelayEnvelope.MinProbePingBytes || payload.Length < 8)
        {
            DroppedInvalid++;
            return;
        }
        Span<byte> resp = stackalloc byte[13];
        payload[..8].CopyTo(resp[..8]);
        BinaryPrimitives.WriteUInt16BigEndian(resp[8..10], (ushort)Math.Min(ushort.MaxValue, ActiveRoomCount));
        BinaryPrimitives.WriteUInt16BigEndian(resp[10..12], (ushort)Math.Min(ushort.MaxValue, ActivePeerCount));
        resp[12] = RelayEnvelope.ProtocolVersion;
        outbound.Add(new OutboundDatagram(
            sender,
            RelayEnvelope.Encode(new RelayHeader(RelayPacketType.ProbePong, 0, RoomId.Zero, 0, 0), resp)));
    }

    private void HandleChallengeRequest(IPEndPoint sender, int rawLength, ReadOnlySpan<byte> payload, DateTimeOffset now, List<OutboundDatagram> outbound)
    {
        if (rawLength < RelayEnvelope.MinChallengeRequestBytes || payload.Length < 8)
        {
            DroppedInvalid++;
            return;
        }
        byte[] cookie = _cookies.Issue(sender, now);
        Span<byte> resp = stackalloc byte[40];
        payload[..8].CopyTo(resp[..8]);
        cookie.CopyTo(resp[8..40]);
        outbound.Add(new OutboundDatagram(
            sender,
            RelayEnvelope.Encode(new RelayHeader(RelayPacketType.ChallengeResponse, 0, RoomId.Zero, 0, 0), resp)));
    }

    private void HandleCreateRoom(IPEndPoint sender, RoomId roomId, ReadOnlySpan<byte> payload, DateTimeOffset now, List<OutboundDatagram> outbound)
    {
        if (payload.Length < 97 || roomId == RoomId.Zero)
        {
            SendCreateAck(sender, roomId, RelayAckStatus.RoomFullOrInvalid, 0, outbound);
            return;
        }
        if (!_cookies.Verify(sender, payload[..32], now))
        {
            SendCreateAck(sender, roomId, RelayAckStatus.BadCookie, 0, outbound);
            return;
        }
        ReadOnlySpan<byte> hostTok = payload[32..64];
        ReadOnlySpan<byte> clientTok = payload[64..96];
        int maxPeers = Math.Clamp(payload[96], (byte)1, (byte)_options.MaxPeersPerRoom);

        if (_rooms.TryGetValue(roomId, out RoomEntry? existing))
        {
            // Idempotent retry by the same host holding the matching hostJoinToken
            if (CryptographicOperations.FixedTimeEquals(existing.HostJoinToken, hostTok))
            {
                existing.Peers[RelayEnvelope.HostPeerId].EndPoint = sender;
                existing.Peers[RelayEnvelope.HostPeerId].LastSeen = now;
                SendCreateAck(sender, roomId, RelayAckStatus.Ok, RelayEnvelope.HostPeerId, outbound);
                return;
            }
            SendCreateAck(sender, roomId, RelayAckStatus.RoomExistsOrNotFound, 0, outbound);
            return;
        }

        if (_rooms.Count >= _options.MaxRooms)
        {
            SendCreateAck(sender, roomId, RelayAckStatus.ServerFullOrBadToken, 0, outbound);
            return;
        }

        var room = new RoomEntry
        {
            Id = roomId,
            HostJoinToken = hostTok.ToArray(),
            ClientJoinToken = clientTok.ToArray(),
            MaxPeers = maxPeers,
        };
        room.Peers[RelayEnvelope.HostPeerId] = new PeerEntry
        {
            PeerId = RelayEnvelope.HostPeerId,
            EndPoint = sender,
            LastSeen = now,
            Limiter = new TokenBucket(_options.MaxPacketsPerSecondPerPeer, now),
        };
        _rooms[roomId] = room;
        SendCreateAck(sender, roomId, RelayAckStatus.Ok, RelayEnvelope.HostPeerId, outbound);
    }

    private void HandleJoinRoom(IPEndPoint sender, RoomId roomId, ReadOnlySpan<byte> payload, DateTimeOffset now, List<OutboundDatagram> outbound)
    {
        if (payload.Length < 64 || roomId == RoomId.Zero)
        {
            SendJoinAck(sender, roomId, RelayAckStatus.RoomFullOrInvalid, 0, outbound);
            return;
        }
        if (!_cookies.Verify(sender, payload[..32], now))
        {
            SendJoinAck(sender, roomId, RelayAckStatus.BadCookie, 0, outbound);
            return;
        }
        if (!_rooms.TryGetValue(roomId, out RoomEntry? room))
        {
            SendJoinAck(sender, roomId, RelayAckStatus.RoomExistsOrNotFound, 0, outbound);
            return;
        }
        if (!CryptographicOperations.FixedTimeEquals(room.ClientJoinToken, payload[32..64]))
        {
            SendJoinAck(sender, roomId, RelayAckStatus.ServerFullOrBadToken, 0, outbound);
            return;
        }

        // Idempotent retry from the same client endpoint
        foreach (PeerEntry existing in room.Peers.Values)
        {
            if (existing.PeerId != RelayEnvelope.HostPeerId && existing.EndPoint.Equals(sender))
            {
                existing.LastSeen = now;
                SendJoinAck(sender, roomId, RelayAckStatus.Ok, existing.PeerId, outbound);
                return;
            }
        }

        if (room.Peers.Count - 1 >= room.MaxPeers)
        {
            SendJoinAck(sender, roomId, RelayAckStatus.RoomFullOrInvalid, 0, outbound);
            return;
        }

        ushort assigned = room.NextPeerId++;
        if (room.NextPeerId < 2 || room.NextPeerId == RelayEnvelope.BroadcastPeerId) room.NextPeerId = 2;
        while (room.Peers.ContainsKey(assigned))
        {
            assigned++;
            if (assigned < 2 || assigned == RelayEnvelope.BroadcastPeerId) assigned = 2;
        }

        room.Peers[assigned] = new PeerEntry
        {
            PeerId = assigned,
            EndPoint = sender,
            LastSeen = now,
            Limiter = new TokenBucket(_options.MaxPacketsPerSecondPerPeer, now),
        };
        SendJoinAck(sender, roomId, RelayAckStatus.Ok, assigned, outbound);
    }

    private void HandleForwardUnicast(IPEndPoint sender, RelayHeader header, ReadOnlySpan<byte> payload, DateTimeOffset now, List<OutboundDatagram> outbound)
    {
        if (payload.IsEmpty || !_rooms.TryGetValue(header.RoomId, out RoomEntry? room))
        {
            DroppedInvalid++;
            return;
        }
        if (!room.Peers.TryGetValue(header.SenderPeerId, out PeerEntry? src) || !src.EndPoint.Equals(sender))
        {
            DroppedInvalid++;
            return;
        }
        if (!src.Limiter.TryConsume(now))
        {
            DroppedRateLimited++;
            return;
        }
        src.LastSeen = now;

        if (!room.Peers.TryGetValue(header.DestPeerId, out PeerEntry? dst) || dst.PeerId == src.PeerId)
        {
            return;
        }
        byte[] wire = RelayEnvelope.Encode(header, payload);
        outbound.Add(new OutboundDatagram(dst.EndPoint, wire));
        ForwardedPackets++;
    }

    private void HandleForwardBroadcast(IPEndPoint sender, RelayHeader header, ReadOnlySpan<byte> payload, DateTimeOffset now, List<OutboundDatagram> outbound)
    {
        // Strictly host-only: only registered HostPeerId matching host's UDP endpoint may broadcast.
        if (payload.IsEmpty || header.SenderPeerId != RelayEnvelope.HostPeerId ||
            !_rooms.TryGetValue(header.RoomId, out RoomEntry? room))
        {
            DroppedInvalid++;
            return;
        }
        if (!room.Peers.TryGetValue(RelayEnvelope.HostPeerId, out PeerEntry? host) || !host.EndPoint.Equals(sender))
        {
            DroppedInvalid++;
            return;
        }
        if (!host.Limiter.TryConsume(now))
        {
            DroppedRateLimited++;
            return;
        }
        host.LastSeen = now;

        if (room.Peers.Count <= 1) return;
        byte[] wire = RelayEnvelope.Encode(
            new RelayHeader(RelayPacketType.ForwardBroadcast, header.Flags, header.RoomId, RelayEnvelope.HostPeerId, RelayEnvelope.BroadcastPeerId),
            payload);
        foreach (PeerEntry peer in room.Peers.Values)
        {
            if (peer.PeerId == RelayEnvelope.HostPeerId) continue;
            outbound.Add(new OutboundDatagram(peer.EndPoint, wire));
            ForwardedPackets++;
        }
    }

    private void HandleKeepAlive(IPEndPoint sender, RelayHeader header, ReadOnlySpan<byte> payload, DateTimeOffset now, List<OutboundDatagram> outbound)
    {
        if (!_rooms.TryGetValue(header.RoomId, out RoomEntry? room))
        {
            // Notify peers (including a host whose room vanished after a relay restart) immediately
            // instead of forcing a 10-15 s silent timeout. Payload is 3 B (< 8 B KeepAlive payload = zero amplification).
            if (header.RoomId != RoomId.Zero && payload.Length >= 8)
            {
                Span<byte> p = stackalloc byte[3];
                BinaryPrimitives.WriteUInt16BigEndian(p[..2], RelayEnvelope.HostPeerId);
                p[2] = (byte)DisconnectReason.HostClosed;
                outbound.Add(new OutboundDatagram(
                    sender,
                    RelayEnvelope.Encode(new RelayHeader(RelayPacketType.PeerDisconnected, 0, header.RoomId, 0, header.SenderPeerId), p)));
            }
            return;
        }
        if (!room.Peers.TryGetValue(header.SenderPeerId, out PeerEntry? peer) || !peer.EndPoint.Equals(sender)) return;
        peer.LastSeen = now;
        outbound.Add(new OutboundDatagram(
            sender,
            RelayEnvelope.Encode(new RelayHeader(RelayPacketType.KeepAlive, 0, header.RoomId, 0, peer.PeerId), payload)));
    }

    private void HandleLeaveRoom(IPEndPoint sender, RelayHeader header, List<OutboundDatagram> outbound)
    {
        if (!_rooms.TryGetValue(header.RoomId, out RoomEntry? room)) return;
        if (!room.Peers.TryGetValue(header.SenderPeerId, out PeerEntry? peer) || !peer.EndPoint.Equals(sender)) return;
        if (peer.PeerId == RelayEnvelope.HostPeerId)
        {
            NotifyRoomClosed(room, outbound);
            _rooms.Remove(header.RoomId);
        }
        else
        {
            room.Peers.Remove(peer.PeerId);
            NotifyHostPeerDisconnected(room, peer.PeerId, DisconnectReason.Left, outbound);
        }
    }

    private static void SendCreateAck(IPEndPoint dest, RoomId roomId, RelayAckStatus status, ushort peerId, List<OutboundDatagram> outbound)
    {
        Span<byte> p = stackalloc byte[3];
        p[0] = (byte)status;
        BinaryPrimitives.WriteUInt16BigEndian(p[1..3], peerId);
        outbound.Add(new OutboundDatagram(
            dest,
            RelayEnvelope.Encode(new RelayHeader(RelayPacketType.CreateRoomAck, 0, roomId, 0, peerId), p)));
    }

    private static void SendJoinAck(IPEndPoint dest, RoomId roomId, RelayAckStatus status, ushort peerId, List<OutboundDatagram> outbound)
    {
        Span<byte> p = stackalloc byte[5];
        p[0] = (byte)status;
        BinaryPrimitives.WriteUInt16BigEndian(p[1..3], peerId);
        BinaryPrimitives.WriteUInt16BigEndian(p[3..5], RelayEnvelope.HostPeerId);
        outbound.Add(new OutboundDatagram(
            dest,
            RelayEnvelope.Encode(new RelayHeader(RelayPacketType.JoinRoomAck, 0, roomId, 0, peerId), p)));
    }

    private static void NotifyHostPeerDisconnected(RoomEntry room, ushort peerId, DisconnectReason reason, List<OutboundDatagram> outbound)
    {
        if (!room.Peers.TryGetValue(RelayEnvelope.HostPeerId, out PeerEntry? host)) return;
        Span<byte> p = stackalloc byte[3];
        BinaryPrimitives.WriteUInt16BigEndian(p[..2], peerId);
        p[2] = (byte)reason;
        outbound.Add(new OutboundDatagram(
            host.EndPoint,
            RelayEnvelope.Encode(new RelayHeader(RelayPacketType.PeerDisconnected, 0, room.Id, 0, RelayEnvelope.HostPeerId), p)));
    }

    private static void NotifyRoomClosed(RoomEntry room, List<OutboundDatagram> outbound)
    {
        Span<byte> p = stackalloc byte[3];
        BinaryPrimitives.WriteUInt16BigEndian(p[..2], RelayEnvelope.HostPeerId);
        p[2] = (byte)DisconnectReason.HostClosed;
        foreach (PeerEntry peer in room.Peers.Values)
        {
            if (peer.PeerId == RelayEnvelope.HostPeerId) continue;
            outbound.Add(new OutboundDatagram(
                peer.EndPoint,
                RelayEnvelope.Encode(new RelayHeader(RelayPacketType.PeerDisconnected, 0, room.Id, 0, peer.PeerId), p)));
        }
    }
}
