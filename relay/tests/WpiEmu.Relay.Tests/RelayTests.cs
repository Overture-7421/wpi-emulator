using System.Buffers.Binary;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Text.Json;
using WpiEmu.Relay.Core;
using WpiEmu.Relay.Net;
using WpiEmu.Relay.Protocol;
using Xunit;

namespace WpiEmu.Relay.Tests;

public sealed class RelayTests
{
    private static readonly IPEndPoint HostEp = new(IPAddress.Parse("198.51.100.10"), 40001);
    private static readonly IPEndPoint Client1Ep = new(IPAddress.Parse("198.51.100.11"), 40002);
    private static readonly IPEndPoint Client2Ep = new(IPAddress.Parse("198.51.100.12"), 40003);
    private static readonly IPEndPoint AttackerEp = new(IPAddress.Parse("203.0.113.99"), 55555);

    private static string FindRepoRoot()
    {
        DirectoryInfo? dir = new(AppContext.BaseDirectory);
        while (dir is not null)
        {
            if (File.Exists(Path.Combine(dir.FullName, "relay", "vectors", "relay_vectors.json")))
                return dir.FullName;
            dir = dir.Parent;
        }
        throw new DirectoryNotFoundException("Could not locate relay/vectors/relay_vectors.json");
    }

    [Fact]
    public void Envelope_Matches_Shared_Golden_Vectors_With_Cpp()
    {
        string path = Path.Combine(FindRepoRoot(), "relay", "vectors", "relay_vectors.json");
        using JsonDocument doc = JsonDocument.Parse(File.ReadAllText(path));
        var vectors = doc.RootElement.GetProperty("vectors");
        Assert.True(vectors.GetArrayLength() >= 4);

        foreach (JsonElement v in vectors.EnumerateArray())
        {
            var type = (RelayPacketType)v.GetProperty("type").GetByte();
            byte flags = v.GetProperty("flags").GetByte();
            RoomId roomId = RoomId.FromBytes(Convert.FromHexString(v.GetProperty("roomIdHex").GetString()!));
            ushort sender = v.GetProperty("senderPeerId").GetUInt16();
            ushort dest = v.GetProperty("destPeerId").GetUInt16();
            byte[] payload = Convert.FromHexString(v.GetProperty("payloadHex").GetString()!);
            string expectedHex = v.GetProperty("wireHex").GetString()!;

            byte[] wire = RelayEnvelope.Encode(new RelayHeader(type, flags, roomId, sender, dest), payload);
            Assert.Equal(expectedHex, Convert.ToHexStringLower(wire));

            Assert.True(RelayEnvelope.TryDecode(wire, out RelayHeader dec, out ReadOnlySpan<byte> decPayload));
            Assert.Equal(type, dec.Type);
            Assert.Equal(flags, dec.Flags);
            Assert.Equal(roomId, dec.RoomId);
            Assert.Equal(sender, dec.SenderPeerId);
            Assert.Equal(dest, dec.DestPeerId);
            Assert.Equal(payload, decPayload.ToArray());
        }
    }

    private static byte[] ObtainCookie(RelayRouter router, IPEndPoint ep, DateTimeOffset now)
    {
        byte[] payload = new byte[RelayEnvelope.MinChallengeRequestBytes - RelayEnvelope.HeaderBytes];
        payload[0] = 0xAA;
        byte[] req = RelayEnvelope.Encode(new RelayHeader(RelayPacketType.ChallengeRequest, 0, RoomId.Zero, 0, 0), payload);
        var outb = new List<OutboundDatagram>();
        router.HandleDatagram(ep, req, now, outb);
        Assert.Single(outb);
        Assert.True(RelayEnvelope.TryDecode(outb[0].Data, out RelayHeader hdr, out ReadOnlySpan<byte> resp));
        Assert.Equal(RelayPacketType.ChallengeResponse, hdr.Type);
        Assert.Equal(40, resp.Length);
        return resp[8..40].ToArray();
    }

    [Fact]
    public void Router_Drops_Unpadded_Amplification_Requests()
    {
        var now = DateTimeOffset.UtcNow;
        var router = new RelayRouter(initialTime: now);
        var outb = new List<OutboundDatagram>();

        byte[] shortProbe = RelayEnvelope.Encode(new RelayHeader(RelayPacketType.ProbePing, 0, RoomId.Zero, 0, 0), new byte[8]);
        router.HandleDatagram(AttackerEp, shortProbe, now, outb);
        Assert.Empty(outb);

        byte[] shortChallenge = RelayEnvelope.Encode(new RelayHeader(RelayPacketType.ChallengeRequest, 0, RoomId.Zero, 0, 0), new byte[8]);
        router.HandleDatagram(AttackerEp, shortChallenge, now, outb);
        Assert.Empty(outb);
        Assert.Equal(2, router.DroppedInvalid);
    }

    [Fact]
    public void Router_Forwards_Unicast_And_HostOnly_Broadcast_And_Enforces_Auth()
    {
        var now = DateTimeOffset.UtcNow;
        var router = new RelayRouter(initialTime: now);
        var roomId = new RoomId(0x0102030405060708UL, 0x1112131415161718UL);
        byte[] hostTok = Enumerable.Repeat((byte)0x11, 32).ToArray();
        byte[] clientTok = Enumerable.Repeat((byte)0x22, 32).ToArray();

        // 1. Host creates room with valid cookie
        byte[] hostCookie = ObtainCookie(router, HostEp, now);
        byte[] createPayload = new byte[97];
        hostCookie.CopyTo(createPayload, 0);
        hostTok.CopyTo(createPayload, 32);
        clientTok.CopyTo(createPayload, 64);
        createPayload[96] = 6;

        var outb = new List<OutboundDatagram>();
        router.HandleDatagram(HostEp, RelayEnvelope.Encode(new RelayHeader(RelayPacketType.CreateRoom, 0, roomId, 0, 0), createPayload), now, outb);
        Assert.Single(outb);
        Assert.True(RelayEnvelope.TryDecode(outb[0].Data, out RelayHeader createAckHdr, out ReadOnlySpan<byte> createAck));
        Assert.Equal(RelayPacketType.CreateRoomAck, createAckHdr.Type);
        Assert.Equal((byte)RelayAckStatus.Ok, createAck[0]);
        Assert.Equal(RelayEnvelope.HostPeerId, BinaryPrimitives.ReadUInt16BigEndian(createAck[1..3]));

        // 2. Two clients join; wrong token is rejected
        ushort JoinClient(IPEndPoint ep, byte[] token, RelayAckStatus expected)
        {
            byte[] c = ObtainCookie(router, ep, now);
            byte[] jp = new byte[64];
            c.CopyTo(jp, 0);
            token.CopyTo(jp, 32);
            var o = new List<OutboundDatagram>();
            router.HandleDatagram(ep, RelayEnvelope.Encode(new RelayHeader(RelayPacketType.JoinRoom, 0, roomId, 0, 0), jp), now, o);
            Assert.Single(o);
            Assert.True(RelayEnvelope.TryDecode(o[0].Data, out RelayHeader jh, out ReadOnlySpan<byte> ja));
            Assert.Equal(RelayPacketType.JoinRoomAck, jh.Type);
            Assert.Equal((byte)expected, ja[0]);
            return BinaryPrimitives.ReadUInt16BigEndian(ja[1..3]);
        }

        _ = JoinClient(AttackerEp, Enumerable.Repeat((byte)0x99, 32).ToArray(), RelayAckStatus.ServerFullOrBadToken);
        ushort c1 = JoinClient(Client1Ep, clientTok, RelayAckStatus.Ok);
        ushort c2 = JoinClient(Client2Ep, clientTok, RelayAckStatus.Ok);
        Assert.Equal(1, router.ActiveRoomCount);
        Assert.Equal(3, router.ActivePeerCount);

        // 3. Client1 -> Host unicast forwards opaque ciphertext untouched
        byte[] cipher = [0xDE, 0xAD, 0xBE, 0xEF];
        outb.Clear();
        router.HandleDatagram(Client1Ep, RelayEnvelope.Encode(new RelayHeader(RelayPacketType.ForwardUnicast, 0, roomId, c1, RelayEnvelope.HostPeerId), cipher), now, outb);
        Assert.Single(outb);
        Assert.Equal(HostEp, outb[0].Destination);
        Assert.True(RelayEnvelope.TryDecode(outb[0].Data, out _, out ReadOnlySpan<byte> fwdPayload));
        Assert.Equal(cipher, fwdPayload.ToArray());

        // 4. Spoofed source IP pretending to be Client1 is rejected
        outb.Clear();
        router.HandleDatagram(AttackerEp, RelayEnvelope.Encode(new RelayHeader(RelayPacketType.ForwardUnicast, 0, roomId, c1, RelayEnvelope.HostPeerId), cipher), now, outb);
        Assert.Empty(outb);

        // 5. Client1 attempting ForwardBroadcast is REJECTED (host-only!)
        outb.Clear();
        router.HandleDatagram(Client1Ep, RelayEnvelope.Encode(new RelayHeader(RelayPacketType.ForwardBroadcast, 0, roomId, c1, RelayEnvelope.BroadcastPeerId), cipher), now, outb);
        Assert.Empty(outb);

        // 6. Host ForwardBroadcast fans out to both Client1 and Client2
        outb.Clear();
        router.HandleDatagram(HostEp, RelayEnvelope.Encode(new RelayHeader(RelayPacketType.ForwardBroadcast, 0, roomId, RelayEnvelope.HostPeerId, RelayEnvelope.BroadcastPeerId), cipher), now, outb);
        Assert.Equal(2, outb.Count);
        Assert.Contains(outb, d => d.Destination.Equals(Client1Ep));
        Assert.Contains(outb, d => d.Destination.Equals(Client2Ep));

        // 7. Idle timeout removes Client2 and notifies host; host timeout closes room
        outb.Clear();
        router.HandleDatagram(HostEp, RelayEnvelope.Encode(new RelayHeader(RelayPacketType.KeepAlive, 0, roomId, RelayEnvelope.HostPeerId, 0), new byte[8]), now + TimeSpan.FromSeconds(20), outb);
        router.HandleDatagram(Client1Ep, RelayEnvelope.Encode(new RelayHeader(RelayPacketType.KeepAlive, 0, roomId, c1, 0), new byte[8]), now + TimeSpan.FromSeconds(20), outb);
        outb.Clear();
        router.SweepExpired(now + TimeSpan.FromSeconds(35), outb);
        Assert.Single(outb);
        Assert.Equal(HostEp, outb[0].Destination);
        Assert.Equal(2, router.ActivePeerCount);

        outb.Clear();
        router.SweepExpired(now + TimeSpan.FromSeconds(60), outb);
        Assert.Equal(0, router.ActiveRoomCount);
        Assert.Single(outb);
        Assert.Equal(Client1Ep, outb[0].Destination);
    }

    [Fact]
    public async Task Live_RelayServer_Responds_To_Udp_Probe_And_Tcp_Health()
    {
        var opts = new RelayOptions { UdpPort = 0, HealthPort = 0 };
        await using var server = new RelayServer(opts, IPAddress.Loopback, enableHealthServer: true);
        using var cts = new CancellationTokenSource();
        Task runTask = server.RunAsync(cts.Token);

        try
        {
            // UDP ProbePing -> ProbePong
            using var udp = new UdpClient();
            byte[] payload = new byte[RelayEnvelope.MinProbePingBytes - RelayEnvelope.HeaderBytes];
            BinaryPrimitives.WriteUInt64BigEndian(payload, 0x0123456789ABCDEFUL);
            byte[] wire = RelayEnvelope.Encode(new RelayHeader(RelayPacketType.ProbePing, 0, RoomId.Zero, 0, 0), payload);
            await udp.SendAsync(wire, server.LocalUdpEndPoint);

            using var rxCts = new CancellationTokenSource(2000);
            UdpReceiveResult rx = await udp.ReceiveAsync(rxCts.Token);
            Assert.True(RelayEnvelope.TryDecode(rx.Buffer, out RelayHeader hdr, out ReadOnlySpan<byte> pong));
            Assert.Equal(RelayPacketType.ProbePong, hdr.Type);
            Assert.Equal(0x0123456789ABCDEFUL, BinaryPrimitives.ReadUInt64BigEndian(pong[..8]));
            Assert.Equal(RelayEnvelope.ProtocolVersion, pong[12]);

            // TCP /healthz returns 200 OK JSON
            using var tcp = new TcpClient();
            await tcp.ConnectAsync(IPAddress.Loopback, server.LocalHealthEndPoint!.Port);
            await using NetworkStream ns = tcp.GetStream();
            await ns.WriteAsync(Encoding.ASCII.GetBytes("GET /healthz HTTP/1.1\r\nHost: localhost\r\n\r\n"));
            byte[] respBuf = new byte[1024];
            int n = await ns.ReadAsync(respBuf);
            string resp = Encoding.UTF8.GetString(respBuf, 0, n);
            Assert.Contains("200 OK", resp);
            Assert.Contains("\"status\":\"ok\"", resp);
        }
        finally
        {
            cts.Cancel();
            await runTask;
        }
    }

    [Fact]
    public void Router_Enforces_PerIp_And_PerPeer_RateLimits_And_Survives_Fuzzing()
    {
        var now = DateTimeOffset.UtcNow;
        var opts = new RelayOptions { MaxPacketsPerSecondPerIp = 20.0, MaxPacketsPerSecondPerPeer = 15.0 };
        var router = new RelayRouter(opts, now);
        var outb = new List<OutboundDatagram>();

        // 1. Per-IP flood drops packets above bucket capacity while another IP stays unaffected
        byte[] pingPayload = new byte[RelayEnvelope.MinProbePingBytes - RelayEnvelope.HeaderBytes];
        byte[] ping = RelayEnvelope.Encode(new RelayHeader(RelayPacketType.ProbePing, 0, RoomId.Zero, 0, 0), pingPayload);
        int accepted = 0;
        for (int i = 0; i < 60; i++)
        {
            outb.Clear();
            router.HandleDatagram(AttackerEp, ping, now, outb);
            if (outb.Count == 1) accepted++;
        }
        Assert.InRange(accepted, 10, 25);
        Assert.True(router.DroppedRateLimited >= 35);

        outb.Clear();
        router.HandleDatagram(HostEp, ping, now, outb);
        Assert.Single(outb);

        // 2. Hostile fuzzing: 2000 random malformed datagrams never throw
        var rng = new Random(98765);
        var fuzzRouter = new RelayRouter(new RelayOptions { MaxPacketsPerSecondPerIp = 100_000, MaxPacketsPerSecondGlobal = 100_000 }, now);
        for (int i = 0; i < 2000; i++)
        {
            byte[] junk = new byte[rng.Next(0, 1300)];
            rng.NextBytes(junk);
            outb.Clear();
            fuzzRouter.HandleDatagram(AttackerEp, junk, now, outb);
        }
        Assert.Equal(0, fuzzRouter.ActiveRoomCount);
    }

    [Fact]
    public void Router_Capacity_100_Concurrent_6Player_Rooms_Forward_Broadcasts()
    {
        var now = DateTimeOffset.UtcNow;
        var opts = new RelayOptions { MaxRooms = 128, MaxPacketsPerSecondPerIp = 100_000, MaxPacketsPerSecondPerPeer = 100_000, MaxPacketsPerSecondGlobal = 500_000 };
        var router = new RelayRouter(opts, now);
        var outb = new List<OutboundDatagram>();

        byte[] hostTok = Enumerable.Repeat((byte)0x33, 32).ToArray();
        byte[] clientTok = Enumerable.Repeat((byte)0x44, 32).ToArray();
        var rooms = new List<(RoomId Id, IPEndPoint Host)>(100);

        for (int r = 0; r < 100; r++)
        {
            var roomId = new RoomId((ulong)(r + 1), 0xABCDEF0123456789UL);
            var hostEp = new IPEndPoint(IPAddress.Parse($"10.1.{r}.1"), 40000);
            byte[] hc = ObtainCookie(router, hostEp, now);
            byte[] cp = new byte[97];
            hc.CopyTo(cp, 0);
            hostTok.CopyTo(cp, 32);
            clientTok.CopyTo(cp, 64);
            cp[96] = 6;
            outb.Clear();
            router.HandleDatagram(hostEp, RelayEnvelope.Encode(new RelayHeader(RelayPacketType.CreateRoom, 0, roomId, 0, 0), cp), now, outb);

            for (int p = 0; p < 5; p++)
            {
                var cep = new IPEndPoint(IPAddress.Parse($"10.1.{r}.{p + 2}"), 40001 + p);
                byte[] cc = ObtainCookie(router, cep, now);
                byte[] jp = new byte[64];
                cc.CopyTo(jp, 0);
                clientTok.CopyTo(jp, 32);
                outb.Clear();
                router.HandleDatagram(cep, RelayEnvelope.Encode(new RelayHeader(RelayPacketType.JoinRoom, 0, roomId, 0, 0), jp), now, outb);
            }
            rooms.Add((roomId, hostEp));
        }

        Assert.Equal(100, router.ActiveRoomCount);
        Assert.Equal(600, router.ActivePeerCount);

        // Broadcast 10 snapshots per room (1000 host uploads -> 5000 client fanout datagrams)
        byte[] payload = new byte[400];
        for (int tick = 0; tick < 10; tick++)
        {
            foreach (var (id, hostEp) in rooms)
            {
                outb.Clear();
                router.HandleDatagram(hostEp, RelayEnvelope.Encode(new RelayHeader(RelayPacketType.ForwardBroadcast, 0, id, RelayEnvelope.HostPeerId, RelayEnvelope.BroadcastPeerId), payload), now, outb);
                Assert.Equal(5, outb.Count);
            }
        }
        Assert.Equal(5000, router.ForwardedPackets);
    }

    [Fact]
    public void KeepAlive_For_Missing_Room_Notifies_PeerDisconnected_Without_Amplification()
    {
        var now = DateTimeOffset.UtcNow;
        var router = new RelayRouter(new RelayOptions(), now);
        var outb = new List<OutboundDatagram>();
        var roomId = new RoomId(0xDEAD, 0xBEEF);

        byte[] keepAlive = RelayEnvelope.Encode(
            new RelayHeader(RelayPacketType.KeepAlive, 0, roomId, RelayEnvelope.HostPeerId, 0),
            new byte[8]);
        router.HandleDatagram(HostEp, keepAlive, now, outb);

        Assert.Single(outb);
        Assert.True(outb[0].Data.Length <= keepAlive.Length);
        Assert.True(RelayEnvelope.TryDecode(outb[0].Data, out RelayHeader hdr, out ReadOnlySpan<byte> payload));
        Assert.Equal(RelayPacketType.PeerDisconnected, hdr.Type);
        Assert.Equal(roomId, hdr.RoomId);
        Assert.Equal(RelayEnvelope.HostPeerId, BinaryPrimitives.ReadUInt16BigEndian(payload[..2]));
        Assert.Equal((byte)DisconnectReason.HostClosed, payload[2]);
    }
}
