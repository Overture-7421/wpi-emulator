using System.Buffers.Binary;
using System.Diagnostics;
using System.Net;
using System.Net.Sockets;
using System.Security.Cryptography;
using WpiEmu.Relay.Protocol;

if (args.Length < 2)
{
    Console.Error.WriteLine("Usage: WpiEmu.Relay.Probe <host> <port> [timeoutMs]");
    return 2;
}

string host = args[0];
if (!int.TryParse(args[1], out int port) || port <= 0 || port > 65535)
{
    Console.Error.WriteLine($"Invalid port: {args[1]}");
    return 2;
}
int timeoutMs = args.Length >= 3 && int.TryParse(args[2], out int t) && t > 0 ? t : 5000;

IPAddress[] addresses = await Dns.GetHostAddressesAsync(host);
IPAddress targetIp = addresses.FirstOrDefault(a => a.AddressFamily == AddressFamily.InterNetwork)
    ?? addresses.FirstOrDefault()
    ?? throw new InvalidOperationException($"Could not resolve {host}");
var remote = new IPEndPoint(targetIp, port);

byte[] nonce = RandomNumberGenerator.GetBytes(8);
byte[] payload = new byte[RelayEnvelope.MinProbePingBytes - RelayEnvelope.HeaderBytes];
nonce.CopyTo(payload, 0);
byte[] wire = RelayEnvelope.Encode(new RelayHeader(RelayPacketType.ProbePing, 0, RoomId.Zero, 0, 0), payload);

using var udp = new UdpClient(targetIp.AddressFamily);
var sw = Stopwatch.StartNew();
using var cts = new CancellationTokenSource(timeoutMs);

try
{
    for (int attempt = 0; attempt < 10 && !cts.IsCancellationRequested; attempt++)
    {
        await udp.SendAsync(wire, remote, cts.Token);
        using var attemptCts = CancellationTokenSource.CreateLinkedTokenSource(cts.Token);
        attemptCts.CancelAfter(400);
        try
        {
            UdpReceiveResult rx = await udp.ReceiveAsync(attemptCts.Token);
            if (RelayEnvelope.TryDecode(rx.Buffer, out RelayHeader hdr, out ReadOnlySpan<byte> rxPayload) &&
                hdr.Type == RelayPacketType.ProbePong &&
                rxPayload.Length >= 13 &&
                rxPayload[..8].SequenceEqual(nonce))
            {
                ushort rooms = BinaryPrimitives.ReadUInt16BigEndian(rxPayload[8..10]);
                ushort peers = BinaryPrimitives.ReadUInt16BigEndian(rxPayload[10..12]);
                byte proto = rxPayload[12];
                Console.WriteLine(
                    $"OK host={host} ip={targetIp} port={port} rttMs={sw.Elapsed.TotalMilliseconds:F1} rooms={rooms} peers={peers} proto={proto}");
                return 0;
            }
        }
        catch (OperationCanceledException) when (!cts.IsCancellationRequested)
        {
            // Retry next ping within overall timeout
        }
    }
}
catch (OperationCanceledException)
{
}

Console.Error.WriteLine($"FAIL host={host} port={port} timed out after {timeoutMs} ms");
return 1;
