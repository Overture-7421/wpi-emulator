using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Text.Json;
using WpiEmu.Relay.Core;
using WpiEmu.Relay.Protocol;

namespace WpiEmu.Relay.Net;

public sealed class RelayServer : IAsyncDisposable
{
    private readonly RelayOptions _options;
    private readonly RelayRouter _router;
    private readonly Socket _udp;
    private readonly TcpListener? _healthListener;
    private readonly IPAddress _bindAddress;
    private readonly Lock _routerLock = new();

    public RelayServer(RelayOptions options, IPAddress? bindAddress = null, bool enableHealthServer = true)
    {
        _options = options;
        _bindAddress = bindAddress ?? IPAddress.Any;
        _router = new RelayRouter(options);

        _udp = new Socket(_bindAddress.AddressFamily, SocketType.Dgram, ProtocolType.Udp);
        if (OperatingSystem.IsWindows())
        {
            // Ignore ICMP Port Unreachable errors on Windows UDP sockets (SIO_UDP_CONNRESET).
            const int SioUdpConnReset = -1744830452;
            _udp.IOControl((IOControlCode)SioUdpConnReset, new byte[] { 0 }, null);
        }
        _udp.Bind(new IPEndPoint(_bindAddress, options.UdpPort));

        if (enableHealthServer && options.HealthPort >= 0)
        {
            _healthListener = new TcpListener(_bindAddress, options.HealthPort);
            _healthListener.Start();
        }
    }

    public IPEndPoint LocalUdpEndPoint => (IPEndPoint)_udp.LocalEndPoint!;
    public IPEndPoint? LocalHealthEndPoint => _healthListener?.LocalEndpoint as IPEndPoint;
    public int ActiveRoomCount { get { lock (_routerLock) return _router.ActiveRoomCount; } }
    public int ActivePeerCount { get { lock (_routerLock) return _router.ActivePeerCount; } }

    public async Task RunAsync(CancellationToken ct)
    {
        LogJson("relay_started", new
        {
            udpPort = LocalUdpEndPoint.Port,
            healthPort = LocalHealthEndPoint?.Port ?? -1,
            maxRooms = _options.MaxRooms,
            maxPeersPerRoom = _options.MaxPeersPerRoom,
        });

        using var linked = CancellationTokenSource.CreateLinkedTokenSource(ct);
        var tasks = new List<Task>
        {
            PumpUdpAsync(linked.Token),
            SweepLoopAsync(linked.Token),
        };
        if (_healthListener is not null)
        {
            tasks.Add(PumpHealthAsync(linked.Token));
        }

        try
        {
            await Task.WhenAll(tasks);
        }
        catch (OperationCanceledException)
        {
            // Normal graceful shutdown
        }
        finally
        {
            LogJson("relay_stopped", new { rooms = ActiveRoomCount, peers = ActivePeerCount });
        }
    }

    private async Task PumpUdpAsync(CancellationToken ct)
    {
        byte[] rxBuf = new byte[RelayEnvelope.MaxDatagramBytes + 64];
        EndPoint anyRemote = new IPEndPoint(
            _bindAddress.AddressFamily == AddressFamily.InterNetworkV6 ? IPAddress.IPv6Any : IPAddress.Any, 0);
        var outbound = new List<OutboundDatagram>(16);

        while (!ct.IsCancellationRequested)
        {
            SocketReceiveFromResult result;
            try
            {
                result = await _udp.ReceiveFromAsync(rxBuf, SocketFlags.None, anyRemote, ct);
            }
            catch (OperationCanceledException)
            {
                break;
            }
            catch (SocketException)
            {
                continue;
            }

            if (result.RemoteEndPoint is not IPEndPoint remote) continue;
            if (result.ReceivedBytes <= 0 || result.ReceivedBytes > RelayEnvelope.MaxDatagramBytes) continue;

            outbound.Clear();
            lock (_routerLock)
            {
                _router.HandleDatagram(remote, rxBuf.AsSpan(0, result.ReceivedBytes), DateTimeOffset.UtcNow, outbound);
            }

            foreach (OutboundDatagram d in outbound)
            {
                try
                {
                    await _udp.SendToAsync(d.Data, SocketFlags.None, d.Destination, ct);
                }
                catch (SocketException)
                {
                    // Drop individual unreachable peer packets cleanly
                }
            }
        }
    }

    private async Task SweepLoopAsync(CancellationToken ct)
    {
        var outbound = new List<OutboundDatagram>(16);
        using var timer = new PeriodicTimer(TimeSpan.FromSeconds(2));
        while (await timer.WaitForNextTickAsync(ct))
        {
            outbound.Clear();
            lock (_routerLock)
            {
                _router.SweepExpired(DateTimeOffset.UtcNow, outbound);
            }
            foreach (OutboundDatagram d in outbound)
            {
                try
                {
                    await _udp.SendToAsync(d.Data, SocketFlags.None, d.Destination, ct);
                }
                catch (SocketException) { }
            }
        }
    }

    private async Task PumpHealthAsync(CancellationToken ct)
    {
        while (!ct.IsCancellationRequested && _healthListener is not null)
        {
            TcpClient client;
            try
            {
                client = await _healthListener.AcceptTcpClientAsync(ct);
            }
            catch (OperationCanceledException)
            {
                break;
            }
            catch (SocketException)
            {
                continue;
            }

            _ = Task.Run(async () =>
            {
                using (client)
                {
                    try
                    {
                        client.ReceiveTimeout = 2000;
                        client.SendTimeout = 2000;
                        await using NetworkStream stream = client.GetStream();
                        byte[] reqBuf = new byte[512];
                        using var readCts = CancellationTokenSource.CreateLinkedTokenSource(ct);
                        readCts.CancelAfter(TimeSpan.FromSeconds(2));
                        _ = await stream.ReadAsync(reqBuf, readCts.Token);

                        int rooms, peers;
                        long forwarded, dropped;
                        lock (_routerLock)
                        {
                            rooms = _router.ActiveRoomCount;
                            peers = _router.ActivePeerCount;
                            forwarded = _router.ForwardedPackets;
                            dropped = _router.DroppedInvalid + _router.DroppedRateLimited;
                        }
                        string body = JsonSerializer.Serialize(new
                        {
                            status = "ok",
                            protocolVersion = RelayEnvelope.ProtocolVersion,
                            rooms,
                            peers,
                            forwarded,
                            dropped,
                        });
                        string resp =
                            $"HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {Encoding.UTF8.GetByteCount(body)}\r\nConnection: close\r\n\r\n{body}";
                        await stream.WriteAsync(Encoding.UTF8.GetBytes(resp), readCts.Token);
                    }
                    catch
                    {
                        // Ignore malformed health probes
                    }
                }
            }, ct);
        }
    }

    private static void LogJson(string evt, object fields)
    {
        Console.WriteLine(JsonSerializer.Serialize(new
        {
            ts = DateTimeOffset.UtcNow.ToString("O"),
            evt,
            fields,
        }));
    }

    public ValueTask DisposeAsync()
    {
        try { _healthListener?.Stop(); } catch { }
        try { _udp.Close(); } catch { }
        _udp.Dispose();
        return ValueTask.CompletedTask;
    }
}
