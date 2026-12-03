namespace WpiEmu.Relay.Core;

public sealed class RelayOptions
{
    public int UdpPort { get; init; } = 7777;
    public int HealthPort { get; init; } = 8080;
    public int MaxRooms { get; init; } = 256;
    public int MaxPeersPerRoom { get; init; } = 12;
    public TimeSpan IdleTimeout { get; init; } = TimeSpan.FromSeconds(30);
    public TimeSpan CookieBucket { get; init; } = TimeSpan.FromSeconds(15);
    public double MaxPacketsPerSecondPerIp { get; init; } = 1200.0;
    public double MaxPacketsPerSecondPerPeer { get; init; } = 500.0;
    public double MaxPacketsPerSecondGlobal { get; init; } = 50_000.0;

    public static RelayOptions FromEnvironment()
    {
        static int EnvInt(string name, int fallback) =>
            int.TryParse(Environment.GetEnvironmentVariable(name), out int v) && v > 0 ? v : fallback;

        return new RelayOptions
        {
            UdpPort = EnvInt("RELAY_UDP_PORT", 7777),
            HealthPort = EnvInt("RELAY_HEALTH_PORT", 8080),
            MaxRooms = EnvInt("RELAY_MAX_ROOMS", 256),
            MaxPeersPerRoom = Math.Clamp(EnvInt("RELAY_MAX_PEERS_PER_ROOM", 12), 2, 32),
            IdleTimeout = TimeSpan.FromSeconds(EnvInt("RELAY_IDLE_TIMEOUT_SECONDS", 30)),
        };
    }
}
