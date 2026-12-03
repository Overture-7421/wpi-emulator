using WpiEmu.Relay.Core;
using WpiEmu.Relay.Net;

using var cts = new CancellationTokenSource();
Console.CancelKeyPress += (_, e) =>
{
    e.Cancel = true;
    cts.Cancel();
};
AppDomain.CurrentDomain.ProcessExit += (_, _) => cts.Cancel();

var options = RelayOptions.FromEnvironment();
await using var server = new RelayServer(options);
await server.RunAsync(cts.Token);
