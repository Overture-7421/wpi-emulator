# 0021: UDP relay, end-to-end encryption, and Azure ACI hosting

Read this when changing multiplayer networking, encryption, or relay infrastructure.
Prerequisite: [Architecture](../ARCHITECTURE.md) and [0020](0020-multiplayer-match-architecture.md).

## Status
Accepted.

## Rationale
Real-time 50 Hz match snapshots and actuator streams suffer head-of-line blocking over TCP/WebSocket, while players behind NAT need an internet relay without exposing match traffic or requiring cloud physics compute.

## Decision
Add a Qt-free `net` module in C++20 owning Winsock2/POSIX UDP sockets, a bounded reliable-ordered control channel (with fragmentation) plus unreliable-sequenced state/input channels, and all cryptography via Monocypher (CC0/BSD-2). Direct host-IP and relayed connections share one link abstraction over the same packet layer.

An invite secret derives a relay-visible room ID and join tokens separately from the end-to-end pre-shared key. Unicast host–client links use ephemeral X25519 + PSK to key directional XChaCha20-Poly1305 channels with replay windows. Host-to-room broadcasts use a room XChaCha20-Poly1305 key (for O(1) host upload through relay fanout) paired with a per-room Ed25519 host signature so room members cannot impersonate the host.

Host the opaque UDP forwarder as a zero-dependency C#/.NET container in `relay/` deployed to Azure Container Instances (`southcentralus`) via Bicep in `infra/relay/` and GitHub Actions OIDC. Use ACI's `Unsecure` DNS label scope so predictable `<label>.southcentralus.azurecontainer.io` presets work across Dev and Prod; deleting a relay retires its label.

## Trade-offs
Networks that block UDP cannot connect (diagnostic provided; WebSocket fallback is out of scope), and ACI runs a single non-autoscaling container whose restart drops rooms (clients rejoin). In return, latency stays low, the relay never sees plaintext, and relay/infra pipelines remain independent of app CI and releases.
