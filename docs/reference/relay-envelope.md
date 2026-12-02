# Relay Datagram Envelope Specification

Read this when modifying the UDP relay protocol in either C++ (`net/`) or C# (`relay/`).

All fields are big-endian (network byte order). Maximum UDP datagram size is **1200 bytes**
(MTU-safe without IP fragmentation). Every datagram starts with a fixed **28-byte header**:

| Offset | Size | Field | Description |
|---|---|---|---|
| 0 | 4 | `magic` | ASCII `'W','P','R','1'` (`0x57 0x50 0x52 0x31`) |
| 4 | 1 | `version` | Protocol version (`1`) |
| 5 | 1 | `type` | Packet type (`1..13`, see table below) |
| 6 | 1 | `flags` | Reserved bitflags (`0`) |
| 7 | 1 | `reserved` | Reserved byte (`0`) |
| 8 | 16 | `roomId` | Room identifier derived from invite secret (`0` for `ChallengeRequest`/`ProbePing`) |
| 24 | 2 | `senderPeerId` | `uint16` sender ID (`0` unassigned, `1` host, `2..65534` clients/spectators) |
| 26 | 2 | `destPeerId` | `uint16` destination ID (`0` relay, `1` host, `2..65534` peer, `0xFFFF` broadcast) |
| 28 | `N` | `payload` | Type-specific payload (`0..1172` bytes) |

## Packet types

| Type | Name | Direction | Payload layout |
|---|---|---|---|
| `1` | `ChallengeRequest` | Peer -> Relay | `clientNonce[8]` + zero padding so total datagram is `>= 64` bytes (anti-amplification) |
| `2` | `ChallengeResponse` | Relay -> Peer | `clientNonce[8]` + `cookie[32]` (total 68 bytes; strictly bounded) |
| `3` | `CreateRoom` | Host -> Relay | `cookie[32]` + `hostJoinToken[32]` + `clientJoinToken[32]` + `maxPeers[1]` (1..12) |
| `4` | `CreateRoomAck` | Relay -> Host | `status[1]` (`0=Ok`, `1=BadCookie`, `2=RoomExists`, `3=ServerFull`, `4=Invalid`) + `assignedPeerId[2]` |
| `5` | `JoinRoom` | Client -> Relay | `cookie[32]` + `clientJoinToken[32]` |
| `6` | `JoinRoomAck` | Relay -> Client | `status[1]` (`0=Ok`, `1=BadCookie`, `2=RoomNotFound`, `3=BadToken`, `4=RoomFull`) + `assignedPeerId[2]` + `hostPeerId[2]` |
| `7` | `ForwardUnicast` | Registered peer <-> Peer | Opaque end-to-end encrypted bytes (1..1172 bytes) |
| `8` | `ForwardBroadcast` | **Host only** -> All room peers | Opaque end-to-end encrypted + host-signed bytes (1..1172 bytes) |
| `9` | `KeepAlive` | Peer <-> Relay | `timestampMs[8]` echoed back by relay |
| `10` | `LeaveRoom` | Peer -> Relay | Empty (host leaving closes the room) |
| `11` | `PeerDisconnected` | Relay -> Peers | `peerId[2]` + `reason[1]` (`0=Left`, `1=Timeout`, `2=HostClosed`) |
| `12` | `ProbePing` | Probe CLI -> Relay | `nonce[8]` + zero padding so total datagram is `>= 64` bytes |
| `13` | `ProbePong` | Relay -> Probe CLI | `nonce[8]` + `activeRooms[2]` + `activePeers[2]` + `protocolVersion[1]` (total 41 bytes) |

## Security and abuse guarantees

- **Zero amplification:** unauthenticated responses (`ChallengeResponse` = 68 B, `ProbePong` = 41 B) are only sent in reply to requests padded to at least 68 bytes (`ChallengeRequest`) or 64 bytes (`ProbePing`).
- **Opaque forwarding:** the relay never inspects or decrypts `ForwardUnicast` or `ForwardBroadcast` payloads and never receives the invite secret or room PSK.
- **Host broadcast enforcement:** the relay rejects `ForwardBroadcast` from any peer other than the room's registered host (`senderPeerId == 1` matching the host's UDP source endpoint).
- **Constant-time token comparison:** `hostJoinToken` and `clientJoinToken` are compared in constant time.
- **Cross-language conformance:** golden wire vectors live in `relay/vectors/relay_vectors.json` and are verified by both C++ (`wpiemu_net_tests`) and C# (`WpiEmu.Relay.Tests`).
