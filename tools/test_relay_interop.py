#!/usr/bin/env python3
"""Cross-language live UDP interop test: launches the real .NET WpiEmu.Relay on an ephemeral port,
runs the C# probe CLI AND the C++ wpiemu_net_tests interop suite against it, then shuts it down cleanly."""
from __future__ import annotations

import argparse
import os
import socket
import subprocess
import sys
import time
from pathlib import Path


def pick_free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def pick_free_tcp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--net-tests", required=True, help="Path to wpiemu_net_tests binary")
    ap.add_argument("--config", default="Release", help=".NET build configuration")
    args = ap.parse_args()

    repo = Path(__file__).resolve().parent.parent
    relay_proj = repo / "relay" / "src" / "WpiEmu.Relay" / "WpiEmu.Relay.csproj"
    probe_proj = repo / "relay" / "src" / "WpiEmu.Relay.Probe" / "WpiEmu.Relay.Probe.csproj"
    relay_dll = repo / "relay" / "src" / "WpiEmu.Relay" / "bin" / args.config / "net9.0" / "WpiEmu.Relay.dll"
    probe_dll = repo / "relay" / "src" / "WpiEmu.Relay.Probe" / "bin" / args.config / "net9.0" / "WpiEmu.Relay.Probe.dll"
    for proj, dll in ((relay_proj, relay_dll), (probe_proj, probe_dll)):
        if not dll.exists():
            b = subprocess.run(["dotnet", "build", str(proj), "-c", args.config, "--nologo"])
            if b.returncode != 0 or not dll.exists():
                print(f"Failed to build {proj}", file=sys.stderr)
                return 2

    udp_port = pick_free_udp_port()
    health_port = pick_free_tcp_port()
    env = os.environ.copy()
    env["RELAY_UDP_PORT"] = str(udp_port)
    env["RELAY_HEALTH_PORT"] = str(health_port)

    proc = subprocess.Popen(
        ["dotnet", str(relay_dll)],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    try:
        # Wait for relay readiness using the C# probe CLI
        ready = False
        for _ in range(20):
            if proc.poll() is not None:
                break
            r = subprocess.run(
                ["dotnet", str(probe_dll), "127.0.0.1", str(udp_port), "1000"],
                capture_output=True,
                text=True,
            )
            if r.returncode == 0:
                print(f"Probe CLI: {r.stdout.strip()}")
                ready = True
                break
            time.sleep(0.15)
        if not ready:
            print("Relay did not become ready in time", file=sys.stderr)
            return 1

        test_env = os.environ.copy()
        test_env["WPIEMU_TEST_RELAY_PORT"] = str(udp_port)
        r = subprocess.run(
            [args.net_tests, "--test-case=*Cross-language interop*"],
            env=test_env,
        )
        return r.returncode
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()


if __name__ == "__main__":
    sys.exit(main())
