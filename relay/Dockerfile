# Multi-stage minimal non-root container for the WPI Emulator UDP relay (Azure Container Instances).
FROM mcr.microsoft.com/dotnet/sdk:9.0 AS build
WORKDIR /src

COPY relay/src/WpiEmu.Relay/WpiEmu.Relay.csproj relay/src/WpiEmu.Relay/
RUN dotnet restore relay/src/WpiEmu.Relay/WpiEmu.Relay.csproj

COPY relay/src/WpiEmu.Relay/ relay/src/WpiEmu.Relay/
RUN dotnet publish relay/src/WpiEmu.Relay/WpiEmu.Relay.csproj \
    -c Release \
    -o /app/publish \
    --no-restore \
    /p:DebugType=none \
    /p:DebugSymbols=false

# Distroless chiseled runtime runs as non-root UID 1654 (`app`) with minimal attack surface.
FROM mcr.microsoft.com/dotnet/runtime:9.0-noble-chiseled AS runtime
WORKDIR /app
COPY --from=build /app/publish ./

ENV RELAY_UDP_PORT=7777 \
    RELAY_HEALTH_PORT=8080 \
    RELAY_MAX_ROOMS=256 \
    RELAY_MAX_PEERS_PER_ROOM=12

EXPOSE 7777/udp
EXPOSE 8080/tcp

ENTRYPOINT ["dotnet", "/app/WpiEmu.Relay.dll"]
