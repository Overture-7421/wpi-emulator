using './main.bicep'

param environmentName = 'dev'
param dnsLabelSuffix = '47c926'
param containerImage = 'ghcr.io/overture-7421/wpiemu-relay:dev'
param udpPort = 7777
param healthPort = 8080
param cpuCores = '0.5'
param memoryInGb = '1'
param maxRooms = 64
param maxPeersPerRoom = 12
