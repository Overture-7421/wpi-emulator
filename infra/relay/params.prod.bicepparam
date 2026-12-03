using './main.bicep'

param environmentName = 'prod'
param dnsLabelSuffix = '47c926'
param containerImage = 'ghcr.io/overture-7421/wpiemu-relay:prod'
param udpPort = 7777
param healthPort = 8080
param cpuCores = '1'
param memoryInGb = '1.5'
param maxRooms = 256
param maxPeersPerRoom = 12
