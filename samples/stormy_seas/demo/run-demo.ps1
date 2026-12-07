param(
    [string]$AppExe = "",
    [int]$Port = 7788,
    [switch]$SkipBuild
)

$ErrorActionPreference = "Stop"
$RepoRoot = Resolve-Path (Join-Path $PSScriptRoot "..\..\..")
$Cannoneer = Join-Path $RepoRoot "samples\stormy_seas\cannoneer"
$Raider = Join-Path $RepoRoot "samples\stormy_seas\raider"

if ([string]::IsNullOrWhiteSpace($AppExe)) {
    $candidates = @(
        (Join-Path $RepoRoot "build\windows-ninja\bin\Release\wpiemu_app.exe"),
        (Join-Path $RepoRoot "build\windows-vs2022\bin\Release\wpiemu_app.exe"),
        "C:\Program Files\WPI Emulator\bin\wpiemu_app.exe"
    )
    foreach ($c in $candidates) {
        if (Test-Path $c) { $AppExe = $c; break }
    }
}
if (-not (Test-Path $AppExe)) {
    throw "wpiemu_app.exe not found. Pass -AppExe <path> or build the emulator first."
}

if ([string]::IsNullOrWhiteSpace($env:WPIEMU_EXTENSION)) {
    $extCandidates = @(
        (Join-Path $RepoRoot "build\season-2027-alpha8\bin\Release\halsim_wpiemu.dll"),
        (Join-Path (Split-Path $AppExe -Parent) "extensions\2027\halsim_wpiemu.dll"),
        (Join-Path (Split-Path (Split-Path $AppExe -Parent) -Parent) "extensions\2027\halsim_wpiemu.dll")
    )
    foreach ($ec in $extCandidates) {
        if (Test-Path $ec) { $env:WPIEMU_EXTENSION = $ec; break }
    }
}

$m2Jar = Join-Path $env:USERPROFILE ".m2\repository\com\overture\lib\OvertureLib-java\2027.0.0-v5\OvertureLib-java-2027.0.0-v5.jar"
if (-not (Test-Path $m2Jar)) {
    Write-Warning "OvertureLib 2027.0.0-v5 not found in mavenLocal ($m2Jar). Publish it first from overturelib (2027-Migration)."
}

if (-not $SkipBuild) {
    Write-Host "Building Cannoneer (Java 25 / WPILib 2027.0.0-alpha-8)..."
    Push-Location $Cannoneer
    try { .\gradlew.bat classes --no-daemon } finally { Pop-Location }

    Write-Host "Building Raider (Java 25 / WPILib 2027.0.0-alpha-8)..."
    Push-Location $Raider
    try { .\gradlew.bat classes --no-daemon } finally { Pop-Location }
}

$inviteFile = Join-Path $env:TEMP "wpiemu_stormy_seas_invite.txt"
if (Test-Path $inviteFile) { Remove-Item $inviteFile -Force }

Write-Host "Launching Host (Cannoneer - Red 1) on Direct IP 127.0.0.1:$Port ..."
Start-Process -FilePath $AppExe -ArgumentList @(
    "--project", $Cannoneer,
    "--auto-host", "$Port",
    "--invite-file", $inviteFile,
    "--alliance", "red",
    "--name", "Cannoneer",
    "--auto-start",
    "--expect-players", "2"
)

Write-Host "Launching Client (Raider - Blue 1) ..."
Start-Process -FilePath $AppExe -ArgumentList @(
    "--project", $Raider,
    "--auto-join", $inviteFile,
    "--alliance", "blue",
    "--name", "Raider",
    "--auto-ready"
)

Write-Host "Demo match launched! Watch the Host window for the full 180 s match (20 s AUTO, 3 s gap, 100 s TELEOP, 60 s ENDGAME)."
