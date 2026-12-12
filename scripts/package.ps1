#Requires -Version 5.1
<#
.SYNOPSIS
Build the release binaries and stage them into dist/ as zip or tar.gz.

.PARAMETER Label
Platform label used in the archive name, for example windows-x86_64.

.PARAMETER Target
Rust target triple to build. Empty (default) means the host default target.

.PARAMETER BinDir
Directory holding already built binaries. When set, no cargo build is run.

.PARAMETER CliOnly
Ship only the dmx command line tool, leaving out dmx-gui.

.PARAMETER Format
Archive format: zip (default) for Windows builds, targz for cross built
Linux or macOS binaries.
#>
[CmdletBinding()]
param(
    [string]$Label = 'windows-x86_64',
    [string]$Target = '',
    [string]$BinDir = '',
    [switch]$CliOnly,
    [ValidateSet('zip', 'targz')]
    [string]$Format = 'zip'
)

$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot
Push-Location $root
try {
    $toml = Get-Content 'crates/dmx-cli/Cargo.toml' -Raw
    if ($toml -notmatch '(?m)^version\s*=\s*"([^"]+)"') {
        throw 'cannot read version from crates/dmx-cli/Cargo.toml'
    }
    $version = $Matches[1]
    $name = "dmx-$version-$Label"

    $bins = @('dmx')
    if (-not $CliOnly) { $bins += 'dmx-gui' }

    if (-not $BinDir) {
        $buildArgs = @('build', '--release', '-p', 'dmx-cli')
        if (-not $CliOnly) { $buildArgs += @('-p', 'dmx-gui') }
        if ($Target) { $buildArgs += @('--target', $Target) }
        Write-Host ('cargo ' + ($buildArgs -join ' '))
        & cargo @buildArgs
        if ($LASTEXITCODE -ne 0) { throw "cargo build failed ($LASTEXITCODE)" }
        $BinDir = if ($Target) { Join-Path 'target' "$Target/release" } else { 'target/release' }
    }

    $dist = Join-Path $root 'dist'
    $stage = Join-Path $dist $name
    if (Test-Path $stage) { [IO.Directory]::Delete($stage, $true) }
    [void](New-Item -ItemType Directory -Force -Path $stage)

    foreach ($b in $bins) {
        # Cross built Linux and macOS binaries carry no .exe suffix.
        $src = Join-Path $BinDir "$b.exe"
        if (-not (Test-Path $src)) {
            $src = Join-Path $BinDir $b
        }
        if (-not (Test-Path $src)) { throw "missing binary $BinDir/$b" }
        Copy-Item $src (Join-Path $stage (Split-Path -Leaf $src)) -Force
    }

    Copy-Item 'README.md' (Join-Path $stage 'README.md') -Force
    if (Test-Path 'docs/VALIDATION.md') {
        Copy-Item 'docs/VALIDATION.md' (Join-Path $stage 'VALIDATION.md') -Force
    }

    $archive = Join-Path $dist ("$name." + $(if ($Format -eq 'targz') { 'tar.gz' } else { 'zip' }))
    if (Test-Path $archive) { [IO.File]::Delete($archive) }

    if ($Format -eq 'targz') {
        Push-Location $dist
        try {
            & tar -czf $archive $name
            if ($LASTEXITCODE -ne 0) { throw "tar failed ($LASTEXITCODE)" }
        }
        finally {
            Pop-Location
        }
    }
    else {
        Compress-Archive -Path (Join-Path $stage '*') -DestinationPath $archive -CompressionLevel Optimal
    }

    $size = [math]::Round((Get-Item $archive).Length / 1MB, 2)
    Write-Host "wrote $archive ($size MB)"
}
finally {
    Pop-Location
}
