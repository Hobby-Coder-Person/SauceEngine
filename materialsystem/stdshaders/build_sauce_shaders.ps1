# Builds the stdshader_dx9 .vcs files that match this engine's shader headers.
#
# Retail HL2 / SDK 2013 shader files are built from a newer shader tree than
# this engine (e.g. lightmappedgeneric_ps20b has 288 dynamic combos there,
# 96 here), so with them every brush surface draws flat white or black.
# This script compiles the engine's own shaders with SCell555's standalone
# ShaderCompile (https://github.com/SCell555/ShaderCompile, release build 235).
#
# Usage:
#   .\build_sauce_shaders.ps1 -ShaderCompile C:\tools\ShaderCompile.exe -Out E:\game\hl2\custom\sauce_shaders
#
# Takes about 20 min (2.0b) + a few min (3.0) on 12 cores. Output goes to
# <Out>\shaders\fxc; drop that folder into <game>\custom\ (any name).
# aftershock/core/portal_refract ps20b are too complex for ps_2_b and fail;
# they are TF2/Portal only.
param(
    [Parameter(Mandatory = $true)][string]$ShaderCompile,
    [Parameter(Mandatory = $true)][string]$Out,
    [string]$Work = (Join-Path $env:TEMP 'sauce_shaderbuild'),
    [int]$Threads = 0
)
$ErrorActionPreference = 'Stop'
$src = $PSScriptRoot

# ShaderCompile writes next to the sources, so build in a scratch copy.
if (Test-Path $Work) { Remove-Item $Work -Recurse -Force }
Copy-Item $src $Work -Recurse

foreach ($job in @(@{ Ver = '20b'; List = 'stdshader_dx9_20b.txt' }, @{ Ver = '30'; List = 'stdshader_dx9_30.txt' })) {
    Get-Content (Join-Path $Work $job.List) | ForEach-Object {
        $line = $_.Trim()
        if ($line -eq '' -or $line.StartsWith('//')) { return }
        # Only HLSL sources for SM2/3. The lists also name DX8 .psh/.vsh and
        # *_ps11/_vs11/_ps14 .fxc files; ShaderCompile names their output after
        # -ver too (spritecard_ps11.fxc -> spritecard_ps20b.vcs), so building
        # them overwrites the real shader with a DX8 one.
        if ($line -notmatch '\.fxc$' -or $line -match '_(ps|vs)1\d\.fxc$') { return }
        $scArgs = @('-ver', $job.Ver, '-shaderpath', $Work, $line)
        if ($Threads -gt 0) { $scArgs = @('-threads', $Threads) + $scArgs }
        & $ShaderCompile @scArgs | Out-Null
        if ($LASTEXITCODE -ne 0) { Write-Host "skipped $line ($($job.Ver))" }
    }
}

$dest = Join-Path $Out 'shaders\fxc'
New-Item -ItemType Directory -Force $dest | Out-Null
Copy-Item (Join-Path $Work 'shaders\fxc\*.vcs') $dest -Force
Write-Host "$((Get-ChildItem $dest -Filter *.vcs).Count) shaders in $dest"
