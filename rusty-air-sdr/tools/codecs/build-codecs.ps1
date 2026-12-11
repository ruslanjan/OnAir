# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

# Voice codec build helper of the RustyAirSDR Rust port, for Windows (PowerShell).
# It builds the speech codec plug-ins (rusty-air-sdr-codec-<id>.dll) on your computer from the pinned source of mbelib-neo.
# The plug-ins are the same files as the C++ OnAir uses. They are not part of the repository and must not be committed.
#
# Interactive:      powershell -ExecutionPolicy Bypass -File rusty-air-sdr\tools\codecs\build-codecs.ps1
# Not interactive:  powershell -ExecutionPolicy Bypass -File rusty-air-sdr\tools\codecs\build-codecs.ps1 -Ids all -Yes -Out C:\path\codecs\windows
#
#   -Ids   "all" or a list in one string: "tetra ambe2 ambe imbe ysf"
#   -Yes   you have read the notice below and you accept it (no question is asked)
#   -Out   the folder for the DLL files (default: %LOCALAPPDATA%\RustyAirSDR\codecs, the first folder that RustyAirSDR searches)
#   -Src   an mbelib-neo source folder or .tar.gz that you already have (nothing is downloaded then)
#
# Prerequisite: MSYS2 (https://www.msys2.org) with gcc, cmake and ninja or make. This script installs nothing.
# The wrapper source is tools\codec-builder\rusty_air_sdr_codec_wrapper.c of the RustyAirSDR repository (it holds no codec).
# See rusty-air-sdr\docs\CODECS.md.

param(
    [string]$Ids = '',
    [switch]$Yes,
    [string]$Out = '',
    [string]$Src = ''
)

$ErrorActionPreference = 'Stop'

$RepoUrl = 'https://github.com/arancormonk/mbelib-neo'
# Pinned upstream commit (mbelib-neo 2.6.2, GPL-2.0-or-later), the same as tools\codec-builder. No other commit is built.
$PinCommit = 'a3c7bbdae9eb21cbfab57006c1a5daca7bdcba7f'
$AllIds = @('tetra', 'ambe2', 'ambe', 'imbe', 'ysf')

$Here = Split-Path -Parent $MyInvocation.MyCommand.Path
$RepoRoot = Split-Path -Parent (Split-Path -Parent (Split-Path -Parent $Here))
$Wrapper = Join-Path $RepoRoot 'tools\codec-builder\rusty_air_sdr_codec_wrapper.c'
if ($Out -eq '') { $Out = Join-Path $env:LOCALAPPDATA 'RustyAirSDR\codecs' }

function Stop-Here($msg) {
    Write-Host "ERROR: $msg" -ForegroundColor Red
    exit 1
}

function Run-Checked($exe, $argList, $what) {
    & $exe @argList
    if ($LASTEXITCODE -ne 0) { Stop-Here "$what failed" }
}

Write-Host 'RustyAirSDR voice codec build helper (Rust port)'
Write-Host '=========================================='
Write-Host ''
Write-Host 'Plug-ins you can build:'
Write-Host '  tetra  TETRA voice (unencrypted calls only)'
Write-Host '  ambe2  AMBE+2 for DMR, NXDN, dPMR, P25 phase 2'
Write-Host '  ambe   AMBE for D-STAR'
Write-Host '  imbe   IMBE for P25 phase 1'
Write-Host '  ysf    Yaesu System Fusion (only the 7-byte V/D mode 2 frames)'
Write-Host ''
if ($Ids -eq '') { $Ids = Read-Host 'Which ones? Type ids separated by spaces, or "all"' }
if ($Ids.Trim() -eq 'all') { $Ids = $AllIds -join ' ' }
$list = @($Ids -split '[\s,]+' | Where-Object { $_ -ne '' })
foreach ($id in $list) {
    if ($AllIds -notcontains $id) { Stop-Here "unknown plug-in id: $id" }
}
if ($list.Count -eq 0) { Stop-Here 'nothing chosen' }

Write-Host ''
Write-Host 'IMPORTANT, please read.'
Write-Host ' - These speech codecs (TETRA ACELP, IMBE, AMBE, AMBE+2) may be covered by patents in some countries.'
Write-Host ' - Building and using them is your own choice and your own responsibility. Check the rules where you live,'
Write-Host '   including the rules on listening to radio traffic. RustyAirSDR never decodes encrypted calls.'
Write-Host ' - RustyAirSDR does not include, download or link these codecs, and the RustyAirSDR project hosts no codec files.'
if ($Src -eq '') {
    Write-Host ' - If you continue, THIS script (on your computer, at your request) downloads the source of mbelib-neo from'
    Write-Host "   $RepoUrl"
    Write-Host "   at commit $PinCommit. That source is GPL-2.0-or-later: you get it from its authors under their licence."
} else {
    Write-Host " - If you continue, THIS script uses the mbelib-neo source that you gave: $Src"
    Write-Host '   The mbelib-neo build can download one small library (PFFFT) when the source does not include it.'
}
Write-Host ' - It then compiles the source on your computer and copies the plug-in files into:'
Write-Host "   $Out"
Write-Host ' - Do not commit the plug-in files to a repository.'
Write-Host (' - Chosen plug-ins: ' + ($list -join ' '))
Write-Host ''
if ($Yes) {
    Write-Host '(-Yes given: notice accepted)'
} else {
    $answer = Read-Host 'Type yes to continue (anything else stops here, nothing is downloaded)'
    if ($answer -ne 'yes') {
        Write-Host 'Stopped. Nothing was downloaded.'
        exit 0
    }
}

# Tools: look in PATH, then in the usual MSYS2 folders (the installer's folder and the scoop folder).
$roots = @('C:\msys64', (Join-Path $env:USERPROFILE 'scoop\apps\msys2\current'))
foreach ($r in $roots) {
    foreach ($sub in @('ucrt64\bin', 'mingw64\bin', 'usr\bin')) {
        $d = "$r\$sub"
        if ((Test-Path $d) -and ($env:PATH -notlike "*$d*")) { $env:PATH = "$env:PATH;$d" }
    }
}
function Have($t) { return [bool](Get-Command $t -ErrorAction SilentlyContinue) }
$missing = @()
foreach ($t in @('cmake', 'gcc')) { if (-not (Have $t)) { $missing += $t } }
if (($Src -eq '') -and -not (Have 'git')) { $missing += 'git' }
$generator = ''
if (Have 'ninja') { $generator = 'Ninja' }
elseif (Have 'mingw32-make') { $generator = 'MinGW Makefiles' }
elseif (Have 'make') { $generator = 'MSYS Makefiles' }
else { $missing += 'ninja (or mingw32-make)' }
if ($missing.Count -gt 0) {
    Write-Host ('Missing tools: ' + ($missing -join ', ')) -ForegroundColor Yellow
    Write-Host 'Install MSYS2 from https://www.msys2.org, open the "MSYS2 UCRT64" shell and run:'
    Write-Host '  pacman -S --needed mingw-w64-ucrt-x86_64-gcc mingw-w64-ucrt-x86_64-cmake mingw-w64-ucrt-x86_64-ninja git'
    Write-Host 'Nothing was installed or downloaded. Run this script again afterwards.'
    exit 1
}
if (-not (Test-Path $Wrapper)) { Stop-Here "rusty_air_sdr_codec_wrapper.c not found ($Wrapper). Run this script from a complete RustyAirSDR source tree." }

$Work = Join-Path $env:TEMP ('rusty-air-sdr-codecs-' + [guid]::NewGuid().ToString('N').Substring(0, 8))
New-Item -ItemType Directory -Path $Work | Out-Null
Write-Host "Work folder: $Work (you can delete it afterwards)"
$SrcDir = Join-Path $Work 'src'
$Build = Join-Path $Work 'build'
$sourceNote = ''

if ($Src -eq '') {
    Write-Host 'Fetching mbelib-neo source ...'
    Run-Checked 'git' @('clone', '--quiet', $RepoUrl, $SrcDir) 'download'
    Run-Checked 'git' @('-C', $SrcDir, 'checkout', '--quiet', $PinCommit) 'checkout of the pinned commit'
    $head = (& git -C $SrcDir rev-parse HEAD).Trim()
    if ($head -ne $PinCommit) { Stop-Here 'commit check failed' }
    $sourceNote = "$RepoUrl commit $PinCommit"
} elseif (Test-Path $Src -PathType Container) {
    if (-not (Test-Path (Join-Path $Src 'CMakeLists.txt'))) { Stop-Here "-Src $Src is not an mbelib-neo source folder" }
    Copy-Item $Src $SrcDir -Recurse
    $sourceNote = "folder $Src"
} elseif (Test-Path $Src -PathType Leaf) {
    $unpack = Join-Path $Work 'unpack'
    New-Item -ItemType Directory -Path $unpack | Out-Null
    # tar.exe of Windows 10 and later reads .tar.gz
    $tar = Join-Path $env:SystemRoot 'System32\tar.exe'
    if (-not (Test-Path $tar)) { $tar = 'tar' }
    Run-Checked $tar @('-xzf', $Src, '-C', $unpack) 'unpacking the source archive'
    $cm = Get-ChildItem -Path $unpack -Recurse -Depth 2 -Filter 'CMakeLists.txt' | Sort-Object { $_.FullName.Length } | Select-Object -First 1
    if (-not $cm) { Stop-Here "no CMakeLists.txt in $Src" }
    Move-Item $cm.Directory.FullName $SrcDir
    $sourceNote = ('archive ' + (Split-Path -Leaf $Src) + ' SHA256 ' + (Get-FileHash $Src -Algorithm SHA256).Hash.ToLower())
} else {
    Stop-Here "-Src $Src not found"
}

Write-Host "Building mbelib-neo ($generator) ..."
Run-Checked 'cmake' @('-S', $SrcDir, '-B', $Build, '-G', $generator, '-DCMAKE_BUILD_TYPE=Release', '-DCMAKE_C_COMPILER=gcc',
    '-DBUILD_SHARED_LIBS=OFF', '-DMBELIB_BUILD_TESTS=OFF', '-DMBELIB_BUILD_EXAMPLES=OFF', '-DMBELIB_WARNINGS_AS_ERRORS=OFF') 'cmake configure'
Run-Checked 'cmake' @('--build', $Build) 'build'

$lib = Get-ChildItem -Path $Build -Recurse -Filter 'libmbe*static*.a' | Select-Object -First 1
if (-not $lib) { $lib = Get-ChildItem -Path $Build -Recurse -Filter 'libmbe*.a' | Where-Object { $_.Name -notlike '*.dll.a' } | Select-Object -First 1 }
if (-not $lib) { Stop-Here "static library not found in $Build" }
$ver = Get-ChildItem -Path $Build -Recurse -Filter 'version.h' | Where-Object { $_.FullName -like '*mbelib-neo*' } | Select-Object -First 1
if (-not $ver) { Stop-Here "generated version.h not found in $Build" }
$GenInc = Split-Path -Parent (Split-Path -Parent $ver.FullName)

New-Item -ItemType Directory -Force -Path $Out | Out-Null
$done = @()
$inUse = @()
$info = @("RustyAirSDR voice codec plug-ins, built by rusty-air-sdr\tools\codecs\build-codecs.ps1",
    "Source: mbelib-neo, $sourceNote",
    ('Compiler: ' + ((& gcc --version) | Select-Object -First 1)),
    'SHA256 of the files:')
foreach ($id in $list) {
    $dll = Join-Path $Work "rusty-air-sdr-codec-$id.dll"
    Write-Host "Building plug-in $id ..."
    # MBE_STATIC: the plug-in links the static mbelib-neo, so its header must not mark the functions dllimport.
    # -static: the DLL needs no MinGW runtime DLL (libgcc, libwinpthread) next to it.
    & gcc -shared -static -O2 -DMBE_STATIC=1 ("-DCODEC_" + $id.ToUpper()) ("-I" + (Join-Path $SrcDir 'include')) ("-I" + $GenInc) $Wrapper $lib.FullName -lm -o $dll
    if ($LASTEXITCODE -eq 0) {
        try {
            Copy-Item $dll $Out -Force
            $done += $id
            $info += ('  ' + (Get-FileHash $dll -Algorithm SHA256).Hash.ToLower() + "  rusty-air-sdr-codec-$id.dll")
        } catch {
            # Windows locks a DLL while a program has it loaded
            $inUse += $id
            Write-Host "  plug-in $id was built, but the old file in $Out is in use by a program: not copied" -ForegroundColor Yellow
            Write-Host "  the new file is $dll"
        }
    } else {
        Write-Host "  plug-in $id failed (see above)" -ForegroundColor Yellow
    }
}

Write-Host ''
if ($done.Count -gt 0) {
    Set-Content -Path (Join-Path $Out 'BUILD-INFO.txt') -Value $info -Encoding UTF8
    Write-Host ("Installed into ${Out}: " + ($done -join ' '))
    $info | Select-Object -Skip 1 | ForEach-Object { Write-Host $_ }
    Write-Host 'Next: open RustyAirSDR, Help > Voice codecs, press Rescan. The table must show "working".'
} else {
    Write-Host 'No plug-in was built.'
}
if ($inUse.Count -gt 0) {
    Write-Host ('Not copied, because the old file is in use: ' + ($inUse -join ' ')) -ForegroundColor Yellow
    Write-Host 'Close OnAir (the C++ app and the Rust app), then run this script again, or copy the new files yourself from:'
    Write-Host "  $Work"
    exit 1
}
Write-Host "You can delete $Work now."
if ($done.Count -ne $list.Count) { exit 1 }
