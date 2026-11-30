param([string]$Cxx)

$ErrorActionPreference = 'Stop'
if (-not $Cxx) {
    $package = Join-Path $env:LOCALAPPDATA 'Microsoft\WinGet\Packages'
    $Cxx = Get-ChildItem -LiteralPath $package -Directory -Filter 'BrechtSanders.WinLibs*' -ErrorAction SilentlyContinue |
        ForEach-Object { Join-Path $_.FullName 'mingw64\bin\g++.exe' } |
        Where-Object { Test-Path -LiteralPath $_ } | Select-Object -First 1
}
if (-not $Cxx) { throw 'Provide -Cxx with a MinGW-w64 g++ path.' }
$Cxx = (Resolve-Path -LiteralPath $Cxx).Path
$cc = Join-Path (Split-Path -Parent $Cxx) 'gcc.exe'
$flags = @('-std=c++17', '-O3', '-Wall', '-Wextra', '-Werror', '-D_GLIBCXX_ASSERTIONS', '-static', '-Wl,--no-insert-timestamp')

Push-Location -LiteralPath $PSScriptRoot
try {
    New-Item -ItemType Directory -Path bin -Force | Out-Null
    & $cc -std=c17 -Wall -Wextra -Werror -x c -fsyntax-only softbody.h
    if ($LASTEXITCODE) { throw 'The public header failed to compile as C17.' }
    & $Cxx @flags -shared -DSB_BUILD_DLL softbody.cpp ccd.cpp softbody.def '-Wl,--out-implib,bin/libSoftBodyCore.dll.a' -o bin/SoftBodyCore.dll
    if ($LASTEXITCODE) { throw 'The DLL build failed.' }
    & $Cxx @flags bench.cpp bin/libSoftBodyCore.dll.a -o bin/SoftBodyBench.exe
    if ($LASTEXITCODE) { throw 'The native benchmark build failed.' }
} finally {
    Pop-Location
}
