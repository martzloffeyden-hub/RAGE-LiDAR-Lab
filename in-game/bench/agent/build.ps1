param([string]$Shvdn3 = 'C:\Program Files (x86)\Steam\steamapps\common\Grand Theft Auto V\ScriptHookVDotNet3.dll',
      [string]$Out = "$PSScriptRoot\bin\RageLabAgent.dll")
$ErrorActionPreference = 'Stop'
$csc = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
$null = New-Item -ItemType Directory -Force -Path (Split-Path $Out)
$src = Get-ChildItem -LiteralPath $PSScriptRoot -Filter *.cs | ForEach-Object { $_.FullName }
& $csc /nologo /target:library /optimize+ /warnaserror+ /platform:x64 /langversion:5 `
    /reference:System.Web.Extensions.dll /reference:System.Drawing.dll /reference:System.Windows.Forms.dll `
    "/reference:$Shvdn3" "/out:$Out" $src
if ($LASTEXITCODE) { throw "build failed ($LASTEXITCODE)" }
(Get-FileHash -Algorithm SHA256 -LiteralPath $Out).Hash.ToLowerInvariant() + '  ' + $Out
