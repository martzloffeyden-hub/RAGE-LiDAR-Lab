param(
    [Parameter(Mandatory=$true)][string]$Shvdn3,
    [Parameter(Mandatory=$true)][string]$Output
)

$ErrorActionPreference = 'Stop'
$reference = (Resolve-Path -LiteralPath $Shvdn3).Path
$stage = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Output).TrimEnd([char]92,[char]47)
if (Test-Path -LiteralPath $stage) { throw 'Choose a new pilot output directory.' }
$analysis = "$stage/continuation/campaign-11-15"
$null = New-Item -ItemType Directory -Path "$stage/scripts/RageLabCampaign", "$stage/resources", $analysis
$csc = Join-Path $env:WINDIR 'Microsoft.NET/Framework64/v4.0.30319/csc.exe'
$source = Join-Path $PSScriptRoot 'CampaignProbe.cs'
$probe = Join-Path $stage 'scripts\CampaignProbe.dll'
& $csc /nologo /target:library /warnaserror+ /platform:x64 /reference:System.Windows.Forms.dll `
    "/reference:$reference" "/out:$probe" "$source"
if ($LASTEXITCODE) { throw 'The SHVDN3 pilot probe failed to compile.' }
foreach ($name in 'lab_articulated_proxy','lab_articulated_lod') {
    Copy-Item -LiteralPath "$PSScriptRoot/fixtures/$name.yft", "$PSScriptRoot/fixtures/${name}_types.ytyp" "$stage/resources"
}
Copy-Item -LiteralPath "$PSScriptRoot/mission-15.md", "$PSScriptRoot/fixture_trace.py", "$PSScriptRoot/impulse_trace.py" $analysis
$null = New-Item -ItemType Directory -Path "$stage/hybrid/rage"
Copy-Item -LiteralPath "$PSScriptRoot/../../hybrid/rage/calibrate_wrench.py" "$stage/hybrid/rage"
python -B "$PSScriptRoot/fixture_trace.py" plan "$stage/plan.example.csv" 0 0 0
if ($LASTEXITCODE) { throw 'The example ray plan failed to generate.' }
@(
    'RAGE-LiDAR-Lab story-mode pilot'
    'Procedure and acceptance checks: continuation/campaign-11-15/mission-15.md'
    'Register the original assets under resources/. Generate plan.csv at the measured fixture position.'
    'Shift+F7 starts a run. Shift+F8 marks a video event. Shift+F6 drains and stops.'
) | Set-Content -LiteralPath "$stage/START-HERE.txt" -Encoding ascii
$files = Get-ChildItem -LiteralPath $stage -File -Recurse | Sort-Object FullName
$sha = [Security.Cryptography.SHA256]::Create()
try {
    $manifest = foreach ($file in $files) {
        $name = $file.FullName.Substring($stage.Length + 1).Replace('\', '/')
        $stream = $file.OpenRead()
        try { $hash = [BitConverter]::ToString($sha.ComputeHash($stream)).Replace('-','').ToLowerInvariant() }
        finally { $stream.Dispose() }
        "$hash  $name"
    }
}
finally { $sha.Dispose() }
$manifest | Set-Content -LiteralPath "$stage/SHA256SUMS.txt" -Encoding ascii
Write-Output $stage
