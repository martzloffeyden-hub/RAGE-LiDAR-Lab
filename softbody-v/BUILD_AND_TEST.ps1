param([string]$GameDir = 'C:\Program Files (x86)\Steam\steamapps\common\Grand Theft Auto V')
$ErrorActionPreference='Stop'
# Compile SoftBody.dll (zero avertissement), compile et lance le banc d'essai du solveur, verifie le script par reflexion.
$root=$PSScriptRoot
$game=$GameDir
$csc='C:\Windows\Microsoft.NET\Framework64\v4.0.30319\csc.exe'
$api=Join-Path $game 'ScriptHookVDotNet3.dll'
$report=New-Object System.Collections.Generic.List[string]
try {
 if(!(Test-Path $csc) -or !(Test-Path $api)){throw 'Compiler or ScriptHookVDotNet3 unavailable'}
 $dll=Join-Path $root 'SoftBody.dll'
 $rules=Join-Path $root 'src\SoftBodyRules.cs'
 $sources=@(Get-ChildItem (Join-Path $root 'src') -Filter *.cs | ForEach-Object { $_.FullName })
 $out=& $csc /nologo /optimize+ /warn:4 /langversion:5 /platform:x64 /target:library /r:System.dll /r:System.Core.dll /r:System.Drawing.dll /r:System.Windows.Forms.dll "/r:$api" "/out:$dll" $sources 2>&1
 foreach($line in $out){$report.Add([string]$line)}
 if($LASTEXITCODE -ne 0){throw 'C# DLL compilation failed'}
 if(@($out|Where-Object{$_ -match 'warning CS'}).Count -gt 0){throw 'C# compiler warnings'}
 $report.Add('DLL_COMPILED_WITH_ZERO_WARNINGS')
 $exe=Join-Path $root 'tests\SoftBodyTests.exe'
 $out=& $csc /nologo /optimize+ /warn:4 /langversion:5 /target:exe "/out:$exe" $rules (Join-Path $root 'src\CageRules.cs') (Join-Path $root 'tests\SoftBodyTests.cs') 2>&1
 foreach($line in $out){$report.Add([string]$line)}
 if($LASTEXITCODE -ne 0){throw 'Test compilation failed'}
 if(@($out|Where-Object{$_ -match 'warning CS'}).Count -gt 0){throw 'Test compiler warnings'}
 $tests=& $exe 2>&1
 foreach($line in $tests){$report.Add([string]$line)}
 if($LASTEXITCODE -ne 0){throw 'Solver tests failed'}
 [void][Reflection.Assembly]::LoadFrom($api)
 $assembly=[Reflection.Assembly]::LoadFrom($dll)
 $scriptType=$assembly.GetType('SoftBodyV.SoftBodyScript')
 if(!$scriptType -or $scriptType.BaseType.FullName -ne 'GTA.Script'){throw 'Reflection script check failed'}
 $report.Add('REFLECTION_OK')
 $report.Add('DLL_BYTES '+(Get-Item $dll).Length)
 $report.Add('DLL_SHA256 '+(Get-FileHash $dll -Algorithm SHA256).Hash)
 $report.Add('BUILD_OK')
 $report|Set-Content (Join-Path $root 'BUILD_REPORT.txt') -Encoding UTF8
 $report|Select-Object -Last 12
 exit 0
}catch{
 $report.Add('FAIL '+$_)
 $report|Set-Content (Join-Path $root 'BUILD_REPORT.txt') -Encoding UTF8
 $report|Select-Object -Last 40
 exit 1
}
