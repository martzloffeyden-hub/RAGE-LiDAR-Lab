@echo off
setlocal
pushd "%~dp0" || exit /b 1
set "hy_csc=%WINDIR%\Microsoft.NET\Framework64\v4.0.30319\csc.exe"
if not exist "build\HybridExchange.dll" goto fail
"%hy_csc%" /nologo /unsafe+ /optimize+ /warnaserror+ /platform:x64 /target:library /out:build/HybridNative.Interop.dll HybridNative.cs || goto fail
"%hy_csc%" /nologo /unsafe+ /optimize+ /warnaserror+ /platform:x64 /main:HostBridgeBench /out:build/HostBridgeBench.exe /reference:build/HybridNative.Interop.dll HostBridgeBench.cs ..\rage\ImpulsePlan.cs ..\rage\RageEntityPort.cs ..\rage\RagePortBench.cs || goto fail
build\HostBridgeBench.exe > build\managed-host.csv || goto fail
type build\managed-host.csv
popd
exit /b 0

:fail
popd
exit /b 1
