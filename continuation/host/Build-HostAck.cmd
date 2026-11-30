@echo off
setlocal
set "ack_reference=%~f1"
pushd "%~dp0" || exit /b 1
set "ack_csc=%WINDIR%\Microsoft.NET\Framework64\v4.0.30319\csc.exe"
set "ack_hybrid=..\..\hybrid"
if not exist build mkdir build || goto fail
copy /y "%ack_hybrid%\coupling\build\HybridExchange.dll" build >nul || goto fail
if "%ack_reference%"=="" goto bench
if not exist "%ack_reference%" goto fail
if not exist "%ack_hybrid%\rage\bin\RageWrenchPort.dll" goto fail
if not exist "%ack_hybrid%\coupling\build\HybridNative.Interop.dll" goto fail
"%ack_csc%" /nologo /unsafe+ /optimize+ /warnaserror+ /platform:x64 /target:library /out:build/HostAcknowledgement.dll "/reference:%ack_reference%" /reference:"%ack_hybrid%\rage\bin\RageWrenchPort.dll" /reference:"%ack_hybrid%\coupling\build\HybridNative.Interop.dll" HostAckGate.cs || goto fail

:bench
"%ack_csc%" /nologo /unsafe+ /optimize+ /warnaserror+ /platform:x64 /main:HostAckBench /out:build/HostAckBench.exe HostAckGate.cs HostAckBench.cs "%ack_hybrid%\coupling\HybridNative.cs" "%ack_hybrid%\rage\ImpulsePlan.cs" "%ack_hybrid%\rage\RageEntityPort.cs" "%ack_hybrid%\rage\RagePortBench.cs" || goto fail
build\HostAckBench.exe > build\host-ack.csv || goto fail
type build\host-ack.csv
popd
exit /b 0

:fail
popd
exit /b 1
