@echo off
setlocal
pushd "%~dp0" || exit /b 1
set "csc=%WINDIR%\Microsoft.NET\Framework64\v4.0.30319\csc.exe"
if not exist "bin" mkdir "bin" || goto fail
if "%~1"=="" goto mock
if not exist "%~f1" goto fail
"%csc%" /nologo /optimize+ /warnaserror+ /platform:x64 /target:library "/reference:%~f1" /out:bin/RageWrenchPort.dll ImpulsePlan.cs RageEntityPort.cs || goto fail

:mock
"%csc%" /nologo /optimize+ /warnaserror+ /platform:x64 /out:bin/RagePortBench.exe ImpulsePlan.cs RageEntityPort.cs RagePortBench.cs || goto fail
bin\RagePortBench.exe || goto fail
popd
exit /b 0

:fail
popd
exit /b 1
