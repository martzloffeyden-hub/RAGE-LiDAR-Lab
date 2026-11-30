@echo off
setlocal
set "observer_reference=%~f1"
pushd "%~dp0" || exit /b 1
set "observer_csc=%WINDIR%\Microsoft.NET\Framework64\v4.0.30319\csc.exe"
if not exist build mkdir build || goto fail
if "%observer_reference%"=="" goto bench
if not exist "%observer_reference%" goto fail
"%observer_csc%" /nologo /optimize+ /warnaserror+ /platform:x64 /target:library "/reference:%observer_reference%" /out:build/FixtureObservation.dll FixtureObservation.cs || goto fail

:bench
"%observer_csc%" /nologo /optimize+ /warnaserror+ /platform:x64 /out:build/FixtureObservationBench.exe FixtureObservation.cs FixtureObservationBench.cs || goto fail
build\FixtureObservationBench.exe > build\fixture-observation.csv || goto fail
type build\fixture-observation.csv
popd
exit /b 0

:fail
popd
exit /b 1
