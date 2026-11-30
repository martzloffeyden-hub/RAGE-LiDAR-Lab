@echo off
setlocal
if not exist "%~f1" exit /b 2
if not exist "%~f2" exit /b 2
set "probe_out=%~dp0bin"
if not "%~3"=="" set "probe_out=%~f3"
if not exist "%probe_out%" mkdir "%probe_out%" || exit /b 1
copy /y "%~f1" "%probe_out%\lidar_lab.dll" >nul || exit /b 1
copy /y "%~f2" "%probe_out%\SoftBodyCore.dll" >nul || exit /b 1
"%WINDIR%\Microsoft.NET\Framework64\v4.0.30319\csc.exe" /nologo /unsafe+ /optimize+ /warnaserror+ /platform:x64 "/out:%probe_out%\InteropProbe.exe" "%~dp0InteropProbe.cs" || exit /b 1
"%probe_out%\InteropProbe.exe"
exit /b %errorlevel%
