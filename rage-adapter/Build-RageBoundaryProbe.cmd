@echo off
setlocal
if not exist "%~f1" exit /b 2
set "probe_out=%~dp0bin"
if not "%~2"=="" set "probe_out=%~f2"
if not exist "%probe_out%" mkdir "%probe_out%" || exit /b 1
"%WINDIR%\Microsoft.NET\Framework64\v4.0.30319\csc.exe" /nologo /optimize+ /warnaserror+ /platform:x64 /target:library "/out:%probe_out%\RageBoundaryProbe.dll" "/reference:%~f1" /reference:System.Windows.Forms.dll "%~dp0RageBoundaryProbe.cs"
exit /b %errorlevel%
