@echo off
setlocal
if not exist "%~f1" exit /b 2
if not exist "%~f2" exit /b 2
set "susp_out=%~dp0bin"
if not "%~3"=="" set "susp_out=%~f3"
if not exist "%susp_out%" mkdir "%susp_out%" || exit /b 1
copy /y "%~f1" "%susp_out%\SoftBodyCore.dll" >nul || exit /b 1
g++ -std=c++17 -O3 -Wall -Wextra -Werror "%~dp0quarter_car.cpp" "%~f2" -o "%susp_out%\quarter_car.exe" || exit /b 1
"%susp_out%\quarter_car.exe"
exit /b %errorlevel%
