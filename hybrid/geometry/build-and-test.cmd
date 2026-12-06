@echo off
setlocal
pushd "%~dp0" || exit /b 1
if not exist build mkdir build || goto failure
if not exist ..\..\lidar\build\lidar_lab.dll goto failure
if not exist ..\..\softbody\bin\SoftBodyCore.dll goto failure
set "geometry_flags=-std=c++20 -O3 -Wall -Wextra -Wpedantic -Werror -D_GLIBCXX_ASSERTIONS"
g++ %geometry_flags% -c geometry_exchange.cpp -o build\geometry_exchange.o || goto failure
ar rcs build\libgeometry_exchange.a build\geometry_exchange.o || goto failure
g++ %geometry_flags% -static geometry_checks.cpp build\libgeometry_exchange.a ..\..\lidar\build\liblidar_lab.dll.a ..\..\softbody\bin\libSoftBodyCore.dll.a -o build\geometry_checks.exe || goto failure
copy /Y ..\..\lidar\build\lidar_lab.dll build\lidar_lab.dll >nul || goto failure
copy /Y ..\..\softbody\bin\SoftBodyCore.dll build\SoftBodyCore.dll >nul || goto failure
pushd build || goto failure
.\geometry_checks.exe %*
set "geometry_exit=%errorlevel%"
popd
popd
exit /b %geometry_exit%

:failure
popd
exit /b 1
