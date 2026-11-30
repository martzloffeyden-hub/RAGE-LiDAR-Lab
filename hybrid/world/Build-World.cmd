@echo off
setlocal
pushd "%~dp0" || exit /b 1
set "mw_flags=-std=c++20 -O3 -Wall -Wextra -Wpedantic -Werror -static -Wl,--no-insert-timestamp"
if not exist "build" mkdir "build" || goto fail
copy /y "..\contacts\build\MobileContact.dll" "build\MobileContact.dll" >nul || goto fail
copy /y "..\coupling\build\HybridExchange.dll" "build\HybridExchange.dll" >nul || goto fail
copy /y "..\..\lidar\build\lidar_lab.dll" "build\lidar_lab.dll" >nul || goto fail
gcc -std=c17 -Wall -Wextra -Werror -x c -fsyntax-only mobile_world.h || goto fail
g++ %mw_flags% -DSB_STATIC -DMW_BUILD_DLL -shared mobile_world.cpp ..\..\softbody\softbody.cpp ..\..\softbody\ccd.cpp ..\contacts\build\libMobileContact.dll.a ..\coupling\build\libHybridExchange.dll.a -o build\MobileSoftWorld.dll -Wl,--out-implib,build/libMobileSoftWorld.dll.a || goto fail
g++ %mw_flags% world_bench.cpp ..\geometry\geometry_exchange.cpp build\libMobileSoftWorld.dll.a ..\contacts\build\libMobileContact.dll.a ..\coupling\build\libHybridExchange.dll.a ..\..\lidar\build\liblidar_lab.dll.a -o build\WorldBench.exe || goto fail
build\WorldBench.exe build\world-controls.csv build\world-capacity.csv build\stack-capacity.csv || goto fail
popd
exit /b 0

:fail
popd
exit /b 1
