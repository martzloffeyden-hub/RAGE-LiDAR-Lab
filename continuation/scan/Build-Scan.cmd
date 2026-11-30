@echo off
setlocal
pushd "%~dp0" || exit /b 1
set "scan_flags=-std=c++20 -O3 -Wall -Wextra -Wpedantic -Werror -D_GLIBCXX_ASSERTIONS"
if not exist build mkdir build || goto fail
g++ %scan_flags% -c scan_batch.cpp -o build\scan_batch.o || goto fail
ar rcs build\libscan_batch.a build\scan_batch.o || goto fail
g++ %scan_flags% -static scan_bench.cpp ..\..\hybrid\geometry\geometry_exchange.cpp build\libscan_batch.a ..\..\lidar\build\liblidar_lab.dll.a ..\..\hybrid\world\build\libMobileSoftWorld.dll.a -o build\ScanBench.exe || goto fail
for %%L in (lidar_lab.dll MobileSoftWorld.dll MobileContact.dll HybridExchange.dll) do (
    copy /Y "..\..\hybrid\world\build\%%L" "build\%%L" >nul || goto fail
)
build\ScanBench.exe build\scan-controls.csv build\scan-capacity.csv || goto fail
popd
exit /b 0

:fail
popd
exit /b 1
