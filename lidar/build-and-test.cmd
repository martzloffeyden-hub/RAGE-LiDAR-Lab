@echo off
setlocal
pushd "%~dp0" || exit /b 1
if not exist build mkdir build
set "lidar_flags=-std=c++20 -O3 -Wall -Wextra -Wpedantic -Werror -static -static-libgcc -static-libstdc++"

g++ %lidar_flags% -DLIDAR_LAB_BUILD -shared lidar_lab.cpp -o build/lidar_lab.dll -Wl,--out-implib,build/liblidar_lab.dll.a
if errorlevel 1 goto fail
g++ %lidar_flags% lidar_bench.cpp build/liblidar_lab.dll.a -o build/lidar_bench.exe
if errorlevel 1 goto fail
g++ %lidar_flags% lidar_maturation.cpp build/liblidar_lab.dll.a -o build/lidar_maturation.exe
if errorlevel 1 goto fail
gcc -std=c11 -O2 -Wall -Wextra -Wpedantic -Werror exemple_c.c build/liblidar_lab.dll.a -o build/exemple_c.exe
if errorlevel 1 goto fail
pushd build || goto fail
.\exemple_c.exe > abi-resultat.txt 2>&1
if errorlevel 1 (
    type abi-resultat.txt
    popd
    goto fail
)
type abi-resultat.txt
if /i "%~1"=="--bench" goto bench
.\lidar_bench.exe
set "lidar_status=%errorlevel%"
if not "%lidar_status%"=="0" goto done
.\lidar_maturation.exe
set "lidar_status=%errorlevel%"
goto done

:bench
.\lidar_bench.exe --bench > resultats.txt 2>&1
set "lidar_status=%errorlevel%"
type resultats.txt
if not "%lidar_status%"=="0" goto done
.\lidar_maturation.exe --bench > maturation-resultats.txt 2>&1
set "lidar_status=%errorlevel%"
type maturation-resultats.txt

:done
popd
popd
exit /b %lidar_status%

:fail
popd
exit /b 1
