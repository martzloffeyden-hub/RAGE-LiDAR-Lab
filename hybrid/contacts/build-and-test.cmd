@echo off
setlocal
set "mc_flags=-std=c++17 -O3 -Wall -Wextra -Wpedantic -Werror -static -Wl,--no-insert-timestamp"
set "sb_bin=%~dp0..\..\softbody\bin"
if not "%~1"=="" set "sb_bin=%~f1"
set "mc_evidence=%~dp0build\evidence"
if not "%~2"=="" set "mc_evidence=%~f2"
pushd "%~dp0" || exit /b 1
if not exist "build" mkdir "build" || goto fail
if not exist "%mc_evidence%" mkdir "%mc_evidence%" || goto fail

gcc -std=c17 -Wall -Wextra -Wpedantic -Werror -x c -fsyntax-only mobile_contact.h || goto fail
g++ %mc_flags% -DMC_BUILD_DLL -shared mobile_contact.cpp -Wl,--out-implib,build/libMobileContact.dll.a -o build/MobileContact.dll || goto fail
g++ %mc_flags% contact_bench.cpp build/libMobileContact.dll.a "%sb_bin%\libSoftBodyCore.dll.a" -o build/MobileContactBench.exe || goto fail
copy /y "%sb_bin%\SoftBodyCore.dll" build >nul || goto fail
build\MobileContactBench.exe "%mc_evidence%\cases.txt" "%mc_evidence%\capacity.csv" || goto fail
popd
exit /b 0

:fail
popd
exit /b 1
