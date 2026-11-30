@echo off
setlocal
pushd "%~dp0" || exit /b 1
set "soft_flags=-std=c++17 -O3 -Wall -Wextra -Werror -D_GLIBCXX_ASSERTIONS -static -Wl,--no-insert-timestamp"
if not exist "softbody\bin" mkdir "softbody\bin" || goto fail
if not exist "build\offline\towing" mkdir "build\offline\towing" || goto fail

call lidar\build-and-test.cmd || goto fail
gcc -std=c17 -Wall -Wextra -Werror -x c -fsyntax-only softbody\softbody.h || goto fail
g++ %soft_flags% -shared -DSB_BUILD_DLL softbody\softbody.cpp softbody\ccd.cpp softbody\softbody.def -Wl,--out-implib,softbody/bin/libSoftBodyCore.dll.a -o softbody\bin\SoftBodyCore.dll || goto fail
g++ %soft_flags% softbody\bench.cpp softbody\bin\libSoftBodyCore.dll.a -o softbody\bin\SoftBodyBench.exe || goto fail
softbody\bin\SoftBodyBench.exe build\offline\softbody || goto fail
python softbody\verifier_exports.py build\offline\softbody --rerun > build\offline\softbody-verification.json || goto fail

call bridge\Build-Bridge.cmd lidar\build\lidar_lab.dll softbody\bin\SoftBodyCore.dll build\offline\bridge > build\offline\interop.csv || goto fail
call suspension\Build-Suspension.cmd softbody\bin\SoftBodyCore.dll softbody\bin\libSoftBodyCore.dll.a build\offline\suspension > build\offline\quarter-car.csv || goto fail
call hybrid\coupling\Build-Exchange.cmd || goto fail
call hybrid\coupling\Build-ManagedHost.cmd || goto fail
call hybrid\contacts\build-and-test.cmd || goto fail
call hybrid\geometry\build-and-test.cmd || goto fail
call hybrid\world\Build-World.cmd || goto fail
call continuation\scan\Build-Scan.cmd || goto fail
call continuation\host\Build-HostAck.cmd || goto fail
call continuation\rage\Build-FixtureObservation.cmd || goto fail
call hybrid\rage\Build-RageWrenchPort.cmd || goto fail
python hybrid\rage\calibrate_wrench.py > build\offline\calibration.json || goto fail
g++ -std=c++17 -O3 -Wall -Wextra -Wpedantic -Werror -static -s towing\tow_chain.cpp -o build\offline\towing\tow_chain.exe || goto fail
build\offline\towing\tow_chain.exe build\offline\towing || goto fail
echo Offline verification passed. Outputs are under build\offline and lidar\build.
popd
exit /b 0

:fail
echo Offline verification failed.
popd
exit /b 1
