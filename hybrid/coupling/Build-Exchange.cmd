@echo off
setlocal
pushd "%~dp0" || exit /b 1
set "hy_flags=-std=c++20 -O3 -Wall -Wextra -Wpedantic -Werror -static -Wl,--no-insert-timestamp"
if not exist "build" mkdir "build" || goto fail
copy /y "..\..\softbody\bin\SoftBodyCore.dll" "build\SoftBodyCore.dll" >nul || goto fail
gcc -std=c17 -Wall -Wextra -Werror -x c -fsyntax-only hybrid_exchange.h || goto fail
g++ %hy_flags% -DHY_BUILD_DLL -shared hybrid_exchange.cpp -o build\HybridExchange.dll -Wl,--out-implib,build/libHybridExchange.dll.a || goto fail
g++ %hy_flags% exchange_bench.cpp build\libHybridExchange.dll.a ..\..\softbody\bin\libSoftBodyCore.dll.a -o build\ExchangeBench.exe || goto fail
build\ExchangeBench.exe build\exchange-controls.csv build\exchange-capacity.csv build\exchange-latency.csv || goto fail
popd
exit /b 0

:fail
popd
exit /b 1
