@echo off
setlocal
pushd "%~dp0" || exit /b 1
set "out=%~1"
if not defined out set "out=build\research-%RANDOM%-%RANDOM%"
if exist "%out%" (
    >&2 echo Choose a fresh results directory. "%out%" already exists.
    popd
    exit /b 2
)

python -B continuation\mission-07\seams\seam_study.py "%out%\lidar" --source continuation\mission-06\source-m05 --reference-only || goto fail
python -B continuation\missions-01-05\time\collision_runs.py "%out%\collision-windows" || goto fail
python -B continuation\mission-06\time\burst_guard.py "%out%\rage-bursts.json" || goto fail
python -B continuation\mission-06\rage\mesh_junctions.py || goto fail

echo Research results are in "%out%".
popd
exit /b 0

:fail
>&2 echo Research replay stopped. See the messages and any files written in "%out%".
popd
exit /b 1
