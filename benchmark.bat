@echo off
setlocal enabledelayedexpansion

rem Runs the benchmarks (tests\houdini\bench.py) with hython: Box3D against RBD Bullet Solver.
rem   benchmark.bat                                 every scenario's default sweep (slow)
rem   benchmark.bat pile joints                     some scenarios
rem   benchmark.bat --list                          list the scenarios and their parameters
rem   benchmark.bat pile:n=20000,frames=100         one variant
rem   benchmark.bat pile --kinds box3d --repeat 3   Box3D only, median of three runs
rem   benchmark.bat pile --compare tests\houdini\out\bench\before.json
rem Results go to tests\houdini\out\bench\ (latest.json and a timestamped copy).
rem Build the plugin first (build.bat): the scenes load it from the dso folder.
rem Finds Houdini the same way as build.bat.

rem --- Find Houdini: HFS, else the registry, else the newest install (tools\find_houdini.bat) ---
call "%~dp0tools\find_houdini.bat"
if errorlevel 1 exit /b 1
set "HYTHON=!HFS!\bin\hython.exe"
if not exist "!HYTHON!" (
    echo ERROR: hython not found at "!HYTHON!".
    exit /b 1
)
echo Using Houdini: !HFS!

cd /d "%~dp0"
"!HYTHON!" "tests\houdini\bench.py" %*
exit /b %errorlevel%
