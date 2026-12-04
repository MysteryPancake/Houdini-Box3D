@echo off
setlocal enabledelayedexpansion

rem Runs the benchmarks (tests\houdini\bench.py) with hython: Box3D against RBD Bullet Solver.
rem   bench.bat                                   every scenario's default sweep (slow)
rem   bench.bat pile joints                       some scenarios
rem   bench.bat --list                            list the scenarios and their parameters
rem   bench.bat pile:n=20000,frames=100           one variant
rem   bench.bat pile --kinds box3d --repeat 3     Box3D only, median of three runs
rem   bench.bat pile --compare D:\bench_before     against a copy of the results folder
rem   bench.bat pile:n=5000 --hip-only            save the scene as a hip file, Box3D and Bullet side by side
rem Results go to tests\houdini\out\bench\results\, a file per scenario: a run replaces only what it ran. The chart,
rem tests\houdini\out\bench\latest.svg, is redrawn from all of them and copied to images\benchmark.svg. Hip files go
rem to examples\bench\.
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
