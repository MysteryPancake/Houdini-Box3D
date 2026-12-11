@echo off
rem Finds the Houdini install and sets HFS in the calling script's environment.
rem Used by test.bat, bench.bat and make_examples.bat:  call "%~dp0tools\find_houdini.bat"
rem Exits with errorlevel 1 (and a message) when there is none.
setlocal enabledelayedexpansion

rem --- Which Houdini (the search is CMake's: cmake\HoudiniInstall.cmake) ---------
rem  1. The install the plugin was built with, when the user passed it (-DHoudini_DIR): as in cmake/HoudiniFind.cmake, a
rem     Houdini_DIR in build\CMakeCache.txt (<HFS>\toolkit\cmake) that is not B3DOP_AUTO_HOUDINI_DIR wins over HFS
rem     (a cache with no B3DOP_AUTO_HOUDINI_DIR line is from an older CMakeLists.txt, which takes it as the search's)
rem  2. The same cached Houdini_DIR when the build was given -DHoudini_ROOT (a Houdini_ROOT in build\CMakeCache.txt
rem     holding HoudiniConfig.cmake): the configure ranks that variable above %Houdini_ROOT% and HFS
rem  3. The install %Houdini_ROOT% (<HFS>\toolkit\cmake) names, else %HFS%, if it has the HDK (Houdini "Command Line
rem     Tools" shell, or set it yourself), with a warning when the plugin in build\ was built with another install
rem  4. The install the build's own search cached: Houdini_DIR in build\CMakeCache.txt
rem  5. Without a build\ here: the install cmake\HoudiniInstall.cmake finds, run with cmake -P
set "CACHE=%~dp0..\build\CMakeCache.txt"
set "HDIR="
set "AUTODIR="
set "AUTOSEEN="
set "CACHED="
set "CROOT="
if exist "!CACHE!" for /f "tokens=1,* delims==" %%A in ('findstr /b /c:"Houdini_DIR:" "!CACHE!"') do set "HDIR=%%B"
if exist "!CACHE!" for /f "tokens=1,* delims==" %%A in ('findstr /b /c:"Houdini_ROOT:" "!CACHE!"') do set "CROOT=%%B"
if exist "!CACHE!" for /f "tokens=1,* delims==" %%A in ('findstr /b /c:"B3DOP_AUTO_HOUDINI_DIR:" "!CACHE!"') do (
    set "AUTODIR=%%B"
    set "AUTOSEEN=1"
)
rem A failed configure caches Houdini_DIR-NOTFOUND.
if defined HDIR if "!HDIR:~-9!"=="-NOTFOUND" set "HDIR="
if defined HDIR for %%I in ("!HDIR:/=\!\..\..") do if exist "%%~fI\toolkit\cmake" set "CACHED=%%~fI"
if defined CACHED if defined AUTOSEEN if not "!HDIR!"=="!AUTODIR!" goto :use_cached
if defined CACHED if defined CROOT if exist "!CROOT:/=\!\HoudiniConfig.cmake" goto :use_cached
rem %Houdini_ROOT% (<HFS>\toolkit\cmake) comes before HFS in the configure (find_package checks it first).
if defined Houdini_ROOT for %%I in ("!Houdini_ROOT:/=\!\..\..") do if exist "%%~fI\toolkit\cmake" set "HFS=%%~fI"
if defined HFS if exist "!HFS!\toolkit\cmake" goto :hfs_given
set "HFS="
if defined CACHED goto :use_cached
goto :search

:use_cached
set "HFS=!CACHED!"
goto :have_hfs

:hfs_given
rem hython from another install than the build's would load a plugin built for that one, or none.
rem Compared as short names (%%~fs) on both sides, so an HFS given as C:\PROGRA~1\... matches its long-name folder.
if defined CACHED for %%I in ("!HFS:/=\!\.") do for %%J in ("!CACHED!") do if /i not "%%~fsI"=="%%~fsJ" (
    echo WARNING: HFS ^(or Houdini_ROOT^) is "%%~fI", but the plugin in build\ was built with "!CACHED!".
    echo          Rebuild from this shell ^(build.bat^), or clear HFS and Houdini_ROOT to use that install.
)
goto :have_hfs

:search
set "HDIR="
where cmake >nul 2>nul
if errorlevel 1 (
    echo cmake is not on PATH: without a configured build\ folder here, the install search runs with it.
    goto :not_found
)
rem The script always prints an "-- HFS=" line, empty when there is no install: without one, cmake itself failed.
set "SEEN="
for /f "tokens=1,* delims==" %%A in ('cmake -P "%~dp0..\cmake\PrintHoudiniInstall.cmake" 2^>nul ^| findstr /b /c:"-- HFS="') do (
    set "HDIR=%%B"
    set "SEEN=1"
)
if not defined SEEN (
    echo ERROR: the install search failed ^(cmake -P cmake\PrintHoudiniInstall.cmake^):
    cmake -P "%~dp0..\cmake\PrintHoudiniInstall.cmake"
    exit /b 1
)
if not defined HDIR goto :not_found
for %%I in ("!HDIR:/=\!") do set "HFS=%%~fI"
if exist "!HFS!\toolkit\cmake" goto :have_hfs
set "HFS="

:not_found
echo ERROR: Could not find a Houdini install with the HDK.
echo Run this from Houdini's "Command Line Tools" shell, or set HFS, e.g.
echo     set "HFS=D:\Houdini\Houdini 22.0.479"
exit /b 1

:have_hfs
endlocal & set "HFS=%HFS%"
rem Houdini uses %HOME% as its preferences folder when it is set (Git Bash sets it), which
rem would send the plugin and the checks to C:\Users\<you>\houdiniX.Y instead of Documents.
if not defined HOUDINI_USER_PREF_DIR set "HOME="
exit /b 0
