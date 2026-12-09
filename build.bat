@echo off
rem Shortcut for: cmake -S . -B build, then cmake --build build --config Release --parallel (or RelWithDebInfo).
rem CMake finds Houdini and fetches the Box3D submodule itself (CMakeLists.txt).
rem "build debug" turns on debug logging (prints to Houdini's console); a plain build turns it off again.
rem "build relwithdebinfo" builds for Visual Studio's debugger (symbols, asserts on); the two words combine.
setlocal enabledelayedexpansion

cd /d "%~dp0"

set "DBG=OFF"
set "CFG=Release"
for %%A in (%*) do (
    if /i "%%~A"=="debug" (
        set "DBG=ON"
    ) else if /i "%%~A"=="relwithdebinfo" (
        set "CFG=RelWithDebInfo"
    ) else (
        echo Unknown argument "%%~A": use debug and / or relwithdebinfo.
        exit /b 1
    )
)
echo Debug logging: !DBG!, configuration: !CFG!

rem --- Wipe build\ if this folder was moved or renamed (CMake refuses a cache from another folder) ---
set "MARKER=build\.configured_from"
if exist "%MARKER%" (
    set "OLDDIR="
    for /f "usebackq delims=" %%A in ("%MARKER%") do set "OLDDIR=%%A"
    if /i not "!OLDDIR!"=="%CD%" (
        echo Folder changed from "!OLDDIR!", resetting build folder...
        rmdir /s /q build
    )
)

rem --- Configure every time, so BOX3DDOP_DEBUG never keeps a stale cached value ---
rem A new build\ names the generator and platform Houdini is built with; an existing one keeps its own.
if exist build\CMakeCache.txt (
    cmake -S . -B build -DBOX3DDOP_DEBUG=!DBG!
) else (
    cmake -S . -B build -G "Visual Studio 17 2022" -A x64 -DBOX3DDOP_DEBUG=!DBG!
)
if not "%errorlevel%"=="0" goto :fail
>"%MARKER%" echo %CD%

cmake --build build --config !CFG! --parallel
if not "%errorlevel%"=="0" goto :fail

echo.
echo BUILD OK. Close Houdini before rebuilding; the DLL is copied to Documents\houdiniX.Y\dso.
exit /b 0

:fail
echo.
echo BUILD FAILED
exit /b 1
