cmake_minimum_required(VERSION 3.22)
project(Box3DDOP LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Every configure of this file caches B3DOP_CACHE_MARK, and every saved cache has CMAKE_CACHEFILE_DIR: a saved cache
# without the mark was written by an older CMakeLists.txt (read by the Houdini section, B3DOP_AUTO_HOUDINI_DIR).
# B3DOP_OLD_HOUDINI_DIR is its Houdini_DIR as saved, before the Houdini section changes it (read by the hython search).
if(DEFINED CACHE{CMAKE_CACHEFILE_DIR} AND NOT DEFINED CACHE{B3DOP_CACHE_MARK})
    set(B3DOP_OLD_CACHE ON)
    set(B3DOP_OLD_HOUDINI_DIR "$CACHE{Houdini_DIR}")
else()
    set(B3DOP_OLD_CACHE OFF)
endif()
set(B3DOP_CACHE_MARK ON CACHE INTERNAL "Cached by every configure: a saved cache without it is from an older CMakeLists.txt")

# compile_commands.json in the build folder, for clang-tidy and IDEs.
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Single-config generators (Makefiles, Ninja) build with no optimisation unless told otherwise,
# which makes the core tests' timings meaningless. Default to Release; -DCMAKE_BUILD_TYPE overrides.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# ---------------------------------------------------------------------------
# Options
# ---------------------------------------------------------------------------
# Step 1 for a new machine: configure with -DBOX3DDOP_CORE_ONLY=ON. That builds
# only Box3D + the Houdini-free wrapper + a smoke test, so you can prove the
# Box3D half works before involving the HDK.
option(BOX3DDOP_CORE_ONLY "Build only the Houdini-free core and smoke test" OFF)

# Debug logging in the Houdini plugin (see src/core/Box3DDebug.h). Off by default;
# configure with -DBOX3DDOP_DEBUG=ON to log to Houdini's console.
option(BOX3DDOP_DEBUG "Compile debug logging into the Houdini plugin" OFF)

# Compiler warnings on our own targets (never Box3D's). CI turns warnings into errors.
option(BOX3DDOP_WARNINGS_AS_ERRORS "Treat compiler warnings in our code as errors" OFF)

# Where the Box3D source tree lives (the folder containing its CMakeLists.txt,
# i.e. the INNER box3d folder if your zip unpacks as box3d/box3d/...).
set(BOX3D_DIR "${CMAKE_CURRENT_SOURCE_DIR}/extern/box3d" CACHE PATH "Path to Box3D source")

# A clone made without --recurse-submodules has an empty extern/box3d: fetch it (only the default folder:
# a BOX3D_DIR given elsewhere is the user's to fix).
if(NOT EXISTS "${BOX3D_DIR}/CMakeLists.txt" AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/.git"
   AND "${BOX3D_DIR}" STREQUAL "${CMAKE_CURRENT_SOURCE_DIR}/extern/box3d")
    find_package(Git QUIET)
    if(GIT_FOUND)
        message(STATUS "Fetching the Box3D submodule")
        execute_process(COMMAND "${GIT_EXECUTABLE}" submodule update --init --recursive
            WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}" RESULT_VARIABLE B3DOP_SUBMODULE_RESULT)
        if(NOT B3DOP_SUBMODULE_RESULT EQUAL 0)
            message(FATAL_ERROR "git submodule update failed (${B3DOP_SUBMODULE_RESULT})")
        endif()
    else()
        message(FATAL_ERROR "extern/box3d is empty and git was not found to fetch it: install git, or run "
                            "'git submodule update --init --recursive'")
    endif()
endif()

# ---------------------------------------------------------------------------
# Box3D, built as a static library and linked into our plugin DLL.
# Because we are not the top-level project, Box3D skips its samples/tests.
# ---------------------------------------------------------------------------
set(BUILD_SHARED_LIBS OFF)
# Double precision world positions (Box3D's large world mode). The plugin reads and writes P as
# double either way, so a 64-bit P keeps full precision far from the origin.
option(BOX3DDOP_DOUBLE_PRECISION "Build Box3D with double precision world positions" ON)
set(BOX3D_DOUBLE_PRECISION ${BOX3DDOP_DOUBLE_PRECISION} CACHE BOOL "Set from BOX3DDOP_DOUBLE_PRECISION" FORCE)
add_subdirectory("${BOX3D_DIR}" "${CMAKE_BINARY_DIR}/box3d" EXCLUDE_FROM_ALL)
set_target_properties(box3d PROPERTIES POSITION_INDEPENDENT_CODE ON)

# Warning flags for one of our targets. Headers of imported targets (Houdini) are system
# includes, so only our own code is checked.
function(b3dop_warnings target)
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4)
        if(BOX3DDOP_WARNINGS_AS_ERRORS)
            target_compile_options(${target} PRIVATE /WX)
        endif()
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wshadow -Wconversion)
        if(BOX3DDOP_WARNINGS_AS_ERRORS)
            target_compile_options(${target} PRIVATE -Werror)
        endif()
    endif()
endfunction()

# ---------------------------------------------------------------------------
# Formatting: `cmake --build build --target format` rewrites our sources with
# clang-format (Box3D's style, .clang-format); `format-check` only reports.
# ---------------------------------------------------------------------------
find_program(CLANG_FORMAT_EXE NAMES clang-format)
if(CLANG_FORMAT_EXE)
    file(GLOB_RECURSE B3DOP_FORMAT_SOURCES CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp" "${CMAKE_CURRENT_SOURCE_DIR}/src/*.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/*.cpp" "${CMAKE_CURRENT_SOURCE_DIR}/tests/*.h")
    add_custom_target(format
        COMMAND ${CLANG_FORMAT_EXE} -i --style=file ${B3DOP_FORMAT_SOURCES}
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR} VERBATIM)
    add_custom_target(format-check
        COMMAND ${CLANG_FORMAT_EXE} --dry-run -Werror --style=file ${B3DOP_FORMAT_SOURCES}
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR} VERBATIM)
endif()

# `cmake --build build --target tidy` runs clang-tidy (.clang-tidy) on src/ and tests/, through a
# configure of its own in build/tidy (tools/dev/tidy.py). Visual Studio brings both programs.
find_program(CLANG_TIDY_EXE NAMES clang-tidy HINTS "${CMAKE_GENERATOR_INSTANCE}/VC/Tools/Llvm/x64/bin")
find_program(B3DOP_NINJA_EXE NAMES ninja
    HINTS "${CMAKE_GENERATOR_INSTANCE}/Common7/IDE/CommonExtensions/Microsoft/CMake/Ninja")
find_package(Python3 COMPONENTS Interpreter QUIET)
if(CLANG_TIDY_EXE AND Python3_Interpreter_FOUND AND (B3DOP_NINJA_EXE OR NOT WIN32))
    add_custom_target(tidy
        COMMAND ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/tools/dev/tidy.py" "${CMAKE_BINARY_DIR}"
            --cmake "${CMAKE_COMMAND}" --clang-tidy "${CLANG_TIDY_EXE}"
            "$<$<BOOL:${B3DOP_NINJA_EXE}>:--ninja=${B3DOP_NINJA_EXE}>"
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR} COMMAND_EXPAND_LISTS VERBATIM)
endif()

# ---------------------------------------------------------------------------
# Core: plain C++ wrapper around Box3D. No Houdini headers in here.
# ---------------------------------------------------------------------------
add_library(b3dop_core STATIC
    src/core/Box3DMath.h
    src/core/Box3DShapes.h
    src/core/Box3DQuadrics.h
    src/core/Box3DJoints.h
    src/core/Box3DGlue.h
    src/core/Box3DMotion.h
    src/core/Box3DBreakRules.h
    src/core/Box3DCompound.h
    src/core/Box3DSideFX.h
    src/core/Box3DSideFX.cpp
    src/core/Box3DRbdObject.h
    src/core/Box3DCpu.h
    src/core/Box3DCpu.cpp
    src/core/Box3DWorld.h
    src/core/Box3DWorld.cpp
    src/core/Box3DWorldShapes.cpp
    src/core/Box3DWorldHulls.cpp
    src/core/Box3DWorldContacts.cpp
    src/core/Box3DWorldTrial.cpp
    src/core/Box3DWorldJoints.cpp
    src/core/Box3DWorldInternal.h
    src/core/Box3DWorldHulls.h
    src/core/Box3DAffectorMath.h
    src/core/Box3DDebug.h
)
# Includes are written from src/ ("core/Box3DWorld.h"), so src/ is the include root.
target_include_directories(b3dop_core PUBLIC src)
# PRIVATE: Box3D's headers/defines stay out of the Houdini plugin's translation
# units. It's a static lib, so CMake still links it into anything using b3dop_core.
target_link_libraries(b3dop_core PRIVATE box3d::box3d)
b3dop_warnings(b3dop_core)
set_target_properties(b3dop_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
# The core's own console output (Box3D asserts and log messages) is compiled in only with the debug
# option; otherwise nothing is ever printed (on Windows that would open a console window).
if(BOX3DDOP_DEBUG)
    target_compile_definitions(b3dop_core PRIVATE BOX3DDOP_DEBUG=1)
endif()

# ---------------------------------------------------------------------------
# Core tests. Each tests/core_<name>.cpp becomes the executable b3dop_core_<name> and a CTest test
# of the same name (run with `ctest --test-dir build`, add -C Release on Visual Studio). A test passes
# when its main() returns 0. Extra arguments are passed to the test as command-line arguments.
# ---------------------------------------------------------------------------
enable_testing()
find_package(Threads REQUIRED)

function(b3dop_add_test name)
    set(target b3dop_core_${name})
    add_executable(${target} tests/core_${name}.cpp)
    target_link_libraries(${target} PRIVATE b3dop_core Threads::Threads)
    b3dop_warnings(${target})
    add_test(NAME ${target} COMMAND ${target} ${ARGN})
endfunction()

# A test whose file is a table of named cases (a kTests list of {"case", function} lines, see
# tests/core_physics.cpp) also gets one CTest test per case, b3dop_core_<name>.<case>, so a failure
# names the area that broke (run one with `ctest -R b3dop_core_physics.hull_cache`). The names are
# read from the table, so adding a case needs no edit here; CMake re-configures when the file changes.
# The whole-file test b3dop_core_<name> stays and still runs every case.
function(b3dop_add_test_cases name)
    set(source "${CMAKE_CURRENT_SOURCE_DIR}/tests/core_${name}.cpp")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${source}")
    file(STRINGS "${source}" case_lines REGEX "^[ \t]*{ *\"[a-z0-9_]+\", *test[A-Za-z0-9_]+ *},")
    if(NOT case_lines)
        message(FATAL_ERROR "No {\"case\", function} lines found in ${source}")
    endif()
    foreach(line IN LISTS case_lines)
        string(REGEX REPLACE "^[ \t]*{ *\"([a-z0-9_]+)\".*" "\\1" case "${line}")
        add_test(NAME b3dop_core_${name}.${case} COMMAND b3dop_core_${name} ${case})
    endforeach()
endfunction()

b3dop_add_test(smoke)
b3dop_add_test(physics)
# The physics cases are in three files; the case list and main are in core_physics.cpp.
target_sources(b3dop_core_physics PRIVATE
    tests/physics_shapes.cpp
    tests/physics_bodies.cpp
    tests/PhysicsCases.h
)
b3dop_add_test_cases(physics)
b3dop_add_test(mesh)
b3dop_add_test(heightfield)
b3dop_add_test(ground)
b3dop_add_test(joints)
b3dop_add_test(sidefx)
b3dop_add_test(glue)
b3dop_add_test(trial)
b3dop_add_test(motion)
b3dop_add_test(compound)
b3dop_add_test(baked_compound)
b3dop_add_test(rbdobject)
b3dop_add_test(threads)
b3dop_add_test(taskrunner)
b3dop_add_test(worlds)
b3dop_add_test(quadrics)
b3dop_add_test(breakrules)

# The Houdini search's version sorting (cmake/HoudiniInstall.cmake), run against fake install folders: it is CMake
# code the core-only CI build never loads otherwise.
add_test(NAME cmake_houdini_install
    COMMAND ${CMAKE_COMMAND} -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
        -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}/houdini_install_test
        -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/cmake/test_houdini_install.cmake)

if(BOX3DDOP_CORE_ONLY)
    return()
endif()

# ---------------------------------------------------------------------------
# Houdini plugin. Which Houdini: -DHoudini_ROOT=<HFS>/toolkit/cmake if given (find_package checks <Package>_ROOT
# on its own, policy CMP0074), else HFS if it is set (Windows: "Houdini Command Line Tools"; Linux:
# source houdini_setup), else -DCMAKE_PREFIX_PATH=<HFS>/toolkit/cmake, else the newest install
# (cmake/HoudiniInstall.cmake). To pick one, pass -DHoudini_ROOT or set HFS.
# ---------------------------------------------------------------------------
# find_package caches Houdini_DIR: forget it when that folder is gone, or when Houdini_ROOT or HFS names another
# install, so the choice above is made again. Only a Houdini_DIR the search itself cached (B3DOP_AUTO_HOUDINI_DIR,
# set after find_package) is forgotten that way: one passed with -DHoudini_DIR is the user's pick and wins.
# A cache from an older CMakeLists.txt (B3DOP_OLD_CACHE, at the top) has a Houdini_DIR the old scripts' search found
# and no B3DOP_AUTO_HOUDINI_DIR: take it as the search's own. After find_package B3DOP_AUTO_HOUDINI_DIR is always
# defined.
# A Houdini_DIR passed with -D keeps CMake's "specified on the command line" help string in the cache (find_package
# leaves it), so it is the user's pick even when it equals the value the search cached. One set in a cache editor
# (cmake-gui, ccmake) keeps find_package's help string, but differs from the value the search cached.
# A Houdini_DIR without HoudiniConfig.cmake (a folder that is gone, or the wrong one passed with -D) is dropped first,
# so it is neither taken as the user's pick nor turns the search off.
# hython (BOX3DDOP_HYTHON, below) is found again when Houdini_DIR changes, so the asset step runs the new install's.
if(Houdini_DIR AND NOT EXISTS "${Houdini_DIR}/HoudiniConfig.cmake")
    message(WARNING "Houdini_DIR (${Houdini_DIR}) has no HoudiniConfig.cmake: ignored, Houdini is looked for again")
    unset(Houdini_DIR CACHE)
endif()
get_property(B3DOP_HOUDINI_DIR_HELP CACHE Houdini_DIR PROPERTY HELPSTRING)
if(B3DOP_HOUDINI_DIR_HELP MATCHES "specified on the command line"
   OR (Houdini_DIR AND B3DOP_AUTO_HOUDINI_DIR AND NOT "${Houdini_DIR}" STREQUAL "${B3DOP_AUTO_HOUDINI_DIR}"))
    set(B3DOP_AUTO_HOUDINI_DIR "" CACHE INTERNAL "The Houdini_DIR the search cached itself")
endif()
if(Houdini_DIR AND NOT DEFINED B3DOP_AUTO_HOUDINI_DIR AND B3DOP_OLD_CACHE)
    set(B3DOP_AUTO_HOUDINI_DIR "${Houdini_DIR}" CACHE INTERNAL "The Houdini_DIR the search cached itself")
endif()
# An HFS that is not an install with the HDK (stale, or another version's runtime only) is ignored, and must
# not reach hconfig, which houdini_configure_target runs and which fails when HFS names another install.
if(DEFINED ENV{HFS} AND NOT EXISTS "$ENV{HFS}/toolkit/cmake")
    unset(ENV{HFS})
endif()
set(B3DOP_HOUDINI_HINTS "")
# Houdini_ROOT (variable, then environment) counts only when it holds HoudiniConfig.cmake (<HFS>/toolkit/cmake), as
# HFS counts only with toolkit/cmake: a stale one must not drop the cached Houdini_DIR or turn the search off.
set(B3DOP_HOUDINI_ROOT "")
foreach(B3DOP_ROOT_CANDIDATE IN ITEMS "${Houdini_ROOT}" "$ENV{Houdini_ROOT}")
    file(TO_CMAKE_PATH "${B3DOP_ROOT_CANDIDATE}" B3DOP_ROOT_CANDIDATE)
    if(NOT B3DOP_HOUDINI_ROOT AND B3DOP_ROOT_CANDIDATE AND EXISTS "${B3DOP_ROOT_CANDIDATE}/HoudiniConfig.cmake")
        set(B3DOP_HOUDINI_ROOT "${B3DOP_ROOT_CANDIDATE}")
    endif()
endforeach()
# The toolkit/cmake folder asked for, in find_package's order: Houdini_ROOT, then HFS.
set(B3DOP_WANTED_CMAKE "")
if(B3DOP_HOUDINI_ROOT)
    set(B3DOP_WANTED_CMAKE "${B3DOP_HOUDINI_ROOT}")
elseif(DEFINED ENV{HFS})
    set(B3DOP_WANTED_CMAKE "$ENV{HFS}/toolkit/cmake")
endif()
if(B3DOP_WANTED_CMAKE AND Houdini_DIR)
    file(TO_CMAKE_PATH "${B3DOP_WANTED_CMAKE}" B3DOP_WANTED_CMAKE)
    # REALPATH, not ABSOLUTE: it expands Windows short names (an HFS of C:\PROGRA~1\...) to the long ones.
    get_filename_component(B3DOP_WANTED_CMAKE "${B3DOP_WANTED_CMAKE}" REALPATH)
    file(TO_CMAKE_PATH "${Houdini_DIR}" B3DOP_CACHED_CMAKE)
    get_filename_component(B3DOP_CACHED_CMAKE "${B3DOP_CACHED_CMAKE}" REALPATH)
    # Windows paths are case-insensitive: a case difference alone must not drop the cache.
    if(WIN32)
        string(TOLOWER "${B3DOP_WANTED_CMAKE}" B3DOP_WANTED_CMAKE)
        string(TOLOWER "${B3DOP_CACHED_CMAKE}" B3DOP_CACHED_CMAKE)
    endif()
    if(NOT B3DOP_CACHED_CMAKE STREQUAL B3DOP_WANTED_CMAKE AND "${Houdini_DIR}" STREQUAL "${B3DOP_AUTO_HOUDINI_DIR}")
        unset(Houdini_DIR CACHE)
    endif()
endif()
if(DEFINED ENV{HFS} AND EXISTS "$ENV{HFS}/toolkit/cmake")
    # Before any CMAKE_PREFIX_PATH given, so HFS wins over a Houdini named there (the order above).
    list(PREPEND CMAKE_PREFIX_PATH "$ENV{HFS}/toolkit/cmake")
elseif(NOT Houdini_DIR AND NOT B3DOP_HOUDINI_ROOT)
    include(cmake/HoudiniInstall.cmake)
    b3dop_find_houdini_install(B3DOP_FOUND_HFS)
    if(B3DOP_FOUND_HFS)
        message(STATUS "Houdini install search found: ${B3DOP_FOUND_HFS}")
        # As a hint, which find_package tries after any CMAKE_PREFIX_PATH given (cache or environment), so a Houdini
        # named there wins and unrelated prefix paths (conda, vcpkg) do not stop the search.
        set(B3DOP_HOUDINI_HINTS HINTS "${B3DOP_FOUND_HFS}/toolkit/cmake")
    elseif(CMAKE_PREFIX_PATH OR DEFINED ENV{CMAKE_PREFIX_PATH})
        # find_package looks there and reports a failure itself.
    else()
        message(FATAL_ERROR "No Houdini install with the HDK (toolkit/cmake) was found. Set HFS (Windows: the "
                            "Houdini Command Line Tools shell; Linux: source houdini_setup) or pass "
                            "-DHoudini_ROOT=<HFS>/toolkit/cmake")
    endif()
endif()
# On Windows Houdini uses $HOME as its preferences folder when it is set, and Git
# Bash / MSYS set it, so a build from there installed into C:/Users/<you>/houdiniX.Y
# instead of Documents/houdiniX.Y, where the Houdini app looks. Drop it for this
# configure unless HOUDINI_USER_PREF_DIR says where the preferences are.
if(WIN32 AND DEFINED ENV{HOME} AND NOT DEFINED ENV{HOUDINI_USER_PREF_DIR})
    unset(ENV{HOME})
endif()
set(B3DOP_HOUDINI_DIR_GIVEN "${Houdini_DIR}")
find_package(Houdini REQUIRED ${B3DOP_HOUDINI_HINTS})
if(NOT B3DOP_HOUDINI_DIR_GIVEN)
    set(B3DOP_AUTO_HOUDINI_DIR "${Houdini_DIR}" CACHE INTERNAL "The Houdini_DIR the search cached itself")
elseif(NOT DEFINED B3DOP_AUTO_HOUDINI_DIR)
    # The user passed -DHoudini_DIR: defined but empty, so the build folder is never taken for an old one above.
    set(B3DOP_AUTO_HOUDINI_DIR "" CACHE INTERNAL "The Houdini_DIR the search cached itself")
endif()
message(STATUS "Houdini: ${Houdini_DIR}")
include(cmake/HoudiniCompiler.cmake)
get_filename_component(B3DOP_HFS_ROOT "${Houdini_DIR}/../.." ABSOLUTE)
# houdini_configure_target runs the install's own tools, which read HFS: make it the install found, whichever way
# that was chosen (the search and a cached Houdini_DIR leave it unset).
set(ENV{HFS} "${B3DOP_HFS_ROOT}")
b3dop_check_houdini_compiler("${B3DOP_HFS_ROOT}")

add_library(Box3DDOP SHARED
    # dop/: the DOP data types (nodes) and their registration
    src/dop/SIM_Box3DWorld.h
    src/dop/SIM_Box3DWorld.cpp
    src/dop/SIM_Box3DData.h
    src/dop/SIM_Box3DData.cpp
    src/dop/SIM_Box3DConRel.h
    src/dop/SIM_Box3DConRel.cpp
    src/dop/SIM_Box3DParms.h
    src/dop/SIM_SolverBox3D.h
    src/dop/SIM_SolverBox3D.cpp
    src/dop/SIM_Box3DRegister.cpp
    # sop/: the SOP the Box3D Solver SOP asset moves its Geometry output with
    src/sop/SOP_Box3DMovePieces.h
    src/sop/SOP_Box3DMovePieces.cpp
    # sync/: Houdini data -> Box3D world, the solver's parts (Box3DSolverInternal.h)
    src/sync/Box3DState.h
    src/sync/Box3DBodyState.h
    src/sync/Box3DJointState.h
    src/sync/Box3DCompoundState.h
    src/sync/Box3DAttribNames.h
    src/sync/Box3DSolverInternal.h
    src/sync/Box3DShapeBuild.cpp
    src/sync/Box3DPointSync.cpp
    src/sync/Box3DPointShapes.cpp
    src/sync/Box3DPointBody.cpp
    src/sync/Box3DAgent.cpp
    src/sync/Box3DWholeObject.cpp
    src/sync/Box3DPostStep.cpp
    src/sync/Box3DWriteBack.cpp
    src/sync/Box3DImpacts.cpp
    src/sync/Box3DSticky.cpp
    src/sync/Box3DPins.cpp
    src/sync/Box3DTouches.cpp
    src/sync/Box3DForces.cpp
    src/sync/Box3DMotion.cpp
    src/sync/Box3DGuide.cpp
    src/sync/Box3DContactExport.cpp
    src/sync/Box3DSourceSync.cpp
    src/sync/Box3DCompoundSync.h
    src/sync/Box3DCompoundInternal.h
    src/sync/Box3DCompoundSync.cpp
    src/sync/Box3DCompoundSplit.cpp
    src/sync/Box3DCompoundSets.cpp
    src/sync/Box3DCompoundPieces.cpp
    src/sync/Box3DJointSync.h
    src/sync/Box3DJointSyncInternal.h
    src/sync/Box3DJointSync.cpp
    src/sync/Box3DJointAnchors.cpp
    src/sync/Box3DJointRead.cpp
    src/sync/Box3DJointNetwork.h
    src/sync/Box3DJointBreak.cpp
    src/sync/Box3DJointThresholds.cpp
    src/sync/Box3DGlueEstimate.cpp
    src/sync/Box3DGlueFilter.cpp
    src/sync/Box3DGlueMaterial.cpp
    src/sync/Box3DAffectors.h
    src/sync/Box3DAffectors.cpp
    src/sync/Box3DPointAffectors.cpp
    src/sync/Box3DHoudiniTasks.h
    src/sync/Box3DHoudiniUtil.h
)
target_link_libraries(Box3DDOP PRIVATE Houdini b3dop_core)
b3dop_warnings(Box3DDOP)
# Precompiled headers: the HDK headers most of the plugin's files include (about 25 each in the
# largest) are compiled once. Only HDK and standard headers: Box3D's stay out of plugin code, and
# UT_DSOVersion.h stays in SIM_Box3DRegister.cpp (it must be included exactly once).
option(BOX3DDOP_PCH "Use precompiled headers for the plugin" ON)
if(BOX3DDOP_PCH)
    target_precompile_headers(Box3DDOP PRIVATE
        <GA/GA_Handle.h>
        <GU/GU_Detail.h>
        <SIM/SIM_Data.h>
        <SIM/SIM_DataUtils.h>
        <SIM/SIM_Geometry.h>
        <SIM/SIM_GeometryCopy.h>
        <SIM/SIM_Object.h>
        <SIM/SIM_ObjectArray.h>
        <SIM/SIM_OptionsUser.h>
        <SIM/SIM_Utils.h>
        <UT/UT_Matrix3.h>
        <UT/UT_Matrix4.h>
        <UT/UT_Quaternion.h>
        <UT/UT_StringHolder.h>
        <UT/UT_Vector3.h>
        <algorithm>
        <cmath>
        <memory>
        <mutex>
        <string>
        <unordered_map>
        <unordered_set>
        <vector>)
endif()
if(BOX3DDOP_DEBUG)
    target_compile_definitions(Box3DDOP PRIVATE BOX3DDOP_DEBUG=1)
endif()

# Output name, and copies the plugin into the houdiniX.Y/dso folder (Documents on
# Windows, the home directory on Linux)
houdini_configure_target(Box3DDOP)

# Node icons: Houdini picks up config/Icons/DOP_<node name>.svg for each node type.
# houdini_configure_target builds the plugin straight into houdiniX.Y/dso, so the
# icons go next to it in houdiniX.Y/config/Icons.
set(BOX3DDOP_NODES box3d_solver box3d_data                       # internal node names
    box3d_weldconrel box3d_sphericalconrel box3d_revoluteconrel box3d_prismaticconrel box3d_distanceconrel
    box3d_motorconrel box3d_parallelconrel box3d_wheelconrel box3d_filterconrel
    box3d_motionlockconrel
    box3d_packedobject)                                          # the asset below
set(BOX3DDOP_ICON_DIR "$<TARGET_FILE_DIR:Box3DDOP>/../config/Icons")
set(BOX3DDOP_ICON_COPIES "")
foreach(node IN LISTS BOX3DDOP_NODES)
    list(APPEND BOX3DDOP_ICON_COPIES
        COMMAND ${CMAKE_COMMAND} -E copy_if_different "${CMAKE_CURRENT_SOURCE_DIR}/images/box3d.svg" "${BOX3DDOP_ICON_DIR}/DOP_${node}.svg")
endforeach()
add_custom_command(TARGET Box3DDOP POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory "${BOX3DDOP_ICON_DIR}"
    ${BOX3DDOP_ICON_COPIES}
    VERBATIM)

# The digital assets, built with hython into houdiniX.Y/otls next to dso/ by tools/assets/make_assets.py (one
# hython session: Box3D Packed Object, Box3D Configure, Box3D Constraint Properties, then the Box3D Solver
# SOP, which contains the Packed Object), then the compiled DOP nodes' help cards into houdiniX.Y/help/nodes/dop
# (tools/assets/make_dop_help.py). All copy parameters from the plugin just built, so they are remade whenever the
# plugin is relinked or any script in tools/assets/ changes. Problems print a warning and never fail the build.
option(BOX3DDOP_MAKE_HDA "Build the Box3D digital assets (Packed Object, Configure, Constraint Properties, Solver SOP) with hython after the plugin" ON)
if(BOX3DDOP_MAKE_HDA)
    # A hython the search cached (B3DOP_AUTO_HYTHON) belongs to the install it was found for: find it again when
    # Houdini_DIR names another, or when that install is unknown (a cache from an older CMakeLists.txt has no
    # B3DOP_HYTHON_HOUDINI_DIR). One the user passed (-DBOX3DDOP_HYTHON: another value than the search's, or any value
    # on the first configure, or in an older cache one outside the bin folder of the install it was configured for) is
    # kept.
    set(B3DOP_HYTHON_GIVEN OFF)
    if(BOX3DDOP_HYTHON AND DEFINED B3DOP_AUTO_HYTHON AND NOT "${BOX3DDOP_HYTHON}" STREQUAL "${B3DOP_AUTO_HYTHON}")
        set(B3DOP_HYTHON_GIVEN ON)
    elseif(BOX3DDOP_HYTHON AND NOT DEFINED B3DOP_HYTHON_HOUDINI_DIR AND NOT B3DOP_OLD_CACHE)
        set(B3DOP_HYTHON_GIVEN ON)
    elseif(BOX3DDOP_HYTHON AND NOT DEFINED B3DOP_HYTHON_HOUDINI_DIR)
        # The older CMakeLists.txt looked for hython only in <its Houdini_DIR>/../../bin.
        get_filename_component(B3DOP_HYTHON_BIN "${BOX3DDOP_HYTHON}" DIRECTORY)
        get_filename_component(B3DOP_HYTHON_BIN "${B3DOP_HYTHON_BIN}" REALPATH)
        get_filename_component(B3DOP_OLD_BIN "${B3DOP_OLD_HOUDINI_DIR}/../../bin" REALPATH)
        if(WIN32)
            string(TOLOWER "${B3DOP_HYTHON_BIN}" B3DOP_HYTHON_BIN)
            string(TOLOWER "${B3DOP_OLD_BIN}" B3DOP_OLD_BIN)
        endif()
        if(NOT B3DOP_HYTHON_BIN STREQUAL B3DOP_OLD_BIN)
            set(B3DOP_HYTHON_GIVEN ON)
        endif()
    endif()
    if(NOT B3DOP_HYTHON_GIVEN AND NOT "${B3DOP_HYTHON_HOUDINI_DIR}" STREQUAL "${Houdini_DIR}")
        unset(BOX3DDOP_HYTHON CACHE)
    endif()
    find_program(BOX3DDOP_HYTHON NAMES hython
        HINTS "${Houdini_DIR}/../../bin" "$ENV{HFS}/bin" NO_DEFAULT_PATH)
    set(B3DOP_HYTHON_HOUDINI_DIR "${Houdini_DIR}" CACHE INTERNAL "The Houdini_DIR BOX3DDOP_HYTHON was found for")
    if(B3DOP_HYTHON_GIVEN)
        set(B3DOP_AUTO_HYTHON "" CACHE INTERNAL "The BOX3DDOP_HYTHON the search cached itself")
    else()
        set(B3DOP_AUTO_HYTHON "${BOX3DDOP_HYTHON}" CACHE INTERNAL "The BOX3DDOP_HYTHON the search cached itself")
    endif()
    if(BOX3DDOP_HYTHON)
        set(BOX3DDOP_OTLS_DIR "$<TARGET_FILE_DIR:Box3DDOP>/../otls")
        set(BOX3DDOP_HDAS box3d_packedobject.hda box3d_configure.hda box3d_constraint_properties.hda
            box3d_solver_sop.hda)
        file(GLOB BOX3DDOP_TOOL_SCRIPTS CONFIGURE_DEPENDS
            "${CMAKE_CURRENT_SOURCE_DIR}/tools/assets/make_*.py" "${CMAKE_CURRENT_SOURCE_DIR}/tools/assets/b3d_*.py")
        # OUTPUT cannot hold generator expressions (the otls folder depends on the Houdini install), so
        # a stamp file in the build folder records that the assets are up to date.
        set(BOX3DDOP_ASSET_STAMP "${CMAKE_BINARY_DIR}/box3d_assets.stamp")
        # hython reads $HOME as its preferences folder on Windows when it is set (Git Bash sets it), so it would look
        # for the plugin in C:/Users/<you>/houdiniX.Y instead of Documents/houdiniX.Y. Whether it is set is known only
        # when the build runs (a folder configured from cmd is built from Git Bash, and configure has unset it above
        # by now), so the step always runs hython without it: with HOUDINI_USER_PREF_DIR set it is not read anyway.
        # HFS is set to the install found above (it need not be in the build's environment: build.sh no longer sets it).
        get_filename_component(BOX3DDOP_HFS_DIR "${Houdini_DIR}/../.." ABSOLUTE)
        set(BOX3DDOP_HYTHON_ENV ${CMAKE_COMMAND} -E env "HFS=${BOX3DDOP_HFS_DIR}")
        if(WIN32)
            list(APPEND BOX3DDOP_HYTHON_ENV --unset=HOME)
        endif()
        add_custom_command(OUTPUT "${BOX3DDOP_ASSET_STAMP}"
            COMMAND ${BOX3DDOP_HYTHON_ENV} "${BOX3DDOP_HYTHON}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/assets/make_assets.py" "${BOX3DDOP_OTLS_DIR}"
            COMMAND ${CMAKE_COMMAND} -E touch "${BOX3DDOP_ASSET_STAMP}"
            DEPENDS Box3DDOP ${BOX3DDOP_TOOL_SCRIPTS}
            COMMENT "Building the Box3D digital assets"
            VERBATIM)
        add_custom_target(Box3DAssets ALL DEPENDS "${BOX3DDOP_ASSET_STAMP}")
    else()
        message(WARNING "hython not found next to the Houdini toolkit: the Box3D digital assets will not "
                        "be built (run hython tools/assets/make_assets.py <otls folder> yourself)")
    endif()
endif()

# ---------------------------------------------------------------------------
# Houdini package. `cmake --build build --target package` (or `cpack -G ZIP` in the build folder)
# makes a zip to extract into houdiniX.Y/packages: Box3D.json plus the Box3D/ folder with
# dso/, config/Icons/, otls/ and help/. The plugin only loads in the Houdini version it was built against,
# so the JSON is enabled for that version only.
# ---------------------------------------------------------------------------
string(REGEX MATCH "^[0-9]+\\.[0-9]+" BOX3DDOP_HOUDINI_VERSION "${Houdini_VERSION}")
if(NOT BOX3DDOP_HOUDINI_VERSION)
    message(WARNING "Houdini version unknown: the package JSON will not be limited to one version")
    set(BOX3DDOP_HOUDINI_VERSION "unknown")
    set(BOX3DDOP_PKG_ENABLE "true")
else()
    set(BOX3DDOP_PKG_ENABLE "\"houdini_version == '${BOX3DDOP_HOUDINI_VERSION}'\"")
endif()
configure_file(package/Box3D.json.in "${CMAKE_BINARY_DIR}/package/Box3D.json" @ONLY)

install(TARGETS Box3DDOP RUNTIME DESTINATION Box3D/dso LIBRARY DESTINATION Box3D/dso)
foreach(node IN LISTS BOX3DDOP_NODES)
    install(FILES images/box3d.svg DESTINATION Box3D/config/Icons RENAME DOP_${node}.svg)
endforeach()
install(FILES "${CMAKE_BINARY_DIR}/package/Box3D.json" DESTINATION .)
if(BOX3DDOP_MAKE_HDA AND BOX3DDOP_HYTHON)
    # The assets the build step made (absent if one failed: OPTIONAL).
    foreach(hda IN LISTS BOX3DDOP_HDAS)
        install(FILES "${BOX3DDOP_OTLS_DIR}/${hda}" DESTINATION Box3D/otls OPTIONAL)
    endforeach()
    # The compiled DOP nodes' help cards (the Packed Object is an asset: its help is inside it).
    foreach(node IN LISTS BOX3DDOP_NODES)
        if(NOT node STREQUAL "box3d_packedobject")
            install(FILES "${BOX3DDOP_OTLS_DIR}/../help/nodes/dop/${node}.txt" DESTINATION Box3D/help/nodes/dop
                    OPTIONAL)
        endif()
    endforeach()
endif()

set(CPACK_GENERATOR ZIP)
set(CPACK_INCLUDE_TOPLEVEL_DIRECTORY OFF)
set(CPACK_PACKAGE_FILE_NAME "Box3D-Houdini-${BOX3DDOP_HOUDINI_VERSION}-${CMAKE_SYSTEM_NAME}")
include(CPack)
