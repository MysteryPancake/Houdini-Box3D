cmake_minimum_required(VERSION 3.22)
project(Box3DDOP LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Every configure of this file caches B3DOP_CACHE_MARK, and every saved cache has CMAKE_CACHEFILE_DIR: a saved cache
# without the mark was written by an older CMakeLists.txt (read by cmake/HoudiniFind.cmake).
# B3DOP_OLD_HOUDINI_DIR is its Houdini_DIR as saved, before the Houdini section changes it (read by cmake/Assets.cmake).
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

include(cmake/CodeQuality.cmake) # format, format-check and tidy targets

# ---------------------------------------------------------------------------
# Core: plain C++ wrapper around Box3D. No Houdini headers in here.
# ---------------------------------------------------------------------------
add_library(b3dop_core STATIC
    src/core/Box3DMath.h
    src/core/Box3DShapes.h
    src/core/Box3DQuadrics.h
    src/core/Box3DJoints.h
    src/core/Box3DGlue.h
    src/core/Box3DMotionMath.h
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

include(cmake/CoreTests.cmake)

if(BOX3DDOP_CORE_ONLY)
    return()
endif()

include(cmake/HoudiniFind.cmake) # which Houdini, and the compiler check

# ---------------------------------------------------------------------------
# Houdini plugin.
# ---------------------------------------------------------------------------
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
    # solver/: Houdini data -> Box3D world and the step, the solver's parts (each with a header of what it shares).
    # Joints and glued groups (compounds) have folders of their own.
    src/solver/Box3DState.h
    src/solver/Box3DStepOptions.h
    src/solver/Box3DMemory.h
    src/solver/Box3DBodyState.h
    src/solver/Box3DGlueState.h
    src/solver/Box3DImpactState.h
    src/solver/Box3DMotionState.h
    src/solver/Box3DPinState.h
    src/solver/Box3DShapeExportState.h
    src/solver/Box3DSourceState.h
    src/solver/Box3DStickyState.h
    src/solver/Box3DTouchState.h
    src/solver/joints/Box3DJointState.h
    src/solver/compound/Box3DCompoundState.h
    src/solver/Box3DAttribNames.h
    src/solver/Box3DSparsePoints.h
    src/solver/Box3DSolverInternal.h
    src/solver/Box3DShapeBuild.h
    src/solver/Box3DPointSync.h
    src/solver/Box3DPointShapes.h
    src/solver/Box3DPointBody.h
    src/solver/Box3DAgent.h
    src/solver/Box3DWholeObject.h
    src/solver/Box3DPostStep.h
    src/solver/Box3DPointWrite.h
    src/solver/Box3DImpacts.h
    src/solver/Box3DTouches.h
    src/solver/Box3DPieceNames.h
    src/solver/Box3DSticky.h
    src/solver/Box3DPins.h
    src/solver/Box3DDiagnostics.h
    src/solver/Box3DForces.h
    src/solver/Box3DMotion.h
    src/solver/Box3DGuide.h
    src/solver/Box3DContactExport.h
    src/solver/Box3DSourceSync.h
    src/solver/Box3DShapeBuild.cpp
    src/solver/Box3DPointSync.cpp
    src/solver/Box3DPointShapes.cpp
    src/solver/Box3DPointBody.cpp
    src/solver/Box3DAgent.cpp
    src/solver/Box3DWholeObject.cpp
    src/solver/Box3DPostStep.cpp
    src/solver/Box3DWriteBack.cpp
    src/solver/Box3DImpacts.cpp
    src/solver/Box3DPieceNames.cpp
    src/solver/Box3DSticky.cpp
    src/solver/Box3DPins.cpp
    src/solver/Box3DDiagnostics.cpp
    src/solver/Box3DTouches.cpp
    src/solver/Box3DForces.cpp
    src/solver/Box3DMotion.cpp
    src/solver/Box3DGuide.cpp
    src/solver/Box3DContactExport.cpp
    src/solver/Box3DSourceSync.cpp
    src/solver/compound/Box3DCompoundSync.h
    src/solver/compound/Box3DCompoundInternal.h
    src/solver/compound/Box3DCompoundSync.cpp
    src/solver/compound/Box3DCompoundJoints.cpp
    src/solver/compound/Box3DCompoundPieces.cpp
    src/solver/joints/Box3DJointSync.h
    src/solver/joints/Box3DJointSyncInternal.h
    src/solver/joints/Box3DJointSync.cpp
    src/solver/joints/Box3DJointAnchors.cpp
    src/solver/joints/Box3DJointRead.cpp
    src/solver/joints/Box3DJointNetwork.h
    src/solver/joints/Box3DJointNetwork.cpp
    src/solver/joints/Box3DJointBreak.cpp
    src/solver/joints/Box3DJointThresholds.cpp
    src/solver/Box3DGlueEstimate.cpp
    src/solver/Box3DGlueFilter.cpp
    src/solver/Box3DAffectors.h
    src/solver/Box3DAffectors.cpp
    src/solver/Box3DPointAffectors.cpp
    src/solver/Box3DHoudiniTasks.h
    src/solver/Box3DHoudiniUtil.h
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
        COMMAND ${CMAKE_COMMAND} -E copy_if_different "${CMAKE_CURRENT_SOURCE_DIR}/package/box3d.svg" "${BOX3DDOP_ICON_DIR}/DOP_${node}.svg")
endforeach()
add_custom_command(TARGET Box3DDOP POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory "${BOX3DDOP_ICON_DIR}"
    ${BOX3DDOP_ICON_COPIES}
    VERBATIM)

include(cmake/Assets.cmake) # the digital assets and help cards, built with hython
include(cmake/Packaging.cmake) # install rules and the package zip
