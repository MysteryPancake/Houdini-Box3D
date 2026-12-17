# ---------------------------------------------------------------------------
# Which Houdini: -DHoudini_ROOT=<HFS>/toolkit/cmake if given (find_package checks <Package>_ROOT
# on its own, policy CMP0074), else HFS if it is set (Windows: "Houdini Command Line Tools"; Linux:
# source houdini_setup), else -DCMAKE_PREFIX_PATH=<HFS>/toolkit/cmake, else the newest install
# (cmake/HoudiniInstall.cmake). To pick one, pass -DHoudini_ROOT or set HFS.
# ---------------------------------------------------------------------------
# find_package caches Houdini_DIR: forget it when that folder is gone, or when Houdini_ROOT or HFS names another
# install, so the choice above is made again. Only a Houdini_DIR the search itself cached (B3DOP_AUTO_HOUDINI_DIR,
# set after find_package) is forgotten that way: one passed with -DHoudini_DIR is the user's pick and wins.
# A cache from an older CMakeLists.txt (B3DOP_OLD_CACHE, top of CMakeLists.txt) has a Houdini_DIR the old scripts'
# search found and no B3DOP_AUTO_HOUDINI_DIR: take it as the search's own. After find_package B3DOP_AUTO_HOUDINI_DIR
# is always defined.
# A Houdini_DIR passed with -D keeps CMake's "specified on the command line" help string in the cache (find_package
# leaves it), so it is the user's pick even when it equals the value the search cached. One set in a cache editor
# (cmake-gui, ccmake) keeps find_package's help string, but differs from the value the search cached.
# A Houdini_DIR without HoudiniConfig.cmake (a folder that is gone, or the wrong one passed with -D) is dropped first,
# so it is neither taken as the user's pick nor turns the search off. Dropping the search's own cached one (an upgrade
# removed that install) is a STATUS; dropping a -D pick warns, as another install will be used instead.
# hython (BOX3DDOP_HYTHON, cmake/Assets.cmake) is found again when Houdini_DIR changes, so the asset step runs the
# new install's.
get_property(B3DOP_HOUDINI_DIR_HELP CACHE Houdini_DIR PROPERTY HELPSTRING)
set(B3DOP_HOUDINI_DIR_EXPLICIT OFF)
if(B3DOP_HOUDINI_DIR_HELP MATCHES "specified on the command line"
   OR (DEFINED B3DOP_AUTO_HOUDINI_DIR AND Houdini_DIR AND NOT "${Houdini_DIR}" STREQUAL "${B3DOP_AUTO_HOUDINI_DIR}"))
    set(B3DOP_HOUDINI_DIR_EXPLICIT ON)
endif()
if(Houdini_DIR AND NOT EXISTS "${Houdini_DIR}/HoudiniConfig.cmake")
    if(B3DOP_HOUDINI_DIR_EXPLICIT)
        message(WARNING "Houdini_DIR (${Houdini_DIR}) has no HoudiniConfig.cmake: ignored, Houdini is looked for again")
    else()
        message(STATUS "Houdini_DIR (${Houdini_DIR}) has no HoudiniConfig.cmake: ignored, Houdini is looked for again")
    endif()
    unset(Houdini_DIR CACHE)
endif()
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
