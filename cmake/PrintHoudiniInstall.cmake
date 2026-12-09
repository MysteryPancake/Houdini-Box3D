# Prints the install cmake/HoudiniInstall.cmake finds, for the test launchers (tools/dev/b3d.py,
# tools/find_houdini.bat) when there is no build folder to read it from. Run as
#   cmake -P cmake/PrintHoudiniInstall.cmake
# It prints one line, "-- HFS=<folder>", with an empty folder when there is none.

# The project's policies (IN_LIST needs CMP0057): a -P script without this gets CMake 3.x's OLD defaults.
cmake_minimum_required(VERSION 3.22)
include("${CMAKE_CURRENT_LIST_DIR}/HoudiniInstall.cmake")
b3dop_find_houdini_install(found)
message(STATUS "HFS=${found}")
