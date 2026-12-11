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
    tests/core_physics_shapes.cpp
    tests/core_physics_bodies.cpp
    tests/PhysicsCases.h
)
b3dop_add_test_cases(physics)
b3dop_add_test(mesh)
b3dop_add_test(heightfield)
b3dop_add_test(ground)
b3dop_add_test(joints)
b3dop_add_test(sidefx)
b3dop_add_test(glue)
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
