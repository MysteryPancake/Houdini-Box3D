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
