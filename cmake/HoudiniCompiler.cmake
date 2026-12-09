# Checks the C++ compiler against the range the Houdini install was built for.
#
#   b3dop_check_houdini_compiler(<HFS folder>)
#
# Runs `hcustom --output_compiler_range` from the install, which prints
#   Minimum Allowed Compiler Version = 19.00
#   Maximum Allowed Compiler Version = 19.59
# and compares both with CMAKE_CXX_COMPILER_VERSION (major.minor). On MSVC a major version outside the range stops
# the configure (a wrong toolset fails late: link errors, a crash at load), while a minor version outside it only
# warns (the toolsets of one major version are binary compatible). On gcc any difference warns, as the README only
# asks for the same gcc "ideally". Only MSVC and GNU are checked: the range names
# those toolchains, and another compiler's version (clang-cl, clang, Apple clang) says nothing about it.
# BOX3DDOP_SKIP_COMPILER_CHECK turns the check off. When hcustom is missing or its output does not parse, nothing
# is checked.

option(BOX3DDOP_SKIP_COMPILER_CHECK "Do not check the compiler against the range Houdini reports" OFF)

function(b3dop_check_houdini_compiler hfs)
    if(BOX3DDOP_SKIP_COMPILER_CHECK)
        return()
    endif()
    if(NOT CMAKE_CXX_COMPILER_ID STREQUAL "MSVC" AND NOT CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
        message(STATUS "Compiler check skipped: ${CMAKE_CXX_COMPILER_ID} is not the MSVC or GNU toolchain Houdini names")
        return()
    endif()

    set(hcustom "${hfs}/bin/hcustom${CMAKE_EXECUTABLE_SUFFIX}")
    if(NOT EXISTS "${hcustom}")
        message(STATUS "Compiler check skipped: no hcustom in ${hfs}/bin")
        return()
    endif()

    execute_process(
        COMMAND ${CMAKE_COMMAND} -E env "HFS=${hfs}" "${hcustom}" --output_compiler_range
        OUTPUT_VARIABLE range_out ERROR_VARIABLE range_err RESULT_VARIABLE range_result)
    if(NOT range_result EQUAL 0
       OR NOT "${range_out}${range_err}" MATCHES "Minimum Allowed Compiler Version[ \t]*=[ \t]*([0-9]+\\.[0-9]+)")
        message(STATUS "Compiler check skipped: could not read the range from hcustom")
        return()
    endif()
    set(range_min "${CMAKE_MATCH_1}")
    if(NOT "${range_out}${range_err}" MATCHES "Maximum Allowed Compiler Version[ \t]*=[ \t]*([0-9]+\\.[0-9]+)")
        message(STATUS "Compiler check skipped: could not read the range from hcustom")
        return()
    endif()
    set(range_max "${CMAKE_MATCH_1}")

    # Compare major.minor only: a max of 19.59 allows every 19.59.x.
    string(REGEX MATCH "^[0-9]+\\.[0-9]+" compiler_version "${CMAKE_CXX_COMPILER_VERSION}")
    if(NOT compiler_version)
        message(STATUS "Compiler check skipped: unknown compiler version '${CMAKE_CXX_COMPILER_VERSION}'")
        return()
    endif()

    string(REGEX REPLACE "\\..*$" "" compiler_major "${compiler_version}")
    string(REGEX REPLACE "\\..*$" "" range_min_major "${range_min}")
    string(REGEX REPLACE "\\..*$" "" range_max_major "${range_max}")

    if(compiler_version VERSION_LESS range_min OR compiler_version VERSION_GREATER range_max)
        set(text "The C++ compiler (${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}, ${CMAKE_CXX_COMPILER}) "
                 "is outside the range this Houdini was built for: ${range_min} to ${range_max} "
                 "(hcustom --output_compiler_range in ${hfs}/bin). ")
        if(MSVC AND (compiler_major LESS range_min_major OR compiler_major GREATER range_max_major))
            string(APPEND text "Install the Visual Studio version Houdini's HDK page names, then configure a new "
                               "build folder with that generator (build.bat uses \"Visual Studio 17 2022\" for a new "
                               "build/). Pass -DBOX3DDOP_SKIP_COMPILER_CHECK=ON to build anyway.")
            message(FATAL_ERROR ${text})
        elseif(MSVC)
            string(APPEND text "The major version matches, so the build goes on; pass -DBOX3DDOP_SKIP_COMPILER_CHECK=ON "
                               "to silence this.")
            message(WARNING ${text})
        else()
            string(APPEND text "Use the compiler version in your Houdini download (CMAKE_CXX_COMPILER, or CXX in the "
                               "environment), or pass -DBOX3DDOP_SKIP_COMPILER_CHECK=ON to silence this.")
            message(WARNING ${text})
        endif()
    else()
        message(STATUS "Compiler ${CMAKE_CXX_COMPILER_ID} ${compiler_version} is in Houdini's range "
                       "${range_min} to ${range_max}")
    endif()
endfunction()
