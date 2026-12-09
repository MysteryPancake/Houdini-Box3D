# Finds a Houdini install that has the HDK when HFS is not set.
#
#   b3dop_find_houdini_install(<out var>)
#
# Sets <out var> to the install's folder (the one with toolkit/cmake in it), or to "" when there is none.
# Windows: the registry's active version, else the newest of the installs in the registry and in
# Program Files\Side Effects Software.
# Linux: the newest /opt/hfs*. macOS: the newest Houdini in /Applications/Houdini.
# This is the only search: the test scripts (tools/find_houdini.bat, tools/dev/b3d.py) read the install it chose from
# Houdini_DIR in build/CMakeCache.txt.

# The newest of the candidate folders that has toolkit/cmake, or "" when none does. Compares the version in each path
# (not the whole path, whose drive or folder would decide first) as numbers, so 22.0.1000 is newer than 22.0.479.
# Split out so tests/cmake/test_houdini_install.cmake can run it against fake folders.
function(b3dop_pick_houdini_install out_var)
    # Drop a trailing slash, then duplicates (compared without case on Windows, where paths ignore it).
    set(found "")
    set(seen "")
    foreach(candidate IN LISTS ARGN)
        string(REGEX REPLACE "/$" "" candidate "${candidate}")
        set(same "${candidate}")
        if(WIN32)
            string(TOLOWER "${same}" same)
        endif()
        if(NOT same IN_LIST seen)
            list(APPEND seen "${same}")
            list(APPEND found "${candidate}")
        endif()
    endforeach()
    # VERSION_GREATER, not a sort on a "<version>|<path>" key: 22.0 counts as 22.0.0, below 22.0.508, so an
    # /opt/hfs22.0 symlink does not beat the newest numbered build.
    set(best "")
    set(best_version "")
    foreach(candidate IN LISTS found)
        if(NOT EXISTS "${candidate}/toolkit/cmake")
            continue()
        endif()
        set(version "0")
        # The version in the install's own folder name only, never in a folder above it: the last folder, or on macOS
        # the Houdini<version> folder above Frameworks/Houdini.framework/Versions/<x.y>/Resources. Its last x.y.z,
        # else its last x.y (/opt/hfs22.0), so such a folder still sorts by its version.
        string(REGEX REPLACE "/Frameworks/Houdini\\.framework/Versions/[^/]+/Resources$" "" own_name "${candidate}")
        get_filename_component(own_name "${own_name}" NAME)
        string(REGEX MATCHALL "[0-9]+\\.[0-9]+\\.[0-9]+" versions "${own_name}")
        if(NOT versions)
            string(REGEX MATCHALL "[0-9]+\\.[0-9]+" versions "${own_name}")
        endif()
        if(versions)
            list(GET versions -1 version)
        endif()
        if(best STREQUAL "" OR version VERSION_GREATER best_version)
            set(best "${candidate}")
            set(best_version "${version}")
        endif()
    endforeach()
    set(${out_var} "${best}" PARENT_SCOPE)
endfunction()

# The install folders in the text `reg query HKLM\SOFTWARE\Side Effects Software\Houdini` prints: one value per line,
# "<version>    REG_SZ    <folder>", as CMake paths without a trailing slash. Split out for the test.
function(b3dop_parse_registry_installs out_var text)
    set(installs "")
    # Backslashes first: a value ending in one (the installer writes "...\Houdini 22.0.508\") would escape the ";"
    # of the list MATCHALL builds and merge two values into one.
    string(REPLACE "\\" "/" text "${text}")
    string(REGEX MATCHALL "[0-9][0-9.]*[ \t]+REG_SZ[ \t]+[^\r\n]+" reg_values "${text}")
    foreach(reg_value IN LISTS reg_values)
        string(REGEX REPLACE "^[0-9.]+[ \t]+REG_SZ[ \t]+" "" install_path "${reg_value}")
        string(STRIP "${install_path}" install_path)
        string(REGEX REPLACE "/$" "" install_path "${install_path}")
        list(APPEND installs "${install_path}")
    endforeach()
    set(${out_var} "${installs}" PARENT_SCOPE)
endfunction()

function(b3dop_find_houdini_install out_var)
    set(found "")

    if(WIN32)
        # The active version first, as tools/find_houdini.bat does: ActiveVersion under HKLM\SOFTWARE\Side Effects
        # Software, and that version's folder as InstallPath under ...\Houdini <version>.
        execute_process(
            COMMAND reg query "HKLM\\SOFTWARE\\Side Effects Software" /v ActiveVersion
            OUTPUT_VARIABLE active_out ERROR_QUIET RESULT_VARIABLE active_result)
        if(active_result EQUAL 0 AND active_out MATCHES "ActiveVersion[ \t]+REG_SZ[ \t]+([^\r\n]+)")
            string(STRIP "${CMAKE_MATCH_1}" active_version)
            execute_process(
                COMMAND reg query "HKLM\\SOFTWARE\\Side Effects Software\\Houdini ${active_version}" /v InstallPath
                OUTPUT_VARIABLE active_path_out ERROR_QUIET RESULT_VARIABLE active_path_result)
            if(active_path_result EQUAL 0 AND active_path_out MATCHES "InstallPath[ \t]+REG_SZ[ \t]+([^\r\n]+)")
                string(STRIP "${CMAKE_MATCH_1}" active_path)
                file(TO_CMAKE_PATH "${active_path}" active_path)
                string(REGEX REPLACE "/$" "" active_path "${active_path}")
                if(EXISTS "${active_path}/toolkit/cmake")
                    set(${out_var} "${active_path}" PARENT_SCOPE)
                    return()
                endif()
            endif()
        endif()
        # The installer records every version's folder as a value (22.0.0.508 = C:\...\Houdini 22.0.508\)
        # under HKLM\SOFTWARE\Side Effects Software\Houdini, wherever it was installed.
        execute_process(
            COMMAND reg query "HKLM\\SOFTWARE\\Side Effects Software\\Houdini"
            OUTPUT_VARIABLE reg_out ERROR_QUIET RESULT_VARIABLE reg_result)
        if(reg_result EQUAL 0)
            b3dop_parse_registry_installs(reg_installs "${reg_out}")
            list(APPEND found ${reg_installs})
        endif()
        file(TO_CMAKE_PATH "$ENV{ProgramFiles}" program_files)
        file(GLOB folders "${program_files}/Side Effects Software/Houdini *")
        list(APPEND found ${folders})
    elseif(APPLE)
        file(GLOB found
            "/Applications/Houdini/Houdini*/Frameworks/Houdini.framework/Versions/*/Resources")
    else()
        file(GLOB found "/opt/hfs*")
    endif()

    b3dop_pick_houdini_install(picked ${found})
    set(${out_var} "${picked}" PARENT_SCOPE)
endfunction()
