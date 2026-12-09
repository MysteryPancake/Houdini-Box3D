# Tests b3dop_pick_houdini_install (cmake/HoudiniInstall.cmake) against fake install folders, so the version
# sorting is covered where CI has no Houdini. Run by CTest as
#   cmake -DSOURCE_DIR=<repo> -DWORK_DIR=<scratch folder> -P tests/cmake/test_houdini_install.cmake
# The platform searches (registry, /opt/hfs*, /Applications) need a real machine and are not covered.

# The project's policies (IN_LIST needs CMP0057): a -P script without this gets CMake 3.x's OLD defaults.
cmake_minimum_required(VERSION 3.22)
# Without WORK_DIR the fake installs would land at the root of the drive.
if(NOT SOURCE_DIR OR NOT WORK_DIR)
    message(FATAL_ERROR "Run as: cmake -DSOURCE_DIR=<repo> -DWORK_DIR=<scratch folder> -P ${CMAKE_SCRIPT_MODE_FILE}")
endif()
include("${SOURCE_DIR}/cmake/HoudiniInstall.cmake")

file(REMOVE_RECURSE "${WORK_DIR}")

# A fake install: <root>/<name>, with toolkit/cmake in it when has_hdk is true.
function(make_install out_var name has_hdk)
    set(dir "${WORK_DIR}/${name}")
    file(MAKE_DIRECTORY "${dir}/bin")
    if(has_hdk)
        file(MAKE_DIRECTORY "${dir}/toolkit/cmake")
    endif()
    set(${out_var} "${dir}" PARENT_SCOPE)
endfunction()

function(expect_pick label expected)
    b3dop_pick_houdini_install(picked ${ARGN})
    if(NOT picked STREQUAL expected)
        message(FATAL_ERROR "${label}: expected '${expected}', got '${picked}'")
    endif()
    message(STATUS "ok: ${label}")
endfunction()

make_install(a "disk_a/Houdini 22.0.479" TRUE)
make_install(b "disk_a/Houdini 22.0.1000" TRUE)
make_install(c "disk_b/Houdini 21.0.100" TRUE)
make_install(d "disk_c/Houdini 22.5.1" FALSE)
make_install(e "disk_c/Houdini 20.5.654" TRUE)
make_install(f "disk_a/Houdini" TRUE)

expect_pick("natural order: 22.0.1000 after 22.0.479" "${b}" "${a}" "${b}")
expect_pick("order of the list does not matter" "${b}" "${b}" "${a}")
expect_pick("version decides, not the folder" "${a}" "${c}" "${a}")
expect_pick("minor 5 against major 21" "${c}" "${e}" "${c}")
expect_pick("newest without toolkit/cmake is skipped" "${a}" "${d}" "${c}" "${a}")
expect_pick("trailing slash is dropped" "${b}" "${a}/" "${b}/")
expect_pick("duplicates are fine" "${a}" "${a}" "${a}")
expect_pick("only installs without the HDK" "" "${d}")
expect_pick("no candidates" "")
# A version-like folder above the install must not decide: only the install's own (last) version counts.
make_install(g "apps_v2.1.0/Houdini 22.0.508" TRUE)
make_install(h "apps_v2.1.0/Houdini 21.0.100" TRUE)
expect_pick("a version-like parent folder does not decide" "${g}" "${h}" "${g}")

# Duplicates that differ by a trailing slash are merged; on Windows, by case too.
expect_pick("a trailing slash does not make a duplicate" "${a}" "${a}" "${a}/")

# The registry parsing, on canned `reg query` output (LF and CRLF): value lines are taken, the key line and subkeys
# are not, a path with spaces and a trailing backslash comes out as a CMake path.
set(canned [=[
HKEY_LOCAL_MACHINE\SOFTWARE\Side Effects Software\Houdini
    22.0.0.508    REG_SZ    C:\Program Files\Side Effects Software\Houdini 22.0.508\
    21.0.440    REG_SZ    D:\Apps\Houdini 21.0.440

HKEY_LOCAL_MACHINE\SOFTWARE\Side Effects Software\Houdini\Extra
]=])
set(want "C:/Program Files/Side Effects Software/Houdini 22.0.508;D:/Apps/Houdini 21.0.440")
b3dop_parse_registry_installs(parsed "${canned}")
if(NOT parsed STREQUAL want)
    message(FATAL_ERROR "registry parsing (LF): expected '${want}', got '${parsed}'")
endif()
string(REPLACE "\n" "\r\n" canned_crlf "${canned}")
b3dop_parse_registry_installs(parsed "${canned_crlf}")
if(NOT parsed STREQUAL want)
    message(FATAL_ERROR "registry parsing (CRLF): expected '${want}', got '${parsed}'")
endif()
b3dop_parse_registry_installs(parsed "")
if(NOT parsed STREQUAL "")
    message(FATAL_ERROR "registry parsing (empty): expected nothing, got '${parsed}'")
endif()
message(STATUS "ok: registry parsing")

# Only the install's own folder name gives a version, so these hold wherever WORK_DIR is.
expect_pick("a folder without a version sorts last" "${e}" "${f}" "${e}")
expect_pick("a folder without a version is still found" "${f}" "${f}")
make_install(l "apps_22.0/Houdini" TRUE)
expect_pick("a folder without a version does not take its parent's" "${e}" "${l}" "${e}")
# A two-part version (/opt/hfs22.0) sorts by that version, not as a folder without one.
make_install(i "disk_d/hfs22.0" TRUE)
make_install(j "disk_d/hfs21.0.440" TRUE)
expect_pick("a two-part version sorts by its version" "${i}" "${j}" "${i}")
# The /opt/hfs22.0 symlink against a numbered build of the same version: the numbered build is newer.
make_install(k "disk_d/hfs22.0.508" TRUE)
expect_pick("a two-part version is older than x.y.z of it" "${k}" "${i}" "${k}")
expect_pick("a two-part version is older than x.y.z of it, either order" "${k}" "${k}" "${i}")
# macOS: the version is the Houdini<version> folder's, above Frameworks/.../Versions/<x.y>/Resources.
make_install(m "Applications/Houdini/Houdini22.0.508/Frameworks/Houdini.framework/Versions/22.0/Resources" TRUE)
make_install(n "Applications/Houdini/Houdini22.0.600/Frameworks/Houdini.framework/Versions/22.0/Resources" TRUE)
expect_pick("macOS: the Houdini<version> folder decides" "${n}" "${m}" "${n}")
expect_pick("macOS: the Houdini<version> folder decides, either order" "${n}" "${n}" "${m}")
