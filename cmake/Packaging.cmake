# ---------------------------------------------------------------------------
# Houdini package. `cmake --build build --target package` (or `cpack -G ZIP` in the build folder)
# makes a zip to extract into houdiniX.Y/packages: Box3D.json plus the Box3D/ folder with
# dso/, config/Icons/, otls/ and help/. The plugin only loads in the Houdini version it was built against,
# so the JSON is enabled for that version only.
# Include after cmake/Assets.cmake: reads its BOX3DDOP_HDAS and BOX3DDOP_OTLS_DIR, and BOX3DDOP_NODES from
# CMakeLists.txt.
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
    install(FILES package/box3d.svg DESTINATION Box3D/config/Icons RENAME DOP_${node}.svg)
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
