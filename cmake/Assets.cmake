# The digital assets, built with hython into houdiniX.Y/otls next to dso/ by tools/assets/make_assets.py (one
# hython session: Box3D Packed Object, Box3D Configure, Box3D Constraint Properties, then the Box3D Solver
# SOP, which contains the Packed Object), then the compiled DOP nodes' help cards into houdiniX.Y/help/nodes/dop
# (tools/assets/make_dop_help.py). All copy parameters from the plugin just built, so they are remade whenever the
# plugin is relinked or any script in tools/assets/ changes. One that cannot be made fails the build, after the plugin
# is built and installed. -DBOX3DDOP_MAKE_HDA=OFF builds the plugin without them.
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
        # when the build runs (a folder configured from cmd is built from Git Bash, and configure has unset it in
        # HoudiniFind.cmake by now), so the step always runs hython without it: with HOUDINI_USER_PREF_DIR set it is not
        # read anyway.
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
