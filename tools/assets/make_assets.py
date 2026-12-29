"""Builds the Box3D digital assets in one hython session.

    hython tools/assets/make_assets.py <otls folder>

Writes box3d_packedobject.hda, box3d_configure.hda, box3d_constraint_properties.hda and
box3d_solver_sop.hda into the folder, in that order (the Solver SOP contains the Packed Object, so it
comes last), then the plugin's DOP nodes' help cards into help/ beside the folder (make_dop_help.py).
One process, so Houdini starts and checks out its license once. The build runs this (cmake/Assets.cmake, BOX3DDOP_MAKE_HDA) whenever the
plugin or any script in tools/assets/ changes.

Every asset is tried even when an earlier one fails. If any could not be built the script lists them and exits 1,
which fails the build. The builders raise b3d_hda.AssetError for anything missing or wrong in an asset. Each is built and
checked (on a fresh instance) in a temporary folder and only then replaces the file in the otls folder, so one that fails
leaves the file already there (b3d_hda.install_checked).
"""

import os
import sys
import traceback

# No __pycache__ next to the scripts (they are imported from this folder).
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

PACKED = "box3d_packedobject.hda"
CONFIGURE = "box3d_configure.hda"
CONSTRAINT_PROPERTIES = "box3d_constraint_properties.hda"
SOLVER_SOP = "box3d_solver_sop.hda"


def run(failed, label, fn, *args):
    """fn(*args), with `label` added to the list `failed` if it raises, so the other assets are still built."""
    try:
        fn(*args)
    except Exception as err:  # noqa: BLE001 - reported here, and main() exits 1
        failed.append(label)
        print(f"make_assets: ERROR: {label} not built: {err}\n" + traceback.format_exc())


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        return 0
    import make_configure_sop
    import make_dop_help
    import make_constraint_properties_sop
    import make_packed_object
    import make_solver_sop

    out = sys.argv[1]
    os.makedirs(out, exist_ok=True)
    packed = os.path.join(out, PACKED)
    failed = []
    run(failed, "Box3D Packed Object", make_packed_object.build, packed)
    run(failed, "Box3D Configure", make_configure_sop.build, os.path.join(out, CONFIGURE))
    run(failed, "Box3D Constraint Properties", make_constraint_properties_sop.build,
        os.path.join(out, CONSTRAINT_PROPERTIES))
    run(failed, "Box3D Solver SOP", make_solver_sop.build, os.path.join(out, SOLVER_SOP), packed)
    # The compiled DOP nodes' help cards, in help/ next to otls/ (on HOUDINI_PATH there too).
    run(failed, "DOP help", make_dop_help.build, os.path.join(os.path.dirname(os.path.abspath(out)), "help"))
    if failed:
        print(f"make_assets: ERROR: not built: {', '.join(failed)}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
