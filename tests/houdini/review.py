"""Makes a test's saved scene easy to inspect by hand (run_tests.py calls tidy_for_review just before
saving examples/tests/<test>.hip):

* every network is laid out (as pressing L in the network editor), so no nodes overlap;
* geometry objects that only feed a simulation are hidden, so the viewport shows the simulations,
  and the visible objects (DOP networks, and geometry that reads a simulation back, such as a DOP
  Import) are spaced out left to right along +X so they do not overlap; an object whose simulation reads its
  own transform (SideFX's crowd examples) stays put and a *_view object merging what it shows moves instead;
  a scene with no simulation at /obj shows the objects nothing else reads (the test's output) instead;
* a sticky note at /obj says what the test checks and expects (its docstring), what this run gave,
  and which network is which; each DOP network gets a short note saying where it sits;
* every solver draws its collision shapes (show_collision_shapes), so a piece whose collider is not its
  geometry (a sphere fitted to a box) shows what it collides as.

Only object-level translations change, and a DOP network moves all of its objects alike, so the
simulations behave the same. Nothing here may change a result: run_tests.py ignores any error.
"""

import inspect
import math
import re
import textwrap

import hou

GAP = 4.0  # viewport units between neighbours
MAX_WIDTH = 200.0  # a body that flew off must not push everything else far away
NOTE_WIDTH = 90  # target characters per line in the sticky notes: their width comes from this
# Sticky note text metrics, measured in Houdini's network editor at the default text size (whose height is
# unspecifiable from Python, so these are the fitted values): one character takes ~0.09 units in prose and
# ~0.115 in digit tokens (w000, ...), so lines are estimated at NOTE_CHARS_PER_UNIT and a note in prose
# comes out a little taller than it needs rather than cut off. A shorter line height leaves the last lines
# out, shown as "..." at the note's foot.
NOTE_CHARS_PER_UNIT = 0.11  # network units per character, across a sticky note
NOTE_LINE = 0.28  # network units per line of sticky note text (the measured pitch between lines)
NOTE_MARGIN = 0.7  # a sticky note's title bar and space above the first line (~0.4) and below the last


def place_along_x(extents, gap=GAP):
    """For [(xmin, xmax)] in order, the x shift that puts each one gap after the previous one,
    the first starting at 0. Empty or non-finite extents count as width 1 at 0."""
    shifts, cursor = [], 0.0
    for lo, hi in extents:
        if not (math.isfinite(lo) and math.isfinite(hi)) or hi < lo:
            lo, hi = 0.0, 1.0
        if hi - lo > MAX_WIDTH:
            hi = lo + MAX_WIDTH
        shifts.append(cursor - lo)
        cursor += (hi - lo) + gap
    return shifts


def _ordinal(i):
    return {1: "1st", 2: "2nd", 3: "3rd"}.get(i, f"{i}th")


def _x_extent(points):
    xs = [p[0] for p in points if all(math.isfinite(c) for c in p)]
    return (min(xs), max(xs)) if xs else (math.nan, math.nan)


def _box_corners(bbox, xform):
    lo, hi = bbox.minvec(), bbox.maxvec()
    corners = []
    for x in (lo[0], hi[0]):
        for y in (lo[1], hi[1]):
            for z in (lo[2], hi[2]):
                corners.append(hou.Vector3(x, y, z) * xform)
    return corners


def _dopnet_extent(dopnet):
    """x range of everything the DOP network shows on the current frame."""
    points = []
    try:
        objects = dopnet.simulation().objects()
    except hou.Error:
        objects = []
    for obj in objects:
        try:
            geo = obj.geometry()
            if geo is None or not geo.points():
                continue
            points += _box_corners(geo.boundingBox(), obj.transform())
        except (hou.Error, AttributeError):
            continue
    return _x_extent(points)


def _geo_extent(node):
    try:
        geo = node.displayNode().geometry()
        if geo is None or not geo.points():
            return (math.nan, math.nan)
        return _x_extent(_box_corners(geo.boundingBox(), node.worldTransform()))
    except (hou.Error, AttributeError):
        return (math.nan, math.nan)


def _top_object(node):
    """The /obj-level object a node is inside (or is), else None."""
    while node is not None and node.parent() is not None:
        if node.parent().path() == "/obj":
            return node
        node = node.parent()
    return None


def _reads_simulation(node, dopnets):
    """True if anything inside this object reads one of the DOP networks (a DOP Import etc.)."""
    for n in node.allSubChildren():
        if n.type().name().startswith("dopimport"):
            return True
        for p in n.parms():
            try:
                if p.parmTemplate().type() != hou.parmTemplateType.String:
                    continue
                target = p.evalAsNode()
            except (hou.Error, AttributeError, TypeError):
                continue
            if target is not None and _top_object(target) in dopnets:
                return True
    return False


def _referenced_tops(tops):
    """The /obj-level objects that a node in another top-level object names in a parameter (a DOP's SOP Path, an
    Object Merge): the inputs of something else."""
    found = set()
    for top in tops:
        try:
            nodes = top.allSubChildren()
        except (hou.Error, AttributeError):
            continue
        for n in nodes:
            for p in n.parms():
                try:
                    if p.parmTemplate().type() != hou.parmTemplateType.String:
                        continue
                    target = p.evalAsNode()
                except (hou.Error, AttributeError, TypeError):
                    continue
                other = _top_object(target) if target is not None else None
                if other is not None and other != top:
                    found.add(other)
    return found


def _layout_all(net):
    """Lays out net and every editable network inside it."""
    try:
        if hasattr(net, "isLockedHDA") and net.isLockedHDA():
            return
        if net.children():
            net.layoutChildren()
    except hou.Error:
        return
    for child in net.children():
        try:
            if child.isNetwork():
                _layout_all(child)
        except (hou.Error, AttributeError):
            continue


def _shift_x(node, dx):
    """Moves an object along x unless its translation is animated. False if it could not."""
    p = node.parm("tx")
    if p is None:
        return False
    try:
        if p.keyframes():
            return False
        p.set(p.eval() + dx)
        return True
    except hou.Error:
        return False


def _reads_own_transform(node):
    """True for an object (not a DOP network) with a simulation inside that reads object transforms: a DOP node with
    Use Object Transform on (SideFX's crowd examples). Moving such an object changes what it simulates, so it is shown
    through a view instead."""
    if node.type().name() == "dopnet":
        return False
    for n in node.allSubChildren():
        p = n.parm("usetransform") if n.type().category().name() == "Dop" else None
        try:
            if p is not None and p.eval():
                return True
        except hou.Error:
            continue
    return False


def _make_view(node):
    """A geometry object at /obj that merges what `node` displays, in world space, so moving the view moves only what
    the viewport shows. Hides `node`. None if it shows nothing."""
    sources = [node] + list(node.allSubChildren())
    paths = []
    for n in sources:
        try:
            if n.type().category().name() != "Object" or not n.isDisplayFlagSet():
                continue
            shown = n.displayNode() if hasattr(n, "displayNode") else None
        except (hou.Error, AttributeError):
            continue
        if shown is not None:
            paths.append(shown.path())
    if not paths:
        return None
    view = node.parent().createNode("geo", node.name() + "_view")
    for child in view.children():  # some versions start a geo object with a File SOP
        child.destroy()
    merge = view.createNode("object_merge", "show")
    merge.parm("numobj").set(len(paths))
    for i, path in enumerate(paths, 1):
        merge.parm(f"objpath{i}").set(path)
    # (into a specified object, none named: the sources' world positions; "into this object" would undo the view's move)
    merge.parm("xformtype").set("object")
    merge.parm("xformpath").set("")
    merge.setDisplayFlag(True)
    node.setDisplayFlag(False)
    return view


def _wrap(text, width=NOTE_WIDTH):
    """The lines text wraps to at width characters: only an estimate for sizing (see NOTE_CHARS_PER_UNIT),
    never written into a note."""
    lines = []
    for para in text.split("\n"):
        lines += textwrap.wrap(para, width) or [""]
    return lines


def _flow(text):
    """text as paragraphs on single lines (blank-line separated, each joined with spaces): a sticky note wraps
    a paragraph to its own width, so the source's line breaks must not be written into it."""
    return "\n\n".join(" ".join(p.split()) for p in re.split(r"\n\s*\n", text.strip()) if p.split())


def note_height(text, width):
    """Height for a sticky note of width holding text, from the lines it will wrap to at that width."""
    lines = _wrap(text, max(1, int(width / NOTE_CHARS_PER_UNIT)))
    return max(1.0, NOTE_LINE * len(lines) + NOTE_MARGIN)


def fit_note(note, width, text=None):
    """Sets the note's text and sizes it to that text: width across, and as tall as the lines it wraps to.
    The text is stored as given -- one line per paragraph or list item, with a blank line between sections --
    and Houdini wraps it; only the height is worked out here. Also used by tools/examples/scene_kit.py (the
    example scenes), and mirrored for the Solver SOP asset's notes in tools/assets/b3d_solver_common.py."""
    text = note.text() if text is None else text
    note.setText(text)
    note.setSize(hou.Vector2(width, note_height(text, width)))


def place_note_left(net, note, gap=1.0):
    """Puts a sticky note to the left of every node in net, its top level with the highest node.
    Uses the bounding box of all the nodes, so it never lands on one (children()[0] is not the
    leftmost node). Also used by tools/examples/scene_kit.py (the example scenes)."""
    nodes = net.children()
    if not nodes:
        note.setPosition(hou.Vector2(-gap - note.size()[0], 0))
        return
    left = min(n.position()[0] for n in nodes)
    top = max(n.position()[1] + n.size()[1] for n in nodes)
    note.setPosition(hou.Vector2(left - gap - note.size()[0], top - note.size()[1]))


def _sticky(net, name, text):
    """A sticky note in net holding text, placed to the left of its laid-out nodes. Width from its longest
    line, capped at NOTE_WIDTH characters, so a short note stays narrow and a long one does not sprawl."""
    note = net.createStickyNote(name)
    longest = max((len(s) for s in text.split("\n")), default=0)
    width = max(6.0, min(18.0, NOTE_CHARS_PER_UNIT * min(NOTE_WIDTH, max(20, longest))))
    fit_note(note, width, text)
    place_note_left(net, note)
    return note


# Collision shape guides, per node type: (category, type name): toggles to turn on. Box3D's solvers draw the shapes
# Box3D simulates; in a DOP network with no Box3D Solver, Bullet's objects draw Bullet's.
BOX3D_SHAPE_GUIDES = {("Dop", "box3d_solver"): ("showguide",), ("Sop", "box3d_solver"): ("exportshapes",)}
BULLET_SHAPE_GUIDES = {("Dop", "rbdpackedobject"): ("showguide",), ("Dop", "rbdobject"): ("bullet_showguide",),
                       ("Sop", "rbdbulletsolver"): ("showgeorep",)}


def show_collision_shapes(obj):
    """Turns on the collision shape guides: Box3D's, and Bullet's where no Box3D Solver DOP shares its network.
    Guides draw only, so the simulations do not change."""
    nodes = obj.allSubChildren()
    box3d_nets = {n.parent().path() for n in nodes if n.type().name() == "box3d_solver"}
    for n in nodes:
        key = (n.type().category().name(), n.type().name())
        names = BOX3D_SHAPE_GUIDES.get(key, ())
        if not names and n.parent().path() not in box3d_nets:
            names = BULLET_SHAPE_GUIDES.get(key, ())
        for name in names:
            parm = n.parm(name)
            if parm is None:
                continue
            try:
                parm.set(1)
            except hou.Error:
                continue


def tidy_for_review(test_name, test_fn, results):
    """Lays out, spaces and annotates the current scene. results: [(status, message)]."""
    obj = hou.node("/obj")
    show_collision_shapes(obj)
    tops = sorted(obj.children(), key=lambda n: n.sessionId())
    dopnets = [n for n in tops if n.type().name() == "dopnet"]

    # Inputs off, simulations (and views of them) on. `views`: the object each view shows, and the view; `pinned`:
    # objects that read their own transform and got no view (they show nothing), which must not be moved.
    shown, views, pinned = [], {}, set()

    def show(n):
        n.setDisplayFlag(True)
        view = None
        if _reads_own_transform(n):
            view = _make_view(n)
            if view is None:
                pinned.add(n)
            else:
                views[n] = view
        shown.append(view or n)

    geos = []
    for n in tops:
        if n in dopnets:
            shown.append(n)
            continue
        try:
            if n.type().category().name() != "Object" or not hasattr(n, "setDisplayFlag"):
                continue
            geos.append(n)
            if _reads_simulation(n, dopnets):
                show(n)
            else:
                n.setDisplayFlag(False)
        except (hou.Error, AttributeError):
            continue
    # No simulation at /obj (a SOP-only asset test, or one whose simulation is inside an asset such as SideFX's crowd
    # examples): the objects nothing else reads are what the test made, so they are shown; failing that, all of them.
    if not shown and geos:
        referenced = _referenced_tops(tops)
        for n in [g for g in geos if g not in referenced] or geos:
            try:
                show(n)
            except (hou.Error, AttributeError):
                continue

    # Side by side along +X, in the order the test made them.
    extents = [_dopnet_extent(n) if n in dopnets else _geo_extent(n) for n in shown]
    placed = []
    for n, dx, (lo, hi) in zip(shown, place_along_x(extents), extents):
        moved = n not in pinned and _shift_x(n, dx)
        left = (lo + dx) if (moved and math.isfinite(lo)) else None
        placed.append((n, moved, left))

    _layout_all(obj)

    # Notes: one line per paragraph or list item (sections a blank line apart); the note wraps them itself.
    doc = _flow(inspect.cleandoc(test_fn.__doc__ or "(no description)"))
    where = []
    for i, (n, moved, left) in enumerate(placed, 1):
        pos = f"starts at x = {left:.1f}" if left is not None else "not moved"
        where.append(f"  {_ordinal(i)} from the left: {n.name()} ({pos})")
    if views:
        where.append("Views (" + ", ".join(f"{v.name()} shows {n.name()}" for n, v in views.items()) + "): each "
                     "object shown through a view stays where the test had it, because its simulation reads its "
                     "object transform and moving it would change the result. Turn its display flag on to see it "
                     "in place.")
    if pinned:
        where.append("Not moved (their simulation reads their object transform): "
                     + ", ".join(n.name() for n in pinned))
    hidden = [n.name() for n in tops if n not in shown and n not in views and hasattr(n, "isDisplayFlagSet")]
    run = "\n".join(f"{status}  {' '.join(str(message).split())}" for status, message in results)
    viewport = "IN THE VIEWPORT (left to right along +X, play from frame 1):"
    if where:
        viewport += "\n" + "\n".join(where)
    sections = [f"TEST: {test_name}", doc, "THIS RUN:" + (f"\n{run}" if run else ""), viewport]
    if hidden:
        sections.append("Hidden (they only feed the simulations; turn their display flag on to see the "
                        "source geometry): " + ", ".join(hidden))
    _sticky(obj, "about_this_test", "\n\n".join(sections))

    for i, (n, moved, left) in enumerate(placed, 1):
        if n not in dopnets:
            continue
        pos = f", starting at x = {left:.1f}" if left is not None else ""
        note = (f"Part of test '{test_name}': the {_ordinal(i)} network from the left in the viewport{pos}. "
                "What the test checks and expects: see the note at /obj.")
        try:
            _sticky(n, "about_this_network", note)
        except hou.Error:
            continue
