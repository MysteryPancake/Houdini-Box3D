"""Scene-building helpers shared by make_examples.py and the Box3D sample ports (box3d_samples/).

A scene is one geometry object (sim_geo) holding its bodies (Pieces: one Copy to Points stream per shape, packed,
one packed primitive per body), its joints (network_sop, apply_joint_settings) and the Box3D Solver SOP (solver_sop)
that simulates them. A height field is a second geometry object (terrain_geo), so the terrain is seen as well as the
bodies: the Solver SOP shows only the bodies. tidy sets the frame range, lays the nodes out and adds
the sticky notes. Run inside hython (make_examples.bat).
"""

import colorsys
import math
import os
import sys

sys.dont_write_bytecode = True

import hou  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "tests", "houdini"))
from b3dtest import SetupError, create, display, set_parm  # noqa: E402,F401  (the checks' helpers)
from review import fit_note, place_note_left  # noqa: E402

# ---------------------------------------------------------------------------
# Small helpers
# ---------------------------------------------------------------------------


def set_token(node, name, token):
    """Sets a menu to its item `token`."""
    p = node.parm(name)
    items = list(p.menuItems()) if p is not None else []
    if token not in items:
        raise SetupError(f"{node.path()}: menu '{name}' has no item {token!r}: {items}")
    p.set(items.index(token) if p.parmTemplate().type() == hou.parmTemplateType.Menu else token)


def quat_about(axis, angle):
    """Houdini quaternion (x, y, z, w) turning `angle` radians about a unit axis."""
    s = math.sin(angle / 2)
    return (axis[0] * s, axis[1] * s, axis[2] * s, math.cos(angle / 2))


def rainbow(t):
    return colorsys.hsv_to_rgb(t % 1.0, 0.65, 0.95)


def num(x):
    """A VEX float literal (always with a decimal point, so VEX never reads it as an int). Nine significant digits
    give back any 32-bit float exactly: a hull's points rounded further can change its faces."""
    text = f"{float(x):.9g}"
    return text if any(c in text for c in ".en") else text + ".0"


def vec(v):
    """A VEX vector / vector4 literal. The cast picks set()'s overload: with four floats it
    could also make a matrix2."""
    return ("vector4" if len(v) == 4 else "vector") + "(set(" + ", ".join(num(x) for x in v) + "))"


# ---------------------------------------------------------------------------
# Box3D Configure: the bodies' settings
#
# A body's physical settings (its shape, body type, density, material, filter, sleep ...) are written by Box3D
# Configure nodes after the bodies are made, never by a wrangle. Configure writes a setting as the point attribute the
# solver reads (active, bullet_georep, friction ...), so the scenes name settings by that attribute and
# configure_settings turns them into Configure's parameters. Velocity (v, w) is not Configure's: the wrangle that
# places the bodies writes it.
# ---------------------------------------------------------------------------

# Default Shape's menu order (SIM_Box3DData.cpp), the bullet_georep values.
CONFIGURE_SHAPES = ["box", "sphere", "convexhull", "concave", "capsule", "none", "plane", "cylinder", "compound"]

# Point attributes whose Configure setting has the attribute's name (add<name># ticks it, <name># holds the value).
CONFIGURE_SAME = frozenset("""
    density friction bounce rollingresistance tangentvelocity gravityscale lineardamping angulardamping ccdthreshold
    fastobject contactrecycling enablesleep sleepthreshold airdensity windlift windmaxspeed enabled deforming
    fastrotation fixedrotation computemass mass computecom inertialtensorstiffness collision_categorybits
    collision_maskbits collision_groupindex collisiongroup collisionignore speedmin speedmax spinmin spinmax accelmax
    angaccelmax bullet_radius bullet_length bullet_primS bullet_primT bullet_primR""".split())
# The ones that are not the same name: one setting writes several attributes, or the value is turned.
CONFIGURE_OTHER = frozenset(["active", "animated", "bullet_georep", "bullet_autofit", "awake"])


class Expr(str):
    """A setting held by an HScript expression (`ch("../enable")`), so a parameter on the scene's geometry object drives
    it, not a number."""


# Configure's own names for settings that are not an attribute's (written as they are, a number or an Expr).
CONFIGURE_NATIVE = frozenset(["bodytype", "defaultshape", "autofit", "startasleep"])


def configurable(attribute):
    """Whether Box3D Configure writes this point attribute."""
    return attribute in CONFIGURE_SAME or attribute in CONFIGURE_OTHER or attribute in CONFIGURE_NATIVE


def configure_settings(attrs):
    """{Configure setting: value} for {point attribute: value}. active and animated are one setting (Body Type: Static,
    Kinematic, Dynamic), bullet_georep a Default Shape menu index, awake Start Asleep turned the other way."""
    out = {}
    for name, value in attrs.items():
        if name in CONFIGURE_SAME or name in CONFIGURE_NATIVE:
            out[name] = value
        elif name == "bullet_georep":
            out["defaultshape"] = CONFIGURE_SHAPES.index(value)
        elif name == "bullet_autofit":
            out["autofit"] = int(value)
        elif name == "awake":
            out["startasleep"] = 1 - int(value)
        elif name not in ("active", "animated"):
            raise SetupError(f"Box3D Configure does not write {name!r}")
    if "active" in attrs or "animated" in attrs:
        if attrs.get("animated"):
            out["bodytype"] = 1  # Kinematic
        else:
            out["bodytype"] = 2 if attrs.get("active", 1) else 0  # Dynamic, Static
    return out


def configure(parent, name, source, entries):
    """A Box3D Configure node `name` after `source`: one entry per (group, {point attribute: value}), written in order,
    so a later entry wins where its group overlaps an earlier one. A group is a point group, or a pattern as the node's
    Group takes (`@name=box3`, a point number or a list of them); "" is every piece. Only the settings an entry names
    are ticked. A source of unpacked polygons is packed by their `name`, as the node does; Cd and Alpha go with them
    (a packed point's Alpha alone is not drawn, but the packing keeps it on the geometry too)."""
    node = create(parent, "box3d_configure", name)
    node.setInput(0, source)
    set_parm(node, "attributes", len(entries))
    set_parm(node, "transfer_renderattributes", "shop_materialpath path Cd Alpha")
    set_parm(node, "createpackedfragments", 0)  # one packed geometry for each piece, as the Pack SOP makes
    for i, (group, attrs) in enumerate(entries, 1):
        set_parm(node, f"group{i}", group)
        for tick in ("density", "bounce"):  # a new entry starts with these on (RBD Configure's)
            set_parm(node, f"add{tick}{i}", 0)
        for setting, value in configure_settings(attrs).items():
            set_parm(node, f"add{setting}{i}", 1)
            if isinstance(value, Expr):
                node.parm(f"{setting}{i}").setExpression(str(value), hou.exprLanguage.Hscript)
            else:
                set_parm(node, [f"{setting}{i}"], tuple(value) if isinstance(value, list) else value)
    return node


# ---------------------------------------------------------------------------
# Building pieces
#
# A scene's bodies live in one geometry object. Each "stream" is one shape (a Box SOP, a Sphere
# SOP...) copied onto points with Copy to Points, packed: one packed primitive = one rigid body.
# The points are made by nodes, not by VEX: a stream's Point Generate makes the points (or an Add SOP makes the
# listed positions), and a point wrangle sets each point's attributes (`v@P`, `p@orient`, `s@name`, `v@Cd`) from its
# `@ptnum`. Every stream's wrangle starts by setting the same attributes, so the Merge never fills a missing one in
# with 0 (active 0 would make bodies static).
# ---------------------------------------------------------------------------

# The template point attributes Copy to Points transfers onto each packed copy.
COPY_ATTRIBUTES = "name Cd"


def one_point(geo):
    """An Add SOP making one point at the origin, which every stream's Point Generate copies (made on first use)."""
    node = geo.node("one_point")
    if node is None:
        node = create(geo, "add", "one_point")
        set_parm(node, "points", 1)
    return node


def make_points(geo, tag, parts, header, note=""):
    """The points of one stream, as nodes: for each part (count, vex), a Point Generate of `count` points from the
    one point (no node for a single point), or an Add SOP when `count` lists positions, then a point wrangle running
    `vex` after `header(offset, number)` (the attributes every body has; `offset` is the number of points before the
    part and `number` the part's, None when its count is an expression). A count is an int or an HScript
    expression. Several parts are merged, so a stream's bodies are numbered across them. Returns the last node."""
    made, offset = [], 0
    for i, (count, vex) in enumerate(parts):
        suffix = f"{i}" if len(parts) > 1 else ""
        if isinstance(count, (list, tuple)):
            source = create(geo, "add", f"{tag}_positions{suffix}")
            set_parm(source, "points", len(count))
            for k, position in enumerate(count):
                for axis, value in zip("xyz", position):
                    set_parm(source, f"pt{k}{axis}", float(value))
            number = len(count)
        elif isinstance(count, hou.Node):  # the points of a SOP
            if len(parts) > 1:
                raise SetupError(f"{tag}: a part that is a SOP's points cannot be one of several")
            source, number = count, None
        elif isinstance(count, str):
            if len(parts) > 1:
                raise SetupError(f"{tag}: a part whose count is an expression cannot be one of several")
            source = create(geo, "pointgenerate", f"{tag}_generate{suffix}")
            source.setInput(0, one_point(geo))
            source.parm("npts").setExpression(count, hou.exprLanguage.Hscript)
            number = None
        elif int(count) == 1:
            source, number = one_point(geo), 1
        else:
            source = create(geo, "pointgenerate", f"{tag}_generate{suffix}")
            source.setInput(0, one_point(geo))
            set_parm(source, "npts", int(count))
            number = int(count)
        wrangle = create(geo, "attribwrangle", f"{tag}_points{suffix}")
        wrangle.setInput(0, source)
        snippet = (f"// {note}\n" if note else "") + header(offset, number) + "\n" + vex.strip() + "\n"
        set_parm(wrangle, "snippet", snippet)
        made.append(wrangle)
        offset += number or 0
    if len(made) == 1:
        return made[0]
    merge = create(geo, "merge", f"{tag}_points")
    for i, node in enumerate(made):
        merge.setInput(i, node)
    return merge


def pieces_header(tag):
    """The attributes every piece's point has before a stream's VEX changes them: a name (the tag, numbered when the
    stream has several), no turn, grey."""

    def header(offset, number):
        index = "@ptnum" if offset == 0 else f"@ptnum + {offset}"
        name = f's@name = "{tag}";' if number == 1 else f's@name = sprintf("{tag}%d", {index});'
        return ("// Each point is one rigid body: position, name, rotation, colour. Its shape, density and the rest are\n"
                "// Box3D Configure's.\n" + name + "\np@orient = {0, 0, 0, 1};\nv@Cd = {0.7, 0.7, 0.7};")

    return header


def sim_geo(tag):
    """The scene's simulation geometry object, `<tag>_sim`: the bodies, the joints and the Box3D Solver SOP are nodes
    in it (made on first use)."""
    return hou.node(f"/obj/{tag}_sim") or create(hou.node("/obj"), "geo", f"{tag}_sim")


def terrain_geo(tag):
    """The scene's height field object, `<tag>_terrain`, a geometry object of its own (made on first use). The Solver
    SOP shows only the bodies it simulates, so a height field inside `<tag>_sim` would collide but never be seen: this
    object is shown beside it (tidy's `shown`), and the Solver SOP's Height Field parameter points into it."""
    return hou.node(f"/obj/{tag}_terrain") or create(hou.node("/obj"), "geo", f"{tag}_terrain")


class JointNetworks:
    """Joint lines made by nodes from the points of the bodies they join (needs `self.geo`, the geometry object)."""

    def joint_points(self, tag, source, vex, drop=None):
        """The points of a network's joints (joint_lines' `source`), made from the points of the bodies they join:
        a point wrangle running `vex` on `source` (a stream's points, Bodies.stream_points), which moves each point to
        its joint and sets `name_a` and the rest; `drop` is a point group the VEX puts points in (`i@group_top = 1`)
        that have no joint, deleted by a Blast SOP. Returns the last node."""
        wrangle = create(self.geo, "attribwrangle", f"{tag}_joint_points")
        wrangle.setInput(0, source)
        set_parm(wrangle, "snippet", vex.strip() + "\n")
        if not drop:
            return wrangle
        blast = create(self.geo, "blast", f"{tag}_without_{drop}")
        blast.setInput(0, wrangle)
        set_parm(blast, "group", drop)
        set_token(blast, "grouptype", "points")
        return blast

    def joint_lines(self, tag, source, constraint_name=None, own_orient=False, own_position=False):
        """A constraint network from points, one joint for each point of `source` (a SOP with the point attributes
        `name`, the body at the joint's second end, `name_a`, the body at its first ("" is the world), and `orient`,
        the frames' rotation on both ends; with own_orient `orient_b` is the second end's, with own_position
        `pos_b` is where the second end sits, the point's own position being the first's). A two-point Line SOP of no
        length is copied onto the points, so each joint is a line of two points at its position; a point wrangle
        then gives the first of each pair the first body's name and (own_orient, own_position) the second its own
        frame and position. The joints' relationship node is `constraint_name`, or with None each point's own
        `constraint_name` attribute (an Attribute Promote makes it the line's): the lines network_sop makes from a
        list, from the bodies' own points. Returns the last node's path."""
        line = create(self.geo, "line", f"{tag}_line")
        set_parm(line, "points", 2)
        set_parm(line, "dist", 0.0)
        copy = create(self.geo, "copytopoints", f"{tag}_ends")
        copy.setInput(0, line)
        copy.setInput(1, source)
        set_parm(copy, "targetattribs", 1)
        carried = "name name_a orient orient_b pos_b" + ("" if constraint_name else " constraint_name")
        set_parm(copy, "applyattribs1", carried)
        ends = create(self.geo, "attribwrangle", f"{tag}_end_names")
        ends.setInput(0, copy)
        second = chr(10) + "if (@ptnum % 2 == 1) p@orient = p@orient_b;" if own_orient else ""
        second += chr(10) + "if (@ptnum % 2 == 1) v@P = v@pos_b;" if own_position else ""
        set_parm(ends, "snippet", f"""// Each joint is two points: the first holds the first body, the second the second (the point's own name).
if (@ptnum % 2 == 0) s@name = s@name_a;{second}
""")
        if not constraint_name:
            promote = create(self.geo, "attribpromote", f"{tag}_constraint_name")
            promote.setInput(0, ends)
            set_parm(promote, "inname", "constraint_name")
            set_token(promote, "inclass", "point")
            set_token(promote, "outclass", "primitive")
            set_token(promote, "method", "first")
            set_parm(promote, "deletein", 1)
            return promote.path()
        name = create(self.geo, "attribwrangle", f"{tag}_constraint_name")
        name.setInput(0, ends)
        set_parm(name, "class", 1)
        set_parm(name, "snippet", f"""// The relationship node these joints' settings are on.
s@constraint_name = "{constraint_name}";
""")
        return name.path()


class Pieces(JointNetworks):
    """A scene's rigid bodies, nodes of its geometry object (sim_geo)."""

    def __init__(self, tag, **settings):
        """settings: the scene's body settings for every stream, point attributes by name (friction=0.6 ...)."""
        self.geo = sim_geo(tag)
        self.merge = create(self.geo, "merge", "all_pieces")
        self.settings = settings
        self.count = 0
        self.stream_points = {}
        self.ground_box = None  # ground()'s Ground Box: its size, the height of its top and its material

    def shape_box(self, tag, size):
        box = create(self.geo, "box", f"{tag}_shape")
        set_parm(box, "size", tuple(size))
        return box

    def shape_sphere(self, tag, radius, freq=3):
        sph = create(self.geo, "sphere", f"{tag}_shape")
        set_token(sph, "type", "poly")  # Polygon. A primitive sphere is a single point: nothing to fit
        set_parm(sph, "rad", (radius, radius, radius))
        set_parm(sph, ["freq"], freq)
        return sph

    def shape_tube(self, tag, radius, height):
        tube = create(self.geo, "tube", f"{tag}_shape")
        set_token(tube, "type", "poly")  # Polygon
        set_parm(tube, "rad", (radius, radius))
        set_parm(tube, "height", height)
        set_parm(tube, "cap", 1)
        set_parm(tube, "cols", 16)
        return tube

    def shape_platonic(self, tag, kind, radius):
        pl = create(self.geo, "platonic", f"{tag}_shape")
        set_token(pl, "type", kind)
        set_parm(pl, ["rad", "radius"], radius)
        return pl

    def shape_parts(self, tag, parts):
        """One body's shape from several boxes: parts is [(size, centre)], the centres relative
        to the body's point. Pair with bullet_georep 'convexhull' (one hull around them all) or 'box'."""
        merge = create(self.geo, "merge", f"{tag}_shape")
        for i, (size, centre) in enumerate(parts):
            box = create(self.geo, "box", f"{tag}_part{i}")
            set_parm(box, "size", tuple(size))
            set_parm(box, "t", tuple(centre))
            merge.setInput(i, box)
        return merge

    def shape_wheel(self, tag, radius, width):
        """A wheel: a capped tube with its axle along z (fitted by a 'sphere' shape, it rolls smoothly)."""
        tube = self.shape_tube(f"{tag}_tube", radius, width)
        turn = create(self.geo, "xform", f"{tag}_shape")
        turn.setInput(0, tube)
        set_parm(turn, "r", (90.0, 0.0, 0.0))
        return turn

    def stream(self, tag, shape, vex, count=1, note="", density=1000.0, georep="box", active=1, alpha=None,
               **settings):
        """Copies `shape` onto points made by nodes: `count` points (an int, an HScript expression, a list of
        positions, or a list of (count, vex) parts for a stream of several parts), each set by the point wrangle `vex`
        (`v@P`, `s@name`, `p@orient`, `v@Cd`; the wrangle starts with a name, no turn and grey). Then a Box3D
        Configure writes the stream's body settings: its shape (bullet_georep `georep`, fitted to the shape), Body
        Type (active 0 is static), density and settings (point attributes by name: friction=0.5 ...). alpha: the
        shape is drawn see-through, set on its points before they are packed (a packed point's Alpha is not drawn)."""
        parts = vex if isinstance(vex, list) else [(count, vex)]
        pts = make_points(self.geo, tag, parts, pieces_header(tag), note)
        self.stream_points[tag] = pts
        pack_copies = 1
        if alpha is not None:
            # A packed point's Alpha is not drawn: it must be on the shape's own points inside the packed
            # primitive. So the shape is packed first (a Pack keeps it), and the copies are not packed again.
            see = create(self.geo, "attribwrangle", f"{tag}_alpha")
            see.setInput(0, shape)
            set_parm(see, "snippet", "// See-through: kept inside the packed shape.\n" f"f@Alpha = {num(alpha)};")
            shape = create(self.geo, "pack", f"{tag}_shape_packed")
            shape.setInput(0, see)
            pack_copies = 0
        copy = create(self.geo, "copytopoints", f"{tag}_copy")
        copy.setInput(0, shape)
        copy.setInput(1, pts)
        set_parm(copy, ["pack", "packgeo"], pack_copies)
        # Copy to Points carries the template points' attributes onto the packed copies.
        set_parm(copy, "targetattribs", 1)
        set_parm(copy, "applyattribs1", COPY_ATTRIBUTES)
        body = {"active": int(active), "density": float(density), "bullet_georep": georep, "bullet_autofit": 1,
                **self.settings, **settings}
        cfg = configure(self.geo, f"{tag}_configure", copy, [("", body)])
        self.merge.setInput(len(self.merge.inputs()), cfg)
        return cfg

    def boxes(self, tag, size, vex, count=1, note="", **settings):
        return self.stream(tag, self.shape_box(tag, size), vex, count, note, **settings)

    def finish(self, extra_vex=None):
        """Shows the merged pieces (after an optional point wrangle); returns the SOP path."""
        out = self.merge
        if extra_vex:
            wr = create(self.geo, "attribwrangle", "extra_attributes")
            wr.setInput(0, out)
            set_parm(wr, "snippet", extra_vex)
            out = wr
        # A tap, not the object's output: OUT, an Output SOP, follows the solver (one output index per network).
        null = create(self.geo, "null", "OUT_pieces")
        null.setInput(0, out)
        null.setColor(hou.Color(SOLVER_INPUT_COLORS[0]))
        display(null)
        geo = cooked_geometry(null)
        self.count = len(geo.points())
        for attr in ("name", "active", "density", "bullet_georep"):
            if geo.findPointAttrib(attr) is None:
                raise SetupError(f"{null.path()}: the pieces have no '{attr}' attribute")
        # Packing can drop attributes it is not told to keep: an unnamed piece matches no constraint.
        unnamed = sum(1 for pt in geo.points() if not pt.attribValue("name"))
        if unnamed:
            raise SetupError(f"{null.path()}: {unnamed} piece(s) have an empty name (an attribute lost when packing?)")
        static = [pt.attribValue("name") for pt in geo.points() if pt.attribValue("active") == 0]
        if "ground" in [pt.attribValue("name") for pt in geo.points()] and "ground" not in static:
            raise SetupError(f"{null.path()}: the ground piece is not static (active 0)")
        return null.path()


def cooked_geometry(node):
    """The node's geometry, or SetupError with every error and warning in its network."""
    try:
        node.cook(force=True)
    except hou.OperationFailed:
        pass
    geo = node.geometry()
    if geo is not None and not node.errors():
        return geo
    problems = []
    for n in node.parent().allSubChildren():
        for kind, msgs in (("error", n.errors()), ("warning", n.warnings())):
            for m in msgs:
                problems.append(f"{n.path()} {kind}: {m}")
    raise SetupError(f"{node.path()} did not cook:\n    " + "\n    ".join(problems or ["(no messages)"]))


# What a Ground Box takes from a scene's settings (the Solver SOP's Physical settings).
GROUND_MATERIAL = ("friction", "bounce", "rollingresistance", "tangentvelocity")


def ground(pieces, size=40.0, **settings):
    """The scene's floor: the Solver SOP's Ground Box (solver_sop sets Ground Type Ground Box with it), a box
    `size` across (one number, or (x, z)) and 1 high with its top at y = 0. settings: the material attributes it takes
    from the scene's and its own (friction, bounce, rollingresistance, tangentvelocity), as a piece's would."""
    x, z = (size, size) if isinstance(size, (int, float)) else size
    material = {name: value for name, value in {**pieces.settings, **settings}.items() if name in GROUND_MATERIAL}
    pieces.ground_box = {"size": (x, 1.0, z), "top": 0.0, "material": material}


def network_sop(name, lines, parent=None):
    """A constraint network: one polyline per joint between two pieces' anchor points. It is a geometry object of
    its own, or with `parent` (a geometry object) its nodes in that one (`name` is then unused).
    lines: (name_a, pos_a, name_b, pos_b, constraint_name[, orient[, orient_b]]), or a string of VEX calling
    joint( name_a, pos_a, name_b, pos_b, constraint_name ) or joint_turned( ..., constraint_name, orient_a, orient_b ). An empty name pins to the
    world. Both points sit where the joint is; constraint_name picks the relationship node. The
    optional orient (a quaternion, on both ends) turns the joint's axes: a revolute hinge turns
    about its z axis, a prismatic slides along x, and so on. orient_b, when given, is the second
    end's (a joint whose two frames start apart: Box3D's localFrameA and localFrameB)."""
    geo = parent
    if geo is None:
        geo = create(hou.node("/obj"), "geo", name)
        for child in geo.children():
            child.destroy()
    wr = create(geo, "attribwrangle", "constraint_lines")
    set_parm(wr, "class", 0)
    turned = any(("joint_turned(" in line) if isinstance(line, str) else len(line) > 5 for line in lines)
    code = ['// One polyline per joint. Each end names the piece it holds ("" = the world) and',
            '// sits at the joint; constraint_name matches a relationship node\'s Data Name.',
            "void joint(string a; vector pa; string b; vector pb; string cname) {",
            "    int i = addpoint(0, pa);",
            "    int j = addpoint(0, pb);",
            '    setpointattrib(0, "name", i, a);',
            '    setpointattrib(0, "name", j, b);',
            '    int pr = addprim(0, "polyline", i, j);',
            '    setprimattrib(0, "constraint_name", pr, cname);',
            "}"]
    if turned:
        code += ["// The same with orient on the ends: each end's axes (no orient = the world axes).",
                 "void joint_turned(string a; vector pa; string b; vector pb; string cname; vector4 qa; vector4 qb) {",
                 "    int i = addpoint(0, pa);",
                 "    int j = addpoint(0, pb);",
                 '    setpointattrib(0, "name", i, a);',
                 '    setpointattrib(0, "name", j, b);',
                 '    setpointattrib(0, "orient", i, qa);',
                 '    setpointattrib(0, "orient", j, qb);',
                 '    int pr = addprim(0, "polyline", i, j);',
                 '    setprimattrib(0, "constraint_name", pr, cname);',
                 "}"]
    code.append('addpointattrib(0, "name", "");')
    code.append('addprimattrib(0, "constraint_name", "");')
    if turned:
        code += ["vector4 identity = {0, 0, 0, 1};  // a typed variable: set() with four floats could be a matrix2",
                 'addpointattrib(0, "orient", identity);',
                 'setattribtypeinfo(0, "point", "orient", "quaternion");']
    for line in lines:
        if isinstance(line, str):  # VEX of its own calling joint(...), for grids of thousands of joints
            code.append(line)
            continue
        a, pa, b, pb, cname = line[:5]
        if len(line) > 5:
            qb = line[6] if len(line) > 6 else line[5]
            code.append(f'joint_turned("{a}", {vec(pa)}, "{b}", {vec(pb)}, "{cname}", {vec(line[5])}, {vec(qb)});')
        else:
            code.append(f'joint("{a}", {vec(pa)}, "{b}", {vec(pb)}, "{cname}");')
    set_parm(wr, "snippet", "\n".join(code))
    if parent is None:
        display(wr)
        geo.setDisplayFlag(False)
    return wr.path()


# ---------------------------------------------------------------------------
# The Box3D Solver SOP
# ---------------------------------------------------------------------------

UNSET_FLOAT = "-3.4028235e38"  # kUnsetFloat (Box3DJoints.h): a primitive attribute that leaves the setting alone
UNSET_INT = "-1"


def _joint_type(type_name):
    """'box3d_revoluteconrel' -> 'revolute', 'glueconrel' -> 'glue': the Solver SOP's relationship (its settings are
    <type>_<setting>)."""
    kind = type_name.removeprefix("box3d_").removesuffix("conrel")
    return {"bulletsoft": "soft"}.get(kind, kind)


def _joint_groups(joints):
    """{type: [(constraint names, settings)]} for finish's joints: nodes of one type with the same settings are one
    group (the Solver SOP has one node per type, so a group is a Data Name and its settings)."""
    groups = {}
    for type_name, _node_name, parms, cname in joints:
        settings = {k: v for k, v in parms.items() if k != "dataname"}
        entries = groups.setdefault(_joint_type(type_name), [])
        for names, other in entries:
            if other == settings:
                names.append(cname)
                break
        else:
            entries.append(([cname], settings))
    return groups


def _vex_value(value):
    if isinstance(value, (tuple, list)):
        raise SetupError(f"a per-line vector setting {value!r} is not made yet")
    return num(value) if isinstance(value, float) else str(int(value))


def _joint_wrangle(sop, groups, keys):
    """VEX for the types with several groups of settings (the Solver SOP has one node per type): each line gets its
    group's settings as primitive attributes (the type's Attributes Replace Values on, every setting any group names
    written, the rest at the SOP's value) and the type's Data Name as its constraint_name. keys:
    {(constraint name, setting): [(frame, value)]} become values by @Frame. '' if no type has several groups."""
    kinds, body = {}, []
    for type_name, entries in groups.items():
        if len(entries) < 2:
            continue
        set_parm(sop, f"{type_name}_attributes_replace", 1)
        data_name = sop.parm(f"{type_name}_dataname").eval()
        settings = sorted({k for _, st in entries for k in st})
        for names, st in entries:
            lines = []
            for key in settings:
                parm = sop.parm(f"{type_name}_{key}")
                if parm is None:
                    raise SetupError(f"{sop.path()}: no setting {type_name}_{key}")
                kind = "f" if parm.parmTemplate().type() == hou.parmTemplateType.Float else "i"
                if kinds.setdefault(key, kind) != kind:
                    raise SetupError(f"{sop.path()}: setting {key} is a float on one joint type, an int on another")
                value = st.get(key, parm.eval())
                if kind == "f":
                    value = float(value)
                frames = next((keys[(n, key)] for n in names if (n, key) in keys), None)
                if frames:
                    decl = "float" if kind == "f" else "int"
                    lines.append(f"{decl} k_{key} = {_vex_value(frames[0][1])};")
                    lines += [f"if (@Frame >= {f}) k_{key} = {_vex_value(v)};" for f, v in frames[1:]]
                    lines.append(f'setprimattrib(0, "{key}", i, k_{key});')
                else:
                    lines.append(f'setprimattrib(0, "{key}", i, {_vex_value(value)});')
            cond = " || ".join(f'c == "{name}"' for name in names)
            body.append(f'if ({cond}) {{\n        ' + "\n        ".join(lines)
                        + f'\n        setprimattrib(0, "constraint_name", i, "{data_name}");\n    }}')
    if not body:
        return ""
    declare = [f'addprimattrib(0, "{k}", {UNSET_FLOAT if kind == "f" else UNSET_INT});' for k, kind in kinds.items()]
    return ("// Each joint's own settings: the Solver SOP has one node per joint type, so the lines that differ carry\n"
            "// them as attributes (Attributes Replace Values on the type). A line of another type leaves them unset.\n"
            + "\n".join(declare) + "\nfor (int i = 0; i < nprimitives(0); ++i) {\n"
            '    string c = prim(0, "constraint_name", i);\n    ' + "\n    else ".join(body) + "\n}\n")


def _joint_settings(sop, groups, keys):
    """The types with one group of settings: the Solver SOP's own parameters (<type>_<setting>), its Data Name the
    lines'; keys on them held until the next, with the type's Default Operation Set Always. Returns {constraint name: the name the
    type's SOP node has}, for nodes of a type with the same settings."""
    renames = {}
    for type_name, entries in groups.items():
        if len(entries) != 1:
            continue
        names, settings = entries[0]
        set_parm(sop, f"{type_name}_dataname", names[0])
        renames.update({n: names[0] for n in names[1:]})
        for key, value in settings.items():
            candidates = key if isinstance(key, tuple) else (key,)
            set_parm(sop, [f"{type_name}_{k}" for k in candidates], value)
        for (key_name, key), frames in keys.items():
            if key_name not in names:
                continue
            parm = sop.parm(f"{type_name}_{key}")
            if parm is None:
                raise SetupError(f"{sop.path()}: no setting {type_name}_{key} to key")
            set_parm(sop, f"{type_name}_defaultparmop", 1)
            parm.deleteAllKeyframes()
            for frame, value in frames:
                keyframe = hou.Keyframe()
                keyframe.setFrame(frame)
                keyframe.setValue(value)
                keyframe.setExpression("constant()", hou.exprLanguage.Hscript)
                parm.setKeyframe(keyframe)
    return renames


# The Box3D joint types the Box3D Constraint Properties node has a folder for (SideFX's Glue, Hard, Soft, Spring and Cone
# Twist are not on it: their settings stay on the Solver SOP).
PROPERTIES_TYPES = ("weld", "spherical", "revolute", "prismatic", "distance", "motor", "parallel", "wheel", "filter",
                    "motionlock")
# Parameters of the relationship nodes that are no setting, so no Constraint Properties row.
NODE_ONLY = ("dataname", "attributes_replace")


def _setting_parm(node, kind, key):
    """The Constraint Properties parameter holding setting `key` of joint type `kind` (`<type>_<key>` in the type's
    folder, `<key>` in the Joint folder every type has), whose checkbox is `add<name>`."""
    for name in (f"{kind}_{key}", key):
        if node.parmTuple(name) is not None and node.parm(f"add{name}") is not None:
            return name
    raise SetupError(f"{node.path()}: Box3D Constraint Properties has no {kind} setting {key!r}")


def constraint_properties(parent, name, source, kind, constraint_name, data_name, settings, keys=None):
    """A Box3D Constraint Properties node `name` in Edit mode, after the constraint lines `source` (a node, or a
    (node, output) pair: the node's constraints are its output 1). It writes `settings` ({setting: value}, a value
    None leaves the node's own) of joint type `kind` onto the lines whose constraint_name is `constraint_name`, each
    setting ticked (a switch such as Breakable is a setting too); `data_name` is what the lines are called after it (the Solver SOP's Data Name for the type), written
    only when it differs. keys: {setting: [(frame, value)]}, the value held from each frame to the next. Returns the
    node."""
    node = create(parent, "box3d_constraint_properties", name)
    lines, output = source if isinstance(source, tuple) else (source, 0)
    node.setInput(1, lines, output)
    set_parm(node, "action", 0)  # Edit: only what is ticked
    set_parm(node, "constraintgroup", f"@constraint_name={constraint_name}")
    labels = [label.lower().replace(" ", "") for label in node.parm("constrainttype").menuLabels()]
    set_parm(node, "doconstrainttype", 1)
    set_parm(node, "constrainttype", labels.index(kind))
    if data_name != constraint_name:
        set_parm(node, "doconstraintname", 1)
        set_parm(node, "constraintname", data_name)
    written = {k: v for k, v in settings.items() if k not in NODE_ONLY}
    for key, value in written.items():
        parm = _setting_parm(node, kind, key)
        set_parm(node, f"add{parm}", 1)
        if value is None:
            continue
        if isinstance(value, Expr):
            node.parm(parm).setExpression(str(value), hou.exprLanguage.Hscript)
        else:
            set_parm(node, [parm], tuple(value) if isinstance(value, (tuple, list)) else value)
    for key, frames in (keys or {}).items():
        parm = node.parm(_setting_parm(node, kind, key))
        if parm is None or key not in written:
            raise SetupError(f"{node.path()}: no single setting {key!r} to key")
        parm.deleteAllKeyframes()
        for frame, value in frames:
            keyframe = hou.Keyframe()
            keyframe.setFrame(frame)
            keyframe.setValue(value)
            keyframe.setExpression("constant()", hou.exprLanguage.Hscript)
            parm.setKeyframe(keyframe)
    return node


def apply_joint_settings(sop, network, joints, keys=None):
    """The joints' settings, for the network node `network` (its lines' constraint_name the joints' last item). A
    Box3D joint's settings are written onto its lines by a Box3D Constraint Properties node each, chained after the
    network (properties_node): grouped by the line's constraint_name, the settings ticked in Edit mode, the Solver SOP's
    type read them with Attributes Replace Values on. The first joint of a type keeps its name as the type's Data Name
    on the SOP; the others' nodes rename their lines to it. SideFX's joint types (Glue ...) have no such node: their
    settings are the SOP's own, or on the lines of a wrangle. joints: [(relationship type, node name, {setting:
    value}, constraint_name)]; keys: {(constraint name, setting): [(frame, value)]}. Returns (the node, its output)
    to wire into the SOP's second input."""
    keys = keys or {}
    other = [j for j in joints if _joint_type(j[0]) not in PROPERTIES_TYPES]
    groups = _joint_groups(other)
    renames = _joint_settings(sop, groups, keys)
    code = _joint_wrangle(sop, groups, keys)
    if renames or code:
        types = create(network.parent(), "attribwrangle", "joint_types")
        types.setInput(0, network)
        set_parm(types, "class", 0)
        set_parm(types, "snippet", "".join(
            f'// {old} is one node of the Solver SOP with {new}: the same settings.\n'
            f'for (int i = 0; i < nprimitives(0); ++i)\n    if (prim(0, "constraint_name", i) == "{old}")\n'
            f'        setprimattrib(0, "constraint_name", i, "{new}");\n' for old, new in renames.items()) + code)
        network = types
    source = (network, 0)
    data_names = {}  # joint type -> the Data Name the Solver SOP has for it
    for type_name, node_name, settings, cname in joints:
        kind = _joint_type(type_name)
        if kind not in PROPERTIES_TYPES:
            continue
        first = kind not in data_names
        data_name = data_names.setdefault(kind, cname)
        if first:
            set_parm(sop, f"{kind}_dataname", cname)
        written = [k for k in settings if k not in NODE_ONLY]
        own_keys = {k: v for (n, k), v in keys.items() if n == cname}
        if written or settings.get("attributes_replace"):
            set_parm(sop, f"{kind}_attributes_replace", 1)  # the attributes are the values, not factors
        if not written and data_name == cname:
            if own_keys:
                raise SetupError(f"{cname}: keys {sorted(own_keys)} for a joint with no setting written")
            continue  # nothing to write, and the lines already have the Solver SOP's Data Name
        node = constraint_properties(network.parent(), f"{cname}_properties", source, kind, cname, data_name, settings,
                                     own_keys)
        source = (node, 1)
    return source


# The Solver SOP's input colours by index, as the asset's IN_* nulls: packed geometry white, constraints pink.
SOLVER_INPUT_COLORS = {0: (1.0, 1.0, 1.0), 1: (1.0, 0.6, 0.8)}


def solver_sop(pieces, network=None, joints=None, ground_field=None, parms=None):
    """The Box3D Solver SOP in the pieces' geometry object: the pieces (Pieces.finish) in its first input, the joints in
    its second, an Output SOP `OUT` after it (the object's output whatever the display flag). network: the constraint
    lines' wrangle (network_sop) and joints the settings for them (apply_joint_settings); ground_field: a HeightField
    SOP path, the SOP's Height Field ground; otherwise a Ground Box if the scene made one (ground), or no ground of
    its own: the scene's static pieces are the floor; parms: solver settings."""
    geo = pieces.geo
    sop = create(geo, "box3d_solver", "box3d_solver")
    sop.setInput(0, geo.node("OUT_pieces"))
    if network is not None:
        lines, output = apply_joint_settings(sop, hou.node(network), joints or [])
        sop.setInput(1, lines, output)
    box = pieces.ground_box
    if ground_field:
        set_parm(sop, "useground", 2)
        set_parm(sop, "groundheightfield", ground_field)
    elif box:
        set_parm(sop, "useground", 1)
        set_parm(sop, "groundsize", box["size"])
        set_parm(sop, "ground_pos", (0.0, box["top"], 0.0))
        for name in ("friction", "bounce", "rollingresistance"):
            if name in box["material"]:
                set_parm(sop, f"ground_{name}", float(box["material"][name]))
        if "tangentvelocity" in box["material"]:
            set_parm(sop, "ground_tangentvelocity", tuple(box["material"]["tangentvelocity"]))
    else:
        set_parm(sop, "useground", 0)
    for name, value in (parms or {}).items():
        set_parm(sop, name, value)
    out = create(geo, "output", "OUT")
    out.setInput(0, sop)
    display(out)
    return sop


def finish_scene(sop, frames, note, note_width=9.0, also_shown=()):
    """A scene's frame range, layout and notes (tidy), the Solver SOP's geometry object the one shown, with the
    geometry objects in `also_shown` (a height field's terrain_geo). Returns (the solver SOP, frames), what a scene
    builder returns."""
    geo = sop.parent()
    tidy(frames, note, geo, note_width=note_width, shown=[geo, *also_shown])
    return sop, frames


def layout_scene():
    """Lays out /obj and every network inside it (Houdini lays out only one level at a time: a SOP Solver's network
    inside the Solver SOP, an object made by a sample's own code), then puts each sticky note back to the left of its
    network's nodes. Run it after the last node is made: tidy() does, and make_examples.py again before saving, for
    what a sample builds after finish()."""
    obj = hou.node("/obj")
    for net in [obj] + [n for n in obj.allSubChildren() if n.isNetwork() and not inside_solver_sop(n)]:
        if net.children():
            net.layoutChildren()
        for note in net.stickyNotes():
            place_note_left(net, note)


def inside_solver_sop(node):
    """Whether `node` is a Box3D Solver SOP or a node inside one. Its networks keep the asset's own layout (the FORCES
    subnet's PRESOLVE / POSTSOLVE and their notes); a sample places what it adds there with `place_above`."""
    while node is not None:
        if node.type().name().startswith("box3d_solver"):
            return True
        node = node.parent()
    return False


def place_above(forces, output_name, chain, gap=1.5):
    """Places `chain` (nodes in a FORCES subnet, the first nearest the output) in a column above the subnet output
    called `output_name`, over the asset's own layout instead of an auto layout."""
    out = forces.node(output_name)
    x, y = out.position()
    for i, node in enumerate(chain, 1):
        node.setPosition(hou.Vector2(x, y + i * gap))


def tidy(frames, note, geo, note_width=9.0, shown=()):
    """Frame range, layout, hide the other geometry objects and add the sticky notes. shown: geometry objects to keep
    visible (the scene's); the inner note goes in `geo`, the scene's geometry object."""
    try:
        hou.playbar.setFrameRange(1, frames)
        hou.playbar.setPlaybackRange(1, frames)
    except hou.Error:
        hou.hscript(f"tset 0 {(frames - 1) / hou.fps()}")
    hou.setFrame(1)
    obj = hou.node("/obj")
    for node in obj.children():
        if node.type().name() == "geo" and node not in shown:
            node.setDisplayFlag(False)
    layout_scene()
    sticky = obj.createStickyNote("about_this_scene")
    fit_note(sticky, note_width, note.strip())
    place_note_left(obj, sticky)
    inner = geo.createStickyNote("how_it_works")
    fit_note(inner, 6.0,
             "The Box3D Solver SOP simulates the bodies you build in this object, plus any joints in its second "
             "input. Its tabs hold the world settings: substeps, gravity, sleeping, and how friction and bounce mix.")
    place_note_left(geo, inner)
