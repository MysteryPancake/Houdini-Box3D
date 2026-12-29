"""Helpers shared by the digital asset builders (make_packed_object.py, make_configure_sop.py,
make_solver_sop.py).

Not a build script: imported by the builders (run with hython, so this folder is on sys.path).
"""

import os
import re
import shutil
import tempfile

import hou


# Templates without a value: nothing to reference.
NO_VALUE = {hou.parmTemplateType.Folder, hou.parmTemplateType.FolderSet,
            hou.parmTemplateType.Separator, hou.parmTemplateType.Label,
            hou.parmTemplateType.Button}


def value_templates(entries):
    """Every template with a value under `entries`, recursing into folders."""
    out = []
    for pt in entries:
        if pt.type() == hou.parmTemplateType.Folder:
            out.extend(value_templates(pt.parmTemplates()))
        elif pt.type() not in NO_VALUE:
            out.append(pt)
    return out


def without_parmops(entries):
    """`entries` without the DOP Parameter Operation menus (parmop_<name>), recursing into folders."""
    out = []
    for pt in entries:
        if pt.name().startswith("parmop"):
            continue
        if pt.type() == hou.parmTemplateType.Folder:
            pt = pt.clone()
            pt.setParmTemplates(without_parmops(pt.parmTemplates()))
        out.append(pt)
    return out


def labels(node):
    """`node`'s parameters as "Label (name)", for the message when one is not found."""
    return ", ".join(sorted({f"{pt.label()} ({pt.name()})" for pt in node.parmTemplateGroup().entriesWithoutFolders()
                             if not pt.name().startswith("parmop") and pt.type() not in NO_VALUE}))


class AssetError(RuntimeError):
    """A problem that would leave an asset incomplete or wrong. It stops that asset's build, and make_assets.py names
    the asset, prints the message and fails the build."""


def warn(msg):
    """Prints a problem that still leaves a fully working asset, because the builder has another way to make it.
    Anything else is an AssetError."""
    print(f"asset build: WARNING: {msg}")


def expect(ok, msg):
    """An AssetError saying `msg` unless `ok`: what the builders' checks on a fresh instance of the asset use."""
    if not ok:
        raise AssetError(msg)


def edit_dialog_script(definition, input_labels, output_labels, handles=()):
    """Input / output labels, and `handles` (parameter, handle type, handle name, handle parameter) bindings, in the
    DialogScript (hou has no setter for them)."""
    section = definition.sections().get("DialogScript")
    if section is None:
        raise AssetError("no DialogScript section to set the input / output labels in")
    lines = [ln for ln in section.contents().splitlines()
             if not re.match(r"\s*(inputlabel|outputlabel|bindhandle)\b", ln)]
    extra = [f'    inputlabel\t{i + 1}\t"{lab}"' for i, lab in enumerate(input_labels)]
    extra += [f'    outputlabel\t{i + 1}\t"{lab}"' for i, lab in enumerate(output_labels)]
    extra += [f'    bindhandle {parm} {kind} "{name}" {hparm} ""' for parm, kind, name, hparm in handles]
    at = next((i + 1 for i, ln in enumerate(lines) if re.match(r"\s*label\b", ln)), 1)
    section.setContents("\n".join(lines[:at] + extra + lines[at:]) + "\n")


def uninstall(path):
    """Drops the asset file `path` from this session if it is loaded, under whatever spelling of its path."""
    def key(p):
        return os.path.normcase(os.path.realpath(p))
    for loaded in hou.hda.loadedFiles():
        if key(loaded) == key(path):
            hou.hda.uninstallFile(loaded)


def install_checked(out_path, make):
    """Replaces the asset file `out_path` only with one that passed its checks. `make(path)` builds the asset in the file
    `path`, in a temporary folder, and checks it there; if it raises, `out_path` stays as it was."""
    folder = tempfile.mkdtemp(prefix="box3d_asset_")
    built = os.path.join(folder, os.path.basename(out_path))
    incoming = out_path + ".new"  # not .hda: Houdini loads every .hda in the folder
    try:
        uninstall(out_path)  # or its definition could be the one that is checked
        make(built)
        for definition in hou.hda.definitionsInFile(built):
            used = definition.nodeType().definition().libraryFilePath()
            expect(os.path.realpath(used) == os.path.realpath(built),
                   f"check: {definition.nodeTypeName()} was checked from {used}, not from the new file")
        os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
        shutil.copyfile(built, incoming)
        os.replace(incoming, out_path)
    finally:
        hou.hipFile.clear(suppress_save_prompt=True)  # no instances left when their definition goes
        uninstall(built)
        if os.path.exists(incoming):
            os.remove(incoming)
        shutil.rmtree(folder, ignore_errors=True)


def create_asset(sub, out_path, type_name, label, min_inputs, max_inputs):
    """Makes the subnet `sub` the digital asset `type_name` in the new file `out_path`. Returns the asset node."""
    return sub.createDigitalAsset(name=type_name, hda_file_name=out_path, description=label,
                                  min_num_inputs=min_inputs, max_num_inputs=max_inputs)


def first_sentence(text):
    """The first sentence of a help text (up to a full stop or semicolon), else all of it."""
    m = re.match(r"(.+?[.;])(\s|$)", text or "")
    return m.group(1) if m else (text or "")


def create(parent, type_names, name):
    """Creates a node of the first of `type_names` (one name, or a list to try in order: the node
    type differs between Houdini versions) that exists in `parent`."""
    last = None
    for t in [type_names] if isinstance(type_names, str) else type_names:
        try:
            return parent.createNode(t, name)
        except hou.OperationFailed as err:
            last = err
    raise AssetError(f"none of the node types {type_names} exist in {parent.path()}: {last}")


def connect(node, inputs):
    """Wires `inputs` into `node`'s inputs from the first on: each a node, or (node, output index)."""
    for i, source in enumerate(inputs):
        if isinstance(source, tuple):
            node.setInput(i, *source)
        else:
            node.setInput(i, source)


def wrangle(parent, name, inputs, snippet, run_over="point", double=False):
    """An Attribute Wrangle SOP `name` in `parent` running the VEX `snippet` over `run_over` (point, primitive, vertex,
    detail) of the first of `inputs`. `double`: 64-bit VEX, as Auto rounds P to float and a piece far from the origin
    would move."""
    node = create(parent, "attribwrangle", name)
    connect(node, inputs)
    node.parm("class").set(run_over)
    node.parm("snippet").set(snippet)
    if double:
        node.parm("vex_precision").set("64")
    return node


def switch(parent, name, inputs, expr=None):
    """A Switch (SOP or DOP) `name` in `parent` picking one of `inputs` by the HScript expression `expr`: false is the
    first, true the second."""
    node = create(parent, "switch", name)
    connect(node, inputs)
    if expr is not None:
        set_parm(node, "input", expr=expr)
    return node


def find_node(parent, path):
    """The node at `path` inside `parent`."""
    node = parent.node(path)
    if node is None:
        raise AssetError(f"no {path} inside {parent.path()}")
    return node


def find_parm(node, name):
    """`node`'s parameter `name`."""
    p = node.parm(name)
    if p is None:
        raise AssetError(f"{node.path()} has no parameter {name}; its parameters: {labels(node)}")
    return p


def set_parm(node, name, value=None, expr=None, lang=hou.exprLanguage.Hscript):
    """Sets `node`'s parameter `name` to `value`, or to the expression `expr`."""
    p = find_parm(node, name)
    if expr is not None:
        p.setExpression(expr, lang)
    else:
        p.set(value)


def find_tuple(node, name):
    """`node`'s parameter tuple `name`."""
    pt = node.parmTuple(name)
    if pt is None:
        raise AssetError(f"{node.path()} has no parameter {name}; its parameters: {labels(node)}")
    return pt


def set_named(node, name, value):
    """Sets `node`'s parameter tuple `name` (a single value for a tuple of one)."""
    find_tuple(node, name).set(value if isinstance(value, (tuple, list)) else (value,))


def own_expression(p):
    """The parameter `p`'s expression, or "" when it has none."""
    try:
        return p.expression()
    except hou.OperationFailed:
        return ""


def channel_reference(p):
    """The expression of the parameter `p`, which has to be linked to the asset by now."""
    expr = own_expression(p)
    if not expr:
        raise AssetError(f"{p.path()} is not a channel reference")
    return expr


def set_menu(node, name, token):
    """Sets `node`'s menu `name` to the item `token`."""
    set_token(find_parm(node, name), token)


def set_token(p, token):
    """Sets the menu parameter `p` to its item `token`."""
    if p.parmTemplate().type() == hou.parmTemplateType.String:
        p.set(token)
        return
    items = list(p.menuItems())
    if token not in items:
        raise AssetError(f"{p.path()}: no {token!r} item in {items}")
    p.set(items.index(token))


def attribute_create(parent, name, entries, cls="point", write=True):
    """An Attribute Create SOP in `parent` making `cls` attributes: entries are (name, "int" | "float" | "vector" |
    "string", value expressions, one per component, or None for the default 0). A string's value is one HScript
    expression. With `write` every element gets the value (an existing attribute is replaced); without it the
    attribute is only made where it is missing and an existing one keeps its values (a string's value is not applied
    that way: use `write` and a Switch that skips the node when the attribute exists)."""
    node = parent.createNode("attribcreate::2.0", name)
    node.parm("numattr").set(len(entries))
    for i, (attr, kind, values) in enumerate(entries, 1):
        node.parm(f"name{i}").set(attr)
        set_menu(node, f"class{i}", cls)
        set_menu(node, f"type{i}", "index" if kind == "string" else kind)
        set_menu(node, f"existing{i}", "replace" if write else "better")
        node.parm(f"writevalues{i}").set(1 if write else 0)
        if kind == "string":
            if values:
                node.parm(f"string{i}").setExpression(values[0], hou.exprLanguage.Hscript)
            continue
        for c, expr in enumerate(values or [], 1):
            node.parm(f"value{i}v{c}").setExpression(expr, hou.exprLanguage.Hscript)
    return node


def set_operation(node, name, token):
    """Sets the Parameter Operation menu of `node`'s parameter `name` (parmop_<name>) to `token`, as
    set_operations does for all of them."""
    set_menu(node, f"parmop_{name}", token)


def set_operations(node, token):
    """Sets every Parameter Operation menu (parmop_*) of `node` to the item `token` (default / initial / always /
    never).

    A new DOP data node starts at Use Default and a channel reference does not switch it to Set
    Initial, so without this the node keeps its built-in defaults whatever the referenced values."""
    for p in node.parms():
        if p.name().startswith("parmop"):
            set_token(p, token)


def menu_token_expr(parm, cond, on_token, off_token):
    """Drives the menu `parm` with an HScript expression: the item `on_token` while `cond` is true, else
    `off_token`."""
    items = list(parm.menuItems())
    if on_token not in items or off_token not in items:
        raise AssetError(f"{parm.path()}: no items {on_token!r} / {off_token!r} in {items}")
    if parm.parmTemplate().type() == hou.parmTemplateType.String:
        expr = f'ifs({cond}, "{on_token}", "{off_token}")'
    else:
        expr = f"if({cond}, {items.index(on_token)}, {items.index(off_token)})"
    parm.setExpression(expr, hou.exprLanguage.Hscript)


TAB_SUBMENU = "Box3D"  # the Tab menu folder every Box3D asset is listed under

# The asset's Tools.shelf section, as SideFX's assets: the Tab menu tool for the asset's network type, in
# TAB_SUBMENU. `{ctx}` is DOP or SOP, `{utils}` doptoolutils or soptoolutils.
TOOLS_SHELF = """<?xml version="1.0" encoding="UTF-8"?>
<shelfDocument>
  <tool name="$HDA_DEFAULT_TOOL" label="$HDA_LABEL" icon="$HDA_ICON">
    <toolMenuContext name="viewer">
      <contextNetType>{ctx}</contextNetType>
    </toolMenuContext>
    <toolMenuContext name="network">
      <contextOpType>$HDA_TABLE_AND_NAME</contextOpType>
    </toolMenuContext>
    <toolSubmenu>{submenu}</toolSubmenu>
    <script scriptType="python"><![CDATA[import {utils}

{utils}.genericTool(kwargs, '$HDA_NAME')]]></script>
  </tool>
</shelfDocument>
"""


# The menus behind the little arrow beside a group or attribute field (the Python Module of every asset, called by
# the fields' menu scripts as kwargs["node"].hm().buildGroupMenu(...)). They list what the connected geometry has:
# its groups (points, primitives, vertices, edges) or attributes (any class, optionally only numbers), plus `extra`
# names. A field that takes several names toggles each one in or out of the list.
MENU_SOURCE = """
def _menu_geometry(node, index):
    inputs = node.inputs()
    if index >= len(inputs) or inputs[index] is None:
        return None
    connectors = node.inputConnectors()
    out = connectors[index][0].outputIndex() if index < len(connectors) and connectors[index] else 0
    try:
        return inputs[index].geometry(out)
    except hou.Error:
        return None


def _menu_items(names):
    return [x for name in sorted(set(names)) for x in (name, name)]


def buildGroupMenu(kwargs, index=0, kinds="point prim"):
    geo = _menu_geometry(kwargs["node"], index)
    if geo is None:
        return []
    getters = {"point": geo.pointGroups, "prim": geo.primGroups, "vertex": geo.vertexGroups, "edge": geo.edgeGroups}
    names = []
    for kind in kinds.split():
        names += [g.name() for g in getters[kind]()]
    return _menu_items(names)


def buildAttribMenu(kwargs, index=0, classes="point", numeric=False, extra="", skip="", source=""):
    node = kwargs["node"]
    if source.startswith("parm:"):
        sop = hou.node(node.evalParm(source[5:]))
        geo = sop.geometry() if sop else None
    elif source == "output":
        geo = node.geometry()
    else:
        geo = _menu_geometry(node, index)
    names = extra.split()
    if geo is not None:
        getters = {"point": geo.pointAttribs, "prim": geo.primAttribs, "vertex": geo.vertexAttribs,
                   "global": geo.globalAttribs}
        for kind in classes.split():
            for attrib in getters[kind]():
                if numeric and (attrib.size() != 1 or attrib.dataType() not in (hou.attribData.Float,
                                                                                 hou.attribData.Int)):
                    continue
                names.append(attrib.name())
    hidden = skip.split()
    return _menu_items([n for n in names if not n.startswith("__") and n not in hidden])


def buildScaleAttribMenu(kwargs):
    node = kwargs["node"]
    names = []
    for index, cls in ((1, "prim"), (0, "point"), (2, "point")):
        geo = _menu_geometry(node, index)
        if geo is None:
            continue
        attribs = geo.primAttribs() if cls == "prim" else geo.pointAttribs()
        names += [a.name() for a in attribs if a.size() == 1 and a.dataType() in (hou.attribData.Float,
                                                                                  hou.attribData.Int)]
    return _menu_items([n for n in names if not n.startswith("__")])


def buildConstraintNameMenu(kwargs, index=1):
    node = kwargs["node"]
    names = [p.eval() for p in node.parms() if p.name().endswith("_dataname")]
    geo = _menu_geometry(node, index)
    if geo is not None and geo.findPrimAttrib("constraint_name") is not None:
        names += [v for v in geo.primStringAttribValues("constraint_name") if v]
    return _menu_items(names)


def buildCollisionGroupMenu(kwargs, index=0, excludeOwn=False):
    node = kwargs["node"]
    geo = _menu_geometry(node, index)
    names = set()
    if geo is not None and geo.findPointAttrib("collisiongroup") is not None:
        names.update(v for v in geo.pointStringAttribValues("collisiongroup") if v)
    number = str(kwargs.get("script_multiparm_index", ""))
    own = ""
    for parm in node.parms():
        name = parm.name()
        if not name.startswith("collisiongroup") or not name[14:].isdigit():
            continue
        toggle = node.parm("add" + name)
        enable = node.parm("enable" + name[14:])
        if (toggle is not None and not toggle.eval()) or (enable is not None and not enable.eval()):
            continue
        value = parm.eval()
        if name[14:] == number:
            own = value
        if value:
            names.add(value)
    if excludeOwn:
        names.discard(own)
    return _menu_items(names)
"""


def menu_script(template, call, toggle=True):
    """Gives a string parameter the menu beside its field: `call` is a function of MENU_SOURCE with its arguments
    (called with kwargs first). `toggle`: each pick is added to / removed from the list, else it replaces it."""
    # One line, so Houdini evaluates it as an expression: a `return` on a single line is a syntax error there.
    template.setItemGeneratorScript(f"kwargs['node'].hm().{call}")
    template.setItemGeneratorScriptLanguage(hou.scriptLanguage.Python)
    template.setMenuType(hou.menuType.StringToggle if toggle else hou.menuType.StringReplace)
    return template


def group_menu(template, index=0, kinds="point prim"):
    """`template` lists the groups (`kinds`: point, prim, vertex, edge) of input `index`."""
    return menu_script(template, f"buildGroupMenu(kwargs, {index}, {kinds!r})")


def attrib_menu(template, index=0, classes="point", toggle=True, **options):
    """`template` lists the attributes (`classes`: point, prim, vertex, global) of input `index`. options:
    numeric (single numbers only), extra (more names), skip (names left out), source ("output": the node's own
    output; "parm:<name>": the SOP that parameter names)."""
    args = "".join(f", {k}={v!r}" for k, v in options.items())
    return menu_script(template, f"buildAttribMenu(kwargs, {index}, {classes!r}{args})", toggle)


def add_python_module(definition, extra=""):
    """The asset's Python Module: the network editor hooks and isVellumNode() true, which makes the viewer
    connect a new node's inputs automatically (as RBD's SOPs do), the group and attribute menus (MENU_SOURCE),
    plus `extra` source."""
    code = ("if hou.isUIAvailable():\n"
            "    from nodegraphvellumutils import setSelectPosContextData, isPassThroughConnection, "
            "createEventHandler\n"
            "\n"
            "def isVellumNode():\n"
            "    return True\n")
    code += MENU_SOURCE
    if extra:
        code += "\n" + extra
    definition.addSection("PythonModule", code)
    definition.setExtraFileOption("PythonModule/IsPython", True)
    definition.setExtraFileOption("PythonModule/IsScript", True)


def show_in_toolbar(*templates):
    """Parameters shown in the operator toolbar across the top of the viewer while the node is active (Type
    Properties' Show parm in > Main & Tool Dialogs + Toolbox, "export all" in the DialogScript). hou has no
    public setter for the export level."""
    for pt in templates:
        pt._setExportLevel(3)


def add_viewer_state(definition, state_name, source_file):
    """An embedded Python viewer state: `source_file` (beside the scripts) as the ViewerStateModule, `state_name`
    as the Node tab's default state, and the sections Houdini keeps for it."""
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), source_file), encoding="utf-8") as f:
        module = f.read()
    sections = {
        "ViewerStateModule": module,
        "DefaultState": state_name,
        "ViewerStateName.orig": state_name,  # what the uninstall script falls back to
        "ViewerStateInstall": "__import__('viewerstate.utils', fromlist=[None]).register_pystate_embedded(kwargs['type'])",
        "ViewerStateUninstall": "__import__('viewerstate.utils', fromlist=[None]).unregister_pystate_embedded(kwargs['type'])",
    }
    for name, contents in sections.items():
        definition.addSection(name, contents)
    for name in ("ViewerStateModule", "ViewerStateInstall", "ViewerStateUninstall"):
        definition.setExtraFileOption(f"{name}/IsPython", True)
        definition.setExtraFileOption(f"{name}/IsViewerState", True)
        definition.setExtraFileOption(f"{name}/IsScript", True)


def set_tab_submenu(definition):
    """Lists the asset under TAB_SUBMENU in the Tab menu (its Tools.shelf section)."""
    ctx = definition.nodeTypeCategory().name().upper()  # "Dop" / "Sop"
    utils = {"DOP": "doptoolutils", "SOP": "soptoolutils"}[ctx]
    definition.addSection("Tools.shelf", TOOLS_SHELF.format(ctx=ctx, utils=utils, submenu=TAB_SUBMENU))


def set_message_nodes(asset, paths):
    """The asset's Message Nodes (Node tab of its Type Properties): the nodes inside, as paths relative to
    `asset`, whose errors and warnings show on the asset itself. Without them a message from inside only
    shows after diving in."""
    missing = [path for path in paths if asset.node(path) is None]
    if missing:
        raise AssetError(f"no {', '.join(missing)} inside the asset for Message Nodes")
    asset.type().definition().addSection("MessageNodes", " ".join(paths))


def pull(entries, pred):
    """(`entries` without the templates `pred` picks, recursing into folders; the templates picked)."""
    kept, picked = [], []
    for pt in entries:
        if pred(pt):
            picked.append(pt)
            continue
        if pt.type() == hou.parmTemplateType.Folder:
            pt = pt.clone()
            inner, more = pull(pt.parmTemplates(), pred)
            pt.setParmTemplates(inner)
            picked += more
        kept.append(pt)
    return kept, picked


def collapsible(name, label, contents, open_folder=True, header_toggle=None):
    """A collapsible folder with RBD Bullet Solver's tags: group_type collapsible, group_default 1 when
    `open_folder`, and `header_toggle` (a toggle's name) as its header checkbox."""
    tags = {"group_type": "collapsible"}
    if open_folder:
        tags["group_default"] = "1"
    if header_toggle:
        tags["sidefx::header_toggle"] = header_toggle
    return hou.FolderParmTemplate(name, label, contents, folder_type=hou.folderType.Collapsible, tags=tags)


def tidy(net, row_gap=1.1, margin=0.5, items=None, apply=True):
    """Lays out the nodes of `net` top to bottom in rows, instead of `layoutChildren`.

    A node sits one row below its lowest input (an input that feeds nothing but a deep node is pulled
    down next to it). A wire that skips rows gets a hidden stop in each row it crosses, so rows are
    ordered to cut crossings and nothing is drawn through a node. Each node is centred under its
    inputs, with room for the name drawn to its right. Nodes with no wires go in a column to the
    right. The subnet's own inputs, if any, are placed with the other nodes."""
    if items is None:
        items = list(net.children())
        try:
            items = list(net.indirectInputs()) + items
        except (AttributeError, hou.Error):
            pass
    if not items:
        return {}
    count = len(items)
    index = {it.path(): i for i, it in enumerate(items)}

    parents = [[] for _ in items]
    for i, it in enumerate(items):
        if not hasattr(it, "inputConnections"):
            continue
        for conn in it.inputConnections():
            src = conn.inputItem() if hasattr(conn, "inputItem") else conn.inputNode()
            j = index.get(src.path()) if src is not None else None
            if j is not None and j != i and j not in parents[i]:
                parents[i].append(j)
    children = [[] for _ in items]
    for i, ps in enumerate(parents):
        for j in ps:
            children[j].append(i)

    # Rows: longest path from a source, then sources pulled down to just above their first user.
    layer = [None] * count

    def depth(i, active):
        if layer[i] is not None:
            return layer[i]
        if i in active:
            return 0  # a loop: ignore the wire
        active.add(i)
        layer[i] = 1 + max((depth(j, active) for j in parents[i]), default=-1)
        active.discard(i)
        return layer[i]

    for i in range(count):
        depth(i, set())
    for i in range(count):
        if not parents[i] and children[i]:
            layer[i] = min(layer[c] for c in children[i]) - 1
    low = min(layer)
    layer = [row - low for row in layer]

    loose = [i for i in range(count) if not parents[i] and not children[i]]
    main = [i for i in range(count) if i not in loose]

    # Hidden stops for wires that skip rows (ids from `count` up).
    for c in list(main):
        for k, p in enumerate(list(parents[c])):
            if layer[c] - layer[p] <= 1:
                continue
            children[p].remove(c)
            previous = p
            for row in range(layer[p] + 1, layer[c]):
                stop = len(layer)
                layer.append(row)
                parents.append([previous])
                children.append([])
                children[previous].append(stop)
                previous = stop
            children[previous].append(c)
            parents[c][k] = previous
    everyone = main + list(range(count, len(layer)))
    rows = {}
    for i in everyone:
        rows.setdefault(layer[i], []).append(i)
    row_ids = sorted(rows)

    order = {}

    def renumber(row):
        for k, i in enumerate(rows[row]):
            order[i] = k

    for row in row_ids:
        renumber(row)

    def sweep(rows_in_order, links):
        for row in rows_in_order:
            def bary(i):
                near = [order[j] for j in links[i]]
                return sum(near) / len(near) if near else order[i]
            rows[row].sort(key=bary)
            renumber(row)

    def crossings(upper):
        """Wire crossings between row `upper` and the row below it."""
        wires = [(order[p], order[c]) for c in rows.get(upper + 1, []) for p in parents[c]]
        return sum(1 for a in range(len(wires)) for b in range(a + 1, len(wires))
                   if (wires[a][0] - wires[b][0]) * (wires[a][1] - wires[b][1]) < 0)

    def swap_pass():
        for row in row_ids:
            members = rows[row]
            for k in range(len(members) - 1):
                before = crossings(row - 1) + crossings(row)
                members[k], members[k + 1] = members[k + 1], members[k]
                renumber(row)
                if crossings(row - 1) + crossings(row) >= before:
                    members[k], members[k + 1] = members[k + 1], members[k]
                    renumber(row)

    for _ in range(8):
        sweep(row_ids[1:], parents)
        sweep(reversed(row_ids[:-1]), children)
    for _ in range(4):
        swap_pass()

    # Columns: packed with room for each name, then pulled under the inputs and over the users.
    def size(i):
        if i >= count:
            return 0.6
        try:
            w = items[i].size()[0]
        except (AttributeError, hou.Error):
            w = 1.0
        return w + 0.5 + 0.11 * len(items[i].name())

    centre = {}
    for row in row_ids:
        x = 0.0
        for i in rows[row]:
            centre[i] = x + size(i) / 2
            x += size(i)
        for i in rows[row]:
            centre[i] -= x / 2

    def place(row, links):
        members = rows[row]
        want = []
        for i in members:
            near = [centre[j] for j in links[i]]
            want.append(sum(near) / len(near) if near else centre[i])
        pos = []
        for k, i in enumerate(members):
            lo = pos[-1] + (size(members[k - 1]) + size(i)) / 2 if k else want[k]
            pos.append(max(want[k], lo))
        shift = sum(p - w for p, w in zip(pos, want)) / len(pos)
        for i, p in zip(members, pos):
            centre[i] = p - shift

    for _ in range(6):
        for row in row_ids[1:]:
            place(row, parents)
        for row in reversed(row_ids[:-1]):
            place(row, children)

    left = min((centre[i] - size(i) / 2 for i in everyone), default=0.0)
    placed = {}
    for i in main:
        w = items[i].size()[0] if hasattr(items[i], "size") else 1.0
        placed[i] = (centre[i] - left - w / 2, -layer[i] * row_gap)
    right = max((centre[i] - left + size(i) / 2 for i in everyone), default=0.0) + margin
    for k, i in enumerate(loose):
        placed[i] = (right if main else 0.0, -k * row_gap)
    if apply:
        for i, (x, y) in placed.items():
            items[i].setPosition(hou.Vector2(x, y))
    return {items[i].path(): (x, y) for i, (x, y) in placed.items()}


def layout(net, rows, gap=2.0, row_gap=1.1, colors=None):
    """Lays out `net` by hand in labelled boxes. `rows` is a list of rows, each a list of boxes
    `(title, names)` or `(title, names, options)`, placed left to right, rows top to bottom (flow runs
    down the page). A name is a node's name, or `#0`, `#1` ... for a subnet's inputs. Inside a box the
    nodes are laid out by `tidy`; options: `grid` (columns) puts the nodes in a grid in the order given, `color`
    is an RGB tuple. A node named in no box goes in an extra box at the end, with a warning."""
    inputs = []
    try:
        inputs = list(net.indirectInputs())
    except (AttributeError, hou.Error):
        pass

    def find(name):
        if name.startswith("#"):
            k = int(name[1:])
            return inputs[k] if k < len(inputs) else None
        return net.node(name)

    listed = set()
    boxes = []
    for r, row in enumerate(rows):
        for spec in row:
            title, names = spec[0], spec[1]
            options = spec[2] if len(spec) > 2 else {}
            members = []
            for name in names:
                item = find(name)
                if item is None:
                    continue  # not in this build (a node type that does not exist here)
                members.append(item)
                listed.add(item.path())
            if members:
                boxes.append((r, title, members, options))
    rest = [c for c in net.children() if c.path() not in listed]
    if rest:
        warn(f"{net.path()}: in no box of b3d_layouts.py, so put in one named Other: {', '.join(c.name() for c in rest)}")
        boxes.append((len(rows), "Other", rest, {}))

    def label_width(item):
        return item.size()[0] + 0.5 + 0.11 * len(item.name())

    # Each box laid out on its own: (positions relative to its top-left, width, height).
    laid = []
    for r, title, members, options in boxes:
        columns = options.get("grid")
        if columns:
            cell = max(label_width(m) for m in members) + 0.4
            local = {m.path(): ((k % columns) * cell, -(k // columns) * row_gap) for k, m in enumerate(members)}
        else:
            local = tidy(net, row_gap=row_gap, items=members, apply=False)
        width = max(local[m.path()][0] + label_width(m) for m in members)
        height = -min(y for _, y in local.values()) + 0.5
        laid.append((r, title, members, options, local, width, height))

    by_row = {}
    for entry in laid:
        by_row.setdefault(entry[0], []).append(entry)
    pad = 0.8  # between a box's edge and its nodes
    y = 0.0
    for r in sorted(by_row):
        x = 0.0
        tallest = 0.0
        for _, title, members, options, local, width, height in by_row[r]:
            for m in members:
                px, py = local[m.path()]
                m.setPosition(hou.Vector2(x + pad + px, y - pad - 0.6 + py))
            box = net.createNetworkBox()
            box.setComment(title)
            color = options.get("color") or (colors or {}).get(title)
            if color:
                box.setColor(hou.Color(color))
            for m in members:
                try:
                    box.addItem(m)
                except hou.Error:
                    pass
            box.fitAroundContents()
            # Names are drawn right of their nodes and the title along the top: make the box wide enough.
            need = max(m.position()[0] + label_width(m) for m in members) + 0.4 - box.position()[0]
            need = max(need, 0.2 * len(title) + 1.5)
            if box.size()[0] < need:
                box.setSize(hou.Vector2(need, box.size()[1]))
            x += width + 2 * pad + gap
            tallest = max(tallest, height + 2 * pad + 0.6)
        y -= tallest + gap
