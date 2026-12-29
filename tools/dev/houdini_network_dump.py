"""
Houdini Network Dumper
======================
Recursively dumps a node (e.g. the RBD Bullet Solver SOP) and everything inside it
to a single text file, so the network can be read and understood offline.

What gets written:
  * Root HDA info: library, version, full parameter interface (folders, defaults,
    hide/disable conditions, callbacks) and text sections (PythonModule, OnCreated, Help...)
  * A hierarchy tree of every node in the asset
  * Node type usage counts
  * For every network (subnet / dopnet / vopnet / HDA contents):
      - an ASCII picture of the node layout (top = top of network editor)
      - network boxes, sticky notes, dots, subnet inputs
      - the full wiring list (src[out] -> dst[in], with input labels)
      - for each node: type, flags, position, colour, comment, inputs/outputs,
        node references/dependents, and every NON-DEFAULT parameter
        (expressions, VEX snippets, Python code, ramps, channel refs, node-path refs)

How to run:
  1. Select the node to dump (e.g. an RBD Bullet Solver SOP) in the network editor.
     If nothing is selected you'll be offered a temporary rbdbulletsolver to dump.
  2. Paste this file into Windows > Python Source Editor and hit Apply,
     or put it on a shelf tool. A file dialog asks where to save the txt.
  3. In hython: import houdini_network_dump as d; d.main("/obj/geo1/rbdbulletsolver1", "/tmp/dump.txt")

By default it works on a temporary COPY of your node (unlocked, then deleted),
so your scene's HDA stays locked and untouched.

A part that cannot be read (a parameter, a node, a wire) is written as <... not read: why>, and all of them are listed
again at the end. The rest is still dumped.
"""

import contextlib
import datetime
import os

import hou

# ----------------------------------------------------------------------------- config
FALLBACK_NODE_TYPE = "rbdbulletsolver"  # created temporarily if nothing is selected
WORK_ON_COPY = True                     # dump a temporary copy so your scene isn't modified
UNLOCK_HDAS = True                      # allow editing of contents (root + all nested HDAs)
MAX_DEPTH = 60                          # recursion limit into subnetworks
MAX_STRING_INLINE = 160                 # longer / multiline strings are written as blocks
DUMP_ROOT_HDA_SECTIONS = True           # PythonModule, OnCreated, Help, ...
DUMP_ROOT_INTERFACE = True              # parameter interface of the root HDA
DUMP_NESTED_HDA_SECTIONS = False        # also dump sections of every nested HDA type
MAX_SECTION_CHARS = 200000
ASCII_X_SCALE = 7.0                     # characters per network unit (horizontal)
ASCII_Y_SCALE = 1.0                     # text rows per network unit (vertical)
ASCII_LABEL_LEN = 22

SKIP_SECTIONS_PREFIX = ("Contents", "Icon", "InternalFileOptions", "ExtraFileOptions",
                        "TypePropertiesOptions", "DescriptiveParmName")
SKIP_SECTIONS_EXT = (".png", ".svg", ".jpg", ".jpeg", ".gif", ".pic", ".rat", ".bgeo",
                     ".bgeo.sc", ".hda", ".otl", ".gz", ".sc", ".bin")


# ----------------------------------------------------------------------------- helpers
class Dumper(object):
    def __init__(self, root, source_node, originally_locked, still_locked=()):
        self.root = root
        self.source = source_node
        self.orig_locked = originally_locked
        self.lines = []
        self.nested_defs = {}
        self.not_read = ["contents of %s" % what for what in still_locked]

    # ---- output
    def w(self, s=""):
        self.lines.append(s)

    def block(self, text, indent="      | "):
        for ln in str(text).splitlines() or [""]:
            self.lines.append(indent + ln)

    def header(self, title, char="="):
        self.w("")
        self.w(char * 100)
        self.w(title)
        self.w(char * 100)

    @contextlib.contextmanager
    def reading(self, what, indent="    "):
        """Around the reading of one part of the dump: a failure loses that part alone, and is written in its place."""
        try:
            yield
        except hou.OperationInterrupted:  # Escape stops the dump
            raise
        except Exception as e:  # noqa: BLE001 - whatever it is, it is in the dump
            why = " ".join(str(e).split())
            self.not_read.append("%s: %s: %s" % (what, type(e).__name__, why))
            self.w("%s<%s not read: %s: %s>" % (indent, what, type(e).__name__, why))

    # ---- naming
    def rel(self, item):
        """Path relative to the dumped root (absolute if outside it)."""
        if item is None:
            return "<none>"
        p = item.path()
        rp = self.root.path()
        if p == rp:
            return "<ROOT>"
        if p.startswith(rp + "/"):
            return p[len(rp) + 1:]
        return p

    def item_desc(self, item):
        if item is None:
            return "<none>"
        if isinstance(item, hou.SubnetIndirectInput):
            return "<subnet input #%d>" % (item.number() + 1)
        if isinstance(item, hou.NetworkDot):
            return "<dot %s>" % item.name()
        if isinstance(item, hou.Node):
            return item.name()
        return str(item)

    # ---- small formatters
    @staticmethod
    def fnum(v):
        if isinstance(v, float):
            s = ("%.6f" % v).rstrip("0").rstrip(".")
            return s if s not in ("", "-0") else "0"
        return str(v)

    @staticmethod
    def flags(n):
        out = []
        for label, fn in (("DISPLAY", "isDisplayFlagSet"), ("RENDER", "isRenderFlagSet"),
                          ("BYPASS", "isBypassed"), ("TEMPLATE", "isTemplateFlagSet"),
                          ("HARDLOCK", "isHardLocked"), ("SOFTLOCK", "isSoftLocked"),
                          ("UNLOAD", "isUnloadFlagSet")):
            f = getattr(n, fn, None)  # not every kind of node has every flag
            if f is not None and f():
                out.append(label)
        return out

    @staticmethod
    def subnet_inputs(net):
        try:
            return net.indirectInputs()
        except hou.InvalidNodeType:  # not a subnet: a DOP network, a VOP network, ...
            return ()

    # ------------------------------------------------------------------ parameters
    def fmt_parm(self, p):
        t = p.parmTemplate()
        ttype = t.type()
        kfs = p.keyframes()
        if kfs:
            try:
                lang, expr = p.expressionLanguage().name(), p.expression()
            except hou.OperationFailed:  # keys that hold values, no expression
                lang, expr = "?", "?"
            if len(kfs) == 1:
                return "EXPR(%s): %s" % (lang, expr)
            return "ANIMATED %d keys, first EXPR(%s): %s" % (len(kfs), lang, expr)

        if ttype == hou.parmTemplateType.Ramp:
            r = p.evalAsRamp()
            basis = [b.name() for b in r.basis()]
            keys = [self.fnum(k) for k in r.keys()]
            vals = r.values()
            if vals and isinstance(vals[0], tuple):
                vals = ["(" + ",".join(self.fnum(c) for c in v) + ")" for v in vals]
            else:
                vals = [self.fnum(v) for v in vals]
            return "RAMP basis=%s keys=[%s] values=[%s]" % (basis, ", ".join(keys), ", ".join(vals))

        if ttype == hou.parmTemplateType.String:
            return p.unexpandedString()

        if ttype == hou.parmTemplateType.Menu:
            return "%s (index %s)" % (p.evalAsString(), p.eval())

        return self.fnum(p.eval())

    def is_skippable_template(self, t):
        ttype = t.type()
        if ttype in (hou.parmTemplateType.FolderSet, hou.parmTemplateType.Separator,
                     hou.parmTemplateType.Label, hou.parmTemplateType.Button):
            return True
        if ttype == hou.parmTemplateType.Folder:
            return t.folderType() not in (hou.folderType.MultiparmBlock,
                                          hou.folderType.ScrollingMultiparmBlock,
                                          hou.folderType.TabbedMultiparmBlock)
        return False

    def dump_parms(self, node):
        before = len(self.lines)
        for pt in node.parmTuples():
            with self.reading("parameter %s/%s" % (self.rel(node), pt.name())):
                self.dump_parm(node, pt)
        if len(self.lines) == before:
            self.w("    (all parameters at default)")

    def dump_parm(self, node, pt):
        t = pt.parmTemplate()
        if self.is_skippable_template(t):
            return
        # ramp point sub-parms are noise: the ramp line covers them
        parent = pt[0].parentMultiParm()
        if parent is not None and parent.parmTemplate().type() == hou.parmTemplateType.Ramp:
            return
        if pt.isAtDefault():
            return

        vals = [self.fmt_parm(p) for p in pt]
        extras = []
        # channel references to other parms
        for p in pt:
            rp = p.getReferencedParm()
            if rp is not None and rp.path() != p.path():
                extras.append("chref %s -> %s/%s" % (p.name(), self.rel(rp.node()), rp.name()))
        # node paths in string parms
        if t.type() == hou.parmTemplateType.String:
            for v in vals:
                vv = v.strip()
                if vv and "\n" not in vv and len(vv) < 300 and vv[0] in "/." and "`" not in vv:
                    target = node.node(vv)
                    if target is not None:
                        extras.append("node ref -> %s" % self.rel(target))
        spare = " [spare]" if pt[0].isSpare() else ""

        label = t.label()
        name = pt.name()
        if len(vals) == 1:
            v = vals[0]
            if "\n" in v or len(v) > MAX_STRING_INLINE:
                self.w("    %s '%s'%s =" % (name, label, spare))
                self.block(v)
            else:
                self.w("    %s '%s'%s = %s" % (name, label, spare, v))
        else:
            self.w("    %s '%s'%s = (%s)" % (name, label, spare, ", ".join(vals)))
        for e in extras:
            self.w("        ^ %s" % e)

    # ------------------------------------------------------------------ interface
    def dump_templates(self, templates, depth=1):
        ind = "  " * depth
        for t in templates:
            with self.reading("interface of %s" % t.name(), ind):
                self.dump_template(t, ind)
            if isinstance(t, hou.FolderParmTemplate):
                self.dump_templates(t.parmTemplates(), depth + 1)

    def dump_template(self, t, ind):
        bits = ["%s%s '%s' <%s>" % (ind, t.name(), t.label(), t.type().name())]
        if isinstance(t, hou.FolderParmTemplate):
            bits.append("folder=%s" % t.folderType().name())
        else:
            if t.numComponents() > 1:
                bits.append("size=%d" % t.numComponents())
            # Buttons, labels and separators have no default, and only some templates a menu.
            if hasattr(t, "defaultValue"):
                dv = t.defaultValue()
                if isinstance(dv, (tuple, list)):
                    dv = tuple(self.fnum(x) for x in dv)
                bits.append("default=%s" % (dv,))
            if hasattr(t, "defaultExpression"):
                de = t.defaultExpression()
                if de and any(de):
                    bits.append("defaultExpr=%s" % (de,))
            if hasattr(t, "menuItems") and t.menuItems():
                bits.append("menu=%s" % list(zip(t.menuItems(), t.menuLabels())))
            if t.isHidden():
                bits.append("HIDDEN")
        self.w("  ".join(bits))
        for ctype, cond in t.conditionals().items():
            self.w("%s    %s: %s" % (ind, ctype.name(), cond))
        for k, v in sorted(t.tags().items()):
            if "\n" in v or len(v) > MAX_STRING_INLINE:
                self.w("%s    tag %s =" % (ind, k))
                self.block(v, ind + "      | ")
            else:
                self.w("%s    tag %s = %s" % (ind, k, v))

    def dump_sections(self, definition):
        secs = definition.sections()
        for name in sorted(secs):
            low = name.lower()
            if name.startswith(SKIP_SECTIONS_PREFIX) or low.endswith(SKIP_SECTIONS_EXT):
                self.w("  -- section '%s' (skipped binary/irrelevant)" % name)
                continue
            with self.reading("section '%s'" % name, "  "):
                data = secs[name].contents()
                if "\x00" in data:
                    self.w("  -- section '%s' (binary, skipped)" % name)
                    continue
                self.w("  -- section '%s' (%d chars)" % (name, len(data)))
                if len(data) > MAX_SECTION_CHARS:
                    data = data[:MAX_SECTION_CHARS] + "\n...<truncated>"
                self.block(data, "      | ")

    def dump_definition(self, definition, with_interface, with_sections):
        self.w("  type        : %s" % definition.nodeTypeName())
        self.w("  category    : %s" % definition.nodeTypeCategory().name())
        self.w("  label       : %s" % definition.description())
        for attr in ("version", "libraryFilePath", "minNumInputs", "maxNumInputs", "maxNumOutputs"):
            self.w("  %-12s: %s" % (attr, getattr(definition, attr)()))
        if with_interface:
            self.w("")
            self.w("  PARAMETER INTERFACE:")
            with self.reading("parameter interface", "  "):
                self.dump_templates(definition.parmTemplateGroup().entries(), 2)
        if with_sections:
            self.w("")
            self.w("  HDA SECTIONS:")
            with self.reading("sections", "  "):
                self.dump_sections(definition)

    # ------------------------------------------------------------------ layout
    def ascii_layout(self, net):
        items = []
        for n in net.children():
            pos, size = n.position(), n.size()
            cx, cy = pos[0] + size[0] * 0.5, pos[1] + size[1] * 0.5
            mark = ""
            fl = self.flags(n)
            if "DISPLAY" in fl:
                mark += "*"
            if "BYPASS" in fl:
                mark += "~"
            label = n.name()[:ASCII_LABEL_LEN] + mark
            items.append((cx, cy, "[" + label + "]"))
        for d in net.networkDots():
            p = d.position()
            items.append((p[0], p[1], "o"))
        for ii in self.subnet_inputs(net):
            p = ii.position()
            items.append((p[0], p[1], "<IN%d>" % (ii.number() + 1)))
        for s in net.stickyNotes():
            p, sz = s.position(), s.size()
            txt = (s.text().strip().splitlines() or [""])[0][:20]
            items.append((p[0] + sz[0] * 0.5, p[1] + sz[1], '{note:"%s"}' % txt))
        if not items:
            return ["      (empty)"]

        minx = min(i[0] for i in items)
        maxy = max(i[1] for i in items)
        rows = {}
        for x, y, label in items:
            r = int(round((maxy - y) * ASCII_Y_SCALE))
            c = int(round((x - minx) * ASCII_X_SCALE))
            rows.setdefault(r, []).append((c, label))

        out, blank = [], 0
        for r in range(max(rows) + 1):
            if r not in rows:
                blank += 1
                if blank <= 1:
                    out.append("")
                continue
            blank = 0
            line = ""
            for c, label in sorted(rows[r]):
                start = max(c - len(label) // 2, len(line) + (1 if line else 0), 0)
                line += " " * (start - len(line)) + label
            out.append("      " + line.rstrip())
        return out

    # ------------------------------------------------------------------ networks
    def dump_network(self, net, depth):
        children = net.children()
        title = "NETWORK: %s   [%s]   (%d nodes)" % (
            self.rel(net), net.type().nameWithCategory(), len(children))
        self.header(title, "#")
        self.w("child category: %s" % net.childTypeCategory().name())

        # layout
        self.w("")
        self.w("LAYOUT  (top of network editor at top; * = display flag, ~ = bypassed, o = dot)")
        with self.reading("layout of %s" % self.rel(net)):
            for ln in self.ascii_layout(net):
                self.w(ln)

        # subnet inputs
        iis = self.subnet_inputs(net)
        if iis:
            self.w("")
            self.w("SUBNET INPUTS (wires coming into this network from outside):")
            sources = net.inputs()  # up to the last one connected
            for ii in iis:
                with self.reading("subnet input #%d of %s" % (ii.number() + 1, self.rel(net)), "  "):
                    outs = ["%s[%d]" % (self.item_desc(c.outputItem()), c.inputIndex()) for c in ii.outputConnections()]
                    src = sources[ii.number()] if ii.number() < len(sources) else None
                    outer = "  (outside: fed by %s)" % self.rel(src) if src is not None else ""
                    self.w("  input #%d -> %s%s" % (ii.number() + 1, ", ".join(outs) or "(unused)", outer))

        # network boxes
        boxes = net.networkBoxes()
        if boxes:
            self.w("")
            self.w("NETWORK BOXES:")
            for b in boxes:
                with self.reading("box %s" % b.name(), "  "):
                    p, s = b.position(), b.size()
                    self.w("  box '%s' title='%s' pos=(%.2f,%.2f) size=(%.2f,%.2f)%s" % (
                        b.name(), b.comment(), p[0], p[1], s[0], s[1],
                        " MINIMIZED" if b.isMinimized() else ""))
                    self.w("      contains: %s" % ", ".join(n.name() for n in b.nodes()))
                    inner = [x.name() for x in b.networkBoxes()]
                    if inner:
                        self.w("      nested boxes: %s" % ", ".join(inner))

        # sticky notes
        notes = net.stickyNotes()
        if notes:
            self.w("")
            self.w("STICKY NOTES:")
            for s in notes:
                with self.reading("note %s" % s.name(), "  "):
                    p = s.position()
                    self.w("  note '%s' pos=(%.2f,%.2f):" % (s.name(), p[0], p[1]))
                    self.block(s.text(), "      | ")

        # dots
        dots = net.networkDots()
        if dots:
            self.w("")
            self.w("DOTS:")
            for d in dots:
                with self.reading("dot %s" % d.name(), "  "):
                    self.w("  %s fed by %s[%d]%s" % (
                        d.name(), self.item_desc(d.inputItem()), d.inputItemOutputIndex(),
                        " (pinned)" if d.isPinned() else ""))

        # wiring
        self.w("")
        self.w("WIRING  (source[output] -> destination[input 'label']):")
        any_wire = False
        for n in sorted(children, key=lambda x: (-x.position()[1], x.position()[0])):
            labels = n.inputLabels()
            for c in n.inputConnections():
                with self.reading("wire into %s" % self.rel(n), "  "):
                    src = c.inputItem()
                    idx = c.inputIndex()
                    lbl = labels[idx] if idx < len(labels) else ""
                    via = ""
                    real = c.inputNode()
                    if real is not None and not isinstance(src, hou.Node):
                        via = "   (resolves to %s)" % real.name()
                    self.w("  %s[%d] -> %s[%d '%s']%s" % (
                        self.item_desc(src), c.outputIndex(), n.name(), idx, lbl, via))
                    any_wire = True
        if not any_wire:
            self.w("  (no wires)")

        # nodes in detail
        self.w("")
        self.w("NODES:")
        for n in sorted(children, key=lambda x: (-x.position()[1], x.position()[0])):
            with self.reading("node %s" % self.rel(n)):
                self.dump_node(n)

        # recurse
        if depth < MAX_DEPTH:
            for n in sorted(children, key=lambda x: (-x.position()[1], x.position()[0])):
                with self.reading("network %s" % self.rel(n)):
                    if n.children():
                        self.dump_network(n, depth + 1)

    def dump_node(self, n):
        t = n.type()
        self.w("")
        self.w("  " + "-" * 96)
        self.w("  NODE %s" % self.rel(n))
        self.w("    type     : %s  ('%s')" % (t.nameWithCategory(), t.description()))
        d = t.definition()
        if d is not None:
            self.w("    HDA      : %s  lib=%s%s" % (
                d.version() or "-", d.libraryFilePath(),
                "  (was locked)" if n.path() in self.orig_locked else ""))
            key = t.nameWithCategory()
            if key not in self.nested_defs and n != self.root:
                self.nested_defs[key] = d
        fl = self.flags(n)
        if fl:
            self.w("    flags    : %s" % " ".join(fl))
        p, s = n.position(), n.size()
        self.w("    position : (%.3f, %.3f)  size (%.2f, %.2f)" % (p[0], p[1], s[0], s[1]))
        self.w("    color    : (%.2f, %.2f, %.2f)" % n.color().rgb())
        box = n.parentNetworkBox()
        if box is not None:
            self.w("    in box   : %s '%s'" % (box.name(), box.comment()))
        if n.comment():
            self.w("    comment  :")
            self.block(n.comment(), "      | ")

        # inputs/outputs
        labels = n.inputLabels()
        for c in n.inputConnections():
            idx = c.inputIndex()
            lbl = labels[idx] if idx < len(labels) else ""
            self.w("    input %d '%s' <- %s[%d]" % (idx, lbl, self.item_desc(c.inputItem()), c.outputIndex()))
        for c in n.outputConnections():
            self.w("    output %d -> %s[%d]" % (c.outputIndex(), self.item_desc(c.outputItem()), c.inputIndex()))

        # cross-node relationships (parm/expression references)
        for label, fn in (("references", n.references), ("dependents", n.dependents)):
            with self.reading("%s of %s" % (label, self.rel(n))):
                rel = [x for x in fn(False) if x.path() != n.path()]
                if rel:
                    self.w("    %-9s: %s" % (label, ", ".join(sorted(self.rel(x) for x in rel))))

        ud = {k: v for k, v in n.userDataDict().items() if not k.startswith("___")}
        if ud:
            self.w("    userData : %s" % ud)

        self.w("    params (non-default):")
        self.dump_parms(n)

    # ------------------------------------------------------------------ tree
    def tree(self, net, depth=0, counts=None):
        for c in sorted(net.children(), key=lambda x: (-x.position()[1], x.position()[0])):
            t = c.type()
            counts[t.nameWithCategory()] = counts.get(t.nameWithCategory(), 0) + 1
            tag = " {HDA}" if t.definition() is not None else ""
            fl = self.flags(c)
            self.w("  " + "    " * depth + "%s  [%s]%s%s" % (
                c.name(), t.nameWithCategory(), tag, ("  " + ",".join(fl)) if fl else ""))
            if c.children() and depth < MAX_DEPTH:
                self.tree(c, depth + 1, counts)

    # ------------------------------------------------------------------ main
    def run(self):
        r = self.root
        self.w("HOUDINI NETWORK DUMP")
        self.w("source node : %s" % self.source.path())
        self.w("dumped as   : %s" % r.path())
        self.w("node type   : %s ('%s')" % (r.type().nameWithCategory(), r.type().description()))
        self.w("houdini     : %s" % hou.applicationVersionString())
        self.w("date        : %s" % datetime.datetime.now().isoformat(" ", "seconds"))
        self.w("paths below are relative to the dumped node (<ROOT>)")

        d = r.type().definition()
        if d is not None:
            self.header("ROOT HDA DEFINITION")
            self.dump_definition(d, DUMP_ROOT_INTERFACE, DUMP_ROOT_HDA_SECTIONS)

        self.header("ROOT NODE")
        with self.reading("node %s" % self.rel(r)):
            self.dump_node(r)

        self.header("HIERARCHY TREE")
        counts = {}
        with self.reading("hierarchy tree"):
            self.tree(r, 0, counts)

        self.header("NODE TYPE USAGE")
        for k, v in sorted(counts.items(), key=lambda kv: (-kv[1], kv[0])):
            self.w("  %4d  %s" % (v, k))

        if r.children():
            with self.reading("network %s" % self.rel(r)):
                self.dump_network(r, 0)

        if self.nested_defs:
            self.header("NESTED HDA TYPES USED INSIDE")
            for key in sorted(self.nested_defs):
                nd = self.nested_defs[key]
                self.w("  %s  v%s  lib=%s" % (key, nd.version() or "-", nd.libraryFilePath()))
            if DUMP_NESTED_HDA_SECTIONS:
                for key in sorted(self.nested_defs):
                    self.header("NESTED HDA: %s" % key, "-")
                    self.dump_definition(self.nested_defs[key], True, True)

        if self.not_read:
            self.header("NOT READ (%d)" % len(self.not_read))
            for what in self.not_read:
                self.w("  %s" % what)

        self.w("")
        self.w("END OF DUMP")
        return "\n".join(self.lines)


# ----------------------------------------------------------------------------- unlocking
def collect_locked(root):
    locked = set()
    for n in [root] + list(root.allSubChildren()):
        if n.type().definition() is not None and n.isLockedHDA():
            locked.add(n.path())
    return locked


def unlock_all(root):
    """Allow editing of contents on the root and every nested HDA (top-down, repeated
    because unlocking a parent can expose more locked children). Returns how many, and what would
    not unlock."""
    unlocked, refused = 0, {}
    for _ in range(10):
        changed = False
        nodes = [root] + list(root.allSubChildren())
        nodes.sort(key=lambda n: n.path().count("/"))
        for n in nodes:
            if n.path() in refused or n.type().definition() is None or not n.isLockedHDA():
                continue
            try:
                n.allowEditingOfContents()
                unlocked += 1
                changed = True
            except hou.Error as e:
                refused[n.path()] = " ".join(str(e).split())
        if not changed:
            break
    return unlocked, ["%s: still locked: %s" % item for item in sorted(refused.items())]


# ----------------------------------------------------------------------------- entry point
def default_out_path(node):
    base = hou.expandString("$HIP")
    if not base or not os.path.isdir(base):
        base = os.path.expanduser("~")
    return os.path.join(base, "netdump_%s.txt" % node.name())


def main(node_path=None, out_path=None):
    ui = hou.isUIAvailable()
    temp_container = None
    copy_node = None

    if node_path:
        source = hou.node(node_path)
        if source is None:
            raise hou.Error("Node not found: %s" % node_path)
    else:
        sel = hou.selectedNodes()
        if sel:
            source = sel[0]
        else:
            if ui:
                choice = hou.ui.displayMessage(
                    "No node selected.\nCreate a temporary '%s' and dump it?" % FALLBACK_NODE_TYPE,
                    buttons=("Dump temporary %s" % FALLBACK_NODE_TYPE, "Cancel"))
                if choice != 0:
                    return
            temp_container = hou.node("/obj").createNode("geo", "__netdump_tmp")
            source = temp_container.createNode(FALLBACK_NODE_TYPE)

    target = source
    try:
        if WORK_ON_COPY and temp_container is None:
            copy_node = hou.copyNodesTo([source], source.parent())[0]
            copy_node.setName(source.name() + "_NETDUMP", unique_name=True)
            target = copy_node

        originally_locked = collect_locked(target)
        # map copy paths back so "(was locked)" still makes sense
        n_unlocked, still_locked = unlock_all(target) if UNLOCK_HDAS else (0, [])

        with hou.InterruptableOperation("Dumping network", open_interrupt_dialog=True):
            dumper = Dumper(target, source, originally_locked, still_locked)
            text = dumper.run()

        if not out_path:
            out_path = default_out_path(source)
            if ui:
                picked = hou.ui.selectFile(
                    start_directory=os.path.dirname(out_path),
                    title="Save network dump",
                    default_value=os.path.basename(out_path),
                    pattern="*.txt",
                    chooser_mode=hou.fileChooserMode.Write)
                if not picked:
                    return
                out_path = hou.expandString(picked)
                if os.path.isdir(out_path):
                    out_path = os.path.join(out_path, os.path.basename(default_out_path(source)))

        with open(out_path, "w", encoding="utf-8") as f:
            f.write(text)

        msg = "Dumped %s\n%d lines, %d HDAs unlocked\n-> %s" % (
            source.path(), text.count("\n") + 1, n_unlocked, out_path)
        if dumper.not_read:
            msg += "\n%d parts could not be read: see NOT READ at the end of the file" % len(dumper.not_read)
        print(msg)
        if ui:
            hou.ui.displayMessage(msg)
        return out_path
    finally:
        if copy_node is not None:
            copy_node.destroy()
        if temp_container is not None:
            temp_container.destroy()


if __name__ in ("__main__", "__builtin__", "builtins"):
    main()
