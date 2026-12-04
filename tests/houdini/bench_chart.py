"""Bar chart (SVG) of Box3D against RBD Bullet Solver, from the JSON that bench.py saves: the Box3D Solver DOP, and the
Box3D Solver SOP when the scenario was run in it too.

bench.py redraws out/bench/latest.svg from every scenario's results file on every run. To draw one from saved results (a
file, or a folder of them), with plain Python (no Houdini needed):

    python tests/houdini/bench_chart.py tests/houdini/out/bench/results chart.svg "optional title"

One group of horizontal bars per scenario (Bullet, Box3D, Box3D SOP), in seconds per frame (lower is better). The
figure is the median of the frames after frame 1 (frame 1 is the scene's build, not stepping), averaged over the
scenario's variants that the solvers ran (when the SOP ran in some of them, only those, so the bars average the same
variants). A scenario that is far slower than the rest (more than OUTLIER_RATIO times the next one, in Bullet) gets a
panel of its own, so it does not flatten the other bars. Scenarios without Bullet are left out. A scenario that runs in
the Solver SOPs only is marked (SOP): its Bullet is the RBD Bullet Solver SOP.
"""

import json
import os
import statistics
import sys
from xml.sax.saxutils import escape

BULLET = "#eb6834"
BOX3D = "#2a78d6"
BOX3D_SOP = "#2b9a73"
OUTLIER_RATIO = 5.0
TITLE = "Bullet vs Box3D"

# The bars of a group, top to bottom: (record kind, CSS class, legend text)
BARS = (("bullet", "bullet", "Bullet"), ("box3d", "box", "Box3D"), ("box3dsop", "sop", "Box3D SOP"))

WIDTH, LEFT, RIGHT = 1280, 110, 90
BAR, GAP, ROW_GAP = 14, 3, 17


def load(path):
    """The records in a results file, or in every .json of a folder; [] when there is none."""
    if os.path.isdir(path):
        return [r for name in sorted(os.listdir(path)) if name.endswith(".json") for r in load(os.path.join(path, name))]
    if not os.path.exists(path):
        return []
    with open(path) as f:
        return json.load(f)


def seconds_per_frame(record):
    """Median seconds per frame over frames 2.. (every frame when there is only one)."""
    frames = {int(f): ms for f, ms in record.get("frames_ms", {}).items()}
    values = [ms for f, ms in frames.items() if f > 1] or list(frames.values())
    return statistics.median(values) / 1000.0 if values else None


def collect(records):
    """[{name, bullet, box3d or None, box3dsop or None, truncated}] for every scenario with runs of Box3D and Bullet, in
    seconds per frame. Records of variants outside the sweep (`sweep` false, see bench.store) are left out."""
    variants_of = {}
    for r in records:
        if "error" in r or not r.get("frames_ms") or not r.get("sweep", True):
            continue
        key = json.dumps([r["params"], r.get("threads")], sort_keys=True)
        variants_of.setdefault(r["scenario"], {}).setdefault(key, {})[r["kind"]] = r
    rows = []
    for name, by_key in variants_of.items():
        variants = list(by_key.values())
        sop_only = not any("bullet" in v for v in variants)
        bullet = "bulletsop" if sop_only else "bullet"
        variants = [v for v in variants if bullet in v and ("box3dsop" if sop_only else "box3d") in v]
        with_sop = [v for v in variants if "box3dsop" in v]
        variants = with_sop or variants
        if not variants:
            continue

        def mean(kind, of=variants):
            return statistics.fmean(seconds_per_frame(v[kind]) for v in of)

        rows.append({
            "name": name + (" (SOP)" if sop_only else ""),
            "box3d": None if sop_only else mean("box3d"),
            "bullet": mean(bullet),
            "box3dsop": mean("box3dsop") if with_sop else None,
            "truncated": any(r.get("truncated") for v in variants for r in v.values()),
        })
    return rows


def split_outliers(rows):
    """(the rows for the main panel, the rows far slower than the rest)."""
    rest = sorted(rows, key=lambda r: -r["bullet"])
    outliers = []
    while len(rest) > 2 and rest[0]["bullet"] > OUTLIER_RATIO * rest[1]["bullet"]:
        outliers.append(rest.pop(0))
    return sorted(rest, key=lambda r: r["box3d"] if r["box3d"] is not None else r["box3dsop"]), outliers


def nice_step(top):
    """A round tick step (1, 2 or 5 times a power of ten) giving about five ticks up to `top`."""
    raw = top / 5.0
    magnitude = 10 ** (len(str(int(raw))) - 1) if raw >= 1 else 10 ** -(len(str(int(1 / raw))))
    for mult in (1, 2, 5, 10):
        if raw <= mult * magnitude:
            return mult * magnitude
    return 10 * magnitude


def fmt(seconds):
    return f"{seconds:.4f} s" if seconds < 0.01 else f"{seconds:.3f} s" if seconds < 1 else f"{seconds:.2f} s"


def tick_text(value):
    return f"{value:.10g} s"


def panel(rows, top):
    """(SVG for one panel starting at y = `top`, its height)."""
    plot_w = WIDTH - LEFT - RIGHT
    bars = [b for b in BARS if any(r.get(b[0]) is not None for r in rows)]
    pitch = len(bars) * (BAR + GAP) + ROW_GAP
    biggest = max(r[b[0]] for r in rows for b in bars if r.get(b[0]) is not None)
    step = nice_step(biggest)
    axis_max = biggest  # the plot ends at the longest bar
    height = len(rows) * pitch + 36
    body = []
    t = 0.0
    while t <= axis_max + step * 1e-6:
        x = LEFT + plot_w * t / axis_max
        body.append(f'<line class="grid" x1="{x:.1f}" y1="{top}" x2="{x:.1f}" y2="{top + len(rows) * pitch}"/>')
        body.append(f'<text class="mu" x="{x:.1f}" y="{top + len(rows) * pitch + 16}" text-anchor="middle">'
                    f"{escape(tick_text(t))}</text>")
        t += step
    for i, row in enumerate(rows):
        y = top + i * pitch + 6
        label = row["name"][:1].upper() + row["name"][1:] + ("*" if row["truncated"] else "")
        body.append(f'<text class="tx" x="{LEFT - 10}" y="{y + BAR + 2}" text-anchor="end">{escape(label)}</text>')
        for j, (kind, cls, _) in enumerate(bars):
            if row.get(kind) is None:
                continue
            by = y + j * (BAR + GAP)
            w = max(plot_w * row[kind] / axis_max, 1.0)
            body.append(f'<rect class="{cls}" x="{LEFT}" y="{by}" width="{w:.1f}" height="{BAR}" rx="4"/>')
            body.append(f'<text class="mu" x="{LEFT + w + 6:.1f}" y="{by + BAR - 3}">{fmt(row[kind])}</text>')
    body.append(f'<line class="axis" x1="{LEFT}" y1="{top}" x2="{LEFT}" y2="{top + len(rows) * pitch}"/>')
    body.append(f'<text class="mu" x="{LEFT + plot_w / 2}" y="{top + len(rows) * pitch + 32}" text-anchor="middle">'
                "Median seconds per frame</text>")
    return "\n".join(body), height + 4


def render(records, title=TITLE):
    """The chart as an SVG string, or None when no scenario has runs of both Box3D and Bullet."""
    rows = collect(records)
    if not rows:
        return None
    main, outliers = split_outliers(rows)
    parts, y = [], 64
    centre = LEFT + (WIDTH - LEFT - RIGHT) / 2  # the middle of the plot area, in line with the axis captions
    for group in (main, outliers):
        if not group:
            continue
        svg, height = panel(group, y)
        parts.append(svg)
        y += height + 20
    note = any(r["truncated"] for r in rows)
    if note:
        parts.append(f'<text class="mu" x="{centre}" y="{y}" text-anchor="middle">* A run stopped early (time budget): '
                     "the figure covers the frames it finished</text>")
        y += 28
    shown = [b for b in BARS if any(r.get(b[0]) is not None for r in rows)]
    key = centre - 50 * len(shown) - 10 * (len(shown) - 1)  # items of about 80 px with a 24 px gap between them
    for kind, cls, text in shown:
        parts.append(f'<rect class="{cls}" x="{key}" y="{y}" width="10" height="10" rx="2"/>'
                     f'<text class="mu" x="{key + 16}" y="{y + 10}">{escape(text)}</text>')
        key += 104
    y += 44
    head = (
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {WIDTH} {y}" width="{WIDTH}" height="{y}" '
        'font-family="system-ui, -apple-system, Segoe UI, sans-serif" font-size="12" role="img" '
        'aria-label="Bar chart of median seconds per frame, Bullet and Box3D (DOP and SOP), by scenario">\n'
        "<style>\n"
        ".bg{fill:#fcfcfb}.tx{fill:#0b0b0b}.mu{fill:#52514e}.grid{stroke:#e1e0d9}.axis{stroke:#c3c2b7}\n"
        f".bullet{{fill:{BULLET}}}.box{{fill:{BOX3D}}}.sop{{fill:{BOX3D_SOP}}}\n"
        "@media (prefers-color-scheme: dark){.bg{fill:#151515}.tx{fill:#f0efec}.mu{fill:#c3c2b7}"
        ".grid{stroke:#2c2c2a}.axis{stroke:#383835}}\n"
        "</style>\n"
        f'<rect class="bg" width="{WIDTH}" height="{y}"/>\n'
        f'<text class="tx" x="{centre}" y="36" font-size="18" font-weight="500" text-anchor="middle">{escape(title)}</text>\n'
    )
    return head + "\n".join(parts) + "\n</svg>\n"


def write(records, path, title=TITLE):
    """Writes the chart to `path`; False when there is nothing to draw."""
    svg = render(records, title)
    if svg is None:
        return False
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(svg)
    return True


def main(argv):
    if len(argv) not in (3, 4):
        print(__doc__.strip().split("\n\n")[1] + "  [title]")
        return 2
    if not write(load(argv[1]), argv[2], *argv[3:]):
        print("no scenario has runs of both Box3D and Bullet in that file")
        return 1
    print("wrote " + argv[2])
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
