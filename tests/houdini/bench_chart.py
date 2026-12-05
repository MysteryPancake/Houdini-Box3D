"""Bar chart (SVG) of Box3D against RBD Bullet Solver, from the JSON that bench.py saves: each solver as a DOP (the
Box3D Solver DOP, RBD Bullet Solver) and as a SOP (the Box3D Solver SOP, RBD Bullet Solver SOP) when the scenario was
run in it. Every solver is named with its form after it: Bullet (SOP), Bullet (DOP), Box3D (SOP), Box3D (DOP).

bench.py redraws out/bench/latest.svg from every scenario's results file on every run. To draw one from saved results (a
file, or a folder of them), with plain Python (no Houdini needed):

    python tests/houdini/bench_chart.py tests/houdini/out/bench/results chart.svg "optional title"

One group of horizontal bars per scenario (one bar per solver form it ran in), in seconds per frame (lower is better).
The figure is the median of the frames after frame 1 (frame 1 is the scene's build, not stepping), averaged over the
scenario's variants that the solvers ran (the bars average the same variants: those that ran every form the scenario
was run in at all). A scenario that is far slower than the rest (more than OUTLIER_RATIO times the next one, in Bullet)
gets a panel of its own, so it does not flatten the other bars. A scenario without a run of Box3D and one of Bullet is
left out.
"""

import json
import os
import statistics
import sys
from xml.sax.saxutils import escape

COLORS = {"bulletsop": "#e8b02e", "bullet": "#eb6834", "box3dsop": "#2b9a73", "box3d": "#2a78d6"}
OUTLIER_RATIO = 5.0
TITLE = "Bullet vs Box3D"

# The bars of a group, top to bottom: record kind -> its name in the chart and in bench.py's output
KIND_NAMES = {"bulletsop": "Bullet (SOP)", "bullet": "Bullet (DOP)", "box3dsop": "Box3D (SOP)", "box3d": "Box3D (DOP)"}
BULLET_KINDS = ("bullet", "bulletsop")
BOX3D_KINDS = ("box3d", "box3dsop")

WIDTH, LEFT, RIGHT = 1280, 110, 90
KEY_PITCH = 124  # the legend's items: a swatch, "Bullet (DOP)" and a gap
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
    """[{name, truncated, and a time per kind of KIND_NAMES (None where the scenario has no run of it)}] for every
    scenario with a run of Box3D and one of Bullet, in seconds per frame. Records of variants outside the sweep (`sweep`
    false, see bench.store) are left out."""
    variants_of = {}
    for r in records:
        if "error" in r or not r.get("frames_ms") or not r.get("sweep", True):
            continue
        key = json.dumps([r["params"], r.get("threads")], sort_keys=True)
        variants_of.setdefault(r["scenario"], {}).setdefault(key, {})[r["kind"]] = r
    rows = []
    for name, by_key in variants_of.items():
        usable = [v for v in by_key.values()
                  if any(k in v for k in BULLET_KINDS) and any(k in v for k in BOX3D_KINDS)]
        if not usable:
            continue
        # The forms charted: the most any variant ran (then the most variants that ran them), and only the variants
        # that ran all of them, so every bar averages the same variants.
        forms = max((frozenset(v) & set(KIND_NAMES) for v in usable),
                    key=lambda s: (len(s), sum(1 for v in usable if s <= set(v))))
        variants = [v for v in usable if forms <= set(v)]
        row = {"name": name, "truncated": any(r.get("truncated") for v in variants for r in v.values())}
        for kind in KIND_NAMES:
            row[kind] = statistics.fmean(seconds_per_frame(v[kind]) for v in variants) if kind in forms else None
        rows.append(row)
    return rows


def bullet_time(row):
    """A row's Bullet time, the reference its bars are sized by: its slowest Bullet form."""
    return max(row[k] for k in BULLET_KINDS if row[k] is not None)


def split_outliers(rows):
    """(the rows for the main panel, the rows far slower than the rest)."""
    rest = sorted(rows, key=lambda r: -bullet_time(r))
    outliers = []
    while len(rest) > 2 and bullet_time(rest[0]) > OUTLIER_RATIO * bullet_time(rest[1]):
        outliers.append(rest.pop(0))
    return sorted(rest, key=lambda r: next(r[k] for k in BOX3D_KINDS if r[k] is not None)), outliers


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
    bars = [k for k in KIND_NAMES if any(r.get(k) is not None for r in rows)]
    # A row is as tall as the bars it has, so a scenario that did not run every form leaves no gap
    shown = [[k for k in bars if r.get(k) is not None] for r in rows]
    total = sum(len(s) * (BAR + GAP) + ROW_GAP for s in shown)
    biggest = max(r[k] for r in rows for k in bars if r.get(k) is not None)
    step = nice_step(biggest)
    axis_max = biggest  # the plot ends at the longest bar
    height = total + 36
    body = []
    t = 0.0
    while t <= axis_max + step * 1e-6:
        x = LEFT + plot_w * t / axis_max
        body.append(f'<line class="grid" x1="{x:.1f}" y1="{top}" x2="{x:.1f}" y2="{top + total}"/>')
        body.append(f'<text class="mu" x="{x:.1f}" y="{top + total + 16}" text-anchor="middle">'
                    f"{escape(tick_text(t))}</text>")
        t += step
    row_top = top
    for row, kinds in zip(rows, shown):
        y = row_top + 6
        row_top += len(kinds) * (BAR + GAP) + ROW_GAP
        label = row["name"][:1].upper() + row["name"][1:] + ("*" if row["truncated"] else "")
        body.append(f'<text class="tx" x="{LEFT - 10}" y="{y + BAR + 2}" text-anchor="end">{escape(label)}</text>')
        for j, kind in enumerate(kinds):
            by = y + j * (BAR + GAP)
            w = max(plot_w * row[kind] / axis_max, 1.0)
            body.append(f'<rect class="{kind}" x="{LEFT}" y="{by}" width="{w:.1f}" height="{BAR}" rx="4"/>')
            body.append(f'<text class="mu" x="{LEFT + w + 6:.1f}" y="{by + BAR - 3}">{fmt(row[kind])}</text>')
    body.append(f'<line class="axis" x1="{LEFT}" y1="{top}" x2="{LEFT}" y2="{top + total}"/>')
    body.append(f'<text class="mu" x="{LEFT + plot_w / 2}" y="{top + total + 32}" text-anchor="middle">'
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
    shown = [k for k in KIND_NAMES if any(r.get(k) is not None for r in rows)]
    key = centre - (KEY_PITCH * len(shown) - 24) / 2  # items of KEY_PITCH px, 24 of them a gap
    for kind in shown:
        parts.append(f'<rect class="{kind}" x="{key}" y="{y}" width="10" height="10" rx="2"/>'
                     f'<text class="mu" x="{key + 16}" y="{y + 10}">{escape(KIND_NAMES[kind])}</text>')
        key += KEY_PITCH
    y += 44
    head = (
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {WIDTH} {y}" width="{WIDTH}" height="{y}" '
        'font-family="system-ui, -apple-system, Segoe UI, sans-serif" font-size="12" role="img" '
        'aria-label="Bar chart of median seconds per frame, Bullet and Box3D (DOP and SOP), by scenario">\n'
        "<style>\n"
        ".bg{fill:#fcfcfb}.tx{fill:#0b0b0b}.mu{fill:#52514e}.grid{stroke:#e1e0d9}.axis{stroke:#c3c2b7}\n"
        + "".join(f".{kind}{{fill:{color}}}" for kind, color in COLORS.items()) + "\n"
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
