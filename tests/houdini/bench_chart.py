"""Bar chart (SVG) of Box3D against RBD Bullet Solver, from the JSON that bench.py saves.

bench.py writes one next to its results on every run (out/bench/<time>.svg and latest.svg). To redraw one from a saved
results file, with plain Python (no Houdini needed):

    python tests/houdini/bench_chart.py tests/houdini/out/bench/latest.json chart.svg

One horizontal bar pair per scenario, Bullet first, in seconds per frame (lower is better). The figure is the median
of the frames after frame 1 (frame 1 is the scene's build, not stepping), averaged over the scenario's variants that
both solvers ran. A scenario that is far slower than the rest (more than OUTLIER_RATIO times the next one, in Bullet)
gets a panel of its own, so it does not flatten the other bars. Box3D-only scenarios are left out.
"""

import json
import statistics
import sys
from xml.sax.saxutils import escape

BULLET = "#eb6834"
BOX3D = "#2a78d6"
OUTLIER_RATIO = 5.0

WIDTH, LEFT, RIGHT = 760, 110, 90
BAR, GAP, PITCH = 14, 3, 44


def seconds_per_frame(record):
    """Median seconds per frame over frames 2.. (every frame when there is only one)."""
    frames = {int(f): ms for f, ms in record.get("frames_ms", {}).items()}
    values = [ms for f, ms in frames.items() if f > 1] or list(frames.values())
    return statistics.median(values) / 1000.0 if values else None


def collect(records):
    """[{name, box3d, bullet, truncated}] for every scenario that has runs of both solvers, in seconds per frame."""
    pairs = {}
    for r in records:
        if "error" in r or not r.get("frames_ms"):
            continue
        key = (r["scenario"], json.dumps(r["params"], sort_keys=True), r.get("threads"))
        pairs.setdefault(key, {})[r["kind"]] = r
    by_scenario = {}
    for (name, _, _), kinds in pairs.items():
        if "box3d" in kinds and "bullet" in kinds:
            by_scenario.setdefault(name, []).append(kinds)
    rows = []
    for name, variants in by_scenario.items():
        rows.append({
            "name": name,
            "box3d": statistics.fmean(seconds_per_frame(v["box3d"]) for v in variants),
            "bullet": statistics.fmean(seconds_per_frame(v["bullet"]) for v in variants),
            "truncated": any(v["bullet"].get("truncated") or v["box3d"].get("truncated") for v in variants),
        })
    return rows


def split_outliers(rows):
    """(the rows for the main panel, the rows far slower than the rest)."""
    rest = sorted(rows, key=lambda r: -r["bullet"])
    outliers = []
    while len(rest) > 2 and rest[0]["bullet"] > OUTLIER_RATIO * rest[1]["bullet"]:
        outliers.append(rest.pop(0))
    return sorted(rest, key=lambda r: r["box3d"]), outliers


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
    biggest = max(max(r["box3d"], r["bullet"]) for r in rows)
    step = nice_step(biggest)
    axis_max = step * (int(biggest / step + 1e-9) + (0 if abs(biggest / step - round(biggest / step)) < 1e-9 else 1))
    height = len(rows) * PITCH + 36
    body = []
    t = 0.0
    while t <= axis_max + step * 1e-6:
        x = LEFT + plot_w * t / axis_max
        body.append(f'<line class="grid" x1="{x:.1f}" y1="{top}" x2="{x:.1f}" y2="{top + len(rows) * PITCH}"/>')
        body.append(f'<text class="mu" x="{x:.1f}" y="{top + len(rows) * PITCH + 16}" text-anchor="middle">'
                    f"{escape(tick_text(t))}</text>")
        t += step
    for i, row in enumerate(rows):
        y = top + i * PITCH + 6
        label = row["name"] + ("*" if row["truncated"] else "")
        body.append(f'<text class="tx" x="{LEFT - 10}" y="{y + BAR + 2}" text-anchor="end">{escape(label)}</text>')
        for j, (kind, cls) in enumerate((("bullet", "bullet"), ("box3d", "box"))):
            by = y + j * (BAR + GAP)
            w = max(plot_w * row[kind] / axis_max, 1.0)
            body.append(f'<rect class="{cls}" x="{LEFT}" y="{by}" width="{w:.1f}" height="{BAR}" rx="4"/>')
            body.append(f'<text class="mu" x="{LEFT + w + 6:.1f}" y="{by + BAR - 3}">{fmt(row[kind])}</text>')
    body.append(f'<line class="axis" x1="{LEFT}" y1="{top}" x2="{LEFT}" y2="{top + len(rows) * PITCH}"/>')
    body.append(f'<text class="mu" x="{LEFT + plot_w / 2}" y="{top + len(rows) * PITCH + 32}" text-anchor="middle">'
                "median seconds per frame (lower is better)</text>")
    return "\n".join(body), height + 24


def render(records):
    """The chart as an SVG string, or None when no scenario has runs of both solvers."""
    rows = collect(records)
    if not rows:
        return None
    main, outliers = split_outliers(rows)
    parts, y = [], 70
    for group in (main, outliers):
        if not group:
            continue
        svg, height = panel(group, y)
        parts.append(svg)
        y += height + 16
    note = any(r["truncated"] for r in rows)
    if note:
        parts.append(f'<text class="mu" x="{LEFT}" y="{y}">* a run stopped early (time budget): the figure covers '
                     "the frames it finished</text>")
        y += 20
    head = (
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {WIDTH} {y}" width="{WIDTH}" height="{y}" '
        'font-family="system-ui, -apple-system, Segoe UI, sans-serif" font-size="12" role="img" '
        'aria-label="Bar chart of median seconds per frame, Bullet and Box3D, by scenario">\n'
        "<style>\n"
        ".bg{fill:#fcfcfb}.tx{fill:#0b0b0b}.mu{fill:#52514e}.grid{stroke:#e1e0d9}.axis{stroke:#c3c2b7}\n"
        f".bullet{{fill:{BULLET}}}.box{{fill:{BOX3D}}}\n"
        "@media (prefers-color-scheme: dark){.bg{fill:#151515}.tx{fill:#f0efec}.mu{fill:#c3c2b7}"
        ".grid{stroke:#2c2c2a}.axis{stroke:#383835}}\n"
        "</style>\n"
        f'<rect class="bg" width="{WIDTH}" height="{y}"/>\n'
        f'<rect class="bullet" x="{LEFT}" y="16" width="10" height="10" rx="2"/>'
        f'<text class="mu" x="{LEFT + 16}" y="25">Bullet</text>'
        f'<rect class="box" x="{LEFT + 80}" y="16" width="10" height="10" rx="2"/>'
        f'<text class="mu" x="{LEFT + 96}" y="25">Box3D</text>\n'
        f'<text class="mu" x="{LEFT}" y="48">Median of frames 2 onward, averaged over each scenario\'s variants.</text>\n'
    )
    return head + "\n".join(parts) + "\n</svg>\n"


def write(records, path):
    """Writes the chart to `path`; False when there is nothing to draw."""
    svg = render(records)
    if svg is None:
        return False
    with open(path, "w", encoding="utf-8") as f:
        f.write(svg)
    return True


def main(argv):
    if len(argv) != 3:
        print(__doc__.strip().split("\n\n")[1])
        return 2
    with open(argv[1]) as f:
        records = json.load(f)
    if not write(records, argv[2]):
        print("no scenario has runs of both Box3D and Bullet in that file")
        return 1
    print("wrote " + argv[2])
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
