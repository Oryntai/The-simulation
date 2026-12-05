"""Сводка разброса по парам <вариант>-<раскладка>.json/.log в формате Markdown."""

import argparse
import json
import math
import os
from pathlib import Path
import re

from make_arm import LAYOUTS


DEFAULT_OUT = Path(__file__).resolve().parents[4] / "sim-work" / "scatter"
NUMBER = r"(-?\d+(?:\.\d+)?)"
VISION = re.compile(
    rf"вижу: бутылка \({NUMBER}, {NUMBER}\) мм[^\n]*?кружка \({NUMBER}, {NUMBER}\) мм"
)


def camera_error(log, bottle_at, mug_at):
    match = VISION.search(log)
    if match is None:
        return None, None
    bx, by, mx, my = map(float, match.groups())
    return tuple(math.hypot(x - x0 * 1000, y - y0 * 1000)
                 for x, y, (x0, y0) in ((bx, by, bottle_at), (mx, my, mug_at)))


def displacement(metrics, name, start):
    x, y = (metrics.get(f"{name} {axis}", {}).get("last") for axis in "xy")
    if x is None or y is None:
        return None
    return math.hypot(x - start[0], y - start[1]) * 1000


def report_row(directory, stem, variant, layout):
    json_path = directory / f"{stem}.json"
    log_path = directory / f"{stem}.log"
    log = log_path.read_text(encoding="utf-8", errors="replace") if log_path.exists() else ""
    bottle_at, mug_at, _ = LAYOUTS["" if layout == "a" else layout]
    bottle_error, mug_error = camera_error(log, bottle_at, mug_at)
    violations = []
    metrics = {}
    try:
        data = json.loads(json_path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError):
        exit_code = re.findall(r"(?m)^sim-run exit: (\d+)$", log)
        status = f"нет корректного JSON (exit {exit_code[-1]})" if exit_code else "нет корректного JSON"
    else:
        evidence = data.get("evidence") or {}
        cases = evidence.get("cases") or []
        case = next((item for item in cases if item.get("case") == {
            "mode": "налив", "path": "плечо", "fault": None
        }), {})
        metrics = {metric["signal"]["name"]: metric for metric in case.get("metrics") or []}
        violations = [item for entry in cases for item in entry.get("violations") or []]
        status = " / ".join(str(part) for part in (data.get("status"), case.get("outcome")) if part)
        if case.get("runtime_error"):
            status += f" / {case['runtime_error']}"
    return (variant, layout,
            number(metrics.get("вода/кружка", {}).get("last"), 4),
            number(metrics.get("вода/мимо", {}).get("max"), 4),
            number(displacement(metrics, "кружка", mug_at)),
            number(displacement(metrics, "бутылка", bottle_at)),
            number(bottle_error), number(mug_error),
            "<br>".join(item if isinstance(item, str) else json.dumps(item, ensure_ascii=False)
                        for item in violations) or ("0" if metrics else "—"),
            status or "—")


def number(value, precision=2):
    return "—" if value is None else f"{value:.{precision}f}"


def markdown_row(values):
    return "| " + " | ".join(value.replace("|", "\\|").replace("\n", "<br>") for value in values) + " |"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", nargs="?", type=Path,
                        default=Path(os.environ.get("SCATTER_OUT", DEFAULT_OUT)))
    args = parser.parse_args()
    stems = {path.stem for pattern in ("*.json", "*.log") for path in args.directory.glob(pattern)}
    runs = [(stem, *stem.rsplit("-", 1)) for stem in sorted(stems) if stem.endswith(("-a", "-b", "-c"))]
    if not runs:
        parser.error(f"В {args.directory} нет результатов разброса")
    print(markdown_row(("Вариант", "Раскладка", "В кружке, мл", "Мимо, макс. мл",
                        "Сдвиг кружки, мм", "Сдвиг бутылки, мм", "Камера: бутылка, мм",
                        "Камера: кружка, мм", "Нарушения", "Статус")))
    print(markdown_row(["---"] * 10))
    for stem, variant, layout in runs:
        print(markdown_row(report_row(args.directory, stem, variant, layout)))


if __name__ == "__main__":
    main()
