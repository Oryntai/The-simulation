"""Сводка разброса по парам <вариант>-<раскладка>.json/.log в формате Markdown."""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import re
import tomllib

from make_arm import LAYOUTS
from journal_csv import HEADER, pour_phases, scalar_rows, selected_rows


DEFAULT_OUT = Path(__file__).resolve().parents[4] / "sim-work" / "scatter"
ARM = Path(__file__).resolve().parents[1]
WATER_OUT = ARM / "variants/results-water"
WATER_CHANNELS = {"вода/мимо", "вода/поток", "вода/кружка"}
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


def report_row(directory, stem, variant, layout, water=False):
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
    row = (variant, layout,
            number(metrics.get("вода/кружка", {}).get("last"), 4),
            number(metrics.get("вода/мимо", {}).get("max"), 4),
            number(displacement(metrics, "кружка", mug_at)),
            number(displacement(metrics, "бутылка", bottle_at)),
            number(bottle_error), number(mug_error),
            "<br>".join(item if isinstance(item, str) else json.dumps(item, ensure_ascii=False)
                        for item in violations) or ("0" if metrics else "—"),
            status or "—")
    if water:
        return row + water_details(directory / f"{stem}.csv", variant, log, metrics)
    return row


def water_details(path, variant, log, metrics):
    """Первое наблюдаемое пересечение и признак насыщения расхода."""
    if not path.exists():
        return ("—", "—", "—", "—", "NotAnalyzed")
    case = tomllib.loads((ARM / "variants" / variant / "case.toml").read_text(encoding="utf-8"))
    cap = case["models"]["вода"]["vessels"]["бутылка"]["glug_ml_s"]["value"]
    phases = pour_phases(log)
    first, at_51 = None, None
    flows = {}
    for at, name, value in scalar_rows(path, WATER_CHANNELS):
        if name == "вода/мимо" and first is None and value > 0.05:
            first = at
        if name == "вода/кружка" and at <= 51_000_000_000:
            if at_51 is None or at >= at_51[0]:
                at_51 = at, value
        if name == "вода/поток":
            flows[at] = value
    peak = max(flows.values(), default=None)
    if peak is None or metrics.get("вода/поток", {}).get("last_ns", 0) < 51_999_000_000:
        glug = "NotAnalyzed"
    elif math.isclose(peak, cap, rel_tol=0.0, abs_tol=1e-9):
        glug = "да, по достижению потолка"
    elif peak < cap:
        glug = "нет"
    else:
        glug = "не определён по суммарному потоку"
    dose = number(at_51[1], 4) if at_51 and at_51[0] >= 50_999_000_000 else "—"
    if first is None:
        return dose, "—", "—", "—", glug
    before = [at for at in flows if at <= first]
    phase = next((phase for at, phase in reversed(phases) if at <= first),
                 "вне налива" if phases else "NotAnalyzed")
    return dose, number(first * 1e-9, 6), phase, number(flows[max(before)] if before else None, 4), glug


def extract(campaign, source, prefix):
    names, kinds = WATER_CHANNELS, ("truth",)
    if campaign == "bending":
        from link_bending import CHANNELS
        names, kinds = CHANNELS, ("truth", "observation")
    target = Path(f"{prefix}.csv")
    temporary = target.with_suffix(".csv.tmp")
    with temporary.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(HEADER)
        writer.writerows(selected_rows(source, names, kinds))
    temporary.replace(target)


def water_brackets(rows):
    """Соседние проверенные уровни с разным исходом критерия пролива."""
    spec = tomllib.loads((ARM / "water.toml").read_text(encoding="utf-8"))
    outcomes = {(variant, layout): status for variant, layout, status in rows}
    print("\nПары соседних уровней с разным исходом по проливу > 0.05 мл.\n")
    found = False
    for layout in "abc":
        for key, factor in spec["factors"].items():
            variants = [f"water-{key}-lo", "water-nominal", f"water-{key}-hi"]
            levels = [factor["lo"], factor["nominal"], factor["hi"]]
            for left, right in ((0, 1), (1, 2)):
                a, b = (outcomes.get((variants[i], layout)) for i in (left, right))
                if a is not None and b is not None and a != b:
                    found = True
                    passed, failed = (right, left) if a else (left, right)
                    print(f"- {layout}, {key}: проходит {levels[passed]}, превышает {levels[failed]}.")
    if not found:
        print("Среди проверенных соседних пар граница не обнаружена.")


def number(value, precision=2):
    return "—" if value is None else f"{value:.{precision}f}"


def markdown_row(values):
    return "| " + " | ".join(value.replace("|", "\\|").replace("\n", "<br>") for value in values) + " |"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", nargs="?", type=Path)
    parser.add_argument("--water", action="store_true")
    parser.add_argument("--extract", choices=("water", "bending"))
    parser.add_argument("prefix", nargs="?", type=Path)
    args = parser.parse_args()
    if args.extract:
        if not args.directory or not args.prefix:
            parser.error("--extract требует исходный CSV и префикс результата")
        extract(args.extract, args.directory, args.prefix)
        return
    if args.directory is None:
        args.directory = Path(os.environ.get("SCATTER_OUT", WATER_OUT if args.water else DEFAULT_OUT))
    stems = {path.stem for pattern in ("*.json", "*.log") for path in args.directory.glob(pattern)}
    runs = [(stem, *stem.rsplit("-", 1)) for stem in sorted(stems) if stem.endswith(("-a", "-b", "-c"))]
    if not runs:
        parser.error(f"В {args.directory} нет результатов разброса")
    if args.water:
        runs = [run for run in runs if run[1].startswith("water-")]
        if not runs:
            parser.error(f"В {args.directory} нет результатов воды")
    columns = ("Вариант", "Раскладка", "В кружке, мл", "Мимо, макс. мл",
                        "Сдвиг кружки, мм", "Сдвиг бутылки, мм", "Камера: бутылка, мм",
                        "Камера: кружка, мм", "Нарушения", "Статус")
    if args.water:
        columns += ("В кружке к 51 с, мл", "Первое превышение, с", "Фаза", "Поток, мл/с", "Бульканье")
    print(markdown_row(columns))
    print(markdown_row(["---"] * len(columns)))
    rows = []
    for stem, variant, layout in runs:
        row = report_row(args.directory, stem, variant, layout, args.water)
        print(markdown_row(row))
        if args.water:
            if row[11] != "—":
                rows.append((variant, layout, True))
            elif row[3] != "—" and row[10] != "—" and row[14] != "NotAnalyzed":
                rows.append((variant, layout, False))
    if args.water:
        water_brackets(rows)


if __name__ == "__main__":
    main()
