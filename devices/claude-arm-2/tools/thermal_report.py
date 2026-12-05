"""Серия В.4 и сводка по четырём AK60-6. Python 3.11+."""

import argparse
import json
import math
from pathlib import Path
import subprocess
import tempfile
import tomllib

from make_arm import device, drives
from make_variants import ARM, LAYOUTS, TASK_FILES, WORLD_FILES, blocks, generate
from journal_csv import scalar_rows


AK = [name for name, part, *_ in drives() if part.startswith("cubemars-ak60-6")]
WRIST = "привод-запястья"
RATED_NM, PEAK_NM = 3.0, 9.0  # Паспорт CubeMars AK60-6 V1.1 KV140
INITIAL = {"winding_c": "initial_winding_temp_c", "housing_c": "initial_housing_temp_c"}
FIELDS = (*INITIAL, "current_a", "joint_torque_nm", "winding_overheated")
SIGNALS = {f"рука/{name}/{field}": (name, field) for name in AK for field in FIELDS}
SIM = ARM.parents[1] / "target/debug/sim-run"


def thermal_device(previous=None, limit=None):
    text = device(thermal=True)
    drive_text, sensors = text.split("[[sensors]]", 1)
    segments = blocks(drive_text, "drives")
    for index, drive in enumerate(tomllib.loads(text)["drives"], 1):
        name = drive["name"]
        if name not in AK:
            continue
        values = {}
        if previous is not None:
            values.update({key: previous[name][field]["last"] for field, key in INITIAL.items()})
        if limit is not None:
            values["max_winding_temp_c"] = limit
        segments[index] = segments[index].rstrip() + "\n" + "".join(
            f"{key} = {value!r}\n" for key, value in values.items()
        ) + "\n"
    return "".join(segments) + "[[sensors]]" + sensors


def duration_above(left, right, limit):
    """Доля интервала выше |limit| при линейной интерполяции знакового момента."""
    low, high = sorted((left, right))
    if low == high:
        return float(abs(low) > limit)
    inside = max(0.0, min(high, limit) - max(low, -limit))
    return 1.0 - inside / (high - low)


def collect(path, horizon_ns, limit=None):
    result = {name: {} for name in AK}
    above_ns = 0.0
    for at, signal, value in scalar_rows(path, SIGNALS):
        name, field = SIGNALS[signal]
        row = result[name].setdefault(field, {"first": value, "peak_abs": abs(value), "peak": value})
        if "last_ns" in row and at < row["last_ns"]:
            raise ValueError(f"{signal}: время отсчётов убывает")
        if name == WRIST and field == "joint_torque_nm" and "last_ns" in row:
            above_ns += (at - row["last_ns"]) * duration_above(row["last"], value, RATED_NM)
        row["last_ns"], row["last"] = at, value
        row["peak_abs"] = max(row["peak_abs"], abs(value))
        row["peak"] = max(row["peak"], value)
    for name, rows in result.items():
        required = [*INITIAL, "current_a"]
        if name == WRIST:
            required.append("joint_torque_nm")
        if limit is not None:
            required.append("winding_overheated")
        for field in required:
            if field not in rows or rows[field]["last_ns"] < horizon_ns - 1_000_000:
                raise ValueError(f"{name}/{field}: журнал не дошёл до конца ({horizon_ns} нс)")
    return {"ak": result, "above_rated_s": above_ns * 1e-9, "winding_limit_c": limit}


def report(rows):
    print("| Цикл | AK | Обмотка, пик °C | Обмотка/корпус, конец °C | Пик тока по модулю, А | winding_overheated |")
    print("| --- | --- | ---: | ---: | ---: | --- |")
    for cycle, entry in enumerate(rows, 1):
        for name, ak in entry["ak"].items():
            flag = ak.get("winding_overheated")
            verdict = ("да" if flag["peak"] > 0 else "нет") if flag else "NotAnalyzed"
            print(f"| {cycle} | {name} | {ak['winding_c']['peak']:.3f} | "
                  f"{ak['winding_c']['last']:.3f} / {ak['housing_c']['last']:.3f} | "
                  f"{ak['current_a']['peak_abs']:.3f} | {verdict} |")
    print("\nЗапястье, паспорт CubeMars: 3 Н·м длительно, 9 Н·м пик. Время — оценка по сохранённым отсчётам.\n")
    print("| Цикл | Пик момента по модулю, Н·м | Выше 3 Н·м, с | Выше 9 Н·м |")
    print("| --- | ---: | ---: | --- |")
    for cycle, entry in enumerate(rows, 1):
        peak = entry["ak"][WRIST]["joint_torque_nm"]["peak_abs"]
        print(f"| {cycle} | {peak:.3f} | {entry['above_rated_s']:.4f} | {'да' if peak > PEAK_NM else 'нет'} |")
    print(f"\nВсего выше 3 Н·м: {sum(entry['above_rated_s'] for entry in rows):.4f} с.")
    for name in AK:
        peak = max(entry["ak"][name]["winding_c"]["peak"] for entry in rows)
        print(f"- {name}, пик за серию {peak:.3f} °C.")


def run(layout, limit, smoke):
    variants = ARM / "variants"
    variants.mkdir(exist_ok=True)
    folder = Path(tempfile.mkdtemp(prefix="thermal-", dir=variants))
    print(f"Результаты: {folder}", flush=True)
    files = {name: (ARM / name).read_bytes().decode("utf-8") for name in (*WORLD_FILES, *TASK_FILES)}
    if tomllib.loads(device()) != tomllib.loads(files["device.toml"]):
        raise ValueError("Штатный device.toml расходится с генератором")
    generate(folder.name, files, {}, {}, "thermal")
    suffix = LAYOUTS[layout]
    horizon = tomllib.loads(files[f"acceptance{suffix}.toml"])["modes"][0]["horizon_ns"]
    csv_path = folder / "journal.csv"
    if smoke:
        # Две короткие части одного сухого опыта, с различимыми температурами запуска.
        previous = {name: {field: {"last": 30.0 + index + 5 * (field == "winding_c")}
                           for field in INITIAL} for index, name in enumerate(AK)}
        horizon = 20_000_000
    else:
        previous = None
    rows = []
    for index in range(1, (2 if smoke else 10) + 1):
        prefix = folder / f"cycle-{index:02d}"
        (folder / "device.toml").write_text(thermal_device(previous, limit), encoding="utf-8")
        command = [str(SIM), str(folder / f"world{suffix}.toml"), "--json", "--csv", str(csv_path)]
        command += ["--duration", "0.020"] if smoke else [
            "--task", str(folder / f"acceptance{suffix}.toml"), "--case", "налив", "--path", "плечо"
        ]
        print(f"Цикл {index}", flush=True)
        with prefix.with_suffix(".json").open("wb") as output, prefix.with_suffix(".log").open("wb") as log:
            status = subprocess.run(command, cwd=ARM, stdout=output, stderr=log).returncode
        if status:
            raise ValueError(f"sim-run завершился с кодом {status}, см. {prefix.with_suffix('.log')}")
        entry = collect(csv_path, horizon, limit)
        if previous is not None:
            for name in AK:
                for field in INITIAL:
                    if not math.isclose(entry["ak"][name][field]["first"], previous[name][field]["last"],
                                        abs_tol=0.02, rel_tol=0):
                        raise ValueError(f"{name}/{field}: перенос начальной температуры не подтверждён")
        prefix.with_suffix(".thermal.json").write_text(json.dumps(entry, ensure_ascii=False, indent=2), encoding="utf-8")
        csv_path.unlink()
        previous = entry["ak"]
        rows.append(entry)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", nargs="?", type=Path)
    parser.add_argument("--run", action="store_true")
    parser.add_argument("--smoke", action="store_true", help="сухой опыт с проверкой переноса")
    parser.add_argument("--layout", choices=LAYOUTS, default="a")
    parser.add_argument("--limit", type=float, help="подтверждённый предел температуры обмотки, °C")
    args = parser.parse_args()
    if args.limit is not None and (not math.isfinite(args.limit) or args.limit <= 25):
        parser.error("--limit должен быть конечным и выше начальных 25 °C")
    try:
        if args.run:
            rows = run(args.layout, args.limit, args.smoke)
        elif args.directory:
            rows = [json.loads(path.read_text(encoding="utf-8"))
                    for path in sorted(args.directory.glob("cycle-*.thermal.json"))]
            if not rows:
                raise ValueError("нет результатов циклов")
        else:
            parser.error("укажите --run или каталог результатов")
        report(rows)
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
