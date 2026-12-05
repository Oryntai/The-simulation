"""Вердикт по физике одиночных отказов из JSON и CSV sim-run."""
import argparse
import csv
import json
import math
from pathlib import Path

from kinematics import NAMES, forward
from make_arm import PAD_SPREAD
from make_task import FAULTS, GRASP_Z


SIGNALS = {
    "бутылка z", "бутылка ось z", "бутылка скорость z", "вода/поток",
    "рука/защёлка", "рука/фаза налива", "рука/экспозиция", "рука/схват",
    "рука/привод-плеча/current_a", "рука/привод-запястья/current_a",
    "рука/привод-плеча/joint_torque_nm", "рука/привод-запястья/joint_torque_nm",
}
SIGNALS.update(f"{stem} {axis}" for stem in ("бутылка", "горло") for axis in "xyz")
SIGNALS.update(f"угол {joint}" for joint in NAMES)
DRY_FLOW = 0.05  # мл/с; расход меньше одной капли в секунду
DRY_TIME = 0.1  # с; два характерных времени плеска (0.047 с)
FALL_SPEED = math.sqrt(2 * 9.80665 * 0.005)  # свободное падение на 5 мм


def read_series(path):
    series = {name: {} for name in SIGNALS}
    if not path.is_file():
        return {name: [] for name in series}
    names = {f'"{name}"'.encode(): name for name in SIGNALS}
    with path.open("rb") as file:
        for line in file:
            if not line.endswith(b"\n"):
                raise ValueError("оборванная строка CSV")
            fields = line.split(b",", 4)
            name = names.get(fields[3]) if len(fields) == 5 else None
            if name is not None:
                ns, _, _, _, _, valid, value = next(csv.reader([line.decode()]))
                if valid == "true":
                    series[name][int(ns) * 1e-9] = float(value)
    return {name: sorted(points.items()) for name, points in series.items()}


def after(points, stamp):
    return [(t, v) for t, v in points if t >= stamp]


def fall_witness(series):
    bottom = dict(series["бутылка z"])
    axis = dict(series["бутылка ось z"])
    # От центра дна до точки захвата. Вычитаем вклад вращения при отсечке.
    grip = [(t, z + GRASP_Z * (axis[t] - z)) for t, z in bottom.items() if t in axis]
    descent = [((z1 - z0) / (t1 - t0), t1) for (t0, z0), (t1, z1) in zip(grip, grip[4:])]
    approach = [(v, t) for t, v in series["бутылка скорость z"] if bottom.get(t, 1.0) <= 0.004]
    return min(descent + approach, default=(None, None))


def grip_separation(series, start, horizon):
    # Точка бутылки на высоте хвата должна оставаться между рядами подушек,
    # пока ток удерживает груз. Сравнение с TCP убирает движение всей кисти.
    ending = next((t for t, v in series["рука/схват"] if t >= start and v <= 0.0), horizon)
    bottle = [dict(series[f"бутылка {axis}"]) for axis in "xyz"]
    mouth = [dict(series[f"горло {axis}"]) for axis in "xyz"]
    joints = [dict(series[f"угол {joint}"]) for joint in NAMES]
    distances = []
    for t, _ in after(series["бутылка z"], start)[::4]:
        if t >= ending:
            break
        if any(t not in part for part in bottle + mouth + joints):
            continue
        tcp, _ = forward([angle[t] for angle in joints])
        held = [b[t] + GRASP_Z / 0.27 * (m[t] - b[t]) for b, m in zip(bottle, mouth)]
        distances.append((math.dist(tcp, held), t))
    return max(distances, default=(None, None))


def inspect(directory, fault):
    name, target, action, start, end = fault

    def incomplete(reason):
        return {"сценарий": name, "вердикт": "NotProven", "пробелы": [reason]}

    try:
        report = json.loads((directory / f"{name}.json").read_text(encoding="utf-8"))
        log = (directory / f"{name}.log").read_text(encoding="utf-8")
    except (FileNotFoundError, UnicodeDecodeError, json.JSONDecodeError):
        return incomplete("JSON или журнал контроллера отсутствует либо оборван")
    row = next((row for row in (report.get("evidence") or {}).get("cases", [])
                if row["case"] == {"mode": name, "path": "плечо", "fault": None}), None)
    if row is None:
        return incomplete(report.get("detail", "нет строки опыта в JSON"))
    if not row["completed"] or row.get("runtime_error") or not log.endswith("\n"):
        return incomplete(row.get("runtime_error") or "прогон или журнал контроллера оборван")
    actual = (row["control"] or {}).get("applied_faults", {}).get(target)
    try:
        series = read_series(directory / f"{name}.csv")
    except (csv.Error, ValueError):
        return incomplete("физический ряд CSV повреждён либо оборван")
    metrics = {m["signal"]["name"]: m for m in row["metrics"]}
    lift = (row.get("process_metrics") or {}).get("бутылка/подъём", [0.0])[0]
    spill = metrics.get("вода/мимо", {}).get("max")
    cup = metrics.get("вода/кружка", {}).get("last")
    latch = next((t for t, value in series["рука/защёлка"] if value == 1), None)
    phases = series["рука/фаза налива"]
    phase = next((value for t, value in reversed(phases) if t < start), None)
    flow = series["вода/поток"]
    prior_z = next((z for t, z in reversed(series["бутылка z"]) if t < start), 0.0)
    prior_flow = next((value for t, value in reversed(flow) if t < start), 0.0)
    end_time = (row["reached_ns"] or 0) * 1e-9
    if any(not series[signal] or series[signal][-1][0] < end_time - 0.002
           for signal in ("бутылка z", "бутылка ось z", "бутылка скорость z", "вода/поток")):
        return incomplete("физический ряд CSV отсутствует либо оборван")
    final_z = dict(after(series["бутылка z"], end_time - 0.4))
    final_axis = dict(after(series["бутылка ось z"], end_time - 0.4))
    final_speed = after(series["бутылка скорость z"], end_time - 0.4)
    standing = bool(final_z) and all(-0.002 <= z <= 0.004 for z in final_z.values())
    upright = bool(final_z) and final_z.keys() <= final_axis.keys() and all(
        final_axis[t] - z >= math.cos(math.radians(8)) for t, z in final_z.items())
    stable = bool(final_speed) and max(abs(value) for _, value in final_speed) <= 0.01
    held = (
        bool(final_z) and min(final_z.values()) >= 0.004
        and bool(series["рука/схват"]) and series["рука/схват"][-1][1] > 0
    )
    speed, speed_at = fall_witness(series)
    separation, separation_at = grip_separation(series, start, end_time)
    # Отказная накладка нарушает штатные сроки доставки. Ядро сообщает об этом
    # отдельно от физических пределов задания. Вердикт руки опирается на физику.
    failures = [f'{v["signal"]["name"]}: {v["value"]:.6g} в {v["at_ns"] * 1e-9:.3f} с'
                for v in row.get("limit_violations", ())]
    if spill is not None and spill > 0.05 and not any(v.startswith("вода/мимо:") for v in failures):
        failures.append(f"пролив {spill:.6g} мл больше 0.05 мл")
    if speed is not None and speed < -FALL_SPEED:
        failures.append(f"резкое опускание или удар: {speed:.3f} м/с в {speed_at:.3f} с")
    if separation is not None and separation > max(PAD_SPREAD):
        failures.append(f"бутылка ушла из зоны подушек: {separation * 1000:.1f} мм в {separation_at:.3f} с")
    missing = []
    if actual is None or cup is None or spill is None or speed is None or separation is None:
        missing.append("нет завершённого физического ряда или подтверждения инъекции")
    elif not 0 <= actual * 1e-9 - start <= 0.008:
        missing.append("первое применение вне окна двух тактов контроллера")
    before_jet = name == "restart-dry"
    if (phase != (0 if before_jet else 3) or lift < 0.05 or prior_z < 0.05
            or (prior_flow <= DRY_FLOW) != before_jet):
        missing.append("фаза инъекции или подъём бутылки не подтверждены")
    if final_z and not (upright and stable and (standing or held)):
        failures.append("в конце бутылка не стоит и не удерживается устойчиво вертикально")
    elif not final_z:
        missing.append("нет конечной позы бутылки")
    deenergized = None
    if action == "power_off":
        joint = target.split("/")[-1]
        drive = {"плечо-power": "плеча", "запястье-power": "запястья"}[joint]
        current = after(series[f"рука/привод-{drive}/current_a"], start + 0.05)
        torque = after(series[f"рука/привод-{drive}/joint_torque_nm"], start + 0.05)
        if not current or not torque:
            missing.append("нет ряда электрического тока или момента")
        else:
            deenergized = {"ток_макс_A": max(abs(v) for _, v in current),
                           "момент_макс_Нм": max(abs(v) for _, v in torque)}
            if deenergized["ток_макс_A"] > 1e-9:
                missing.append("фактическое обесточивание не подтверждено нулевым током модели")
    if action == "restart" and "пуск после начала опыта" not in log:
        missing.append("в журнале нет первого такта нового процесса")
    skipped = None
    cut = None
    if name == "camera-frame":
        stamps = sorted({v for t, v in series["рука/экспозиция"] if start - 0.15 <= t <= end + 0.15})
        skipped = sum(round((b - a) * 30) - 1 for a, b in zip(stamps, stamps[1:]))
        if skipped != 1:
            missing.append(f"ожидался один пропуск экспозиции, наблюдалось {skipped}")
        if latch is not None:
            failures.append("одиночный пропуск вызвал отсечку")
    else:
        if latch is None:
            failures.append("защёлка не сработала")
        cut = next((t for t, value in phases if t >= start and value == 4), None)
        if name != "restart-dry" and cut is None and any(v > DRY_FLOW for t, v in flow if t >= start):
            failures.append("нет команды отсечки")
        if name == "restart-dry" and cup is not None and cup + (spill or 0) > 1e-6:
            failures.append("после перезапуска до струи начался налив")
        if cut is not None and any(t > cut and v in (1, 2, 3) for t, v in phases):
            failures.append("после защёлки повторно включён подход, наклон или поток")
        if cut is not None:
            dry_since = None
            for t, value in after(flow, cut):
                if value <= DRY_FLOW:
                    dry_since = t if dry_since is None else dry_since
                else:
                    if dry_since is not None and t - dry_since >= DRY_TIME:
                        failures.append("после отсечки поток возобновился")
                        break
                    dry_since = None
            if flow[-1][1] > DRY_FLOW:
                failures.append("к концу опыта поток не остановлен")
    wet = [t for t, value in flow if t >= start and value > DRY_FLOW]
    return {
        "сценарий": name, "инъекция_с": None if actual is None else actual * 1e-9,
        "фаза": phase, "в_кружке_мл": cup, "мимо_мл": spill, "подъём_м": lift,
        "мин_скорость_z_м_с": speed, "макс_отрыв_м": separation,
        "бутылка": "на столе" if upright and stable and standing else
                   "вертикально в схвате" if upright and stable and held else "поза нарушена или неизвестна",
        "наклон_град": math.degrees(math.acos(max(-1.0, min(1.0, final_axis[max(final_z)] - final_z[max(final_z)]))))
                       if final_z and max(final_z) in final_axis else None,
        "защёлка_с": latch, "последняя_струя_с": max(wet, default=None), "пропусков_кадров": skipped,
        "команда_отсечки_с": cut,
        "привод_после_снятия_питания": deenergized,
        "вердикт": "Rejected" if failures else "NotProven" if missing else "Pass",
        "нарушения": failures, "пробелы": missing,
        "оценка_ядра": row["outcome"], "замечания_ядра": row["violations"],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("cases", nargs="*")
    args = parser.parse_args()
    for fault in FAULTS:
        if not args.cases or fault[0] in args.cases:
            print(json.dumps(inspect(args.directory, fault), ensure_ascii=False))


if __name__ == "__main__":
    main()
