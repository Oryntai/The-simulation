"""В.3: упругий изгиб труб на позах налива из скалярного журнала sim-run."""

import argparse
from bisect import bisect_right
from dataclasses import dataclass
import json
import math
from pathlib import Path
import re

from journal_csv import pour_phases, scalar_rows
from kinematics import CHAIN, G_VEC, NAMES, apply, link_frames
from make_arm import (
    E_ROLL, FOREARM_TUBE_CENTER, FOREARM_TUBE_E, FOREARM_TUBE_KG, FOREARM_TUBE_RHO,
    FOREARM_TUBE_SIZE, G, L1, L2B, LINKS, MUG_H, MUG_R_IN, PET_KG, SHOULDER_TUBE_CENTER,
    SHOULDER_TUBE_E, SHOULDER_TUBE_KG, SHOULDER_TUBE_RHO, SHOULDER_TUBE_SIZE, TCP,
    WATER_DENSITY_KG_M3, WATER_ML,
)


ANGLES = tuple(f"угол {name}" for name in NAMES)
ATI = tuple(f"рука/{name}/{axis}" for name in ("сила", "момент") for axis in "xyz")
NECK, RIM, MUG = (tuple(f"{name} {axis}" for axis in "xyz") for name in ("горло", "обод", "кружка"))
FLOW, VOLUME = "вода/поток", "вода/бутылка"
CHANNELS = {*ANGLES, *ATI, *NECK, *RIM, *MUG, FLOW, VOLUME}
SPECS = {link["name"]: link["mass_parts"] for link in LINKS}


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def scale(a, k):
    return tuple(x * k for x in a)


def sub(a, b):
    return add(a, scale(b, -1))


def cross(a, b):
    x, y, z = a
    u, v, w = b
    return y * w - z * v, z * u - x * w, x * v - y * u


@dataclass(frozen=True)
class Tube:
    link: str
    size: tuple
    center: float
    mass: float
    density: float
    young: float

    @property
    def inner(self):
        radius, length = self.size
        return math.sqrt(radius**2 - self.mass / (math.pi * length * self.density))

    @property
    def ei(self):
        return self.young * math.pi / 4 * (self.size[0]**4 - self.inner**4)


TUBES = (
    Tube("плечо", SHOULDER_TUBE_SIZE, SHOULDER_TUBE_CENTER, SHOULDER_TUBE_KG,
         SHOULDER_TUBE_RHO, SHOULDER_TUBE_E),
    Tube("рукав", FOREARM_TUBE_SIZE, FOREARM_TUBE_CENTER, FOREARM_TUBE_KG,
         FOREARM_TUBE_RHO, FOREARM_TUBE_E),
)


def response(axis, length, ei, station, force, moment):
    """Поворот и прогиб конца от силы и момента в сечении station по Эйлеру–Бернулли."""
    # Интегралы кривизны с весами 1 и (L−x) от заделки до точки приложения.
    slope = add(scale(cross(axis, force), station**2 / 2), scale(moment, station))
    bend = add(scale(cross(axis, force), station**2 * (length / 2 - station / 6)),
               scale(moment, station * (length - station / 2)))
    # Момент вокруг оси трубы относится к кручению.
    slope = sub(slope, scale(axis, math.fsum(x * y for x, y in zip(axis, slope))))
    return scale(cross(bend, axis), 1 / ei), scale(slope, 1 / ei)


def tube_deflection(tube, frames, neck, wrench):
    origin, rot, _ = frames[tube.link]
    _, length = tube.size
    axis = apply(rot, (0, 0, 1))
    tip = add(origin, scale(axis, tube.center + length / 2))
    start = sub(tip, scale(axis, length))
    # Собственный вес трубы — равномерная нагрузка q. Остальные массы заданы эскизом.
    distributed = scale(G_VEC, tube.mass / length)
    moment_density = cross(axis, distributed)
    offset = scale(cross(moment_density, axis), length**4 / (8 * tube.ei))
    turn = scale(moment_density, length**3 / (6 * tube.ei))
    for name in CHAIN[CHAIN.index(tube.link):CHAIN.index("датчик")]:
        body, rotation, _ = frames[name]
        for index, (mass, _, _, local, _) in enumerate(SPECS[name]):
            if name == tube.link and index == 0:
                continue
            station = length
            if name == tube.link:
                station = min(length, local[2] - (tube.center - length / 2))
                if station <= 0:
                    continue
            point = add(body, apply(rotation, local))
            force = scale(G_VEC, mass)
            moment = cross(sub(point, add(start, scale(axis, station))), force)
            d, r = response(axis, length, tube.ei, station, force, moment)
            offset, turn = add(offset, d), add(turn, r)
    sensor, rotation, _ = frames["датчик"]
    # ATI выдаёт действие родителя на поддерево датчика. Нагрузка на трубу имеет обратный знак.
    force, moment = (scale(apply(rotation, part), -1) for part in wrench)
    d, r = response(axis, length, tube.ei, length, force, add(moment, cross(sub(sensor, tip), force)))
    offset, turn = add(offset, d), add(turn, r)
    return offset, turn, add(offset, cross(turn, sub(neck, tip)))


def reference():
    payload = PET_KG + WATER_ML * WATER_DENSITY_KG_M3 * 1e-6
    force = payload * G
    axis = (1.0, 0.0, 0.0)
    print(f"Сверка Эйлера–Бернулли: горизонтальные соосные трубы, бутылка {payload:.4f} кг.")
    total = 0.0
    for tube, wrist in zip(TUBES, (L1 + E_ROLL + L2B, L2B)):
        radius, length = tube.size
        arm = wrist + TCP - tube.center - length / 2
        mouth_arm = arm + 0.16  # Горло на 160 мм дальше центра хвата, соосный пример.
        moment = force * arm
        delta = force * length**3 / (3 * tube.ei) + moment * length**2 / (2 * tube.ei)
        theta = force * length**2 / (2 * tube.ei) + moment * length / tube.ei
        offset, turn = response(axis, length, tube.ei, length, (0, 0, -force), (0, moment, 0))
        assert math.isclose(-offset[2], delta) and math.isclose(turn[1], theta)
        mouth = (delta + mouth_arm * theta) * 1000
        total += mouth
        print(f"- {tube.link}: стенка {(radius - tube.inner) * 1000:.3f} мм, EI {tube.ei:.1f} Н·м², "
              f"конец {delta * 1000:.4f} мм / {math.degrees(theta):.5f}°, горло {mouth:.4f} мм.")
    print(f"Сумма у горла {total:.4f} мм. Сопоставимый ориентир ошибки камеры 1.0–1.9 мм.")


def snapshots(path, log):
    series = {}
    for at, name, value in scalar_rows(path, CHANNELS, ("truth", "observation")):
        series.setdefault(name, {})[at] = value
    rim_recorded = all(name in series for name in RIM)
    needed = {*ANGLES, *ATI, *NECK, *(RIM if rim_recorded else MUG), FLOW, VOLUME}
    missing = needed - series.keys()
    if missing:
        raise ValueError(f"в CSV отсутствуют каналы: {', '.join(sorted(missing))}")
    phases = pour_phases(log)
    start = next((at for at, phase in phases if phase == "Approach"), 0)
    end = next((at for at, phase in phases if phase == "Done"), math.inf)
    flow = sorted((at, value) for at, value in series[FLOW].items() if start <= at < end)
    wet = [(at, value) for at, value in flow if value > 0]
    if not wet:
        raise ValueError("в журнале отсутствует ненулевой расход в фазе налива")
    onset, peak, last = wet[0], max(wet, key=lambda row: row[1]), wet[-1]
    dry = next(((at, value) for at, value in flow if at > last[0] and value <= 0), None)
    before = next(((at, value) for at, value in reversed(flow) if at < onset[0]), None)
    if before is None or dry is None:
        raise ValueError("журнал должен захватывать сухие отсчёты перед началом и после налива")
    cut = next((at for at, phase in phases if phase == "Cut"), None)
    if cut is None:
        match = re.search(r"контроллер\s+([\d.]+) с, навык \d+: начало отсечки", log)
        if match:
            cut = round(float(match[1]) * 1e9)
    labels = [("Перед потоком", before), ("Пик потока", peak)]
    if cut is not None:
        labels.append(("Начало отсечки", min(flow, key=lambda row: abs(row[0] - cut))))
    labels.append(("Поток остановился", dry))
    times = {channel: sorted(series[channel]) for channel in needed}

    def value(channel, at):
        points = times[channel]
        index = bisect_right(points, at) - 1
        if index < 0 or at - points[index] > 2_000_000:
            raise ValueError(f"{channel}: нет синхронного отсчёта к {at / 1e9:.6f} с")
        return series[channel][points[index]]

    if not rim_recorded:
        print("Центр обода оценён по дну и высоте кружки 95 мм, ось кружки принята вертикальной.")
    for label, (at, rate) in labels:
        p = tuple(value(name, at) for name in NECK)
        rim = (tuple(value(name, at) for name in RIM) if rim_recorded
               else add(tuple(value(name, at) for name in MUG), (0, 0, MUG_H)))
        q = [value(name, at) for name in ANGLES]
        wrench = tuple(value(name, at) for name in ATI)
        frames, _ = link_frames(q)
        yield label, at, rate, value(VOLUME, at), sub(p, rim), [
            tube_deflection(tube, frames, p, (wrench[:3], wrench[3:])) for tube in TUBES
        ]


def report(path, log):
    rows = list(snapshots(path, log))
    print("\nИстинные позы, нагрузка по ATI и весам эскизных звеньев. Смещение края в плоскости XY.")
    print("| Фаза | с | мл/с | В бутылке, мл | Плечо мм / ° | Предплечье мм / ° | "
          "ΔXY, мм | ΔZ, мм | Z над ободом, мм | Запас XY обода до → после, мм |")
    print("| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |")
    for label, at, rate, volume, relative, beams in rows:
        fields = " | ".join(f"{math.hypot(*d)*1000:.4f} / {math.degrees(math.hypot(*r)):.5f}"
                            for d, r, _ in beams)
        correction = add(beams[0][2], beams[1][2])
        new = add(relative, correction)
        margins = [(MUG_R_IN - math.hypot(*point[:2])) * 1000 for point in (relative, new)]
        print(f"| {label} | {at/1e9:.6f} | {rate:.3f} | {volume:.2f} | {fields} | "
              f"{math.hypot(*correction[:2])*1000:.4f} | {correction[2]*1000:+.4f} | "
              f"{relative[2]*1000:.2f} | {margins[0]:.2f} → {margins[1]:.2f} |")


def legacy(log, summary):
    mug = re.search(r"повторный взгляд с бутылкой: кружка \(([-\d.]+), ([-\d.]+)\) мм, край ([-\d.]+) мм, радиус ([-\d.]+) мм", log)
    if mug:
        mx, my, mz, radius = map(float, mug.groups())
        pattern = r"контроллер\s+([\d.]+) с, навык \d+: (Flow|Settle):.*?горло \(([-\d.]+), ([-\d.]+), ([-\d.]+)\)"
        rows = [(float(at), phase, float(z) - mz, radius - math.hypot(float(x) - mx, float(y) - my))
                for at, phase, x, y, z in re.findall(pattern, log)]
        if rows:
            print("\nГеометрия по округлённой телеметрии контроллера.")
            print(f"Высота горла над видимым ободом {min(row[2] for row in rows):.1f}–"
                  f"{max(row[2] for row in rows):.1f} мм, наименьший запас XY {min(row[3] for row in rows):.1f} мм.")
    if summary:
        data = json.loads(summary.read_text(encoding="utf-8"))
        for case in data["evidence"]["cases"]:
            if case["case"] == {"mode": "налив", "path": "плечо", "fault": None}:
                for metric in case.get("metrics") or []:
                    if metric["signal"]["name"] == FLOW:
                        print(f"Пик расхода {metric['max']:.3f} мл/с при {metric['max_at_ns']/1e9:.6f} с.")
    print("Фактический изгиб: NotAnalyzed. Нужны синхронные ряды всех шести углов, "
          "Fx/Fy/Fz и Mx/My/Mz ATI, истинные XYZ горла и обода (или дна), объём бутылки и расход.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path, help="скалярный CSV sim-run или извлечение В.3")
    parser.add_argument("--log", type=Path, help="stderr контроллера с фазами")
    parser.add_argument("--summary", type=Path, help="сводный JSON sim-run для старого stderr")
    args = parser.parse_args()
    try:
        log = args.log.read_text(encoding="utf-8") if args.log else ""
        reference()
        if args.csv:
            report(args.csv, log)
        elif args.log or args.summary:
            legacy(log, args.summary)
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
