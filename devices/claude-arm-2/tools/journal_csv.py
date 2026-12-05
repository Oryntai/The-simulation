"""Чтение скалярных каналов журнала sim-run."""

import csv
import math
import re


HEADER = ["time_ns", "kind", "source", "name", "unit", "valid", "value"]
PHASE = re.compile(r"фаза налива (\d+) нс: (\w+)")


def selected_rows(path, names, kinds):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.reader(stream)
        if next(reader, []) != HEADER:
            raise ValueError(f"{path}: ожидается CSV журнала sim-run")
        for row in reader:
            if row[3] in names and row[1] in kinds and row[5] == "true":
                yield row


def scalar_rows(path, names, kinds=("truth",)):
    for at, _, _, name, _, _, value in selected_rows(path, names, kinds):
        value = float(value)
        if not math.isfinite(value):
            raise ValueError(f"{path}: неконечное значение {name} при {at} нс")
        yield int(at), name, value


def pour_phases(log):
    return sorted((int(at), phase) for at, phase in PHASE.findall(log))
