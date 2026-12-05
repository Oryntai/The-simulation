"""Собрать миры разброса из штатных TOML. Требуется Python 3.11+."""

import argparse
import math
import os
from pathlib import Path
import re
import tomllib

from make_arm import PET_KG, WATER_DENSITY_KG_M3, WATER_ML, bottle


ARM = Path(__file__).resolve().parents[1]
LAYOUTS = {"a": "", "b": "-b", "c": "-c"}
WORLD_FILES = ("device.toml", "bottle.toml", "mug.toml", "case.toml",
               "contact-materials.toml", "profile.toml",
               *(f"world{suffix}.toml" for suffix in LAYOUTS.values()))
TASK_FILES = tuple(f"acceptance{suffix}.toml" for suffix in LAYOUTS.values())
FRICTION = ("grip-friction", "bottle-friction", "mug-friction")
CAMERA_KEYS = ("mount_dx_m", "mount_dy_m", "mount_dz_m",
               "mount_roll_rad", "mount_pitch_rad", "mount_yaw_rad")
ATI = ("ati-mini40-si-40-2-force", "ati-mini40-si-40-2-torque")
CSG = "maxon-ec90-hd-csg25-50-position"
AK = "cubemars-ak60-6-position"


def require(condition, message):
    if not condition:
        raise ValueError(message)


def plans(scatter):
    factors = scatter["factors"]
    if "worst" not in scatter:
        return {"water-nominal": {}, **{f"water-{key}-{level}": {key: level}
                                       for key in factors for level in ("lo", "hi")}}
    worst = {key: value for key, value in scatter["worst"].items() if key != "source"}
    require(worst.keys() == factors.keys() and set(worst.values()) <= {"lo", "hi"},
            "Для worst нужен уровень lo/hi каждого фактора")
    return {"nominal": {}, **{f"{key}-{level}": {key: level}
                            for key in factors for level in ("lo", "hi")}, "worst": worst}


def assignment(text, key, value):
    pattern = rf"(?m)^({re.escape(key)}[ \t]*=[ \t]*)[^\r\n]+"
    result, count = re.subn(pattern, lambda match: match[1] + value, text)
    require(count == 1, f"Ожидалось одно поле {key}, найдено {count}")
    return result


def blocks(text, table):
    return re.split(rf"(?m)(?=^\[\[{table}\]\])", text)


def build_instance(files, factors, levels):
    """Подменить значения в исходном тексте и сверить весь разобранный TOML."""
    values = {key: value[levels.get(key, "nominal")] for key, value in factors.items()}
    nominal = {key: value["nominal"] for key, value in factors.items()}
    device = tomllib.loads(files["device.toml"])
    links = blocks(files["device.toml"], "links")
    require(nominal["link-mass"] == 1.0, "Номинальный масштаб массы должен быть 1")
    mass_scale = values["link-mass"]
    if mass_scale != 1.0:
        for index, link in enumerate(device["links"], 1):
            mass = link["mass"]
            mass["mass_kg"] *= mass_scale
            mass["inertia_kg_m2"] = [item * mass_scale for item in mass["inertia_kg_m2"]]
            for key in ("mass_kg", "inertia_kg_m2"):
                links[index] = assignment(links[index], key, repr(mass[key]))

    drive_blocks = blocks("".join(links), "drives")
    for factor, part, key, convert in (
        ("csg-stiffness", CSG, "coupling_stiffness", float),
        ("ak-stiffness", AK, "coupling_stiffness", float),
        ("ak-backlash", AK, "backlash", math.radians),
    ):
        matches = [(index, drive["params"]) for index, drive in enumerate(device["drives"], 1)
                   if drive["part"] == part]
        require(len(matches) == 3, f"Ожидалось три привода {part}")
        for index, params in matches:
            base = convert(nominal[factor])
            require(math.isclose(params[key], base, rel_tol=0.0, abs_tol=5e-10),
                    f"Номинал {factor} расходится с device.toml")
            if values[factor] != nominal[factor]:
                params[key] = convert(values[factor])
                drive_blocks[index] = assignment(drive_blocks[index], key, repr(params[key]))

    sensors = blocks("".join(drive_blocks), "sensors")
    catalog = ARM.parents[1] / "catalog" / "sensors"
    for index, sensor in enumerate(device["sensors"], 1):
        part = sensor["part"]
        if part == "intel-realsense-d405-depth":
            params = sensor["params"]
            require([params[key] for key in CAMERA_KEYS] == nominal["camera-mount"],
                    "Номинальное крепление камеры расходится с device.toml")
            for key, value in zip(CAMERA_KEYS, values["camera-mount"], strict=True):
                if value != params[key]:
                    params[key] = value
                    sensors[index] = assignment(sensors[index], key, repr(value))
        if part in ATI:
            axis_group = ATI.index(part)
            model = tomllib.loads((catalog / f"{part}.toml").read_text(encoding="utf-8"))["model"]
            bias = sensor.get("params", {}).get("bias", model["bias"]["value"])
            require(bias == nominal["ati-bias"][axis_group], f"Номинал bias расходится с {part}")
            value = values["ati-bias"][axis_group]
            if value != bias:
                if "params" in sensor:
                    sensors[index] = assignment(sensors[index], "bias", repr(value))
                else:
                    eol = "\r\n" if "\r\n" in sensors[index] else "\n"
                    sensors[index] += eol.join(("", "[sensors.params]", f"bias = {value!r}", "", ""))
                sensor.setdefault("params", {})["bias"] = value
    result = dict(files)
    result["device.toml"] = "".join(sensors)
    require(tomllib.loads(result["device.toml"]) == device, "Неожиданные изменения device.toml")

    materials_file = "contact-materials.toml"
    materials = tomllib.loads(files[materials_file])
    entries = blocks(files[materials_file], "entries")
    for factor in FRICTION:
        spec = factors[factor]
        matches = [(index, entry) for index, entry in enumerate(materials["entries"], 1)
                   if set(entry["materials"]) == set(spec["materials"])]
        require(len(matches) == 1, f"Ожидалась одна пара для {factor}")
        index, entry = matches[0]
        require(nominal[factor] == 1 and [term["value"] for term in entry["sliding"]]
                == [spec["nominal_mu"]] * 2, f"Номинал μ расходится с таблицей для {factor}")
        if values[factor] != 1:
            mu = spec["nominal_mu"] * values[factor]
            entries[index], count = re.subn(r"(?m)^(sliding = .*?)$",
                lambda match: re.sub(r"value = [\d.]+", f"value = {mu!r}", match[0]),
                entries[index])
            require(count == 1, f"Поле sliding для {factor} не найдено")
            for term in entry["sliding"]:
                term["value"] = mu
    result[materials_file] = "".join(entries)
    require(tomllib.loads(result[materials_file]) == materials, "Неожиданные изменения таблицы контактов")

    case_file = "case.toml"
    case = tomllib.loads(files[case_file])
    liquid = case["models"]["вода"]
    vessel = liquid["vessels"]["бутылка"]
    require(vessel["rigid_initial"] and vessel["initial_ml"] == nominal["water-volume"] == WATER_ML
            and nominal["bottle-mass"] == PET_KG
            and liquid["fluid"]["density_kg_m3"]["value"] == WATER_DENSITY_KG_M3,
            "Номиналы бутылки и воды расходятся с case.toml или make_arm.py")
    base_bottle = tomllib.loads(files["bottle.toml"])
    require(base_bottle == tomllib.loads(bottle()),
            "bottle.toml расходится с результатом штатного генератора")
    water, pet = values["water-volume"], values["bottle-mass"]
    if water != WATER_ML:
        section = '[models."вода".vessels."бутылка"]'
        before, rest = files[case_file].split(section)
        body, after = rest.split("\n[", 1)
        result[case_file] = before + section + assignment(body, "initial_ml", repr(water)) + "\n[" + after
        vessel["initial_ml"] = water
    require(tomllib.loads(result[case_file]) == case, "Неожиданные изменения case.toml")
    if water != WATER_ML or pet != PET_KG:
        result["bottle.toml"] = bottle(water, pet)
        new_bottle = tomllib.loads(result["bottle.toml"])
        base_link = base_bottle["links"][0]
        new_link = new_bottle["links"][0]
        require(math.isclose(new_link["mass"]["mass_kg"], pet + water * WATER_DENSITY_KG_M3 * 1e-6,
                             rel_tol=0.0, abs_tol=5e-10),
                "Масса жёсткого тела не согласована с rigid_initial")
        base_link["mass"] = new_link["mass"]
        if water != WATER_ML:
            for key in ("shape", "pose"):
                base_link["visual"][1][key] = new_link["visual"][1][key]
        require(new_bottle == base_bottle, "Неожиданные изменения геометрии бутылки")
    return result


def build_water(files, factors, levels):
    result = dict(files)
    case = tomllib.loads(files["case.toml"])
    liquid = case["models"]["вода"]
    for key, spec in factors.items():
        table = spec["table"]
        require(table in ("fluid", "бутылка"), f"Неизвестная таблица воды {table}")
        params = liquid["fluid"] if table == "fluid" else liquid["vessels"]["бутылка"]
        require(params[key]["value"] == spec["nominal"], f"Номинал {key} расходится с case.toml")
        if key in levels:
            value = spec[levels[key]]
            original = result["case.toml"]
            pattern = rf"(?m)^({re.escape(key)} = \{{ value = )[^,]+"
            changed, count = re.subn(pattern, lambda match: match[1] + repr(value), original)
            require(count == 1, f"Ожидалось одно поле воды {key}")
            result["case.toml"] = changed
            params[key]["value"] = value
            # Ссылка на диапазон остаётся в water.toml, происхождение номинала — в case.toml.
    require(tomllib.loads(result["case.toml"]) == case, "Неожиданные изменения case.toml")
    return result


def generate(name, files, factors, levels, campaign="scatter"):
    folder = ARM / "variants" / name
    if campaign == "water":
        result = build_water(files, factors, levels)
    elif campaign == "scatter":
        result = build_instance(files, factors, levels)
    else:
        result = dict(files)
    for filename in WORLD_FILES:
        if not levels:
            require(result[filename] == files[filename], f"Номинал должен совпадать побайтно: {filename}")
    if campaign == "bending":
        from make_task import bending_readouts
        result["profile.toml"] += "\n" + bending_readouts()
    for filename in TASK_FILES:
        task = tomllib.loads(files[filename])
        require(task["control"] == "control.toml" and task["profile"] == "profile.toml",
                f"Неожиданные ссылки в {filename}")
        task["control"] = "../../control.toml"
        result[filename] = assignment(files[filename], "control", '"../../control.toml"')
        require(tomllib.loads(result[filename]) == task, f"Неожиданные правки в {filename}")
        require((folder / task["control"]).resolve() == (ARM / "control.toml").resolve(),
                f"{name}/{filename}: ссылка должна вести к общему control.toml")
    folder.mkdir(parents=True, exist_ok=True)
    for filename, contents in result.items():
        path = folder / filename
        data = contents.encode("utf-8")
        temporary = path.with_suffix(f".toml.{os.getpid()}.tmp")
        temporary.write_bytes(data)
        temporary.replace(path)
        require(path.read_bytes() == data, f"Ошибка записи {path}")
    return folder


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--water", action="store_const", const="water", dest="campaign")
    modes.add_argument("--bending", action="store_const", const="bending", dest="campaign")
    parser.set_defaults(campaign="scatter")
    parser.add_argument("variants", nargs="*", metavar="ВАРИАНТ")
    parser.add_argument("--list", action="store_true", help="вывести имена вариантов")
    args = parser.parse_args()
    if args.campaign == "bending":
        factors, variants = {}, {"bending-nominal": {}}
    else:
        spec = tomllib.loads((ARM / f"{args.campaign}.toml").read_text(encoding="utf-8"))
        factors, variants = spec["factors"], plans(spec)
    names = list(dict.fromkeys(args.variants or variants))
    unknown = set(names) - variants.keys()
    if unknown:
        parser.error(f"Неизвестные варианты: {', '.join(sorted(unknown))}")
    if args.list:
        print("\n".join(names))
        return
    files = {filename: (ARM / filename).read_bytes().decode("utf-8")
             for filename in (*WORLD_FILES, *TASK_FILES)}
    control = ARM / "control.toml"
    control_bytes = control.read_bytes()
    for name in names:
        folder = generate(name, files, factors, variants[name], args.campaign)
        print(folder.relative_to(ARM).as_posix())
    require(control.read_bytes() == control_bytes, "Общий control.toml изменился")


if __name__ == "__main__":
    main()
