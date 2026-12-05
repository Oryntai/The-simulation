import json
import importlib
import sys
from pathlib import Path
from time import sleep

sys.path.insert(0, "tools")
import report_faults
from report_faults import fall_witness, grip_separation, read_series
from make_task import FAULTS

output = Path("/mnt/c/Projects/Claude Hands/sim-work/d-arm")
if sys.argv[1:] == ["precheck"]:
    s = read_series(output / "camera-window-precheck.csv")
    for n, points in s.items():
        if points:
            print(n, len(points), points[-1], min(v for _, v in points), max(v for _, v in points))
    print("экспозиции", sorted({v for t, v in s["рука/экспозиция"] if 24.90 < t < 25.19}))
    print("падение/схват", fall_witness(s), grip_separation(s, 25.020, 52.0))
    data = json.loads((output / "camera-window-precheck.json").read_text())
    row = next(r for r in data["evidence"]["cases"] if r["completed"])
    print(row["outcome"], row["process_metrics"], row["violations"], row.get("limit_violations"))
    sys.exit()

pending = {case[0]: case for case in FAULTS}
for line in (output / "series.jsonl").read_text().splitlines() if (output / "series.jsonl").exists() else ():
    saved = json.loads(line)
    pending.pop(saved["сценарий"], None)
while pending:
    for name, fault in list(pending.items()):
        path = output / f"{name}.json"
        if not path.exists() or not path.stat().st_size:
            continue
        try:
            json.loads(path.read_text())
        except json.JSONDecodeError:
            continue
        try:
            summary = importlib.reload(report_faults).inspect(output, fault)
        except (KeyError, StopIteration, FileNotFoundError) as error:
            print(name, "ошибка отчёта:", error, flush=True)
            pending.pop(name)
            continue
        line = json.dumps(summary, ensure_ascii=False)
        with (output / "series.jsonl").open("a") as stream:
            print(line, file=stream)
        print(line, flush=True)
        pending.pop(name)
    if pending:
        sleep(20)
